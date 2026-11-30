"""
VIO Multi-State Constraint Kalman Filter (MSCKF) Module - ISILAB VIO / UAV Project
- IMU strapdown propagation + error-state covariance propagation (15 + 6N)
- Stochastic cloning của tư thế camera trong cửa sổ trượt
- Cập nhật RGB-D metric frame-to-frame (độ sâu Asus Xtion, nhiễu sigma_z ~ z^2)
- Cập nhật MSCKF multi-state: tam giác hoá DLT + Gauss-Newton, chiếu Nullspace (QR),
  Chi-square gating, nén đo đạc QR
- Attitude update từ AHRS (PX4_EKF / Xsens MTi-3) và Visual ZUPT
"""

import numpy as np
import cv2

try:
    from scipy.spatial.transform import Rotation as R
except ImportError:
    # Pure NumPy fallback cho SciPy cũ (< 1.2.0) trên Jetson Nano (Python 3.6 / JetPack 4.x)
    class R:
        def __init__(self, mat):
            self._mat = np.array(mat, dtype=np.float64)

        @classmethod
        def from_matrix(cls, mat):
            return cls(mat)

        @classmethod
        def from_euler(cls, seq, angles, degrees=False):
            angles = np.array(angles, dtype=np.float64)
            if degrees:
                angles = np.deg2rad(angles)
            r, p, y = angles[0], angles[1], angles[2]
            cr, sr = np.cos(r), np.sin(r)
            cp, sp = np.cos(p), np.sin(p)
            cy, sy = np.cos(y), np.sin(y)
            Rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
            Ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
            Rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
            return cls(Rz @ Ry @ Rx)

        @classmethod
        def from_rotvec(cls, rotvec):
            rotvec = np.array(rotvec, dtype=np.float64)
            theta = np.linalg.norm(rotvec)
            if theta < 1e-10:
                return cls(np.eye(3, dtype=np.float64))
            k = rotvec / theta
            K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]], dtype=np.float64)
            mat = np.eye(3, dtype=np.float64) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)
            return cls(mat)

        def as_matrix(self):
            return self._mat.copy()

        def as_euler(self, seq, degrees=False):
            mat = self._mat
            pitch = np.arcsin(np.clip(-mat[2, 0], -1.0, 1.0))
            if np.abs(np.cos(pitch)) > 1e-6:
                roll = np.arctan2(mat[2, 1], mat[2, 2])
                yaw = np.arctan2(mat[1, 0], mat[0, 0])
            else:
                roll = np.arctan2(-mat[1, 2], mat[1, 1])
                yaw = 0.0
            res = np.array([roll, pitch, yaw], dtype=np.float64)
            return np.rad2deg(res) if degrees else res

from typing import List, Dict, Tuple, Optional


# ============================================================================
# SO(3) helpers (NumPy thuần, không phụ thuộc SciPy -> chạy được trên Jetson Nano / Python 3.6)
# ============================================================================
def skew(v: np.ndarray) -> np.ndarray:
    """Ma trận đối xứng xiên (Skew-symmetric matrix) của vector 3D."""
    return np.array([
        [0.0,   -v[2],  v[1]],
        [v[2],   0.0,  -v[0]],
        [-v[1],  v[0],  0.0]
    ], dtype=np.float64)


def so3_exp(phi: np.ndarray) -> np.ndarray:
    """Exp map: vector quay (rad) -> ma trận xoay (Rodrigues)."""
    theta = float(np.linalg.norm(phi))
    if theta < 1e-10:
        return np.eye(3, dtype=np.float64) + skew(phi)
    k = phi / theta
    K = skew(k)
    return np.eye(3, dtype=np.float64) + np.sin(theta) * K + (1.0 - np.cos(theta)) * (K @ K)


def so3_log(Rm: np.ndarray) -> np.ndarray:
    """Log map: ma trận xoay -> vector quay (rad)."""
    cos_t = np.clip((np.trace(Rm) - 1.0) * 0.5, -1.0, 1.0)
    theta = float(np.arccos(cos_t))
    w = np.array([Rm[2, 1] - Rm[1, 2], Rm[0, 2] - Rm[2, 0], Rm[1, 0] - Rm[0, 1]], dtype=np.float64)
    if theta < 1e-6:
        return 0.5 * w
    if np.pi - theta < 1e-4:
        # Gần 180°: lấy trục từ phần đối xứng
        A = (Rm + np.eye(3)) * 0.5
        axis = np.sqrt(np.clip(np.diag(A), 0.0, None))
        i = int(np.argmax(axis))
        axis = A[:, i] / max(axis[i], 1e-9)
        axis /= max(np.linalg.norm(axis), 1e-9)
        return axis * theta
    return theta / (2.0 * np.sin(theta)) * w


def chi2_95(dof: int) -> float:
    """Ngưỡng Chi-square 95% (xấp xỉ Wilson-Hilferty, sai số < 1% với dof >= 2)."""
    table = {1: 3.841, 2: 5.991, 3: 7.815, 4: 9.488, 5: 11.070, 6: 12.592}
    if dof in table:
        return table[dof]
    k = float(dof)
    z = 1.6449
    return k * (1.0 - 2.0 / (9.0 * k) + z * np.sqrt(2.0 / (9.0 * k))) ** 3


def kinect_depth_sigma(z: float) -> float:
    """
    Độ lệch chuẩn nhiễu độ sâu của cảm biến structured-light PrimeSense (Xtion / Kinect v1),
    theo Nguyen et al. 2012: sigma_z = 0.0012 + 0.0019 * (z - 0.4)^2  [m].
    """
    return 0.0012 + 0.0019 * (z - 0.4) ** 2


def lookup_depth(depth_map: np.ndarray, u: float, v: float, min_depth: float = 0.5,
                 max_depth: float = 3.5, radius: int = 2) -> float:
    """
    Lấy độ sâu bền vững tại (u, v): trung vị các pixel hợp lệ trong cửa sổ (2r+1)^2.
    Trả về 0.0 nếu không đủ pixel hợp lệ hoặc điểm nằm trên biên gián đoạn độ sâu
    (mép vật thể - nơi structured-light cho giá trị "bay" / mixed pixels).
    """
    if depth_map is None or depth_map.size == 0:
        return 0.0
    h, w = depth_map.shape[:2]
    iu, iv = int(round(u)), int(round(v))
    if not (0 <= iu < w and 0 <= iv < h):
        return 0.0
    x0, x1 = max(0, iu - radius), min(w, iu + radius + 1)
    y0, y1 = max(0, iv - radius), min(h, iv + radius + 1)
    patch = depth_map[y0:y1, x0:x1].reshape(-1)
    valid = patch[(patch >= min_depth) & (patch <= max_depth)]
    if valid.size < max(3, patch.size // 3):
        return 0.0
    z = float(np.median(valid))
    # Loại điểm trên biên gián đoạn: độ trải trong cửa sổ > 3% khoảng cách (+ 2 cm)
    if float(valid.max() - valid.min()) > 0.03 * z + 0.02:
        return 0.0
    return z


def lookup_depth_batch(depth_map: np.ndarray, uv: np.ndarray, min_depth: float = 0.5,
                       max_depth: float = 3.5, radius: int = 2) -> np.ndarray:
    """Phiên bản vector hoá của lookup_depth cho N điểm (N, 2) -> (N,) mét (0 = không hợp lệ)."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    out = np.zeros(len(uv), dtype=np.float64)
    if depth_map is None or depth_map.size == 0 or len(uv) == 0:
        return out
    h, w = depth_map.shape[:2]
    iu = np.rint(uv[:, 0]).astype(np.int64)
    iv = np.rint(uv[:, 1]).astype(np.int64)
    inside = (iu >= 0) & (iu < w) & (iv >= 0) & (iv < h)
    off = np.arange(-radius, radius + 1)
    dy, dx = np.meshgrid(off, off, indexing='ij')
    yy = np.clip(iv[:, None] + dy.reshape(1, -1), 0, h - 1)
    xx = np.clip(iu[:, None] + dx.reshape(1, -1), 0, w - 1)
    patch = depth_map[yy, xx].astype(np.float64)                        # (N, K)
    # Pixel ngoài ảnh (bị clip) coi như không hợp lệ
    oob = (iv[:, None] + dy.reshape(1, -1) < 0) | (iv[:, None] + dy.reshape(1, -1) >= h) | \
          (iu[:, None] + dx.reshape(1, -1) < 0) | (iu[:, None] + dx.reshape(1, -1) >= w)
    valid = (patch >= min_depth) & (patch <= max_depth) & ~oob
    n_valid = valid.sum(axis=1)
    n_total = (~oob).sum(axis=1)
    # Chỉ tính trung vị cho hàng đủ pixel hợp lệ -> không sinh NaN, không phát RuntimeWarning.
    # (Bản trước gọi warnings.catch_warnings() mỗi khung: trên Python 3.6 điều này xoá bộ nhớ
    #  "đã cảnh báo" nên NumPy 1.13 in lại RuntimeWarning ở MỌI khung -> spam log trên Jetson.)
    enough = inside & (n_valid >= np.maximum(3, n_total // 3))
    if not np.any(enough):
        return out
    sub = np.sort(np.where(valid[enough], patch[enough], np.inf), axis=1)  # pixel hợp lệ dồn về đầu
    nv = n_valid[enough]
    rows = np.arange(len(nv))
    lo = sub[rows, (nv - 1) // 2]
    hi = sub[rows, nv // 2]
    med = 0.5 * (lo + hi)
    spread = sub[rows, nv - 1] - sub[rows, 0]
    good = spread <= 0.03 * med + 0.02
    idx = np.where(enough)[0][good]
    out[idx] = med[good]
    return out


class CameraPose:
    """Tư thế camera (clone) trong cửa sổ trượt (Sliding Window)."""
    def __init__(self, frame_id: int, p_wc: np.ndarray, R_wc: np.ndarray, timestamp: float):
        self.frame_id = frame_id
        self.p_wc = p_wc.copy()     # Vị trí camera trong World Frame
        self.R_wc = R_wc.copy()     # Ma trận xoay Camera -> World
        self.timestamp = timestamp


class MSCKF:
    """
    Error-State MSCKF (Mourikis & Roumeliotis 2007) cho camera RGB-D + IMU 6 trục.

    Trạng thái lỗi (15 + 6N):
        IMU   : [dtheta(3), dbg(3), dv(3), dba(3), dp(3)]   (dtheta trong hệ IMU cục bộ)
        Clone : [dtheta_c(3), dp_c(3)] x N                  (dtheta_c trong hệ camera cục bộ)

    Các bước cập nhật đo đạc:
        1. RGB-D frame-to-frame update: đặc trưng có độ sâu thật (Xtion) ở clone k-1 được
           chiếu lại sang clone k -> ràng buộc metric 6-DoF trực tiếp (thay cho việc ghi đè PnP).
        2. MSCKF multi-state update: đặc trưng KHÔNG có độ sâu hợp lệ (xa > 3.5 m, mặt kính, ...)
           khi mất dấu được tam giác hóa, chiếu Nullspace để loại landmark rồi cập nhật EKF.
           (Mỗi quan sát chỉ dùng một lần -> không đếm trùng thông tin.)
        3. Attitude update từ góc RPY của bộ lọc PX4_EKF / Xsens (không ghi đè trực tiếp).
        4. ZUPT (Zero-velocity update) khi thị giác xác nhận đứng yên.
    """

    # Chỉ số khối trong vector trạng thái lỗi IMU
    TH = slice(0, 3)
    BG = slice(3, 6)
    VEL = slice(6, 9)
    BA = slice(9, 12)
    POS = slice(12, 15)

    def __init__(self, max_window_size: int = 8, fx: float = 525.0, fy: float = 525.0, cx: float = 319.5, cy: float = 239.5,
                 extrinsic_p: Optional[np.ndarray] = None, extrinsic_R: Optional[np.ndarray] = None,
                 voxel_size: float = 0.04, min_depth: float = 0.5, max_depth: float = 3.5,
                 pixel_noise: float = 1.0, attitude_sigma_deg: Tuple[float, float, float] = (1.5, 1.5, 5.0),
                 use_attitude_update: bool = True, depth_is_metric: bool = True):
        self.max_window_size = max_window_size
        self.min_depth = min_depth
        self.max_depth = max_depth
        self.depth_is_metric = depth_is_metric

        # Camera Intrinsics (Asus Xtion Pro / PrimeSense RGB 640x480)
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        self.K = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

        # Extrinsic Camera -> IMU:  p_I = R_ci * p_C + p_ci
        if extrinsic_p is not None:
            self.p_ci = np.array(extrinsic_p, dtype=np.float64)
        else:
            self.p_ci = np.array([0.08, 0.0, 0.0], dtype=np.float64)

        if extrinsic_R is not None:
            self.R_ci = np.array(extrinsic_R, dtype=np.float64)
        else:
            self.R_ci = np.eye(3, dtype=np.float64)

        # Trạng thái danh định IMU
        self.p_wi = np.zeros(3, dtype=np.float64)
        self.v_wi = np.zeros(3, dtype=np.float64)
        self.R_wi = np.eye(3, dtype=np.float64)
        self.ba = np.zeros(3, dtype=np.float64)
        self.bg = np.zeros(3, dtype=np.float64)
        self.gravity = np.array([0.0, 0.0, -9.80665], dtype=np.float64)

        # Cửa sổ trượt các clone camera
        self.sliding_window: List[CameraPose] = []
        self.frame_counter = 0

        # Hiệp phương sai lỗi P
        self.P = np.zeros((15, 15), dtype=np.float64)
        self.P[self.TH, self.TH] = np.eye(3) * np.deg2rad(2.0) ** 2
        self.P[self.BG, self.BG] = np.eye(3) * np.deg2rad(0.5) ** 2
        self.P[self.VEL, self.VEL] = np.eye(3) * 0.05 ** 2
        self.P[self.BA, self.BA] = np.eye(3) * 0.1 ** 2
        self.P[self.POS, self.POS] = np.eye(3) * 1e-6     # Gốc toạ độ = vị trí khởi tạo

        # Mật độ phổ nhiễu IMU (continuous-time). Xsens MTi-3: gyro ~0.007 °/s/√Hz,
        # accel ~120 µg/√Hz. Nhân hệ số an toàn lớn vì dữ liệu đi qua USB-CDC chỉ 50 Hz,
        # được làm tròn (0.001 m/s², 0.01 °/s) và gắn timestamp phía host.
        self.sigma_gyro = 2e-3      # rad/s/√Hz
        self.sigma_accel = 2e-2     # m/s²/√Hz
        self.sigma_bg = 1e-4        # rad/s²/√Hz
        self.sigma_ba = 1e-3        # m/s³/√Hz
        self.max_speed = 5.0        # m/s - giới hạn an toàn

        # Nhiễu đo
        self.pixel_noise = pixel_noise
        self.sigma_norm = pixel_noise / fx            # nhiễu trong toạ độ chuẩn hoá
        self.use_attitude_update = use_attitude_update
        self.attitude_sigma = np.deg2rad(np.array(attitude_sigma_deg, dtype=np.float64))
        self.zupt_sigma = 0.02      # m/s
        # Nhiễu random-walk mỗi khung hình khi KHÔNG có IMU (mô hình chuyển động Pure VO)
        self.vo_sigma_theta = np.deg2rad(5.0)
        self.vo_sigma_pos = 0.08

        # Đám mây điểm đặc trưng tức thời: {feature_id: np.ndarray([X, Y, Z])}
        self.point_cloud: Dict[int, np.ndarray] = {}

        # Bản đồ đám mây điểm 3D tích lũy toàn cục (Global Voxel Map)
        self.voxel_size = voxel_size
        self.max_global_voxels = 35000
        self.voxel_set = set()
        self.global_pts = np.zeros((self.max_global_voxels, 3), dtype=np.float32)
        self.global_pts_count = 0
        self.last_map_pos: np.ndarray = np.array([1e9, 1e9, 1e9])
        self.frame_accum_counter: int = 0

        # Front-end bookkeeping
        self.prev_rgbd_features: Dict[int, Tuple[float, float, float]] = {}
        self.prev_rgbd_frame_id: Optional[int] = None
        self.feature_obs: Dict[int, Dict[int, Tuple[float, float]]] = {}   # fid -> {frame_id: (xn, yn)}
        self.depth_used_fids = set()
        self.is_stationary: bool = True
        self.last_frame_time: Optional[float] = None

        # Quỹ đạo (vị trí camera) và thống kê chẩn đoán
        self.trajectory: List[np.ndarray] = [self.p_wi + self.R_wi @ self.p_ci]
        self.stats = {"rgbd_used": 0, "rgbd_rejected": 0, "msckf_used": 0, "msckf_rejected": 0,
                      "att_rejected": 0}

        self.last_imu_time: Optional[float] = None
        self._imu_motion_hist: List[Tuple[float, float, float]] = []   # (t, |w|, |f|)
        self._init_acc: List[np.ndarray] = []
        self._last_att_time: Optional[float] = None
        self.attitude_update_period = 0.1     # s - 10 Hz là đủ, tránh dùng lại thông tin AHRS tương quan
        self._initialized_attitude = False
        self._propagated_since_aug = False

    # ------------------------------------------------------------------
    # Tiện ích trạng thái
    # ------------------------------------------------------------------
    @property
    def state_dim(self) -> int:
        return self.P.shape[0]

    def _clone_index(self, frame_id: int) -> Optional[int]:
        for i, c in enumerate(self.sliding_window):
            if c.frame_id == frame_id:
                return i
        return None

    @staticmethod
    def _clone_slice(idx: int) -> int:
        return 15 + 6 * idx

    def _symmetrize(self):
        self.P = 0.5 * (self.P + self.P.T)

    def _inject(self, dx: np.ndarray):
        """Bơm vector lỗi vào trạng thái danh định (error-state injection)."""
        self.R_wi = self.R_wi @ so3_exp(dx[self.TH])
        self.bg += dx[self.BG]
        self.v_wi += dx[self.VEL]
        self.ba += dx[self.BA]
        self.p_wi += dx[self.POS]
        for i, c in enumerate(self.sliding_window):
            s = self._clone_slice(i)
            c.R_wc = c.R_wc @ so3_exp(dx[s:s + 3])
            c.p_wc = c.p_wc + dx[s + 3:s + 6]
        # Giới hạn bias trong phạm vi vật lý
        self.bg = np.clip(self.bg, -0.1, 0.1)
        self.ba = np.clip(self.ba, -1.0, 1.0)

    def _ekf_update(self, H: np.ndarray, r: np.ndarray, Rn: np.ndarray) -> bool:
        """Cập nhật EKF chuẩn (Joseph form)."""
        if H.shape[0] == 0:
            return False
        PHt = self.P @ H.T
        S = H @ PHt + Rn
        try:
            K = np.linalg.solve(S, PHt.T).T
        except np.linalg.LinAlgError:
            return False
        dx = K @ r
        # P = P - K S K^T = P - K (H P): O(m n^2) thay vì Joseph O(n^3) - nhanh hơn nhiều trên ARM
        self.P = self.P - K @ PHt.T
        self._symmetrize()
        self._inject(dx)
        return True

    def _compress_and_update(self, H: np.ndarray, r: np.ndarray) -> bool:
        """
        Cập nhật với nhiễu đo đã whitening (R = I). Nếu số hàng > số cột khác 0,
        nén bằng QR (Measurement compression - Mourikis 2007, Eq. 26).
        """
        if H.shape[0] == 0:
            return False
        cols = np.where(np.any(np.abs(H) > 0.0, axis=0))[0]
        Hc = H[:, cols]
        if Hc.shape[0] > Hc.shape[1]:
            Q1, T = np.linalg.qr(Hc, mode='reduced')
            r = Q1.T @ r
            Hc = T
        Hfull = np.zeros((Hc.shape[0], self.state_dim), dtype=np.float64)
        Hfull[:, cols] = Hc
        return self._ekf_update(Hfull, r, np.eye(Hc.shape[0], dtype=np.float64))

    def _initialize_attitude(self, accel: np.ndarray, rpy_deg: Optional[np.ndarray]):
        if rpy_deg is not None:
            self.R_wi = R.from_euler('xyz', rpy_deg, degrees=True).as_matrix()
        else:
            a = np.asarray(accel, dtype=np.float64)
            if np.linalg.norm(a) > 0.5:
                roll = np.arctan2(a[1], a[2])
                pitch = np.arctan2(-a[0], np.hypot(a[1], a[2]))
                self.R_wi = R.from_euler('xyz', [roll, pitch, 0.0]).as_matrix()
        self._initialized_attitude = True
        # Đồng bộ clone/quỹ đạo ban đầu với hướng mới
        self.trajectory = [self.p_wi + self.R_wi @ self.p_ci]

    # ------------------------------------------------------------------
    # 1. Truyền lan IMU
    # ------------------------------------------------------------------
    def propagate_imu(self, accel: np.ndarray, gyro: np.ndarray, timestamp: float, rpy_deg: Optional[np.ndarray] = None):
        """
        Tích phân strapdown (R, v, p) + truyền lan hiệp phương sai lỗi 15x15 và chéo với clone.
        Góc RPY của PX4_EKF/Xsens (nếu có) được dùng làm PHÉP ĐO hướng (attitude update)
        chứ không ghi đè R_wi, để hiệp phương sai và bias gyro luôn nhất quán.
        """
        accel = np.asarray(accel, dtype=np.float64)
        gyro = np.asarray(gyro, dtype=np.float64)
        if float(np.linalg.norm(accel)) >= 0.5:
            self._imu_motion_hist.append((timestamp, float(np.linalg.norm(gyro - self.bg)),
                                          float(np.linalg.norm(accel))))
            if len(self._imu_motion_hist) > 64:
                self._imu_motion_hist = self._imu_motion_hist[-64:]

        if not self._initialized_attitude and self.frame_counter == 0:
            # Khởi tạo từ trung bình 10 mẫu đầu: hướng (roll/pitch) và ĐỘ LỚN trọng trường đo được
            if float(np.linalg.norm(accel)) >= 0.5:
                self._init_acc.append(accel.copy())
            if len(self._init_acc) < 10:
                self.last_imu_time = timestamp
                return
            acc_mean = np.mean(self._init_acc, axis=0)
            g_meas = float(np.linalg.norm(acc_mean))
            if 9.0 < g_meas < 10.6:
                # Hấp thụ sai số scale tĩnh của gia tốc kế (log Jetson: |a| = 9.46)
                self.gravity = np.array([0.0, 0.0, -g_meas])
            self._initialize_attitude(acc_mean, rpy_deg)

        if self.last_imu_time is None:
            self.last_imu_time = timestamp
            return

        dt = timestamp - self.last_imu_time
        if dt <= 0.0:
            # Mẫu trùng hoặc đến muộn: KHÔNG tích phân (bản cũ gán dt=0.01 -> tích phân thừa)
            return
        self.last_imu_time = timestamp
        if dt > 0.1:
            # Mất gói (UART bị xả buffer / USB treo): giới hạn bước tích phân, nhiễu Q vẫn tính theo dt thật
            dt_int = 0.1
        else:
            dt_int = dt

        acc_norm = float(np.linalg.norm(accel))
        if acc_norm < 0.5:
            # Không có dữ liệu gia tốc hợp lệ -> coi như chỉ có trọng trường
            a_hat = self.R_wi.T @ (-self.gravity)
            w_hat = np.zeros(3, dtype=np.float64)
        else:
            w_hat = gyro - self.bg
            a_hat = accel - self.ba

        R_old = self.R_wi.copy()
        a_w = R_old @ a_hat + self.gravity
        self.R_wi = R_old @ so3_exp(w_hat * dt_int)

        if self.is_stationary:
            # Thị giác xác nhận đứng yên: không tích phân vị trí, vận tốc được ZUPT kéo về 0 bên dưới
            p_new = self.p_wi
            v_new = self.v_wi
        else:
            p_new = self.p_wi + self.v_wi * dt_int + 0.5 * a_w * dt_int * dt_int
            v_new = self.v_wi + a_w * dt_int
            speed = float(np.linalg.norm(v_new))
            if speed > self.max_speed:
                v_new = v_new * (self.max_speed / speed)

        # Ma trận Jacobian lỗi liên tục F (15x15)
        F = np.zeros((15, 15), dtype=np.float64)
        F[self.TH, self.TH] = -skew(w_hat)
        F[self.TH, self.BG] = -np.eye(3)
        F[self.VEL, self.TH] = -R_old @ skew(a_hat)
        F[self.VEL, self.BA] = -R_old
        F[self.POS, self.VEL] = np.eye(3)
        Fdt = F * dt_int
        Phi = np.eye(15, dtype=np.float64) + Fdt + 0.5 * (Fdt @ Fdt)

        Qd = np.zeros((15, 15), dtype=np.float64)
        Qd[self.TH, self.TH] = np.eye(3) * (self.sigma_gyro ** 2) * dt
        Qd[self.BG, self.BG] = np.eye(3) * (self.sigma_bg ** 2) * dt
        Qd[self.VEL, self.VEL] = np.eye(3) * (self.sigma_accel ** 2) * dt
        Qd[self.BA, self.BA] = np.eye(3) * (self.sigma_ba ** 2) * dt
        Qd[self.POS, self.POS] = np.eye(3) * (self.sigma_accel ** 2) * dt ** 3 / 3.0

        self.P[0:15, 0:15] = Phi @ self.P[0:15, 0:15] @ Phi.T + Qd
        if self.P.shape[0] > 15:
            self.P[0:15, 15:] = Phi @ self.P[0:15, 15:]
            self.P[15:, 0:15] = self.P[0:15, 15:].T
        self._symmetrize()

        self.p_wi = p_new
        self.v_wi = v_new
        self._propagated_since_aug = True

        # ZUPT chạy ở tần số khung hình (update_rgbd_pnp), không chạy mỗi mẫu IMU
        if rpy_deg is not None and self.use_attitude_update:
            if self._last_att_time is None or timestamp - self._last_att_time >= self.attitude_update_period:
                self._last_att_time = timestamp
                self._update_attitude(rpy_deg)

    def imu_is_still(self, window: float = 0.3, gyro_thresh: float = 0.03, acc_thresh: float = 0.25) -> Optional[bool]:
        """
        IMU xác nhận đứng yên trong `window` giây gần nhất (None nếu không có dữ liệu IMU).
        Dùng ĐỘ DAO ĐỘNG của |a| (max - min) thay vì so với 9.80665: log Jetson cho |a| = 9.46 khi
        đứng yên (sai số scale/bias ~0.35 m/s^2) khiến bản trước không bao giờ nhận ra trạng thái tĩnh.
        """
        if not self._imu_motion_hist:
            return None
        t_end = self._imu_motion_hist[-1][0]
        recent = [h for h in self._imu_motion_hist if h[0] >= t_end - window]
        norms = [h[2] for h in recent]
        return all(h[1] < gyro_thresh for h in recent) and (max(norms) - min(norms)) < acc_thresh

    def _update_attitude(self, rpy_deg: np.ndarray):
        """Phép đo hướng từ AHRS (PX4_EKF / Xsens): r = Log(R_wi^T * R_meas)."""
        R_meas = R.from_euler('xyz', rpy_deg, degrees=True).as_matrix()
        r = so3_log(self.R_wi.T @ R_meas)
        H = np.zeros((3, self.state_dim), dtype=np.float64)
        H[:, self.TH] = np.eye(3)
        Rn = np.diag(self.attitude_sigma ** 2)
        S = self.P[self.TH, self.TH] + Rn
        try:
            gamma = float(r @ np.linalg.solve(S, r))
        except np.linalg.LinAlgError:
            return
        # Gating lỏng (x10) để vẫn hội tụ sau khởi tạo nhưng loại nhiễu từ trường đột ngột
        if gamma > 10.0 * chi2_95(3):
            self.stats["att_rejected"] += 1
            return
        self._ekf_update(H, r, Rn)

    def _update_zero_velocity(self):
        H = np.zeros((3, self.state_dim), dtype=np.float64)
        H[:, self.VEL] = np.eye(3)
        r = -self.v_wi
        self._ekf_update(H, r, np.eye(3) * self.zupt_sigma ** 2)

    # ------------------------------------------------------------------
    # 2. State augmentation (stochastic cloning)
    # ------------------------------------------------------------------
    def augment_camera_state(self, timestamp: float):
        """Thêm clone tư thế camera của khung hình mới vào cửa sổ trượt."""
        if not self._propagated_since_aug and self.frame_counter > 0 and not self.is_stationary:
            # Không có IMU giữa hai khung hình -> mô hình random-walk (Pure VO)
            self.P[self.TH, self.TH] += np.eye(3) * self.vo_sigma_theta ** 2
            self.P[self.POS, self.POS] += np.eye(3) * self.vo_sigma_pos ** 2
        self._propagated_since_aug = False

        R_wc = self.R_wi @ self.R_ci
        p_wc = self.p_wi + self.R_wi @ self.p_ci

        cam_pose = CameraPose(self.frame_counter, p_wc, R_wc, timestamp)
        self.sliding_window.append(cam_pose)
        self.frame_counter += 1

        # Jacobian của clone theo lỗi IMU
        J = np.zeros((6, 15), dtype=np.float64)
        J[0:3, self.TH] = self.R_ci.T
        J[3:6, self.TH] = -self.R_wi @ skew(self.p_ci)
        J[3:6, self.POS] = np.eye(3)

        n_cur = self.P.shape[0]
        P_aug = np.zeros((n_cur + 6, n_cur + 6), dtype=np.float64)
        P_aug[0:n_cur, 0:n_cur] = self.P
        P_aug[n_cur:, 0:n_cur] = J @ self.P[0:15, 0:n_cur]
        P_aug[0:n_cur, n_cur:] = P_aug[n_cur:, 0:n_cur].T
        P_aug[n_cur:, n_cur:] = J @ self.P[0:15, 0:15] @ J.T
        self.P = P_aug
        self._symmetrize()

        self.trajectory.append(p_wc.copy())
        if len(self.trajectory) > 20000:
            self.trajectory = self.trajectory[-20000:]

        if len(self.sliding_window) > self.max_window_size:
            self._prune_oldest_camera()

    def _prune_oldest_camera(self):
        """Loại clone cũ nhất. Đặc trưng còn bám dài được dùng cập nhật trước khi mất clone."""
        if not self.sliding_window:
            return
        oldest_id = self.sliding_window[0].frame_id
        # Đặc trưng không có độ sâu đã quan sát >= 3 khung (bao gồm clone sắp bị xoá) -> cập nhật MSCKF ngay
        mature = {}
        for fid, obs in self.feature_obs.items():
            if oldest_id in obs and fid not in self.depth_used_fids and len(obs) >= 3:
                mature[fid] = obs
        if mature:
            self._msckf_update(mature)
            for fid in mature:
                # Giữ lại quan sát mới nhất để tiếp tục bám (tránh dùng lại thông tin cũ)
                obs = self.feature_obs.get(fid, {})
                if obs:
                    last_k = max(obs.keys())
                    self.feature_obs[fid] = {last_k: obs[last_k]}

        self.sliding_window.pop(0)
        keep = list(range(0, 15)) + list(range(21, self.P.shape[0]))
        self.P = self.P[np.ix_(keep, keep)]
        for obs in self.feature_obs.values():
            obs.pop(oldest_id, None)

    # ------------------------------------------------------------------
    # 3. Quan sát đặc trưng
    # ------------------------------------------------------------------
    def _normalize(self, u: float, v: float) -> Tuple[float, float]:
        return (u - self.cx) / self.fx, (v - self.cy) / self.fy

    def add_observations(self, current_features: Dict[int, Tuple[float, float]]):
        """Ghi nhận quan sát của khung hình hiện tại gắn với clone mới nhất (đúng frame_id)."""
        if not self.sliding_window:
            return
        fid_frame = self.sliding_window[-1].frame_id
        for fid, (u, v) in current_features.items():
            self.feature_obs.setdefault(fid, {})[fid_frame] = self._normalize(u, v)

    # ------------------------------------------------------------------
    # 4a. Cập nhật MSCKF (tam giác hoá + chiếu nullspace)
    # ------------------------------------------------------------------
    def _triangulate(self, obs: Dict[int, Tuple[float, float]]) -> Optional[np.ndarray]:
        """DLT + Gauss-Newton tinh chỉnh vị trí landmark trong World frame."""
        poses = []
        for frame_id, (xn, yn) in obs.items():
            idx = self._clone_index(frame_id)
            if idx is not None:
                poses.append((self.sliding_window[idx], xn, yn))
        if len(poses) < 2:
            return None

        A = []
        for c, xn, yn in poses:
            R_cw = c.R_wc.T
            t_cw = -R_cw @ c.p_wc
            P_mat = np.hstack([R_cw, t_cw.reshape(3, 1)])
            A.append(xn * P_mat[2, :] - P_mat[0, :])
            A.append(yn * P_mat[2, :] - P_mat[1, :])
        _, _, Vh = np.linalg.svd(np.array(A, dtype=np.float64))
        X = Vh[-1]
        if abs(X[3]) < 1e-9:
            return None
        p_f = X[0:3] / X[3]

        # Kiểm tra parallax: góc lớn nhất giữa các tia quan sát
        rays = []
        for c, xn, yn in poses:
            b = c.R_wc @ np.array([xn, yn, 1.0])
            rays.append(b / np.linalg.norm(b))
        rays = np.array(rays)
        cos_mat = rays @ rays.T
        if float(np.min(cos_mat)) > np.cos(np.deg2rad(0.3)):
            return None

        # Gauss-Newton trên sai số chiếu lại
        for _ in range(5):
            JtJ = np.zeros((3, 3))
            Jtr = np.zeros(3)
            for c, xn, yn in poses:
                pc = c.R_wc.T @ (p_f - c.p_wc)
                if pc[2] <= 1e-3:
                    return None
                iz = 1.0 / pc[2]
                e = np.array([xn - pc[0] * iz, yn - pc[1] * iz])
                Jp = np.array([[iz, 0.0, -pc[0] * iz * iz], [0.0, iz, -pc[1] * iz * iz]]) @ c.R_wc.T
                JtJ += Jp.T @ Jp
                Jtr += Jp.T @ e
            try:
                delta = np.linalg.solve(JtJ + 1e-9 * np.eye(3), Jtr)
            except np.linalg.LinAlgError:
                return None
            p_f = p_f + delta
            if np.linalg.norm(delta) < 1e-6:
                break

        for c, _, _ in poses:
            if (c.R_wc.T @ (p_f - c.p_wc))[2] < 0.1:
                return None
        return p_f

    def _msckf_update(self, features: Dict[int, Dict[int, Tuple[float, float]]]) -> int:
        H_blocks, r_blocks = [], []
        n = self.state_dim
        used = 0
        for fid, obs in features.items():
            obs = {k: v for k, v in obs.items() if self._clone_index(k) is not None}
            if len(obs) < 3:
                continue
            p_f = self._triangulate(obs)
            if p_f is None:
                continue
            m = len(obs)
            H_x = np.zeros((2 * m, n), dtype=np.float64)
            H_f = np.zeros((2 * m, 3), dtype=np.float64)
            r = np.zeros(2 * m, dtype=np.float64)
            for j, (frame_id, (xn, yn)) in enumerate(obs.items()):
                idx = self._clone_index(frame_id)
                c = self.sliding_window[idx]
                pc = c.R_wc.T @ (p_f - c.p_wc)
                iz = 1.0 / pc[2]
                Jproj = np.array([[iz, 0.0, -pc[0] * iz * iz], [0.0, iz, -pc[1] * iz * iz]])
                s = self._clone_slice(idx)
                H_x[2 * j:2 * j + 2, s:s + 3] = Jproj @ skew(pc)
                H_x[2 * j:2 * j + 2, s + 3:s + 6] = -Jproj @ c.R_wc.T
                H_f[2 * j:2 * j + 2, :] = Jproj @ c.R_wc.T
                r[2 * j:2 * j + 2] = [xn - pc[0] * iz, yn - pc[1] * iz]

            # Chiếu lên left-nullspace của H_f -> loại landmark khỏi phương trình đo
            Q, _ = np.linalg.qr(H_f, mode='complete')
            A = Q[:, 3:]
            H_o = A.T @ H_x
            r_o = A.T @ r

            S = H_o @ self.P @ H_o.T + (self.sigma_norm ** 2) * np.eye(H_o.shape[0])
            try:
                gamma = float(r_o @ np.linalg.solve(S, r_o))
            except np.linalg.LinAlgError:
                continue
            if gamma > chi2_95(H_o.shape[0]):
                self.stats["msckf_rejected"] += 1
                continue
            H_blocks.append(H_o / self.sigma_norm)
            r_blocks.append(r_o / self.sigma_norm)
            self.point_cloud[fid] = p_f
            used += 1

        if H_blocks:
            self._compress_and_update(np.vstack(H_blocks), np.concatenate(r_blocks))
            self.stats["msckf_used"] += used
        return used

    def update_lost_tracks(self, lost_tracks: Dict[int, List[Tuple[float, float]]]):
        """
        Cập nhật MSCKF cho các vệt điểm vừa mất dấu.
        Quan sát được ghép với clone theo frame_id (đã lưu bởi add_observations), sửa lỗi
        lệch 1 khung của bản cũ (ghép pts[-n:] với sliding_window[-n:] trong khi clone hiện
        tại không chứa quan sát của điểm đã mất).
        """
        features = {}
        for fid, pts in lost_tracks.items():
            obs = self.feature_obs.pop(fid, None)
            if fid in self.depth_used_fids:
                self.depth_used_fids.discard(fid)
                continue   # Đã dùng trong cập nhật RGB-D -> không dùng lại
            if obs is None:
                continue
            if len(obs) >= 3:
                features[fid] = obs
        if features and len(self.sliding_window) >= 3:
            self._msckf_update(features)

    # ------------------------------------------------------------------
    # 4b. Cập nhật RGB-D (frame-to-frame, độ sâu metric)
    # ------------------------------------------------------------------
    def _rgbd_pair_update(self, pairs: List[Tuple[int, float, float, float, float, float]],
                          idx_a: int, idx_b: int) -> int:
        """
        pairs: (fid, u_a, v_a, z_a, u_b, v_b).
        Điểm 3D f_a = z_a * [xn_a, yn_a, 1] trong camera a được chiếu sang camera b:
            c = R_b^T (R_a f_a + p_a - p_b),   z_b = pi(c)
        Jacobian:  dc/dth_a = -R_b^T R_a [f_a]x,  dc/dp_a = R_b^T,
                   dc/dth_b = [c]x,               dc/dp_b = -R_b^T
        Nhiễu đo gồm nhiễu pixel ở cả 2 ảnh + nhiễu độ sâu Xtion (sigma_z ~ z^2).
        Toàn bộ được vector hoá (NumPy batch) để chạy ~1-2 ms/khung trên Jetson Nano.
        """
        if not pairs:
            return 0
        ca, cb = self.sliding_window[idx_a], self.sliding_window[idx_b]
        sa, sb = self._clone_slice(idx_a), self._clone_slice(idx_b)
        arr = np.asarray(pairs, dtype=np.float64)
        fids = arr[:, 0].astype(np.int64)
        xa = (arr[:, 1] - self.cx) / self.fx
        ya = (arr[:, 2] - self.cy) / self.fy
        za = arr[:, 3]
        xb = (arr[:, 4] - self.cx) / self.fx
        yb = (arr[:, 5] - self.cy) / self.fy

        R_bT = cb.R_wc.T
        R_ba = R_bT @ ca.R_wc
        f_a = np.column_stack([za * xa, za * ya, za])                        # (N, 3)
        c = f_a @ R_ba.T + R_bT @ (ca.p_wc - cb.p_wc)                         # (N, 3)
        ok = c[:, 2] > 0.1
        if not np.any(ok):
            return 0
        fids, xa, ya, za, xb, yb, f_a, c = fids[ok], xa[ok], ya[ok], za[ok], xb[ok], yb[ok], f_a[ok], c[ok]
        N = len(fids)

        iz = 1.0 / c[:, 2]
        Jp = np.zeros((N, 2, 3))
        Jp[:, 0, 0] = iz
        Jp[:, 1, 1] = iz
        Jp[:, 0, 2] = -c[:, 0] * iz * iz
        Jp[:, 1, 2] = -c[:, 1] * iz * iz
        r = np.column_stack([xb - c[:, 0] * iz, yb - c[:, 1] * iz])           # (N, 2)

        def skew_batch(v):
            Z = np.zeros((len(v), 3, 3))
            Z[:, 0, 1], Z[:, 0, 2] = -v[:, 2], v[:, 1]
            Z[:, 1, 0], Z[:, 1, 2] = v[:, 2], -v[:, 0]
            Z[:, 2, 0], Z[:, 2, 1] = -v[:, 1], v[:, 0]
            return Z

        Hs = np.zeros((N, 2, 12))
        Hs[:, :, 0:3] = -np.einsum('nij,jk,nkl->nil', Jp, R_ba, skew_batch(f_a))
        Hs[:, :, 3:6] = Jp @ R_bT
        Hs[:, :, 6:9] = np.einsum('nij,njk->nik', Jp, skew_batch(c))
        Hs[:, :, 9:12] = -Hs[:, :, 3:6]

        # Hiệp phương sai nhiễu đo (N, 2, 2)
        Jo = np.einsum('nij,jk->nik', Jp, R_ba)
        dfd = np.zeros((N, 3, 3))
        dfd[:, 0, 0] = za
        dfd[:, 1, 1] = za
        dfd[:, 0, 2] = xa
        dfd[:, 1, 2] = ya
        dfd[:, 2, 2] = 1.0
        Jo = Jo @ dfd
        sig_obs = np.zeros((N, 3))
        sig_obs[:, 0] = self.sigma_norm ** 2
        sig_obs[:, 1] = self.sigma_norm ** 2
        sig_obs[:, 2] = kinect_depth_sigma(za) ** 2
        Rn = np.einsum('nij,nj,nkj->nik', Jo, sig_obs, Jo)
        Rn[:, 0, 0] += self.sigma_norm ** 2
        Rn[:, 1, 1] += self.sigma_norm ** 2

        # Chi-square gating từng đặc trưng (S 2x2 nghịch đảo dạng đóng)
        cols = np.r_[sa:sa + 6, sb:sb + 6]
        P_sub = self.P[np.ix_(cols, cols)]
        S = np.einsum('nij,jk,nlk->nil', Hs, P_sub, Hs) + Rn
        det = S[:, 0, 0] * S[:, 1, 1] - S[:, 0, 1] * S[:, 1, 0]
        det = np.where(np.abs(det) < 1e-30, 1e-30, det)
        gamma = (S[:, 1, 1] * r[:, 0] ** 2 - (S[:, 0, 1] + S[:, 1, 0]) * r[:, 0] * r[:, 1]
                 + S[:, 0, 0] * r[:, 1] ** 2) / det
        good = gamma < chi2_95(2)
        self.stats["rgbd_rejected"] += int(np.sum(~good))
        if not np.any(good):
            return 0
        Hs, r, Rn, fids = Hs[good], r[good], Rn[good], fids[good]

        # Whitening bằng Cholesky 2x2 dạng đóng: L = [[l11,0],[l21,l22]]
        l11 = np.sqrt(Rn[:, 0, 0])
        l21 = Rn[:, 1, 0] / l11
        l22 = np.sqrt(np.maximum(Rn[:, 1, 1] - l21 ** 2, 1e-30))
        Linv = np.zeros_like(Rn)
        Linv[:, 0, 0] = 1.0 / l11
        Linv[:, 1, 1] = 1.0 / l22
        Linv[:, 1, 0] = -l21 / (l11 * l22)
        Hw = np.einsum('nij,njk->nik', Linv, Hs).reshape(-1, 12)
        rw = np.einsum('nij,nj->ni', Linv, r).reshape(-1)

        Hfull = np.zeros((Hw.shape[0], self.state_dim), dtype=np.float64)
        Hfull[:, sa:sa + 6] = Hw[:, 0:6]
        Hfull[:, sb:sb + 6] = Hw[:, 6:12]
        self._compress_and_update(Hfull, rw)
        self.depth_used_fids.update(int(f) for f in fids)
        self.stats["rgbd_used"] += len(fids)
        return len(fids)

    def update_rgbd_pnp(self, current_features: Dict[int, Tuple[float, float]], depth_map: np.ndarray, timestamp: float, has_real_imu: bool = True):
        """
        Cập nhật thị giác RGB-D mỗi khung hình (gọi SAU augment_camera_state):
        1. Ghi nhận quan sát của clone mới (cho MSCKF multi-state update).
        2. Phát hiện đứng yên bằng quang sai trung vị (Visual ZUPT).
        3. PnP RANSAC: loại outlier; ở chế độ Pure VO còn dùng làm dự đoán chuyển động.
        4. Cập nhật EKF bằng ràng buộc chiếu lại có độ sâu metric giữa clone k-1 và k.
        """
        self.add_observations(current_features)

        if not current_features:
            self.is_stationary = True
            self.prev_rgbd_features.clear()
            self.last_frame_time = timestamp
            return

        idx_b = len(self.sliding_window) - 1
        idx_a = self._clone_index(self.prev_rgbd_frame_id) if self.prev_rgbd_frame_id is not None else None

        common_ids = [fid for fid in current_features if fid in self.prev_rgbd_features]
        displacements = []
        cand = []
        for fid in common_ids:
            u1, v1, z1 = self.prev_rgbd_features[fid]
            u2, v2 = current_features[fid]
            displacements.append(float(np.hypot(u2 - u1, v2 - v1)))
            if z1 > 0.0:
                cand.append((fid, u1, v1, z1, u2, v2))

        # 1. Visual ZUPT (khi có IMU thật, phải được IMU xác nhận: tránh khoá nhầm lúc
        #    chuyển động chậm / đổi chiều, khi quang sai trung vị < 0.85 px nhưng vẫn đang di chuyển)
        if len(displacements) >= 8:
            visual_still = float(np.median(displacements)) < 0.85
            imu_still = self.imu_is_still() if has_real_imu else None
            self.is_stationary = visual_still and (imu_still is None or imu_still)
        elif len(displacements) > 0:
            self.is_stationary = False

        # 2. PnP RANSAC: lọc outlier + dự đoán chuyển động khi không có IMU
        if len(cand) >= 6 and idx_a is not None and idx_b >= 0 and idx_a != idx_b:
            obj = np.array([[(c[1] - self.cx) * c[3] / self.fx, (c[2] - self.cy) * c[3] / self.fy, c[3]] for c in cand], dtype=np.float64)
            img = np.array([[c[4], c[5]] for c in cand], dtype=np.float64)
            inlier_mask = np.ones(len(cand), dtype=bool)
            try:
                ok, rvec, tvec, inliers = cv2.solvePnPRansac(
                    obj.reshape(-1, 1, 3), img.reshape(-1, 1, 2), self.K, None,
                    iterationsCount=60, reprojectionError=3.0, confidence=0.99,
                    flags=cv2.SOLVEPNP_ITERATIVE)
                if ok and inliers is not None and len(inliers) >= 6:
                    inlier_mask[:] = False
                    inlier_mask[inliers.reshape(-1)] = True
                    R_ba_pnp, _ = cv2.Rodrigues(rvec)
                    t_ba_pnp = tvec.reshape(3)
                    if not has_real_imu and not self.is_stationary and np.linalg.norm(t_ba_pnp) < 0.5:
                        # Dự đoán (mean) theo PnP cho Pure VO: T_wb = T_wa * T_ab
                        ca = self.sliding_window[idx_a]
                        R_wb = ca.R_wc @ R_ba_pnp.T
                        p_wb = ca.p_wc - R_wb @ t_ba_pnp
                        cb = self.sliding_window[idx_b]
                        cb.R_wc, cb.p_wc = R_wb, p_wb
                        self.R_wi = R_wb @ self.R_ci.T
                        self.p_wi = p_wb - self.R_wi @ self.p_ci
            except cv2.error:
                pass
            cand = [c for c, keep in zip(cand, inlier_mask) if keep]

        # 3. EKF update metric RGB-D
        if self.depth_is_metric and cand and idx_a is not None and idx_a != idx_b:
            self._rgbd_pair_update(cand, idx_a, idx_b)

        if self.is_stationary:
            self._update_zero_velocity()

        # Cập nhật vị trí quỹ đạo của khung hiện tại theo trạng thái đã hiệu chỉnh
        if self.sliding_window:
            self.trajectory[-1] = self.sliding_window[-1].p_wc.copy()

        # 4. Lưu đặc trưng có độ sâu bền vững cho khung kế tiếp
        self.prev_rgbd_features.clear()
        ids = list(current_features.keys())
        uv = np.array([current_features[f] for f in ids], dtype=np.float64)
        zs = lookup_depth_batch(depth_map, uv, self.min_depth, self.max_depth) if depth_map is not None else np.zeros(len(ids))
        self._last_depth_cache = (id(depth_map), dict(zip(ids, zs)))
        for fid, (u, v), z in zip(ids, uv, zs):
            self.prev_rgbd_features[fid] = (float(u), float(v), float(z))
        self.prev_rgbd_frame_id = self.sliding_window[-1].frame_id if self.sliding_window else None
        self.last_frame_time = timestamp

    def update_rgbd_features(self, current_features: Dict[int, Tuple[float, float]], depth_map: np.ndarray, timestamp: float):
        """Khởi tạo trực tiếp Landmark 3D (hiển thị) theo thang đo mét thực của cảm biến RGB-D."""
        if depth_map is None or len(current_features) == 0:
            return
        R_wc = self.R_wi @ self.R_ci
        p_wc = self.p_wi + self.R_wi @ self.p_ci
        ids = list(current_features.keys())
        uv = np.array([current_features[f] for f in ids], dtype=np.float64)
        cache = getattr(self, "_last_depth_cache", None)
        if cache is not None and cache[0] == id(depth_map) and all(f in cache[1] for f in ids):
            zs = np.array([cache[1][f] for f in ids])
        else:
            zs = lookup_depth_batch(depth_map, uv, self.min_depth, self.max_depth)
        good = zs > 0.0
        if np.any(good):
            z = zs[good]
            pc = np.column_stack([(uv[good, 0] - self.cx) * z / self.fx, (uv[good, 1] - self.cy) * z / self.fy, z])
            pw = pc @ R_wc.T + p_wc
            for fid, p in zip(np.array(ids)[good], pw):
                self.point_cloud[int(fid)] = p
        # Giới hạn bộ nhớ của landmark tức thời
        if len(self.point_cloud) > 5000:
            for k in list(self.point_cloud.keys())[:len(self.point_cloud) - 5000]:
                del self.point_cloud[k]

    def sample_dense_point_cloud(self, depth_map: np.ndarray, step: int = 20) -> np.ndarray:
        """Lấy mẫu lưới đều trên bản đồ chiều sâu để tái tạo đám mây điểm 3D."""
        if depth_map is None:
            return np.empty((0, 3), dtype=np.float64)

        h, w = depth_map.shape[:2]
        R_wc = self.R_wi @ self.R_ci
        p_wc = self.p_wi + self.R_wi @ self.p_ci

        ys, xs = np.mgrid[0:h:step, 0:w:step]
        z_vals = depth_map[ys, xs]
        valid = (z_vals >= self.min_depth) & (z_vals <= self.max_depth)
        if not np.any(valid):
            return np.empty((0, 3), dtype=np.float64)

        u_valid = xs[valid]
        v_valid = ys[valid]
        z_valid = z_vals[valid]
        pts_c = np.column_stack([(u_valid - self.cx) * z_valid / self.fx,
                                 (v_valid - self.cy) * z_valid / self.fy,
                                 z_valid])
        return (R_wc @ pts_c.T).T + p_wc

    def get_point_world_coord(self, u: float, v: float, depth_map: np.ndarray) -> Optional[Tuple[float, float, float, float]]:
        """
        Tọa độ 3D trong World Frame của điểm ảnh (u, v): (X_w, Y_w, Z_w, distance) hoặc None.
            P_c = [(u - cx)*Z/fx, (v - cy)*Z/fy, Z]^T ;  P_w = R_wc * P_c + p_wc
        Độ sâu lấy theo trung vị cửa sổ 5x5 (bền với lỗ/biên của structured-light).
        """
        if depth_map is None:
            return None
        z = lookup_depth(depth_map, u, v, 0.3, 5.0)
        if z <= 0.0:
            return None
        R_wc = self.R_wi @ self.R_ci
        p_wc = self.p_wi + self.R_wi @ self.p_ci
        p_c = np.array([(float(u) - self.cx) * z / self.fx, (float(v) - self.cy) * z / self.fy, z], dtype=np.float64)
        p_w = R_wc @ p_c + p_wc
        return (float(p_w[0]), float(p_w[1]), float(p_w[2]), float(np.linalg.norm(p_c)))

    def accumulate_dense_map(self, depth_map: np.ndarray, step: int = 20):
        """Tích lũy đám mây điểm 3D vào Global Voxel Map."""
        if depth_map is None or self.global_pts_count >= self.max_global_voxels:
            return

        self.frame_accum_counter += 1
        dist_moved = float(np.linalg.norm(self.p_wi - self.last_map_pos))
        if self.global_pts_count > 0 and (self.is_stationary or dist_moved < 0.04):
            return

        self.last_map_pos = self.p_wi.copy()
        pts_w = self.sample_dense_point_cloud(depth_map, step=step)
        if len(pts_w) == 0:
            return

        v_coords = np.floor(pts_w / self.voxel_size).astype(np.int32)
        for i in range(len(pts_w)):
            key = (int(v_coords[i, 0]), int(v_coords[i, 1]), int(v_coords[i, 2]))
            if key not in self.voxel_set:
                if self.global_pts_count >= self.max_global_voxels:
                    break
                self.voxel_set.add(key)
                self.global_pts[self.global_pts_count] = pts_w[i]
                self.global_pts_count += 1

    def clear_map(self):
        """Xoá bản đồ 3D tích luỹ (phím 'C')."""
        self.point_cloud.clear()
        self.voxel_set.clear()
        self.global_pts_count = 0
        self.last_map_pos = np.array([1e9, 1e9, 1e9])
        self.trajectory = [self.p_wi + self.R_wi @ self.p_ci]

    @property
    def global_map(self):
        """Tương thích ngược cho các hàm kiểm tra kích thước bản đồ toàn cục."""
        return self.voxel_set

    def get_6dof_pose(self) -> Dict[str, float]:
        """Tư thế 6-DoF hiện tại (vị trí IMU trong World + góc Euler)."""
        roll, pitch, yaw = R.from_matrix(self.R_wi).as_euler('xyz', degrees=True)
        return {
            "x": float(self.p_wi[0]),
            "y": float(self.p_wi[1]),
            "z": float(self.p_wi[2]),
            "roll": float(roll),
            "pitch": float(pitch),
            "yaw": float(yaw),
            "vx": float(self.v_wi[0]),
            "vy": float(self.v_wi[1]),
            "vz": float(self.v_wi[2])
        }

    def get_point_cloud_numpy(self) -> np.ndarray:
        if self.global_pts_count > 0:
            return self.global_pts[:self.global_pts_count]
        if self.point_cloud:
            return np.array(list(self.point_cloud.values()), dtype=np.float32)
        return np.empty((0, 3), dtype=np.float32)

    def get_trajectory_numpy(self) -> np.ndarray:
        if not self.trajectory:
            return np.empty((0, 3), dtype=np.float64)
        return np.array(self.trajectory, dtype=np.float64)
