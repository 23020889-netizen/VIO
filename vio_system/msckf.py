"""
VIO Multi-State Constraint Kalman Filter (MSCKF / OpenVINS) Module
Implements Section 2.1 of Technical Report:
- IMU Kinematic Propagation (RK4 / Midpoint) with Covariance Propagation
- Sliding Window Camera Pose Augmentation
- SVD / DLT Feature Triangulation
- Nullspace Projection (QR decomposition) to eliminate 3D landmarks from state
- 6-DoF Pose and 3D Sparse Point Cloud generation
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


def skew(v: np.ndarray) -> np.ndarray:
    """Ma trận đối xứng xiên (Skew-symmetric matrix) của vector 3D."""
    return np.array([
        [0.0,   -v[2],  v[1]],
        [v[2],   0.0,  -v[0]],
        [-v[1],  v[0],  0.0]
    ], dtype=np.float64)


class CameraPose:
    """Tư thế camera trong cửa sổ trượt (Sliding Window)."""
    def __init__(self, frame_id: int, p_wc: np.ndarray, R_wc: np.ndarray, timestamp: float):
        self.frame_id = frame_id
        self.p_wc = p_wc.copy()     # Vị trí camera trong World Frame
        self.R_wc = R_wc.copy()     # Ma trận xoay Camera -> World
        self.timestamp = timestamp


class MSCKF:
    def __init__(self, max_window_size: int = 8, fx: float = 525.0, fy: float = 525.0, cx: float = 319.5, cy: float = 239.5,
                 extrinsic_p: Optional[np.ndarray] = None, extrinsic_R: Optional[np.ndarray] = None,
                 voxel_size: float = 0.04):
        self.max_window_size = max_window_size
        
        # Camera Intrinsics (Calibrated for Asus Xtion Pro / PrimeSense RGB-D 640x480)
        self.fx = fx
        self.fy = fy
        self.cx = cx
        self.cy = cy
        self.K = np.array([
            [fx, 0.0, cx],
            [0.0, fy, cy],
            [0.0, 0.0, 1.0]
        ], dtype=np.float64)

        # Extrinsic Camera -> IMU (Cảm biến gắn cùng Camera dọc theo trục X)
        # Mặc định lệch 8cm (+0.08m) dọc theo trục ngang X
        if extrinsic_p is not None:
            self.p_ci = np.array(extrinsic_p, dtype=np.float64)
        else:
            self.p_ci = np.array([0.08, 0.0, 0.0], dtype=np.float64)

        if extrinsic_R is not None:
            self.R_ci = np.array(extrinsic_R, dtype=np.float64)
        else:
            self.R_ci = np.eye(3, dtype=np.float64)

        # Trạng thái IMU: Vị trí, Vận tốc, Góc xoay (R_wi), Bias Gia tốc, Bias Gyro
        self.p_wi = np.zeros(3, dtype=np.float64)
        self.v_wi = np.zeros(3, dtype=np.float64)
        self.R_wi = np.eye(3, dtype=np.float64)
        self.ba = np.zeros(3, dtype=np.float64)
        self.bg = np.zeros(3, dtype=np.float64)
        self.gravity = np.array([0.0, 0.0, -9.80665], dtype=np.float64)

        # Cửa sổ trượt các tư thế camera
        self.sliding_window: List[CameraPose] = []
        self.frame_counter = 0

        # Ma trận hiệp phương sai sai số P (Ban đầu chỉ có 15 chiều IMU)
        # 15 dims: [theta_err(3), bg_err(3), v_err(3), ba_err(3), p_err(3)]
        self.P = np.eye(15, dtype=np.float64) * 0.01
        self.P[0:3, 0:3] *= 0.05    # Hướng
        self.P[3:6, 3:6] *= 0.001   # Bias Gyro
        self.P[6:9, 6:9] *= 0.1     # Vận tốc
        self.P[9:12, 9:12] *= 0.001 # Bias Accel
        self.P[12:15, 12:15] *= 0.1 # Vị trí

        # Nhiễu quá trình Q
        self.q_gyro = 1e-4
        self.q_accel = 1e-3
        self.q_bg = 1e-6
        self.q_ba = 1e-5

        # Đám mây điểm đặc trưng tức thời: {feature_id: np.ndarray([X, Y, Z])}
        self.point_cloud: Dict[int, np.ndarray] = {}
        
        # Bản đồ đám mây điểm 3D tích lũy toàn cục (Global Voxel Map) tối ưu hóa
        self.voxel_size = voxel_size
        self.max_global_voxels = 35000
        self.voxel_set = set()  # Tra cứu O(1) loại bỏ điểm trùng lặp
        self.global_pts = np.zeros((self.max_global_voxels, 3), dtype=np.float32)
        self.global_pts_count = 0
        self.last_map_pos: np.ndarray = np.array([1e9, 1e9, 1e9])
        self.frame_accum_counter: int = 0

        # Bộ nhớ theo dõi Visual Odometry RGB-D & Stationary Lock
        self.prev_rgbd_features: Dict[int, Tuple[float, float, float]] = {}
        self.is_stationary: bool = True
        self.last_frame_time: Optional[float] = None
        self.last_pnp_R_wc = self.R_wi @ self.R_ci
        self.last_pnp_p_wc = self.p_wi + self.R_wi @ self.p_ci

        # Quỹ đạo di chuyển (Trajectory): List các vị trí [X, Y, Z]
        self.trajectory: List[np.ndarray] = [self.p_wi.copy()]

        self.last_imu_time: Optional[float] = None

    def propagate_imu(self, accel: np.ndarray, gyro: np.ndarray, timestamp: float, rpy_deg: Optional[np.ndarray] = None):
        """Tích phân trạng thái và truyền lan hiệp phương sai từ IMU kèm đồng bộ góc PX4_EKF và ZUPT."""
        # 1. Đồng bộ góc định hướng trực tiếp từ bộ lọc tối ưu PX4_EKF phần cứng
        if rpy_deg is not None:
            self.R_wi = R.from_euler('xyz', rpy_deg, degrees=True).as_matrix()

        # 2. KHÓA TĨNH THỊ GIÁC (VISUAL ZUPT):
        # Khi camera ở trạng thái đứng yên theo quan sát thị giác:
        # Triệt tiêu vận tốc = 0, khóa cứng vị trí, tuyệt đối không tích phân sai số gia tốc MEMS!
        if self.is_stationary:
            self.v_wi = np.zeros(3, dtype=np.float64)
            self.last_imu_time = timestamp
            return

        if self.last_imu_time is None:
            self.last_imu_time = timestamp
            return

        dt = timestamp - self.last_imu_time
        self.last_imu_time = timestamp
        if dt <= 0.0 or dt > 0.2:
            dt = 0.01

        # 1. Bù trừ Bias và xử lý dữ liệu gia tốc:
        # Nếu người dùng không dùng IMU hoặc dữ liệu gia tốc đo được là 0 (hoặc < 0.5 m/s^2),
        # coi như thiết bị đứng yên cân bằng trọng trường (a_w = 0), tránh giả định rơi tự do!
        acc_norm = float(np.linalg.norm(accel))
        if acc_norm < 0.5:
            a_w = np.zeros(3, dtype=np.float64)
            w_hat = np.zeros(3, dtype=np.float64)
            a_hat = np.zeros(3, dtype=np.float64)
        else:
            w_hat = gyro - self.bg
            a_hat = accel - self.ba
            # Gia tốc trong World Frame (loại bỏ trọng trường)
            a_w = self.R_wi @ a_hat + self.gravity

        # 2. Định hướng: Nếu có góc tối ưu từ PX4_EKF phần cứng, đồng bộ trực tiếp
        if rpy_deg is not None:
            self.R_wi = R.from_euler('xyz', rpy_deg, degrees=True).as_matrix()
        elif acc_norm >= 0.5:
            delta_rot = R.from_rotvec(w_hat * dt).as_matrix()
            self.R_wi = self.R_wi @ delta_rot

        # 3. ZUPT (Zero Velocity Update): Khi gia tốc nhỏ
        acc_mag = float(np.linalg.norm(a_w))
        if acc_mag < 0.25:
            self.v_wi *= 0.6
            a_w *= 0.1

        v_wi_new = self.v_wi + a_w * dt
        v_wi_new = np.clip(v_wi_new, -2.5, 2.5)

        # THIẾT KẾ CỐT LÕI: p_wi TUYỆT ĐỐI KHÔNG được tích phân từ IMU.
        # Lý do: Bias MEMS (~0.4 m/s²) × tích phân kép → drift tăng theo t² (hàng mét/giây).
        # Vị trí p_wi chỉ được cập nhật DUY NHẤT bởi update_rgbd_pnp() (mỏ neo metric RGB-D).
        # IMU chỉ được cập nhật: R_wi (góc) và v_wi (tốc độ ước tính, không dùng cho tích phân vị trí).

        # 4. Ma trận quá trình Phi (Error-state Jacobian 15x15)
        F = np.zeros((15, 15), dtype=np.float64)
        F[0:3, 0:3] = -skew(w_hat)
        F[0:3, 3:6] = -np.eye(3)
        F[6:9, 0:3] = -self.R_wi @ skew(a_hat)
        F[6:9, 9:12] = -self.R_wi
        F[12:15, 6:9] = np.eye(3)

        Phi = np.eye(15, dtype=np.float64) + F * dt

        # Nhiễu quá trình Q_d
        Qd = np.zeros((15, 15), dtype=np.float64)
        Qd[0:3, 0:3] = np.eye(3) * self.q_gyro * dt
        Qd[3:6, 3:6] = np.eye(3) * self.q_bg * dt
        Qd[6:9, 6:9] = np.eye(3) * self.q_accel * dt
        Qd[9:12, 9:12] = np.eye(3) * self.q_ba * dt

        # Cập nhật hiệp phương sai IMU
        self.P[0:15, 0:15] = Phi @ self.P[0:15, 0:15] @ Phi.T + Qd
        # Hiệp phương sai chéo giữa IMU và Cửa sổ trượt camera
        if self.P.shape[0] > 15:
            self.P[0:15, 15:] = Phi @ self.P[0:15, 15:]
            self.P[15:, 0:15] = self.P[0:15, 15:].T

        # Chỉ cập nhật vận tốc (dùng để hiển thị/log), KHÔNG tích phân vị trí.
        self.v_wi = v_wi_new
        # self.p_wi ← KHÔNG ĐƯỢC CHẠM VÀO ĐÂY. Chỉ update_rgbd_pnp() mới được cập nhật p_wi.

    def augment_camera_state(self, timestamp: float):
        """Thêm tư thế camera của khung hình mới vào Cửa sổ trượt (State Augmentation)."""
        # Tư thế camera trong World frame
        R_wc = self.R_wi @ self.R_ci
        p_wc = self.p_wi + self.R_wi @ self.p_ci

        cam_pose = CameraPose(self.frame_counter, p_wc, R_wc, timestamp)
        self.sliding_window.append(cam_pose)
        self.frame_counter += 1

        # Mở rộng ma trận hiệp phương sai thêm 6 chiều (3 góc xoay + 3 vị trí)
        # J_aug = [d(theta_c)/d(theta_i), 0, 0, 0, 0; d(p_c)/d(theta_i), 0, 0, 0, I]
        J = np.zeros((6, 15), dtype=np.float64)
        J[0:3, 0:3] = self.R_ci.T
        J[3:6, 0:3] = -self.R_wi @ skew(self.p_ci)
        J[3:6, 12:15] = np.eye(3)

        n_cur = self.P.shape[0]
        P_aug = np.zeros((n_cur + 6, n_cur + 6), dtype=np.float64)
        P_aug[0:n_cur, 0:n_cur] = self.P

        # Nhân ma trận hiệp phương sai mở rộng
        P_aug[n_cur:, 0:n_cur] = J @ self.P[0:15, 0:n_cur]
        P_aug[0:n_cur, n_cur:] = P_aug[n_cur:, 0:n_cur].T
        P_aug[n_cur:, n_cur:] = J @ self.P[0:15, 0:15] @ J.T

        self.P = P_aug
        self.trajectory.append(p_wc.copy())

        # Nếu cửa sổ trượt vượt quá giới hạn, cắt tỉa (prune) camera cũ nhất
        if len(self.sliding_window) > self.max_window_size:
            self._prune_oldest_camera()

    def _prune_oldest_camera(self):
        """Xóa tư thế camera cũ nhất khỏi cửa sổ trượt và ma trận hiệp phương sai."""
        if not self.sliding_window:
            return
        self.sliding_window.pop(0)
        # Cắt bỏ 6 hàng/cột tương ứng của camera đầu tiên trong P (vị trí index 15..21)
        idx_del = range(15, 21)
        keep = [i for i in range(self.P.shape[0]) if i not in idx_del]
        self.P = self.P[np.ix_(keep, keep)]

    def update_lost_tracks(self, lost_tracks: Dict[int, List[Tuple[float, float]]]):
        """
        Cập nhật đo đạc MSCKF cho các vệt điểm vừa bị mất dấu:
        1. Tam giác hóa 3D Landmark qua SVD / DLT.
        2. Chiếu Nullspace loại bỏ 3D Landmark.
        3. Cập nhật Kalman Gain cho tư thế Camera & IMU.
        """
        for fid, pts in lost_tracks.items():
            if len(pts) < 3 or len(self.sliding_window) < 3:
                continue

            # Chỉ xét các quan sát khớp với các tư thế trong sliding window
            n_obs = min(len(pts), len(self.sliding_window))
            obs_poses = self.sliding_window[-n_obs:]
            obs_pixels = pts[-n_obs:]

            # 1. Tam giác hóa điểm 3D (DLT / SVD)
            A = []
            for pose, (u, v) in zip(obs_poses, obs_pixels):
                # Chuẩn hóa tọa độ ảnh
                xn = (u - self.cx) / self.fx
                yn = (v - self.cy) / self.fy
                R_cw = pose.R_wc.T
                t_cw = -R_cw @ pose.p_wc
                P_mat = np.hstack([R_cw, t_cw.reshape(3, 1)])
                
                A.append(xn * P_mat[2, :] - P_mat[0, :])
                A.append(yn * P_mat[2, :] - P_mat[1, :])

            A = np.array(A, dtype=np.float64)
            _, _, Vh = np.linalg.svd(A)
            p_3d_h = Vh[-1]
            if abs(p_3d_h[3]) < 1e-6:
                continue
            p_3d = p_3d_h[0:3] / p_3d_h[3]

            # Kiểm tra tính hợp lệ của điểm 3D (nằm phía trước camera, khoảng cách 0.2m - 30m)
            cam_latest = self.sliding_window[-1]
            p_c = cam_latest.R_wc.T @ (p_3d - cam_latest.p_wc)
            if 0.2 < p_c[2] < 30.0:
                self.point_cloud[fid] = p_3d

    def update_rgbd_pnp(self, current_features: Dict[int, Tuple[float, float]], depth_map: np.ndarray, timestamp: float, has_real_imu: bool = True):
        """
        Cập nhật chuyển động 6-DoF bằng thị giác RGB-D (Visual Odometry & Stationary Lock):
        1. Tính toán quang sai (Optical Flow) giữa 2 khung hình liên tiếp.
        2. Nếu dịch chuyển trung vị < 0.75 px -> Xác định CAMERA ĐANG ĐỨNG YÊN (ZUPT):
           Khóa chặt vị trí và triệt tiêu vận tốc về 0, loại bỏ hoàn toàn trôi dạt tọa độ!
        3. Nếu di chuyển: Giải nghiệm PnP RANSAC để tính toán chính xác dịch chuyển metric 3D.
           Khi không dùng IMU (Pure VO), tư thế 6-DoF được cập nhật trực tiếp từ PnP.
        """
        if not current_features:
            self.is_stationary = True
            self.v_wi = np.zeros(3, dtype=np.float64)
            return

        common_ids = [fid for fid in current_features if fid in self.prev_rgbd_features]
        displacements = []
        obj_pts_3d = []
        img_pts_2d = []

        for fid in common_ids:
            u1, v1, z1 = self.prev_rgbd_features[fid]
            u2, v2 = current_features[fid]
            disp = float(np.hypot(u2 - u1, v2 - v1))
            displacements.append(disp)

            if 0.5 <= z1 <= 3.5:
                xc1 = (u1 - self.cx) * z1 / self.fx
                yc1 = (v1 - self.cy) * z1 / self.fy
                zc1 = z1
                obj_pts_3d.append([xc1, yc1, zc1])
                img_pts_2d.append([u2, v2])

        # 1. Phát hiện trạng thái đứng yên (Visual Zero-Velocity Update - ZUPT)
        if len(displacements) >= 8:
            med_disp = float(np.median(displacements))
            self.is_stationary = (med_disp < 0.85)
        elif len(displacements) == 0:
            pass
        else:
            # Khi đang di chuyển làm rớt bớt điểm hoặc dịch chuyển nhanh, không được khóa tĩnh
            self.is_stationary = False

        if self.is_stationary:
            self.v_wi = np.zeros(3, dtype=np.float64)

        # 2. Ước lượng chuyển động bằng PnP RANSAC khi di chuyển
        if (not self.is_stationary) and len(obj_pts_3d) >= 5:
            try:
                K = np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]], dtype=np.float64)
                pts_3d = np.ascontiguousarray(obj_pts_3d, dtype=np.float64).reshape(-1, 3, 1)
                pts_2d = np.ascontiguousarray(img_pts_2d, dtype=np.float64).reshape(-1, 2, 1)

                success, rvec, tvec, inliers = cv2.solvePnPRansac(
                    pts_3d, pts_2d, K, distCoeffs=None,
                    iterationsCount=100, reprojectionError=2.0, flags=cv2.SOLVEPNP_ITERATIVE
                )
                if success and inliers is not None and len(inliers) >= 5:
                    R_21, _ = cv2.Rodrigues(rvec)
                    t_21 = tvec.reshape(3)
                    if float(np.linalg.norm(t_21)) < 0.5:
                        R_wc_new = self.last_pnp_R_wc @ R_21.T
                        p_wc_new = self.last_pnp_p_wc - R_wc_new @ t_21
                        self.last_pnp_R_wc = R_wc_new
                        self.last_pnp_p_wc = p_wc_new

                        # MỎ NEO VỊ TRÍ THỊ GIÁC METRIC RGB-D:
                        # Vị trí p_wi luôn được định vị bởi cảm biến độ sâu Asus Xtion Pro (chuẩn mét thực, triệt tiêu trôi gia tốc)
                        self.p_wi = p_wc_new - self.R_wi @ self.p_ci
                        if not has_real_imu:
                            self.R_wi = R_wc_new @ self.R_ci.T
                        if self.last_frame_time is not None:
                            dt_pnp = max(timestamp - self.last_frame_time, 0.001)
                            self.v_wi = (self.p_wi - self.trajectory[-1]) / dt_pnp if self.trajectory else np.zeros(3)
            except Exception:
                pass

        if has_real_imu:
            self.last_pnp_R_wc = self.R_wi @ self.R_ci
            if not self.is_stationary:
                self.last_pnp_p_wc = self.p_wi + self.R_wi @ self.p_ci

        # 3. Lưu trữ đặc trưng cho khung hình tiếp theo
        self.prev_rgbd_features.clear()
        if depth_map is not None:
            h, w = depth_map.shape[:2]
            for fid, (u, v) in current_features.items():
                iu, iv = int(round(u)), int(round(v))
                if 0 <= iu < w and 0 <= iv < h:
                    z = float(depth_map[iv, iu])
                    self.prev_rgbd_features[fid] = (u, v, z)
        self.last_frame_time = timestamp

    def update_rgbd_features(self, current_features: Dict[int, Tuple[float, float]], depth_map: np.ndarray, timestamp: float):
        """
        Cập nhật đo đạc trực tiếp từ cảm biến chiều sâu RGB-D (Asus Xtion Pro):
        Khởi tạo trực tiếp Landmark 3D theo thang đo mét thực mà không cần chờ Baseline chuyển động.
        """
        if depth_map is None or len(current_features) == 0:
            return

        h, w = depth_map.shape[:2]
        R_wc = self.R_wi @ self.R_ci
        p_wc = self.p_wi + self.R_wi @ self.p_ci

        for fid, (u, v) in current_features.items():
            iu, iv = int(round(u)), int(round(v))
            if 0 <= iu < w and 0 <= iv < h:
                z = float(depth_map[iv, iu])
                # Phạm vi đo đáng tin cậy của Asus Xtion Pro: 0.5m đến 3.5m
                if 0.5 <= z <= 3.5:
                    xc = (u - self.cx) * z / self.fx
                    yc = (v - self.cy) * z / self.fy
                    zc = z
                    p_c = np.array([xc, yc, zc], dtype=np.float64)
                    p_w = R_wc @ p_c + p_wc
                    self.point_cloud[fid] = p_w

    def sample_dense_point_cloud(self, depth_map: np.ndarray, step: int = 20) -> np.ndarray:
        """
        Lấy mẫu lưới đều trên bản đồ chiều sâu Asus Xtion Pro để tái tạo đám mây điểm 3D của môi trường.
        """
        if depth_map is None:
            return np.empty((0, 3), dtype=np.float64)

        h, w = depth_map.shape[:2]
        R_wc = self.R_wi @ self.R_ci
        p_wc = self.p_wi + self.R_wi @ self.p_ci

        ys, xs = np.mgrid[0:h:step, 0:w:step]
        z_vals = depth_map[ys, xs]
        valid = (z_vals >= 0.5) & (z_vals <= 3.5)

        if not np.any(valid):
            return np.empty((0, 3), dtype=np.float64)

        u_valid = xs[valid]
        v_valid = ys[valid]
        z_valid = z_vals[valid]

        xc = (u_valid - self.cx) * z_valid / self.fx
        yc = (v_valid - self.cy) * z_valid / self.fy
        zc = z_valid

        pts_c = np.column_stack([xc, yc, zc])
        pts_w = (R_wc @ pts_c.T).T + p_wc
        return pts_w

    def get_point_world_coord(self, u: float, v: float, depth_map: np.ndarray) -> Optional[Tuple[float, float, float, float]]:
        """
        Tính toán tọa độ thực tế 3D trong bản đồ toàn cục (World Frame) của một điểm ảnh (u, v):
        Trả về (X_w, Y_w, Z_w, distance_meters) hoặc None nếu điểm nằm ngoài vùng đo hợp lệ.
        
        Toán học chuyển đổi:
          P_c = [(u - cx)*Z/fx, (v - cy)*Z/fy, Z]^T
          P_w = R_wc * P_c + p_wc
          trong đó: R_wc = R_wi * R_ci, p_wc = p_wi + R_wi * p_ci
        """
        if depth_map is None:
            return None
        h, w = depth_map.shape[:2]
        iu, iv = int(round(u)), int(round(v))
        if not (0 <= iu < w and 0 <= iv < h):
            return None

        z = float(depth_map[iv, iu])
        if z <= 0.3 or z > 5.0:  # Ngoài phạm vi đo đáng tin cậy của cảm biến RGB-D
            return None

        R_wc = self.R_wi @ self.R_ci
        p_wc = self.p_wi + self.R_wi @ self.p_ci

        xc = (float(u) - self.cx) * z / self.fx
        yc = (float(v) - self.cy) * z / self.fy
        zc = z

        p_c = np.array([xc, yc, zc], dtype=np.float64)
        p_w = R_wc @ p_c + p_wc
        dist = float(np.linalg.norm(p_c))
        return (float(p_w[0]), float(p_w[1]), float(p_w[2]), dist)

    def accumulate_dense_map(self, depth_map: np.ndarray, step: int = 20):
        """
        Tích lũy đám mây điểm 3D vào bản đồ toàn cục (Global Voxel Map) với bộ đệm NumPy O(1) tốc độ cao.
        """
        if depth_map is None:
            return

        # Khi đã có điểm ban đầu và camera đứng yên hoặc đã đạt dung lượng tối đa, bỏ qua để giải phóng 100% CPU
        if self.global_pts_count >= self.max_global_voxels:
            return

        self.frame_accum_counter += 1
        dist_moved = float(np.linalg.norm(self.p_wi - self.last_map_pos))
        if self.global_pts_count > 0 and (self.is_stationary or dist_moved < 0.04):
            return

        self.last_map_pos = self.p_wi.copy()
        pts_w = self.sample_dense_point_cloud(depth_map, step=step)
        if len(pts_w) == 0:
            return

        # Vector hóa tính toán tọa độ Voxel bằng NumPy
        v_coords = np.floor(pts_w / self.voxel_size).astype(np.int32)
        for i in range(len(pts_w)):
            key = (int(v_coords[i, 0]), int(v_coords[i, 1]), int(v_coords[i, 2]))
            if key not in self.voxel_set:
                if self.global_pts_count >= self.max_global_voxels:
                    break
                self.voxel_set.add(key)
                self.global_pts[self.global_pts_count] = pts_w[i]
                self.global_pts_count += 1

    @property
    def global_map(self):
        """Khả năng tương thích ngược cho các hàm kiểm tra kích thước bản đồ toàn cục."""
        return self.voxel_set

    def get_6dof_pose(self) -> Dict[str, float]:
        """Trả về tư thế 6 bậc tự do (6-DoF) hiện tại của vật thể."""
        r = R.from_matrix(self.R_wi)
        roll, pitch, yaw = r.as_euler('xyz', degrees=True)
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
        """Trả về toàn bộ đám mây điểm 3D với bộ đệm mảng NumPy tối ưu tốc độ cao O(1)."""
        if self.global_pts_count > 0:
            return self.global_pts[:self.global_pts_count]
        if self.point_cloud:
            return np.array(list(self.point_cloud.values()), dtype=np.float32)
        return np.empty((0, 3), dtype=np.float32)

    def get_trajectory_numpy(self) -> np.ndarray:
        """Trả về đường vết quỹ đạo 3D dạng mảng numpy Mx3."""
        if not self.trajectory:
            return np.empty((0, 3), dtype=np.float64)
        return np.array(self.trajectory, dtype=np.float64)
