"""
Kiểm thử định lượng bộ lọc MSCKF với dữ liệu tổng hợp có ground-truth:
- Quỹ đạo 6-DoF giải tích, IMU tổng hợp (có bias + nhiễu), camera RGB-D nhìn về phía trước.
- So sánh sai số vị trí / hướng của MSCKF với ngưỡng chấp nhận.
"""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from vio_system.msckf import MSCKF, so3_exp, so3_log, R  # noqa: E402

# Camera quang học (x phải, y xuống, z trước) -> IMU FLU (x trước, y trái, z lên)
R_CI_FORWARD_FLU = np.array([[0.0, 0.0, 1.0],
                             [-1.0, 0.0, 0.0],
                             [0.0, -1.0, 0.0]])
P_CI = np.array([0.05, 0.0, 0.02])
G = np.array([0.0, 0.0, -9.80665])
W, H = 640, 480
FX = FY = 525.0
CX, CY = 319.5, 239.5


def gt_pose(t):
    p = np.array([0.4 * np.sin(0.6 * t), 0.3 * np.sin(0.45 * t), 0.1 * np.sin(0.9 * t)])
    rpy = np.array([0.05 * np.sin(0.7 * t), 0.06 * np.sin(0.5 * t), 0.35 * np.sin(0.4 * t)])
    return p, R.from_euler('xyz', rpy).as_matrix()


def gt_imu(t, eps=1e-3):
    p0, R0 = gt_pose(t - eps)
    p1, R1 = gt_pose(t)
    p2, R2 = gt_pose(t + eps)
    acc_w = (p2 - 2 * p1 + p0) / eps ** 2
    omega = so3_log(R1.T @ R2) / eps
    f_b = R1.T @ (acc_w - G)
    return f_b, omega


def make_landmarks(rng, n=600):
    # Tường phía trước (x = 2.5..3.5 m) và hai bên
    pts = np.column_stack([rng.uniform(1.8, 3.4, n), rng.uniform(-2.0, 2.0, n), rng.uniform(-1.0, 1.5, n)])
    return pts


def render(lms, R_wc, p_wc, rng, pix_noise=0.5):
    pc = (R_wc.T @ (lms - p_wc).T).T
    feats = {}
    depth = np.zeros((H, W), dtype=np.float32)
    for i, (x, y, z) in enumerate(pc):
        if z < 0.3:
            continue
        u = FX * x / z + CX
        v = FY * y / z + CY
        if 15 <= u < W - 15 and 15 <= v < H - 15:
            iu, iv = int(round(u)), int(round(v))
            depth[iv - 2:iv + 3, iu - 2:iu + 3] = z
            feats[i] = (u + rng.normal(0, pix_noise), v + rng.normal(0, pix_noise))
    # Nhiễu độ sâu kiểu structured-light
    noise = rng.normal(0, 1, depth.shape).astype(np.float32) * (0.0012 + 0.0019 * (depth - 0.4) ** 2)
    depth = np.where(depth > 0, depth + noise, 0.0).astype(np.float32)
    return feats, depth


def run_sim(imu_rate=100.0, duration=8.0, use_rpy=True, seed=0):
    rng = np.random.default_rng(seed)
    lms = make_landmarks(rng)
    bg_true = np.array([0.004, -0.003, 0.002])
    ba_true = np.array([0.05, -0.04, 0.03])

    filt = MSCKF(max_window_size=8, fx=FX, fy=FY, cx=CX, cy=CY,
                 extrinsic_p=P_CI, extrinsic_R=R_CI_FORWARD_FLU)
    p0, R0 = gt_pose(0.0)
    filt.p_wi = p0.copy()
    filt.R_wi = R0.copy()
    _, w0 = gt_imu(0.0)
    p_eps, _ = gt_pose(1e-4)
    filt.v_wi = (p_eps - p0) / 1e-4
    filt._initialized_attitude = True
    filt.is_stationary = False
    filt.last_imu_time = 0.0

    cam_dt = 1.0 / 30.0
    imu_dt = 1.0 / imu_rate
    t_imu = 0.0
    acc, gyr = gt_imu(0.0)
    errs_p, errs_r = [], []
    t = cam_dt
    while t <= duration:
        while t_imu + imu_dt <= t + 1e-9:
            t_imu += imu_dt
            f_b, w_b = gt_imu(t_imu)
            acc = f_b + ba_true + rng.normal(0, 0.02, 3)
            gyr = w_b + bg_true + rng.normal(0, 0.002, 3)
            # Mô phỏng định dạng UART của firmware (làm tròn 2 chữ số m/s², 0.1 °/s)
            acc = np.round(acc, 2)
            gyr = np.deg2rad(np.round(np.rad2deg(gyr), 1))
            rpy = None
            if use_rpy:
                _, Rt = gt_pose(t_imu)
                rpy = np.rad2deg(R.from_matrix(Rt @ so3_exp(rng.normal(0, np.deg2rad(0.5), 3))).as_euler('xyz'))
            filt.propagate_imu(acc, gyr, t_imu, rpy_deg=rpy)
        # Đưa trạng thái tới đúng thời điểm khung hình
        filt.propagate_imu(acc, gyr, t)

        filt.augment_camera_state(t)
        p_i, R_i = gt_pose(t)
        R_wc = R_i @ R_CI_FORWARD_FLU
        p_wc = p_i + R_i @ P_CI
        feats, depth = render(lms, R_wc, p_wc, rng)
        filt.update_rgbd_pnp(feats, depth, t, has_real_imu=True)

        errs_p.append(np.linalg.norm(filt.p_wi - p_i))
        errs_r.append(np.rad2deg(np.linalg.norm(so3_log(R_i.T @ filt.R_wi))))
        t += cam_dt
    return np.array(errs_p), np.array(errs_r), filt


def test_msckf_tracks_ground_truth_100hz():
    ep, er, filt = run_sim(imu_rate=100.0)
    print(f"100Hz: RMSE pos={np.sqrt(np.mean(ep**2)):.4f} m, max={ep.max():.4f}; rot max={er.max():.3f} deg; stats={filt.stats}")
    assert np.sqrt(np.mean(ep ** 2)) < 0.03
    assert er.max() < 1.5
    assert filt.stats["rgbd_used"] > 1000


def test_msckf_tracks_ground_truth_20hz_firmware_rate():
    # Firmware hiện tại chỉ phát gói PX4_EKF ở 20 Hz
    ep, er, filt = run_sim(imu_rate=20.0)
    print(f"20Hz: RMSE pos={np.sqrt(np.mean(ep**2)):.4f} m, max={ep.max():.4f}; rot max={er.max():.3f} deg")
    assert np.sqrt(np.mean(ep ** 2)) < 0.05
    assert er.max() < 2.0


def test_msckf_tracks_ground_truth_50hz_esp32c6_xsens():
    # Firmware firmware/esp32c6 (chỉ đọc Xsens) phát 50 Hz
    ep, er, _ = run_sim(imu_rate=50.0)
    print(f"50Hz: RMSE pos={np.sqrt(np.mean(ep**2)):.4f} m, max={ep.max():.4f}; rot max={er.max():.3f} deg")
    assert np.sqrt(np.mean(ep ** 2)) < 0.03
    assert er.max() < 1.5


def test_msckf_without_rpy_attitude():
    ep, er, _ = run_sim(imu_rate=100.0, use_rpy=False, seed=3)
    print(f"no-RPY: RMSE pos={np.sqrt(np.mean(ep**2)):.4f} m; rot max={er.max():.3f} deg")
    assert np.sqrt(np.mean(ep ** 2)) < 0.05
    assert er.max() < 2.0


def test_covariance_stays_symmetric_psd():
    _, _, filt = run_sim(imu_rate=50.0, duration=3.0)
    assert np.allclose(filt.P, filt.P.T, atol=1e-9)
    assert np.min(np.linalg.eigvalsh(filt.P)) > -1e-9
    assert filt.P.shape[0] == 15 + 6 * len(filt.sliding_window)


def test_msckf_nullspace_update_with_no_depth():
    """Không có độ sâu (vd. vật ở xa > 3.5 m): chỉ còn cập nhật MSCKF multi-state."""
    rng = np.random.default_rng(1)
    lms = make_landmarks(rng)
    filt = MSCKF(fx=FX, fy=FY, cx=CX, cy=CY, extrinsic_p=P_CI, extrinsic_R=R_CI_FORWARD_FLU)
    p0, R0 = gt_pose(0.0)
    filt.p_wi, filt.R_wi = p0.copy(), R0.copy()
    filt.v_wi = (gt_pose(1e-4)[0] - p0) / 1e-4
    filt._initialized_attitude = True
    filt.is_stationary = False
    filt.last_imu_time = 0.0
    t_imu, t = 0.0, 1.0 / 30.0
    prev_ids = set()
    while t <= 4.0:
        while t_imu + 0.01 <= t + 1e-9:
            t_imu += 0.01
            f_b, w_b = gt_imu(t_imu)
            filt.propagate_imu(f_b + rng.normal(0, 0.02, 3), w_b + rng.normal(0, 0.002, 3), t_imu)
        filt.augment_camera_state(t)
        p_i, R_i = gt_pose(t)
        feats, _ = render(lms, R_i @ R_CI_FORWARD_FLU, p_i + R_i @ P_CI, rng)
        # Giới hạn độ dài track ~6 khung để sinh "lost tracks"
        k = int(round(t * 30))
        feats = {fid: uv for fid, uv in feats.items() if (fid + k) % 7 != 0}
        lost = {fid: [] for fid in prev_ids - set(feats)}
        filt.update_rgbd_pnp(feats, None, t, has_real_imu=True)
        filt.update_lost_tracks(lost)
        prev_ids = set(feats)
        t += 1.0 / 30.0
    err = np.linalg.norm(filt.p_wi - gt_pose(t - 1.0 / 30.0)[0])
    print(f"no-depth MSCKF: final pos err={err:.4f} m stats={filt.stats}")
    assert filt.stats["msckf_used"] > 100
    assert err < 0.25


if __name__ == "__main__":
    test_msckf_tracks_ground_truth_100hz()
    test_msckf_tracks_ground_truth_20hz_firmware_rate()
    test_msckf_without_rpy_attitude()
    test_covariance_stays_symmetric_psd()
    test_msckf_nullspace_update_with_no_depth()
