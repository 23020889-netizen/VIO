"""
ISILAB VIO System - Main MSCKF Execution Engine
Section 2.1: Visual-Inertial Odometry (MSCKF / OpenVINS Approach)

Pipelines:
1. IMU Integration: 200Hz Accel/Gyro telemetry from ESP32-C6 over COM port.
2. Visual Frontend: 30 FPS USB Camera with KLT Feature Tracking and Outlier Rejection.
3. Filtering Backend: MSCKF Error-State Kalman Filter with Nullspace Residual Projection.
4. Visualization & Output:
   - Output 1: Real-time 3D Sparse Point Cloud & Trajectory Viewer.
   - Output 2: Real-time 6-DoF Pose Coordinates (X, Y, Z, Roll, Pitch, Yaw).
"""

import sys
import os
import time
import argparse
import numpy as np
import cv2

if hasattr(sys.stdout, 'reconfigure'):
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except Exception:
        pass

from vio_system.imu_stream import ImuStream
from vio_system.feature_tracker import FeatureTracker
from vio_system.msckf import MSCKF
from vio_system.visualizer import VioVisualizer
from vio_system.xtion_rgbd import XtionRgbdCamera
from vio_system.web_streamer import VioWebStreamer, get_local_ip_addresses



def save_point_cloud_ply(filename: str, points: np.ndarray):
    """Lưu đám mây điểm 3D sang định dạng chuẩn PLY (mở được bằng MeshLab, CloudCompare, Blender)."""
    if len(points) == 0:
        return
    with open(filename, 'w', encoding='utf-8') as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write(f"element vertex {len(points)}\n")
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
        f.write("end_header\n")
        for pt in points:
            f.write(f"{pt[0]:.4f} {pt[1]:.4f} {pt[2]:.4f} 0 255 128\n")
    print(f"[VIO_EXPORT] Saved {len(points)} 3D points to: {filename}")


def save_trajectory_csv(filename: str, trajectory: np.ndarray):
    """Lưu đường vết quỹ đạo 6-DoF sang file CSV."""
    if len(trajectory) == 0:
        return
    np.savetxt(filename, trajectory, delimiter=',', header='X_meter,Y_meter,Z_meter', comments='')
    print(f"[VIO_EXPORT] Saved {len(trajectory)} trajectory points to: {filename}")


# Xoay ngoại tham Camera(quang học: x phải, y xuống, z trước) -> IMU, p_I = R_ci * p_C + p_ci
CAM_IMU_ROTATION_PRESETS = {
    # Giữ hành vi cũ: trục camera trùng trục IMU (chỉ đúng nếu camera nhìn THẲNG LÊN so với IMU)
    "identity": np.eye(3),
    # Camera nhìn về trước, IMU đặt phẳng hệ FLU (x trước, y trái, z lên) - kiểu lắp UAV phổ biến
    "forward_flu": np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]),
    # Camera nhìn về trước, IMU hệ FRD (x trước, y phải, z xuống) - chuẩn PX4/NED
    "forward_frd": np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]]),
}


def resolve_cam_imu_rotation(preset: str = "identity", rpy_deg=None) -> np.ndarray:
    """Ma trận R_ci từ preset hoặc góc (roll, pitch, yaw) độ - ưu tiên góc hiệu chuẩn (Kalibr)."""
    if rpy_deg is not None:
        from vio_system.msckf import R as _Rot
        return _Rot.from_euler('xyz', np.asarray(rpy_deg, dtype=np.float64), degrees=True).as_matrix()
    return CAM_IMU_ROTATION_PRESETS[preset].copy()


def run_vio_pipeline(camera_id: int = 0, port: str = None, baudrate: int = 115200, max_features: int = 120,
                     openni2_dir: str = None, min_depth: float = 0.5, max_depth: float = 3.5,
                     extrinsic_x: float = 0.08, extrinsic_y: float = 0.0, extrinsic_z: float = 0.0,
                     voxel_size: float = 0.04, allow_webcam: bool = True, mode: str = "auto",
                     headless: bool = False, web: bool = True, web_port: int = 8080,
                     imu_source: str = "auto", detector: str = "gftt", detector_model: str = None,
                     cam_imu_preset: str = "identity", extrinsic_rpy=None, intrinsics=None,
                     resolution: str = "vga", threaded_camera: bool = False, profile: bool = False,
                     fast_klt: bool = False, map_step: int = 20):
    print("=" * 70)
    print("   ISILAB - HE THONG DINH VI QUAN TINH THI GIAC VIO (MSCKF)")
    print(f"   Che do Camera: {mode.upper()} | IMU: ESP32-C6 Xsens MTi-3 (nguon: {imu_source})")
    print(f"   Cau hinh Extrinsic: Lech truc X = {extrinsic_x:+.3f} m (Y={extrinsic_y:+.3f}, Z={extrinsic_z:+.3f})")
    print("=" * 70)

    # 1. Khởi tạo IMU Stream
    print(f"[STEP 1/4] Khoi tao bo thu nhan IMU (Baudrate {baudrate})...")
    imu = ImuStream(port=port, baudrate=baudrate, source=imu_source)
    imu.start()

    # 2. Khởi tạo Camera RGB-D (Asus Xtion Pro hoặc OpenCV + AI Depth)
    print(f"[STEP 2/4] Khoi tao Camera RGB-D (ID {camera_id}, Mode '{mode}')...")
    camera = XtionRgbdCamera(camera_id=camera_id, openni2_dir=openni2_dir, min_depth=min_depth, max_depth=max_depth,
                             allow_webcam=allow_webcam, mode=mode, resolution=resolution,
                             threaded=threaded_camera, make_depth_vis=(not headless) or web)
    camera.start()
    if intrinsics is not None:
        camera.set_intrinsics(*intrinsics)
    if not camera.depth_is_metric:
        print("[WARN] Do sau tu MiDaS la do sau TUONG DOI: tat cap nhat metric RGB-D trong bo loc. "
              "Thang do vi tri chi dung khi co IMU that.")
    cam_name = "OpenCV (AI-Depth)" if camera.backend_mode == "UVC_OPENCV" else "Asus Xtion Pro"
    print(f"[INFO] Camera san sang: {camera.width}x{camera.height} | Backend: {camera.backend_mode} ({cam_name})")

    # 3. Khởi tạo KLT Tracker & MSCKF Core với Extrinsics dọc theo trục X
    print("[STEP 3/4] Khoi tao KLT Feature Tracker & Bo loc MSCKF...")
    min_dist = 20 if camera.width >= 640 else 10
    klt_kwargs = dict(lk_win=15, lk_levels=2, fb_check=False, redetect_ratio=0.7, detect_every=10) if fast_klt else {}
    if camera.width < 640:
        klt_kwargs.setdefault("lk_win", 15)
        klt_kwargs.setdefault("lk_levels", 2)
    tracker = FeatureTracker(max_features=max_features, grid_rows=4, grid_cols=6,
                             detector=detector, detector_model=detector_model, min_distance=min_dist, **klt_kwargs)
    if klt_kwargs:
        print(f"[INFO] KLT toi uu Jetson: {klt_kwargs}")
    print(f"[INFO] Bo phat hien diem dac trung: {tracker.detector_name.upper()}")
    R_ci = resolve_cam_imu_rotation(cam_imu_preset, extrinsic_rpy)
    if extrinsic_rpy is None and cam_imu_preset == "identity" and port not in ("none", "no_imu", "pure_vo"):
        print("[WARN] Extrinsic xoay Camera->IMU dang la IDENTITY (truc quang hoc z = truc z IMU). "
              "Neu camera nhin ve phia truoc, dung --cam-imu-preset forward_flu hoac --extrinsic-rpy tu Kalibr.")
    msckf = MSCKF(
        max_window_size=8,
        fx=camera.fx, fy=camera.fy, cx=camera.cx, cy=camera.cy,
        extrinsic_p=np.array([extrinsic_x, extrinsic_y, extrinsic_z], dtype=np.float64),
        extrinsic_R=R_ci,
        voxel_size=voxel_size, min_depth=min_depth, max_depth=max_depth,
        depth_is_metric=camera.depth_is_metric
    )
    
    # 4. Khởi tạo Visualizer Dashboard & Môi trường hiển thị
    print("[STEP 4/4] Khoi dong Dashboard truc quan hoa 3D thoi gian thuc...")
    visualizer = VioVisualizer(width=1280, height=540)
    
    # Tự động phát hiện màn hình đồ họa (X11 Display trên Linux)
    has_display = not headless
    if has_display and sys.platform.startswith('linux'):
        display_env = os.environ.get('DISPLAY')
        if not display_env:
            print("[DISPLAY] Khong tim thay bien DISPLAY (Phien SSH). Tu dong chay che do HEADLESS!")
            has_display = False

    window_name = f"ISILAB VIO - {cam_name} RGB-D & MSCKF 6-DoF Pose"
    if has_display:
        try:
            cv2.namedWindow(window_name, cv2.WINDOW_AUTOSIZE)
            cv2.setMouseCallback(window_name, visualizer.on_mouse)
            print("-" * 70)
            print("   [DIEU KHIEN CUA SO X11]:")
            print("   - Nhap chuot trai tren Panel 1 (Camera): Chon diem bat ky de xem toa do 3D trong ban do")
            print("   - Nhap va keo chuot trai tren Panel 2 (3D): Xoay goc nhin 3D khong gian")
            print("   - Cuon chuot tren Panel 2: Phong to / Thu nho (Zoom In / Out)")
            print("   - Phim 'R': Dat lai goc nhin 3D mac dinh (Reset View)")
            print("   - Phim 'S': Xuat file Point Cloud (PLY) va Trajectory (CSV)")
            print("   - Phim 'C': Xoa sach ban do 3D cu va can chinh lai quy dao")
            print("   - Phim 'Q' hoac 'ESC': Thoat chuong trinh")
            print("-" * 70)
        except Exception as e:
            print(f"[DISPLAY] Khong the mo cua so X11 ({e}). Tu dong chuyen sang che do HEADLESS!")
            has_display = False

    # Khởi động Web Streamer (truy cập từ xa qua trình duyệt mạng LAN/WiFi kèm bộ điều khiển góc nhìn)
    web_streamer = None
    if web:
        def handle_web_command(cmd_data):
            if isinstance(cmd_data, dict):
                if 'target_u' in cmd_data and 'target_v' in cmd_data:
                    visualizer.inspect_pixel = (int(cmd_data['target_u']), int(cmd_data['target_v']))
                if 'cmd' in cmd_data:
                    cur_pose = msckf.get_6dof_pose()
                    visualizer.set_view_preset(cmd_data['cmd'], drone_yaw=cur_pose.get('yaw', 0.0))
            elif isinstance(cmd_data, str):
                cur_pose = msckf.get_6dof_pose()
                visualizer.set_view_preset(cmd_data, drone_yaw=cur_pose.get('yaw', 0.0))

        web_streamer = VioWebStreamer(host="0.0.0.0", port=web_port, on_command=handle_web_command)
        if web_streamer.start():
            ips = get_local_ip_addresses()
            print("-" * 70)
            print("   [WEB STREAM 3D VIO LIVE]:")
            print(f"   Dashboard 3D dang phat qua HTTP tai port {web_port}:")
            for ip in ips:
                print(f"   -> http://{ip}:{web_port}")
            print("   Mo dia chi tren bang trinh duyet tren Laptop de xem 3D thoi gian thuc & tuong tac!")
            print("-" * 70)
        else:
            web_streamer = None



    last_frame_time = time.time()
    fps = 30.0
    frame_count = 0
    # Thống kê thời gian từng công đoạn (ms, cộng dồn rồi in trung bình mỗi 30 khung)
    stage_ms = {}
    def _tick(name, t0):
        t1 = time.perf_counter()
        stage_ms[name] = stage_ms.get(name, 0.0) + (t1 - t0) * 1000.0
        return t1

    try:
        while True:
            t_prof = time.perf_counter()
            ret, frame, depth_meters, depth_vis = camera.read()
            t_prof = _tick("cam_read", t_prof)
            if not ret or frame is None:
                frame = np.zeros((camera.height, camera.width, 3), dtype=np.uint8)
                depth_meters = np.zeros((camera.height, camera.width), dtype=np.float32)
                depth_vis = np.zeros((camera.height, camera.width, 3), dtype=np.uint8)
                cv2.putText(frame, "STANDBY - WAITING FOR XTION INPUT", (110, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            
            # Ưu tiên timestamp phần cứng của camera (OpenNI2) đã ánh xạ sang đồng hồ host
            cur_time = camera.last_timestamp if camera.last_timestamp is not None else time.time()
            if cur_time <= last_frame_time:
                cur_time = last_frame_time + 1e-3
            dt_frame = cur_time - last_frame_time
            if dt_frame > 0:
                fps = 0.9 * fps + 0.1 * (1.0 / dt_frame)
            
            latest_sample = imu.get_latest()
            has_real_imu = (latest_sample is not None and latest_sample.tag not in ["NO_IMU", "SIM_IMU", "DISCONNECTED", "STANDBY"])

            # --- BƯỚC 1: TRUYỀN LAN TRẠNG THÁI TỪ IMU (KÈM GÓC RPY XSENS LÀM PHÉP ĐO HƯỚNG) ---
            if has_real_imu:
                imu_samples = imu.get_between(last_frame_time, cur_time)
                for s in imu_samples:
                    msckf.propagate_imu(s.accel, s.gyro, s.timestamp, rpy_deg=s.rpy_deg)
                # Đưa trạng thái tới ĐÚNG thời điểm khung hình (giữ mẫu gần nhất - zero-order hold),
                # nếu không clone camera sẽ mang tư thế trễ tới 50 ms (IMU 20 Hz).
                last_s = imu_samples[-1] if imu_samples else latest_sample
                if last_s is not None:
                    msckf.propagate_imu(last_s.accel, last_s.gyro, cur_time)

            last_frame_time = cur_time

            # --- BƯỚC 2: STATE AUGMENTATION (TƯ THẾ CAMERA KHUNG HÌNH MỚI) ---
            msckf.augment_camera_state(cur_time)
            t_prof = _tick("imu+aug", t_prof)

            # --- BƯỚC 3: THEO DÕI ĐẶC TRƯNG THỊ GIÁC (KLT TRACKING) ---
            current_pts, lost_tracks = tracker.track(frame)
            t_prof = _tick("track", t_prof)

            # --- BƯỚC 4: CẬP NHẬT ĐO ĐẠC RGB-D & MSCKF (NULLSPACE PROJECTION) ---
            # 4.1 Cập nhật Visual Odometry RGB-D & Khóa trạng thái đứng yên (Visual ZUPT)
            msckf.update_rgbd_pnp(current_pts, depth_meters, cur_time, has_real_imu=has_real_imu)

            # 4.2 Cập nhật trực tiếp Metric Depth từ cảm biến Asus Xtion Pro
            msckf.update_rgbd_features(current_pts, depth_meters, cur_time)

            # 4.3 Cập nhật MSCKF multi-state (tam giác hoá + chiếu nullspace) cho các vệt vừa mất dấu
            if lost_tracks:
                try:
                    msckf.update_lost_tracks(lost_tracks)
                except np.linalg.LinAlgError as e:
                    print(f"[MSCKF] [WARN] Bo qua cap nhat lost-tracks: {e}")

            t_prof = _tick("filter", t_prof)
            # 4.4 Tích lũy đám mây điểm 3D toàn cục (Global Voxel Map) khi di chuyển
            msckf.accumulate_dense_map(depth_meters, step=map_step)
            t_prof = _tick("map", t_prof)

            # Vẽ các điểm đặc trưng KLT lên khung hình camera
            for fid, (px, py) in current_pts.items():
                cv2.circle(frame, (int(px), int(py)), 3, (0, 255, 0), -1, cv2.LINE_AA)
                track_history = tracker.tracks.get(fid, [])
                if len(track_history) >= 2:
                    p_prev = track_history[-2]
                    cv2.line(frame, (int(p_prev[0]), int(p_prev[1])), (int(px), int(py)), (0, 200, 255), 1, cv2.LINE_AA)

            # --- BƯỚC 5: TRÍCH XUẤT 2 KẾT QUẢ CỐT LÕI ---
            # Kết quả 2: Tọa độ 6 trục thời gian thực (X, Y, Z, Roll, Pitch, Yaw)
            pose_6dof = msckf.get_6dof_pose()
            cam_pos_3d = msckf.p_wi + msckf.R_wi @ msckf.p_ci

            # Tọa độ thực tế của điểm đang ngắm trong bản đồ 3D (World Frame)
            target_3d = msckf.get_point_world_coord(visualizer.inspect_pixel[0], visualizer.inspect_pixel[1], depth_meters)

            # Kết quả 1: Đám mây điểm 3D tích lũy toàn cục và vết quỹ đạo
            point_cloud = msckf.get_point_cloud_numpy()
            trajectory = msckf.get_trajectory_numpy()

            imu_tag = latest_sample.tag if latest_sample else "DISCONNECTED"

            # In Terminal mỗi 30 frame (khoảng 1 giây/lần) để người dùng giám sát
            frame_count += 1
            if frame_count % 30 == 0:
                mode_str = "STATIONARY" if msckf.is_stationary else ("VIO" if has_real_imu else "PURE_VO")
                tar_log = f"Target:[{target_3d[0]:+.2f}, {target_3d[1]:+.2f}, {target_3d[2]:+.2f}]m (d={target_3d[3]:.2f}m)" if target_3d else "Target:N/A"
                print(f"[{mode_str} 6-DoF] Pos:[{pose_6dof['x']:+5.2f}, {pose_6dof['y']:+5.2f}, {pose_6dof['z']:+5.2f}] m | "
                      f"RPY:[{pose_6dof['roll']:+5.1f}*, {pose_6dof['pitch']:+5.1f}*, {pose_6dof['yaw']:+5.1f}*] | "
                      f"{tar_log} | 3D Map: {len(point_cloud):4d} pts | FPS: {fps:.1f} | "
                      f"upd RGBD/MSCKF: {msckf.stats['rgbd_used']}/{msckf.stats['msckf_used']}")
                if profile:
                    tot = sum(stage_ms.values())
                    parts = " ".join(f"{k}={v / 30.0:.1f}" for k, v in stage_ms.items())
                    print(f"   [PROFILE ms/khung] {parts} | tong={tot / 30.0:.1f} (~{30000.0 / max(tot, 1e-3):.1f} FPS) | "
                          f"feat={len(current_pts)} | cam_drop={getattr(camera, 'frames_dropped', 0)}")
                stage_ms.clear()

            t_prof = _tick("pose+log", t_prof)
            # --- BƯỚC 6: TRUYỀN DỮ LIỆU ĐẾN WEB STREAMER & HIỂN THỊ CỬA SỔ ---
            if web_streamer is not None:
                # Cập nhật trực tiếp khung hình Camera RGB (đã có điểm đặc trưng KLT) và Xtion Depth
                web_streamer.update_frame(frame)
                if depth_vis is not None:
                    web_streamer.update_depth(depth_vis)

                # Giới hạn số điểm truyền qua HTTP JSON để giảm tải mạng và giữ 30+ FPS ổn định
                sampled_cloud = point_cloud
                if len(point_cloud) > 2500:
                    step = max(1, len(point_cloud) // 2500)
                    sampled_cloud = point_cloud[::step]

                telemetry = {
                    "pose": pose_6dof,
                    "velocity": {
                        "vx": float(msckf.v_wi[0]),
                        "vy": float(msckf.v_wi[1]),
                        "vz": float(msckf.v_wi[2])
                    },
                    "target_3d": [float(target_3d[0]), float(target_3d[1]), float(target_3d[2]), float(target_3d[3])] if target_3d else None,
                    "target_uv": list(visualizer.inspect_pixel),
                    "fps": float(fps),
                    "imu_tag": imu_tag,
                    "cam_name": cam_name,
                    "point_count": int(len(point_cloud)),
                    "trajectory": trajectory[-150:].tolist() if hasattr(trajectory, 'tolist') else list(trajectory[-150:]),
                    "point_cloud": sampled_cloud.tolist() if hasattr(sampled_cloud, 'tolist') else list(sampled_cloud)
                }
                web_streamer.update_telemetry(telemetry)

            if has_display:
                dashboard = visualizer.render(frame, pose_6dof, point_cloud, trajectory, imu_tag, fps,
                                              depth_vis=depth_vis, target_3d=target_3d, cam_pos_3d=cam_pos_3d,
                                              cam_name=cam_name)
                cv2.imshow(window_name, dashboard)

                # Kiểm tra người dùng đóng cửa sổ trực tiếp bằng nút X
                try:
                    if cv2.getWindowProperty(window_name, cv2.WND_PROP_VISIBLE) < 1:
                        print("[INFO] Nguoi dung da dong cua so hien thi.")
                        break
                except Exception:
                    pass

                key = cv2.waitKey(1) & 0xFF
                if key == ord('q') or key == 27:  # 'q' hoặc ESC
                    print("[INFO] Nguoi dung yeu cau dung chuong trinh.")
                    break
                elif key == ord('r') or key == ord('R'):
                    # Reset góc nhìn 3D
                    visualizer.cam_elev = 28.0
                    visualizer.cam_azim = -45.0
                    visualizer.cam_dist = 4.0
                    print("[INFO] Da dat lai goc nhin 3D mac dinh.")
                elif key == ord('s') or key == ord('S'):
                    # Xuất file dữ liệu
                    save_point_cloud_ply("vio_point_cloud.ply", point_cloud)
                    save_trajectory_csv("vio_trajectory_6dof.csv", trajectory)
                elif key == ord('c') or key == ord('C'):
                    # Xóa sạch dữ liệu đám mây điểm để cân chỉnh lại
                    msckf.clear_map()
                    print("[INFO] Da xoa sach ban do 3D va reset quy dao.")
            # Headless: không sleep - camera.read() đã chặn chờ khung mới (bản cũ mất 2 ms/khung)
            _tick("output", t_prof)

    except KeyboardInterrupt:
        print("\n[INFO] Nhan tin hieu ngat tu ban phim (Ctrl+C).")
    finally:
        print("[CLEANUP] Dang giai phong tai nguyen...")
        if web_streamer is not None:
            web_streamer.stop()
        camera.stop()
        imu.stop()
        if has_display:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass

        # Tự động xuất đám mây điểm và quỹ đạo khi kết thúc
        try:
            pc_final = msckf.get_point_cloud_numpy()
            traj_final = msckf.get_trajectory_numpy()
            if len(pc_final) > 0:
                save_point_cloud_ply("vio_point_cloud.ply", pc_final)
            if len(traj_final) > 0:
                save_trajectory_csv("vio_trajectory_6dof.csv", traj_final)
        except Exception:
            pass

        print("[CLEANUP] He thong VIO da dung an toan.")


def _float_list(n):
    def parse(text):
        vals = [float(x) for x in text.replace(' ', '').split(',')]
        if len(vals) != n:
            raise argparse.ArgumentTypeError(f"Can {n} gia tri, cach nhau dau phay")
        return vals
    return parse


def add_vio_upgrade_args(parser):
    """Tham số dòng lệnh dùng chung cho main_vio.py và run_vio.py."""
    parser.add_argument("--imu-source", type=str, default="auto", choices=["auto", "xsens", "px4_ekf"],
                        help="Goi IMU cho VIO: 'xsens' (6 truc Xsens thuan), 'px4_ekf' (tron Xsens+MPU), 'auto' (uu tien Xsens)")
    parser.add_argument("--detector", type=str, default="gftt", choices=["gftt", "xfeat", "auto"],
                        help="Bo phat hien diem: 'gftt' (Shi-Tomasi VINS-Mono), 'xfeat' (ONNX hoc sau), 'auto'")
    parser.add_argument("--detector-model", type=str, default=None,
                        help="Duong dan file ONNX (mac dinh models/xfeat_detector_320x224.onnx)")
    parser.add_argument("--cam-imu-preset", type=str, default="identity", choices=sorted(CAM_IMU_ROTATION_PRESETS),
                        help="Xoay ngoai tham Camera->IMU (mac dinh identity = hanh vi cu)")
    parser.add_argument("--extrinsic-rpy", type=_float_list(3), default=None,
                        help="Xoay Camera->IMU 'roll,pitch,yaw' (do) tu hieu chuan Kalibr, ghi de preset")
    parser.add_argument("--intrinsics", type=_float_list(4), default=None,
                        help="Thong so noi camera da hieu chuan 'fx,fy,cx,cy' (theo do phan giai dang dung)")
    parser.add_argument("--resolution", type=str, default="vga", choices=["vga", "qvga"],
                        help="Do phan giai Xtion: vga 640x480 (mac dinh) hoac qvga 320x240 (nhanh ~4x front-end)")
    parser.add_argument("--threaded-camera", action="store_true", default=False,
                        help="Doc camera o luong rieng (chong cheo I/O USB voi xu ly)")
    parser.add_argument("--fast-klt", action="store_true", default=False,
                        help="KLT nhe: cua so 15, 2 tang, bo kiem tra nguoc, phat hien lai khi < 70%% diem")
    parser.add_argument("--map-step", type=int, default=20, help="Buoc lay mau ban do 3D (px)")
    parser.add_argument("--profile", action="store_true", default=False,
                        help="In thoi gian tung cong doan moi 30 khung")
    parser.add_argument("--jetson", action="store_true", default=False,
                        help="Cau hinh toi uu Jetson Nano: --threaded-camera --fast-klt, features 120, headless khuyen dung")


def vio_upgrade_kwargs(args):
    jetson = getattr(args, "jetson", False)
    if jetson and getattr(args, "features", 0) > 120:
        args.features = 120
    return dict(imu_source=args.imu_source, detector=args.detector, detector_model=args.detector_model,
                cam_imu_preset=args.cam_imu_preset, extrinsic_rpy=args.extrinsic_rpy, intrinsics=args.intrinsics,
                resolution=args.resolution, threaded_camera=args.threaded_camera or jetson,
                fast_klt=args.fast_klt or jetson, profile=args.profile, map_step=args.map_step)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="ISILAB VIO System - Asus Xtion Pro RGB-D MSCKF")
    parser.add_argument("--camera", type=int, default=0, help="Camera device index (default: 0)")
    parser.add_argument("--port", type=str, default=None, help="Serial COM port for ESP32 IMU (default: auto-detect COM13)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baudrate (default: 115200)")
    parser.add_argument("--features", type=int, default=120, help="Max KLT features to track (default: 120)")
    parser.add_argument("--openni2-dir", type=str, default=None, help="Path to OpenNI2 Redist folder (containing OpenNI2.dll)")
    parser.add_argument("--min-depth", type=float, default=0.5, help="Min valid depth in meters for Asus Xtion (default: 0.5)")
    parser.add_argument("--max-depth", type=float, default=3.5, help="Max valid depth in meters for Asus Xtion (default: 3.5)")
    parser.add_argument("--extrinsic-x", type=float, default=0.08, help="IMU offset along X-axis relative to Camera in meters (default: 0.08m = 8cm)")
    parser.add_argument("--extrinsic-y", type=float, default=0.0, help="IMU offset along Y-axis in meters (default: 0.0)")
    parser.add_argument("--extrinsic-z", type=float, default=0.0, help="IMU offset along Z-axis in meters (default: 0.0)")
    parser.add_argument("--voxel-size", type=float, default=0.04, help="Voxel size in meters for 3D map accumulation (default: 0.04m = 4cm)")
    parser.add_argument("--allow-webcam", action="store_true", default=False, help="Allow fallback to laptop webcam if Asus Xtion Pro is not detected")
    parser.add_argument("--headless", action="store_true", default=False, help="Chay che do headless khong can cua so X11 (phien SSH)")
    parser.add_argument("--no-web", action="store_true", default=False, help="Tat che do phat live web stream")
    parser.add_argument("--web-port", type=int, default=8080, help="Port phat web stream (default: 8080)")
    add_vio_upgrade_args(parser)
    args = parser.parse_args()

    upg = vio_upgrade_kwargs(args)  # phai goi truoc: --jetson co the giam args.features
    run_vio_pipeline(camera_id=args.camera, port=args.port, baudrate=args.baud,
                     max_features=args.features, openni2_dir=args.openni2_dir,
                     min_depth=args.min_depth, max_depth=args.max_depth,
                     extrinsic_x=args.extrinsic_x, extrinsic_y=args.extrinsic_y, extrinsic_z=args.extrinsic_z,
                     voxel_size=args.voxel_size, allow_webcam=args.allow_webcam,
                     headless=args.headless, web=(not args.no_web), web_port=args.web_port,
                     **upg)

