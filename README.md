# ISILAB - Visual-Inertial Odometry (VIO) System
> **Dự án Nghiên cứu Mô hình hóa VIO / LIO cho Thiết bị Bay Không Người Lái (UAV)**  
> **Thuật toán cốt lõi**: Multi-State Constraint Kalman Filter (MSCKF / OpenVINS).  
> **Phần cứng**: Camera RGB-D Asus Xtion Pro + Bo mạch Dual-IMU ESP32-C6 (MPU-6050 & Xsens MTi-3).

---

## 📌 1. Cấu Trúc Thư Mục Dự Án (Project Structure)

```text
VIO/
├── docs/                                    # Tài liệu nghiên cứu & Hướng dẫn kỹ thuật phần cứng
│   ├── Bao_Cao_Mo_Hinh_Hoa_VIO_LIO_UAV.docx # Báo cáo nghiên cứu mô hình hóa VIO/LIO
│   ├── mti-1-series_DK3_user_manual.pdf     # Hướng dẫn phần cứng Xsens MTi-1 series
│   └── fig_0_Image96.jpg                    # Sơ đồ kết nối phần cứng
│
├── firmware/                                # Mã nguồn nhúng cho bo mạch vi điều khiển
│   └── dual_imu_esp32c6/                    # Firmware ESP32-C6 (Arduino / PlatformIO)
│       ├── README.md                        # Hướng dẫn chi tiết phần cứng, kết nối 2 IMU & EKF
│       ├── dual_imu_esp32c6.ino             # Chương trình điều khiển chính
│       ├── esc_pwm.cpp / .h                 # Lớp điều khiển PWM 4 động cơ ESC chuẩn PX4
│       ├── mpu6050.cpp / .h                 # Driver đọc cảm biến MPU-6050 qua I2C
│       ├── px4_ekf.cpp / .h                 # Bộ lọc ước lượng trạng thái quán tính PX4 EKF
│       └── xsens_mti.cpp / .h               # Driver đọc cảm biến Xsens MTi-3 qua UART
│
├── vio_system/                              # Thư viện thuật toán VIO MSCKF thời gian thực
│   ├── __init__.py                          # Package export
│   ├── xtion_rgbd.py                        # Driver Camera RGB-D Asus Xtion Pro (OpenNI2 / UVC AI)
│   ├── imu_stream.py                        # Thu nhận dữ liệu quán tính từ ESP32 qua Serial/COM
│   ├── feature_tracker.py                   # KLT Optical Flow + Grid Bucketing
│   ├── msckf.py                             # Bộ lọc sai số MSCKF, SVD Triangulation & Nullspace Projection
│   ├── visualizer.py                        # Dashboard hiển thị song song: Camera HUD + Đám mây điểm 3D
│   └── main_vio.py                          # Luồng điều phối chính VIO
│
├── tools/                                   # Bộ công cụ chẩn đoán, thiết lập & Mô phỏng ngoại vi
│   ├── install_xtion_jetson.sh              # Script 1-click cài đặt Driver Asus Xtion trên Jetson Nano
│   ├── setup_jetson_network.sh              # Script cấu hình IP tĩnh mạng Ethernet cho Jetson
│   ├── setup_jetson_github.sh               # Script cấu hình GitHub SSH & Credentials
│   ├── web_simulator/                       # Ứng dụng Web mô phỏng 3D WebSerial
│   │   └── imu_3d_simulator.html            # Web 3D Simulator (ESP32 + MPU6050 & Xsens)
│   └── xsens_diagnostics/                   # Script kiểm tra tín hiệu trực tiếp từ Xsens
│
├── tests/                                   # Bộ kịch bản kiểm thử tự động (TDD)
│   ├── __init__.py
│   └── test_vio_pipeline.py                 # Kiểm thử tự động chu trình tích phân VIO 30 FPS
│
├── run_vio.py                               # Điểm khởi chạy nhanh hệ thống VIO (Jetson / PC)
├── requirements.txt                         # Danh sách thư viện Python phụ thuộc
└── README.md                                # Tài liệu hướng dẫn sử dụng này
```

---

## 🤖 2. Hướng Dẫn Cài Đặt Driver Camera Asus Xtion Pro Trên Jetson Nano

Khác với Windows 11 (bị chặn bởi chính sách chữ ký driver cổ), trên **Jetson Nano (Linux Ubuntu ARM64)**, camera Asus Xtion Pro giao tiếp qua tầng **`libusb-1.0`** chuẩn người dùng (Userspace), nhận diện trực tiếp 100% không cần can thiệp nhân kernel.

### Cách 1: Chạy Script Tự Động (Khuyên dùng - 1 lệnh duy nhất)
Trong thư mục dự án `~/VIO`, bạn chỉ cần chạy lệnh sau:
```bash
sudo bash tools/install_xtion_jetson.sh
```

---

### Cách 2: Cài Đặt Từng Bước Thủ Công

#### Bước 2.1: Cài đặt các gói thư viện OpenNI2 & libusb
```bash
sudo apt-get update
sudo apt-get install -y libopenni2-dev libopenni2-0 openni2-utils libusb-1.0-0-dev
```

#### Bước 2.2: Cấu hình quyền truy cập cổng USB (Udev Rules)
Mặc định Linux chỉ cho phép quyền `root` truy cập vào cổng USB thô của PrimeSense. Bạn cần tạo quy tắc udev để user thông thường (`quanghai`) đọc được camera:

```bash
# Tạo file quy tắc udev
sudo bash -c 'cat > /etc/udev/rules.d/557-primesense-usb.rules' << 'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0601", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0600", MODE="0666", GROUP="plugdev"
EOF

# Nạp lại quy tắc udev và thêm user vào nhóm plugdev
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG plugdev $USER
```

#### Bước 2.3: Cài đặt thư viện Python OpenNI2
```bash
pip3 install primesense
```

#### Bước 2.4: Kiểm tra kết nối phần cứng camera
Cắm camera Asus Xtion Pro vào cổng USB trên Jetson Nano và gõ:
```bash
# 1. Kiểm tra camera trên danh sách USB (Mã VID: 1d27, PID: 0601):
lsusb | grep -i 1d27

# 2. Chạy ứng dụng xem thử trực tiếp cả luồng RGB & Depth của OpenNI2:
NiViewer
```
*(Nếu cửa sổ `NiViewer` hiện lên hiển thị song song ảnh màu RGB và hình ảnh độ sâu chiều sâu dạng phổ màu là camera đã hoạt động hoàn hảo 100%!)*

---

## ⚡ 3. Cài Đặt Môi Trường Python Cho Hệ Thống VIO

Trên Jetson Nano (hoặc PC), cài đặt các thư viện phụ thuộc bằng lệnh:
```bash
pip3 install -r requirements.txt
```

*(Gồm: `opencv-python`, `numpy`, `scipy`, `pyserial`, `primesense`).*

---

## 🚀 4. Khởi Chạy Hệ Thống VIO (Visual-Inertial Odometry)

### 4.1. Khởi chạy chính thức trên Jetson Nano (Asus Xtion Pro + ESP32 Dual IMU):
Cắm camera Asus Xtion Pro và bo mạch ESP32-C6 vào cổng USB của Jetson Nano (cổng Serial thường là `/dev/ttyUSB0` hoặc `/dev/ttyACM0`):

```bash
# Lệnh tiêu chuẩn (Tự động kích hoạt Web Dashboard xem 3D trực tiếp từ Laptop!):
python3 run_vio.py --mode xtion --port /dev/ttyACM0
```

> [!TIP]
> **Xem Dashboard 3D Trực Tiếp Trên Trình Duyệt Laptop (Không Cần Cắm Màn Hình Vào Jetson!):**  
> Khi chạy lệnh trên Jetson Nano qua SSH, hệ thống tự động khởi chạy Web Server phát trực tiếp luồng VIO 3D. Bạn chỉ cần mở Chrome / Edge trên laptop và truy cập:  
> 👉 `http://192.168.137.100:8080`  
> Luồng hình ảnh 30 FPS với Panel Camera HUD và Panel Đám mây điểm 3D sẽ hiển thị mượt mà theo thời gian thực!

### 4.2. Khởi chạy với màn hình HDMI cắm trực tiếp vào Jetson Nano:
Nếu bạn có cắm màn hình HDMI vào Jetson Nano và muốn hiển thị cửa sổ đồ họa OpenCV X11 trực tiếp lên màn hình đó:
```bash
DISPLAY=:0 python3 run_vio.py --mode xtion --port /dev/ttyACM0
```

### 4.3. Khởi chạy trên Máy Tính Windows (Chế độ OpenCV + AI Depth):
```powershell
python run_vio.py --mode opencv --port COM13
```

### Các tham số tùy chọn:
```bash
--mode {auto, opencv, xtion}  # Chế độ camera: 'xtion' (OpenNI2), 'opencv' (Webcam + AI Depth), 'auto' (tự động dò)
--camera <int>                 # Index camera OpenCV (mặc định: 0)
--port <str>                   # Cổng Serial của ESP32 (Linux: /dev/ttyACM0 hoặc /dev/ttyUSB0, Windows: COM13)
--baud <int>                   # Baudrate IMU (mặc định: 115200)
--headless                     # Chạy chế độ ngầm không cần X11 Display (khuyên dùng khi bay Drone tự hành)
--no-web                       # Tắt Web Server phát stream nếu muốn tiết kiệm tài nguyên tối đa
--web-port <int>               # Cổng mạng Web Streamer (mặc định: 8080)
--extrinsic-x <float>          # Khoảng cách lệch trục X giữa Camera và IMU (mặc định: 0.08m = 8cm)
--voxel-size <float>           # Kích thước voxel tích lũy bản đồ 3D (mặc định: 0.04m = 4cm)
```


---

## 🎯 5. Hai Kết Quả Đầu Ra Cốt Lõi Của Hệ Thống

1. **Biểu đồ đám mây điểm 3D thời gian thực (Real-time 3D Point Cloud Viewport)**:
   - Tích lũy không gian môi trường bằng cấu trúc Voxel Grid toàn cục.
   - Vết quỹ đạo bay 3D của drone cập nhật liên tục.
   - Hỗ trợ **nhấp và kéo chuột trái để xoay góc nhìn 3D**, cuộn chuột để Zoom.

2. **Tọa độ 6 bậc tự do của Drone / Robot (6-DoF Pose Coordinates)**:
   - Vị trí không gian 3 chiều: $X, Y, Z$ (mét).
   - Góc xoay Euler: $\text{Roll}, \text{Pitch}, \text{Yaw}$ (độ).
   - Phím tắt `S`: Xuất ngay bản đồ điểm 3D sang định dạng `.ply` (mở bằng MeshLab/Blender) và quỹ đạo bay sang `.csv`.

---

## 📘 6. Tài Liệu Firmware ESP32-C6 Dual-IMU

Chi tiết về thiết kế mạch, sơ đồ chân nối MPU-6050 qua I2C, Xsens MTi-3 qua UART, bộ lọc dung hợp PX4 EKF và phân hệ điều khiển 4 động cơ Quadcopter xem tại:  
👉 [**`firmware/dual_imu_esp32c6/README.md`**](./firmware/dual_imu_esp32c6/README.md).
---

## 🔍 7. Kiểm Tra Logic & Nâng Cấp VIO (Camera RGB-D · Xsens · Bộ lọc MSCKF)

### 7.1. Bộ lọc MSCKF (`vio_system/msckf.py`)
| Vấn đề ở bản cũ | Sửa |
|---|---|
| Không có bước cập nhật Kalman nào: `update_lost_tracks` chỉ tam giác hoá để vẽ, ma trận `P` tăng nhưng không bao giờ được dùng | Cập nhật EKF thật: (1) RGB-D frame-to-frame metric, (2) MSCKF multi-state chiếu nullspace, (3) attitude update, (4) ZUPT; Chi-square gating, nén QR, Joseph form |
| Vị trí bị **ghi đè** bởi PnP, góc bị **ghi đè** bởi RPY của PX4_EKF → IMU không đóng góp vào vị trí, hiệp phương sai sai lệch | Strapdown IMU đầy đủ (R, v, p) + PnP chỉ dùng loại outlier / dự đoán ở chế độ Pure VO |
| Quan sát lệch 1 khung khi ghép `pts[-n:]` với `sliding_window[-n:]` | Lưu quan sát theo `frame_id` của clone |
| `dt <= 0` bị gán `dt = 0.01` → tích phân thừa mẫu trùng | Bỏ qua mẫu trùng |
| Visual ZUPT khoá nhầm khi di chuyển chậm (quang sai < 0.85 px) | Phải được IMU xác nhận đứng yên (|ω| < 0.03 rad/s, ||a|−g| < 0.25 m/s²) |
| Độ sâu lấy 1 pixel (lỗ / biên vật thể) | Trung vị cửa sổ 5×5 + loại biên gián đoạn, nhiễu σz = 1.2 mm + 1.9 mm·(z−0.4)² |

Kiểm chứng trên dữ liệu tổng hợp có ground-truth (`tests/test_msckf_synthetic.py`, IMU có nhiễu + bias, làm tròn như firmware):

| | Bản cũ (IMU lý tưởng) | Bản mới |
|---|---|---|
| RMSE vị trí, IMU 100 Hz | 2.1 cm | **0.4 cm** |
| RMSE vị trí, IMU 20 Hz (firmware hiện tại) | 2.1 cm | **1.0 cm** |
| Không có độ sâu (chỉ MSCKF nullspace), 4 s | — | 3.8 cm |

Thời gian xử lý bộ lọc ~4 ms/khung (CPU x86); toàn pipeline 36 → 13.6 ms/khung sau khi vector hoá.

### 7.2. Camera RGB-D (`vio_system/xtion_rgbd.py`)
- Đồng bộ Depth-Color trước đây **không bao giờ được bật** (điều kiện đảo ngược) → nay bật thật.
- Tắt mirroring của driver PS1080 (ảnh lật ngang làm đảo hệ toạ độ).
- Dùng timestamp phần cứng (µs) của OpenNI2, ánh xạ sang đồng hồ host.
- MiDaS (chế độ webcam) cho độ sâu **tương đối** → không còn được dùng như mét thật trong bộ lọc.
- Tham số nội `--intrinsics fx,fy,cx,cy` (525 là giá trị của Kinect; nên hiệu chuẩn lại cho Xtion).

### 7.3. IMU Xsens (`vio_system/imu_stream.py`, firmware)
- `--imu-source xsens|px4_ekf|auto` (mặc định `auto` = ưu tiên gói `[Xsens]` 6 trục thuần).
- Bỏ `reset_input_buffer()` ở 512 byte (mỗi chu kỳ firmware in ~600 byte → mất mẫu liên tục).
- Đơn vị gia tốc được khoá một lần (bản cũ nhân 9.8 cho từng mẫu có |a| ∈ (0.5, 2) m/s²).
- Dò cổng: bỏ qua `/dev/ttyS*`, `/dev/ttyTHS*` của Jetson Nano, ưu tiên VID ESP32 `303A`.
- Firmware: chỉ in `[Xsens]` khi gói Xbus còn mới (< 300 ms); tăng độ phân giải lên 0.001 m/s², 0.01 °/s.
- **Khuyến nghị**: tăng tần số gói IMU từ 20 Hz lên ≥ 100 Hz (gói nhị phân hoặc dòng rút gọn chỉ chứa Xsens).

### 7.4. Ngoại tham Camera → IMU
Mặc định `identity` (giữ hành vi cũ) nghĩa là trục quang học z của camera trùng trục z (hướng lên) của IMU – chỉ đúng khi camera nhìn thẳng lên. Với camera nhìn về trước:
```bash
python3 run_vio.py --mode xtion --cam-imu-preset forward_flu --imu-source xsens
```
hoặc dùng kết quả hiệu chuẩn Kalibr: `--extrinsic-rpy roll,pitch,yaw --extrinsic-x ... --extrinsic-y ... --extrinsic-z ...`.

### 7.5. Nâng cấp trích xuất đặc trưng (`--detector`)
- `gftt` (mặc định): Shi-Tomasi theo chuẩn VINS-Mono, thêm F-matrix RANSAC (1 px) và mặt nạ ưu tiên track lâu.
- `xfeat`: bộ phát hiện học sâu **XFeat** (CVPR 2024, Apache-2.0) chạy ONNX ở 320×224, chỉ chạy khi cần bổ sung điểm; tracking vẫn bằng KLT nên tốc độ trên Jetson Nano gần như không đổi.

Xuất mô hình trên PC có PyTorch, rồi chép sang Jetson:
```bash
git clone https://github.com/verlab/accelerated_features.git
python3 tools/export_xfeat_onnx.py --xfeat-repo accelerated_features --width 320 --height 224
```
```bash
python3 run_vio.py --mode xtion --detector xfeat
```
