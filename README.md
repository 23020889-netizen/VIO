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