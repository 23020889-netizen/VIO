# Firmware ESP32-C6 — Xsens MTi-3 Reader (ISILAB VIO)

Firmware tối giản cho **ESP32-C6**, chỉ làm đúng 1 nhiệm vụ: đọc và trích xuất dữ liệu từ cảm biến **Xsens MTi-3** qua UART1 và gửi ra cổng USB-CDC Serial (`115200 baud`, tần số `50 Hz`) để cung cấp luồng IMU sạch cho module VIO trên Jetson.

## 1. Sơ đồ đấu nối (ESP32-C6 <-> Xsens MTi-3)
| ESP32-C6 | Xsens MTi-3 | Ghi chú |
| :--- | :--- | :--- |
| **GPIO 2 (RX)** | **TX** | Nhận gói tin Xbus từ Xsens |
| **GPIO 3 (TX)** | **RX** | Gửi cấu hình (nếu có) |
| **GND** | **GND** | Chung mass |
| **3.3V / 5V** | **VCC** | Tùy module Xsens |

## 2. Cấu trúc thư mục
- `esp32c6.ino`: Chương trình chính (đọc Xsens và xuất Serial 50Hz).
- `xsens_mti.h` / `xsens_mti.cpp`: Driver giải mã giao thức Xbus MTData2 (non-blocking FSM).

## 3. Hướng dẫn nạp code (Arduino IDE)
1. Mở file `firmware/esp32c6/esp32c6.ino` bằng **Arduino IDE**.
2. Chọn Board: **ESP32C6 Dev Module**.
3. Chọn **Tools -> USB CDC On Boot -> Enabled** (để xuất Serial qua cổng USB-C).
4. Chọn đúng **Port** và nhấn **Upload**.

## 4. Định dạng dữ liệu đầu ra (tương thích 100% với `vio_system/imu_stream.py`)
```text
[Xsens] R:  1.25 P: -0.40 Y: 45.10 | Acc:[ 0.012,-0.005, 9.810] | Gyr:[  0.10, -0.05,  0.02]
```
