# Phân Tích Log Chạy Thực Tế VIO Trên Jetson Nano

- **Thiết bị:** Jetson Nano (Python 3.6.9, `cv2 4.1.1`, `numpy 1.13.3`, `scipy 0.19.1`)
- **Cảm biến:** ASUS Xtion Pro Live (`OpenNI2`, `640x480`) + Xsens MTi-3 qua ESP32-C6 (`/dev/ttyACM0 @ 115200`)
- **File log thô:** [jetson_vio_run.txt](./jetson_vio_run.txt) (chạy thực tế 15 giây ở chế độ `--mode xtion --port /dev/ttyACM0 --headless --no-web`)

---

## 1. Các Điểm Hoạt Động Tốt
- **ESP32-C6 + Xsens MTi-3:** Kết nối ổn định qua `/dev/ttyACM0` (đã kích hoạt `DTR/RTS`), nhận chuẩn gói `[Xsens]` với đơn vị gia tốc `m/s^2` (`|a| = 9.46`).
- **ASUS Xtion Pro Live:** Mở thành công thiết bị `PS1080`, bật đồng bộ phần cứng `Depth-to-Color Hardware Registration` ở độ phân giải `640x480`.
- **Bộ lọc MSCKF:** Hoạt động thực thụ (`upd RGBD/MSCKF: 4373/47`), khi đứng yên giữ vị trí cực kỳ ổn định (`Pos:[+0.00, +0.00, +0.00] m`, `RPY:[+1.1*, +3.3*, +59.0*]`), không bị trôi (drift).

---

## 2. Các Vấn Đề Phát Hiện Từ Log

### Vấn đề 1: Spam `RuntimeWarning` ở `msckf.py:182` (Nghiêm trọng về hiệu năng log)
```text
/home/isilab/VIO/vio_system/msckf.py:182: RuntimeWarning: invalid value encountered in less_equal
  ok = inside & (n_valid >= np.maximum(3, n_total // 3)) & (spread <= 0.03 * med + 0.02)
```
- **Nguyên nhân:** Khi cửa sổ `5x5` quanh điểm đặc trưng không có pixel depth hợp lệ, `med` mang giá trị `NaN`. Phép so sánh `spread <= 0.03 * med + 0.02` phát sinh `RuntimeWarning` trên **mỗi frame**, làm ngập terminal/log (~150/180 dòng log) và gây tốn CPU I/O trên Jetson Nano.
- **Hướng khắc phục:** Dùng `np.errstate(invalid='ignore')` hoặc kiểm tra `np.isfinite(med)` trước khi so sánh.

### Vấn đề 2: FPS thấp (`6.2 - 7.6 FPS`) ở chế độ Full VIO
- Ở chế độ Pure Vision (`--no-imu`), Jetson Nano đạt `12.1 FPS`. Khi bật Full VIO + spam `RuntimeWarning`, FPS tụt xuống `6.2 - 7.6 FPS`.
- **Hướng khắc phục:** Tắt/sửa `RuntimeWarning` ở `msckf.py:182`, cân nhắc giảm độ phân giải Xtion xuống `320x240` hoặc giảm `max_features` (ví dụ `120–150`) khi bay thực tế trên Jetson Nano để đạt `>= 15–20 FPS`.

### Vấn đề 3: Cảnh báo Extrinsic Camera → IMU (`IDENTITY`)
```text
[WARN] Extrinsic xoay Camera->IMU dang la IDENTITY (truc quang hoc z = truc z IMU).
```
- Khi gắn lên drone (camera nhìn về phía trước theo thân máy bay), cần truyền thêm `--cam-imu-preset forward_flu` (hoặc `--extrinsic-rpy` đã hiệu chuẩn từ Kalibr) để hệ trục camera và Xsens không bị lệch góc 90°.

### Vấn đề 4: Môi trường thực thi & Quyền USB
- Hiện tại đang phải chạy qua `sudo` và truyền thủ công `PYTHONPATH=/home/isilab/.local/lib/python3.6/site-packages` do quyền truy cập USB `1d27:0601` và đường dẫn site-packages của user `isilab`.
- **Hướng khắc phục:** Áp dụng vĩnh viễn rule `udev` cho `1d27:0601` và cài `pyserial`/`primesense` vào system site-packages (hoặc dùng `virtualenv` cho user `isilab`).
