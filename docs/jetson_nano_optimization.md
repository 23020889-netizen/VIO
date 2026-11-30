# Đánh Giá Log Jetson Nano & Hướng Dẫn Triển Khai Tối Ưu

Dựa trên log [`jetson_vio_run.txt`](./jetson_vio_run.txt) (15 s, `--mode xtion --port /dev/ttyACM0 --headless --no-web`).

## 1. Đánh giá thông số trong log

| Thông số | Giá trị log | Đánh giá |
|---|---|---|
| Kết nối Xsens | `/dev/ttyACM0`, gói `[Xsens]`, đơn vị m/s² | Đúng. Dò cổng đã bỏ qua UART on-board của Jetson. |
| \|a\| khi đứng yên | **9.46 m/s²** | Thấp hơn trọng trường thật (~9.78 m/s² ở Việt Nam) ~0.32 m/s² (3%). Bản cũ so với 9.80665 nên **không bao giờ** nhận ra IMU đứng yên → ZUPT không chạy. |
| Chế độ hiển thị | `[VIO 6-DoF]` dù camera đứng yên | Hệ quả của dòng trên: lẽ ra phải là `STATIONARY`. |
| Vị trí | `+0.00, +0.00, ±0.00` m | Tốt: cập nhật RGB-D giữ được vị trí dù ZUPT không chạy. |
| RPY | `+1.1°, +3.3°, +59.0°` | Khớp gói đầu tiên từ Xsens (`+1.2, +3.4, +59.2`) → attitude update hoạt động. |
| Cập nhật bộ lọc | RGB-D: 2016 → 4373; MSCKF: 29 → 47 | ~73 đặc trưng RGB-D được dùng mỗi khung; MSCKF ít vì cảnh tĩnh (gần như không có track bị mất). |
| Bản đồ 3D | 232 điểm, `Target: N/A` | Pixel ngắm ở tâm ảnh không có độ sâu hợp lệ (lỗ / ngoài 0.5–3.5 m). |
| **FPS** | **7.6 → 6.2** (Pure VO theo báo cáo: 12.1) | Thấp, phân tích bên dưới. |
| `RuntimeWarning msckf.py:182` | ~150/180 dòng log | Do `warnings.catch_warnings()` trên Python 3.6: mỗi lần gọi xoá bộ nhớ "đã cảnh báo", nên NumPy 1.13 in lại cảnh báo NaN ở **mọi khung**. |
| Extrinsic | `IDENTITY` | Cần `--cam-imu-preset forward_flu` hoặc kết quả Kalibr khi camera nhìn về phía trước. |

## 2. Phân tích FPS camera

FPS trong log là tốc độ **toàn vòng lặp**. Vòng lặp cũ chạy **tuần tự**: chờ khung OpenNI2 → chuyển đổi màu/độ sâu → tô màu ảnh độ sâu (kể cả khi headless) → KLT → bộ lọc → `sleep(2 ms)`. Camera Xtion phát 30 FPS nên nếu xử lý mất > 33 ms, vòng lặp lỡ khung và FPS rơi xuống 15, 10, 7.5…

Phân bố thời gian đo trên x86 (cùng điều kiện log: IMU 50 Hz, \|a\| = 9.46, 200 đặc trưng, 640×480, chưa tính thời gian chờ camera):

| Công đoạn (ms/khung, x86) | main (log) | Bản mới, mặc định | Bản mới `--jetson` |
|---|---|---|---|
| Tô màu ảnh độ sâu (headless vẫn chạy) | 0.44 | 0 khi headless + no-web | 0 |
| IMU propagate + attitude | 0.81 | 0.32 | 0.36 |
| KLT + phát hiện điểm | 5.71 | 5.71 | 3.93 |
| Bộ lọc (RGB-D + MSCKF) | 2.2 | 2.1 | 2.0 |
| **Tổng xử lý** | **9.27** | **8.62** | **6.79 (−27%)** |
| Nhận ra trạng thái đứng yên | Không | **Có** | **Có** |

**Nhận xét:**
- Front-end (KLT + phát hiện điểm GFTT) chiếm ~60% thời gian xử lý. Jetson Nano (Cortex-A57 1.43 GHz, NumPy 1.13) chậm hơn x86 khoảng 8–10 lần, nên riêng phần này đã ~50–60 ms/khung trên Nano. Đây là lý do chính FPS chỉ ~7–12.
- Nhánh có IMU chậm hơn Pure VO vì: attitude update mỗi mẫu IMU (50 Hz) với Joseph form O(n³), và spam RuntimeWarning ra terminal.
- Chế độ QVGA (320×240) giảm chi phí KLT/phát hiện khoảng 3–4 lần (đo trên mô phỏng: track 6.8 → 1.9 ms).

Các con số trên Jetson ở trên là **ước lượng**; hãy chạy với `--profile` để có số đo thật (xem mục 4).

## 3. Các thay đổi đã thực hiện

1. **Hết spam RuntimeWarning**: tra độ sâu không còn tạo NaN (sắp xếp pixel hợp lệ thay cho `nanmedian`), bỏ `catch_warnings`.
2. **Nhận đúng trạng thái đứng yên**: dùng độ dao động của \|a\| (max − min < 0.25 m/s²) thay cho so với 9.80665.
3. **Độ lớn trọng trường đo lúc khởi động**: trung bình 10 mẫu đầu (9.0–10.6 m/s²) → bộ lọc dùng g = 9.46 thay vì ép bias gia tốc phải hấp thụ 0.35 m/s².
4. **Bộ lọc nhẹ hơn**: cập nhật `P − K·H·P` (O(m·n²)) thay cho Joseph form (O(n³)); attitude update giới hạn 10 Hz; ZUPT chạy ở tần số khung hình.
5. **Camera đọc ở luồng riêng** (`--threaded-camera`): thời gian chờ USB và chuyển đổi ảnh chồng lên xử lý VIO (test: 30 ms I/O + 25 ms xử lý → ~33 ms/khung thay vì ~56 ms).
6. **Bỏ việc tô màu ảnh độ sâu** khi `--headless --no-web`; bỏ `sleep(2 ms)` mỗi khung ở chế độ headless.
7. **KLT nhẹ** (`--fast-klt`): cửa sổ 15×15, 2 tầng pyramid, bỏ kiểm tra KLT ngược (VINS-Mono gốc chỉ dùng F-RANSAC), chỉ phát hiện lại khi còn < 70% điểm.
8. **Độ phân giải QVGA** (`--resolution qvga`): Xtion hỗ trợ 320×240 gốc; thông số nội được tự chia đôi.
9. **`--profile`**: in thời gian từng công đoạn mỗi 30 khung.
10. **`--jetson`**: bật 5 + 7, giới hạn 120 đặc trưng.

## 4. Quy trình triển khai tối ưu trên Jetson Nano

### Bước 1 — Hiệu năng phần cứng (bắt buộc)
```bash
sudo nvpmodel -m 0
```
```bash
sudo jetson_clocks
```
Chế độ 5 W (`-m 1`) chỉ dùng 2 nhân CPU ở xung thấp, làm FPS giảm gần một nửa. Gắn quạt khi chạy `jetson_clocks`.

### Bước 2 — NumPy dùng OpenBLAS
`python3-numpy` của Ubuntu 18.04 có thể dùng BLAS tham chiếu (rất chậm với phép nhân ma trận của bộ lọc).
```bash
python3 -c "import numpy; numpy.show_config()"
```
Nếu không thấy `openblas`:
```bash
sudo apt-get install -y libopenblas-base
```
```bash
sudo update-alternatives --config libblas.so.3-aarch64-linux-gnu
```

### Bước 3 — Bỏ `sudo` và `PYTHONPATH` thủ công
Chạy bằng `sudo` khiến Python không thấy gói đã cài cho user `isilab`. Cấp quyền USB bằng udev (xem mục 2.2 README) và thêm user vào nhóm `dialout` cho `/dev/ttyACM0`:
```bash
sudo usermod -aG plugdev,dialout $USER
```
Đăng xuất / đăng nhập lại, sau đó chạy không cần `sudo`.

### Bước 4 — Chạy và đo
Cấu hình khuyến nghị khi bay (headless, không web):
```bash
python3 run_vio.py --mode xtion --port /dev/ttyACM0 --headless --no-web --jetson --cam-imu-preset forward_flu --profile
```
Nếu `[PROFILE]` vẫn cho tổng > 33 ms/khung, bật thêm QVGA:
```bash
python3 run_vio.py --mode xtion --port /dev/ttyACM0 --headless --no-web --jetson --resolution qvga --cam-imu-preset forward_flu --profile
```
Đọc dòng `[PROFILE ms/khung]`:
- `cam_read` lớn (> 25 ms) khi đã `--jetson`: luồng chính đang chờ camera → xử lý đã đủ nhanh, FPS bị giới hạn bởi camera (30).
- `track` lớn: giảm `--features`, dùng `--resolution qvga`.
- `filter` lớn (> 15 ms): kiểm tra lại OpenBLAS (Bước 2).
- `output` lớn: đang bật web/X11 — tắt khi bay, chỉ bật khi debug.
- `cam_drop` tăng: xử lý chậm hơn camera, khung cũ bị bỏ (không ảnh hưởng tính đúng vì bộ lọc dùng timestamp phần cứng).

### Bước 5 — Kiểm tra cảm biến
- \|a\| = 9.46 m/s² khi đứng yên lệch ~3% so với trọng trường. Bộ lọc đã tự bù, nhưng nên kiểm tra trong MT Manager rằng MTi-3 đang xuất **Acceleration (0x4020)**. Driver `xsens_mti.cpp` hiện cũng nhận 0x4010 (DeltaV), 0x4030 (Free Acceleration) và 0x4040 như thể là gia tốc; nếu MTi xuất nhầm một trong các loại đó, dữ liệu sẽ sai.
- Firmware hiện phát 50 Hz; nếu MTi-3 xuất ≥ 100 Hz, đặt `PRINT_INTERVAL_MS = 10`.
