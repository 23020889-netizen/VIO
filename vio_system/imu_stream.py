"""
VIO IMU Stream Module - ISILAB VIO / UAV Project
Reads real-time inertial telemetry from ESP32-C6 over USB Serial (COM port).
Parses [PX4_EKF] packets: Accel (m/s^2), Gyro (deg/s -> rad/s), Euler RPY (deg).
Includes thread-safe buffer and automatic fallback generator.
"""

import sys
import re
import time
import threading
from collections import deque
try:
    from dataclasses import dataclass
except ImportError:
    # Fallback cho Python 3.6 trên Jetson Nano (JetPack 4.x)
    def dataclass(cls):
        def __init__(self, timestamp, accel, gyro, rpy_deg, tag="PX4_EKF"):
            self.timestamp = timestamp
            self.accel = accel
            self.gyro = gyro
            self.rpy_deg = rpy_deg
            self.tag = tag
        cls.__init__ = __init__
        return cls

from typing import Optional, List, Tuple
import numpy as np

if hasattr(sys.stdout, 'reconfigure'):
    try:
        sys.stdout.reconfigure(encoding='utf-8')
    except Exception:
        pass

try:
    import serial
    import serial.tools.list_ports
    SERIAL_AVAILABLE = True
except ImportError:
    SERIAL_AVAILABLE = False


@dataclass
class ImuSample:
    timestamp: float          # Thời gian ghi nhận (giây)
    accel: np.ndarray         # Gia tốc 3 trục [ax, ay, az] (m/s^2)
    gyro: np.ndarray          # Vận tốc góc 3 trục [gx, gy, gz] (rad/s)
    rpy_deg: np.ndarray       # Góc Euler [roll, pitch, yaw] (độ)
    tag: str = "PX4_EKF"      # Nguồn dữ liệu


class ImuStream:
    # Nguồn dữ liệu quán tính cho VIO:
    #   "xsens"   : gói [Xsens] - 6 trục Xsens MTi-3 thuần (khuyến nghị cho MSCKF: nhiễu/bias đồng nhất)
    #   "px4_ekf" : gói [PX4_EKF] - trộn 85% Xsens + 15% MPU-6050 (hành vi cũ)
    #   "auto"    : ưu tiên Xsens, tự rơi về PX4_EKF nếu sau 1.5 s không thấy gói Xsens
    SOURCE_TAGS = {"xsens": "Xsens", "px4_ekf": "PX4_EKF"}

    def __init__(self, port: Optional[str] = None, baudrate: int = 115200, max_buffer_size: int = 1000,
                 source: str = "auto"):
        self.source = source.lower()
        if self.source not in ("auto", "xsens", "px4_ekf"):
            raise ValueError(f"IMU source khong hop le: {source}")
        self.port = port
        self.baudrate = baudrate
        self.max_buffer_size = max_buffer_size
        self.samples = deque(maxlen=max_buffer_size)
        self.lock = threading.Lock()
        
        self.is_running = False
        self.thread: Optional[threading.Thread] = None
        self.serial_conn: Optional[serial.Serial] = None
        self.is_connected = False
        self.is_simulated = False
        self.dropped_bytes = 0
        self.accel_scale: Optional[float] = None   # Khoá đơn vị gia tốc một lần (g hoặc m/s^2)
        self._unit_probe: List[float] = []
        self.active_tag: Optional[str] = None
        
        # Regex khớp định dạng: [PX4_EKF] R: -9.2° P: -9.1° Y: -80.3° | Acc:[ -0.11, -0.03,  0.95] | Gyr:[ -0.7,  0.2,  0.0]
        self.regex = re.compile(
            r'^\[(.*?)\]\s*R:\s*([-\d.]+)°?\s+P:\s*([-\d.]+)°?\s+Y:\s*([-\d.]+)°?\s*\|\s*'
            r'Acc:\[\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]\s*\|\s*'
            r'Gyr:\[\s*([-\d.]+),\s*([-\d.]+),\s*([-\d.]+)\]'
        )

    @staticmethod
    def find_available_port() -> Optional[str]:
        """Tự động dò tìm cổng COM của ESP32 hoặc thiết bị USB Serial."""
        if not SERIAL_AVAILABLE:
            return None
        ports = list(serial.tools.list_ports.comports())
        if not ports:
            return None
        
        # Lọc bỏ hoàn toàn các cổng Bluetooth ảo (luôn bị treo semaphore timeout nếu không kết nối)
        usb_ports = []
        for p in ports:
            desc = (p.description or "").lower()
            hwid = (p.hwid or "").lower()
            if "bluetooth" in desc or "bthenum" in hwid:
                continue
            usb_ports.append(p)

        if not usb_ports:
            return None

        # Trên Linux/Jetson Nano: /dev/ttyS* và /dev/ttyTHS* là UART on-board (console / header 40 chân),
        # KHÔNG phải ESP32. Bản cũ chọn nhầm /dev/ttyS0 -> mở "thành công" nhưng không có dữ liệu.
        def _is_onboard_uart(dev: str) -> bool:
            return dev.startswith("/dev/ttyS") or dev.startswith("/dev/ttyTHS") or dev.startswith("/dev/ttyAMA")

        candidates = [p for p in usb_ports if not _is_onboard_uart(p.device or "")]
        # Ưu tiên cổng có VID/PID USB thật (ESP32-C6 USB-JTAG 303A, CH340 1A86, CP210x 10C4, FTDI 0403)
        for p in candidates:
            if getattr(p, "vid", None) in (0x303A, 0x1A86, 0x10C4, 0x0403):
                return p.device
        for p in candidates:
            desc = (p.description or "").lower()
            if any(k in desc for k in ["jtag", "esp", "ch340", "cp210", "ftdi", "usb"]) or getattr(p, "vid", None):
                return p.device
        for p in candidates:
            if (p.device or "").startswith(("/dev/ttyACM", "/dev/ttyUSB", "COM")):
                return p.device
        return None

    def start(self):
        """Khởi động luồng đọc Serial nền."""
        self.is_running = True
        
        if self.port and str(self.port).lower() in ["none", "no_imu", "pure_vo"]:
            print("[IMU_STREAM] Running in Pure Vision Mode (No IMU). IMU simulation set to stationary zero.")
            self.is_connected = False
            self.is_simulated = True
        elif not self.port:
            self.port = self.find_available_port()
            
        if not self.is_simulated and self.port and SERIAL_AVAILABLE:
            try:
                self.serial_conn = serial.Serial(self.port, self.baudrate, timeout=1.0)
                # KÍCH HOẠT DTR/RTS: Bắt buộc đối với USB-CDC của ESP32-C6 trên Linux/Jetson.
                # Nếu DTR không được set True, firmware USB CDC của ESP32 sẽ tạm dừng không gửi byte nào!
                try:
                    self.serial_conn.dtr = True
                    self.serial_conn.rts = True
                except Exception:
                    pass
                self.is_connected = True
                self.is_simulated = False
                print(f"[IMU_STREAM] Connected successfully to hardware via {self.port} @ {self.baudrate} baud (DTR/RTS Active).")
            except Exception as e:
                print(f"[IMU_STREAM] Cannot open port {self.port}: {e}")
                print("[IMU_STREAM] >>> Activated Stationary Zero IMU Mode for VIO testing.")
                self.is_connected = False
                self.is_simulated = True
        elif not self.is_simulated:
            print("[IMU_STREAM] No COM port found. Activated Stationary Zero IMU Mode.")
            self.is_connected = False
            self.is_simulated = True

        self.thread = threading.Thread(target=self._worker_loop, daemon=True)
        self.thread.start()

    def _parse_line(self, line: str) -> Optional[Tuple[str, float, float, float, float, float, float, float, float, float]]:
        """Bóc tách gói tin Serial chống lỗi định dạng ký tự độ Unicode và nhãn phụ (OPTIMAL)."""
        m_tag = re.search(r'\[([a-zA-Z0-9_\s]+)\]', line)
        if not m_tag:
            return None
        tag = m_tag.group(1).strip()
        m_r = re.search(r'R:\s*([-\d.]+)', line)
        m_p = re.search(r'P:\s*([-\d.]+)', line)
        m_y = re.search(r'Y:\s*([-\d.]+)', line)
        m_acc = re.search(r'Acc:\s*\[\s*([-\d.]+)\s*,\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\]', line)
        m_gyr = re.search(r'Gyr:\s*\[\s*([-\d.]+)\s*,\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\]', line)
        if m_r and m_p and m_y and m_acc and m_gyr:
            try:
                return (
                    tag,
                    float(m_r.group(1)), float(m_p.group(1)), float(m_y.group(1)),
                    float(m_acc.group(1)), float(m_acc.group(2)), float(m_acc.group(3)),
                    float(m_gyr.group(1)), float(m_gyr.group(2)), float(m_gyr.group(3))
                )
            except ValueError:
                return None
        return None

    def _worker_loop(self):
        """Vòng lặp đọc Serial hoặc sinh dữ liệu giả lập."""
        deg2rad = np.pi / 180.0
        seen_tags = {}
        first_rx = None
        
        if self.is_connected and self.serial_conn:
            while self.is_running:
                try:
                    # KHÔNG xả buffer ở mức 512 byte như bản cũ: mỗi chu kỳ 50 ms firmware in ~600 byte
                    # (MPU6050 + Xsens + PX4_EKF + ESC_QUAD) nên reset_input_buffer() vứt bỏ mẫu IMU
                    # thường xuyên (lỗ hổng tích phân) và cắt đôi dòng. Chỉ xả khi tồn đọng thật sự lớn
                    # (> ~0.5 s dữ liệu) - trường hợp luồng chính bị treo.
                    waiting = self.serial_conn.in_waiting
                    if waiting > 8192:
                        self.serial_conn.reset_input_buffer()
                        self.dropped_bytes += waiting

                    line_bytes = self.serial_conn.readline()
                    t_rx = time.time()
                    if not line_bytes:
                        continue
                    line = line_bytes.decode('utf-8', errors='ignore').strip()

                    if not line.startswith('['):
                        continue
                    
                    parsed = self._parse_line(line)
                    if parsed:
                        tag, r_deg, p_deg, y_deg, ax, ay, az, gx_deg, gy_deg, gz_deg = parsed
                        
                        if tag in ("PX4_EKF", "Xsens") and tag not in seen_tags:
                            seen_tags[tag] = t_rx
                            print(f"[IMU_STREAM] >>> Nhan goi {tag}: R={r_deg:+.1f}*, P={p_deg:+.1f}*, Y={y_deg:+.1f}*")
                        if first_rx is None:
                            first_rx = t_rx

                        wanted = self._select_tag(seen_tags, t_rx - first_rx)
                        if wanted is not None and tag != wanted:
                            continue
                        if wanted is None and tag not in ("PX4_EKF", "Xsens", "MPU6050"):
                            continue
                        if self.active_tag != tag:
                            self.active_tag = tag
                            print(f"[IMU_STREAM] Nguon IMU cho VIO: [{tag}]")

                        acc = np.array([ax, ay, az], dtype=np.float64)
                        scale = self._accel_scale(acc)
                        if scale is None:
                            continue
                        sample = ImuSample(
                            timestamp=t_rx,
                            accel=acc * scale,
                            gyro=np.array([gx_deg * deg2rad, gy_deg * deg2rad, gz_deg * deg2rad], dtype=np.float64),
                            rpy_deg=np.array([r_deg, p_deg, y_deg], dtype=np.float64),
                            tag="PX4_EKF" if tag == "PX4_EKF" else tag
                        )
                        with self.lock:
                            self.samples.append(sample)
                except Exception:
                    time.sleep(0.002)
        else:
            # Fallback Simulation: Sinh dữ liệu IMU tĩnh (Stationary Zero IMU)
            # Tránh tự ý sinh quỹ đạo quay tròn Yaw gây trôi dạt tọa độ khi kiểm thử camera
            while self.is_running:
                sample = ImuSample(
                    timestamp=time.time(),
                    accel=np.array([0.0, 0.0, 9.80665], dtype=np.float64),
                    gyro=np.array([0.0, 0.0, 0.0], dtype=np.float64),
                    rpy_deg=np.array([0.0, 0.0, 0.0], dtype=np.float64),
                    tag="NO_IMU"
                )
                with self.lock:
                    self.samples.append(sample)
                time.sleep(0.01)  # 100 Hz

    def _select_tag(self, seen_tags: dict, elapsed: float) -> Optional[str]:
        """Chọn gói dữ liệu dùng cho VIO theo cấu hình `source`."""
        if self.source == "xsens":
            return "Xsens"
        if self.source == "px4_ekf":
            return "PX4_EKF"
        if "Xsens" in seen_tags:
            return "Xsens"
        return "PX4_EKF" if elapsed > 1.5 else "__wait__"

    def _accel_scale(self, acc: np.ndarray) -> Optional[float]:
        """
        Xác định đơn vị gia tốc MỘT LẦN từ 20 mẫu đầu (trung vị |a|):
        ~1.0 -> đơn vị g (x9.80665), ~9.8 -> m/s^2 (x1).
        Bản cũ quyết định theo TỪNG mẫu (0.5 < |a| < 2.0 -> nhân g): firmware đã gửi m/s^2, nên
        khi rơi/ hạ độ cao nhanh (|a| ~ 0.5..2 m/s^2) mẫu bị nhân 9.8 -> gia tốc giả ~10-20 m/s^2.
        """
        if self.accel_scale is not None:
            return self.accel_scale
        n = float(np.linalg.norm(acc))
        if n > 0.05:
            self._unit_probe.append(n)
        if len(self._unit_probe) < 20:
            return None
        med = float(np.median(self._unit_probe))
        self.accel_scale = 9.80665 if med < 3.0 else 1.0
        print(f"[IMU_STREAM] Don vi gia toc: {'g' if self.accel_scale > 1 else 'm/s^2'} (|a| trung vi = {med:.2f})")
        return self.accel_scale

    def _has_recent_ekf(self) -> bool:
        with self.lock:
            if not self.samples:
                return False
            return self.samples[-1].tag == "PX4_EKF"

    def get_latest(self) -> Optional[ImuSample]:
        with self.lock:
            if not self.samples:
                return None
            return self.samples[-1]

    def get_between(self, t_start: float, t_end: float) -> List[ImuSample]:
        """Mẫu trong khoảng nửa mở (t_start, t_end] - tránh tích phân trùng mẫu ở biên khung hình."""
        with self.lock:
            return [s for s in self.samples if t_start < s.timestamp <= t_end]

    def stop(self):
        self.is_running = False
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
        print("[IMU_STREAM] IMU stream thread stopped cleanly.")
