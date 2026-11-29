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
    def __init__(self, port: Optional[str] = None, baudrate: int = 115200, max_buffer_size: int = 1000):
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

        # Ưu tiên các cổng có định danh ESP32, JTAG, CH340, CP210x, FTDI
        for p in usb_ports:
            desc = (p.description or "").lower()
            if any(k in desc for k in ["jtag", "esp", "ch340", "cp210", "ftdi", "uart", "usb"]):
                return p.device
        return usb_ports[0].device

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
        seen_px4_ekf = False
        
        if self.is_connected and self.serial_conn:
            while self.is_running:
                try:
                    # Ngăn chặn trễ bộ đệm Serial (Buffer Latency):
                    # Nếu bộ đệm tích tụ >512 bytes do in nhiều dòng ([MPU6050], [Xsens], [PX4_PID]),
                    # xả sạch tức thì bằng reset_input_buffer() để chỉ đón dòng mới nhất (0ms latency)!
                    if self.serial_conn.in_waiting > 512:
                        self.serial_conn.reset_input_buffer()

                    line_bytes = self.serial_conn.readline()
                    if not line_bytes:
                        continue
                    line = line_bytes.decode('utf-8', errors='ignore').strip()

                    if not line.startswith('['):
                        continue
                    
                    parsed = self._parse_line(line)
                    if parsed:
                        tag, r_deg, p_deg, y_deg, ax, ay, az, gx_deg, gy_deg, gz_deg = parsed
                        
                        if tag == "PX4_EKF" and not seen_px4_ekf:
                            seen_px4_ekf = True
                            print(f"[IMU_STREAM] >>> DA KHOA DONG BO THANH CONG GOI PX4_EKF: R={r_deg:+.1f}*, P={p_deg:+.1f}*, Y={y_deg:+.1f}*")
                        elif tag == "PX4_EKF":
                            seen_px4_ekf = True

                        # Ưu tiên tuyệt đối PX4_EKF, nếu chưa nhận được PX4_EKF thì nhận tạm các gói khác để không bị mất kết nối
                        if tag == "PX4_EKF" or not seen_px4_ekf:
                            # Chuẩn hóa đơn vị gia tốc: nếu gửi theo g (~1.0) thì nhân 9.80665 m/s^2
                            acc_norm = np.linalg.norm([ax, ay, az])
                            if 0.5 < acc_norm < 2.0:
                                ax *= 9.80665
                                ay *= 9.80665
                                az *= 9.80665

                            sample = ImuSample(
                                timestamp=time.time(),
                                accel=np.array([ax, ay, az], dtype=np.float64),
                                gyro=np.array([gx_deg * deg2rad, gy_deg * deg2rad, gz_deg * deg2rad], dtype=np.float64),
                                rpy_deg=np.array([r_deg, p_deg, y_deg], dtype=np.float64),
                                tag=tag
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
        with self.lock:
            return [s for s in self.samples if t_start <= s.timestamp <= t_end]

    def stop(self):
        self.is_running = False
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=1.0)
        if self.serial_conn and self.serial_conn.is_open:
            self.serial_conn.close()
        print("[IMU_STREAM] IMU stream thread stopped cleanly.")
