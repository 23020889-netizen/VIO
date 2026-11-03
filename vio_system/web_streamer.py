"""
ISILAB VIO System - High-Performance Web Dashboard & MJPEG Streamer
Streams real-time 30 FPS VIO HUD, Asus Xtion Depth, 6-DoF Telemetry, and
WebGL 3D Point Cloud to any browser over HTTP (LAN/Wi-Fi/Ethernet).
Supports client GPU-accelerated Three.js 3D rendering and interactive UV point picking.
"""

import sys
import os
import json
import time
import socket
import threading
from urllib.parse import urlparse, parse_qs
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from typing import Optional, List, Callable, Union, Dict, Any
import cv2
import numpy as np


def get_local_ip_addresses() -> List[str]:
    """Lấy danh sách các địa chỉ IP của thiết bị (Ethernet/Wi-Fi)."""
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.settimeout(0.2)
        s.connect(("8.8.8.8", 80))
        main_ip = s.getsockname()[0]
        s.close()
        if main_ip and not main_ip.startswith("127."):
            ips.append(main_ip)
    except Exception:
        pass

    try:
        hostname = socket.gethostname()
        for ip in socket.gethostbyname_ex(hostname)[2]:
            if not ip.startswith("127.") and ip not in ips:
                ips.append(ip)
    except Exception:
        pass

    return ips if ips else ["127.0.0.1"]


class ThreadedHTTPServer(ThreadingMixIn, HTTPServer):
    """Multi-threaded HTTP Server for smooth parallel video streaming & API requests."""
    daemon_threads = True
    allow_reuse_address = True


class VioWebStreamer:
    """
    HTTP MJPEG Video & Telemetry Streaming Server:
    - Port mặc định: 8080
    - Route '/': Giao diện HTML5 Cyber Glassmorphism hiển thị 3D Point Cloud WebGL (Three.js),
               Camera RGB, Xtion Depth, IMU Horizon và ma trận 6-DoF.
    - Route '/stream.mjpg': Luồng multipart/x-mixed-replace JPEG RGB 30 FPS.
    - Route '/depth.mjpg': Luồng multipart/x-mixed-replace JPEG Xtion Depth 25 FPS.
    - Route '/api/telemetry': JSON trả về 6-DoF Pose, Velocity, Target 3D, Point Cloud, Trajectory.
    - Route '/api/control': Nhận lệnh đổi góc nhìn (cmd) và tọa độ chọn điểm đo (target_u, target_v).
    """
    def __init__(self, host: str = "0.0.0.0", port: int = 8080,
                 on_command: Optional[Callable[[Union[str, Dict[str, Any]]], None]] = None):
        self.host = host
        self.port = port
        self.on_command = on_command
        
        self.latest_jpeg: Optional[bytes] = None
        self.latest_depth_jpeg: Optional[bytes] = None
        self.latest_raw_frame: Optional[np.ndarray] = None
        self.latest_raw_depth: Optional[np.ndarray] = None
        self.latest_telemetry: Dict[str, Any] = {
            "pose": {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0},
            "velocity": {"vx": 0.0, "vy": 0.0, "vz": 0.0},
            "target_3d": None,
            "target_uv": [320, 240],
            "fps": 30.0,
            "imu_tag": "STANDBY",
            "cam_name": "Asus Xtion Pro",
            "point_count": 0,
            "trajectory": [],
            "point_cloud": []
        }
        
        self.frame_event = threading.Event()
        self.depth_event = threading.Event()
        
        self.lock = threading.Lock()
        self.telemetry_lock = threading.Lock()
        
        self.running = False
        self.server: Optional[ThreadedHTTPServer] = None
        self.server_thread: Optional[threading.Thread] = None
        self.encoder_thread: Optional[threading.Thread] = None
        
        self._cached_html: Optional[str] = None

    def get_html(self) -> str:
        """Đọc và cache giao diện isilab_vio_3d_dashboard.html từ thư mục dự án."""
        if self._cached_html is not None:
            return self._cached_html

        search_paths = [
            os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "tools", "web_simulator", "isilab_vio_3d_dashboard.html"),
            os.path.join(os.getcwd(), "tools", "web_simulator", "isilab_vio_3d_dashboard.html"),
            os.path.join(os.path.dirname(os.path.abspath(__file__)), "isilab_vio_3d_dashboard.html"),
        ]
        
        for p in search_paths:
            if os.path.isfile(p):
                try:
                    with open(p, "r", encoding="utf-8") as f:
                        self._cached_html = f.read()
                        return self._cached_html
                except Exception as e:
                    print(f"[WEB_STREAM] Loi doc giao dien {p}: {e}")

        # Fallback HTML đơn giản nếu file chưa tải kịp
        return """<!DOCTYPE html><html><head><title>ISILAB VIO</title></head>
        <body style='background:#0b0f19;color:#38bdf8;text-align:center;'>
        <h1>ISILAB VIO - Stream Đang Khởi Động...</h1><img src='/stream.mjpg'/></body></html>"""

    def update_frame(self, frame_bgr: np.ndarray):
        """
        Cập nhật khung hình RGB BGR mới nhất một cách bất đồng bộ (Non-blocking).
        Hàm này trả về ngay lập tức trong <0.01ms, không làm nghẽn luồng xử lý VIO chính.
        """
        if frame_bgr is None:
            return
        with self.lock:
            self.latest_raw_frame = frame_bgr
        self.frame_event.set()

    def update_depth(self, depth_vis_bgr: np.ndarray):
        """Cập nhật khung hình biểu diễn Depth thumbnail (Non-blocking)."""
        if depth_vis_bgr is None:
            return
        with self.lock:
            self.latest_raw_depth = depth_vis_bgr
        self.depth_event.set()

    def update_telemetry(self, telemetry: Dict[str, Any]):
        """Cập nhật dữ liệu đo đạc VIO 6-DoF, Target 3D và Point Cloud."""
        if not telemetry:
            return
        with self.telemetry_lock:
            self.latest_telemetry = telemetry

    def get_frame(self) -> Optional[bytes]:
        with self.lock:
            return self.latest_jpeg

    def get_depth_frame(self) -> Optional[bytes]:
        with self.lock:
            return self.latest_depth_jpeg

    def get_telemetry(self) -> Dict[str, Any]:
        with self.telemetry_lock:
            return dict(self.latest_telemetry)

    def _encode_worker(self):
        """Worker thread mã hóa JPEG chạy ngầm độc lập cho cả RGB và Depth."""
        while self.running:
            got_frame = self.frame_event.wait(timeout=0.035)
            got_depth = self.depth_event.is_set()

            if not (got_frame or got_depth):
                continue

            if got_frame:
                self.frame_event.clear()
                with self.lock:
                    frame = self.latest_raw_frame
                if frame is not None:
                    # Nén JPEG chất lượng 70 để tiết kiệm tối đa CPU cho Jetson Nano
                    ret, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                    if ret:
                        with self.lock:
                            self.latest_jpeg = jpeg.tobytes()

            if got_depth:
                self.depth_event.clear()
                with self.lock:
                    d_frame = self.latest_raw_depth
                if d_frame is not None:
                    ret_d, jpeg_d = cv2.imencode('.jpg', d_frame, [cv2.IMWRITE_JPEG_QUALITY, 65])
                    if ret_d:
                        with self.lock:
                            self.latest_depth_jpeg = jpeg_d.tobytes()

    def start(self) -> bool:
        """Khởi động Web Server và worker mã hóa trong tiến trình daemon ngầm."""
        streamer_self = self

        class StreamRequestHandler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass  # Tắt log spam HTTP request trên terminal

            def do_GET(self):
                parsed = urlparse(self.path)
                path = parsed.path

                # 1. API: Điều khiển & tương tác góc nhìn hoặc chọn tọa độ điểm đo (Target UV)
                if path == '/api/control':
                    qs = parse_qs(parsed.query)
                    cmd = qs.get('cmd', [''])[0]
                    target_u = qs.get('target_u', [None])[0]
                    target_v = qs.get('target_v', [None])[0]

                    payload = {}
                    if cmd:
                        payload['cmd'] = cmd
                    if target_u is not None and target_v is not None:
                        try:
                            payload['target_u'] = int(target_u)
                            payload['target_v'] = int(target_v)
                        except (ValueError, TypeError):
                            pass

                    if streamer_self.on_command and payload:
                        try:
                            if len(payload) == 1 and 'cmd' in payload:
                                streamer_self.on_command(cmd)
                            else:
                                streamer_self.on_command(payload)
                        except Exception:
                            pass

                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.send_header('Cache-Control', 'no-cache, private')
                    self.end_headers()
                    self.wfile.write(b'{"status":"ok"}')
                    return

                # 2. API: Dữ liệu đo đạc 6 trục, tọa độ điểm 3D và Point Cloud
                if path == '/api/telemetry':
                    tel = streamer_self.get_telemetry()
                    content = json.dumps(tel).encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json; charset=utf-8')
                    self.send_header('Content-Length', str(len(content)))
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
                    self.end_headers()
                    self.wfile.write(content)
                    return

                # 3. Giao diện Web 3D Dashboard chính (isilab_vio_3d_dashboard.html)
                if path in ['/', '/index.html']:
                    html_content = streamer_self.get_html()
                    content_bytes = html_content.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(content_bytes)))
                    self.send_header('Cache-Control', 'no-cache')
                    self.end_headers()
                    self.wfile.write(content_bytes)
                    return

                # 4. Luồng Camera RGB MJPEG
                if path == '/stream.mjpg':
                    self.send_response(200)
                    self.send_header('Age', '0')
                    self.send_header('Cache-Control', 'no-cache, private')
                    self.send_header('Pragma', 'no-cache')
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    try:
                        while streamer_self.running:
                            frame = streamer_self.get_frame()
                            if frame is not None:
                                self.wfile.write(b'--FRAME\r\n')
                                self.send_header('Content-Type', 'image/jpeg')
                                self.send_header('Content-Length', str(len(frame)))
                                self.end_headers()
                                self.wfile.write(frame)
                                self.wfile.write(b'\r\n')
                            time.sleep(0.030)
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                    return

                # 5. Luồng Depth MJPEG (Xtion Depth Thumbnail)
                if path == '/depth.mjpg':
                    self.send_response(200)
                    self.send_header('Age', '0')
                    self.send_header('Cache-Control', 'no-cache, private')
                    self.send_header('Pragma', 'no-cache')
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    try:
                        while streamer_self.running:
                            depth_frame = streamer_self.get_depth_frame()
                            if depth_frame is not None:
                                self.wfile.write(b'--FRAME\r\n')
                                self.send_header('Content-Type', 'image/jpeg')
                                self.send_header('Content-Length', str(len(depth_frame)))
                                self.end_headers()
                                self.wfile.write(depth_frame)
                                self.wfile.write(b'\r\n')
                            time.sleep(0.040)
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                    return

                self.send_error(404, "Not Found")

        try:
            self.server = ThreadedHTTPServer((self.host, self.port), StreamRequestHandler)
            self.running = True
            
            # Khởi chạy luồng mã hóa JPEG bất đồng bộ
            self.encoder_thread = threading.Thread(target=self._encode_worker, daemon=True)
            self.encoder_thread.start()

            # Khởi chạy Web Server
            self.server_thread = threading.Thread(target=self.server.serve_forever, daemon=True)
            self.server_thread.start()
            return True
        except Exception as e:
            print(f"[WEB_STREAM] Khong the mo port {self.port}: {e}")
            return False

    def stop(self):
        """Dừng server web an toàn."""
        self.running = False
        self.frame_event.set()
        self.depth_event.set()
        if self.server:
            try:
                self.server.shutdown()
                self.server.server_close()
            except Exception:
                pass
