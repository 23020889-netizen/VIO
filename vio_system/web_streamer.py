"""
ISILAB VIO System - High-Performance Asynchronous MJPEG Web Streamer
Streams real-time 30 FPS VIO HUD & 3D Point Cloud Viewport to any browser
over HTTP (LAN/Wi-Fi/Ethernet) using Python standard library only.
Includes asynchronous background JPEG encoding and interactive 3D viewpoint controls.
"""

import sys
import time
import socket
import threading
from urllib.parse import urlparse, parse_qs
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from typing import Optional, List, Callable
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
    """Multi-threaded HTTP Server for smooth parallel video streaming."""
    daemon_threads = True
    allow_reuse_address = True


class VioWebStreamer:
    """
    HTTP MJPEG Video Streaming Server:
    - Port mặc định: 8080
    - Route '/': Trang web HTML5 Dark Mode hiển thị trực tiếp luồng VIO 3D với nút điều khiển góc nhìn.
    - Route '/stream.mjpg': Luồng multipart/x-mixed-replace JPEG 30 FPS.
    - Route '/api/control?cmd=...': Nhận lệnh điều khiển góc nhìn 3D từ xa (Top, Iso, Chase, Zoom, Reset).
    """
    def __init__(self, host: str = "0.0.0.0", port: int = 8080,
                 on_command: Optional[Callable[[str], None]] = None):
        self.host = host
        self.port = port
        self.on_command = on_command
        
        self.latest_jpeg: Optional[bytes] = None
        self.latest_raw_frame: Optional[np.ndarray] = None
        self.frame_event = threading.Event()
        
        self.lock = threading.Lock()
        self.running = False
        self.server: Optional[ThreadedHTTPServer] = None
        self.server_thread: Optional[threading.Thread] = None
        self.encoder_thread: Optional[threading.Thread] = None

    def update_frame(self, frame_bgr: np.ndarray):
        """
        Cập nhật khung hình BGR mới nhất một cách bất đồng bộ (Non-blocking).
        Hàm này trả về ngay lập tức trong 0.001ms, không làm nghẽn luồng xử lý VIO chính.
        """
        if frame_bgr is None:
            return
        with self.lock:
            self.latest_raw_frame = frame_bgr
        self.frame_event.set()

    def _encode_worker(self):
        """Worker thread mã hóa JPEG chạy ngầm độc lập."""
        while self.running:
            if not self.frame_event.wait(timeout=0.04):
                continue
            self.frame_event.clear()

            with self.lock:
                frame = self.latest_raw_frame
            
            if frame is not None:
                # Nén JPEG chất lượng 70 để tiết kiệm tối đa CPU cho Jetson Nano
                ret, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ret:
                    with self.lock:
                        self.latest_jpeg = jpeg.tobytes()

    def get_frame(self) -> Optional[bytes]:
        with self.lock:
            return self.latest_jpeg

    def start(self) -> bool:
        """Khởi động Web Server và worker mã hóa trong tiến trình daemon ngầm."""
        streamer_self = self

        class StreamRequestHandler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass  # Tắt log spam HTTP request trên terminal

            def do_GET(self):
                parsed = urlparse(self.path)
                path = parsed.path

                # Xử lý lệnh điều khiển góc nhìn 3D từ Web Browser
                if path == '/api/control':
                    qs = parse_qs(parsed.query)
                    cmd = qs.get('cmd', [''])[0]
                    if cmd and streamer_self.on_command:
                        try:
                            streamer_self.on_command(cmd)
                        except Exception:
                            pass
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/json')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    self.wfile.write(b'{"status":"ok"}')
                    return

                if path in ['/', '/index.html']:
                    html = """<!DOCTYPE html>
<html lang="vi">
<head>
    <meta charset="utf-8">
    <title>ISILAB VIO - Interactive 3D Dashboard</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        * { box-sizing: border-box; }
        body {
            margin: 0;
            padding: 12px;
            background-color: #0b0f19;
            color: #e2e8f0;
            font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif;
            display: flex;
            flex-direction: column;
            align-items: center;
            min-height: 100vh;
        }
        .header {
            text-align: center;
            margin-bottom: 8px;
        }
        h1 {
            margin: 0 0 6px 0;
            font-size: 1.3rem;
            font-weight: 700;
            color: #38bdf8;
            letter-spacing: 0.5px;
        }
        .badges {
            display: flex;
            gap: 8px;
            justify-content: center;
            flex-wrap: wrap;
            margin-bottom: 8px;
        }
        .badge {
            background: #1e293b;
            color: #10b981;
            padding: 3px 10px;
            border-radius: 9999px;
            font-size: 0.76rem;
            font-weight: 600;
            border: 1px solid rgba(16, 185, 129, 0.25);
        }
        .badge-alt {
            color: #38bdf8;
            border-color: rgba(56, 189, 248, 0.25);
        }
        .controls-toolbar {
            display: flex;
            gap: 6px;
            flex-wrap: wrap;
            justify-content: center;
            margin-bottom: 10px;
            padding: 6px 12px;
            background: #111827;
            border-radius: 8px;
            border: 1px solid #1f293d;
        }
        .btn {
            background: #1f293d;
            color: #e2e8f0;
            border: 1px solid #334155;
            padding: 6px 12px;
            border-radius: 6px;
            font-size: 0.8rem;
            font-weight: 600;
            cursor: pointer;
            transition: all 0.15s ease;
            user-select: none;
        }
        .btn:hover {
            background: #0284c7;
            color: #ffffff;
            border-color: #38bdf8;
            transform: translateY(-1px);
        }
        .btn:active {
            transform: translateY(1px);
        }
        .btn-accent {
            background: #0f766e;
            border-color: #14b8a6;
            color: #f0fdfa;
        }
        .btn-accent:hover {
            background: #0d9488;
        }
        .stream-card {
            max-width: 1320px;
            width: 100%;
            background: #020617;
            border-radius: 10px;
            border: 1px solid #334155;
            box-shadow: 0 10px 35px rgba(0, 0, 0, 0.7);
            overflow: hidden;
            display: flex;
            justify-content: center;
            align-items: center;
        }
        img {
            width: 100%;
            height: auto;
            display: block;
        }
        .footer {
            margin-top: 10px;
            font-size: 0.76rem;
            color: #64748b;
            text-align: center;
        }
    </style>
    <script>
        function sendCmd(cmd) {
            fetch('/api/control?cmd=' + encodeURIComponent(cmd))
                .catch(err => console.error('Control error:', err));
        }
    </script>
</head>
<body>
    <div class="header">
        <h1>ISILAB VIO &bull; REAL-TIME 3D RECONSTRUCTION & 6-DoF POSE</h1>
        <div class="badges">
            <span class="badge">&bull; 30 FPS LIVE STREAM</span>
            <span class="badge badge-alt">Asus Xtion Pro RGB-D</span>
            <span class="badge">Dual IMU ESP32-C6 [PX4_EKF]</span>
            <span class="badge badge-alt">MSCKF Nullspace</span>
        </div>
    </div>
    
    <div class="controls-toolbar">
        <button class="btn btn-accent" onclick="sendCmd('iso')">🧊 3D Isometric</button>
        <button class="btn" onclick="sendCmd('top')">🗺️ Top-Down (2D Map)</button>
        <button class="btn" onclick="sendCmd('chase')">🚁 Chase Drone</button>
        <button class="btn" onclick="sendCmd('side')">📐 Side View</button>
        <button class="btn" onclick="sendCmd('zoomin')">🔍 Zoom In (+)</button>
        <button class="btn" onclick="sendCmd('zoomout')">🔎 Zoom Out (-)</button>
        <button class="btn" onclick="sendCmd('reset')">🔄 Reset View</button>
    </div>

    <div class="stream-card">
        <img src="/stream.mjpg" alt="VIO 3D Stream" />
    </div>
    <div class="footer">
        ISILAB Robotics & Autonomous Systems Lab &bull; NVIDIA Jetson Nano / Linux ARM64
    </div>
</body>
</html>"""
                    content_bytes = html.encode('utf-8')
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(content_bytes)))
                    self.end_headers()
                    self.wfile.write(content_bytes)

                elif path == '/stream.mjpg':
                    self.send_response(200)
                    self.send_header('Age', '0')
                    self.send_header('Cache-Control', 'no-cache, private')
                    self.send_header('Pragma', 'no-cache')
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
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
                else:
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
        if self.server:
            try:
                self.server.shutdown()
                self.server.server_close()
            except Exception:
                pass
