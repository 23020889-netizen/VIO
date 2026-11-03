"""
ISILAB VIO System - Lightweight Zero-Dependency MJPEG Web Streamer
Streams real-time 30 FPS VIO HUD & 3D Point Cloud Viewport to any browser
over HTTP (LAN/Wi-Fi/Ethernet) using Python standard library only.
"""

import sys
import time
import socket
import threading
from http.server import HTTPServer, BaseHTTPRequestHandler
from socketserver import ThreadingMixIn
from typing import Optional, List
import cv2
import numpy as np


def get_local_ip_addresses() -> List[str]:
    """Lấy danh sách các địa chỉ IP của thiết bị (Ethernet/Wi-Fi)."""
    ips = []
    try:
        # Thử kết nối UDP ảo để tìm IP chính kết nối mạng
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
    - Route '/': Trang web HTML5 Dark Mode hiển thị trực tiếp luồng VIO 3D.
    - Route '/stream.mjpg': Luồng multipart/x-mixed-replace JPEG 30 FPS.
    """
    def __init__(self, host: str = "0.0.0.0", port: int = 8080):
        self.host = host
        self.port = port
        self.latest_jpeg: Optional[bytes] = None
        self.lock = threading.Lock()
        self.running = False
        self.server: Optional[ThreadedHTTPServer] = None
        self.thread: Optional[threading.Thread] = None

    def update_frame(self, frame_bgr: np.ndarray, quality: int = 80):
        """Mã hóa khung hình BGR thành JPEG và cập nhật bộ đệm."""
        if frame_bgr is None:
            return
        ret, jpeg = cv2.imencode('.jpg', frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, quality])
        if ret:
            with self.lock:
                self.latest_jpeg = jpeg.tobytes()

    def get_frame(self) -> Optional[bytes]:
        with self.lock:
            return self.latest_jpeg

    def start(self) -> bool:
        """Khởi động Web Server trong tiến trình daemon ngầm."""
        streamer_self = self

        class StreamRequestHandler(BaseHTTPRequestHandler):
            def log_message(self, format, *args):
                pass  # Tắt log spam HTTP request trên terminal

            def do_GET(self):
                if self.path in ['/', '/index.html']:
                    html = """<!DOCTYPE html>
<html lang="vi">
<head>
    <meta charset="utf-8">
    <title>ISILAB VIO - Live 3D Stream</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        * { box-sizing: border-box; }
        body {
            margin: 0;
            padding: 16px;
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
            margin-bottom: 12px;
        }
        h1 {
            margin: 0 0 6px 0;
            font-size: 1.35rem;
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
            padding: 4px 10px;
            border-radius: 9999px;
            font-size: 0.78rem;
            font-weight: 600;
            border: 1px solid rgba(16, 185, 129, 0.25);
        }
        .badge-alt {
            color: #38bdf8;
            border-color: rgba(56, 189, 248, 0.25);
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
            margin-top: 14px;
            font-size: 0.78rem;
            color: #64748b;
            text-align: center;
        }
    </style>
</head>
<body>
    <div class="header">
        <h1>ISILAB VIO &bull; REAL-TIME 3D RECONSTRUCTION & 6-DoF POSE</h1>
        <div class="badges">
            <span class="badge">&bull; LIVE STREAM ACTIVE</span>
            <span class="badge badge-alt">Asus Xtion Pro RGB-D</span>
            <span class="badge">Dual IMU ESP32-C6 [PX4_EKF]</span>
            <span class="badge badge-alt">MSCKF Backend</span>
        </div>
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

                elif self.path == '/stream.mjpg':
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
            self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
            self.thread.start()
            return True
        except Exception as e:
            print(f"[WEB_STREAM] Khong the mo port {self.port}: {e}")
            return False

    def stop(self):
        """Dừng server web an toàn."""
        self.running = False
        if self.server:
            try:
                self.server.shutdown()
                self.server.server_close()
            except Exception:
                pass
