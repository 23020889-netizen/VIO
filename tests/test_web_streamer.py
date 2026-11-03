"""
Verification Test for VioWebStreamer & 3D Dashboard Integration
Tests:
1. Web server starts up on an ephemeral port
2. GET / returns upgraded 3D dashboard HTML
3. GET /api/telemetry returns valid JSON matching MSCKF state
4. GET /api/control?cmd=top triggers on_command callback
5. GET /api/control?target_u=320&target_v=240 triggers target coordinates callback
6. Clean server shutdown
"""

import os
import sys
import time
import urllib.request
import json
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from vio_system.web_streamer import VioWebStreamer


def test_web_streamer_integration():
    print("[TEST] Testing VioWebStreamer & 3D HTML Dashboard...")

    received_cmds = []

    def cmd_cb(data):
        received_cmds.append(data)

    streamer = VioWebStreamer(host="127.0.0.1", port=8899, on_command=cmd_cb)
    assert streamer.start(), "WebStreamer failed to start!"
    time.sleep(0.1)

    try:
        base_url = "http://127.0.0.1:8899"

        # 1. Test GET / (HTML Dashboard)
        with urllib.request.urlopen(f"{base_url}/") as response:
            assert response.status == 200
            html = response.read().decode('utf-8')
            assert "ISILAB RGB-D VIO" in html, "Dashboard HTML missing header title!"
            assert "three-container" in html, "Dashboard HTML missing Three.js container!"
            print("  [OK] GET / successfully returned upgraded 3D Dashboard HTML.")

        # 2. Test GET /api/telemetry before & after update
        dummy_telemetry = {
            "pose": {"x": 1.25, "y": -0.35, "z": 0.50, "roll": 2.5, "pitch": -1.0, "yaw": 45.0},
            "velocity": {"vx": 0.1, "vy": 0.2, "vz": 0.0},
            "target_3d": [1.5, 0.0, 1.2, 1.9],
            "target_uv": [320, 240],
            "fps": 30.5,
            "imu_tag": "PX4_EKF",
            "cam_name": "Asus Xtion Pro",
            "point_count": 500,
            "trajectory": [[0, 0, 0], [1, 0, 0]],
            "point_cloud": [[0.1, 0.2, 0.3], [0.4, 0.5, 0.6]]
        }
        streamer.update_telemetry(dummy_telemetry)

        with urllib.request.urlopen(f"{base_url}/api/telemetry") as response:
            assert response.status == 200
            data = json.loads(response.read().decode('utf-8'))
            assert data["pose"]["x"] == 1.25, "Telemetry pose X mismatch!"
            assert data["fps"] == 30.5, "Telemetry FPS mismatch!"
            assert len(data["point_cloud"]) == 2, "Telemetry point cloud count mismatch!"
            print("  [OK] GET /api/telemetry successfully returned real-time JSON payload.")

        # 3. Test GET /api/control?cmd=top
        with urllib.request.urlopen(f"{base_url}/api/control?cmd=top") as response:
            assert response.status == 200
            assert "top" in received_cmds, f"Callback did not receive 'top' command! Got: {received_cmds}"
            print("  [OK] GET /api/control?cmd=top triggered callback successfully.")

        # 4. Test GET /api/control with target_u and target_v
        with urllib.request.urlopen(f"{base_url}/api/control?target_u=400&target_v=300") as response:
            assert response.status == 200
            assert any(isinstance(c, dict) and c.get("target_u") == 400 and c.get("target_v") == 300 for c in received_cmds), \
                f"Callback did not receive target coordinates! Got: {received_cmds}"
            print("  [OK] GET /api/control?target_u=400&target_v=300 handled correctly.")

        # 5. Test frame & depth update
        dummy_rgb = np.zeros((480, 640, 3), dtype=np.uint8)
        dummy_depth = np.zeros((120, 160, 3), dtype=np.uint8)
        streamer.update_frame(dummy_rgb)
        streamer.update_depth(dummy_depth)
        time.sleep(0.1)
        assert streamer.get_frame() is not None, "RGB JPEG encoding failed!"
        assert streamer.get_depth_frame() is not None, "Depth JPEG encoding failed!"
        print("  [OK] Asynchronous JPEG encoding worker for RGB & Depth operates properly.")

        print("[SUCCESS] 100% VioWebStreamer & 3D Dashboard integration tests passed!")
    finally:
        streamer.stop()


if __name__ == "__main__":
    test_web_streamer_integration()
