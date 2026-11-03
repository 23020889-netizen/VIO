#!/usr/bin/env python3
"""
ISILAB - Script kiểm tra nhanh Camera Asus Xtion Pro trên Jetson Nano (Hỗ trợ cả chế độ Headless qua SSH)
Chạy lệnh: python3 tools/test_xtion_linux.py
"""
import sys
import time
import numpy as np

def test_xtion():
    print("=" * 65)
    print("   ISILAB - KIEM TRA CAMERA ASUS XTION PRO TREN JETSON NANO")
    print("=" * 65)

    try:
        from primesense import openni2
    except ImportError:
        print("[LOI] Chua cai dat thu vien 'primesense' cho Python!")
        print("Hay chay: pip3 install primesense")
        return False

    print("[1/4] Khoi tao OpenNI2 tu he thong Linux...")
    try:
        openni2.initialize()
    except Exception as e:
        # Thu cac duong dan tieu chuan tren Ubuntu ARM64
        search_paths = [
            "/usr/lib/OpenNI2/Drivers",
            "/usr/lib/aarch64-linux-gnu/OpenNI2/Drivers",
            "/usr/lib"
        ]
        initialized = False
        for p in search_paths:
            try:
                openni2.initialize(p)
                initialized = True
                break
            except Exception:
                pass
        if not initialized:
            print(f"[LOI] Khong the khoi tao OpenNI2: {e}")
            print("Hay chay: sudo bash tools/install_xtion_jetson.sh")
            return False

    print("[2/4] Dang tim kiem va mo thiet bi Asus Xtion Pro...")
    try:
        dev = openni2.Device.open_any()
        info = dev.get_device_info()
        print(f"   -> Ten thiet bi: {info.name.decode('utf-8', errors='ignore')}")
        print(f"   -> Hang san xuat: {info.vendor.decode('utf-8', errors='ignore')}")
        print(f"   -> URI: {info.uri.decode('utf-8', errors='ignore')}")
    except Exception as e:
        print(f"\n[THAT BAI] Khong tim thay camera Asus Xtion Pro!")
        print(f"Chi tiet: {e}")
        print("\nGOI Y KHAC PHUC:")
        print("1. Kiem tra xem da cam chac cap USB camera vao Jetson chua: lsusb | grep -i 1d27")
        print("2. Kiem tra quyen udev rules: sudo bash tools/install_xtion_jetson.sh")
        openni2.unload()
        return False

    print("[3/4] Khoi dong luong Depth (16-bit) va Color (RGB)...")
    try:
        depth_stream = dev.create_depth_stream()
        color_stream = dev.create_color_stream()

        depth_stream.configure_mode(640, 480, 30, openni2.PIXEL_FORMAT_DEPTH_1_MM)
        color_stream.configure_mode(640, 480, 30, openni2.PIXEL_FORMAT_RGB888)

        depth_stream.start()
        color_stream.start()

        # Cho 1 giay de cam on dinh luong quang hoc
        time.sleep(1.0)

        d_frame = depth_stream.read_frame()
        c_frame = color_stream.read_frame()

        d_data = np.frombuffer(d_frame.get_buffer_as_uint16(), dtype=np.uint16).reshape(d_frame.height, d_frame.width)
        c_data = np.frombuffer(c_frame.get_buffer_as_uint8(), dtype=np.uint8).reshape(c_frame.height, c_frame.width, 3)

        valid_pts = np.count_nonzero(d_data)
        min_depth = np.min(d_data[d_data > 0]) if valid_pts > 0 else 0
        max_depth = np.max(d_data) if valid_pts > 0 else 0

        print(f"   -> Luong Depth: {d_frame.width}x{d_frame.height} | Diem do hop le: {valid_pts} | Khoang cach: {min_depth}mm - {max_depth}mm")
        print(f"   -> Luong Color: {c_frame.width}x{c_frame.height} | RGB buffer: {c_data.shape}")

        depth_stream.stop()
        color_stream.stop()
        dev.close()
        openni2.unload()

        print("\n" + "=" * 65)
        print("   [THANH CONG RUC RO] CAMERA ASUS XTION PRO HOAT DONG 100%!")
        print("   San sang chay he thong VIO: python3 run_vio.py --mode xtion")
        print("=" * 65)
        return True

    except Exception as e:
        print(f"[LOI] Khong the doc du lieu tu luong camera: {e}")
        openni2.unload()
        return False

if __name__ == '__main__':
    test_xtion()
