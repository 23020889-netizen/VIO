#!/usr/bin/env python3
"""
ISILAB VIO - Cong cu kiem thu doc du lieu IMU da cam bien tu ESP32
Ho tro doc va kiem tra: [PX4_EKF], [MPU6050], [Xsens], [PX4_PID], [ESC_QUAD]

Cach dung tren Jetson:
    python3 tools/test_imu_raw.py --port /dev/ttyACM0 --baud 115200
    python3 tools/test_imu_raw.py --raw
"""

import sys
import os
import time
import re
import argparse

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[ERROR] Thieu thu vien pyserial! Cai dat bang: pip3 install pyserial")
    sys.exit(1)


def parse_imu_line(line: str):
    """Tach du lieu tu dong text Serial theo dinh dang chuan."""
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
            return {
                "tag": tag,
                "r": float(m_r.group(1)),
                "p": float(m_p.group(1)),
                "y": float(m_y.group(1)),
                "ax": float(m_acc.group(1)),
                "ay": float(m_acc.group(2)),
                "az": float(m_acc.group(3)),
                "gx": float(m_gyr.group(1)),
                "gy": float(m_gyr.group(2)),
                "gz": float(m_gyr.group(3)),
                "raw": line
            }
        except ValueError:
            return None
    return {"tag": tag, "raw": line}


def main():
    parser = argparse.ArgumentParser(description="ISILAB - Kiem thu luong IMU ESP32")
    parser.add_argument("--port", type=str, default=None, help="Cong Serial (mac dinh: tu dong do tim)")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate (mac dinh: 115200)")
    parser.add_argument("--raw", action="store_true", help="In truc tiep toan bo dong text tho tu Serial")
    args = parser.parse_args()

    print("=" * 70)
    print("   ISILAB - KIEM THU LUONG DU LIEU IMU DA CAM BIEN (ESP32-C6)")
    print("=" * 70)

    # 1. Liet ke toan bo cac cong Serial hien co tren may
    available_ports = list(serial.tools.list_ports.comports())
    print("\n[DANH SACH CONG SERIAL DANG KET NOI]:")
    if not available_ports:
        print("  --> KHONG TIM THAY CONG SERIAL NAO! Hay kiem tra day cap USB.")
    else:
        for p in available_ports:
            hwid = p.hwid or "N/A"
            print(f"  * {p.device:<15} | {p.description} | HWID: {hwid}")

    target_port = args.port
    if not target_port:
        if available_ports:
            target_port = available_ports[0].device
            print(f"\n[AUTO-DETECT] Tu dong chon cong: {target_port}")
        else:
            target_port = "/dev/ttyACM0"
            print(f"\n[FALLBACK] Mac dinh su dung: {target_port}")

    print(f"\n-> Dang mo cong: {target_port} @ {args.baud} baud...")

    try:
        ser = serial.Serial(target_port, args.baud, timeout=0.5)
        
        # KÍCH HOẠT DTR / RTS - QUAN TRỌNG ĐỐI VỚI ESP32-C6 USB-CDC TRÊN LINUX:
        # Nếu không set DTR=True, chip ESP32 USB-CDC sẽ tạm dừng và không bắn dữ liệu!
        try:
            ser.dtr = True
            ser.rts = True
            time.sleep(0.1)
        except Exception as e_dtr:
            print(f"[WARN] Khong the set DTR/RTS: {e_dtr}")

    except Exception as e:
        print(f"\n[ERROR] Khong the mo cong {target_port}: {e}")
        print("\n[HUONG DAN KHAC PHUC]:")
        print(f"1. Cap quyen truy cap Serial: sudo chmod 666 {target_port}")
        print("2. Them user vao nhom dialout: sudo usermod -a -G dialout $USER")
        print("3. Kiem tra xem ModemManager co dang chiem cong: sudo systemctl stop ModemManager")
        sys.exit(1)

    print(f"[OK] Da ket noi thanh cong voi {target_port} (DTR/RTS da bat)!\n")
    print("Dang lang nghe du lieu... Nhan Ctrl+C de dung kiem thu.\n")

    counts = {}
    last_data = {}
    start_time = time.time()
    last_print = time.time()
    no_data_warned = False
    total_lines = 0

    try:
        while True:
            # Neu qua 3 giay khong co bat ky byte nao den
            elapsed = time.time() - start_time
            if total_lines == 0 and elapsed > 3.0 and not no_data_warned:
                no_data_warned = True
                print("-" * 70)
                print(f"[CANH BAO] Da qua {elapsed:.1f}s nhung CHUA NHAN DUOC BYTE NAO tu {target_port}!")
                print("Kiem tra ngay cac nguyen nhan sau tren Jetson:")
                print("1. ModemManager dang chiem cong: Chay 'sudo systemctl stop ModemManager'")
                print("2. Tien trinh Python cu chua tat: Chay 'pkill -f run_vio.py'")
                print("3. Xem ten cong kernel vua nhan: Chay 'dmesg | tail -n 20'")
                print("Dang tiep tuc cho du lieu...")
                print("-" * 70)

            # Doc dong
            line_bytes = ser.readline()
            if not line_bytes:
                continue

            line = line_bytes.decode('utf-8', errors='ignore').strip()
            if not line:
                continue

            total_lines += 1

            if args.raw:
                print(f"[RAW #{total_lines}] {line}")
                continue

            # In truc tiep cac dong nhan duoc trong 5 dong dau tien de nguoi dung thay ngay
            if total_lines <= 5:
                print(f"[RX TRUC TIEP] {line}")

            parsed = parse_imu_line(line)
            if parsed:
                tag = parsed["tag"]
                counts[tag] = counts.get(tag, 0) + 1
                last_data[tag] = parsed

            # In cap nhat dinh ky moi 0.5s
            cur_time = time.time()
            if cur_time - last_print >= 0.5:
                last_print = cur_time
                elapsed = max(cur_time - start_time, 0.1)

                print("\033[H\033[J", end="")  # Clear man hinh terminal
                print("=" * 70)
                print(f"   ISILAB IMU MONITOR - Thoi gian chay: {elapsed:.1f}s | Tong dong nhan: {total_lines}")
                print("=" * 70)

                for tag in sorted(last_data.keys()):
                    d = last_data[tag]
                    rate = counts[tag] / elapsed
                    is_optimal = " (OPTIMAL CHO VIO)" if tag == "PX4_EKF" else ""
                    print(f"\n[{tag:<10}] {rate:5.1f} Hz | Tong: {counts[tag]:4d} goi{is_optimal}")
                    if "r" in d:
                        print(f"   Goc RPY:  Roll: {d['r']:+6.1f}* | Pitch: {d['p']:+6.1f}* | Yaw: {d['y']:+6.1f}*")
                        print(f"   Gia toc:  X: {d['ax']:+6.2f}  | Y: {d['ay']:+6.2f}  | Z: {d['az']:+6.2f} (m/s^2 hoac g)")
                        print(f"   Gyro:     X: {d['gx']:+6.1f}  | Y: {d['gy']:+6.1f}  | Z: {d['gz']:+6.1f} (deg/s)")
                    else:
                        print(f"   Text: {d['raw']}")

                print("\n" + "-" * 70)
                if "PX4_EKF" in counts:
                    print(" [XAC NHAN VIO]: Goi [PX4_EKF] DANG HOAT DONG TOT! He thong VIO san sang.")
                else:
                    print(f" [THONG BAO]: Da nhan {total_lines} dong. Dang cho goi [PX4_EKF]...")
                print("-" * 70)

    except KeyboardInterrupt:
        print("\n\n[INFO] Dung kiem thu boi nguoi dung.")
    finally:
        ser.close()
        print("[INFO] Da dong cong Serial an toan.")


if __name__ == '__main__':
    main()
