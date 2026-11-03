#!/bin/bash
# ==============================================================================
# ISILAB - Script cài đặt Driver OpenNI2 & Quyền USB cho Asus Xtion Pro trên Jetson Nano
# Cách dùng: sudo bash tools/install_xtion_jetson.sh
# ==============================================================================

set -e

echo "=================================================================="
echo "    ISILAB - CAI DAT DRIVER ASUS XTION PRO CHO JETSON NANO"
echo "=================================================================="

# 1. Cài đặt các gói thư viện OpenNI2 & libusb chính thức của Ubuntu
echo "[1/4] Dang cai dat libopenni2-dev, openni2-utils, libusb va python3-pip..."
sudo apt-get update
sudo apt-get install -y libopenni2-dev libopenni2-0 openni2-utils libusb-1.0-0-dev python3-pip python3-setuptools python3-dev

# 2. Cấu hình quyền truy cập cổng USB (Udev Rules) cho Asus Xtion Pro (VID 1D27, PID 0601)
echo "[2/4] Cau hinh quy tac udev rules (557-primesense-usb.rules)..."
RULE_FILE="/etc/udev/rules.d/557-primesense-usb.rules"

sudo bash -c "cat > $RULE_FILE" << 'EOF'
# PrimeSense / Asus Xtion Pro USB Rules
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0601", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0600", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0500", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0400", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0300", MODE="0666", GROUP="plugdev"
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0200", MODE="0666", GROUP="plugdev"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger
sudo usermod -aG plugdev $USER 2>/dev/null || true

# 3. Cài đặt module primesense cho Python 3
echo "[3/4] Cai dat thu vien primesense cho Python..."
python3 -m pip install primesense || pip3 install primesense

# 4. Kiểm tra thiết bị trên bus USB
echo "[4/4] Kiem tra phan cung Asus Xtion Pro tren cong USB..."
if lsusb | grep -qi "1d27"; then
    echo "=================================================================="
    echo "   [THANH CONG] Da phat hien phan cung Asus Xtion Pro tren USB!"
    lsusb | grep -i "1d27"
    echo "=================================================================="
    echo "Ban co the chay ung dung xem thu truc tiep bang lenh:"
    echo "   NiViewer"
    echo "Hoac chay thang he thong VIO chinh thuc:"
    echo "   python3 run_vio.py --mode xtion"
    echo "=================================================================="
else
    echo "=================================================================="
    echo "   [CANH BAO] Chua cam camera Asus Xtion Pro vao cong USB Jetson!"
    echo "   Hay cam camera vao cong USB 2.0/3.0 roi chay lai script nay."
    echo "=================================================================="
fi
