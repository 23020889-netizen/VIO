#!/bin/bash
# Script cài đặt môi trường và quyền USB cho ISILAB VIO trên Jetson
set -e

echo "=== [1/3] Cai dat goi he thong & OpenNI2 ==="
sudo apt-get update
sudo apt-get install -y libopenni2-0 libopenni2-dev openni2-utils python3-pip g++

echo "=== [2/3] Cai dat thu vien Python ==="
pip3 install -r requirements.txt

echo "=== [3/3] Cau hinh quyen USB (ASUS Xtion Pro Live & Serial IMU) ==="
cat << 'EOF' | sudo tee /etc/udev/rules.d/99-isilab-vio.rules > /dev/null
# ASUS Xtion Pro Live (OpenNI2)
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0601", MODE="0666"
SUBSYSTEM=="usb", ATTR{idVendor}=="1d27", ATTR{idProduct}=="0600", MODE="0666"
EOF

sudo usermod -aG dialout "$USER"
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "=== Hoan tat! Hay rut cam lai USB hoac reboot neu can. ==="
echo "Chay thu nghiem khong IMU: python3 run_vio.py --mode xtion --headless --no-imu --web-port 8080"
echo "Chay thu nghiem co IMU:    python3 run_vio.py --mode xtion --headless --port /dev/ttyUSB0 --baud 115200 --web-port 8080"
