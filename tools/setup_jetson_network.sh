#!/bin/bash
# ==============================================================================
# ISILAB - Script cấu hình IP tĩnh & Nhận mạng chia sẻ từ Laptop cho Jetson Nano
# Cách dùng trên Jetson Nano: sudo bash setup_jetson_network.sh
# ==============================================================================

echo "=================================================================="
echo "    ISILAB - CAU HINH ETHERNET STATIC IP CHO JETSON NANO"
echo "=================================================================="

# 1. Tự động tìm giao diện mạng Ethernet (thường là eth0)
IFACE=$(ip -o link show | awk -F': ' '{print $2}' | grep -E '^eth|^en' | head -n 1)

if [ -z "$IFACE" ]; then
    IFACE="eth0"
fi

echo "[1/4] Giao dien mang Ethernet duoc chon: $IFACE"

# 2. Cấu hình IP tĩnh: 192.168.137.100, Gateway: 192.168.137.1 (Laptop)
STATIC_IP="192.168.137.100"
NETMASK="255.255.255.0"
GATEWAY="192.168.137.1"
DNS1="8.8.8.8"
DNS2="1.1.1.1"

echo "[2/4] Dang dat IP tinh: $STATIC_IP | Gateway: $GATEWAY..."

# Tìm tên kết nối NetworkManager tương ứng
CONN_NAME=$(nmcli -t -f NAME,DEVICE connection show --active | grep "$IFACE" | cut -d: -f1)

if [ -z "$CONN_NAME" ]; then
    CONN_NAME=$(nmcli -t -f NAME,TYPE connection show | grep "802-3-ethernet" | head -n 1 | cut -d: -f1)
fi

if [ -n "$CONN_NAME" ]; then
    echo "   -> Phat hien ket noi NetworkManager: '$CONN_NAME'"
    nmcli connection modify "$CONN_NAME" ipv4.addresses "$STATIC_IP/24"
    nmcli connection modify "$CONN_NAME" ipv4.gateway "$GATEWAY"
    nmcli connection modify "$CONN_NAME" ipv4.dns "$DNS1 $DNS2 $GATEWAY"
    nmcli connection modify "$CONN_NAME" ipv4.method manual
    nmcli connection up "$CONN_NAME"
else
    echo "   -> Su dung cau hinh truc tiep iproute2 / ifconfig..."
    ip addr flush dev "$IFACE"
    ip addr add "$STATIC_IP/24" dev "$IFACE"
    ip link set "$IFACE" up
    ip route del default 2>/dev/null
    ip route add default via "$GATEWAY" dev "$IFACE"
fi

# 3. Cập nhật DNS phân giải tên miền
echo "[3/4] Cap nhat may chu DNS ($DNS1, $DNS2)..."
echo "nameserver $DNS1" | tee /etc/resolv.conf > /dev/null
echo "nameserver $DNS2" | tee -a /etc/resolv.conf > /dev/null
echo "nameserver $GATEWAY" | tee -a /etc/resolv.conf > /dev/null

# 4. Kiểm tra thông mạng
echo "[4/4] Kiem tra ket noi..."
echo -n "   - Ping toi Laptop ($GATEWAY): "
if ping -c 2 -W 2 "$GATEWAY" > /dev/null 2>&1; then
    echo "THANH CONG (OK)"
else
    echo "CHUA THAY PHAN HOI (Kiem tra lai day mang hoac Firewall Windows)"
fi

echo -n "   - Ping ra Internet (8.8.8.8): "
if ping -c 2 -W 3 8.8.8.8 > /dev/null 2>&1; then
    echo "THANH CONG (Da co Internet tren Jetson Nano!)"
else
    echo "CHUA RA DUOC INTERNET (Kiem tra xem laptop co bat share mang Wi-Fi chua)"
fi

echo "=================================================================="
echo "Hoan tat! Dia chi IP cua Jetson Nano la: $STATIC_IP"
echo "Tu laptop Windows, ban co the SSH vao bang lenh:"
echo "   ssh <username_jetson>@$STATIC_IP"
echo "=================================================================="
