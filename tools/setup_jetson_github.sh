#!/bin/bash
# ==============================================================================
# ISILAB - Script thiết lập GitHub SSH & Git Credentials nhanh cho Jetson Nano
# Cách dùng: bash setup_jetson_github.sh
# ==============================================================================

echo "=================================================================="
echo "    ISILAB - THIET LAP GITHUB SSH & GIT TREN JETSON NANO"
echo "=================================================================="

# 1. Cài đặt git nếu chưa có
if ! command -v git &> /dev/null; then
    echo "[1/4] Dang cai dat Git..."
    sudo apt-get update && sudo apt-get install -y git
else
    echo "[1/4] Git da duoc cai dat: $(git --version)"
fi

# 2. Tạo thư mục ~/.ssh và phân quyền an toàn
mkdir -p ~/.ssh
chmod 700 ~/.ssh

# 3. Thêm fingerprint của github.com vào known_hosts để không bị hỏi xác nhận
echo "[2/4] Cap nhat GitHub Host Keys..."
ssh-keyscan -t ed25519,rsa github.com >> ~/.ssh/known_hosts 2>/dev/null
chmod 644 ~/.ssh/known_hosts

# 4. Kiểm tra hoặc tạo SSH Key
SSH_KEY="$HOME/.ssh/id_ed25519"

if [ -f "$SSH_KEY" ]; then
    echo "[3/4] Da tim thay SSH Key tai: $SSH_KEY"
    chmod 600 "$SSH_KEY"
    chmod 644 "${SSH_KEY}.pub" 2>/dev/null
else
    echo "[3/4] Chua co SSH Key. Dang tao cap khoa SSH ed25519 moi..."
    ssh-keygen -t ed25519 -C "jetson-nano@isilab" -f "$SSH_KEY" -N ""
    chmod 600 "$SSH_KEY"
    chmod 644 "${SSH_KEY}.pub"
    echo "=================================================================="
    echo "DAY LA KHOA CONG KHAI (PUBLIC KEY) CUA BAN:"
    echo "------------------------------------------------------------------"
    cat "${SSH_KEY}.pub"
    echo "------------------------------------------------------------------"
    echo "Hay copy dong tren va dan vao: https://github.com/settings/keys"
    echo "=================================================================="
fi

# 5. Cấu hình credential helper để nhớ token nếu dùng HTTPS
git config --global credential.helper store

# 6. Kiểm tra kết nối tới GitHub
echo "[4/4] Kiem tra xac thuc voi GitHub..."
ssh -T -o StrictHostKeyChecking=accept-new git@github.com
