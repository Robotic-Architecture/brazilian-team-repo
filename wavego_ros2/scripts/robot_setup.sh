#!/bin/bash
# One-time setup, to run ON THE ROBOT (Raspberry Pi):   bash robot_setup.sh
# Installs Docker (needs Internet: connect the robot to a Wi-Fi with Internet first),
# then checks the serial port and the IMX296 camera.
set -e

echo "== architecture: $(uname -m)  ($(cat /proc/device-tree/model 2>/dev/null | tr -d '\0'))"
if [ "$(uname -m)" != "aarch64" ]; then
    echo "!! 64-bit OS (aarch64) required: ROS 2 Jazzy images do not exist for 32-bit ARM"; exit 1
fi

if ! command -v docker >/dev/null; then
    echo "== installing Docker"
    curl -fsSL https://get.docker.com | sudo sh
    sudo usermod -aG docker "$USER"
    echo "   log out and back in (or reboot) so that 'docker' works without sudo"
fi
docker compose version || echo "!! docker compose plugin missing"

echo "== serial ports"
ls -l /dev/serial0 /dev/ttyAMA0 2>/dev/null || echo "!! no UART device: enable it (sudo raspi-config > Interface > Serial)"

echo "== Waveshare app (uses the same serial port)"
if pgrep -f ugv_rpi/app.py >/dev/null; then
    echo "   running -> stop it before 'docker compose up':  pkill -f ugv_rpi/app.py"
    echo "   (to disable it at boot: crontab -e and comment the app.py line)"
else
    echo "   not running"
fi

echo "== camera (IMX296)"
if command -v rpicam-hello >/dev/null; then
    rpicam-hello --list-cameras || true
else
    libcamera-hello --list-cameras 2>/dev/null || echo "   rpicam-apps not installed"
fi
echo "   if no camera is listed: add 'dtoverlay=imx296' to /boot/firmware/config.txt and reboot"
