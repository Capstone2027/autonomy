#!/usr/bin/env bash
# Raspberry Pi 3 B+ (Bookworm 64-bit) setup for the airside software.   sudo deploy/provision_pi.sh
#   - camera + OpenCV + AprilTag + DroneCAN in a venv
#   - Waveshare RS485 CAN HAT (MCP2515 on SPI, interrupt GPIO 25) as can0 at 1 Mbps, up at boot
# Crystal: 12 MHz on current HATs (default). Read the can on the HAT: if it says 8.000, run
#   sudo CAN_OSC=8000000 deploy/provision_pi.sh
set -e
[ "$(id -u)" = 0 ] || { echo "run with sudo"; exit 1; }
REPO="$(cd "$(dirname "$0")/.." && pwd)"
USER_NAME="${SUDO_USER:-pi}"
OSC="${CAN_OSC:-12000000}"
CFG=/boot/firmware/config.txt; [ -f "$CFG" ] || CFG=/boot/config.txt

apt-get update
apt-get install -y git can-utils python3-venv python3-picamera2 python3-opencv python3-numpy

# CAN HAT overlay
grep -q "^dtparam=spi=on" "$CFG" || echo "dtparam=spi=on" >> "$CFG"
sed -i '/dtoverlay=mcp2515-can0/d' "$CFG"
echo "dtoverlay=mcp2515-can0,oscillator=${OSC},interrupt=25,spimaxfrequency=2000000" >> "$CFG"

# can0 up at boot, 1 Mbps (must match CAN_P2_BITRATE on the Cube and the power board)
cat > /etc/systemd/system/can0.service <<UNIT
[Unit]
Description=CAN bus can0 at 1 Mbps
After=network.target
ConditionPathExists=/sys/class/net/can0
[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/sbin/ip link set can0 up type can bitrate 1000000 restart-ms 100
ExecStart=/sbin/ip link set can0 txqueuelen 1000
ExecStop=/sbin/ip link set can0 down
[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable can0.service

# Python venv. --system-site-packages = use apt's picamera2/OpenCV (pip builds are too slow on a Pi 3).
# Do NOT install python-can: pydronecan then uses it and breaks; without it uses its own SocketCAN driver.
sudo -u "$USER_NAME" python3 -m venv --system-site-packages "/home/$USER_NAME/drone-venv"
sudo -u "$USER_NAME" "/home/$USER_NAME/drone-venv/bin/pip" install --upgrade pip wheel setuptools
sudo -u "$USER_NAME" "/home/$USER_NAME/drone-venv/bin/pip" install dronecan piexif psutil pyyaml
# AprilTag detector: pupil-apriltags has no 32-bit (armv7l) wheel and fails to build on Bullseye; pyapriltags is the same
# C library with the same Python API and ships an armv7l wheel. The code imports whichever is installed.
sudo -u "$USER_NAME" "/home/$USER_NAME/drone-venv/bin/pip" install pupil-apriltags \
  || sudo -u "$USER_NAME" "/home/$USER_NAME/drone-venv/bin/pip" install pyapriltags
# pymavlink is only for tests/cube_bench.py (USB checks); the flight code uses CAN. Do not fail setup over it.
sudo -u "$USER_NAME" "/home/$USER_NAME/drone-venv/bin/pip" install pymavlink || echo "pymavlink not installed (only needed for tests/cube_bench.py)"
sudo -u "$USER_NAME" "/home/$USER_NAME/drone-venv/bin/pip" uninstall -y python-can 2>/dev/null || true

echo
echo "Done. Reboot, then check:"
echo "  ip -details link show can0        -> state UP, bitrate 1000000"
echo "  candump can0                      -> frames from the Cube (node 10)"
echo "  rpicam-hello --list-cameras       -> imx708   (Bullseye: libcamera-hello --list-cameras)"
echo "  source ~/drone-venv/bin/activate && python3 onboard/airside_bus.py --iface can0"
