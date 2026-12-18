#!/usr/bin/env bash
# Run ON THE ROBOT, as your normal user (not root):
#   ./service/install.sh            start MockBOTQ at every boot
#   ./service/install.sh --remove   undo
# It is a systemd *user* service, so start/stop/restart over SSH need no sudo.
set -euo pipefail
[ "$(id -u)" -ne 0 ] || { echo "run as your normal user, not root" >&2; exit 1; }

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
UNIT="$HOME/.config/systemd/user/mockbotq.service"
ENVF="$HOME/.config/mockbotq.env"

if [ "${1:-}" = "--remove" ]; then
  systemctl --user disable --now mockbotq 2>/dev/null || true
  rm -f "$UNIT"
  systemctl --user daemon-reload
  echo "removed ($ENVF kept)"
  exit 0
fi

id -nG | grep -qw arduino-router || {
  echo "you are not in the arduino-router group:  sudo usermod -aG arduino-router $USER  then reboot" >&2
  exit 1
}
WS_SETUP="${WS_SETUP:-$HOME/ros2_ws/install/setup.bash}"
[ -f "$WS_SETUP" ] || { echo "$WS_SETUP not found: build your ROS workspace first (INSTALLATION.md)" >&2; exit 1; }

mkdir -p "$(dirname "$UNIT")"
if [ ! -f "$ENVF" ]; then
  cat > "$ENVF" <<CONF
# Must match the desktop.
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
ROS_SETUP=${ROS_SETUP:-/opt/ros/lyrical/setup.bash}
# The workspace with mockbotq_bringup, arduino_router_ros, teleop_twist_joy, the LD19 driver.
WS_SETUP=$WS_SETUP
CONF
fi

cat > "$UNIT" <<CONF
[Unit]
Description=MockBOTQ robot base (ROS 2)

[Service]
Type=exec
EnvironmentFile=$ENVF
Environment=MOCKBOTQ_SERVICE=1
Environment=PYTHONUNBUFFERED=1
ExecStart=/bin/bash -lc 'exec "$REPO/run.sh" --skip-flash'
KillSignal=SIGINT
KillMode=mixed
TimeoutStopSec=15
Restart=on-failure
RestartSec=5

[Install]
WantedBy=default.target
CONF

systemctl --user daemon-reload
systemctl --user enable mockbotq
if [ "$(loginctl show-user "$USER" -p Linger --value 2>/dev/null)" != yes ]; then
  echo "enabling linger, so the service starts at boot without anyone logging in (needs sudo once)"
  sudo loginctl enable-linger "$USER"
fi
echo "installed. Start it now with:  systemctl --user start mockbotq"
echo "Settings (ROS_DOMAIN_ID, ROS_SETUP, WS_SETUP): $ENVF"
