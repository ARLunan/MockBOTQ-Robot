#!/usr/bin/env bash
# One command: flash the STM32H5 sketch, check the ROS workspace, launch the robot.
# It does NOT build ROS packages: build ~/ros2_ws yourself first (INSTALLATION.md).
#
#   ./run.sh                          flash MCU + launch robot.launch.py
#   ./run.sh --milestone 2            select bring-up stage 1-4, then flash + launch
#   ./run.sh --skip-flash             reuse the sketch already on the MCU
#   ./run.sh --base-only              launch only base.launch.py (the MCU side)
#   ./run.sh -- use_camera:=false     everything after -- goes to the launch file
#   ROS_SETUP=/opt/ros/lyrical/setup.bash   ROS install   (default)
#   WS_SETUP=~/ros2_ws/install/setup.bash   your built workspace (default)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
WS_SETUP="${WS_SETUP:-$HOME/ros2_ws/install/setup.bash}"
FLASH=1
MILESTONE=""
LAUNCH_FILE=robot.launch.py
LAUNCH_ARGS=()

while [ $# -gt 0 ]; do
  case "$1" in
    --skip-flash) FLASH=0 ;;
    --skip-build) ;;        # old option: run.sh no longer builds anything
    --base-only) LAUNCH_FILE=base.launch.py ;;
    --milestone)
      MILESTONE="${2:-}"
      [[ "$MILESTONE" =~ ^[1-4]$ ]] || { echo "--milestone needs 1, 2, 3 or 4" >&2; exit 2; }
      shift ;;
    --) shift; LAUNCH_ARGS=("$@"); break ;;
    -h|--help) sed -n '2,11p' "$0"; exit 0 ;;
    *) echo "unknown option: $1" >&2; exit 2 ;;
  esac
  shift
done

if [ -n "$MILESTONE" ] && [ "$FLASH" -eq 0 ]; then
  echo "--milestone changes the sketch, so it cannot be combined with --skip-flash" >&2
  exit 2
fi

# Two copies of the stack would fight over the MCU.
if [ -z "${MOCKBOTQ_SERVICE:-}" ] && systemctl --user is-active --quiet mockbotq 2>/dev/null; then
  echo "!! the mockbotq service is already running. Stop it first:" >&2
  echo "!!   systemctl --user stop mockbotq" >&2
  exit 1
fi

# ---- 1. MCU: compile + upload ----
if [ "$FLASH" -eq 1 ]; then
  MCU="$HERE/q_ros_base"
  if [ -n "$MILESTONE" ]; then
    sed -i -E "s/^#define MILESTONE .*/#define MILESTONE $MILESTONE/" "$MCU/sketch/milestone.h"
  fi
  M="$(sed -n -E 's/^#define MILESTONE ([0-9]+).*/\1/p' "$MCU/sketch/milestone.h")"
  if [ "$M" = 4 ]; then
    echo "!! MILESTONE 4: the motors are live. Put the robot on a stand, wheels off the ground."
    if [ -t 0 ]; then
      read -r -p "   Type yes to flash: " ok
      [ "$ok" = yes ] || { echo "aborted"; exit 1; }
    fi
  fi
  LIB="$MCU/libs/Arduino_RouterBridge_ROS"
  if [ ! -d "$LIB" ]; then
    echo ">> cloning Arduino_RouterBridge_ROS into q_ros_base/libs"
    git clone https://github.com/arduino-libraries/Arduino_RouterBridge_ROS "$LIB"
  fi
  echo ">> compiling and uploading sketch (milestone $M)"
  ( cd "$MCU/sketch" \
    && arduino-cli compile --profile default . \
    && arduino-cli upload  --profile default . )
fi

SOCK=/var/run/arduino-router.sock
if [ -S "$SOCK" ] && [ ! -w "$SOCK" ]; then
  echo "!! no permission on $SOCK. Run once: sudo usermod -aG arduino-router $USER" >&2
  echo "!! then log out and back in (or reconnect VS Code Remote-SSH)." >&2
fi
if ! systemctl is-active --quiet arduino-router 2>/dev/null; then
  echo "!! arduino-router.service is not active; the MCU topics will not appear" >&2
fi

# ---- 2. MPU: ROS 2 environment and prerequisites ----
set +u   # ROS setup scripts reference unset variables
# shellcheck disable=SC1090
[ -f "$ROS_SETUP" ] || { echo "!! $ROS_SETUP not found: install ROS 2 Lyrical (INSTALLATION.md)" >&2; exit 1; }
source "$ROS_SETUP"
[ -f "$WS_SETUP" ] || { echo "!! $WS_SETUP not found: build your workspace first (INSTALLATION.md)" >&2; exit 1; }
# shellcheck disable=SC1090
source "$WS_SETUP"
set -u

have() { ros2 pkg prefix "$1" >/dev/null 2>&1; }
missing=0
for p in mockbotq_bringup arduino_router_ros; do
  have "$p" || { echo "!! package $p not found in $WS_SETUP: build it (INSTALLATION.md)" >&2; missing=1; }
done
[ "$missing" -eq 0 ] || exit 1
have mockbotq_hardware   || echo "!! mockbotq_hardware not built: no ros2_control battery broadcaster (the /current and /voltage topics still work)" >&2
if [ "$LAUNCH_FILE" = robot.launch.py ]; then
  have teleop_twist_joy    || echo "!! teleop_twist_joy not found: joystick will be skipped" >&2
  have ldlidar_stl_ros2    || echo "!! ldlidar_stl_ros2 not found: LD19 will be skipped" >&2
  have depthai_ros_driver  || echo "!! depthai_ros_driver not found: camera will be skipped" >&2
fi
echo ">> mockbotq_bringup: $(ros2 pkg prefix mockbotq_bringup)"
case "$(readlink -f "$(ros2 pkg prefix mockbotq_bringup)/share/mockbotq_bringup/launch/base.launch.py" 2>/dev/null)" in
  "$HERE"/*) ;;
  *) echo "!! the installed mockbotq_bringup does not come from this checkout ($HERE)." >&2
     echo "!! Rebuild with:  colcon build --symlink-install --packages-select mockbotq_bringup mockbotq_hardware" >&2 ;;
esac

if ! python3 -c "import msgpack, watchdog, numpy; from arduino.router_bridge import Bridge" 2>/dev/null; then
  echo ">> installing Python deps for arduino_proxy"
  pip install --break-system-packages msgpack watchdog numpy arduino-router-bridge
fi

# An old arduino_router_ros (before QoS support) rejects every registration from the MCU.
PROXY_PY="$(python3 -c 'import arduino_router_ros.arduino_proxy as m; print(m.__file__)' 2>/dev/null || true)"
if [ -n "$PROXY_PY" ] && ! grep -q "qos_map" "$PROXY_PY"; then
  echo "!! arduino_router_ros looks too old (no qos_map in register_topic)." >&2
  echo "!! update it: git -C <its src folder> pull, then rebuild it." >&2
fi

echo ">> launching MockBOTQ ($LAUNCH_FILE); Ctrl-C to stop"
exec ros2 launch mockbotq_bringup "$LAUNCH_FILE" ${LAUNCH_ARGS[@]+"${LAUNCH_ARGS[@]}"}
