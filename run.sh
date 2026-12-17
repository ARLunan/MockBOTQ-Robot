#!/usr/bin/env bash
# One command: flash the STM32H5 sketch, build the ROS 2 package, launch the robot base.
#
#   ./run.sh                          flash MCU + build + launch
#   ./run.sh --milestone 2            select bring-up stage 1-4, then flash + build + launch
#   ./run.sh --skip-flash             reuse the sketch already on the MCU
#   ./run.sh --skip-build             skip colcon build
#   ./run.sh -- use_camera:=false     everything after -- goes to base.launch.py
#   ROS_SETUP=/opt/ros/<distro>/setup.bash ./run.sh
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_SETUP="${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
FLASH=1
BUILD=1
MILESTONE=""
LAUNCH_ARGS=()

while [ $# -gt 0 ]; do
  case "$1" in
    --skip-flash) FLASH=0 ;;
    --skip-build) BUILD=0 ;;
    --milestone)
      MILESTONE="${2:-}"
      [[ "$MILESTONE" =~ ^[1-4]$ ]] || { echo "--milestone needs 1, 2, 3 or 4" >&2; exit 2; }
      shift ;;
    --) shift; LAUNCH_ARGS=("$@"); break ;;
    -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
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

# ---- 2. MPU: ROS 2 environment, proxy package, build, launch ----
set +u   # ROS setup scripts reference unset variables
# shellcheck disable=SC1090
source "$ROS_SETUP"
set -u

PKGS=(mockbotq_bringup)
if ros2 pkg prefix arduino_router_ros >/dev/null 2>&1; then
  echo ">> using installed arduino_router_ros: $(ros2 pkg prefix arduino_router_ros)"
else
  PROXY_SRC="$HERE/ros_ws/src/arduino_router_ros"
  if [ ! -d "$PROXY_SRC" ]; then
    echo ">> arduino_router_ros not found; cloning a private copy into ros_ws/src"
    git clone https://github.com/arduino/arduino_router_ros.git "$PROXY_SRC"
  fi
  PKGS+=(arduino_router_ros)
fi
[ -d "$HERE/ros_ws/src/ldlidar_stl_ros2" ] && PKGS+=(ldlidar_stl_ros2)
if ros2 pkg prefix hardware_interface >/dev/null 2>&1; then
  PKGS+=(mockbotq_hardware)
else
  echo "!! ros2_control is not installed: skipping the battery broadcaster (see README, First run)"
fi

if ! python3 -c "import msgpack, watchdog, numpy; from arduino.router_bridge import Bridge" 2>/dev/null; then
  echo ">> installing Python deps for arduino_proxy"
  pip install --break-system-packages msgpack watchdog numpy arduino-router-bridge
fi

if [ "$BUILD" -eq 1 ]; then
  echo ">> colcon build (${PKGS[*]})"
  ( cd "$HERE/ros_ws" && colcon build --packages-select "${PKGS[@]}" --symlink-install )
fi
if [ ! -f "$HERE/ros_ws/install/setup.bash" ]; then
  echo "!! ros_ws has not been built yet: run ./run.sh without --skip-build" >&2
  exit 1
fi
set +u
# shellcheck disable=SC1091
source "$HERE/ros_ws/install/setup.bash"
set -u

# An old arduino_router_ros (before QoS support) rejects every registration from the MCU.
PROXY_PY="$(python3 -c 'import arduino_router_ros.arduino_proxy as m; print(m.__file__)' 2>/dev/null || true)"
if [ -n "$PROXY_PY" ] && ! grep -q "qos_map" "$PROXY_PY"; then
  echo "!! arduino_router_ros looks too old (no qos_map in register_topic)." >&2
  echo "!! update it: git -C <its src folder> pull, then rebuild it." >&2
fi

echo ">> launching MockBOTQ base; Ctrl-C to stop"
exec ros2 launch mockbotq_bringup base.launch.py ${LAUNCH_ARGS[@]+"${LAUNCH_ARGS[@]}"}
