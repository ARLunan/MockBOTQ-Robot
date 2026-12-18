#!/usr/bin/env bash
# Compile and flash one bench test onto the MCU, replacing the robot sketch.
#
#   ./q_ros_base/tests/flash_test.sh test_sensors      no motor output at all
#   ./q_ros_base/tests/flash_test.sh test_motors       wheels OFF THE GROUND
#   ./q_ros_base/tests/flash_test.sh test_acc          robot on the floor, clear space
#   add --compile-only to build without flashing
#
# Stop the robot first (systemctl --user stop mockbotq, and no ./run.sh running): the tests use the
# MCU on their own. They print to Monitor and WAIT until a monitor is attached before doing anything.
# Afterwards flash the robot sketch again with ./run.sh.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MCU="$(dirname "$HERE")"
NAME="${1:-}"
UPLOAD=1
[ "${2:-}" = "--compile-only" ] && UPLOAD=0
case "$NAME" in
  test_motors|test_sensors|test_acc) ;;
  *) sed -n '2,12p' "$0"; exit 2 ;;
esac

if [ "$UPLOAD" -eq 1 ] && systemctl --user is-active --quiet mockbotq 2>/dev/null; then
  echo "!! the mockbotq service is running: systemctl --user stop mockbotq" >&2
  exit 1
fi

# arduino-cli wants the sketch folder to be called like the .ino, and the headers beside it.
STAGE="$HERE/.stage/$NAME"
mkdir -p "$STAGE"
cp "$HERE/$NAME/$NAME.ino" "$STAGE/"
cp "$HERE"/common/*.h "$STAGE/"
for h in "$MCU"/sketch/*.h; do
  [ "$(basename "$h")" = milestone.h ] || cp "$h" "$STAGE/"
done
cat > "$STAGE/sketch.yaml" <<'YAML'
profiles:
  default:
    fqbn: arduino:zephyr:ventunoq
    platforms:
      - platform: arduino:zephyr
    libraries:
      - Arduino_RouterBridge (0.4.4)
      - MsgPack (0.4.2)
      - DebugLog (0.8.4)
      - ArxContainer (0.7.0)
      - ArxTypeTraits (0.3.2)
default_profile: default
YAML

cd "$STAGE"
echo ">> compiling $NAME"
arduino-cli compile --profile default .
if [ "$UPLOAD" -eq 1 ]; then
  echo ">> uploading $NAME"
  arduino-cli upload --profile default .
  cat <<MSG

Flashed. The test waits (LED blinking fast) until a monitor is attached. Open one of:
  - Arduino App Lab, Serial Monitor / Console
  - arduino-app-cli monitor          (not verified on this robot; see the README)
Then follow the countdown. Type any character to stop. Output is also described in the README.
When finished, flash the robot sketch again:  ./run.sh --skip-build
MSG
fi
