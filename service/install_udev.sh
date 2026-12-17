#!/usr/bin/env bash
# Run ON THE ROBOT with the LD19 plugged in. Gives it the permanent name /dev/ld19.
#   ./service/install_udev.sh                      # lidar is /dev/ttyUSB0, match by USB IDs + serial
#   ./service/install_udev.sh /dev/ttyUSB1         # lidar is on another device name
#   ./service/install_udev.sh --by-port /dev/ttyUSB0  # match by USB socket (two identical adapters)
#   ./service/install_udev.sh --print              # show the rule, install nothing
#   ./service/install_udev.sh --remove             # delete the rule
set -euo pipefail

NAME=ld19
RULE=/etc/udev/rules.d/99-mockbotq-ld19.rules
BY_PORT=0; PRINT=0; DEV=/dev/ttyUSB0

for arg in "$@"; do
  case "$arg" in
    --by-port) BY_PORT=1 ;;
    --print)   PRINT=1 ;;
    --remove)
      sudo rm -f "$RULE"
      sudo udevadm control --reload-rules
      echo "removed $RULE (/dev/$NAME disappears on the next replug)"
      exit 0 ;;
    /dev/*) DEV="$arg" ;;
    *) sed -n '2,7p' "$0"; exit 2 ;;
  esac
done

props="$(udevadm info --query=property --name="$DEV")" || {
  echo "cannot read $DEV. Is the lidar plugged in? Candidates:" >&2
  ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null >&2 || echo "  (no USB serial devices found)" >&2
  exit 1
}
prop() { sed -n "s/^$1=//p" <<<"$props" | head -n1; }

vid="$(prop ID_VENDOR_ID)"; pid="$(prop ID_MODEL_ID)"
serial="$(prop ID_SERIAL_SHORT)"; path="$(prop ID_PATH)"
[ -n "$vid" ] && [ -n "$pid" ] || { echo "$DEV is not a USB serial device" >&2; exit 1; }

match="SUBSYSTEM==\"tty\", ENV{ID_VENDOR_ID}==\"$vid\", ENV{ID_MODEL_ID}==\"$pid\""
if [ "$BY_PORT" -eq 1 ]; then
  [ -n "$path" ] || { echo "$DEV reports no ID_PATH; cannot match by port" >&2; exit 1; }
  match="$match, ENV{ID_PATH}==\"$path\""
elif [ -n "$serial" ]; then
  match="$match, ENV{ID_SERIAL_SHORT}==\"$serial\""
fi
rule="$match, SYMLINK+=\"$NAME\", GROUP=\"dialout\", MODE=\"0660\""

echo "$rule"
[ "$PRINT" -eq 1 ] && exit 0

echo "$rule" | sudo tee "$RULE" >/dev/null
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add --name-match="$DEV"
sudo udevadm settle

if [ -e "/dev/$NAME" ]; then
  echo "ok: /dev/$NAME -> $(readlink -f "/dev/$NAME")"
else
  echo "rule installed, but /dev/$NAME is not there yet. Unplug and replug the lidar." >&2
fi
id -nG | grep -qw dialout || echo "also run: sudo usermod -aG dialout $USER   (then reboot)"
