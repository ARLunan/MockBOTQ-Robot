#!/usr/bin/env bash
# Run ON THE DESKTOP: control the robot base over SSH.
#   ./service/robotctl.sh start | stop | restart | status | logs
#   ROBOT=arduino@192.168.1.50 ./service/robotctl.sh restart
set -euo pipefail
ROBOT="${ROBOT:-arduino@ventunoq.local}"
case "${1:-}" in
  start|stop|restart) ssh "$ROBOT" "systemctl --user $1 mockbotq && echo '$1: ok'" ;;
  status)             ssh "$ROBOT" "systemctl --user status mockbotq --no-pager" ;;
  logs)               ssh -t "$ROBOT" "journalctl --user-unit mockbotq -n 100 -f" ;;
  *) sed -n '2,4p' "$0"; exit 2 ;;
esac
