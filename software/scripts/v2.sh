#!/usr/bin/env bash
# From the PC: start / stop social-nav-v2 (cam_streamer + robot_core, user services, no sudo).
#   software/scripts/v2.sh start [--dry-run] [--sin-voz]
#     --dry-run   publishes cmd_vel_dry: the wheels never move
#     --sin-voz   the phrases only go to the log (see the speaker power warning in
#                 docs/arquitectura_v2.md §11)
#   software/scripts/v2.sh stop | status | log
# Needs a previous software/scripts/deploy.sh. WALLENS_IP=<ip> if the Pi is not found.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
IP=${WALLENS_IP:-$("$HERE/pi-ip.sh")}
PI=wallens@$IP

case "${1:-}" in
  start)
    ARGS=
    for a in "${@:2}"; do
      case "$a" in --dry-run|--sin-voz) ARGS="$ARGS $a" ;; *) echo "unknown option: $a" >&2; exit 2 ;; esac
    done
    ARGS=${ARGS# }
    ssh "$PI" "ARGS='$ARGS' bash -s" <<'REMOTE'
set -e
if systemctl is-active -q social-nav || systemctl is-active -q wallens-mision; then
  echo "social-nav (v1) or wallens-mision is active: they also publish cmd_vel. Stop it first." >&2; exit 1
fi
systemctl is-active -q wallens || echo "WARNING: the wallens service is not active (no odometry: the robot will not move)"
systemctl --user stop social-nav-v2.target cam-streamer robot-core 2>/dev/null || true
if pgrep -x cam_streamer >/dev/null; then
  echo "stopping a cam_streamer started by hand"; pkill -INT -x cam_streamer; sleep 2
fi
if pgrep -f "python3 -m robot_core( |$)" >/dev/null; then
  echo "stopping a robot_core started by hand"; pkill -INT -f "python3 -m robot_core( |$)"; sleep 1
fi
case "$ARGS" in *--sin-voz*) ;; *)
  amixer -q -c Headphones sset PCM 100% unmute || echo "WARNING: could not set the speaker volume" ;;
esac
mkdir -p ~/.config/social_nav
echo "ROBOT_CORE_ARGS=\"$ARGS\"" > ~/.config/social_nav/v2.env
systemctl --user start social-nav-v2.target
sleep 3
systemctl --user is-active cam-streamer robot-core || { journalctl --user-unit cam-streamer --user-unit robot-core -n 20 --no-pager; exit 1; }
REMOTE
    echo "social-nav-v2 started ${ARGS:+($ARGS)}"
    case "$ARGS" in *--dry-run*) echo "dry run: the wheels will not move" ;; *) echo "THE ROBOT CAN MOVE as soon as seguir.py sees the person" ;; esac
    echo "PC:   cd software/pc && .venv/bin/python seguir.py $IP --ver"
    echo "Log:  software/scripts/v2.sh log      Stop: software/scripts/v2.sh stop"
    ;;
  stop)   ssh -n "$PI" "systemctl --user stop social-nav-v2.target cam-streamer robot-core" && echo "social-nav-v2 stopped" ;;
  status) ssh -n "$PI" "systemctl --user --no-pager status cam-streamer robot-core; systemctl is-active wallens" || true ;;
  log)    ssh -t "$PI" "journalctl -f -n 40 -o cat --user-unit robot-core --user-unit cam-streamer" ;;
  *)      echo "usage: $0 start [--dry-run] | stop | status | log" >&2; exit 2 ;;
esac
