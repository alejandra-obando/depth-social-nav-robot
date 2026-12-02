#!/usr/bin/env bash
# From the PC: start / stop social-nav-v2 (cam_streamer + robot_core, user services, no sudo).
#   software/scripts/v2.sh start [--dry-run] [--record-cloud]
#     --dry-run      publishes cmd_vel_dry: the wheels never move
#     --record-cloud robot_core saves the D415 depth + pose + LiDAR in ~/cloud_recordings/cloud_<date>
#                    on the Pi (separate thread, drops frames if it falls behind); then
#                    `v2.sh fetch-cloud [DEST]` and pc/cloud_video.py build the point-cloud video on the PC
#                    (run_test.sh ... --cloud does all of it and leaves everything on the PC)
#   The robot never plays sound (a speaker powered by the Pi trips its USB over-current); the
#   phrases are played on the PC (follow.py --voice).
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
      case "$a" in --dry-run) ARGS="$ARGS $a" ;; --record-cloud) ARGS="$ARGS --record-cloud ~/cloud_recordings" ;; *) echo "unknown option: $a" >&2; exit 2 ;; esac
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
mkdir -p ~/.config/social_nav
echo "ROBOT_CORE_ARGS=\"$ARGS\"" > ~/.config/social_nav/v2.env
systemctl --user start social-nav-v2.target
sleep 3
systemctl --user is-active cam-streamer robot-core && systemctl --user is-active -q robot-core && systemctl --user is-active -q cam-streamer || { journalctl --user-unit cam-streamer --user-unit robot-core -n 20 --no-pager; exit 1; }
REMOTE
    echo "social-nav-v2 started ${ARGS:+($ARGS)}"
    case "$ARGS" in *--dry-run*) echo "dry run: the wheels will not move" ;; *) echo "THE ROBOT CAN MOVE as soon as follow.py sees the person" ;; esac
    echo "PC:   cd software/pc && .venv/bin/python follow.py $IP --show"
    echo "Log:  software/scripts/v2.sh log      Stop: software/scripts/v2.sh stop"
    ;;
  fetch-cloud)
    # the latest recording (stop robot_core first so the file is complete) into DEST
    # (default pc/recordings); works the same on LABORATORIOS and on the Pi's hotspot
    DEST=${2:-$HERE/../pc/recordings}
    D=$(ssh -n "$PI" "sync; ls -1d ~/cloud_recordings/cloud_* 2>/dev/null | tail -1")
    [ -n "$D" ] || { echo "no recordings in ~/cloud_recordings on the Pi" >&2; exit 1; }
    # CLOUD_BEFORE = the latest one before this run (run_test.sh): never bring an old run by mistake
    [ "$D" != "${CLOUD_BEFORE:-}" ] || { echo "this run recorded no point cloud (latest on the Pi is still $D)" >&2; exit 1; }
    mkdir -p "$DEST"
    rsync -a --info=progress2 "${PI}:$D" "$DEST/"
    echo "point cloud copied to $DEST/$(basename "$D")"
    ;;
  stop)   ssh -n "$PI" "systemctl --user stop social-nav-v2.target cam-streamer robot-core" && echo "social-nav-v2 stopped" ;;
  status) ssh -n "$PI" "systemctl --user --no-pager status cam-streamer robot-core; systemctl is-active wallens" || true ;;
  log)    ssh -t "$PI" "journalctl -f -n 40 -o cat --user-unit robot-core --user-unit cam-streamer" ;;
  *)      echo "usage: $0 start [--dry-run] [--record-cloud] | stop | status | log | fetch-cloud [DEST]" >&2; exit 2 ;;
esac
