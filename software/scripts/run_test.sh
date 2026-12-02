#!/usr/bin/env bash
# From the PC: one command per test.  Starts social-nav-v2 on the Pi, runs follow.py with the
# debug window and a recording, and stops the robot when you quit (q in the window or Ctrl+C).
#   software/scripts/run_test.sh dry [name]        dry run: the wheels never move
#   software/scripts/run_test.sh real [name]       THE ROBOT MOVES when it sees the tag
#   software/scripts/run_test.sh replay [folder]   replays the last (or given) recording, no robot
#   The phrases are played on this PC (the robot never plays sound).  Add --no-voice to mute them.
#   --cloud  also records the D415 point cloud (depth + pose + LiDAR) on the Pi and, when you quit,
#            copies it to this PC into the same recording folder (<folder>/cloud_<date>); then
#            pc/cloud_video.py builds the video.  The PC only receives it at the end: the 1.2 MB/s
#            never travel over the WiFi during the run.
#   Without the university network: software/scripts/hotspot.sh on   first (once), then the same
#   commands; pi-ip.sh finds the Pi at 10.42.0.1 by itself.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
PC=$(cd "$HERE/../pc" && pwd)
PY="$PC/.venv/bin/python"
MODE=${1:-}; shift || true
VOICE=(--voice); ARG=; CLOUD=()
for a in "$@"; do
  case "$a" in --no-voice) VOICE=() ;; --cloud) CLOUD=(--record-cloud) ;; *) ARG=$a ;; esac
done

case "$MODE" in
  dry) DRY=(--dry-run) ;;
  real) DRY=() ;;
  replay)
    DIR=${ARG:-$(ls -td "$PC"/recordings/*/ 2>/dev/null | head -1)}
    [ -n "$DIR" ] || { echo "no recordings in $PC/recordings" >&2; exit 1; }
    echo "replaying $DIR"
    exec "$PY" "$PC/follow.py" --replay "$DIR" --show ;;
  *) echo "usage: $0 dry|real [name] [--no-voice] [--cloud]  |  replay [folder]" >&2; exit 2 ;;
esac

export WALLENS_IP=${WALLENS_IP:-$("$HERE/pi-ip.sh")}
DIR="$PC/recordings/${ARG:-$MODE}_$(date +%m%d_%H%M%S)"
stop() {
  trap '' INT TERM; echo; "$HERE/v2.sh" stop
  echo "recording: $DIR"
  if [ -n "$CLOUD_ON" ]; then
    if CLOUD_BEFORE=$BEFORE "$HERE/v2.sh" fetch-cloud "$DIR"; then
      N=$(ls -1d "$DIR"/cloud_* "$DIR"/nube_* 2>/dev/null | tail -1)
      echo "video: cd $PC && .venv/bin/python cloud_video.py ${N#$PC/} --cameras ${DIR#$PC/}"
    else
      echo "could not copy the point cloud: it stays on the Pi (~/cloud_recordings); later: software/scripts/v2.sh fetch-cloud $DIR" >&2
    fi
  fi
}
BEFORE=; CLOUD_ON=               # CLOUD_ON: only fetch the cloud if this run got to start
trap stop EXIT
if [ ${#VOICE[@]} -gt 0 ] && [ ! -f "$PC/voice/start.wav" ]; then
  echo "copying the voice phrases from the Pi to $PC/voice"
  mkdir -p "$PC/voice"
  scp -q "wallens@$WALLENS_IP:.config/social_nav/voice/*.wav" "$PC/voice/"
fi
if [ ${#CLOUD[@]} -gt 0 ]; then
  BEFORE=$(ssh -n "wallens@$WALLENS_IP" "ls -1d ~/cloud_recordings/cloud_* 2>/dev/null | tail -1" || true)
  CLOUD_ON=1
fi
"$HERE/v2.sh" start ${DRY[@]+"${DRY[@]}"} ${CLOUD[@]+"${CLOUD[@]}"}
"$PY" -u "$PC/follow.py" "$WALLENS_IP" --show ${VOICE[@]+"${VOICE[@]}"} --record "$DIR" 2> >(grep --line-buffered -v "new minima" >&2)
