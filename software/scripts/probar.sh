#!/usr/bin/env bash
# From the PC: one command per test.  Starts social-nav-v2 on the Pi, runs seguir.py with the
# debug window and a recording, and stops the robot when you quit (q in the window or Ctrl+C).
#   software/scripts/probar.sh ensayo [name]     dry run: the wheels never move
#   software/scripts/probar.sh real [name]       THE ROBOT MOVES when it sees the tag
#   software/scripts/probar.sh repetir [folder]  replays the last (or given) recording, no robot
#   The phrases sound on this PC (the robot never plays sound).  Add --sin-voz to mute them.
#   --nube   also records the D415 point cloud (depth + pose + LiDAR) on the Pi and, when you quit,
#            copies it to this PC into the same recording folder (<folder>/nube_<date>); then
#            pc/video_nube.py builds the video.  The PC only receives it at the end: the 1.2 MB/s
#            never travel over the WiFi during the run.
#   Without the university network: software/scripts/hotspot.sh on   first (once), then the same
#   commands; pi-ip.sh finds the Pi at 10.42.0.1 by itself.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
PC=$(cd "$HERE/../pc" && pwd)
PY="$PC/.venv/bin/python"
MODE=${1:-}; shift || true
VOZ=(--voz); ARG=; NUBE=()
for a in "$@"; do
  case "$a" in --sin-voz) VOZ=() ;; --nube) NUBE=(--grabar-nube) ;; *) ARG=$a ;; esac
done

case "$MODE" in
  ensayo) DRY=(--dry-run) ;;
  real) DRY=() ;;
  repetir)
    DIR=${ARG:-$(ls -td "$PC"/grabaciones/*/ 2>/dev/null | head -1)}
    [ -n "$DIR" ] || { echo "no recordings in $PC/grabaciones" >&2; exit 1; }
    echo "replaying $DIR"
    exec "$PY" "$PC/seguir.py" --reproducir "$DIR" --ver ;;
  *) echo "usage: $0 ensayo|real [name] [--sin-voz] [--nube]  |  repetir [folder]" >&2; exit 2 ;;
esac

export WALLENS_IP=${WALLENS_IP:-$("$HERE/pi-ip.sh")}
DIR="$PC/grabaciones/${ARG:-$MODE}_$(date +%m%d_%H%M%S)"
stop() {
  trap '' INT TERM; echo; "$HERE/v2.sh" stop
  echo "recording: $DIR"
  if [ -n "$NUBE_ON" ]; then
    if NUBE_ANTES=$ANTES "$HERE/v2.sh" traer-nube "$DIR"; then
      N=$(ls -1d "$DIR"/nube_* 2>/dev/null | tail -1)
      echo "video: cd $PC && .venv/bin/python video_nube.py ${N#$PC/} --camaras ${DIR#$PC/}"
    else
      echo "could not copy the point cloud: it stays on the Pi (~/grabaciones_nube); later: software/scripts/v2.sh traer-nube $DIR" >&2
    fi
  fi
}
ANTES=; NUBE_ON=                 # NUBE_ON: only fetch the cloud if this run got to start
trap stop EXIT
if [ ${#VOZ[@]} -gt 0 ] && [ ! -f "$PC/voz/start.wav" ]; then
  echo "copying the voice phrases from the Pi to $PC/voz"
  mkdir -p "$PC/voz"
  scp -q "wallens@$WALLENS_IP:.config/social_nav/voice/*.wav" "$PC/voz/"
fi
if [ ${#NUBE[@]} -gt 0 ]; then
  ANTES=$(ssh -n "wallens@$WALLENS_IP" "ls -1d ~/grabaciones_nube/nube_* 2>/dev/null | tail -1" || true)
  NUBE_ON=1
fi
"$HERE/v2.sh" start ${DRY[@]+"${DRY[@]}"} ${NUBE[@]+"${NUBE[@]}"}
"$PY" -u "$PC/seguir.py" "$WALLENS_IP" --ver ${VOZ[@]+"${VOZ[@]}"} --grabar "$DIR" 2> >(grep --line-buffered -v "new minima" >&2)
