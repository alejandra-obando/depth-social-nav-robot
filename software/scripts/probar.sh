#!/usr/bin/env bash
# From the PC: one command per test.  Starts social-nav-v2 on the Pi, runs seguir.py with the
# debug window and a recording, and stops the robot when you quit (q in the window or Ctrl+C).
#   software/scripts/probar.sh ensayo [name]     dry run: the wheels never move
#   software/scripts/probar.sh real [name]       THE ROBOT MOVES when it sees the tag
#   software/scripts/probar.sh repetir [folder]  replays the last (or given) recording, no robot
#   add --sin-voz at the end to mute the robot
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
PC=$(cd "$HERE/../pc" && pwd)
PY="$PC/.venv/bin/python"
MODE=${1:-}; shift || true
VOZ=(); ARG=
for a in "$@"; do
  if [ "$a" = --sin-voz ]; then VOZ=(--sin-voz); else ARG=$a; fi
done

case "$MODE" in
  ensayo) DRY=(--dry-run) ;;
  real) DRY=() ;;
  repetir)
    DIR=${ARG:-$(ls -td "$PC"/grabaciones/*/ 2>/dev/null | head -1)}
    [ -n "$DIR" ] || { echo "no recordings in $PC/grabaciones" >&2; exit 1; }
    echo "replaying $DIR"
    exec "$PY" "$PC/seguir.py" --reproducir "$DIR" --ver ;;
  *) echo "usage: $0 ensayo|real [name] [--sin-voz]  |  repetir [folder]" >&2; exit 2 ;;
esac

export WALLENS_IP=${WALLENS_IP:-$("$HERE/pi-ip.sh")}
DIR="$PC/grabaciones/${ARG:-$MODE}_$(date +%m%d_%H%M%S)"
stop() { trap '' INT TERM; echo; "$HERE/v2.sh" stop; echo "recording: $DIR"; }
trap stop EXIT
"$HERE/v2.sh" start ${DRY[@]+"${DRY[@]}"} ${VOZ[@]+"${VOZ[@]}"}
"$PY" -u "$PC/seguir.py" "$WALLENS_IP" --ver --grabar "$DIR" 2> >(grep --line-buffered -v "new minima" >&2)
