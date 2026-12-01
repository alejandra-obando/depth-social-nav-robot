#!/usr/bin/env bash
# From the PC: runs the tests (nothing is copied if they fail), copies software/ to
# ~/social_nav on the Pi (only what changed; what is deleted here is deleted there),
# builds the four packages and, if social-nav is running, restarts it.  Then the v2
# (docs/arquitectura_v2.md): builds cam_streamer, installs the user services of
# systemd/user and makes the missing voice phrases of robot_core.
# Usage: software/scripts/deploy.sh [--no-tests] [--solo-v2]
#   --solo-v2  copies and builds only robot_core, cam_streamer and the user services:
#              the v1 (src/, kept as a backup) is not touched.
#   WALLENS_IP=<ip> as in the second term; otherwise the wallens repo's scripts/pi-ip.sh
#   (WALLENS_REPO=<path>, default ../wallens-fruit-picker-robot) or wallens.local.
set -euo pipefail
HERE=$(cd "$(dirname "$0")/.." && pwd)
REPO=$(cd "$HERE/.." && pwd)
WALLENS_REPO=${WALLENS_REPO:-$REPO/../wallens-fruit-picker-robot}
if [ -n "${WALLENS_IP:-}" ]; then IP=$WALLENS_IP
elif [ -x "$WALLENS_REPO/scripts/pi-ip.sh" ]; then IP=$("$WALLENS_REPO/scripts/pi-ip.sh")
else IP=$("$HERE/scripts/pi-ip.sh" || echo wallens.local); fi
PI=wallens@$IP

TESTS=1; SOLO_V2=
for a in "$@"; do
  case "$a" in
    --no-tests) TESTS= ;;
    --solo-v2) SOLO_V2=1 ;;
    *) echo "unknown option: $a" >&2; exit 2 ;;
  esac
done

if [ -n "$TESTS" ]; then
  echo "== tests"
  PY=python3
  for v in "$REPO/.venv/bin/python" "$HERE/pc/.venv/bin/python"; do [ -x "$v" ] && { PY=$v; break; }; done
  (cd "$HERE" && "$PY" -m pytest -q 2>&1 | tail -1)
  (cd "$HERE/src" && "$PY" -m pytest -q 2>&1 | tail -1)
fi

RSYNC=(rsync -rlpc --delete --itemize-changes --exclude __pycache__ --exclude '*.pyc' --exclude .pytest_cache
       --exclude .venv --exclude grabaciones)
if [ -n "$SOLO_V2" ]; then
  echo "== rsync (v2 only) to $PI:social_nav"
  ssh -n "$PI" "mkdir -p social_nav/systemd/user"
  for d in robot_core cam_streamer systemd/user; do
    "${RSYNC[@]}" "$HERE/$d/" "$PI:social_nav/$d/" | sed "s|^|  $d: |"
  done
else
  echo "== rsync to $PI:social_nav"
  "${RSYNC[@]}" --exclude /build "$HERE/" "$PI:social_nav/" | sed 's/^/  /'

  echo "== colcon build"
  ssh -n "$PI" "~/social_nav/scripts/install-pi.sh > /tmp/social_nav_build.log 2>&1; c=\$?; tail -3 /tmp/social_nav_build.log; exit \$c" \
    || { echo "build failed: nothing restarted (ssh $PI cat /tmp/social_nav_build.log)"; exit 1; }

  if ssh -n "$PI" "systemctl is-active -q social-nav"; then
    echo "== restarting social-nav"
    ssh -n "$PI" "sudo -n systemctl restart social-nav" || echo "  could not: run it by hand on the Pi"
  fi
  grep -q . <<< "$(cd "$HERE" && git status --porcelain systemd/*.service systemd/sudoers-social-nav config 2>/dev/null)" \
    && echo "== systemd/ or config/ changed: on the Pi run sudo ~/social_nav/scripts/install-pi.sh deps"
fi

echo "== cam_streamer (cmake)"
ssh -n "$PI" "source /opt/ros/jazzy/setup.bash; cd ~/social_nav && cmake -S cam_streamer -B build/cam_streamer -DCMAKE_BUILD_TYPE=Release > /tmp/cam_streamer_build.log 2>&1 && cmake --build build/cam_streamer -j4 >> /tmp/cam_streamer_build.log 2>&1; c=\$?; tail -3 /tmp/cam_streamer_build.log; exit \$c" \
  || { echo "cam_streamer build failed (ssh $PI cat /tmp/cam_streamer_build.log)"; exit 1; }

echo "== social-nav-v2 (user services and voice)"
ssh -n "$PI" "mkdir -p ~/.config/systemd/user && cp ~/social_nav/systemd/user/* ~/.config/systemd/user/ && systemctl --user daemon-reload && cd ~/social_nav && python3 -m robot_core.voz"
if ssh -n "$PI" "systemctl --user is-active -q robot-core || systemctl --user is-active -q cam-streamer"; then
  echo "  social-nav-v2 is running with the old version: software/scripts/v2.sh start [--dry-run] restarts it"
fi
echo "OK.  Start: software/scripts/v2.sh start --dry-run"
exit 0
