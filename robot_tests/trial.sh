#!/usr/bin/env bash
# Run on the laptop. The wallens SSH alias pins the Pi host identity.
#   robot_tests/trial.sh prepare                                  build the current commit on the Pi
#   robot_tests/trial.sh {A|B|C|D-inert|D-person} {dry|real}      run one trial and copy its data back
set -euo pipefail
cd "$(dirname "$0")/.."
pi=${ROBOT_SSH:-wallens}
rev=$(git rev-parse HEAD)
release="parcial_releases/$rev"
if [[ ${1:-} == prepare ]]; then
  py=${PYTHON:-.venv/bin/python}
  py=$(realpath -s "$py")
  (cd software/src && "$py" -m pytest -q)
  git diff --quiet HEAD -- software robot_tests || { echo 'There are changes outside the commit'; exit 1; }
  ssh "$pi" "mkdir -p $release"
  # Deploy the tracked snapshot into its own overlay. Preserve previous installations and bags.
  git archive HEAD software | ssh "$pi" "cd $release && flock build.lock bash -ec '
    if test -f COMMIT; then cat >/dev/null; test \"\$(cat COMMIT)\" = $rev; exit; fi
    tar -xf -
    source ~/wallens/scripts/ros-env.sh
    colcon build --base-paths software/src --packages-select perception corners navigation bringup
    echo $rev > COMMIT
  '"
  exit
fi
case ${1:-} in
  A) mode=navigation;; B) mode=follow;; C|D-inert|D-person) mode=guide;;
  *) echo 'Usage: trial.sh prepare | {A|B|C|D-inert|D-person} {dry|real}'; exit 2;;
esac
[[ ${2:-} == dry || ${2:-} == real ]] || exit 2
id="$(date -u +%Y%m%dT%H%M%S%NZ)_${1}_${2}"
out="robot_tests/runs/$id"
mkdir "$out"
echo "Local data: $(realpath "$out")"
remote="social_nav_trials/$id"
rc=0
ssh -t "$pi" "set -e; cd $release; test \"\$(cat COMMIT)\" = $rev; source ~/wallens/scripts/ros-env.sh; source install/setup.bash; exec python3 software/scripts/trial.py $mode $2 $id $rev" || rc=$?
echo "Original kept at: $pi:$remote"
scp -qr "$pi:$remote/." "$out/" || { echo "Recover with: scp -r $pi:$remote/. $out/"; exit 1; }
exit "$rc"
