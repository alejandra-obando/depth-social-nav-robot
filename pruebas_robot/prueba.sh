#!/usr/bin/env bash
# Run on the laptop. The wallens SSH alias pins the Pi host identity.
set -euo pipefail
cd "$(dirname "$0")/.."
pi=${ROBOT_SSH:-wallens}
rev=$(git rev-parse HEAD)
release="parcial_releases/$rev"
if [[ ${1:-} == preparar ]]; then
  py=${PYTHON:-.venv/bin/python}
  py=$(realpath -s "$py")
  (cd software/src && "$py" -m pytest -q)
  git diff --quiet HEAD -- software pruebas_robot || { echo 'Hay cambios fuera del commit'; exit 1; }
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
  A) mode=navigation;; B) mode=follow;; C|D-inerte|D-persona) mode=guide;;
  *) echo 'Uso: prueba.sh preparar | {A|B|C|D-inerte|D-persona} {seco|real}'; exit 2;;
esac
[[ ${2:-} == seco || ${2:-} == real ]] || exit 2
id="$(date -u +%Y%m%dT%H%M%S%NZ)_${1}_${2}"
out="pruebas_robot/corridas/$id"
mkdir "$out"
echo "Datos locales: $(realpath "$out")"
remote="pruebas_social_nav/$id"
rc=0
ssh -t "$pi" "set -e; cd $release; test \"\$(cat COMMIT)\" = $rev; source ~/wallens/scripts/ros-env.sh; source install/setup.bash; exec python3 software/scripts/corrida.py $mode $2 $id $rev" || rc=$?
echo "Origen conservado: $pi:$remote"
scp -qr "$pi:$remote/." "$out/" || { echo "Recuperar con: scp -r $pi:$remote/. $out/"; exit 1; }
exit "$rc"
