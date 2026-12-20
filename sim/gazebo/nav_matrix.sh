#!/usr/bin/env bash
# Run navigation trials one at a time, each on its own private Gazebo server container.
# usage: [SEED=42] sim/gazebo/nav_matrix.sh OUTDIR TRIAL [TRIAL...]   (trials: see `python3 -m sim.gazebo.nav run -h`)
# SEED seeds Gazebo (`gz sim --seed`, sensor noise) and the range-fault generator; results go to OUTDIR/TRIAL.
set -u
seed=${SEED:-42}
out=$(realpath -m "$1"); shift
root=$(cd "$(dirname "$0")/../.." && pwd)
mkdir -p "$out"
for trial in "$@"; do
  scene=$(python3 - "$trial" <<'PY'
import sys
from sim.gazebo.nav import TRIALS
print(TRIALS[sys.argv[1]][0])
PY
)
  dir="$out/$trial"; mkdir -p "$dir"
  name="claude-nav-$$-$RANDOM"
  podman run -d --rm --name "$name" --security-opt label=disable \
    --env GZ_PARTITION="$name" --env ROS_DOMAIN_ID=$((100 + RANDOM % 100)) \
    -v "$root:/work:ro" -v "$dir:/data" -w /work localhost/openmbot-gazebo:motor bash -c "
      source /opt/ros/jazzy/setup.bash
      PYTHONPATH=/work python3 -m sim.gazebo.nav world $scene /data/world.sdf &&
      exec gz sim -s -r --headless-rendering --seed $seed /data/world.sdf" >/dev/null || exit 1
  ready=0
  for _ in $(seq 60); do
    if podman exec "$name" bash -c 'source /opt/ros/jazzy/setup.bash; gz topic -l 2>/dev/null | grep -q /world/bench/pose/info'; then ready=1; break; fi
    sleep 1
  done
  if [ "$ready" = 1 ]; then
    timeout 560 podman exec -e PYTHONPATH=/work "$name" bash -c "source /opt/ros/jazzy/setup.bash; python3 -m sim.gazebo.nav run $trial /data --seed $seed" \
      > "$dir/run.log" 2>&1 || echo "trial $trial failed (see $dir/run.log)"
  else
    echo "server for $trial did not start" >&2
  fi
  podman logs "$name" > "$dir/gazebo.log" 2>&1
  podman stop -t 5 "$name" >/dev/null 2>&1
  podman rm -f "$name" >/dev/null 2>&1
done
