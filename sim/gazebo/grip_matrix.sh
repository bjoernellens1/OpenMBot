#!/bin/bash
# Sequential traction-controller matrix; runs ONE private Gazebo server at a time.
# usage: grip_matrix.sh DATA_DIR "SEEDS" "SURFACES" "CONTROLLER_REPEATS" "MANOEUVRES"
#   e.g. grip_matrix.sh ~/.cache/openmbot-gazebo/grip "1301 2027" "office gravel sand" \
#        "fixed1 adaptive1 robust1" "full_throttle split_traction reversal_split tip_recovery"
# Run from the repository root. Controller names: fixedN, adaptiveN, or CANDIDATEN with a
# DATA_DIR/CANDIDATEN.json tuning file. Results land
# in DATA_DIR as t-<surface>-<seed>-<manoeuvre>-<controller>.{log,jsonl}.
set -u
data=$1; mkdir -p "$data"
echo '{"acceleration": 2.6, "yaw_acceleration": 50.0, "yaw_gain": 0.58, "adaptive_grip": true, "grip_reduction": 0.0}' > "$data/fixed.json"
for seed in $2; do for surface in $3; do
  name=grip-matrix-$surface-$seed
  podman rm -f "$name" >/dev/null 2>&1
  podman run --name "$name" -d --security-opt label=disable --env GZ_PARTITION="$name" \
    -v "$PWD:/work:ro" -v "$data:/data" -w /work localhost/openmbot-gazebo:motor bash -c "
      source /opt/ros/jazzy/setup.bash
      python3 -m sim.gazebo.generate /data/world-$surface.sdf --limit-fixtures --surface $surface &&
      exec gz sim -s -r -v 2 --seed $seed --headless-rendering /data/world-$surface.sdf" >/dev/null
  for _ in $(seq 60); do
    podman exec "$name" bash -c 'source /opt/ros/jazzy/setup.bash; gz topic -l 2>/dev/null | grep -q /openmbot/imu' && break
    sleep 1
  done
  for manoeuvre in $5; do for controller in $4; do
    case $controller in
      fixed*) profile=/data/fixed.json;; adaptive*) profile=adaptive-grip;; *) profile=/data/$controller.json;; esac
    base=t-$surface-$seed-$manoeuvre-$controller
    podman exec "$name" bash -c "source /opt/ros/jazzy/setup.bash; rm -f /data/$base.jsonl
      timeout 170 python3 -m sim.gazebo.bench --limits --manoeuvre $manoeuvre --surface-label $surface \
        --warmup 2.5 --control-profile $profile --out /data/$base.jsonl > /data/$base.log 2>&1"
  done; done
  podman rm -f "$name" >/dev/null
done; done
