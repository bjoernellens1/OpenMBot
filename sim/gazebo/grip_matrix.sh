#!/bin/bash
# Sequential traction-controller matrix. Run from the repository root.
# Usage: grip_matrix.sh DATA_DIR "SEEDS" "SURFACES" "CONTROLLERS" "MANOEUVRES"
set -euo pipefail

if (( $# != 5 )); then
  echo 'usage: grip_matrix.sh DATA_DIR "SEEDS" "SURFACES" "CONTROLLERS" "MANOEUVRES"' >&2
  exit 2
fi
mkdir -p -- "$1"
data=$(cd -- "$1" && pwd)
read -r -a seeds <<< "$2"
read -r -a surfaces <<< "$3"
read -r -a controllers <<< "$4"
read -r -a manoeuvres <<< "$5"
for list in "$2" "$3" "$4" "$5"; do
  if [[ ! $list =~ ^[a-zA-Z0-9_[:blank:]]+$ || ! $list =~ [a-zA-Z0-9_] ]]; then
    echo "expected a nonempty space-separated list of names or numbers: $list" >&2
    exit 2
  fi
done

fixed='{"acceleration": 2.6, "yaw_acceleration": 50.0, "yaw_gain": 0.58, "adaptive_grip": true, "grip_reduction": 0.0}'
if [[ -e "$data/fixed.json" ]]; then
  printf '%s\n' "$fixed" | cmp -s - "$data/fixed.json" || {
    echo "fixed profile differs from this benchmark: $data/fixed.json" >&2
    exit 2
  }
else
  (set -o noclobber; printf '%s\n' "$fixed" > "$data/fixed.json")
fi
device=()
if [[ -c /dev/dri/renderD128 ]]; then
  device=(--device /dev/dri/renderD128)
fi
container=
cleanup() {
  if [[ -n $container ]]; then
    podman rm -f "$container" >/dev/null 2>&1 || true
    container=
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
for seed in "${seeds[@]}"; do
  for surface in "${surfaces[@]}"; do
    name="openmbot-grip-$$-$surface-$seed"
    container=$(podman run --name "$name" -d --security-opt label=disable "${device[@]}" \
      -e "GZ_PARTITION=$name" -v "$PWD:/work:ro" -v "$data:/data" -w /work \
      localhost/openmbot-gazebo:motor bash -c '
        source /opt/ros/jazzy/setup.bash
        world="/data/world-$1-$2.sdf"
        python3 -m sim.gazebo.generate "$world" --limit-fixtures --surface "$1" &&
        exec gz sim -s -r -v 2 --seed "$2" --headless-rendering "$world"
      ' bench "$surface" "$seed")
    for manoeuvre in "${manoeuvres[@]}"; do
      for controller in "${controllers[@]}"; do
        if [[ ! $controller =~ ^[a-z_]+[0-9]+$ ]]; then
          echo "controller needs a lowercase name and repeat number: $controller" >&2
          exit 2
        fi
        case $controller in
          fixed[0-9]*) profile=/data/fixed.json;;
          adaptive[0-9]*) profile=adaptive-grip;;
          *) profile="/data/$controller.json";;
        esac
        base="t-$surface-$seed-$manoeuvre-$controller"
        if [[ -e "$data/$base.log" || -e "$data/$base.jsonl" ]]; then
          echo "trace already exists: $data/$base" >&2
          exit 2
        fi
        timeout 170 podman exec "$container" bash -c '
          source /opt/ros/jazzy/setup.bash
          python3 -m sim.gazebo.bench --limits --manoeuvre "$1" --surface-label "$2" \
            --warmup 2.5 --control-profile "$3" --out "/data/$4.jsonl"
        ' bench "$manoeuvre" "$surface" "$profile" "$base" > "$data/$base.log"
      done
    done
    cleanup
  done
done
