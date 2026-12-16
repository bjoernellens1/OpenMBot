#!/usr/bin/env bash
# Run the mBot2 digital twin in a throwaway ROS 2 Jazzy container (podman).
# Usage: scripts/twin.sh [backend:=sim|robot] [host:=IP] [allow_motion:=false] [rviz:=true] [foxglove:=false] ...
# Every argument is passed to `ros2 launch openmbot_ros twin.launch.py`.
# Defaults here: rviz:=false foxglove:=true (headless-friendly; open Foxglove at ws://localhost:8765).
# The container needs network access on first start to apt-install foxglove_bridge and xacro.
set -euo pipefail

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
image=${TWIN_IMAGE:-docker.io/osrf/ros:jazzy-desktop}
args=("$@")
has() { for a in "${args[@]}"; do [[ $a == "$1"* ]] && return 0; done; return 1; }
has rviz:= || args+=(rviz:=false)
has foxglove:= || args+=(foxglove:=true)

run=(podman run --rm --net=host --name "${TWIN_NAME:-openmbot-twin}" --security-opt label=disable
  -v "$repo":/src/openmbot:ro
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-63}" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
[[ -t 0 ]] && run+=(-it)
[[ -d $HOME/.config/openmbot ]] && run+=(-v "$HOME/.config/openmbot":/root/.config/openmbot:ro)

# RViz on a Wayland or X11 host: pass through whichever sockets exist.
if [[ -n ${WAYLAND_DISPLAY:-} && -S ${XDG_RUNTIME_DIR:-/nonexistent}/$WAYLAND_DISPLAY ]]; then
  run+=(-v "$XDG_RUNTIME_DIR/$WAYLAND_DISPLAY":/tmp/xdg/"$WAYLAND_DISPLAY"
    -e WAYLAND_DISPLAY="$WAYLAND_DISPLAY" -e XDG_RUNTIME_DIR=/tmp/xdg -e QT_QPA_PLATFORM=wayland)
fi
if [[ -n ${DISPLAY:-} && -d /tmp/.X11-unix ]]; then
  run+=(-v /tmp/.X11-unix:/tmp/.X11-unix -e DISPLAY="$DISPLAY")
  [[ -n ${WAYLAND_DISPLAY:-} ]] || run+=(-e QT_QPA_PLATFORM=xcb)
fi
[[ -e /dev/dri ]] && run+=(--device /dev/dri)

inner='set -e
source /opt/ros/jazzy/setup.bash
need=(); for p in xacro foxglove-bridge; do dpkg -s ros-jazzy-$p >/dev/null 2>&1 || need+=(ros-jazzy-$p); done
use_mavlink=false
if [[ " $* " == *" backend:=robot "* && " $* " != *" protocol:=link "* ]] && ! python3 -c "import pymavlink" 2>/dev/null; then
    use_mavlink=true
    python3 -m pip --version >/dev/null 2>&1 || need+=(python3-pip)
fi
if ((${#need[@]})); then (apt-get update -qq && apt-get install -y -qq "${need[@]}") || echo "WARNING: could not install ${need[*]} (offline?)"; fi
ws=$(mktemp -d)
cp -r /src/openmbot "$ws/src"
export PYTHONPATH="$ws/src${PYTHONPATH:+:$PYTHONPATH}"
if $use_mavlink; then
    python3 -m pip install --quiet --target "$ws/deps" "pymavlink==2.4.50"
    export PYTHONPATH="$ws/deps:$PYTHONPATH"
fi
colcon --log-base "$ws/log" build --base-paths "$ws/src/ros/openmbot_ros" --build-base "$ws/build" --install-base "$ws/install" >/dev/null
source "$ws/install/setup.bash"
exec ros2 launch openmbot_ros twin.launch.py "$@"'
exec "${run[@]}" "$image" bash -c "$inner" twin "${args[@]}"
