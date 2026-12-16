#!/usr/bin/env bash
# Build the OpenMBot MicroPython firmware for the physical CyberPi (ESP32, 8 MB flash)
# inside the espressif/idf container. Idempotent: the cloned/patched MicroPython tree is
# reused when the recorded patch hashes match, and re-created otherwise.
#
# Usage: scripts/build_firmware.sh [--work DIR] [--out FILE] [--usb-only] [--clean]
#                                  [--app-version VERSION] [--install HOST] [--dry-run]
#
# No sudo. Network use: MicroPython, its pinned ESP32 submodules, and the container image.
set -euo pipefail

# ---- pinned facts (do not change without updating docs/BUILD.md and tests) ----
MICROPYTHON_URL="https://github.com/micropython/micropython.git"
MICROPYTHON_TAG="v1.29.0"
MICROPYTHON_COMMIT="0fd6c573ea815774668bbb16b8e197c8822368b2"
IDF_IMAGE="docker.io/espressif/idf:v5.5.6"
# Patch order matters; the gamepad patch is appended by build_gamepad_image.sh.
PATCHES=(
  micropython-v1.29.0-qemu-core.patch
  micropython-v1.29.0-native-link.patch
  micropython-v1.29.0-motion-reset.patch
  micropython-v1.29.0-wifi-link.patch
)

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CORE="$REPO/firmware/core"

WORK="${OPENMBOT_WORK:-$HOME/.cache/openmbot-build}"
OUT=""
APP_VERSION=""
USB_ONLY=0
CLEAN=0
INSTALL_HOST=""
DRY_RUN=0
GAMEPAD=0   # internal: set by build_gamepad_image.sh
# Opt-in passive SLAM test image (docs/SLAM.md "Firmware test release"): OPENMBOT_SLAM=1 in the environment, off by default. Use a separate
# --work directory: the tree gets the PSRAM sdkconfig fragment (firmware/core/sdkconfig.slam) and its stamp changes.
SLAM=0
[[ "${OPENMBOT_SLAM:-0}" == 1 ]] && SLAM=1
# Opt-in passive IMU contact detector (docs/CONTACT.md): OPENMBOT_CONTACT=1 in the environment, off by default.
CONTACT=0
[[ "${OPENMBOT_CONTACT:-0}" == 1 ]] && CONTACT=1

die() { echo "error: $*" >&2; exit 1; }
note() { echo "==> $*"; }

usage() {
  sed -n '2,10p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit "${1:-0}"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --work)      [[ $# -ge 2 ]] || die "--work needs a directory"; WORK="$2"; shift 2 ;;
    --out)       [[ $# -ge 2 ]] || die "--out needs a file"; OUT="$2"; shift 2 ;;
    --app-version)
      [[ $# -ge 2 && "$2" =~ ^[a-zA-Z0-9._-]{1,31}$ ]] ||
        die "--app-version needs 1–31 letters, digits, dots, underscores or hyphens"
      APP_VERSION="$2"; shift 2 ;;
    --usb-only)  USB_ONLY=1; shift ;;
    --clean)     CLEAN=1; shift ;;
    --install)   [[ $# -ge 2 ]] || die "--install needs a host"; INSTALL_HOST="$2"; shift 2 ;;
    --dry-run)   DRY_RUN=1; shift ;;
    --gamepad)   GAMEPAD=1; shift ;;
    -h|--help)   usage 0 ;;
    *)           die "unknown option: $1 (see --help)" ;;
  esac
done

[[ -d "$CORE" ]] || die "firmware/core not found next to scripts/ (repo root: $REPO)"
command -v git >/dev/null 2>&1 || die "git is required"

# ---- container runtime: podman preferred, docker as fallback ----
CONTAINER=""
for c in podman docker; do
  if command -v "$c" >/dev/null 2>&1; then CONTAINER="$c"; break; fi
done

# ---- patch list for this build ----
ACTIVE_PATCHES=("${PATCHES[@]}")
if (( USB_ONLY )); then
  # --usb-only: drop the Wi-Fi link patch (image without Wi-Fi features).
  ACTIVE_PATCHES=("${PATCHES[@]:0:3}")
fi
if (( GAMEPAD )); then
  ACTIVE_PATCHES+=("micropython-v1.29.0-gamepad.patch")
fi

STAMP="$WORK/source/.openmbot-build-stamp"
BUILD_DIR="$WORK/build"

current_stamp() {
  local p
  for p in "${ACTIVE_PATCHES[@]}"; do
    [[ -f "$CORE/$p" ]] || return 1
    sha256sum "$CORE/$p" | awk '{print $1}'
  done
  sha256sum "$CORE/sdkconfig.cyberpi" "$CORE/partitions-openmbot.csv" | awk '{print $1}'
  if (( SLAM )); then
    sha256sum "$CORE/sdkconfig.slam" | awk '{print $1}'
  fi
}

tree_is_current() {
  [[ -f "$STAMP" ]] || return 1
  local want got
  want="$(current_stamp)" || return 1
  got="$(cat "$STAMP" 2>/dev/null || true)"
  [[ "$want" == "$got" ]]
}

create_tree() {
  note "creating MicroPython tree in $WORK/source"
  rm -rf "$WORK/source"
  mkdir -p "$WORK"
  note "git clone --depth 1 --branch $MICROPYTHON_TAG $MICROPYTHON_URL"
  git clone --depth 1 --branch "$MICROPYTHON_TAG" "$MICROPYTHON_URL" "$WORK/source"
  local actual
  actual="$(git -C "$WORK/source" rev-parse HEAD)"
  if [[ "$actual" != "$MICROPYTHON_COMMIT" ]]; then
    die "MicroPython $MICROPYTHON_TAG is $actual, expected $MICROPYTHON_COMMIT (upstream moved; pin it again)"
  fi
  local p
  for p in "${ACTIVE_PATCHES[@]}"; do
    note "git apply firmware/core/$p"
    git -C "$WORK/source" apply "$CORE/$p"
  done
  git -C "$WORK/source" submodule update --init --depth 1 lib/berkeley-db-1.xx lib/micropython-lib lib/tinyusb
  cp "$CORE/partitions-openmbot.csv" "$WORK/source/ports/esp32/partitions-openmbot.csv"
  cat "$CORE/sdkconfig.cyberpi" >> "$WORK/source/ports/esp32/boards/sdkconfig.spiram_esp32"
  if (( SLAM )); then
    cat "$CORE/sdkconfig.slam" >> "$WORK/source/ports/esp32/boards/sdkconfig.spiram_esp32"
  fi
  # ESP-IDF retains values in the generated sdkconfig even after defaults change.
  if [[ -f "$BUILD_DIR/sdkconfig" ]]; then
    mv "$BUILD_DIR/sdkconfig" "$BUILD_DIR/sdkconfig.openmbot-previous"
  fi
  current_stamp > "$STAMP"
}

run_container() {
  [[ -n "$CONTAINER" ]] || die "neither podman nor docker found; install one of them"
  mkdir -p "$WORK" "$WORK/managed-components"
  printf 'include(/openmbot/firmware/core/micropython.cmake)\n' > "$WORK/user.cmake"

  local extra_env=""
  if [[ "${OPENMBOT_TURN_CONTROL:-0}" == 1 ]]; then
    extra_env=$'export OPENMBOT_TURN_CONTROL=1\n'
  fi
  if (( SLAM )); then
    extra_env+=$'export OPENMBOT_SLAM=1\n'
  fi
  if (( CONTACT )); then
    extra_env+=$'export OPENMBOT_CONTACT=1\n'
  fi
  local calibration value
  for calibration in OPENMBOT_ODOMETRY_TRACK_MM OPENMBOT_GYRO_YAW_SCALE; do
    value="${!calibration:-}"
    if [[ -n "$value" ]]; then
      [[ "$value" =~ ^[0-9]+([.][0-9]+)?$ ]] || die "$calibration must be a positive decimal number"
      extra_env+="export $calibration=$value"$'\n'
    fi
  done
  if (( GAMEPAD )); then
    [[ -n "${OPENMBOT_BLUEPAD32_DIR:-}" ]] || die "OPENMBOT_BLUEPAD32_DIR is not set (build_gamepad_image.sh sets it)"
    extra_env+=$'export OPENMBOT_GAMEPAD=1\n'
    extra_env+="export OPENMBOT_BLUEPAD32_DIR=/work/bluepad32\n"
    extra_env+="export OPENMBOT_GAMEPAD_COMPONENTS=/openmbot/firmware/core/gamepad\n"
  fi

  # Override the cached app label on each build and keep the user-module CMake argument.
  local inner
  inner=$(cat <<EOF
set -euo pipefail
$extra_env
cd /work/source && make -C mpy-cross
cd /work/source/ports/esp32 && export MICROPY_MPYCROSS=/work/source/mpy-cross/build/mpy-cross && make -j4 BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM BUILD=/work/build CMAKE_ARGS="-DUSER_C_MODULES=/work/user.cmake -DPROJECT_VER=$APP_VERSION"
EOF
)

  note "container: $CONTAINER run $IDF_IMAGE"
  "$CONTAINER" run --rm --userns=keep-id --security-opt label=disable \
    -v "$WORK":/work \
    -v "$REPO":/openmbot \
    -v "$WORK/managed-components":/opt/esp/root_managed_components \
    "$IDF_IMAGE" bash -lc "$inner"
}

report_image() {
  local image="$BUILD_DIR/micropython.bin"
  [[ -f "$image" ]] || die "build finished but $image is missing"
  if [[ -n "$OUT" ]]; then
    mkdir -p "$(dirname "$OUT")"
    cp "$image" "$OUT"
    image="$OUT"
  fi
  echo "image: $image"
  echo "sha256: $(sha256sum "$image" | awk '{print $1}')"
}

# ---- main ----
if (( CLEAN )); then
  if (( GAMEPAD )); then
    # Keep the Bluepad32/BTstack checkout; only force a fresh firmware tree.
    note "clean: removing $WORK/source and $WORK/build (keeping bluepad32)"
    if (( DRY_RUN )); then
      echo "DRY-RUN: rm -rf '$WORK/source' '$WORK/build'"
    else
      rm -rf "$WORK/source" "$WORK/build"
    fi
  else
    note "clean: removing $WORK"
    if (( DRY_RUN )); then
      echo "DRY-RUN: rm -rf '$WORK'"
    else
      rm -rf "$WORK"
    fi
  fi
fi

if (( DRY_RUN )); then
  echo "DRY-RUN: no clone, no container run, nothing written"
  echo "DRY-RUN: repo        = $REPO"
  echo "DRY-RUN: work dir    = $WORK"
  echo "DRY-RUN: container   = ${CONTAINER:-<podman or docker required>}"
  if [[ -n "$APP_VERSION" ]]; then
    echo "DRY-RUN: app version = $APP_VERSION"
  fi
  echo "DRY-RUN: image       = $IDF_IMAGE"
  echo "DRY-RUN: clone       = git clone --depth 1 --branch $MICROPYTHON_TAG $MICROPYTHON_URL \$WORK/source"
  echo "DRY-RUN: verify HEAD = $MICROPYTHON_COMMIT"
  for p in "${ACTIVE_PATCHES[@]}"; do
    echo "DRY-RUN: git apply firmware/core/$p"
  done
  echo "DRY-RUN: copy partitions-openmbot.csv and append sdkconfig.cyberpi"
  echo "DRY-RUN: make -C mpy-cross; then ports/esp32 make -j4 BOARD=ESP32_GENERIC BOARD_VARIANT=SPIRAM"
  if (( GAMEPAD )); then
    echo "DRY-RUN: env = OPENMBOT_GAMEPAD=1 OPENMBOT_BLUEPAD32_DIR=/work/bluepad32 OPENMBOT_GAMEPAD_COMPONENTS=/openmbot/firmware/core/gamepad"
  fi
  exit 0
fi

if ! tree_is_current; then
  create_tree
else
  note "reusing patched tree in $WORK/source (patch hashes match)"
fi

run_container
report_image

if [[ -n "$INSTALL_HOST" ]]; then
  note "installing over Wi-Fi to $INSTALL_HOST"
  python3 "$REPO/scripts/ota_wifi.py" "$BUILD_DIR/micropython.bin" --host "$INSTALL_HOST"
fi
