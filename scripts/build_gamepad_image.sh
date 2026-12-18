#!/usr/bin/env bash
# Build the OpenMBot gamepad add-on firmware image (DualShock 4 over Bluetooth Classic,
# Bluepad32 + BTstack). Fetches Bluepad32 at a pinned commit into the work dir (never
# into the repo) and then reuses scripts/build_firmware.sh with the gamepad patch.
#
# Usage: scripts/build_gamepad_image.sh [--work DIR] [--out FILE] [--clean]
#                                       [--install HOST] [--dry-run]
#                                       [--accept-btstack-licence]
#
# BTstack licence (BlueKitchen): free for personal, non-commercial use only; commercial
# use needs a licence from BlueKitchen. The resulting image must not be redistributed
# commercially. You must accept it before the build starts.
set -euo pipefail

# ---- pinned facts (do not change without updating docs/GAMEPAD.md and tests) ----
BLUEPAD32_URL="https://gitlab.com/ricardoquesada/bluepad32.git"
BLUEPAD32_MIRROR="https://github.com/ricardoquesada/bluepad32.git"
BLUEPAD32_COMMIT="d49ff7afb30ea29317d913b1fdea4434515cfe6e"
BTSTACK_COMMIT="9edb5d82ea6ec4466a393415d65030929330acdf"

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

WORK="$HOME/.cache/openmbot-build"
OUT=""
CLEAN=0
INSTALL_HOST=""
DRY_RUN=0
ACCEPT_LICENCE=0

die() { echo "error: $*" >&2; exit 1; }
note() { echo "==> $*"; }

licence_notice() {
  cat >&2 <<'EOF'

BTstack licence notice (BlueKitchen GmbH):
  - BTstack is free for personal, NON-COMMERCIAL use only.
  - Commercial use requires a licence from BlueKitchen (https://bluekitchen-gmbh.com).
  - The resulting firmware image must not be redistributed commercially.

EOF
}

usage() {
  sed -n '2,17p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'
  exit "${1:-0}"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --work)                   [[ $# -ge 2 ]] || die "--work needs a directory"; WORK="$2"; shift 2 ;;
    --out)                    [[ $# -ge 2 ]] || die "--out needs a file"; OUT="$2"; shift 2 ;;
    --clean)                  CLEAN=1; shift ;;
    --install)                [[ $# -ge 2 ]] || die "--install needs a host"; INSTALL_HOST="$2"; shift 2 ;;
    --dry-run)                DRY_RUN=1; shift ;;
    --accept-btstack-licence) ACCEPT_LICENCE=1; shift ;;
    -h|--help)                usage 0 ;;
    *)                        die "unknown option: $1 (see --help)" ;;
  esac
done

# ---- licence gate: refuse without explicit acceptance, interactive or not ----
if (( ! ACCEPT_LICENCE )); then
  licence_notice
  if [[ -t 0 ]]; then
    printf 'Type "yes" to accept the BTstack licence and continue: '
    read -r answer || answer=""
    if [[ "$answer" != "yes" ]]; then
      die "BTstack licence not accepted; refusing to build"
    fi
  else
    die "BTstack licence not accepted; re-run interactively or pass --accept-btstack-licence"
  fi
fi

# Separate work tree so the standard build is unaffected: <work>/gamepad.
GAMEPAD_WORK="$WORK/gamepad"
BLUEPAD32_DIR="$GAMEPAD_WORK/bluepad32"

fetch_bluepad32() {
  [[ -d "$BLUEPAD32_DIR/.git" ]] || {
    note "git clone $BLUEPAD32_URL $BLUEPAD32_DIR"
    mkdir -p "$GAMEPAD_WORK"
    git clone "$BLUEPAD32_URL" "$BLUEPAD32_DIR"
  }
  note "checking out Bluepad32 $BLUEPAD32_COMMIT"
  git -C "$BLUEPAD32_DIR" fetch origin "$BLUEPAD32_COMMIT" 2>/dev/null || true
  if ! git -C "$BLUEPAD32_DIR" cat-file -e "$BLUEPAD32_COMMIT^{commit}" 2>/dev/null; then
    git -C "$BLUEPAD32_DIR" fetch --no-tags "$BLUEPAD32_MIRROR" "$BLUEPAD32_COMMIT"
  fi
  git -C "$BLUEPAD32_DIR" checkout --force "$BLUEPAD32_COMMIT"
  local actual
  actual="$(git -C "$BLUEPAD32_DIR" rev-parse HEAD)"
  [[ "$actual" == "$BLUEPAD32_COMMIT" ]] \
    || die "Bluepad32 checkout is $actual, expected $BLUEPAD32_COMMIT"
  note "git submodule update --init external/btstack"
  git -C "$BLUEPAD32_DIR" submodule update --init external/btstack
  note "checking out BTstack $BTSTACK_COMMIT"
  git -C "$BLUEPAD32_DIR/external/btstack" checkout --force "$BTSTACK_COMMIT"
  actual="$(git -C "$BLUEPAD32_DIR/external/btstack" rev-parse HEAD)"
  [[ "$actual" == "$BTSTACK_COMMIT" ]] \
    || die "BTstack checkout is $actual, expected $BTSTACK_COMMIT"
}

if (( DRY_RUN )); then
  echo "DRY-RUN: no clone, no container run, nothing written"
  echo "DRY-RUN: work dir    = $GAMEPAD_WORK"
  echo "DRY-RUN: clone       = git clone $BLUEPAD32_URL \$GAMEPAD_WORK/bluepad32"
  echo "DRY-RUN: checkout    = Bluepad32 $BLUEPAD32_COMMIT"
  echo "DRY-RUN: submodule   = git submodule update --init external/btstack; checkout $BTSTACK_COMMIT"
  echo "DRY-RUN: build       = scripts/build_firmware.sh --work $GAMEPAD_WORK --gamepad"
  echo "DRY-RUN: env         = OPENMBOT_GAMEPAD=1 OPENMBOT_BLUEPAD32_DIR=/work/bluepad32 OPENMBOT_GAMEPAD_COMPONENTS=/openmbot/firmware/core/gamepad"
  exit 0
fi

fetch_bluepad32

args=(--work "$GAMEPAD_WORK" --gamepad)
if [[ -n "$OUT" ]]; then args+=(--out "$OUT"); fi
if (( CLEAN )); then args+=(--clean); fi
if [[ -n "$INSTALL_HOST" ]]; then args+=(--install "$INSTALL_HOST"); fi

# build_firmware.sh maps its --work to the container's /work; Bluepad32 then lives at
# /work/bluepad32 and the gamepad env is derived from --gamepad there.
export OPENMBOT_BLUEPAD32_DIR="$BLUEPAD32_DIR"
exec bash "$REPO/scripts/build_firmware.sh" "${args[@]}"
