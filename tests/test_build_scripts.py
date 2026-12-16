"""CPU-only checks for the one-command firmware build scripts.

No network, no container, no clone: syntax checks, static content checks against the
pinned facts, and --dry-run exercises (which must not clone or build).
"""

import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent
BUILD = REPO / "scripts" / "build_firmware.sh"
GAMEPAD = REPO / "scripts" / "build_gamepad_image.sh"
SDKCONFIG = REPO / "firmware" / "core" / "sdkconfig.cyberpi"

MICROPYTHON_TAG = "v1.29.0"
MICROPYTHON_COMMIT = "0fd6c573ea815774668bbb16b8e197c8822368b2"
BLUEPAD32_COMMIT = "d49ff7afb30ea29317d913b1fdea4434515cfe6e"
BTSTACK_COMMIT = "9edb5d82ea6ec4466a393415d65030929330acdf"
PATCH_ORDER = [
    "micropython-v1.29.0-qemu-core.patch",
    "micropython-v1.29.0-native-link.patch",
    "micropython-v1.29.0-motion-reset.patch",
    "micropython-v1.29.0-wifi-link.patch",
]

SDKCONFIG_LINES = [
    "# OpenMBot physical CyberPi (ESP32-D0WD rev 1.0, 8 MB flash)",
    "CONFIG_ESP32_REV_MIN_0=y",
    "CONFIG_ESPTOOLPY_FLASHMODE_DIO=y",
    "CONFIG_ESPTOOLPY_FLASHFREQ_40M=y",
    "CONFIG_ESPTOOLPY_FLASHSIZE_8MB=y",
    "CONFIG_ESPTOOLPY_FLASHSIZE_4MB=n",
    "CONFIG_PARTITION_TABLE_CUSTOM=y",
    'CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions-openmbot.csv"',
    "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y",
    "CONFIG_BOOTLOADER_COMPILER_OPTIMIZATION_SIZE=y",
    "CONFIG_BOOTLOADER_LOG_LEVEL_WARN=y",
    "# Keep the optional test-release label in the ESP app descriptor.",
    "# CONFIG_APP_EXCLUDE_PROJECT_VER_VAR is not set",
]


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


# ---- syntax ----

@pytest.mark.parametrize("script", [BUILD, GAMEPAD])
def test_bash_syntax(script: Path):
    bash = shutil.which("bash")
    if bash is None:
        pytest.skip("bash not available")
    result = subprocess.run(
        [bash, "-n", str(script)], capture_output=True, text=True, timeout=30
    )
    assert result.returncode == 0, result.stderr


# ---- pinned facts and patch order (static) ----

def test_build_script_pins_micropython():
    text = read(BUILD)
    assert MICROPYTHON_TAG in text
    assert MICROPYTHON_COMMIT in text
    assert "https://github.com/micropython/micropython.git" in text
    assert "--depth 1 --branch" in text


def test_build_script_patch_order():
    import re
    text = read(BUILD)
    positions = [text.index(p) for p in PATCH_ORDER]
    assert positions == sorted(positions), "patches must be applied in order"
    # The default PATCHES array holds exactly the four standard patches, in order.
    match = re.search(r"PATCHES=\(([^)]*)\)", text)
    assert match, "PATCHES array not found"
    listed = match.group(1).split()
    assert listed == PATCH_ORDER
    # The gamepad patch is only ever added on top of that list.
    assert "micropython-v1.29.0-gamepad.patch" in text


def test_gamepad_script_pins_bluepad32_and_btstack():
    text = read(GAMEPAD)
    assert BLUEPAD32_COMMIT in text
    assert BTSTACK_COMMIT in text
    assert "https://gitlab.com/ricardoquesada/bluepad32" in text
    assert "git submodule update --init external/btstack" in text
    # The gamepad patch is added on top of the standard patch order.
    assert "micropython-v1.29.0-gamepad.patch" in read(BUILD)


def test_no_sudo():
    for script in (BUILD, GAMEPAD):
        for line in read(script).splitlines():
            assert not line.lstrip().startswith("sudo "), f"sudo in {script.name}"


# ---- sdkconfig fragment ----

def test_sdkconfig_cyberpi_content():
    lines = read(SDKCONFIG).splitlines()
    assert lines == SDKCONFIG_LINES


# ---- licence gate and dry-run (no clone, no build) ----

def _run(script: Path, args, tmp_path, stdin=""):
    bash = shutil.which("bash")
    if bash is None:
        pytest.skip("bash not available")
    work = tmp_path / "work"
    return subprocess.run(
        [bash, str(script), *args, "--work", str(work)],
        input=stdin, capture_output=True, text=True, timeout=60,
    )


def test_gamepad_refuses_without_licence_acceptance(tmp_path):
    # Non-interactive stdin (empty): must refuse with a licence message.
    result = _run(GAMEPAD, ["--dry-run"], tmp_path)
    assert result.returncode != 0
    assert "licence" in (result.stdout + result.stderr).lower()
    assert not (tmp_path / "work").exists(), "refusal must not create the work dir"


def test_gamepad_refuses_wrong_interactive_answer(tmp_path):
    result = _run(GAMEPAD, ["--dry-run"], tmp_path, stdin="no\n")
    assert result.returncode != 0
    assert "licence" in (result.stdout + result.stderr).lower()


def test_gamepad_dry_run_with_acceptance(tmp_path):
    result = _run(GAMEPAD, ["--dry-run", "--accept-btstack-licence"], tmp_path)
    assert result.returncode == 0, result.stderr
    out = result.stdout
    assert "DRY-RUN" in out
    assert BLUEPAD32_COMMIT in out
    assert BTSTACK_COMMIT in out
    assert "OPENMBOT_GAMEPAD=1" in out
    assert not (tmp_path / "work").exists(), "dry-run must not clone into the work dir"


def test_build_accepts_a_testing_image_label(tmp_path):
    result = _run(BUILD, ["--dry-run", "--app-version", "0.1.0rc2-testing"], tmp_path)
    assert result.returncode == 0, result.stderr
    assert "app version = 0.1.0rc2-testing" in result.stdout
    bad = _run(BUILD, ["--dry-run", "--app-version", "0.1.0 rc2"], tmp_path)
    assert bad.returncode != 0 and "--app-version" in bad.stderr


def test_build_dry_run_prints_plan(tmp_path):
    result = _run(BUILD, ["--dry-run"], tmp_path)
    assert result.returncode == 0, result.stderr
    out = result.stdout
    assert "DRY-RUN" in out
    assert MICROPYTHON_COMMIT in out
    for patch in PATCH_ORDER:
        assert patch in out
    assert not (tmp_path / "work").exists(), "dry-run must not create the work dir"


def test_build_usb_only_dry_run_drops_wifi_patch(tmp_path):
    result = _run(BUILD, ["--dry-run", "--usb-only"], tmp_path)
    assert result.returncode == 0, result.stderr
    out = result.stdout
    assert "micropython-v1.29.0-wifi-link.patch" not in out
    assert "micropython-v1.29.0-qemu-core.patch" in out


def test_build_rejects_unknown_option(tmp_path):
    result = _run(BUILD, ["--nope"], tmp_path)
    assert result.returncode != 0
    assert "unknown option" in (result.stdout + result.stderr).lower()
