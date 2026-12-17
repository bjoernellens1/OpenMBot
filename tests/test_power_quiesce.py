"""Static guards for the light-sleep safety locks (task Q1): every esp_pm_lock_acquire has a
matching esp_pm_lock_release in the same function, the locks are created exactly once per name,
power.c applies the per-level lock policy, and all PM code compiles to nothing without
CONFIG_PM_ENABLE. Grep/AST-style, like tests/test_drivers_guard.py."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
DRIVERS = CORE / "drivers"
MBUILD = DRIVERS / "mbuild.c"
IMU = DRIVERS / "imu.c"
BOARD_IO = DRIVERS / "board_io.c"
POWER = CORE / "power.c"


def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _function(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth, i = 1, brace + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[brace:i]


def _block_after(text, marker):
    start = text.index(marker)
    brace = text.index("{", start)
    depth, i = 1, brace + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[brace:i]


def test_every_acquire_has_a_matching_release_in_the_same_function():
    # mbuild.c: both transitions live in the pm_update() helper called from mbuild_poll().
    mbuild = _strip(MBUILD.read_text())
    pm_update = _function(mbuild, "static void pm_update(")
    assert pm_update.count("esp_pm_lock_acquire(") == 1
    assert pm_update.count("esp_pm_lock_release(") == 1
    poll = _function(mbuild, "size_t mbuild_poll(")
    assert "pm_update()" in poll  # the poll path (send + completion/timeout) refreshes the lock
    # imu.c / board_io.c: inline pairs inside the task function, none left unmatched.
    imu = _function(_strip(IMU.read_text()), "static void imu_task(")
    assert imu.count("esp_pm_lock_acquire(") == imu.count("esp_pm_lock_release(") == 1
    board = _function(_strip(BOARD_IO.read_text()), "static void dim_task(")
    assert board.count("esp_pm_lock_acquire(") == board.count("esp_pm_lock_release(") >= 3


def test_locks_are_created_once_with_the_expected_names_and_types():
    mbuild = _strip(MBUILD.read_text())
    imu = _strip(IMU.read_text())
    board = _strip(BOARD_IO.read_text())
    power = _strip(POWER.read_text())
    assert mbuild.count("esp_pm_lock_create(") == 1
    assert 'esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "mbuild", &pm_lock)' in mbuild
    assert imu.count("esp_pm_lock_create(") == 1
    assert 'esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "imu", &pm_lock)' in imu
    assert board.count("esp_pm_lock_create(") == 1
    assert 'esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "board_io", &pm_lock)' in board
    assert power.count("esp_pm_lock_create(") == 2
    assert 'esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "power_active", &lock_active)' in power
    assert 'esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "power_idle", &lock_idle)' in power
    # Created once: guarded by a first-use NULL check, not by a repeating call.
    assert "if (lock_active == NULL)" in power


def test_power_lock_policy_per_level():
    pm = _function(_strip(POWER.read_text()), "static void power_apply_pm(")
    assert ".light_sleep_enable = true," in pm  # the locks now decide, not esp_pm_configure
    assert "esp_pm_configure(&pm)" in pm
    active = _block_after(pm, "if (level == POWER_ACTIVE)")
    idle = _block_after(pm, "} else if (level == POWER_IDLE)")
    rest = _block_after(pm, "} else {")
    # ACTIVE: hold both locks.
    assert "esp_pm_lock_acquire(lock_active)" in active
    assert "esp_pm_lock_acquire(lock_idle)" in active
    assert "esp_pm_lock_release(" not in active
    # IDLE: DFS allowed, hold only power_idle (no light sleep).
    assert "esp_pm_lock_acquire(lock_idle)" in idle
    assert "esp_pm_lock_release(lock_active)" in idle
    assert "esp_pm_lock_release(lock_idle)" not in idle
    # STANDBY and DEEP: hold neither (light sleep allowed).
    assert "esp_pm_lock_acquire(" not in rest
    assert "esp_pm_lock_release(lock_active)" in rest
    assert "esp_pm_lock_release(lock_idle)" in rest


def test_mbuild_hold_covers_outstanding_requests_and_push_mode():
    mbuild = _strip(MBUILD.read_text())
    pm_update = _function(mbuild, "static void pm_update(")
    assert "engine.outstanding > 0" in pm_update
    assert "push_active" in pm_update
    # Push-mode hook exists (call sites in ultrasonic.c/quad_color.c are a documented TODO).
    push = _function(mbuild, "void mbuild_set_push_active(bool active)")
    assert "push_active = active" in push and "pm_update()" in push
    assert "TODO" in MBUILD.read_text()  # in the mbuild_set_push_active comment
    # The lock is created at UART init, next to uart_driver_install.
    init = _function(mbuild, "esp_err_t mbuild_init(")
    assert "uart_driver_install" in init and "esp_pm_lock_create(" in init


def test_imu_lock_wraps_one_cycle_not_one_byte():
    imu = _function(_strip(IMU.read_text()), "static void imu_task(")
    acquire = imu.index("esp_pm_lock_acquire(")
    release = imu.index("esp_pm_lock_release(")
    batch = imu.index("batch_t batch = {0};")
    wom = imu.index("IMU_WOM_INT_STATUS")
    # Acquire before the cycle's first I2C transfer, release after the last one (the WOM read).
    assert acquire < batch < wom < release


def test_every_pm_call_is_gated_by_config_pm_enable():
    for path in (MBUILD, IMU, BOARD_IO, POWER):
        stack = []
        for line in path.read_text().splitlines():
            stripped = re.sub(r"//.*$", "", line).strip()
            if stripped.startswith("#if"):
                stack.append("CONFIG_PM_ENABLE" in stripped)
            elif stripped.startswith("#endif"):
                if stack:
                    stack.pop()
            elif stripped.startswith("#else"):
                if stack:
                    stack[-1] = not stack[-1]
            elif "esp_pm_" in stripped:
                assert any(stack), (path.name, stripped)