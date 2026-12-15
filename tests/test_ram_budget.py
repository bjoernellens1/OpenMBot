"""Internal-RAM guard (docs/MEMORY.md): a static array above 2 KB in firmware/core takes internal DRAM
(.dram0.bss) for good. New ones must live in PSRAM (EXT_RAM_BSS_ATTR or heap_caps_malloc(MALLOC_CAP_SPIRAM)) or be
listed here with the reason they have to stay internal."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CORE = ROOT / "firmware/core"
LIMIT = 2048

TYPE_SIZE = {"StackType_t": 4, "uint8_t": 1, "int8_t": 1, "char": 1, "bool": 1, "uint16_t": 2, "int16_t": 2,
             "uint32_t": 4, "int32_t": 4, "float": 4, "uint64_t": 8, "int64_t": 8, "double": 8}
UNKNOWN_ELEMENT_BYTES = 16  # struct element types: a conservative lower bound

# (file, array) -> why it stays in internal RAM. Task stacks: FreeRTOS tasks that call flash/OTA code, run the
# control loop, own DMA or I2C/UART buffers, or are latency critical must not take their stack from PSRAM.
ALLOWED = {
    ("native_link_tcp.c", "tcp_stack"): "Link TCP task serves OTA frames: flash writes run on this stack",
    ("drivers/board_io.c", "task_stack"): "I2C/LCD owner task: bus buffers on the stack",
    ("drivers/imu.c", "stack"): "IMU FIFO task at kHz rate, I2C",
    ("estimation.c", "stack"): "200 Hz estimator: latency critical",
    ("native_link.c", "transport_stack"): "UART0 Link transport, OTA/flash path",
    ("power.c", "power_task_stack"): "power manager: light sleep and deep sleep with the cache off",
    ("motion.c", "control_stack"): "motion control loop: real-time",
    ("native_core.c", "acquisition_stack"): "UART2 acquisition: real-time",
    ("odometry.c", "stack"): "simulated odometry (QEMU profile only)",
}


def _constants(text):
    values = {}
    for name, value in re.findall(r"#define\s+(\w+)\s+([^\n/]+?)\s*(?://.*)?$", text, re.M):
        values[name] = value
    for body in re.findall(r"enum\s*\w*\s*\{(.*?)\}", text, re.S):
        previous = "-1"
        for member in re.sub(r"//[^\n]*|/\*.*?\*/", "", body, flags=re.S).split(","):
            member = member.strip()
            if not member:
                continue
            name, _, value = (part.strip() for part in member.partition("="))
            values[name] = value or "(%s)+1" % previous
            previous = name
    return values


def _evaluate(expression, constants, depth=0):
    expression = re.sub(r"sizeof\((\w+)\)", lambda m: str(TYPE_SIZE.get(m.group(1), UNKNOWN_ELEMENT_BYTES)), expression)
    for _ in range(64):
        replaced = re.sub(r"\b[A-Za-z_]\w*\b", lambda m: "(%s)" % constants[m.group(0)] if m.group(0) in constants
                          else m.group(0), expression)
        if replaced == expression:
            break
        expression = replaced
    expression = re.sub(r"\b(\d+)[uUlL]+\b", r"\1", expression)
    if re.search(r"[A-Za-z_]", expression):
        return None
    try:
        return int(eval(expression, {"__builtins__": {}}, {}))
    except Exception:
        return None


def _all_constants():
    values = {}
    for path in sorted(list(CORE.rglob("*.h")) + list(CORE.rglob("*.c"))):
        if "gamepad" not in path.parts and ("third_party" not in path.parts or "mavlink" in path.parts):
            for name, value in _constants(path.read_text()).items():
                values.setdefault(name, value)
    return values


def _static_arrays():
    global_constants = _all_constants()
    pattern = re.compile(r"^(?:EXT_RAM_BSS_ATTR\s+)?static\s+(?:volatile\s+)?([A-Za-z_]\w*(?:\s+\*)?)\s+(\w+)\s*((?:\[[^\]]+\])+)\s*(?:=|;)",
                         re.M)
    for path in sorted(CORE.rglob("*.c")):
        if "third_party" in path.parts or "gamepad" in path.parts:
            continue
        text = path.read_text()
        constants = dict(global_constants, **_constants(text))
        for match in pattern.finditer(text):
            line_start = text.rfind("\n", 0, match.start()) + 1
            line = text[line_start:match.end()]
            if "const " in line.split(match.group(2))[0] or "EXT_RAM_BSS_ATTR" in line or "RTC_DATA_ATTR" in line:
                continue
            element = TYPE_SIZE.get(match.group(1).strip(), UNKNOWN_ELEMENT_BYTES)
            count = 1
            for dim in re.findall(r"\[([^\]]+)\]", match.group(3)):
                value = _evaluate(dim, constants)
                count *= value if value is not None else 1 << 20  # unevaluable: force a decision
            yield path.relative_to(CORE).as_posix(), match.group(2), element * count


def test_no_new_large_static_array_in_internal_ram():
    offenders = [(f, n, size) for f, n, size in _static_arrays() if size > LIMIT and (f, n) not in ALLOWED]
    assert not offenders, ("static arrays above 2 KB take internal DRAM; put them in PSRAM (heap_caps_malloc with "
                           "MALLOC_CAP_SPIRAM, or EXT_RAM_BSS_ATTR with SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY) or "
                           "add them to ALLOWED with a reason: %r" % offenders)


def test_allow_list_has_no_stale_entries():
    found = {(f, n) for f, n, size in _static_arrays() if size > LIMIT}
    stale = set(ALLOWED) - found
    assert not stale, "remove from ALLOWED (no longer a large static array): %r" % sorted(stale)


def test_psram_moves_are_in_place():
    recording = (CORE / "recording.c").read_text()
    assert "heap_caps_malloc(STACK_BYTES, MALLOC_CAP_SPIRAM" in recording and "static StackType_t *stack;" in recording
    history = (CORE / "history.c").read_text()
    assert "heap_caps_calloc(1, sizeof(*writer), MALLOC_CAP_SPIRAM" in history
    patch = (CORE / "micropython-v1.29.0-wifi-link.patch").read_text()
    for needle in ("CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM=y", "CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL=512",
                   "sdkconfig.openmbot-ram"):
        assert needle in patch


def test_chassis_sense_and_hw_tasks_are_merged():
    sense = (CORE / "chassis_sense.c").read_text()
    assert "xTaskCreate" not in sense and "openmbot_chassis_sense_poll" in sense
    assert "openmbot_chassis_sense_poll(" in (CORE / "peripherals.c").read_text()


def test_bluetooth_memory_is_released_while_gamepad_mode_is_off():
    source = (CORE / "drivers/gamepad.c").read_text()
    assert "esp_bt_controller_mem_release(ESP_BT_MODE_BTDM)" in source and "bt_released" in source


def test_memory_metric_is_exposed_everywhere():
    core = (CORE / "native_core.c").read_text()
    assert "STORE(MP_QSTR_mem, mem_dict())" in core and "MP_QSTR_internal_largest" in core
    mav = (CORE / "native_mavlink.c").read_text()
    assert '"om_iram"' in mav and "mavlink_msg_named_value_int_pack" in mav
