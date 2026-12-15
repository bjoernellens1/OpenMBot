"""Static guard for the LED hardware-dimming task (firmware/core/drivers/board_io.c)."""
import pathlib
import re

SOURCE = pathlib.Path(__file__).resolve().parents[1] / "firmware/core/drivers/board_io.c"
FORBIDDEN = ("malloc", "calloc", "realloc", "printf", "ESP_LOG", "heap_caps", "float", "double", "pvPortMalloc")
LOOP = "dim_task"
MAX_PRIORITY = 4  # below acquisition (5) and control (6)


def _text():
    text = SOURCE.read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _body(text, pattern):
    match = re.search(pattern, text, re.M)
    assert match, pattern
    depth, i = 1, match.end()
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[match.end():i]


def _loop_body(text):
    return _body(text, r"^static void %s\([^)]*\)\s*\{" % LOOP)


def _die_channels(text):
    match = re.search(r"die\[BOARD_IO_LEDS\]\[3\] = \{(.*?)\};", text, re.S)
    assert match, "die table"
    rows = re.findall(r"\{([\d, ]+)\}", match.group(1))
    assert rows, rows
    return [int(value) for row in rows for value in row.replace(" ", "").split(",")]


def _dim_reg(channel):
    # AW9523B DIM mapping measured on the robot 2026-12-14 (channel n = P0_n for n<8, else P1_(n-8)):
    # n<8 -> 0x24+n; 8<=n<=11 -> 0x20+(n-8); 12<=n<=15 -> 0x2C+(n-12).
    if channel < 8:
        return 0x24 + channel
    if channel <= 11:
        return 0x20 + (channel - 8)
    return 0x2C + (channel - 12)


def test_dim_loop_has_no_allocation_logging_or_float():
    body = _loop_body(_text())
    assert "for (;;)" in body
    offenders = [word for word in FORBIDDEN if re.search(r"\b%s\w*" % word, body)]
    assert not offenders, offenders
    assert not re.search(r"\d\.\d|\d[fF]\b", body)  # float literals


def test_no_gptimer_or_software_pwm_left():
    text = _text()
    assert "gptimer" not in text.lower()
    assert not re.search(r"\b(plane_units|pending_words|pending_dynamic|isr_frames|isr_late|stat_missed)\b", text)


def test_no_allocation_anywhere_in_driver():
    text = _text()
    assert not re.search(r"\b(malloc|calloc|realloc|heap_caps_\w+)\(", text)


def test_task_priority_below_acquisition_and_control():
    text = _text()
    priority = int(re.search(r"#define BOARD_IO_TASK_PRIORITY (\d+)", text).group(1))
    assert priority <= MAX_PRIORITY and priority < 5
    assert re.search(r"xTaskCreateStaticPinnedToCore\([^;]*BOARD_IO_TASK_PRIORITY", text, re.S)


def test_loop_task_does_no_float_via_helpers():
    text = _text()
    assert not re.search(r"\b(float|double)\b", text)


def test_task_never_blocks_on_caller_locks():
    body = _loop_body(_text())
    assert "xSemaphoreTake" not in body and "portMAX_DELAY" not in body
    assert "api_lock" not in body


def test_dim_helper_matches_measured_mapping():
    text = _text()
    helper = _body(text, r"static uint8_t dim_reg\(uint8_t channel\) \{")
    assert "channel < 8" in helper and "0x24 + channel" in helper
    assert "channel < 12" in helper and "0x20 + (channel - 8)" in helper
    assert "0x2C + (channel - 12)" in helper


def test_dim_registers_cover_every_map_channel():
    channels = _die_channels(_text())
    assert len(channels) == 15  # 5 LEDs x 3 channels
    assert 15 not in channels
    regs = [_dim_reg(channel) for channel in channels]
    assert all(0x20 <= reg <= 0x2F for reg in regs)
    assert len(set(regs)) == 15  # one DIM register per channel
    assert 0x2F not in regs  # that is channel 15, unused


def test_channel_15_never_enters_led_mode():
    text = _text()
    mask = int(re.search(r"#define LED_MODE_MASK (0x[0-9A-Fa-f]+)u?", text).group(1), 16)
    assert mask & (1 << 15) == 0  # bit 15 (P1_7) never cleared -> never LED mode
    assert mask == (1 << 15) - 1  # channels 0..14 do
    configure = _body(text, r"static esp_err_t configure\(void\) \{") + _body(
        text, r"static esp_err_t configure_regs\(bool use_preset, uint8_t preset\) \{")  # register setup was split out for the reset
    assert re.search(r"rmw\(dev_sink, 0x12, LED_MODE_MASK & 0xFF, false\)", configure)
    assert re.search(r"rmw\(dev_sink, 0x13, LED_MODE_MASK >> 8, false\)", configure)
    assert "write_reg(dev_sink, dim_reg" in configure  # init writes DIM 0 to every channel


def test_health_late_is_zero():
    text = _text()
    assert re.search(r"\.late = 0\b", text)