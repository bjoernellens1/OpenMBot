"""Static guard for the LED PWM task (firmware/core/board_io.c)."""
import pathlib
import re

SOURCE = pathlib.Path(__file__).resolve().parents[1] / "firmware/core/board_io.c"
FORBIDDEN = ("malloc", "calloc", "realloc", "printf", "ESP_LOG", "heap_caps", "float", "double", "pvPortMalloc")
LOOP = "pwm_task"
MAX_PRIORITY = 4  # below acquisition (5) and control (6)


def _text():
    text = SOURCE.read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _body(text, name):
    match = re.search(r"^static void %s\([^)]*\)\s*\{" % name, text, re.M)
    assert match, name
    depth, i = 1, match.end()
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[match.end():i]


def test_pwm_loop_has_no_allocation_logging_or_float():
    body = _body(_text(), LOOP)
    assert "for (;;)" in body
    offenders = [word for word in FORBIDDEN if re.search(r"\b%s\w*" % word, body)]
    assert not offenders, offenders
    assert not re.search(r"\d\.\d|\d[fF]\b", body)  # float literals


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
    body = _body(_text(), LOOP)
    assert "xSemaphoreTake" not in body and "portMAX_DELAY" not in body
    assert "api_lock" not in body


def test_binary_code_modulation_planes():
    text = _text()
    assert re.search(r"plane_units\[BOARD_IO_PLANES\] = \{1, 2, 4, 8\}", text)
    assert "isr_late" in text
