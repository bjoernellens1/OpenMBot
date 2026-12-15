"""Static guard for the Wi-Fi OTA path (firmware/core/native_ota.c)."""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[1] / "firmware/core"


def _text(name):
    text = (ROOT / name).read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _function(text, name):
    match = re.search(r"^[A-Za-z_][^\n;{}]*?\b%s\([^;{}]*\)\s*\{" % name, text, re.M)
    assert match, name
    depth, i = 1, match.end()
    while depth and i < len(text):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[match.end():i]


def test_no_allocation_and_fixed_buffers():
    text = _text("native_ota.c")
    assert not re.search(r"\b(?:m|c|re)alloc\s*\(|\bheap_caps_|\bpvPortMalloc", text)
    assert not re.search(r"mbedtls_md_hmac\(", text)  # one-shot HMAC allocates
    assert re.search(r"static uint8_t rx_buffer\[", text)
    assert re.search(r"DATA_BYTES\s*=\s*1024\b", text)


def test_chunk_path_writes_straight_to_flash():
    body = _function(_text("native_ota.c"), "handle")
    assert "esp_ota_write(" in body and "mbedtls_sha256_update(" in body
    assert "fopen" not in body and "LittleFS" not in body


def test_update_blocks_motion_and_refuses_when_armed():
    text = _text("native_ota.c")
    begin = _function(text, "begin_update")
    assert begin.index("openmbot_link_begin_ota()") < begin.index("openmbot_motion_try_maintenance()")
    assert begin.index("openmbot_motion_try_maintenance()") < begin.index("esp_ota_begin(")
    assert "authority.owner == 0 && !authority.maintenance" in _function(_text("motion.c"), "openmbot_motion_try_maintenance")
    assert "!ota_reserved" in _function(_text("native_link.c"), "reserve_usb_maintenance")
    finish = _function(text, "release_block")
    assert "openmbot_motion_set_maintenance(false)" in finish and "openmbot_link_end_ota()" in finish
    assert "release_block()" in _function(text, "close_session")


def test_failure_aborts_and_success_verifies_before_selecting():
    text = _text("native_ota.c")
    assert "esp_ota_abort(" in _function(text, "abort_update")
    assert "abort_update()" in _function(text, "close_session")
    finish = _function(text, "finish_update")
    order = [finish.index(token) for token in
             ("mbedtls_ct_memcmp(", "esp_ota_end(", "esp_ota_set_boot_partition(")]
    assert order == sorted(order)
    assert "esp_ota_mark_app_valid_cancel_rollback(" in text


def test_link_task_routes_ota_port_through_the_same_handshake():
    text = _text("native_link_tcp.c")
    assert "openmbot_ota_open(" in _function(text, "authenticate_pending")
    assert "mbedtls_ct_memcmp(expected" in _function(text, "authenticate_pending")
