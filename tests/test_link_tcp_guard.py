"""Static guard for the Link-over-TCP hot path (firmware/core/native_link_tcp.c)."""
import pathlib
import re

SOURCE = pathlib.Path(__file__).resolve().parents[1] / "firmware/core/native_link_tcp.c"
# One-shot mbedtls_md_hmac allocates; it is allowed only in the handshake helper
# (hmac, used by handshake_mac, which authenticate_pending calls).
ONESHOT_ALLOWED = {"hmac"}
MAX_SEND_DEADLINE_US = 25000


def _text():
    text = SOURCE.read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _functions(text):
    """Map function name -> body for top-level C definitions."""
    found = {}
    for match in re.finditer(r"^[A-Za-z_][^\n;{}]*?\b(\w+)\([^;{}]*\)\s*\{", text, re.M):
        depth, i = 1, match.end()
        while depth and i < len(text):
            depth += {"{": 1, "}": -1}.get(text[i], 0)
            i += 1
        found[match.group(1)] = text[match.end():i]
    return found


def test_oneshot_hmac_only_in_handshake():
    functions = _functions(_text())
    assert "tcp_sink" in functions and "process_records" in functions
    offenders = [name for name, body in functions.items()
                 if "mbedtls_md_hmac(" in body and name not in ONESHOT_ALLOWED]
    assert not offenders, offenders
    for name in ("tcp_sink", "process_records"):
        assert "hmac(" not in re.sub(r"mbedtls_md_hmac_\w+\(|record_mac\(", "", functions[name])


def test_no_heap_allocation():
    assert not re.search(r"\b(?:m|c|re)alloc\s*\(", _text())


def test_send_deadline_bounded():
    text = _text()
    constant = re.search(r"SEND_DEADLINE_US\s*=\s*(\d+)", text)
    assert constant and int(constant.group(1)) <= MAX_SEND_DEADLINE_US
    body = _functions(text)["send_all"]
    assert "SEND_DEADLINE_US" in body
    assert not re.search(r"get_time\(\)\s*\+\s*\d{6,}", body)
