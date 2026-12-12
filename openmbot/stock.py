"""Read-only requests for an established stock CyberPi Live Mode session."""

import ast
import re

from .f3 import F3Session


_SCRIPT_TYPE = b"\x28"
_REQUEST_MODE = b"\x01"
_VERSION_SCRIPT = b"cyberpi.get_firmware_version()"
_VERSION_REPLY_LIMIT = 128


def read_firmware_version(session: F3Session, *, request_id: int) -> str:
    """Query the firmware version using a fresh ID chosen by the caller."""
    if type(request_id) is not int or not 0 <= request_id <= 0xFFFF:
        raise ValueError("F3 request ID must be an unsigned 16-bit integer")

    index = request_id.to_bytes(2, "little")
    request = (
        _SCRIPT_TYPE + _REQUEST_MODE + index
        + len(_VERSION_SCRIPT).to_bytes(2, "little") + _VERSION_SCRIPT
    )
    reply = session.exchange(
        request,
        reply_prefix=_SCRIPT_TYPE,
        reply_matches=lambda body: body[2:4] == index,
        max_reply_body_bytes=_VERSION_REPLY_LIMIT,
    )
    # Live Mode's reply header includes mode and two bytes before the literal.
    try:
        result = ast.literal_eval(reply[6:].decode("utf-8"))
    except (SyntaxError, ValueError):
        raise ValueError("Malformed F3 firmware-version reply") from None

    version = result.get("ret") if type(result) is dict else None
    if type(version) is not str or re.fullmatch(r"[0-9]+(?:\.[0-9]+){2}", version) is None:
        raise ValueError("F3 reply lacks a dotted numeric firmware version")
    return version
