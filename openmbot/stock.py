"""Read-only stock CyberPi Live Mode connection and requests."""

import ast
from collections.abc import Callable
import re
from time import monotonic

from .f3 import F3Session, _encode


_SCRIPT_TYPE = b"\x28"
_REQUEST_MODE = b"\x01"
_ONLINE = _encode(b"\x0d\x00\x01")
_READY_REPLY_LIMIT = 64
_VERSION_SCRIPT = b"cyberpi.get_firmware_version()"
_VERSION_REPLY_LIMIT = 128


def _request_index(request_id: int) -> bytes:
    if type(request_id) is not int or not 0 <= request_id <= 0xFFFF:
        raise ValueError("F3 request ID must be an unsigned 16-bit integer")
    return request_id.to_bytes(2, "little")


def _read_value(session: F3Session, script: bytes, *, request_id: int, reply_limit: int):
    index = _request_index(request_id)
    request = _SCRIPT_TYPE + _REQUEST_MODE + index + len(script).to_bytes(2, "little") + script
    reply = session.exchange(
        request,
        reply_prefix=_SCRIPT_TYPE,
        reply_matches=lambda body: body[2:4] == index,
        max_reply_body_bytes=reply_limit,
    )
    # Live Mode's reply header includes mode and two bytes before the literal.
    try:
        result = ast.literal_eval(reply[6:].decode("utf-8"))
    except (SyntaxError, ValueError):
        raise ValueError("Malformed F3 script reply") from None
    if type(result) is not dict or "ret" not in result:
        raise ValueError("F3 script reply lacks a return value")
    return result["ret"]


def open_live_session(
    port, *, request_id: int, timeout_s: float = 1.0, clock: Callable[[], float] = monotonic,
) -> F3Session:
    """Send ONLINE and verify readiness on an already-open compatible port.

    The caller chooses a fresh probe ID and uses a different ID for each later
    query. A failed startup closes the port and leaves retries to the caller.
    """
    _request_index(request_id)
    session = F3Session(port, timeout_s=timeout_s, clock=clock)
    try:
        if port.write(_ONLINE) != len(_ONLINE):
            raise OSError("Incomplete F3 online frame write")
        ready = _read_value(session, b"1", request_id=request_id, reply_limit=_READY_REPLY_LIMIT)
        if type(ready) is not int or ready != 1:
            raise ValueError("F3 readiness probe returned an unexpected value")
        return session
    except BaseException:
        try:
            session.close()
        except OSError:
            pass
        raise


def read_firmware_version(session: F3Session, *, request_id: int) -> str:
    """Query the firmware version using a fresh ID chosen by the caller."""
    version = _read_value(
        session, _VERSION_SCRIPT, request_id=request_id, reply_limit=_VERSION_REPLY_LIMIT,
    )
    if type(version) is not str or re.fullmatch(r"[0-9]+(?:\.[0-9]+){2}", version) is None:
        raise ValueError("F3 reply lacks a dotted numeric firmware version")
    return version
