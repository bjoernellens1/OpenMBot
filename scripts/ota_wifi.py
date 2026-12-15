"""Authenticated Wi-Fi OTA: stream a MicroPython image into the robot's inactive slot (docs/OTA-WIFI.md).

LAN only; PSK-authenticated, not encrypted. The robot must be disarmed.
"""

import argparse
import hashlib
import socket
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from openmbot.link_auth import _mac, client_handshake  # noqa: E402

PORT = 7448
CLIENT_TO_SERVER = 3
SERVER_TO_CLIENT = 4
TAG_SIZE = 8
DATA_BYTES = 1024
MAX_PAYLOAD = 1 + DATA_BYTES
OP_BEGIN, OP_DATA, OP_END, OP_CONFIRM, OP_STATE = 1, 2, 3, 0x10, 0x11
STATUS = {1: "bad request", 2: "robot is armed or in maintenance", 3: "image size wrong or too large",
          4: "flash or boot-selector error", 5: "SHA-256 mismatch", 6: "unexpected operation",
          7: "timed out"}


class OtaError(Exception):
    pass


def encode_record(key, direction, counter, payload):
    if not 1 <= len(payload) <= MAX_PAYLOAD:
        raise ValueError("OTA record payload must be 1..%d bytes" % MAX_PAYLOAD)
    head = struct.pack("<H", len(payload))
    tag = _mac(key, bytes((direction,)), struct.pack("<I", counter), head, payload)[:TAG_SIZE]
    return head + payload + tag


class Session:
    """Authenticated OTA connection: one record per request, counters per direction."""

    def __init__(self, sock, key):
        self.sock = sock
        self.key = client_handshake(sock, key)
        self.tx = self.rx = 0

    @classmethod
    def connect(cls, host, key, port=PORT, timeout=5.0):
        sock = socket.create_connection((host, port), timeout=timeout)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            session = cls(sock, key)
        except Exception:
            sock.close()
            raise
        sock.settimeout(timeout)
        return session

    def send(self, payload):
        self.sock.sendall(encode_record(self.key, CLIENT_TO_SERVER, self.tx, payload))
        self.tx += 1

    def _recv_exact(self, size):
        data = bytearray()
        while len(data) < size:
            chunk = self.sock.recv(size - len(data))
            if not chunk:
                raise OtaError("robot closed the connection")
            data.extend(chunk)
        return bytes(data)

    def recv(self):
        """Return (status, extra) of the next authenticated reply."""
        head = self._recv_exact(2)
        length = struct.unpack("<H", head)[0]
        if not 1 <= length <= MAX_PAYLOAD:
            raise OtaError("invalid reply length")
        payload = self._recv_exact(length)
        tag = self._recv_exact(TAG_SIZE)
        expected = _mac(self.key, bytes((SERVER_TO_CLIENT,)), struct.pack("<I", self.rx), head, payload)[:TAG_SIZE]
        if not _compare(tag, expected):
            raise OtaError("invalid reply tag")
        self.rx += 1
        return payload[0], payload[1:]

    def call(self, payload):
        self.send(payload)
        status, extra = self.recv()
        if status:
            raise OtaError(STATUS.get(status, "error %d" % status))
        return extra

    def state(self):
        extra = self.call(bytes((OP_STATE,)))
        return extra[1:].decode(), bool(extra[0])

    def confirm(self):
        self.call(bytes((OP_CONFIRM,)))

    def close(self):
        self.sock.close()


def _compare(a, b):
    import hmac
    return hmac.compare_digest(a, b)


def upload(session, image, progress=None):
    """Stream `image` (bytes); returns after the robot accepted it and scheduled its reboot."""
    digest = hashlib.sha256(image).digest()
    session.call(struct.pack("<BI", OP_BEGIN, len(image)) + digest)
    sent = 0
    try:
        for offset in range(0, len(image), DATA_BYTES):
            session.send(bytes((OP_DATA,)) + image[offset:offset + DATA_BYTES])
            sent = offset + min(DATA_BYTES, len(image) - offset)
            if progress:
                progress(sent, len(image))
    except OSError:
        # The robot aborts and replies with its reason before closing.
        try:
            status, _ = session.recv()
        except (OtaError, OSError):
            raise OtaError("connection lost after %d bytes" % sent) from None
        raise OtaError(STATUS.get(status, "error %d" % status)) from None
    session.call(bytes((OP_END,)))


def wait_for_reboot(host, key, old_label, *, port=PORT, timeout_s=90.0, poll_s=1.0, sleep=time.sleep):
    """Reconnect after the reboot; return a session on the new slot."""
    deadline = time.monotonic() + timeout_s
    last = "no connection"
    while time.monotonic() < deadline:
        sleep(poll_s)
        try:
            session = Session.connect(host, key, port, timeout=3.0)
        except (OSError, ConnectionError) as error:
            last = str(error)
            continue
        try:
            label, pending = session.state()
        except (OSError, OtaError, ConnectionError) as error:
            session.close()
            last = str(error)
            continue
        if label != old_label:
            return session, label, pending
        session.close()  # still the old image: the robot has not rebooted yet
    raise OtaError("robot did not come back on the new slot: " + last)


def load_key(path):
    key = Path(path).expanduser().read_bytes()
    if len(key) != 32:
        raise SystemExit("key file must hold exactly 32 bytes")
    return key


def run(host, key, image, *, port=PORT, out=print, confirm=True, **wait):
    started = time.monotonic()
    session = Session.connect(host, key, port)
    try:
        old_label, pending = session.state()
        out("running %s%s" % (old_label, " (pending verify)" if pending else ""))
        t0 = time.monotonic()
        upload(session, image)
        elapsed = time.monotonic() - t0
        out("uploaded %d bytes in %.1f s (%.0f KiB/s)" % (len(image), elapsed, len(image) / 1024 / max(elapsed, 1e-9)))
    finally:
        session.close()
    session, label, pending = wait_for_reboot(host, key, old_label, port=port, **wait)
    try:
        if not pending:
            raise OtaError("new slot %s is not pending verification" % label)
        if not confirm:
            # Temporary / bench images: leave the slot pending-verify so that the next reset rolls back to the old confirmed slot.
            out("running %s (pending verify); NOT confirmed: the next reset rolls back to %s" % (label, old_label))
            return label, time.monotonic() - started
        session.confirm()
        label_after, pending_after = session.state()
        if pending_after:
            raise OtaError("confirmation did not take effect")
    finally:
        session.close()
    total = time.monotonic() - started
    out("confirmed %s; total %.1f s" % (label_after, total))
    return label_after, total


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("image", help="micropython.bin")
    ap.add_argument("--host", default="10.42.0.230")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--key", default="~/.config/openmbot/link.key")
    ap.add_argument("--no-confirm", action="store_true",
                    help="stay pending-verify after the reboot (bench / temporary images); the next reset rolls back to the old slot")
    args = ap.parse_args(argv)
    image = Path(args.image).read_bytes()
    try:
        run(args.host, load_key(args.key), image, port=args.port, confirm=not args.no_confirm)
    except (OtaError, OSError, ConnectionError) as error:
        raise SystemExit("OTA failed: %s" % error)


if __name__ == "__main__":
    main()
