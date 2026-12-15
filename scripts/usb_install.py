#!/usr/bin/env python3
"""Fast USB installer: stream an image straight into the inactive OTA slot.

The old staged path copied the image to /update.bin on LittleFS and then flashed
it from there (slow: every byte crossed the wire twice and the image had to fit
the filesystem). This installer instead streams 4096-byte blocks straight into
the inactive partition with esp32.Partition.writeblocks as they arrive, keeps a
running sha256 on the robot, and only calls set_boot() after the host digest
matches. Binary chunks use a length + crc32 header with a one-byte ACK/NAK
handshake pushed through MicroPython raw-paste mode; a base64 + crc32 staging
path is kept as a fallback for firmware without raw paste.

Install, reboot and confirm all happen inside ONE serial session: opening a
CH340 port resets the board, so a second connection would land on a running
robot instead of the maintenance REPL.
"""

import argparse
import base64
import binascii
import hashlib
import struct
import time
from pathlib import Path


BLOCK = 4096
BASE_BAUD = 115200
BAUD_CHOICES = (230400, 460800, 921600)
ACK = 0x06
NAK = 0x15
MAX_RETRIES = 5
_CHUNK_HEADER = struct.Struct("<II")  # length, crc32 (little endian)

_RAW_REPL_MARKER = b"raw REPL; CTRL-B to exit\r\n>"
_RAW_PASTE_MARKER = b"R\x01"
_END_OF_STREAM = _CHUNK_HEADER.pack(0, 0)  # length-0 frame: receiver stops here
_CHUNK_CHUNK = 4096  # base64 fallback staging chunk


# --- chunk framing -------------------------------------------------------------

def pad_block(data, block=BLOCK):
    """Right-pad the final block with 0xFF so it fills one flash block."""
    data = bytes(data)
    remainder = len(data) % block
    return data + b"\xff" * (block - remainder) if remainder else data


def block_chunks(data, block=BLOCK):
    """Split data into flash-sized blocks, padding the last one with 0xFF."""
    if not data:
        raise ValueError("cannot transfer empty data")
    for offset in range(0, len(data), block):
        yield pad_block(data[offset:offset + block], block)


def encode_chunk(data):
    """Frame one chunk with a little-endian length + crc32 header."""
    return _CHUNK_HEADER.pack(len(data), binascii.crc32(data) & 0xFFFFFFFF) + data


def chunk_crc(header, data):
    """Check a framed chunk header against its payload; True when valid."""
    if len(header) != _CHUNK_HEADER.size:
        return False
    length, crc = _CHUNK_HEADER.unpack(header)
    return length == len(data) and crc == (binascii.crc32(data) & 0xFFFFFFFF)


# --- robot-side receiver --------------------------------------------------------
# Pasted once through raw paste; it then reads length + crc32 framed chunks from
# sys.stdin.buffer, stores each 4096-byte block, and replies one byte
# (ACK 0x06 / NAK 0x15). A running sha256 lets the host verify the payload.

_RECEIVER_TEMPLATE = r'''
import sys, binascii, struct, hashlib
stdin = sys.stdin.buffer
stdout = sys.stdout
h = hashlib.sha256()
__INIT__
index = 0
while True:
    header = stdin.read(8)
    if len(header) < 8:
        break
    length, crc = struct.unpack("<II", header)
    if length == 0:
        break
    data = stdin.read(length)
    if len(data) < length or binascii.crc32(data) != crc:
        stdout.write("\x15")
        stdout.flush()
        continue
    __STORE__
    h.update(data)
    index += 1
    stdout.write("\x06")
    stdout.flush()
__FINISH__
print("ROBOTDONE " + h.hexdigest())
stdout.flush()
'''

_SLOT_RECEIVER = {
    "__INIT__": (
        "import esp32\n"
        "P = esp32.Partition\n"
        "target = P(P.RUNNING).get_next_update()"
    ),
    "__STORE__": "target.writeblocks(index, data)",
    "__FINISH__": "",
}


def receiver_program(*, slot=False, name=None):
    """Render the robot-side receiver for the OTA slot or a LittleFS file."""
    if slot:
        fields = _SLOT_RECEIVER
    else:
        if name is None:
            raise ValueError("file receivers need a remote name")
        fields = {
            "__INIT__": "f = open('/%s.tmp', 'wb')" % name,
            "__STORE__": "f.write(data)",
            "__FINISH__": "f.close()\nos.sync()",
        }
    program = _RECEIVER_TEMPLATE
    for placeholder, value in fields.items():
        program = program.replace(placeholder, value)
    compile(program, "usb-receiver", "exec")
    return program


# --- raw-paste sender ------------------------------------------------------------

def _read_until(read, marker, timeout_s):
    """Read until marker arrives; returns the bytes trailing it, or None."""
    deadline = time.monotonic() + timeout_s
    buffered = bytearray()
    while marker not in buffered:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        buffered.extend(read(64, min(remaining, timeout_s)))
    end = buffered.index(marker) + len(marker)
    return bytes(buffered[end:])


def enter_raw_paste(write, read, timeout_s=5.0):
    """Enter raw paste and return the device window size, or None if unsupported."""
    write(b"\x05A\x01")
    tail = _read_until(read, _RAW_PASTE_MARKER, timeout_s)
    if tail is None:
        return None
    window = tail[:2]
    if len(window) < 2:
        window += read(2 - len(window), timeout_s)
    if len(window) != 2:
        return None
    return struct.unpack("<H", window)[0]


def raw_paste_send(write, read, payload, window, timeout_s=5.0, pause=None):
    """Send payload in raw-paste window-size pieces honouring 0x01 backpressure.

    The caller must already be inside raw paste (enter_raw_paste). read(n,
    timeout_s) returns the bytes arrived so far (possibly empty on timeout).
    When the device signals a full buffer with 0x01 the sender pauses and
    drains before the next window. Returns everything the device echoed.
    """
    if not 1 <= window <= 0xFFFF:
        raise ValueError("invalid raw paste window")
    pause = pause if pause is not None else time.sleep
    output = bytearray()
    offset = 0
    while offset < len(payload):
        piece = payload[offset:offset + window]
        write(piece)
        offset += len(piece)
        while True:
            data = read(window, timeout_s)
            if not data:
                break
            output.extend(data)
            if b"\x01" in data:
                pause(0.02)
    write(b"\x04")  # end of paste
    return bytes(output)


def raw_paste(write, read, payload, timeout_s=5.0, pause=None):
    """Negotiate raw paste and send payload in one step."""
    window = enter_raw_paste(write, read, timeout_s)
    if window is None:
        raise ValueError("device does not support raw paste")
    return raw_paste_send(write, read, payload, window, timeout_s, pause)


def choose_transport(window):
    """Pick the transfer path: raw paste when negotiated, base64 otherwise."""
    return "raw-paste" if window else "base64"


def send_chunk(write, read, frame, timeout_s=10.0, max_retries=MAX_RETRIES):
    """Write one framed chunk and wait for its ACK byte; resend on NAK."""
    for attempt in range(max_retries + 1):
        write(frame)
        reply = read(1, timeout_s)
        if reply[:1] == bytes((ACK,)):
            return attempt + 1
        if reply[:1] == bytes((NAK,)):
            continue
        raise TimeoutError("chunk handshake: no ACK or NAK within %.1fs" % timeout_s)
    raise RuntimeError("chunk failed its crc32 check after %d retries" % max_retries)


# --- serial session plumbing (hardware) -----------------------------------------

def _port_reader(port):
    def read(size, timeout_s):
        port.timeout = min(timeout_s, 0.25)
        return port.read(size)
    return read


def _run_repl(port, code, timeout_s=60.0):
    """Run one raw-REPL statement batch; returns the stdout text."""
    deadline = time.monotonic() + timeout_s
    port.write(code.encode() + b"\x04")

    def read_until(marker):
        buffered = bytearray()
        while not buffered.endswith(marker):
            if time.monotonic() > deadline:
                raise TimeoutError("waiting for %r" % marker)
            port.timeout = 0.25
            buffered.extend(port.read(1))
        return bytes(buffered)

    if not read_until(b"OK")[-2:] == b"OK":
        raise RuntimeError("raw REPL did not accept code")
    out = read_until(b"\x04")[:-1]
    err = read_until(b"\x04")[:-1]
    read_until(b">")
    if err:
        raise RuntimeError(err.decode(errors="replace"))
    return out.decode(errors="replace")


def _enter_maintenance(port):
    """Link MAINTENANCE entry exactly as the reference installers do."""
    from openmbot import link
    from openmbot.link_client import LinkClient
    from openmbot.native_robot import _SerialLinkWire

    wire = _SerialLinkWire(port, 10.0)
    client = LinkClient(wire, timeout_s=10.0)
    client.open_usb_session(wait_for_startup=True)  # wake preamble + HELLO retries (light sleep)
    if client.request(link.MAINTENANCE):
        raise RuntimeError("unexpected maintenance payload")
    client.wait_for(b">>> ")


def _enter_raw_repl(port):
    port.write(b"\r\x01")
    port.timeout = 0.25
    deadline = time.monotonic() + 10.0
    buffered = bytearray()
    while _RAW_REPL_MARKER not in buffered:
        if time.monotonic() > deadline:
            raise TimeoutError("raw REPL entry timed out")
        buffered.extend(port.read(1))


def _negotiate_raw_paste(port):
    """Enter raw paste once; returns (window or None, reader)."""
    read = _port_reader(port)
    return enter_raw_paste(port.write, read), read


def _read_done(port):
    """Wait for the receiver's ROBOTDONE line; returns the reported digest."""
    deadline = time.monotonic() + 120.0
    buffered = bytearray()
    while b"ROBOTDONE " not in buffered:
        if time.monotonic() > deadline:
            raise TimeoutError("receiver never reported completion")
        port.timeout = 0.25
        buffered.extend(port.read(256))
    tail = bytes(buffered).split(b"ROBOTDONE ", 1)[1]
    return tail.split(b"\r", 1)[0].split(b"\n", 1)[0].decode(errors="replace").strip()


def _install_fast(port, image, digest, *, slot, window, read):
    """Paste the receiver in the negotiated window, stream blocks; digest match."""
    raw_paste_send(port.write, read, (receiver_program(slot=slot) + "\n").encode(), window)
    for block in block_chunks(image):
        send_chunk(port.write, read, encode_chunk(block))
    port.write(_END_OF_STREAM)
    return _read_done(port) == digest


def _install_base64(port, padded, digest):
    """Reference fallback: stage /update.bin via base64, verify, then flash it."""
    _run_repl(port, "import binascii, os\nf=open('/update.bin','wb')")
    for offset in range(0, len(padded), _CHUNK_CHUNK):
        payload = base64.b64encode(padded[offset:offset + _CHUNK_CHUNK]).decode()
        _run_repl(port, "f.write(binascii.a2b_base64(%r))" % payload)
    _run_repl(port, "f.close()\nos.sync()")
    program = (
        "import hashlib\n"
        "assert os.stat('/update.bin')[6]==%d\n" % len(padded) +
        "h=hashlib.sha256()\n"
        "with open('/update.bin','rb') as f:\n"
        "    while True:\n"
        "        chunk=f.read(4096)\n"
        "        if not chunk:\n"
        "            break\n"
        "        h.update(chunk)\n"
        "assert h.digest().hex()==%r\n" % digest +
        "P=esp32.Partition\n"
        "target=P(P.RUNNING).get_next_update()\n"
        "with open('/update.bin','rb') as f:\n"
        "    index=0\n"
        "    while True:\n"
        "        chunk=f.read(4096)\n"
        "        if not chunk:\n"
        "            break\n"
        "        target.writeblocks(index,chunk)\n"
        "        index+=1\n"
        "target.set_boot()\n"
        "print('ACTIVATE')\n"
        "os.sync()\n"
    )
    _run_repl(port, program)
    return True


def _raise_baud(port, run, rate):
    """Switch robot and host to rate; True when a short echo verifies."""
    try:
        run("import native_core; native_core.maint_baud(%d)" % rate, timeout_s=5.0)
    except (RuntimeError, TimeoutError):
        return False
    port.baudrate = rate
    try:
        out = run("print('BAUD_OK')", timeout_s=5.0)
    except (TimeoutError, RuntimeError):
        out = ""
    if "BAUD_OK" in out:
        return True
    # Something went wrong: bring robot and host back to the base baud.
    try:
        run("import native_core; native_core.maint_baud(%d)" % BASE_BAUD, timeout_s=5.0)
    except (RuntimeError, TimeoutError):
        pass
    port.baudrate = BASE_BAUD
    return False


def _restore_baud(port, run):
    try:
        run("import native_core; native_core.maint_baud(%d)" % BASE_BAUD, timeout_s=5.0)
    except (RuntimeError, TimeoutError):
        pass
    port.baudrate = BASE_BAUD


def _reset_and_wait(port):
    try:
        port.write("import machine\nmachine.reset()\x04")
    except OSError:
        pass
    time.sleep(0.3)
    port.close()


def _reconnect(device):
    from openmbot._usb import open_port
    for _ in range(20):
        try:
            return open_port(device, 10.0)
        except OSError:
            time.sleep(0.5)
    raise RuntimeError("could not reconnect to %s" % device)


def _confirm(port):
    """Re-enter maintenance after the reboot and confirm the new candidate."""
    _enter_maintenance(port)
    _enter_raw_repl(port)
    out = _run_repl(port,
        "import esp32\n"
        "P=esp32.Partition\n"
        "P.mark_app_valid_cancel_rollback()\n"
        "print('RUNNING ' + str(P(P.RUNNING).info()[4]))\n")
    line = [row for row in out.splitlines() if row.startswith("RUNNING ")]
    print(line[-1] if line else out.strip())


def _copy_files(port, files):
    read = _port_reader(port)
    for spec in files:  # one fresh raw-paste negotiation per file
        local, _, remote = spec.partition("=")
        if not local or not remote:
            raise SystemExit("--files entries must be local=/remote: " + spec)
        data = Path(local).read_bytes()
        raw_paste(port.write, read, (receiver_program(name=remote) + "\n").encode())
        for block in block_chunks(data):
            send_chunk(port.write, read, encode_chunk(block))
        port.write(_END_OF_STREAM)
        _read_done(port)
        _run_repl(port, "import os\nos.rename('/%s.tmp','/%s')\nos.sync()" % (remote, remote))
        print("copied %s -> /%s" % (local, remote))


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--device", required=True, help="USB serial port, e.g. /dev/ttyUSB0")
    parser.add_argument("--image", default="micropython.bin", help="firmware .bin to install")
    parser.add_argument("--files", nargs="*", default=[], metavar="LOCAL=/REMOTE",
                        help="LittleFS files to copy after the image")
    parser.add_argument("--baud", type=int, choices=BAUD_CHOICES,
                        help="raise UART0 to this baud during the transfer")
    parser.add_argument("--no-confirm", action="store_true",
                        help="skip mark_app_valid_cancel_rollback (next boot may roll back)")
    args = parser.parse_args(argv)

    try:
        import serial  # noqa: F401
    except ModuleNotFoundError:
        parser.exit(2, "USB support requires pySerial: python -m pip install '.[stock-usb]'\n")
    from openmbot._usb import open_port

    image = Path(args.image).read_bytes()
    padded = pad_block(image)
    digest = hashlib.sha256(padded).hexdigest()
    port = open_port(args.device, 10.0)
    total_start = time.monotonic()
    try:
        # Opening the port reset the board: this single session does everything.
        _enter_maintenance(port)
        _enter_raw_repl(port)

        def run(code, timeout_s=60.0):
            return _run_repl(port, code, timeout_s)

        raised = False
        if args.baud:
            raised = _raise_baud(port, run, args.baud)
            print("baud %d (%s)" % (args.baud if raised else BASE_BAUD,
                                    "raised" if raised else "raised, echo failed; kept 115200"))

        window, read = _negotiate_raw_paste(port)
        transport = choose_transport(window)
        print("transfer path: %s" % transport)
        start = time.monotonic()
        if transport == "raw-paste":
            activated = _install_fast(port, image, digest, slot=True, window=window, read=read)
        else:
            activated = _install_base64(port, padded, digest)
        elapsed = time.monotonic() - start
        if not activated:
            raise RuntimeError("robot digest mismatch; target NOT activated")
        if transport == "raw-paste":
            run("import esp32\nP=esp32.Partition\n"
                "target=P(P.RUNNING).get_next_update()\ntarget.set_boot()\n"
                "print('ACTIVATE')\nos.sync()")
        rate = len(image) / elapsed / 1024 if elapsed > 0 else 0.0
        print("image: %d bytes in %.1fs (%.1f KB/s)" % (len(image), elapsed, rate))

        if raised:
            _restore_baud(port, run)
        _reset_and_wait(port)

        port = _reconnect(args.device)
        if args.no_confirm:
            print("confirmation skipped (--no-confirm)")
        else:
            _confirm(port)

        if args.files:
            _enter_raw_repl(port)
            _copy_files(port, args.files)
            _reset_and_wait(port)
            port = None
    finally:
        if port is not None and port.is_open:
            port.close()
    print("total %.1fs" % (time.monotonic() - total_start))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())