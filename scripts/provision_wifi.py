"""Provision Wi-Fi credentials and the Link TCP key over USB maintenance (motion must be disarmed)."""

import argparse
import base64
import json
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from openmbot import link  # noqa: E402
from openmbot._usb import open_port  # noqa: E402
from openmbot.link_client import LinkClient  # noqa: E402
from openmbot.native_robot import _SerialLinkWire  # noqa: E402

CHUNK = 768


def load_key(path, generate):
    if generate:
        fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
        with os.fdopen(fd, "wb") as handle:
            handle.write(os.urandom(32))
    key = Path(path).read_bytes()
    if len(key) != 32:
        raise SystemExit("key file must hold exactly 32 bytes")
    return key


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", required=True)
    ap.add_argument("--ssid", required=True)
    ap.add_argument("--password-file", required=True)
    ap.add_argument("--key-file", required=True)
    ap.add_argument("--generate-key", action="store_true", help="create the key file (mode 0600) if absent")
    ap.add_argument("--startup", default=str(Path(__file__).resolve().parents[1] / "firmware/core/main_wifi.py"),
                    help="startup script installed as /main.py (empty string to skip)")
    args = ap.parse_args(argv)
    psk = Path(args.password_file).read_text().rstrip("\r\n")
    key = load_key(args.key_file, args.generate_key)
    wifi = json.dumps({"ssid": args.ssid, "psk": psk}).encode()

    port = open_port(args.device, 10.0)
    wire = _SerialLinkWire(port, 10.0)
    client = LinkClient(wire, timeout_s=10.0)
    client.open_usb_session(wait_for_startup=True)  # wake preamble + HELLO retries (light sleep)
    if client.request(link.MAINTENANCE):
        raise SystemExit("unexpected maintenance payload")
    client.wait_for(b">>> ")

    def read_until(marker, timeout=30.0):
        buf = bytearray()
        end = time.monotonic() + timeout
        while not buf.endswith(marker):
            if time.monotonic() > end:
                raise TimeoutError(f"waiting for {marker!r}")
            buf.extend(port.read(1))
        return bytes(buf)

    def run(code):
        port.write(code.encode() + b"\x04")
        if read_until(b"OK", 10.0)[-2:] != b"OK":
            raise RuntimeError("raw REPL did not accept code")
        out = read_until(b"\x04")[:-1]
        err = read_until(b"\x04")[:-1]
        read_until(b">", 5.0)
        if err:
            raise RuntimeError(err.decode(errors="replace"))
        return out

    port.write(b"\r\x01")
    read_until(b"raw REPL; CTRL-B to exit\r\n>")
    run("import os, binascii")
    files = [("/wifi.json", wifi), ("/link.key", key)]
    if args.startup:
        files.append(("/main.py", Path(args.startup).read_bytes()))
    for name, data in files:
        run("f=open(%r,'wb')" % name)
        for i in range(0, len(data), CHUNK):
            run("f.write(binascii.a2b_base64(%r))" % base64.b64encode(data[i:i + CHUNK]).decode())
        run("f.close()")
    run("os.sync()")
    port.write(b"import machine\nmachine.reset()\x04")
    time.sleep(0.3)
    port.close()
    print("provisioned " + ", ".join(n for n, _ in files) + "; robot reset")


if __name__ == "__main__":
    main()
