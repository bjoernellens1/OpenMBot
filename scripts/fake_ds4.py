#!/usr/bin/env python3
"""Emulate a DualShock 4-like Bluetooth Classic HID gamepad on this PC's BlueZ adapter (host test tool).

Purpose: exercise firmware/core/drivers/gamepad_bluedroid.c (pairing, bonding, reconnect, report
parsing, arm/drive/disarm) without a physical controller. It is a test double for the DS4 report
format, not a faithful DS4: the HID report descriptor is a small stand-in, and nothing here is
tested against the robot unless you point a robot's pairing window at it yourself. Never run it
against the robot without the usual supervision (it can arm and drive the robot: L1+R1 held for a second
arms, the sticks drive).

What it does
  * sets the adapter alias to "Wireless Controller", discoverable and pairable (D-Bus, no root) and
    registers a NoInputNoOutput pairing agent (just works) and an SDP record for a gamepad (HID, 0x1124);
  * listens on L2CAP PSM 17 (control) and 19 (interrupt) and, once the host connects both, streams
    input reports 0x11 (0x01 first with --start-simple, like a real DS4 before the host's first output
    report) at --rate Hz from a script (--pattern) or the keyboard (--keyboard);
  * answers GET_REPORT / SET_REPORT / SET_PROTOCOL on the control channel with a success handshake and
    logs output reports (lightbar colour, rumble, poll interval) the host sends;
  * --reconnect ADDR makes it connect out to a bonded host like a DS4 does on the PS button.

What needs privileges (cannot be done as a normal user; verified on this PC)
  1. L2CAP PSM 17 and 19 are privileged ports (< 4097) and BlueZ's own "input" plugin already holds them
     as a HID host: run `bluetoothd --noplugin=input` (stop bluetooth.service first, e.g. a drop-in with
     `ExecStart=/usr/libexec/bluetooth/bluetoothd --noplugin=input`) and run this script as root.
  2. The robot only pairs with peripherals of the gamepad class (CoD major 0x05, minor 0x08), which D-Bus
     cannot set: `sudo btmgmt class 5 8` (--set-class does this and restores `1 4` on exit).
Without them the script still runs --selftest (golden report/CRC check) and --dry-run (prints the report
stream), and `--check` states exactly which of the above is missing.

Requires: python3, `pip install dbus-fast` (only for BlueZ mode). Usage:
    scripts/fake_ds4.py --selftest
    scripts/fake_ds4.py --dry-run --pattern drive --seconds 8
    sudo scripts/fake_ds4.py --check
    sudo scripts/fake_ds4.py --pattern arm-drive --set-class          # robot: pair it with gamepad_pair(True)
"""
import argparse
import asyncio
import os
import select
import socket
import struct
import subprocess
import sys
import termios
import time
import tty
import zlib

DS4_NAME = "Wireless Controller"
PSM_CONTROL, PSM_INTERRUPT = 17, 19
HID_UUID = "00001124-0000-1000-8000-00805f9b34fb"
AGENT_PATH = "/org/openmbot/fake_ds4_agent"
PROFILE_PATH = "/org/openmbot/fake_ds4_profile"

# Minimal descriptor: report 0x11 with two header bytes, x y rx ry, then vendor padding. The real DS4
# descriptor is much longer; the robot ignores it (it parses report 0x11 itself).
HID_DESCRIPTOR = bytes.fromhex(
    "05010905a101" "8511"                                   # gamepad application, report id 0x11
    "0600ff0901150026ff007508950281" "02"                   # vendor: two header bytes
    "0501093009310932093595048102"                          # x y rx ry
    "0600ff09029568" "8102" "c0")                           # vendor padding

SDP_RECORD = f"""<?xml version="1.0" encoding="UTF-8" ?>
<record>
  <attribute id="0x0001"><sequence><uuid value="0x1124" /></sequence></attribute>
  <attribute id="0x0004"><sequence>
    <sequence><uuid value="0x0100" /><uint16 value="0x{PSM_CONTROL:04x}" /></sequence>
    <sequence><uuid value="0x0011" /></sequence></sequence></attribute>
  <attribute id="0x0005"><sequence><uuid value="0x1002" /></sequence></attribute>
  <attribute id="0x0006"><sequence><uint16 value="0x656e" /><uint16 value="0x006a" /><uint16 value="0x0100" /></sequence></attribute>
  <attribute id="0x0009"><sequence><sequence><uuid value="0x1124" /><uint16 value="0x0100" /></sequence></sequence></attribute>
  <attribute id="0x000d"><sequence><sequence>
    <sequence><uuid value="0x0100" /><uint16 value="0x{PSM_INTERRUPT:04x}" /></sequence>
    <sequence><uuid value="0x0011" /></sequence></sequence></sequence></attribute>
  <attribute id="0x0100"><text value="{DS4_NAME}" /></attribute>
  <attribute id="0x0101"><text value="Gamepad" /></attribute>
  <attribute id="0x0102"><text value="Sony Computer Entertainment" /></attribute>
  <attribute id="0x0200"><uint16 value="0x0100" /></attribute>
  <attribute id="0x0201"><uint16 value="0x0111" /></attribute>
  <attribute id="0x0202"><uint8 value="0x08" /></attribute>
  <attribute id="0x0203"><uint8 value="0x00" /></attribute>
  <attribute id="0x0204"><boolean value="true" /></attribute>
  <attribute id="0x0205"><boolean value="true" /></attribute>
  <attribute id="0x0206"><sequence><sequence><uint8 value="0x22" /><text encoding="hex" value="{HID_DESCRIPTOR.hex()}" /></sequence></sequence></attribute>
  <attribute id="0x0207"><sequence><sequence><uint16 value="0x0409" /><uint16 value="0x0100" /></sequence></sequence></attribute>
  <attribute id="0x020b"><uint16 value="0x0100" /></attribute>
  <attribute id="0x020c"><uint16 value="0x0c80" /></attribute>
  <attribute id="0x020d"><boolean value="false" /></attribute>
  <attribute id="0x020e"><boolean value="true" /></attribute>
</record>"""


# --- report codec (independent of firmware/core/drivers/ds4_report.h) ---------------------------------

class Pad:
    """Controller state in DS4 raw units: sticks and triggers 0..255 (128 centred), hat 8 = neutral."""

    def __init__(self):
        self.lx = self.ly = self.rx = self.ry = 128
        self.l2 = self.r2 = 0
        self.hat = 8
        self.cross = self.circle = self.square = self.triangle = False
        self.l1 = self.r1 = self.l3 = self.r3 = self.share = self.options = self.ps = self.touchpad = False
        self.counter = 0


def build_input_report(pad, full=True, header=True):
    """Input report 0x11 (79 bytes with the 0xA1 header, CRC32 over header + 74 bytes) or 0x01 (11 bytes)."""
    face = (pad.hat & 0x0F) | (0x10 if pad.square else 0) | (0x20 if pad.cross else 0) | \
        (0x40 if pad.circle else 0) | (0x80 if pad.triangle else 0)
    shoulder = (0x01 if pad.l1 else 0) | (0x02 if pad.r1 else 0) | (0x04 if pad.l2 > 0 else 0) | \
        (0x08 if pad.r2 > 0 else 0) | (0x10 if pad.share else 0) | (0x20 if pad.options else 0) | \
        (0x40 if pad.l3 else 0) | (0x80 if pad.r3 else 0)
    system = (0x01 if pad.ps else 0) | (0x02 if pad.touchpad else 0) | ((pad.counter & 0x3F) << 2)
    common = bytes([pad.lx, pad.ly, pad.rx, pad.ry, face, shoulder, system, pad.l2, pad.r2])
    if not full:
        return (b"\xa1" if header else b"") + bytes([0x01]) + common
    body = bytes([0x11, 0xC0, 0x00]) + common
    body += bytes(74 - len(body))
    crc = zlib.crc32(b"\xa1" + body)
    return (b"\xa1" if header else b"") + body + struct.pack("<I", crc)


def describe_output(data):
    """Human summary of an output report 0x11 the host sent (data without the 0xA2 header)."""
    if len(data) < 11 or data[0] != 0x11:
        return f"output {data[:8].hex()}"
    ok = struct.unpack("<I", data[-4:])[0] == zlib.crc32(b"\xa2" + data[:-4]) if len(data) == 78 else None
    return f"output 0x11 poll={data[1] & 0x3F}ms rumble={data[6]},{data[7]} lightbar={data[8]},{data[9]},{data[10]} crc={'ok' if ok else ok}"


# --- scripted patterns -----------------------------------------------------------------------------

def pattern_step(name, t, pad):
    """Mutates `pad` for time t seconds; returns False when the pattern is over."""
    pad.counter += 1
    if name == "idle":
        return True
    if name == "arm-drive":
        pad.l1 = pad.r1 = 1.0 <= t < 2.4          # arm hold (needs a full second with centred sticks)
        pad.ly = 20 if 3.0 <= t < 5.0 else 128    # left stick forward (up is a low value)
        pad.rx = 100 if 5.5 <= t < 6.5 else 128   # right stick left: turn left
        pad.circle = 7.0 <= t < 7.3               # circle disarms
        return t < 8.0
    if name == "drive":
        pad.ly = 20 if 1.0 <= t < 3.0 else 128
        return t < 4.0
    if name == "sweep":
        import math
        pad.lx, pad.ly = (int(128 + 127 * math.sin(t)), int(128 + 127 * math.cos(t)))
        return True
    raise SystemExit(f"unknown pattern {name}")


class Keyboard:
    """w/s a/d: left stick, i/k j/l: right stick, q e: L1 R1, o: circle, p: PS, space: centre, x: quit."""

    def __init__(self):
        self.old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

    def close(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old)

    def step(self, pad):
        pad.circle = pad.ps = False
        while select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1)
            if key == "x":
                return False
            if key == " ":
                pad.lx = pad.ly = pad.rx = pad.ry = 128
                pad.l1 = pad.r1 = False
            pad.ly = {"w": 0, "s": 255}.get(key, pad.ly)
            pad.lx = {"a": 0, "d": 255}.get(key, pad.lx)
            pad.ry = {"i": 0, "k": 255}.get(key, pad.ry)
            pad.rx = {"j": 0, "l": 255}.get(key, pad.rx)
            if key == "q":
                pad.l1 = not pad.l1
            if key == "e":
                pad.r1 = not pad.r1
            if key == "o":
                pad.circle = True
            if key == "p":
                pad.ps = True
        pad.counter += 1
        return True


# --- BlueZ plumbing --------------------------------------------------------------------------------

def check_environment():
    """Prints what is missing for BlueZ mode and returns the list of problems."""
    problems = []
    if os.geteuid() != 0:
        problems.append("not root: binding L2CAP PSM 17/19 needs root")
    if not hasattr(socket, "AF_BLUETOOTH"):
        problems.append("this Python has no Bluetooth sockets (use the system /usr/bin/python3)")
        for problem in problems:
            print("MISSING:", problem)
        return problems
    try:
        import dbus_fast  # noqa: F401
    except ImportError:
        problems.append("python module dbus-fast missing (pip install dbus-fast)")
    ps = subprocess.run(["pgrep", "-a", "bluetoothd"], capture_output=True, text=True).stdout
    if not ps:
        problems.append("bluetoothd is not running")
    elif "--noplugin=input" not in ps and "-P input" not in ps and "--noplugin input" not in ps:
        problems.append("bluetoothd's input plugin holds PSM 17/19: start it with --noplugin=input")
    try:
        sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
        try:
            sock.bind(("00:00:00:00:00:00", PSM_CONTROL))
        except OSError as error:
            problems.append(f"cannot bind PSM {PSM_CONTROL}: {error}")
        sock.close()
    except OSError as error:
        problems.append(f"no L2CAP sockets: {error}")
    for problem in problems:
        print("MISSING:", problem)
    if not problems:
        print("environment ok")
    return problems


async def setup_bluez(args):
    from dbus_fast import BusType, Variant
    from dbus_fast.aio import MessageBus
    from dbus_fast.service import ServiceInterface, method

    class Agent(ServiceInterface):
        def __init__(self):
            super().__init__("org.bluez.Agent1")

        @method()
        def Release(self):
            pass

        @method()
        def RequestAuthorization(self, device: "o"):  # noqa: F821
            print("agent: authorize", device)

        @method()
        def AuthorizeService(self, device: "o", uuid: "s"):  # noqa: F821
            print("agent: service", uuid)

        @method()
        def RequestConfirmation(self, device: "o", passkey: "u"):  # noqa: F821
            print("agent: confirm (just works)", device)

        @method()
        def RequestPinCode(self, device: "o") -> "s":  # noqa: F821
            return "0000"

        @method()
        def Cancel(self):
            pass

    class Profile(ServiceInterface):
        def __init__(self):
            super().__init__("org.bluez.Profile1")

        @method()
        def Release(self):
            pass

        @method()
        def NewConnection(self, device: "o", fd: "h", fd_properties: "a{sv}"):  # noqa: F821
            os.close(fd)  # the L2CAP channels are accepted on our own sockets

        @method()
        def RequestDisconnection(self, device: "o"):  # noqa: F821
            pass

    bus = await MessageBus(bus_type=BusType.SYSTEM).connect()
    introspection = await bus.introspect("org.bluez", "/org/bluez/hci0")
    adapter_obj = bus.get_proxy_object("org.bluez", "/org/bluez/hci0", introspection)
    adapter = adapter_obj.get_interface("org.bluez.Adapter1")
    props = adapter_obj.get_interface("org.freedesktop.DBus.Properties")
    saved = {k: (await props.call_get("org.bluez.Adapter1", k)).value for k in ("Alias", "Discoverable", "Pairable")}
    bus.export(AGENT_PATH, Agent())
    bus.export(PROFILE_PATH, Profile())
    mgr_i = await bus.introspect("org.bluez", "/org/bluez")
    mgr_o = bus.get_proxy_object("org.bluez", "/org/bluez", mgr_i)
    agents = mgr_o.get_interface("org.bluez.AgentManager1")
    await agents.call_register_agent(AGENT_PATH, "NoInputNoOutput")
    await agents.call_request_default_agent(AGENT_PATH)
    profiles = mgr_o.get_interface("org.bluez.ProfileManager1")
    try:
        await register_profile(profiles)
    except Exception as error:  # DBusError: UUID already registered while bluetoothd's input plugin runs
        raise SystemExit(f"RegisterProfile failed ({error}): start bluetoothd with --noplugin=input") from error
    await props.call_set("org.bluez.Adapter1", "Alias", Variant("s", DS4_NAME))
    await props.call_set("org.bluez.Adapter1", "Pairable", Variant("b", True))
    await props.call_set("org.bluez.Adapter1", "Discoverable", Variant("b", True))
    address = (await props.call_get("org.bluez.Adapter1", "Address")).value
    print(f"adapter {address} is now '{DS4_NAME}', discoverable; pair it from the robot (gamepad_pair(True))")

    async def restore():
        await props.call_set("org.bluez.Adapter1", "Discoverable", Variant("b", saved["Discoverable"]))
        await props.call_set("org.bluez.Adapter1", "Pairable", Variant("b", saved["Pairable"]))
        await props.call_set("org.bluez.Adapter1", "Alias", Variant("s", saved["Alias"]))
        await profiles.call_unregister_profile(PROFILE_PATH)
        await agents.call_unregister_agent(AGENT_PATH)
        bus.disconnect()
    return address, restore


async def register_profile(profiles):
    from dbus_fast import Variant
    await profiles.call_register_profile(PROFILE_PATH, HID_UUID, {
        "Name": Variant("s", DS4_NAME), "Role": Variant("s", "server"),
        "RequireAuthentication": Variant("b", False), "RequireAuthorization": Variant("b", False),
        "AutoConnect": Variant("b", False), "ServiceRecord": Variant("s", SDP_RECORD)})


def listen_l2cap(psm):
    sock = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("00:00:00:00:00:00", psm))
    sock.listen(1)
    sock.setblocking(False)
    return sock


def handle_control(ctrl, state):
    """Answer one control channel message. Returns False when the host closed the channel."""
    try:
        data = ctrl.recv(1024)
    except BlockingIOError:
        return True
    if not data:
        return False
    kind = data[0] & 0xF0
    if kind == 0x40:     # GET_REPORT
        report_id = data[1] if len(data) > 1 else 0
        if report_id in (0x02, 0x05):
            state["full"] = True
        ctrl.send(bytes([0xA3, report_id]) + bytes(36))       # DATA|FEATURE: zero calibration block
        print(f"control: GET_REPORT 0x{report_id:02x} -> full reports")
    elif kind in (0x50, 0x60, 0x70, 0x80, 0x90):   # SET_REPORT, GET/SET_PROTOCOL, GET/SET_IDLE
        ctrl.send(bytes([0x00]))                                # handshake successful
    elif kind == 0x10:   # HID_CONTROL (virtual cable unplug etc.)
        print("control: HID_CONTROL", hex(data[0]))
    return True


async def serve(args, pad):
    ctrl_srv, intr_srv = listen_l2cap(PSM_CONTROL), listen_l2cap(PSM_INTERRUPT)
    loop = asyncio.get_running_loop()
    keyboard = Keyboard() if args.keyboard else None
    try:
        while True:
            print("waiting for the host to connect on PSM 17/19 ...")
            if args.reconnect:
                ctrl, intr = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP), \
                    socket.socket(socket.AF_BLUETOOTH, socket.SOCK_SEQPACKET, socket.BTPROTO_L2CAP)
                ctrl.connect((args.reconnect, PSM_CONTROL))
                intr.connect((args.reconnect, PSM_INTERRUPT))
            else:
                ctrl, _ = await loop.sock_accept(ctrl_srv)
                intr, peer = await loop.sock_accept(intr_srv)
                print("host connected:", peer[0])
            ctrl.setblocking(False)
            intr.setblocking(False)
            state = {"full": not args.start_simple}
            start = time.monotonic()
            period = 1.0 / args.rate
            alive = True
            while alive:
                t = time.monotonic() - start
                if keyboard:
                    alive = keyboard.step(pad)
                else:
                    alive = pattern_step(args.pattern, t, pad)
                    if args.seconds and t > args.seconds:
                        alive = False
                try:
                    intr.send(build_input_report(pad, state["full"]))
                    try:
                        out = intr.recv(1024)
                        if out and out[0] == 0xA2:
                            state["full"] = True
                            print("interrupt:", describe_output(out[1:]))
                    except BlockingIOError:
                        pass
                    if not handle_control(ctrl, state):
                        break
                except OSError as error:
                    print("link closed:", error)
                    break
                await asyncio.sleep(period)
            for sock in (ctrl, intr):
                sock.close()
            if not alive or args.once:
                break
    finally:
        if keyboard:
            keyboard.close()
        ctrl_srv.close()
        intr_srv.close()


def selftest():
    pad = Pad()
    pad.lx, pad.ly, pad.l1, pad.cross, pad.hat, pad.r2 = 0, 255, True, True, 2, 200
    report = build_input_report(pad)
    assert len(report) == 79 and report[:4] == bytes([0xA1, 0x11, 0xC0, 0x00])
    assert report[4:6] == bytes([0, 255]) and report[8] == 0x22 and report[9] == 0x09 and report[12] == 200
    assert struct.unpack("<I", report[-4:])[0] == zlib.crc32(report[:-4])
    simple = build_input_report(pad, full=False)
    assert len(simple) == 11 and simple[:2] == bytes([0xA1, 0x01])
    out = bytes([0x11, 0xCA, 0, 7, 0, 0, 0, 0, 255, 120, 0]) + bytes(63)
    out += struct.pack("<I", zlib.crc32(b"\xa2" + out))
    assert "lightbar=255,120,0 crc=ok" in describe_output(out) and "poll=10ms" in describe_output(out)
    import xml.dom.minidom
    xml.dom.minidom.parseString(SDP_RECORD)
    print("selftest ok")


async def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--selftest", action="store_true", help="check the report codec and SDP XML, no Bluetooth")
    parser.add_argument("--check", action="store_true", help="state what is missing for BlueZ mode")
    parser.add_argument("--dry-run", action="store_true", help="print the report stream, no Bluetooth")
    parser.add_argument("--pattern", default="arm-drive", choices=["idle", "arm-drive", "drive", "sweep"])
    parser.add_argument("--keyboard", action="store_true", help="w/s a/d, i/k j/l, q e, o, p, space, x")
    parser.add_argument("--rate", type=float, default=100.0, help="input report rate in Hz (DS4 default 250, robot sets 10 ms)")
    parser.add_argument("--seconds", type=float, default=0.0, help="stop the pattern after this long")
    parser.add_argument("--start-simple", action="store_true", help="send report 0x01 until the host switches modes")
    parser.add_argument("--reconnect", metavar="ADDR", help="connect out to a bonded host instead of waiting")
    parser.add_argument("--once", action="store_true", help="exit after the first connection")
    parser.add_argument("--set-class", action="store_true", help="btmgmt class 5 8 (root), restored on exit")
    args = parser.parse_args()
    if args.selftest:
        return selftest()
    if args.check:
        return sys.exit(1 if check_environment() else 0)
    pad = Pad()
    if args.dry_run:
        start = time.monotonic()
        while True:
            t = time.monotonic() - start
            if not pattern_step(args.pattern, t, pad) or (args.seconds and t > args.seconds):
                break
            if pad.counter % max(1, int(args.rate // 10)) == 0:
                print(f"{t:5.2f}s {build_input_report(pad, True)[:14].hex()} ...")
            await asyncio.sleep(1.0 / args.rate)
        return
    if check_environment():
        raise SystemExit("fix the problems above (see the module docstring), or use --dry-run")
    if args.set_class:
        subprocess.run(["btmgmt", "class", "5", "8"], check=True)
    restore = None
    try:
        _, restore = await setup_bluez(args)
        await serve(args, pad)
    finally:
        if restore:
            await restore()
        if args.set_class:
            subprocess.run(["btmgmt", "class", "1", "4"], check=False)


if __name__ == "__main__":
    asyncio.run(main())
