#!/usr/bin/env python3
"""Record one labelled, synchronized multi-sensor session to a single `.omsession` file (docs/FUSION.md).

    # observe only: all MAVLink streams + your markers, robot driven by hand or by another tool
    python scripts/record_session.py --host 192.168.1.50 --out bench1.omsession --label bench --seconds 60

    # scripted protocol, you move the robot yourself and confirm each step (no motion commands sent)
    python scripts/record_session.py --host ... --out s.omsession --protocol stand

    # scripted protocol with commanded motion (raised wheels or floor); needs --drive and a typed confirmation
    python scripts/record_session.py --host ... --out s.omsession --protocol stand --drive

While recording, type a label and press Enter at any time (`bump`, `wall_push`, `hand_stall`, ...): it is
stored with the host time and mapped to the device clock when the file is loaded. Stored: every MAVLink
datagram (SCALED_IMU, ATTITUDE, ODOMETRY, WHEEL_DISTANCE, DISTANCE_SENSOR, OPENMBOT_STATE/POWER/HW,
TIMESYNC, ...) with its host receipt time, the TIMESYNC clock fit once per second, the commanded motion, the
labels and the protocol segments, and the microphone when an audio source is chosen:

    --audio none   (default) no microphone
    --audio wifi   mic stream on the audio port 7449 (needs the firmware hook of docs/FUSION.md; stamped)
    --audio usb    audio-only capture over the USB REPL in chunks (no Wi-Fi session, robot resets afterwards)

The robot keeps one Link client: do not run the dashboard or teleop at the same time (it would take over
the telemetry stream). Motion goes through the signed MAVLink path with the normal arm/lease rules.
"""
from __future__ import annotations

import argparse
import queue
import re
import struct
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from openmbot.session_recording import SessionWriter  # noqa: E402

# ---------------------------------------------------------------- scripted protocols
# (name, v m/s, w rad/s ccw, seconds, operator instruction shown before the segment or "")
IDLE = "idle"


def _ramp(prefix, speeds, seconds):
    return [(f"{prefix}_{int(round(s * 100)):02d}", s, 0.0, seconds, "") for s in speeds]


PROTOCOLS = {
    # Robot on a stand with both wheels free: no ground, no obstacles. Speed to pitch map, direction, spin.
    "stand": (
        [(IDLE + "_baseline", 0, 0, 8, "Wheels in the air, quiet room. Do not touch the robot.")]
        + _ramp("stand_ramp", [0.05, 0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5], 2.5)
        + [(IDLE + "_a", 0, 0, 3, ""),
           ("stand_fwd_slow", 0.1, 0, 6, ""), ("stand_fwd_mid", 0.2, 0, 6, ""), ("stand_fwd_fast", 0.4, 0, 6, ""),
           (IDLE + "_b", 0, 0, 3, ""),
           ("stand_rev", -0.2, 0, 6, ""), (IDLE + "_c", 0, 0, 3, ""),
           ("stand_spin_ccw", 0, 1.5, 6, ""), ("stand_spin_cw", 0, -1.5, 6, ""), (IDLE + "_d", 0, 0, 3, ""),
           ("stand_hand_load", 0.2, 0, 8, "On cue squeeze ONE wheel gently with a gloved hand for about 2 s; type 'hand_stall' when you do."),
           (IDLE + "_e", 0, 0, 10, "Tap the chassis 5 times with a fingertip, about 1.5 s apart; type 'bump' at each tap."),
           ]),
    # Floor, clear area at least 2 m ahead; a wall (or box) for the push, a dark tape line for the crossing.
    "floor": (
        [(IDLE + "_baseline", 0, 0, 8, "Robot on the floor, 2 m of free floor ahead. Do not touch the robot.")]
        + [("floor_fwd_slow", 0.1, 0, 4, ""), ("floor_fwd_mid", 0.2, 0, 4, ""), ("floor_fwd_fast", 0.3, 0, 4, ""),
           (IDLE + "_a", 0, 0, 3, ""), ("floor_rev", -0.15, 0, 4, ""), (IDLE + "_b", 0, 0, 3, ""),
           ("floor_spin_ccw", 0, 1.0, 5, ""), ("floor_spin_cw", 0, -1.0, 5, ""), (IDLE + "_c", 0, 0, 3, ""),
           ("floor_line", 0.2, 0, 5, "Put the tape line across the path about 0.5 m ahead, perpendicular to the robot."),
           (IDLE + "_d", 0, 0, 3, ""),
           ("floor_wall_push", 0.15, 0, 6, "Place the robot 0.3 m from a wall, facing it. Stay near the power switch."),
           (IDLE + "_e", 0, 0, 3, ""),
           ("floor_bump", 0.2, 0, 4, "Put a light box 0.4 m ahead. Type 'bump' when the robot touches it."),
           (IDLE + "_f", 0, 0, 3, ""),
           ("floor_surface", 0.2, 0, 6, "Drive across a floor change (tile to carpet or mat) about 0.5 m ahead; type 'surface' at the boundary."),
           (IDLE + "_g", 0, 0, 5, "")]),
}

MOTION_LIMITS = {"v": 0.5, "w": 2.0}   # script-level cap, tighter than the firmware bounds


def protocol_duration(name):
    return sum(s[3] for s in PROTOCOLS[name])


# ---------------------------------------------------------------- microphone sources

# Proposed firmware hook (docs/FUSION.md "Microphone path"): on the audio stream port a client sends
# MIC_START and the robot pushes timestamped PCM records until MIC_STOP or disconnect. Not in the firmware yet.
OP_MIC_START, OP_MIC_STOP = 0x06, 0x07
REC_MIC = 0x10     # server -> client record: status byte 0x10 | t_us u64 | first sample index u32 | s16le PCM
_MIC_HEAD = struct.Struct("<QI")


def parse_mic_record(extra):
    """Body of a REC_MIC record (after the 0x10 byte) -> (device_us of the first sample, sample index, pcm)."""
    if len(extra) < _MIC_HEAD.size + 2 or (len(extra) - _MIC_HEAD.size) % 2:
        raise ValueError("malformed mic record")
    t_us, index = _MIC_HEAD.unpack_from(extra)
    return t_us, index, bytes(extra[_MIC_HEAD.size:])


def mic_stream_loop(stream, writer, stop, clock=time.monotonic):
    """Receive mic records from `stream` (a speech.SpeechStream-like object) into the session until `stop`."""
    stream.call(struct.pack("<BH", OP_MIC_START, 16000))
    try:
        while not stop.is_set():
            status, extra = stream.recv()
            if status != REC_MIC:
                continue
            t_us, index, pcm = parse_mic_record(extra)
            writer.add_audio(pcm, device_us=t_us, host_s=clock(), first_index=index)
    finally:
        try:
            stream.send(bytes((OP_MIC_STOP,)))
        except OSError:
            pass


def usb_audio_snippet(seconds, chunk_s=10):
    """MicroPython for the USB REPL: capture `seconds` of microphone audio, print stamped hex chunks.

    Device time is `time.ticks_us()` (30-bit, wraps every 17.9 min; the host unwraps with the END line).
    Chunks of `chunk_s` are kept in RAM and printed after capture so the REPL output does not disturb timing.
    """
    return (
        "import native_core as c, time\n"
        "c.mic_level()\n"
        "c.mic_read(100000, True)\n"
        "chunks = []\n"
        "end = time.ticks_add(time.ticks_ms(), %d)\n"
        "n = 0\n"
        "while time.ticks_diff(end, time.ticks_ms()) > 0:\n"
        "    t = time.ticks_us()\n"
        "    b = c.mic_read(%d)\n"
        "    if b:\n"
        "        chunks.append((t, n, b))\n"
        "        n += len(b) // 2\n"
        "    else:\n"
        "        time.sleep_ms(5)\n"
        "print('OMAUDIO', n, c.audio_status()['mic_overruns'], time.ticks_us())\n"
        "for t, i, b in chunks:\n"
        "    print('C', t, i, b.hex())\n"
    ) % (int(seconds * 1000), int(chunk_s * 16000 / 4))


_USB_LINE = re.compile(r"^C (\d+) (\d+) ([0-9a-f]*)$")


def parse_usb_audio(output, writer, clock=time.monotonic):
    """Feed the snippet output into the session. Each chunk's device stamp is the time just BEFORE the
    read that returned it, so it is an upper bound on the first sample's age (about one read latency)."""
    samples = 0
    for line in output.splitlines():
        m = _USB_LINE.match(line.strip())
        if m:
            pcm = bytes.fromhex(m.group(3))
            writer.add_audio(pcm, device_us=int(m.group(1)), host_s=clock(), first_index=int(m.group(2)))
            samples += len(pcm) // 2
    return samples


# ---------------------------------------------------------------- recorder

class Recorder:
    """Ties a robot session (MavlinkRobot or a fake with the same surface) to a SessionWriter."""

    def __init__(self, robot, writer, clock=time.monotonic, sleep=time.sleep):
        self.robot, self.writer, self.clock, self.sleep = robot, writer, clock, sleep
        self._stop = threading.Event()
        self._threads = []
        self.motion_sent = False

    def start(self):
        self.robot.on_datagram = lambda data, now: self.writer.add_mavlink(data, now)
        t = threading.Thread(target=self._clock_loop, name="session-clock", daemon=True)
        t.start()
        self._threads.append(t)

    def _clock_loop(self):
        while not self._stop.is_set():
            self.log_clock()
            self._stop.wait(1.0)

    def log_clock(self):
        sync = getattr(self.robot, "clock_sync", None)
        if sync is not None and sync.ready:
            now = self.clock()
            self.writer.add_event("clock", now, offset_s=sync.offset_at(now), drift=sync.drift_ppm * 1e-6, ref_s=now,
                                  residual_s=sync.residual_s)

    def label(self, text):
        self.writer.add_event("label", self.clock(), text=text)

    def stop(self):
        self._stop.set()
        for t in self._threads:
            t.join(2.0)
        self.log_clock()
        self.robot.on_datagram = None

    # -- protocol
    def run_protocol(self, name, *, drive=False, prompt=lambda text: None, step=False):
        """Run the segments of a protocol. With drive=False nothing is commanded; the operator moves the robot."""
        armed = False
        try:
            for seg, v, w, seconds, text in PROTOCOLS[name]:
                if abs(v) > MOTION_LIMITS["v"] or abs(w) > MOTION_LIMITS["w"]:
                    raise ValueError(f"segment {seg} exceeds the script motion limits")
                if text:
                    prompt(text)
                if step:
                    prompt(f"Press Enter to start '{seg}' ({seconds:g} s)")
                self.writer.add_event("segment", self.clock(), name=seg, phase="start", v=v, w=w, seconds=seconds)
                end = self.clock() + seconds
                moving = drive and (v != 0 or w != 0)
                if moving and not armed:
                    self.robot.arm()
                    armed = True
                while self.clock() < end:
                    if moving:
                        try:
                            self.robot.command_velocity(v, w, 0.4)
                        except RuntimeError as error:
                            # The firmware disarmed (stall, stop reason, refusal): keep recording, re-arm at the next segment.
                            self.writer.add_event("note", self.clock(), text=f"motion ended: {error}", segment=seg)
                            moving = armed = False
                        else:
                            self.writer.add_event("command", self.clock(), v=v, w=w)
                            self.motion_sent = True
                    self.sleep(0.2)
                if moving:
                    self.writer.add_event("command", self.clock(), v=0.0, w=0.0)
                self.writer.add_event("segment", self.clock(), name=seg, phase="end")
        finally:
            if armed:
                self.robot.stop()
                self.writer.add_event("command", self.clock(), v=0.0, w=0.0)


class Console:
    """Single stdin reader: a line is a label, except while a prompt waits for Enter."""

    def __init__(self, recorder, interactive=True):
        self.recorder, self.interactive = recorder, interactive
        self._waiting = threading.Event()
        self._lines = queue.Queue()
        if interactive:
            threading.Thread(target=self._read, name="console", daemon=True).start()

    def _read(self):
        for line in sys.stdin:
            text = line.strip()
            if self._waiting.is_set():
                self._lines.put(text)
            elif text:
                self.recorder.label(text)
                print(f"  label '{text}' at {self.recorder.clock():.2f} s")

    def wait(self, text):
        print("*", text)
        if not self.interactive:
            return
        self._waiting.set()
        try:
            self._lines.get()
        finally:
            self._waiting.clear()


def confirm_drive(protocol, input_fn=input, out=print):
    out(f"\nThe robot will be driven by the '{protocol}' protocol ({protocol_duration(protocol):.0f} s).")
    out("Wheels raised or clear floor, someone at the power switch. Motion stops on Ctrl-C.")
    return input_fn("Type DRIVE to start: ").strip() == "DRIVE"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", help="robot address (MAVLink over Wi-Fi)")
    ap.add_argument("--key", default=None, help="Link key file (default ~/.config/openmbot/link.key)")
    ap.add_argument("--out", required=True, help="output .omsession file")
    ap.add_argument("--label", default="session", help="session label stored in the file header")
    ap.add_argument("--seconds", type=float, default=None, help="record this long (default: until Enter on an empty line / protocol end)")
    ap.add_argument("--protocol", choices=sorted(PROTOCOLS), help="scripted segments")
    ap.add_argument("--drive", action="store_true", help="let the protocol command motion (asks for confirmation)")
    ap.add_argument("--yes", action="store_true", help="skip the interactive DRIVE confirmation")
    ap.add_argument("--step", action="store_true", help="wait for Enter before every protocol segment")
    ap.add_argument("--audio", choices=("none", "wifi", "usb"), default="none")
    ap.add_argument("--device", default="/dev/ttyUSB0", help="USB serial port for --audio usb")
    ap.add_argument("--audio-seconds", type=float, default=20.0, help="--audio usb capture length (at most 50 s per chunk)")
    ap.add_argument("--no-stdin", action="store_true", help="do not read labels from stdin")
    args = ap.parse_args(argv)
    if args.drive and not args.protocol:
        ap.error("--drive needs --protocol")
    if args.audio == "usb":
        return _usb_audio_main(args)
    if not args.host:
        ap.error("--host is required (except --audio usb)")
    if args.drive and not args.yes and not confirm_drive(args.protocol):
        print("not confirmed, nothing recorded")
        return 2

    from openmbot.mavlink_robot import MavlinkRobot
    robot = MavlinkRobot.connect(args.host, args.key)
    meta = {"label": args.label, "host": args.host, "protocol": args.protocol, "drive": bool(args.drive),
            "audio": args.audio, "audio_rate": 16000}
    stop_labels = threading.Event()
    with SessionWriter(args.out, meta) as writer:
        rec = Recorder(robot, writer)
        stream = mic_thread = None
        try:
            robot.sync_clock()
            rec.start()
            if args.audio == "wifi":
                from openmbot import mavlink_robot, speech
                stream = speech.SpeechStream.connect(args.host, mavlink_robot.load_link_key(args.key))
                mic_thread = threading.Thread(target=mic_stream_loop, args=(stream, writer, stop_labels), daemon=True)
                mic_thread.start()
            console = Console(rec, interactive=not args.no_stdin)
            print(f"recording to {args.out}; type a label + Enter to mark events")
            if args.protocol:
                rec.run_protocol(args.protocol, drive=args.drive, prompt=lambda t: console.wait(t + "  [Enter when ready]"),
                                 step=args.step)
            elif args.seconds:
                time.sleep(args.seconds)
            else:
                console.wait("Press Enter to stop")
        except KeyboardInterrupt:
            print("interrupted")
        finally:
            stop_labels.set()
            rec.stop()
            if stream is not None:
                stream.close()
            try:
                robot.stop()
            except Exception:
                pass
            robot.close()
        print("done:", writer.counts)
    return 0


def _usb_audio_main(args):
    from robot_repl import run
    seconds = min(args.audio_seconds, 50.0)   # the maintenance timer cuts at 60 s without output
    out, err = run(args.device, usb_audio_snippet(seconds), timeout=seconds + 90)
    if err:
        sys.stderr.write(err)
        return 1
    meta = {"label": args.label, "audio": "usb", "audio_rate": 16000, "device_clock": "ticks_us_mod_2^30"}
    with SessionWriter(args.out, meta) as writer:
        n = parse_usb_audio(out, writer)
    print(f"{n} samples written to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
