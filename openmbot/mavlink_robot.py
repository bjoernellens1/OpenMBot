"""MAVLink 2 robot client with the public API of NativeRobot (docs/MAVLINK.md, stage M3).

One UDP socket, one reader thread and one sender thread. Commands (arm, setpoints, reboot) are signed with
a key derived from the Link key; telemetry is read unsigned. Acknowledgements of authenticated requests are
signed by the robot and an accepted ack is only trusted when its signature verified.
"""

import hashlib
import socket
import threading
import time
from collections.abc import Callable
from math import isfinite
from time import monotonic

from pymavlink.dialects.v20 import common as mavlink

from . import contact_wire, power_state, slam_wire
from .clock_sync import ClockSync
from .sensors import SensorSample

DEFAULT_KEY_PATH = "~/.config/openmbot/link.key"
DEFAULT_PORT = 14550
ROBOT_SYSTEM, ROBOT_COMPONENT = 1, mavlink.MAV_COMP_ID_AUTOPILOT1
HOST_SYSTEM, HOST_COMPONENT = 255, mavlink.MAV_COMP_ID_MISSIONPLANNER
SIGNING_LABEL = b"openmbot-mavlink-sign"
EPOCH_2015 = 1420070400  # MAVLink signing timestamps count 10 microsecond units from 2015-01-01
WHEEL_RADIUS_M = 0.0325
TYPE_MASK = 0x5F7  # velocity vx + yaw rate only (docs/MAVLINK.md)
MAX_LINEAR_MPS, MAX_ANGULAR_RPS, MAX_DURATION_S = 0.85, 4.0, 0.5

# Refusal codes of firmware/core/native_mavlink_cmd.h (COMMAND_ACK.result_param2, "om_lastref").
REASONS = ("ok", "unsigned", "bad parameters", "busy (another controller holds motion)", "maintenance",
           "not ready", "not armed", "bad frame", "bad type mask", "out of range", "not the arming source",
           "robot has no signing key", "refused by motion authority", "armed", "unsupported",
           "chassis is switched off", "battery critical", "slam not enabled", "unused", "slam map generation mismatch",
           "slam duplicate (already queued or applied)")
STOP_REASONS = ("idle", "requested", "expired", "encoder stale", "wheel stalled", "session changed", "vm reset",
                "maintenance", "watchdog", "link lost", "chassis off", "battery critical")
OWNER_NAMES = {0: "none", 1: "link usb", 2: "python", 3: "link tcp", 4: "gamepad", 5: "mavlink"}


def derive_signing_key(link_key: bytes) -> bytes:
    """SHA-256("openmbot-mavlink-sign" || link key): the 32-byte MAVLink 2 signing secret."""
    return hashlib.sha256(SIGNING_LABEL + bytes(link_key)).digest()


def load_link_key(key=None) -> bytes:
    """A 32-byte key, or a path to a key file (default ~/.config/openmbot/link.key)."""
    if key is None:
        key = DEFAULT_KEY_PATH
    if not isinstance(key, (bytes, bytearray)):
        import os
        with open(os.path.expanduser(os.fspath(key)), "rb") as handle:
            key = handle.read()
    if len(key) != 32:
        raise ValueError("Link key must be 32 bytes")
    return bytes(key)


class MavlinkRobot:
    """Own one MAVLink UDP session and expose the NativeRobot interface."""

    LIVENESS_S = 3.0        # no message from the robot for this long: the session is lost
    SETPOINT_PERIOD_S = 0.05  # 20 Hz setpoint and keep-alive stream (robot lease 300 ms, silence limit 250 ms)
    ACK_TIMEOUT_S = 1.0
    SYNC_ROUNDS = 8
    SYNC_INTERVAL_S = 1.0
    STALE_WHEELS_S = 0.5
    STALE_RANGE_S = 1.0
    STREAM_QUIET_S = 1.0    # no stream message for this long: re-assert ourselves as the robot's peer
    REASSERT_PERIOD_S = 0.25
    VIEWER_ACTIVE_S = 2.0
    VIEWER_WAKE_PERIOD_S = 15.0
    VIEWER_WAKE_HOLD_S = 45.0

    def __init__(self, sock, signing_key: bytes, *, clock: Callable[[], float] = monotonic,
                 timeout_s: float = 2.0):
        self._sock = sock
        self._clock = clock
        self._timeout_s = timeout_s
        self._mav = mavlink.MAVLink(None, HOST_SYSTEM, HOST_COMPONENT)
        self._mav.robust_parsing = True
        signing = self._mav.signing
        signing.secret_key = signing_key
        signing.sign_outgoing = True
        signing.link_id = 0
        signing.timestamp = int((time.time() - EPOCH_2015) * 1e5)
        signing.allow_unsigned_callback = lambda mav, msgid: True  # telemetry is unsigned
        self._mav_lock = threading.Lock()   # pack/parse both advance the signing state
        self._state = threading.Condition()
        self._park_lock = threading.Lock()
        self._closing = threading.Event()
        self._wake = threading.Event()
        self._closed = False
        self.clock_sync = ClockSync()
        self._last_sync_s = None
        self._pending_sync = {}
        self._sync_count = 0
        self._last_beat = 0.0
        self._born = clock()
        self._last_stream_rx = None  # newest telemetry stream message (not heartbeat/ack/text)
        self._reasserts = 0          # heartbeats sent because the stream went quiet (peer stolen)
        self.debug = None            # optional callable(kind, **fields): command/ack/refusal trace (DebugLog.log)
        # Telemetry and session state, guarded by self._state.
        self._last_rx = None
        self._heartbeat = None      # (receipt_s, armed, owner)
        self._belief = None         # (time_s, armed, owner): what an arm/stop ack or "M3 stop" text told us
        self._wheels = None         # (receipt_s, device_us, left_rad, right_rad)
        self._range = None          # (receipt_s, device_us, metres)
        self._power = None          # (receipt_s, decoded OPENMBOT_POWER dict)
        self._power_mav = None      # private-dialect parser, created on first use
        self._slam_state = None     # latest OPENMBOT_SLAM_STATE dict (docs/SLAM.md "Firmware test release")
        self._slam_walls = None     # last complete SlamWalls cycle
        self._slam_assembler = slam_wire.WallAssembler()
        self._contact = contact_wire.EventTracker()  # OPENMBOT_CONTACT_EVENT (docs/CONTACT.md "Telemetry")
        self._acks = {}             # command -> (receipt_s, message)
        self._armed = False
        self._armed_at = None
        self._stop_reason = None
        self._refusals = 0
        self._refusals_reported = 0
        self._last_refusal = None
        self._values = {}           # NAMED_VALUE_INT
        self._target = None         # (linear_mps, yaw_rate_frd, deadline_s)
        self._viewer_until = float("-inf")
        self._wake_now = False
        self._checkin = None
        self._power_notice = None
        self.on_datagram = None     # optional tap(datagram, receipt_s): lets a telemetry reader share this one socket
        self._threads = [threading.Thread(target=self._read_loop, name="mavlink-rx", daemon=True),
                         threading.Thread(target=self._send_loop, name="mavlink-tx", daemon=True)]

    # ------------------------------------------------------------------ construction

    @classmethod
    def connect(cls, host: str, key=None, port: int = DEFAULT_PORT, *, timeout_s: float = 2.0,
                clock: Callable[[], float] = monotonic) -> "MavlinkRobot":
        """Open a MAVLink session; `key` is the 32-byte Link key or a key file path (default link.key)."""
        if not isinstance(host, str) or not host.strip():
            raise ValueError("Provide an explicit robot host")
        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("MAVLink timeout must be finite and positive")
        signing_key = derive_signing_key(load_link_key(key))
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect((host, port))
        except BaseException:
            sock.close()
            raise
        robot = cls(sock, signing_key, clock=clock, timeout_s=timeout_s)
        robot._start()
        try:
            robot._await_robot()
        except BaseException:
            robot.close()
            raise
        return robot

    def _start(self):
        self._sock.settimeout(0.2)
        for thread in self._threads:
            thread.start()

    def _await_robot(self):
        # Any packet teaches the robot our address; it answers with its heartbeat and the telemetry streams.
        deadline = self._clock() + self._timeout_s
        with self._state:
            while self._heartbeat is None:
                self._send_heartbeat()
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise TimeoutError("no MAVLink heartbeat from the robot")
                self._state.wait(min(0.25, remaining))

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self._closed:
            return
        self._closed = True
        with self._state:
            armed, self._target, self._armed = self._armed, None, False
        if armed:
            try:
                self._send(self._mav.command_long_encode(ROBOT_SYSTEM, ROBOT_COMPONENT,
                    mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 0, 0, 0, 0, 0, 0, 0))  # courtesy disarm
            except OSError:
                pass
        self._closing.set()
        self._wake.set()
        try:
            self._sock.close()
        except OSError:
            pass
        for thread in self._threads:
            if thread.is_alive() and thread is not threading.current_thread():
                thread.join(1.0)
        with self._state:
            self._state.notify_all()

    # ------------------------------------------------------------------ wire

    def _send(self, message):
        # Pack and send under one lock: the signing timestamp must reach the robot in increasing order, and two
        # threads (command caller, setpoint sender) that packed in one order but sent in the other were refused
        # by the firmware as replays ("unsigned").
        with self._mav_lock:
            data = message.pack(self._mav)
            try:
                self._sock.send(data)
            except ConnectionRefusedError:
                pass  # ICMP port unreachable while the robot is rebooting: the liveness check reports it
            except OSError:
                if not self._closing.is_set():
                    raise

    def _send_heartbeat(self):
        self._send(self._mav.heartbeat_encode(mavlink.MAV_TYPE_GCS, mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0))

    def _trace(self, kind, **fields):
        trace = self.debug
        if trace is not None:
            trace(kind, **fields)

    def _send_setpoint(self, vx, yaw_rate):
        self._trace("tx_setpoint", vx=vx, yaw_rate=yaw_rate)
        self._send(self._mav.set_position_target_local_ned_encode(
            0, ROBOT_SYSTEM, ROBOT_COMPONENT, mavlink.MAV_FRAME_BODY_FRD, TYPE_MASK,
            0, 0, 0, vx, 0, 0, 0, 0, 0, 0, yaw_rate))

    def _send_timesync(self):
        ts1 = time.time_ns()
        with self._state:
            self._pending_sync[ts1] = self._clock()
            if len(self._pending_sync) > 32:
                self._pending_sync.pop(next(iter(self._pending_sync)))
        self._send(self._mav.timesync_encode(0, ts1))

    def _read_loop(self):
        while not self._closing.is_set():
            try:
                data = self._sock.recv(2048)
            except socket.timeout:
                continue
            except ConnectionRefusedError:
                time.sleep(0.05)
                continue
            except OSError:
                return
            with self._mav_lock:
                messages = self._mav.parse_buffer(data) or []
            now = self._clock()
            for message in messages:
                kind = message.get_type()
                # pymavlink's common parser keeps raw bytes but drops the source header of unknown IDs.
                if kind == "UNKNOWN_42220":
                    self._read_power(message.get_msgbuf(), now)
                elif kind in ("UNKNOWN_42260", "UNKNOWN_42261"):
                    self._read_slam(message.get_msgbuf(), now)
                elif kind == "UNKNOWN_42280":
                    self._read_contact(message.get_msgbuf(), now)
                elif message.get_srcSystem() == ROBOT_SYSTEM:
                    self._on_message(message, now)
            # Dispatch command acknowledgements before optional observer work on the same socket.
            tap = self.on_datagram
            if tap is not None:
                tap(data, now)

    def _read_power(self, frame, now):
        """OPENMBOT_POWER (id 42220) is outside the common dialect: decode it with the private one."""
        try:
            if self._power_mav is None:
                from . import mavlink_openmbot
                self._power_mav = mavlink_openmbot.MAVLink(None)
                self._power_mav.robust_parsing = True
            message = self._power_mav.decode(bytearray(frame))
            if message.get_srcSystem() != ROBOT_SYSTEM or message.get_srcComponent() != ROBOT_COMPONENT:
                return
            decoded = power_state.decode(message)
            with self._state:
                self._power = (now, decoded)
        except Exception:  # a corrupt packet never breaks the read loop
            pass

    def _read_slam(self, frame, now):
        """OPENMBOT_SLAM_STATE / OPENMBOT_SLAM_WALL (ids 42260, 42261): private dialect, decoded into the SLAM snapshot."""
        try:
            if self._power_mav is None:
                from . import mavlink_openmbot
                self._power_mav = mavlink_openmbot.MAVLink(None)
                self._power_mav.robust_parsing = True
            message = self._power_mav.decode(bytearray(frame))
            if message.get_srcSystem() != ROBOT_SYSTEM or message.get_srcComponent() != ROBOT_COMPONENT:
                return
            kind = message.get_type()
            with self._state:
                if message.frame_id != 1 or not self.clock_sync.device_stamp_possible(message.time_us, now):
                    return
                if kind == "OPENMBOT_SLAM_STATE":
                    self._apply_slam_state(slam_wire.decode_state(message))
                elif kind == "OPENMBOT_SLAM_WALL":
                    complete = self._slam_assembler.feed(message)
                    if complete is not None:
                        self._apply_slam_walls(complete)
                self._state.notify_all()
        except Exception:  # a corrupt packet never breaks the read loop
            pass

    def _read_contact(self, frame, now):
        """OPENMBOT_CONTACT_EVENT (id 42280): private dialect, deduplicated by (seq, time_us) into the contact event queue."""
        try:
            if self._power_mav is None:
                from . import mavlink_openmbot
                self._power_mav = mavlink_openmbot.MAVLink(None)
                self._power_mav.robust_parsing = True
            message = self._power_mav.decode(bytearray(frame))
            if message.get_srcSystem() != ROBOT_SYSTEM or message.get_srcComponent() != ROBOT_COMPONENT:
                return
            with self._state:
                if message.get_type() != "OPENMBOT_CONTACT_EVENT" or not self.clock_sync.device_stamp_possible(message.time_us, now):
                    return
                try:
                    host_s = self.clock_sync.device_to_host(message.time_us)
                except RuntimeError:
                    host_s = None
                self._contact.feed(message, now, host_s)
                self._state.notify_all()
        except Exception:  # a corrupt packet never breaks the read loop
            pass

    def _slam_epoch_reset(self):  # caller holds self._state
        """The robot rebooted (device clock restarted): drop the state and walls of the previous boot."""
        self._slam_state = None
        self._slam_walls = None
        self._slam_assembler = slam_wire.WallAssembler()
        self._contact.note_epoch()

    def _apply_slam_state(self, state):  # caller holds self._state
        previous = self._slam_state
        if previous is not None and (state["time_us"] < previous["time_us"] or
                                     slam_wire._older(state["map_generation"], previous["map_generation"])):
            return  # arrival order alone is never evidence of a reboot
        self._slam_state = state
        empty = self._slam_assembler.note_state(state)
        held = self._slam_walls
        if held is not None and slam_wire._older(held.map_generation, state["map_generation"]):
            self._slam_walls = held = None  # the map was reset: the old walls are void
        if empty is not None and (held is None or held.map_generation != empty.map_generation
                                  or not slam_wire._older(empty.cycle, held.cycle)):
            self._slam_walls = empty

    def _apply_slam_walls(self, walls):  # caller holds self._state
        state, held = self._slam_state, self._slam_walls
        if state is not None and slam_wire._older(walls.map_generation, state["map_generation"]):
            return
        if held is not None and held.map_generation == walls.map_generation and (
                slam_wire._older(walls.cycle, held.cycle) or walls.time_us < held.time_us):
            return
        self._slam_walls = walls

    def _on_message(self, message, now):
        kind = message.get_type()
        with self._state:
            self._last_rx = now
            if kind not in ("HEARTBEAT", "COMMAND_ACK", "STATUSTEXT", "TIMESYNC", "NAMED_VALUE_INT"):
                self._last_stream_rx = now
            if kind == "HEARTBEAT":
                armed = bool(message.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                owner = message.custom_mode
                self._heartbeat = (now, armed, owner)
                # Trust the robot over our belief once an arm had time to show in a heartbeat.
                if self._armed and (self._armed_at is None or now - self._armed_at > 1.5) \
                        and not (armed and owner == 5):
                    self._armed = False
            elif kind == "WHEEL_DISTANCE" and message.count >= 2:
                self._wheels = (now, message.time_usec, message.distance[0] / WHEEL_RADIUS_M,
                                message.distance[1] / WHEEL_RADIUS_M)
            elif kind == "DISTANCE_SENSOR":
                self._range = (now, message.time_boot_ms * 1000, message.current_distance / 100.0)
            elif kind == "COMMAND_ACK":
                self._acks[message.command] = (now, message)
                self._trace("ack", command=message.command, result=message.result, reason=self._reason(message),
                            signed=bool(message.get_signed()))
            elif kind == "STATUSTEXT":
                text = message.text
                self._trace("statustext", text=text)
                if text.startswith("checkin "):
                    self._checkin = text
                elif text.startswith("goodbye "):
                    self._power_notice = text.removeprefix("goodbye ")
                elif text.startswith("M3 stop:"):
                    self._armed = False
                    self._target = None
                    self._belief = (now, False, 0)
                    self._stop_reason = text[8:].strip()
                elif text.startswith("M3 refuse:"):
                    self._refusals += 1
                    self._last_refusal = text[10:].strip()
                    self._trace("refusal", reason=self._last_refusal, count=self._refusals)
            elif kind == "NAMED_VALUE_INT":
                self._values[message.name] = message.value
            elif kind == "TIMESYNC" and message.tc1 != 0:
                sent = self._pending_sync.pop(message.ts1, None)
                if sent is not None:
                    device_us = message.tc1 / 1000.0
                    # The robot stamps one instant (no separate receive time): it counts as both.
                    restarts = self.clock_sync.restarts
                    if self.clock_sync.add(sent, now, device_us, device_us):
                        if self.clock_sync.restarts != restarts:
                            self._slam_epoch_reset()
                        self._last_sync_s = now
                        self._sync_count += 1
            self._state.notify_all()

    def _send_loop(self):
        next_sync = 0.0
        next_wake = 0.0
        while not self._closing.is_set():
            self._wake.wait(self.SETPOINT_PERIOD_S)
            self._wake.clear()
            if self._closing.is_set():
                return
            now = self._clock()
            with self._state:
                target, armed = self._target, self._armed
                viewer_active = now < self._viewer_until
                wake_now, self._wake_now = self._wake_now, False
                if target is not None and now >= target[2]:
                    self._target = None  # duration over: stop below (as the Link lease expiry disarms)
                    self._armed = False
            try:
                if target is not None and now < target[2]:
                    self._send_setpoint(target[0], target[1])
                elif target is not None:
                    self._send_setpoint(0.0, 0.0)
                elif armed or now - self._last_beat >= 1.0:
                    self._send_heartbeat()
                    self._last_beat = now
                if self._stream_quiet(now) and now - self._last_beat >= self.REASSERT_PERIOD_S:
                    # The robot unicasts its streams to the LAST peer that sent it a packet: another tool
                    # (monitor, robot_wake.py) may have taken them. Any packet of ours takes them back.
                    self._send_heartbeat()
                    self._last_beat = now
                    self._reasserts += 1
                    self._trace("reassert", reasserts=self._reasserts)
                if now >= next_sync:
                    self._send_timesync()
                    next_sync = now + self.SYNC_INTERVAL_S
                if wake_now or (viewer_active and now >= next_wake):
                    self._trace("tx_stay_awake", hold_s=self.VIEWER_WAKE_HOLD_S)
                    self._send(self._mav.command_long_encode(
                        ROBOT_SYSTEM, ROBOT_COMPONENT, mavlink.MAV_CMD_USER_1, 0,
                        self.VIEWER_WAKE_HOLD_S, 0, 0, 0, 0, 0, 0))
                    next_wake = now + self.VIEWER_WAKE_PERIOD_S
            except OSError:
                if self._closing.is_set():
                    return

    def _stream_quiet(self, now):
        with self._state:
            last = self._last_stream_rx
        return now - (self._born if last is None else last) > self.STREAM_QUIET_S

    def source_info(self) -> dict:
        """Debug panel: which robot endpoint we talk to, from which local port, and how fresh the streams are."""
        now = self._clock()
        try:
            local = "%s:%d" % self._sock.getsockname()[:2]
            robot = "%s:%d" % self._sock.getpeername()[:2]
        except OSError:
            local = robot = None
        with self._state:
            last = self._last_stream_rx
            checkin = self._checkin
            power_notice = self._power_notice
        return {"robot": robot, "local": local, "stream_age_s": None if last is None else round(now - last, 2),
                "reasserts": self._reasserts, "checkin": checkin, "power_notice": power_notice}

    # ------------------------------------------------------------------ helpers

    def _require_open(self):
        if self._closed:
            raise ConnectionError("MAVLink session is closed")
        with self._state:
            last = self._last_rx
        if last is None or self._clock() - last > self.LIVENESS_S:
            raise ConnectionError("MAVLink telemetry lost")

    def _command(self, command, *params, trust_unsigned=False):
        """Send a signed COMMAND_LONG and wait for its acknowledgement, resending every 250 ms.

        An accepted ack must be signed unless `trust_unsigned` (stop: it is safe to believe, and the firmware
        answers an unsigned stop with an unsigned ack).
        """
        self._require_open()
        params = (list(params) + [0.0] * 7)[:7]
        deadline = self._clock() + self.ACK_TIMEOUT_S
        sent_at = self._clock()
        with self._state:
            self._acks.pop(command, None)
        confirmation = 0
        while True:
            self._send(self._mav.command_long_encode(ROBOT_SYSTEM, ROBOT_COMPONENT, command, confirmation, *params))
            confirmation = min(confirmation + 1, 255)
            with self._state:
                end = min(deadline, self._clock() + 0.25)
                while True:
                    entry = self._acks.get(command)
                    if entry is not None and entry[0] >= sent_at:
                        ack = entry[1]
                        if ack.result == mavlink.MAV_RESULT_ACCEPTED and not ack.get_signed() and not trust_unsigned:
                            self._acks.pop(command, None)  # an unsigned "accepted" cannot be trusted
                        else:
                            return ack
                    remaining = end - self._clock()
                    if remaining <= 0:
                        break
                    self._state.wait(remaining)
            if self._clock() >= deadline:
                raise TimeoutError(f"no authenticated acknowledgement for MAVLink command {command}")

    @staticmethod
    def _reason(ack):
        code = ack.result_param2
        return REASONS[code] if 0 <= code < len(REASONS) else f"code {code}"

    # ------------------------------------------------------------------ IMU contact detector (docs/CONTACT.md)

    def contact_events(self):
        """ContactEvents received since the last call, oldest first, each once (repeats are dropped by (seq, time_us)). Empty on firmware
        without OPENMBOT_CONTACT. `missed_before` counts events of the same boot lost before one; `boot` increments when the robot restarted."""
        with self._state:
            return self._contact.take()

    @property
    def contact_latest(self):
        """The newest ContactEvent seen (not consumed by contact_events()), or None."""
        with self._state:
            return self._contact.latest

    # ------------------------------------------------------------------ SLAM test release (docs/SLAM.md)

    def slam_snapshot(self):
        """One coherent read: (state, walls) under the receiver lock.

        `state` is a copy of the latest OPENMBOT_SLAM_STATE dict (None before the first one, or on firmware without OPENMBOT_SLAM).
        `walls` is an immutable SlamWalls of the last complete wall cycle (never a mix of cycles or generations), or None; walls of an
        older map generation than `state["map_generation"]` are never returned. Clients must still check `map_generation` against
        what they hold: a new one means every earlier wall and sweep is void.
        """
        with self._state:
            state = dict(self._slam_state) if self._slam_state is not None else None
            walls = self._slam_walls
            if walls is not None and state is not None and walls.map_generation != state["map_generation"]:
                walls = None
            return state, walls

    @property
    def slam_state(self):
        """Copy of the latest OPENMBOT_SLAM_STATE (same as slam_snapshot()[0]); use slam_snapshot() for a coherent read."""
        return self.slam_snapshot()[0]

    @property
    def slam_walls(self):
        """The last complete SlamWalls (same as slam_snapshot()[1]); use slam_snapshot() for a coherent read."""
        return self.slam_snapshot()[1]

    def slam_control(self, action: int, generation: int = 0) -> dict:
        """Signed SLAM_CONTROL (COMMAND_LONG 42120): action 1 enable, 2 disable, 3 reset, 4 sweep begin, 5 sweep end.

        `generation` (0 = any) is the map generation the sweep command is meant for. The acknowledgement says only that the request was
        queued ("duplicate": already queued or applied); what is applied shows in the STATE flags and map_generation, see
        wait_slam_applied(). Returns {"accepted", "duplicate", "reason", "result"}.
        """
        ack = self._command(slam_wire.MAV_CMD_SLAM_CONTROL, float(action), float(generation))
        reason = int(ack.result_param2)
        accepted = ack.result == mavlink.MAV_RESULT_ACCEPTED
        return {"accepted": accepted, "duplicate": accepted and reason == slam_wire.SLAM_DUPLICATE, "reason": reason,
                "result": int(ack.result)}

    def wait_slam_applied(self, predicate: Callable[[dict], bool], timeout: float = 2.0) -> dict:
        """Block until predicate(state copy) holds on a worker-published state (e.g. lambda s: s["sweep_active"]); TimeoutError otherwise."""
        deadline = self._clock() + timeout
        with self._state:
            while True:
                state = self._slam_state
                if state is not None and predicate(dict(state)):
                    return dict(state)
                remaining = deadline - self._clock()
                if remaining <= 0:
                    raise TimeoutError("SLAM state did not reach the expected condition")
                self._state.wait(remaining)

    # ------------------------------------------------------------------ NativeRobot interface

    def note_browser_activity(self, *, wake_now=False):
        """Renew a short, power-only hold while the web controller is present."""
        with self._state:
            self._viewer_until = self._clock() + self.VIEWER_ACTIVE_S
            self._wake_now |= wake_now
        if wake_now:
            self._wake.set()

    def wake_acknowledged_since(self, since_s):
        with self._state:
            ack = self._acks.get(mavlink.MAV_CMD_USER_1)
            return bool(ack and ack[0] >= since_s and ack[1].result == mavlink.MAV_RESULT_ACCEPTED)

    def set_park_sound(self, enabled: bool) -> bool:
        """Renew or clear the firmware's opt-in parking alert without touching motion."""
        command = 31014  # MAV_CMD_USER_5, firmware/core/hw_command.h
        if not self._park_lock.acquire(blocking=False):
            return False
        try:
            ack = self._command(command, 1800 if enabled else 0)
            return ack.result == mavlink.MAV_RESULT_ACCEPTED
        finally:
            self._park_lock.release()

    def arm(self) -> None:
        """Arm managed motion for this session (signed; refused while another controller holds motion)."""
        self._trace("tx_arm")
        ack = self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1.0)
        if ack.result != mavlink.MAV_RESULT_ACCEPTED:
            raise RuntimeError(f"robot refused arm: {self._reason(ack)}")
        with self._state:
            self._armed = True
            self._armed_at = self._clock()
            self._belief = (self._armed_at, True, 5)
            self._stop_reason = None
            self._refusals_reported = self._refusals
        self._wake.set()

    def command_velocity(self, linear_mps: float, angular_rps: float, duration_s: float) -> None:
        """Drive with a finite velocity (SI, counter-clockwise positive) for at most `duration_s`.

        Bounds are those of NativeRobot.command_velocity and the firmware lease: |v| <= 0.85 m/s, |w| <= 4 rad/s,
        0.001 s <= duration_s <= 0.5 s (a longer duration raises ValueError; renew with overlapping calls).
        A newer call replaces the target, so the end-of-duration stop of an older call is never sent.

        The first setpoint goes out now; a sender thread repeats it at 20 Hz until the duration ends and then
        sends a zero setpoint, which stops the robot (the Link lease expiry disarms the same way). The robot's
        refusals arrive asynchronously and are raised by the next call.
        """
        if not all(map(isfinite, (linear_mps, angular_rps, duration_s))):
            raise ValueError("Motion parameters must be finite")
        if (abs(linear_mps) > MAX_LINEAR_MPS or abs(angular_rps) > MAX_ANGULAR_RPS
                or not 0.001 <= duration_s <= MAX_DURATION_S):
            raise ValueError("Motion parameters exceed the command bounds")
        if round(linear_mps * 1000) == round(angular_rps * 1000) == 0:
            self.stop()
            return
        self._require_open()
        with self._state:
            if self._refusals > self._refusals_reported:
                self._refusals_reported = self._refusals
                raise RuntimeError(f"robot refused command: {self._last_refusal}")
            if not self._armed:
                raise RuntimeError(f"robot is not armed ({self._stop_reason or 'arm first'})")
            # MAVLink body frame is FRD: yaw rate is clockwise positive, the Link/SI convention is counter-clockwise.
            self._target = (float(linear_mps), -float(angular_rps), self._clock() + duration_s)
        self._send_setpoint(float(linear_mps), -float(angular_rps))
        self._wake.set()

    def stop(self) -> None:
        """Clear the setpoint stream and disarm; waits for the robot's acknowledgement."""
        with self._state:
            self._target = None
            self._armed = False
            self._belief = (self._clock(), False, 0)
        self._trace("tx_stop")
        self._send_setpoint(0.0, 0.0)  # an immediate stop even if the ack is lost
        ack = self._command(mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0.0, trust_unsigned=True)
        if ack.result != mavlink.MAV_RESULT_ACCEPTED:
            raise RuntimeError(f"robot refused stop: {self._reason(ack)}")

    def status_flags(self) -> dict:
        """Armed/driving flags from the freshest source: the robot's HEARTBEAT (sent at once when the motion
        owner changes, and at 1 Hz) or the outcome of our own acknowledged arm/stop and the robot's "M3 stop"
        text, whichever is newer. `state_age_s` is the age of that source and `state_source` names it.
        Maintenance is a USB Link concept (always False here)."""
        self._require_open()
        with self._state:
            heartbeat, belief, target = self._heartbeat, self._belief, self._target
            stop = self._stop_reason
            now = self._clock()
        source = max((entry for entry in (("heartbeat", heartbeat), ("command", belief)) if entry[1] is not None),
                     key=lambda entry: entry[1][0], default=(None, None))
        name, entry = source
        armed, owner, age = (entry[1], entry[2], now - entry[0]) if entry is not None else (False, 0, None)
        driving = armed and target is not None and now < target[2]
        with self._state:
            power = self._power
        flags = {"maintenance": False, "armed": armed, "driving": driving, "maintenance_idle_s": 0,
                 "owner": OWNER_NAMES.get(owner, str(owner)), "stop_reason": stop, "state_age_s": age,
                 "state_source": name}
        # Power-state model (docs/POWER.md): None until OPENMBOT_POWER arrived, and again when it is older than 3 s.
        flags["power"] = power[1] if power is not None and now - power[0] <= 3.0 else None
        flags["power_age_s"] = None if power is None else now - power[0]
        return flags

    def reboot(self) -> None:
        """Ask the robot to restart (signed, accepted while disarmed). Closes the session."""
        ack = self._command(mavlink.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1.0)
        if ack.result != mavlink.MAV_RESULT_ACCEPTED:
            reason = self._reason(ack)
            raise RuntimeError("robot is armed; reboot refused" if ack.result_param2 == 13 else f"reboot refused: {reason}")
        self.close()

    AUDIO_TEST_COMMAND = 31013     # MAV_CMD_USER_4, firmware/core/hw_command.h
    AUDIO_RESULT_TIMEOUT_S = 3.0

    def audio_test(self, pin: int, hz: int = 1000, ms: int = 600, keep: bool = False) -> dict:
        """Play a tone on one speaker data pin (5, 25, 27; 26 is the LCD SPI MISO and is sent with the explicit
        override). Signed, disarmed only. `keep` makes the pin the active, saved speaker pin (applied after
        every boot); otherwise the previous pin is restored after the tone. `ms=0` with `keep` only stores the
        pin; `pin=-1` with `keep` clears it. Returns {"pin": active speaker pin, "error": I2S error or None}.
        Raises RuntimeError when the robot refuses (armed, bad parameters, ...)."""
        pin, hz, ms = int(pin), int(hz), int(ms)
        ack = self._command(self.AUDIO_TEST_COMMAND, float(pin), float(hz if ms else 0), float(ms),
                            1.0 if pin == 26 else 0.0, 1.0 if keep else 0.0)
        if ack.result != mavlink.MAV_RESULT_ACCEPTED:
            raise RuntimeError(f"robot refused the audio test: {self._reason(ack)}")
        time.sleep(ms / 1000.0 + 0.3)   # the firmware plays on its own task: wait for the tone to end
        with self._state:
            self._values.pop("om_spkerr", None)   # drop the value from before the test: need a fresh sample
        deadline = self._clock() + self.AUDIO_RESULT_TIMEOUT_S
        with self._state:
            while self._clock() < deadline:
                error = self._values.get("om_spkerr")
                if error is not None and error != -1:
                    break
                self._state.wait(0.1)
            error = self._values.get("om_spkerr")
            active = self._values.get("om_spkpin")
        return {"pin": None if active is None or active < 0 else active,
                "error": None if error is None or error == -1 else error}

    def say(self, text: str, **_) -> float:
        raise NotImplementedError("speech streaming uses Link TCP; connect with protocol='link' for say()")

    def sync_clock(self, rounds: int | None = None) -> ClockSync:
        """Run TIMESYNC exchanges to (re)fit the device-to-host clock."""
        self._require_open()
        rounds = rounds or self.SYNC_ROUNDS
        with self._state:
            before = self._sync_count
        for _ in range(rounds):
            self._send_timesync()
            time.sleep(0.02)
        deadline = self._clock() + 1.0
        with self._state:
            while self._sync_count < before + rounds and self._clock() < deadline:
                self._state.wait(0.05)
        return self.clock_sync

    def read_sensors(self) -> SensorSample:
        """Latest wheel angles and range in SI units, stamped on the host clock via TIMESYNC."""
        self._require_open()
        # Fit the clock before taking the snapshot so the sample is as fresh as the stamp conversion.
        if not self.clock_sync.ready:
            self.sync_clock(self.SYNC_ROUNDS)
        deadline = self._clock() + self._timeout_s
        with self._state:
            while self._wheels is None and self._range is None and self._clock() < deadline:
                self._state.wait(0.05)
        return self.read_cached_sensors()

    def read_cached_sensors(self) -> SensorSample:
        """Snapshot received samples without waiting for radio traffic or clock synchronization."""
        self._require_open()
        with self._state:
            wheels, ranged = self._wheels, self._range
        now = self._clock()
        left = right = range_m = None
        encoder_us = range_us = None
        receipt = None
        if wheels is not None and now - wheels[0] <= self.STALE_WHEELS_S:
            receipt, encoder_us, left, right = wheels
        if ranged is not None and now - ranged[0] <= self.STALE_RANGE_S:
            range_m, range_us = ranged[2], ranged[1]
            receipt = receipt if receipt is not None else ranged[0]
        primary = encoder_us if encoder_us is not None else range_us
        if primary is not None:
            with self._state:
                if self.clock_sync.ready:
                    return SensorSample(left, right, range_m, self.clock_sync.device_to_host(primary), "device_synced",
                                        encoder_us, range_us)
        return SensorSample(left, right, range_m, now if receipt is None else receipt, "host_receipt",
                            encoder_us, range_us)
