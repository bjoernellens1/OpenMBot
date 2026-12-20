"""Real-robot telemetry over MAVLink 2 (UDP 14550), filling the fields the Link READ_STATE does not carry.

The robot broadcasts only its heartbeat until a peer talks to it, then unicasts the streams to that
peer (docs/MAVLINK.md). This receiver sends a 1 Hz heartbeat (and a TIMESYNC request) to the robot and
keeps the newest ATTITUDE, ODOMETRY, BATTERY_STATUS, DISTANCE_SENSOR and the private OPENMBOT_STATE /
OPENMBOT_PRESENTATION messages. snapshot() returns the telemetry dict of the teleop hub (same keys as the
simulator); anything not received within STALE_S is None. Needs pymavlink; without it start() is a no-op
and every field stays None.
"""

import math
import socket
import threading
import time

from . import power_state

try:
    from pymavlink.dialects.v20 import common as _common
    from . import mavlink_openmbot as _private
except ImportError:  # pymavlink is optional on the host
    _common = _private = None

PORT = 14550
STALE_S = 1.5
BATTERY_STALE_S = 5.0  # one-Hz battery reports can miss several cycles on a busy radio
POWER_STALE_S = 3.0
GCS_SYSTEM, GCS_COMPONENT = 255, 190
PRIVATE_IDS = {42000: "OPENMBOT_STATE", 42001: "OPENMBOT_PRESENTATION", 42150: "OPENMBOT_HW", 42200: "OPENMBOT_POST", 42220: "OPENMBOT_POWER"}
POST_STALE_S = 15.0  # the firmware repeats the record every 5 s
# Power-on self-test vocabulary (firmware/core/selftest_logic.h, docs/SELFTEST.md); index = wire value.
POST_CHECKS = ("cpu", "i2c", "imu", "wifi", "mavlink", "shield", "battery", "sonar", "color", "lcd", "leds",
               "motor_left", "motor_right", "audio")
POST_RESULTS = ("not_run", "ok", "warn", "fail", "skipped")
POST_REASONS = ("none", "absent", "range", "wrong_id", "no_movement", "wrong_direction", "aborted", "busy",
                "prerequisite", "battery", "tilt", "moving", "off", "weak", "net_displacement", "stale", "other")
POST_OUTCOMES = ("none", "ok", "warn", "fail")
POST_TRIGGERS = ("power_on", "install", "boot", "demand")
STOP_REASONS = ("idle", "requested", "expired", "encoder_stale", "wheel_stalled", "session_changed",
                "vm_reset", "maintenance", "watchdog_failure", "link_lost", "chassis_off", "battery_critical", "stuck", "lifted")
_NO_VOLTAGE = 0xFFFF


def available():
    return _common is not None


def _name(names, index):
    return names[index] if index < len(names) else str(index)


def decode_post(message):
    """OPENMBOT_POST -> {'outcome', 'trigger', 'motors', 'running', 'seq', 'counts', 'checks'}."""
    checks = {}
    for index, name in enumerate(POST_CHECKS):
        checks[name] = {"result": _name(POST_RESULTS, message.results[index]),
                        "reason": _name(POST_REASONS, message.reasons[index])}
    return {"outcome": _name(POST_OUTCOMES, message.outcome), "trigger": _name(POST_TRIGGERS, message.trigger),
            "motors": bool(message.flags & 1), "running": bool(message.flags & 2), "seq": message.seq,
            "time_boot_ms": message.time_boot_ms,
            "counts": {"ok": message.count_ok, "warn": message.count_warn, "fail": message.count_fail,
                       "skipped": message.count_skipped},
            "checks": checks}


class MavlinkTelemetry:
    def __init__(self, host, port=PORT, *, clock=time.monotonic, bind=("0.0.0.0", 0), mirror=None):
        self.host, self.port, self._clock, self._bind = host, port, clock, bind
        self._mirror = mirror
        self._lock = threading.Lock()
        self._latest = {}  # message name -> (host receive time, message)
        self.counts = {}
        self.bytes_received = 0
        self.clock_offset_ns = None  # device minus host clock (wall time_ns): median of the low-RTT TIMESYNC samples, slew-limited
        self._sync = []              # recent (rtt_ns, offset_ns), newest last
        self._sync_at = None         # host monotonic s of the last accepted sample
        self._last_device_sync_ns = None
        self._last_sync_request_ns = None
        self._sync_epoch_request_ns = None
        self.debug = None            # optional callable(kind, **fields), e.g. DebugLog.log: every parsed message
        self.rx_window = []          # (receipt time) of the last second of datagrams, for the stream rate
        self.pose_ready = threading.Event()
        self._sock = None
        self._thread = None
        self._running = False
        if available():
            self._common = _common.MAVLink(None, srcSystem=GCS_SYSTEM, srcComponent=GCS_COMPONENT)
            self._common.robust_parsing = True
            self._private = _private.MAVLink(None, srcSystem=GCS_SYSTEM, srcComponent=GCS_COMPONENT)
            self._private.robust_parsing = True

    # ---- lifecycle ----
    @classmethod
    def listen_local(cls, port):
        """Receive a loopback mirror without sending heartbeat, TIMESYNC, or control."""
        if not available():
            raise RuntimeError("The MAVLink mirror requires pymavlink")
        if not 1 <= port <= 65535:
            raise ValueError("MAVLink mirror port must be between 1 and 65535")
        return cls(None, bind=("127.0.0.1", port)).start()

    def start(self):
        if not available() or self._thread is not None:
            return self
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.bind(self._bind)
            sock.settimeout(0.2)
        except Exception:
            sock.close()
            raise
        self._sock = sock
        self._running = True
        self._thread = threading.Thread(target=self._run, args=(sock,), name="mavlink-telemetry", daemon=True)
        self._thread.start()
        return self

    def stop(self):
        self._running = False
        thread, self._thread = self._thread, None
        if thread is not None:
            thread.join(timeout=1.0)
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def _run(self, sock):
        next_heartbeat = 0.0
        while self._running and self._sock is sock:
            now = self._clock()
            if self.host is not None and now >= next_heartbeat:
                next_heartbeat = now + 1.0
                try:
                    self._send_hello(sock)
                except OSError:
                    pass
            try:
                data, _ = sock.recvfrom(2048)
            except (socket.timeout, BlockingIOError):
                continue
            except OSError:
                if not self._running:
                    return
                continue
            self.feed(data, self._clock())

    def _send_hello(self, sock):
        heartbeat = self._common.heartbeat_encode(_common.MAV_TYPE_GCS, _common.MAV_AUTOPILOT_INVALID, 0, 0,
                                                  _common.MAV_STATE_ACTIVE)
        sync = self._common.timesync_encode(0, time.time_ns())
        for message in (heartbeat, sync):
            sock.sendto(message.pack(self._common), (self.host, self.port))

    # ---- parsing ----
    def feed(self, datagram, now=None):
        """Parse one datagram (any number of packets); remember the newest message of each type."""
        if self._mirror is not None:
            self._mirror.send(datagram)
        if not available():
            return
        now = self._clock() if now is None else now
        self.bytes_received += len(datagram)
        self.rx_window.append(now)
        while self.rx_window and now - self.rx_window[0] > 1.0:
            self.rx_window.pop(0)
        try:
            messages = self._common.parse_buffer(datagram) or []
        except Exception:  # corrupt or unknown packet: ignore, never crash the telemetry loop
            return
        for message in messages:
            name = message.get_type()
            if name.startswith("UNKNOWN_") and name[8:].isdigit() and int(name[8:]) in PRIVATE_IDS:
                try:
                    message = self._private.decode(message.get_msgbuf())
                except Exception:  # private CRC is checked by the matching dialect
                    continue
                name = message.get_type()
            if name == "BAD_DATA":
                continue
            if name == "TIMESYNC":
                self._timesync(message, now)
            if self.debug is not None:
                self.debug("rx", msg=message)
            with self._lock:
                self._latest[name] = (now, message)
                self.counts[name] = self.counts.get(name, 0) + 1
            if name == "ODOMETRY":
                self.pose_ready.set()

    SYNC_KEEP = 16        # samples remembered
    SLEW_NS_PER_S = 2_000_000  # the offset moves at most 2 ms per second (clocks drift ~ppm; jitter must not show)

    def _timesync(self, message, now=None):
        """TIMESYNC reply (tc1 != 0): ts1 is the wall-clock ns this host sent. The robot answers one request a
        second at best, so a single min-RTT sample is a noisy estimate: take the median offset of the lower-RTT
        half of the recent samples and slew toward it."""
        if message.tc1 == 0:
            return
        now_ns = time.time_ns()
        rtt = now_ns - message.ts1
        if rtt <= 0 or rtt > 2_000_000_000:
            return
        if self._sync_epoch_request_ns is not None and message.ts1 < self._sync_epoch_request_ns:
            return
        if self._last_sync_request_ns is None or message.ts1 > self._last_sync_request_ns:
            if self._last_device_sync_ns is not None and message.tc1 < self._last_device_sync_ns - 1_000_000_000:
                self._sync.clear()
                self.clock_offset_ns = None
                self._sync_epoch_request_ns = message.ts1
            self._last_device_sync_ns = message.tc1
            self._last_sync_request_ns = message.ts1
        self._sync.append((rtt, message.tc1 - (message.ts1 + now_ns) // 2))
        del self._sync[:-self.SYNC_KEEP]
        best = sorted(self._sync)[:max(1, (len(self._sync) + 1) // 2)]
        offsets = sorted(o for _, o in best)
        target = offsets[len(offsets) // 2]
        t = time.monotonic() if now is None else now
        if self.clock_offset_ns is None:
            self.clock_offset_ns = target
        else:
            limit = int(self.SLEW_NS_PER_S * max(0.0, min(5.0, t - (self._sync_at or t))))
            self.clock_offset_ns += max(-limit, min(limit, target - self.clock_offset_ns))
        self._sync_at = t

    def device_to_host_s(self, device_ms):
        """Host wall-clock seconds of a robot time_boot_ms (None until TIMESYNC answered)."""
        if self.clock_offset_ns is None:
            return None
        return (device_ms * 1_000_000 - self.clock_offset_ns) / 1e9

    def _pose_age_ms(self, device_us):
        offset = self.clock_offset_ns
        if offset is None or len(self._sync) < 3 or self._sync_at is None or self._clock() - self._sync_at > 5.0:
            return None
        age = (time.time_ns() + offset - device_us * 1000) / 1e6
        # A small negative result can come from an asymmetric exchange; a large
        # discrepancy means the device and host are not in the same boot epoch.
        return round(max(0.0, age), 1) if -20.0 <= age < 2000.0 else None

    # ---- output ----
    def _get(self, name, now, stale_s=STALE_S):
        with self._lock:
            entry = self._latest.get(name)
        if entry is None or now - entry[0] > stale_s:
            return None
        return entry[1]

    def sensor_sample(self, now=None):
        """Return the wheel and range subset for passive local ROS viewers."""
        from .mavlink_robot import WHEEL_RADIUS_M
        from .sensors import SensorSample

        now = self._clock() if now is None else now
        with self._lock:
            wheels = self._latest.get("WHEEL_DISTANCE")
            distance = self._latest.get("DISTANCE_SENSOR")
        left = right = range_m = encoder_us = range_us = None
        receipt = now
        if wheels is not None and now - wheels[0] <= STALE_S and wheels[1].count >= 2:
            receipt, message = wheels
            left, right = (message.distance[i] / WHEEL_RADIUS_M for i in range(2))
            encoder_us = message.time_usec
        if distance is not None and now - distance[0] <= STALE_S:
            seen, message = distance
            range_m, range_us = message.current_distance / 100.0, message.time_boot_ms * 1000
            if encoder_us is None:
                receipt = seen
        return SensorSample(left, right, range_m, receipt, "host_receipt", encoder_us, range_us)

    # Streams the robot unicasts to its last peer; the heartbeat alone does not prove we still receive them.
    STREAM_NAMES = ("ATTITUDE", "ODOMETRY", "WHEEL_DISTANCE", "DISTANCE_SENSOR", "SCALED_IMU")

    def stream_age(self, now=None):
        """Seconds since the newest message of any telemetry stream (not the heartbeat); None before the first."""
        now = self._clock() if now is None else now
        with self._lock:
            times = [self._latest[n][0] for n in self.STREAM_NAMES if n in self._latest]
        return None if not times else now - max(times)

    def stream_info(self, now=None):
        """Which streams arrive and how fast (debug panel): per-message counts, last-second datagram rate, age."""
        now = self._clock() if now is None else now
        with self._lock:
            counts = dict(self.counts)
        return {"datagrams_per_s": len([t for t in self.rx_window if now - t <= 1.0]), "counts": counts,
                "age_s": self.stream_age(now), "clock_offset_ms": None if self.clock_offset_ns is None
                else round(self.clock_offset_ns / 1e6, 3)}

    def battery_snapshot(self, now=None, *, power=None):
        """Read fresh battery fields from the standard reports, then the private power report."""
        now = self._clock() if now is None else now
        battery = self._get("BATTERY_STATUS", now, BATTERY_STALE_S)
        status = self._get("SYS_STATUS", now, BATTERY_STALE_S)
        percent = next((msg.battery_remaining for msg in (battery, status)
                        if msg is not None and 0 <= msg.battery_remaining <= 100), None)
        if battery is not None and 0 < battery.voltages[0] < _NO_VOLTAGE:
            voltage = battery.voltages[0] / 1000.0
        elif status is not None and 0 < status.voltage_battery < _NO_VOLTAGE:
            voltage = status.voltage_battery / 1000.0
        else:
            voltage = None
        if voltage is None or percent is None:
            if power is None:
                report = self._get("OPENMBOT_POWER", now, POWER_STALE_S)
                power = power_state.decode(report) if report is not None else {}
            voltage = power.get("battery_v") if voltage is None else voltage
            percent = power.get("battery_percent") if percent is None else percent
        return {"battery_v": voltage, "battery_percent": percent}

    def snapshot(self, now=None):
        """Telemetry fields in the hub's format; None for everything not currently streamed."""
        now = self._clock() if now is None else now
        tel = {"tilt": None, "imu_yaw": None, "gyro_z": None, "accel_x_g": None, "pose_t_us": None, "stream": None,
               "stream_age_s": self.stream_age(now), "yaw_gyro": None, "pose": None, "pose_source": None,
               "battery_v": None, "colors": None, "colors_raw": None, "stop_reason": None, "stuck": None, "stop_code": None,
               "led": None, "eyes": None, "screen_counter": None, "sound": None, "post": None, "power": None,
               "range_m": None, "range_device_ms": None, "mavlink": bool(self._latest)}
        tel["stream"] = self.stream_info(now)
        attitude = self._get("ATTITUDE", now)
        if attitude is not None and all(math.isfinite(v) for v in (attitude.roll, attitude.pitch, attitude.yaw)):
            tel["tilt"] = (attitude.roll, attitude.pitch)
            tel["imu_yaw"] = -attitude.yaw  # FRD clockwise positive -> counter-clockwise like the pose
        odometry = self._get("ODOMETRY", now)
        if odometry is not None and math.isfinite(odometry.x) and math.isfinite(odometry.y):
            w, qx, qy, qz = odometry.q
            norm = math.hypot(w, qx, qy, qz)
            if norm > 1e-6 and math.isfinite(norm):
                # Both the parent and body frames change from forward-right-down to forward-left-up.
                w, qx, qy, qz = w / norm, qx / norm, -qy / norm, -qz / norm
                yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                pose = {"x": round(odometry.x, 4), "y": round(-odometry.y, 4), "yaw": round(yaw, 4)}
                covariance = odometry.pose_covariance
                if math.isfinite(odometry.z) and all(0 < covariance[i] < math.inf for i in (11, 15, 18)):
                    roll = math.atan2(2 * (w * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy))
                    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * qy - qz * qx))))
                    pose.update(z=-odometry.z, roll=roll, pitch=pitch, q=(w, qx, qy, qz))
                tel["pose"] = pose
                tel["pose_source"] = "device-estimate"
                tel["pose_t_us"] = int(odometry.time_usec)
                tel["stream"]["pose_age_ms"] = self._pose_age_ms(tel["pose_t_us"])
        imu = self._get("SCALED_IMU", now)
        if imu is not None:
            tel["imu_sample"] = (imu.time_boot_ms * 1000,
                                 (imu.xacc / 1000, -imu.yacc / 1000, -imu.zacc / 1000),
                                 math.hypot(imu.xgyro, imu.ygyro, imu.zgyro) / 1000)
            tel["accel_x_g"] = imu.xacc / 1000.0   # FRD x forward, same sign as the robot's forward
        power = self._get("OPENMBOT_POWER", now, POWER_STALE_S)
        if power is not None:
            tel["power"] = power_state.decode(power)
        tel.update(self.battery_snapshot(now, power=tel["power"] or {}))
        distance = self._get("DISTANCE_SENSOR", now)
        if distance is not None:
            tel["range_m"] = distance.current_distance / 100.0
            tel["range_device_ms"] = distance.time_boot_ms
        state = self._get("OPENMBOT_STATE", now)
        if state is not None:
            if state.flags & 8:
                tel["yaw_gyro"] = -state.yaw_gyro
                if attitude is not None and math.isfinite(attitude.yawspeed):
                    tel["gyro_z"] = -attitude.yawspeed   # counter-clockwise rad/s; zero rates from an invalid gyro are not used
            if state.flags & 4:
                raw = [int(v) for v in state.colour]
                tel["colors_raw"] = raw
                tel["color_report_ms"] = int(state.time_boot_ms)
                tel["color_light"] = int(state.quad_light)
                # The four raw bytes are not mapped to colours yet: shown as grey levels, unverified.
                tel["colors"] = [(v, v, v) for v in raw]
            tel["stuck"] = "lifted" if state.flags & 64 else "stuck" if state.flags & 32 else "ok"
            code = state.stop_reason
            tel["stop_code"] = code
            tel["stop_reason"] = STOP_REASONS[code] if code < len(STOP_REASONS) else str(code)
        post = self._get("OPENMBOT_POST", now, POST_STALE_S)
        if post is not None:
            tel["post"] = decode_post(post)
        present = self._get("OPENMBOT_PRESENTATION", now)
        if present is not None:
            if present.flags & 1:
                scale = min(100, present.brightness) / 100.0
                tel["led"] = [round(v * scale) for v in present.led_rgb]
            if present.flags & 2:
                tel["eyes"] = list(present.eyes)
            tel["screen_counter"] = present.screen_counter
            tel["sound"] = {"counter": present.sound_counter, "kind": present.sound_kind,
                            "hz": present.sound_a, "ms": present.sound_b}
        return tel
