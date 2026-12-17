"""Connection state and debug info shared by the OpenMBot host applications.

LinkDiagnostics wraps a robot handle (or None for a simulated session) and tracks
connection state, request round-trip time, sensor sample age, a cheap 1 Hz link
status/battery poll, command refusals and the last error -- without adding robot
traffic on the hot path. snapshot() returns a plain, JSON-serialisable dict.

The class is pure Python and unit-testable with a fake robot: pass any callable as
``clock`` (default ``time.monotonic``) and drive ``tick()``/``note_request()`` from
the caller's own sampling loop; polling of link status is throttled to 1 Hz by the
diagnostics object itself, never by a background thread.
"""

from collections import deque
from contextlib import nullcontext
import threading
import time

CONNECTING = "connecting"
CONNECTED = "connected"
RECONNECTING = "reconnecting"
DISCONNECTED = "disconnected"
SIM = "sim"

RTT_WINDOW_S = 10.0  # "max over the last 10 s"
EWMA_ALPHA = 0.2     # smoothing factor for the EWMA round-trip time


class LinkDiagnostics:
    """Track connection state and cheap debug info around one robot handle.

    ``robot_or_none`` may be a NativeRobot, a reconnecting wrapper exposing public
    ``status()``/``battery_state()``, or None for a simulated session (state "sim").
    A MavlinkRobot has no Link status calls: connection state, RTT and sample age still work, the
    status poll (uptime, free memory, battery percent) is skipped; the MAVLink battery voltage is
    published by the dashboard on /status instead.
    A NativeRobot is exposed through its private ``_client`` LinkClient (status /
    battery_state) under the robot's own lock.
    """

    def __init__(self, robot_or_none, *, host=None, clock=time.monotonic,
                 poll_interval_s=1.0):
        self._robot = robot_or_none
        self._host = host
        self._clock = clock
        self._poll_interval_s = float(poll_interval_s)
        self._lock = threading.Lock()
        # A provided robot has not finished a session yet: start "connecting"
        # until note_connected(); None means a simulated run with no Link at all.
        self.state = CONNECTING if robot_or_none is not None else SIM
        self._connected_monotonic = None
        self._connected_epoch = None
        self._reconnects = 0
        self._last_error = ""
        self._last_error_at = None
        self._rtts = deque()          # (monotonic t, rtt in seconds), last 10 s
        self._rtt_ewma_s = None
        self._refusals = 0
        self._battery_percent = None
        self._gc_free_bytes = None
        self._uptime_s = None
        self._sample_age_s = None
        self._last_poll = self._clock()  # first poll one interval after construction

    # -- state reporting -----------------------------------------------------

    def note_connected(self):
        """Record a (re)established Link session."""
        with self._lock:
            if self.state in (RECONNECTING, DISCONNECTED):
                self._reconnects += 1
            now = self._clock()
            self.state = CONNECTED
            self._connected_monotonic = now
            self._connected_epoch = time.time()

    def note_error(self, text):
        """Record a failed request; the session is treated as reconnecting."""
        with self._lock:
            self._last_error = str(text)
            self._last_error_at = self._clock()
            if self.state != SIM:
                self.state = RECONNECTING

    def note_disconnected(self, text=""):
        """Record an explicit disconnect (e.g. robot.close() for good)."""
        with self._lock:
            if text:
                self._last_error = str(text)
                self._last_error_at = self._clock()
            if self.state != SIM:
                self.state = DISCONNECTED

    def note_refusal(self):
        """Count one command the robot refused."""
        with self._lock:
            self._refusals += 1

    # -- hot-path instrumentation --------------------------------------------

    def note_request(self, start, end, sample=None):
        """Record one successful robot call: round-trip time, sample age, then tick()."""
        rtt_s = max(0.0, float(end) - float(start))
        age_s = None
        if sample is not None and getattr(sample, "timestamp_s", None) is not None:
            age_s = max(0.0, self._clock() - float(sample.timestamp_s))
        with self._lock:
            self._rtts.append((float(end), rtt_s))
            self._prune_rtts_locked(float(end))
            self._rtt_ewma_s = rtt_s if self._rtt_ewma_s is None \
                else EWMA_ALPHA * rtt_s + (1.0 - EWMA_ALPHA) * self._rtt_ewma_s
            if age_s is not None:
                self._sample_age_s = age_s
            self.tick_locked(float(end))
        # tick_locked never touches the robot outside the caller's sampling thread.

    # -- throttled status poll -------------------------------------------------

    def tick(self):
        """Run the 1 Hz status poll when due (call once per sampling iteration)."""
        now = self._clock()
        with self._lock:
            self.tick_locked(now)

    def tick_locked(self, now):
        """Status poll inside an already-held lock (used by note_request/tick)."""
        if self._robot is None or self.state == SIM:
            return
        if self._last_poll is not None and now - self._last_poll < self._poll_interval_s:
            return
        self._last_poll = now
        self._prune_rtts_locked(now)
        try:
            self._poll_status()
        except Exception as error:  # a failed poll is debug info, not a state change
            self._last_error = f"{type(error).__name__}: {error}"
            self._last_error_at = now

    def _poll_status(self):
        """Cheap link status() + battery_state() via public methods or _client."""
        robot = self._robot
        client = None
        lock = nullcontext()
        if callable(getattr(robot, "status", None)) \
                and callable(getattr(robot, "battery_state", None)):
            client = robot
        else:
            inner = getattr(robot, "_client", None)
            if inner is not None and callable(getattr(inner, "status", None)) \
                    and callable(getattr(inner, "battery_state", None)):
                client = inner
                robot_lock = getattr(robot, "_lock", None)
                if robot_lock is not None:
                    lock = robot_lock
        if client is None:
            return
        with lock:
            status = client.status()
            battery = client.battery_state()
        if isinstance(status, dict):
            if status.get("ticks_ms") is not None:
                self._uptime_s = status["ticks_ms"] / 1000.0
            self._gc_free_bytes = status.get("gc_free_bytes")
        if isinstance(battery, dict):
            self._battery_percent = battery.get("battery_percent")

    def note_battery(self, percent):
        """Record a battery level from a source without a Link session (the simulator)."""
        with self._lock:
            self._battery_percent = percent

    def _prune_rtts_locked(self, now):
        cutoff = now - RTT_WINDOW_S
        while self._rtts and self._rtts[0][0] < cutoff:
            self._rtts.popleft()

    # -- snapshot ---------------------------------------------------------------

    def snapshot(self):
        """Plain, JSON-serialisable dict of everything a debug view needs."""
        now = self._clock()
        with self._lock:
            self._prune_rtts_locked(now)
            rtt_max_s = max((rtt for _, rtt in self._rtts), default=None)
            return {
                "state": self.state,
                "host": self._host,
                "connected_since": self._connected_epoch,
                "connected_for_s": None if self._connected_monotonic is None
                else round(now - self._connected_monotonic, 1),
                "reconnects": self._reconnects,
                "last_error": self._last_error,
                "last_error_age_s": None if self._last_error_at is None
                else round(now - self._last_error_at, 1),
                "rtt_ms": None if self._rtt_ewma_s is None else round(self._rtt_ewma_s * 1000.0, 1),
                "rtt_max_ms": None if rtt_max_s is None else round(rtt_max_s * 1000.0, 1),
                "sample_age_ms": None if self._sample_age_s is None else round(self._sample_age_s * 1000.0, 1),
                "refusals": self._refusals,
                "battery_percent": self._battery_percent,
                "gc_free_bytes": self._gc_free_bytes,
                "uptime_s": self._uptime_s,
            }
