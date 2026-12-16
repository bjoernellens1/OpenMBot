"""Host decoding of the passive IMU contact detector's telemetry (docs/CONTACT.md "Telemetry").

The firmware (built with OPENMBOT_CONTACT=1) sends OPENMBOT_CONTACT_EVENT (id 42280) once when an event is new and repeats the latest
event about once a second for 10 s. `MavlinkRobot.contact_events()` returns each event once: deduplicated by (seq, time_us), with the
number of events lost before it (`missed_before`) and a boot counter that increments when the robot restarted (seq and device time go
back). The detector only reports; nothing in the robot's motion path reads it.
"""

from collections import deque
from typing import NamedTuple

MSG_ID_CONTACT_EVENT = 42280
DIRECTIONS = ("none", "front", "front_left", "front_right", "rear", "rear_left", "rear_right")
SONAR_STATES = ("absent", "stale", "near", "far", "na")
FLAG_CLIPPED, FLAG_AFTER_LIFT = 1, 2


class ContactEvent(NamedTuple):
    time_us: int          # device clock at the pulse onset
    seq: int              # events since the robot booted
    direction: str
    peak_decel: float     # m/s^2
    jerk: float           # m/s^3
    dv: float             # m/s lost in the pulse (a lower bound when `clipped`)
    confidence: float
    sonar_state: str      # "far" / "absent" = the sonar did not report what the robot hit
    sonar_range: float    # m, 0 = none
    speed: float          # m/s wheel speed before the pulse
    clipped: bool         # saturated accelerometer samples in or before the pulse
    after_lift: bool      # a lift/tilt hold ended less than 1 s before the detection
    flags: int
    boot: int             # 0 for the first robot boot seen, +1 per restart
    missed_before: int    # events of the same boot lost between the previous accepted event and this one
    receipt_s: float      # host clock when the first copy arrived
    host_s: object        # the onset on the host clock when the device clock is synchronised, else None


def decode(message, *, boot=0, missed_before=0, receipt_s=0.0, host_s=None) -> ContactEvent:
    """OPENMBOT_CONTACT_EVENT message -> ContactEvent."""
    d, s, f = int(message.direction), int(message.sonar_state), int(message.flags)
    return ContactEvent(
        int(message.time_us), int(message.seq), DIRECTIONS[d] if d < len(DIRECTIONS) else f"code {d}",
        float(message.peak_decel), float(message.jerk), float(message.dv), float(message.confidence),
        SONAR_STATES[s] if s < len(SONAR_STATES) else f"code {s}", float(message.sonar_range), float(message.speed),
        bool(f & FLAG_CLIPPED), bool(f & FLAG_AFTER_LIFT), f, boot, missed_before, receipt_s, host_s)


class EventTracker:
    """Keeps each event once. Not thread safe: the caller holds its lock.

    A message is a repeat when its (seq, time_us) was already accepted. A new one with a seq at or below the newest accepted and an older
    device time is a restart of the robot: the boot counter increments and the sequence starts over; `note_epoch()` (the device clock
    restarted, seen by the clock synchronisation) makes the next new message a restart regardless of its numbers.
    """

    RECENT = 64
    PENDING = 256

    def __init__(self):
        self._recent = deque(maxlen=self.RECENT)
        self._pending = deque(maxlen=self.PENDING)
        self._last_seq = 0
        self._last_time_us = -1
        self._boot = 0
        self._epoch_flag = False
        self.latest = None
        self.dropped = 0   # accepted events that were not read before the pending queue overflowed

    def note_epoch(self):
        self._epoch_flag = True

    def feed(self, message, receipt_s=0.0, host_s=None):
        """Returns the new ContactEvent, or None for a repeat."""
        key = (int(message.seq), int(message.time_us))
        if key in self._recent or key[0] == 0:
            return None
        seq, time_us = key
        missed = 0
        restarted = self._epoch_flag or (self._last_time_us >= 0 and seq <= self._last_seq and time_us < self._last_time_us)
        if restarted:
            if self._last_time_us >= 0:
                self._boot += 1
            self._last_seq = 0
        elif seq <= self._last_seq:
            # an older event of this boot that was not seen (reordered datagram): keep it, it lost nothing
            pass
        if seq > self._last_seq:
            missed = max(0, seq - self._last_seq - 1) if self._last_time_us >= 0 and not restarted else 0
            self._last_seq = seq
            self._last_time_us = time_us
        self._epoch_flag = False
        self._recent.append(key)
        event = decode(message, boot=self._boot, missed_before=missed, receipt_s=receipt_s, host_s=host_s)
        if len(self._pending) == self._pending.maxlen:
            self.dropped += 1
        self._pending.append(event)
        if self.latest is None or (event.boot, event.seq) >= (self.latest.boot, self.latest.seq):
            self.latest = event
        return event

    def take(self):
        """Events accepted since the last call, oldest first."""
        out = list(self._pending)
        self._pending.clear()
        return out
