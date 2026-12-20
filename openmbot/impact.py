"""Passive impact detection from timestamped, calibrated body accelerometer samples."""

from collections import deque
from dataclasses import dataclass
import math
from statistics import median


ATTITUDE_VALID = 1 << 0
WHEEL_FRESH = 1 << 1
IMU_CLIPPED = 1 << 2

_START_G = 0.30
_PEAK_G = 1.20
_MAX_PULSE_US = 90_000
_MAX_SAMPLE_GAP_US = 250_000
_MAX_WHEEL_AGE_US = 160_000
_DEBOUNCE_US = 400_000
_WHEEL_HOLD_US = 500_000
_AUDIO_WINDOW_US = 80_000
_MAX_AUDIO_UNCERTAINTY_US = 20_000


@dataclass(frozen=True)
class ImpactEvent:
    onset_us: int
    detected_us: int
    peak_g: float
    horizontal_g: float
    vertical_g: float
    clipped: bool
    audio_confirmed: bool
    wheel_hold_until_us: int | None


@dataclass
class _Pulse:
    onset_us: int
    last_us: int
    peak_g: float
    horizontal_g: float
    vertical_g: float
    clipped: bool
    count: int = 1


class ImpactDetector:
    """Process samples in order from one device clock. Reset on a new recording or clock epoch.

    Accelerometer readings are signed raw counts with a known scale. The optional
    attitude vector is unit gravity in Q14. Wheel velocity is mm/s. A hit can
    mark wheel travel suspect for 0.5 s, starting at detection.
    """

    def __init__(self, accel_counts_per_g: float):
        if not math.isfinite(accel_counts_per_g) or accel_counts_per_g <= 0:
            raise ValueError("accelerometer scale must be finite and positive")
        self._scale = accel_counts_per_g
        self.reset()

    def reset(self):
        self._time_us = None
        self._gravity = None
        self._baseline = deque(maxlen=7)
        self._wheel_time_us = None
        self._wheel_speed = 0.0
        self._pulse = None
        self._last_detection_us = None
        self._wheel_hold = None
        self._audio = deque(maxlen=8)

    def observe_audio(self, onset_us: int, uncertainty_us: int):
        """Add a burst already aligned to the IMU clock by the caller.

        Audio can corroborate an IMU event. The entire time-uncertainty interval
        must fit near the onset and be available by the IMU detection time.
        """
        if not isinstance(onset_us, int) or not isinstance(uncertainty_us, int):
            raise ValueError("audio time and uncertainty must be integer microseconds")
        if not 0 <= uncertainty_us <= _MAX_AUDIO_UNCERTAINTY_US:
            raise ValueError("audio uncertainty must be at most 20 ms")
        self._audio.append((onset_us, uncertainty_us))

    def wheel_trusted(self, t_us: int) -> bool:
        """Whether the latest confirmed impact permits using wheel travel at this time."""
        return self._wheel_hold is None or not self._wheel_hold[0] <= t_us < self._wheel_hold[1]

    def _moving(self, t_us):
        return (self._wheel_time_us is not None
                and t_us - self._wheel_time_us <= _MAX_WHEEL_AGE_US
                and self._wheel_speed >= 30.0)

    def update(self, t_us: int, accel, *, up=None, flags: int = 0, wheel_mm_s=None) -> ImpactEvent | None:
        """Return a confirmed impact when its pulse falls back below the trigger."""
        if self._time_us is not None and t_us <= self._time_us:
            return None
        gap_us = 0 if self._time_us is None else t_us - self._time_us
        self._time_us = t_us
        if gap_us > _MAX_SAMPLE_GAP_US:
            self._pulse = None
            self._gravity = None
            self._baseline.clear()

        if flags & WHEEL_FRESH and wheel_mm_s is not None and math.isfinite(wheel_mm_s):
            speed = abs(wheel_mm_s)
            if self._wheel_time_us is None or t_us - self._wheel_time_us > _MAX_WHEEL_AGE_US:
                self._wheel_speed = speed
            else:
                self._wheel_speed += 0.2 * (speed - self._wheel_speed)
            self._wheel_time_us = t_us

        x, y, z = (int(value) for value in accel)
        a = (x / self._scale, y / self._scale, z / self._scale)
        if flags & ATTITUDE_VALID and up is not None and math.hypot(*up) >= 8192:
            self._gravity = tuple(value / 16384.0 for value in up)
        elif self._gravity is None:
            self._gravity = a
        else:
            alpha = gap_us / 1_000_000.0
            self._gravity = tuple(g + alpha * (value - g) for value, g in zip(a, self._gravity))
        residual = tuple(value - g for value, g in zip(a, self._gravity))
        norm = math.hypot(*self._gravity)
        vertical = abs(sum(value * g for value, g in zip(residual, self._gravity))) / norm if norm else 0.0
        horizontal = math.sqrt(max(0.0, sum(value * value for value in residual) - vertical * vertical))
        clipped = bool(flags & IMU_CLIPPED) or min(x, y, z) <= -32768 or max(x, y, z) >= 32767

        self._baseline.append(horizontal)
        peak = horizontal - (median(self._baseline) if len(self._baseline) == self._baseline.maxlen else 0.0)
        pulse = self._pulse
        if pulse is None:
            if peak >= _START_G:
                self._pulse = _Pulse(t_us, t_us, peak, horizontal, vertical, clipped)
            return None
        if peak >= _START_G * 0.5:
            pulse.last_us = t_us
            pulse.peak_g = max(pulse.peak_g, peak)
            pulse.horizontal_g = max(pulse.horizontal_g, horizontal)
            pulse.vertical_g = max(pulse.vertical_g, vertical)
            pulse.clipped |= clipped
            pulse.count += 1
            return None
        self._pulse = None
        return self._confirm(pulse, t_us)

    def _confirm(self, pulse, t_us):
        moving = self._moving(t_us)
        threshold = _PEAK_G if moving else _PEAK_G * 2.0
        if (pulse.count < 2 or pulse.peak_g < threshold
                or pulse.last_us - pulse.onset_us >= _MAX_PULSE_US
                or pulse.vertical_g > pulse.horizontal_g):
            return None
        if self._last_detection_us is not None and t_us - self._last_detection_us < _DEBOUNCE_US:
            return None
        self._last_detection_us = t_us
        until = None
        if moving:
            until = t_us + _WHEEL_HOLD_US
            start = t_us if self.wheel_trusted(t_us) else self._wheel_hold[0]
            self._wheel_hold = (start, until)
        audio_confirmed = any(
            abs(onset - pulse.onset_us) + uncertainty <= _AUDIO_WINDOW_US
            and onset + uncertainty <= t_us
            for onset, uncertainty in self._audio
        )
        return ImpactEvent(pulse.onset_us, t_us, pulse.peak_g, pulse.horizontal_g,
                           pulse.vertical_g, pulse.clipped, audio_confirmed, until)
