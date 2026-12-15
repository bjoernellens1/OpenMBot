"""Device-to-host clock estimator (docs/TIMING.md).

NTP-style: every exchange gives the host send/receive times (t0, t3) and the device receive/transmit
times (t1, t2). The offset sample is ``((t1 - t0) + (t2 - t3)) / 2`` (device minus host) with round
trip ``(t3 - t0) - (t2 - t1)``. Samples with a large round trip carry large asymmetry error, so over a
sliding window only the lowest-RTT quarter is kept and a least-squares line (offset + drift) is fitted
through those. Pure Python, no dependencies, allocation bounded by the window.
"""

from collections import deque
from math import sqrt


class ClockSync:
    """Map device microseconds to host seconds (and back) with offset and drift."""

    def __init__(self, window: int = 64, keep_fraction: float = 0.25, min_samples: int = 3):
        if window < 4 or not 0 < keep_fraction <= 1:
            raise ValueError("invalid window or keep fraction")
        self._samples = deque(maxlen=window)  # (host_mid_s, offset_s, rtt_s)
        self._keep = keep_fraction
        self._min = min_samples
        self._fit = None  # (host_ref_s, offset_at_ref_s, drift, residual_rms_s)
        self.best_rtt_s = None
        self._last_send_s = self._last_device_s = self._epoch_start_s = None
        self.restarts = 0  # device clock restarts seen (reboots): lets other readers of device time drop their state

    def add(self, host_send_s, host_recv_s, device_rx_us, device_tx_us):
        """Add one exchange (host times in seconds, device times in microseconds)."""
        t0, t3 = host_send_s, host_recv_s
        t1, t2 = device_rx_us * 1e-6, device_tx_us * 1e-6
        rtt = (t3 - t0) - (t2 - t1)
        if rtt < 0 or (self._epoch_start_s is not None and t0 < self._epoch_start_s):
            return False
        if self._last_send_s is None or t0 > self._last_send_s:
            if self._last_device_s is not None and t1 < self._last_device_s - 1.0:
                # The device clock restarted. Mixing old and new points creates a
                # fictitious drift and can make a fresh sensor reading look stale.
                self._samples.clear()
                self.best_rtt_s = None
                self._epoch_start_s = t0
                self.restarts += 1
            self._last_send_s, self._last_device_s = t0, t1
        offset = ((t1 - t0) + (t2 - t3)) / 2  # device_time - host_time at the exchange midpoint
        self._samples.append(((t0 + t3) / 2, offset, rtt))
        self._refit()
        return True

    def device_stamp_possible(self, device_us, host_s):
        """Reject timestamps from a prior boot that are in the current device's future."""
        if self._last_send_s is None:
            return True
        elapsed = max(0.0, host_s - self._last_send_s)
        # The device sample was taken after host_send_s. Add margin for clock drift and timestamp noise.
        return device_us * 1e-6 <= self._last_device_s + elapsed * 1.001 + 1.0

    def _refit(self):
        count = len(self._samples)
        if count < self._min:
            self._fit = None
            return
        ranked = sorted(self._samples, key=lambda sample: sample[2])
        kept = ranked[:max(self._min, int(count * self._keep))]
        self.best_rtt_s = kept[0][2]
        mean_t = sum(s[0] for s in kept) / len(kept)
        mean_o = sum(s[1] for s in kept) / len(kept)
        sxx = sum((s[0] - mean_t) ** 2 for s in kept)
        # Drift needs a time spread; with a short baseline the slope is noise, so hold it at zero.
        span = max(s[0] for s in kept) - min(s[0] for s in kept)
        drift = sum((s[0] - mean_t) * (s[1] - mean_o) for s in kept) / sxx if sxx > 0 and span >= 2.0 else 0.0
        residual = sqrt(sum((s[1] - (mean_o + drift * (s[0] - mean_t))) ** 2 for s in kept) / len(kept))
        self._fit = (mean_t, mean_o, drift, residual)

    @property
    def ready(self):
        return self._fit is not None

    @property
    def offset_s(self):
        """Device minus host clock at the fit reference time."""
        return self._fit[1] if self._fit else None

    @property
    def drift_ppm(self):
        return self._fit[2] * 1e6 if self._fit else None

    @property
    def residual_s(self):
        """RMS of the kept samples around the fit: the achievable stamp jitter."""
        return self._fit[3] if self._fit else None

    def offset_at(self, host_s):
        ref, offset, drift, _ = self._fit
        return offset + drift * (host_s - ref)

    def device_to_host(self, device_us):
        """Host time (seconds on the host clock) of a device timestamp in microseconds."""
        if self._fit is None:
            raise RuntimeError("clock not synchronised")
        device_s = device_us * 1e-6
        ref, offset, drift, _ = self._fit
        # device = host + offset + drift * (host - ref)  ->  solve for host
        return (device_s - offset + drift * ref) / (1.0 + drift)

    def host_to_device_us(self, host_s):
        if self._fit is None:
            raise RuntimeError("clock not synchronised")
        return (host_s + self.offset_at(host_s)) * 1e6
