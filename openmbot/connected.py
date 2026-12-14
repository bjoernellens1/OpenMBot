"""Read-only Connected telemetry shared by MicroPython and the host fixture."""

import struct


VERSION = 1
PROBE, PROBE_REPLY, STATE, EVENT = range(1, 5)
HEADER = "<BBQQQQ"
STATE_FIELDS = "<4I4i4HB"
EVENT_FIELDS = "<BB"
_TIMES = "<QQ"
_SIZES = {
    PROBE: 0,
    PROBE_REPLY: struct.calcsize(_TIMES),
    STATE: struct.calcsize(STATE_FIELDS),
    EVENT: struct.calcsize(EVENT_FIELDS),
}
_HEADER_SIZE = struct.calcsize(HEADER)
_SYNC_US = 500_000
_PROBE_LIMIT_US = 250_000
_PROOF_US = 2_000_000
_FRESH_US = 250_000
_PPM = 1_000_000
_DRIFT_PPM = 200


def _margin_us(elapsed_us):
    return 2 + (elapsed_us * _DRIFT_PPM + _PPM - 1) // _PPM


class Peer:
    """Track one encrypted peer session and bound its clock offset."""

    def __init__(self, new_epoch):
        self._new_epoch = new_epoch
        self.expired_proofs = 0
        self.reset()

    def reset(self):
        epoch = self._new_epoch()
        if not 0 < epoch < 2**64 or epoch == getattr(self, "epoch", None):
            raise ValueError("the Connected session needs a fresh nonzero epoch")
        self.epoch = epoch
        self._sequence = 0
        self._next_probe = 0
        self._pending = None
        self.remote = 0
        self._proof = None
        self._received = {STATE: 0, EVENT: 0}

    def _pack(self, kind, now, remote, sequence, payload=b""):
        return struct.pack(HEADER, VERSION, kind, self.epoch, remote, sequence, now) + payload

    def _next(self):
        self._sequence += 1
        return self._sequence

    def _expire(self, now):
        if self._proof is not None and now - self._proof[0] >= _PROOF_US:
            self.reset()
            self.expired_proofs += 1

    def probe(self, now):
        self._expire(now)
        if now < self._next_probe:
            return None
        self._next_probe = now + _SYNC_US
        sequence = self._next()
        self._pending = sequence, now
        return self._pack(PROBE, now, 0, sequence)

    def offset_bounds(self, now):
        """Return the lower and upper remote-minus-local offsets in microseconds."""
        if self._proof is None:
            return None
        start, lower, upper = self._proof
        elapsed = now - start
        if elapsed >= _PROOF_US:
            return None
        padding = _margin_us(elapsed)
        return lower - padding, upper + padding

    def outgoing(self, kind, now, payload, *, captured=None):
        self._expire(now)
        if kind not in (STATE, EVENT) or len(payload) != _SIZES[kind]:
            raise ValueError("expected a Connected telemetry state or event")
        if not self.remote:
            return None
        return self._pack(kind, now if captured is None else captured, self.remote, self._next(), payload)

    def receive(self, data, now):
        """Consume authenticated radio input. Return (reply, update, decision)."""
        self._expire(now)
        if len(data) < _HEADER_SIZE:
            return None, None, "malformed"
        version, kind, source, target, sequence, sent = struct.unpack_from(HEADER, data)
        if (version != VERSION or not source or not sequence or kind not in _SIZES
                or len(data) != _HEADER_SIZE + _SIZES[kind]):
            return None, None, "malformed"
        if kind == PROBE and not target:
            reply = self._pack(PROBE_REPLY, now, source, sequence, struct.pack(_TIMES, sent, now))
            return reply, None, "probe"
        if target != self.epoch:
            return None, None, "session"
        if kind == PROBE_REPLY:
            return None, None, self._confirm(data, now, source, sequence, sent)
        if kind == PROBE or source != self.remote or self._proof is None:
            return None, None, "session"
        if sequence <= self._received[kind]:
            return None, None, "repeated_or_reordered"
        lower, upper = self.offset_bounds(now)
        remote_age_lo, remote_age_hi = now - sent + lower, now - sent + upper
        if remote_age_hi < 0:
            return None, None, "stale"
        # The offset at receipt gives elapsed time on the peer clock.
        # Convert the entire interval, including time before the latest proof.
        slow_rate = _PPM - _DRIFT_PPM
        age_hi = (remote_age_hi * _PPM + slow_rate - 1) // slow_rate
        if age_hi > _FRESH_US:
            return None, None, "stale"
        age_lo = max(0, remote_age_lo) * _PPM // (_PPM + _DRIFT_PPM)
        fields = STATE_FIELDS if kind == STATE else EVENT_FIELDS
        decoded = struct.unpack_from(fields, data, _HEADER_SIZE)
        self._received[kind] = sequence
        return None, (kind, sequence, sent, decoded, (age_lo, age_hi)), "accepted"

    def _confirm(self, data, now, source, sequence, sent):
        original, receipt = struct.unpack_from(_TIMES, data, _HEADER_SIZE)
        if self._pending != (sequence, original):
            return "unmatched_probe"
        elapsed = now - original
        lower = sent - now
        upper = receipt - original
        if elapsed < 0 or elapsed > _PROBE_LIMIT_US or sent < receipt or lower > upper + _margin_us(elapsed):
            return "clock"
        self._pending = None
        if self.remote != source:
            self._received[STATE] = self._received[EVENT] = 0
        self.remote = source
        self._proof = original, lower, upper
        return "synchronized"


class Telemetry:
    """Schedule a local sampler and one encrypted peer at 10, 20 or 50 Hz."""

    def __init__(self, peer, rate):
        if rate not in (10, 20, 50):
            raise ValueError("Connected rate must be 10, 20 or 50 Hz")
        self.peer = peer
        self.period_us = 1_000_000 // rate
        self.due = None
        self._flags = None
        self._unsent_event = None
        self.skipped = 0

    def publish(self, now, snapshot, observer=None):
        """Return a sync request and telemetry packets due at this tick."""
        probe = self.peer.probe(now)
        if self.due is not None and now < self.due:
            return probe, None, None
        if self.due is None:
            self.due = now
        missed = (now - self.due) // self.period_us
        self.skipped += missed
        self.due += (missed + 1) * self.period_us
        stamp, sequences, values, ages, flags = snapshot()
        data = struct.pack(STATE_FIELDS, *sequences, *values, *ages, flags)
        state = self.peer.outgoing(STATE, stamp, data)
        if self._flags is not None and flags != self._flags:
            self._unsent_event = self._flags, flags, stamp
            if observer is not None:
                body = struct.pack(EVENT_FIELDS, self._flags, flags)
                observer(self.peer._pack(EVENT, stamp, 0, self.peer._next(), body))
        self._flags = flags
        if observer is not None:
            observer(self.peer._pack(STATE, stamp, 0, self.peer._next(), data))
        event = None
        if self._unsent_event is not None:
            old, new, captured = self._unsent_event
            if stamp - captured > _FRESH_US:
                self._unsent_event = None
            else:
                event = self.peer.outgoing(EVENT, stamp, struct.pack(EVENT_FIELDS, old, new), captured=captured)
                if event is not None:
                    self._unsent_event = None
        return probe, state, event
