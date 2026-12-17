"""Cheap JSON-lines debug log for hardware sessions (teleop_web.py --debug-log FILE).

log() only timestamps and enqueues; a writer thread formats and writes. Every line is one JSON object with
"t" (host monotonic seconds), "wall" (host epoch seconds) and "kind". MAVLink messages passed as msg= are
summarised in the writer thread (msg = type name, time_boot_ms / time_usec, scalar fields). A full queue drops lines
and counts them ("dropped" in the final line) instead of ever blocking the control loop.
"""

import json
import math
import queue
import threading
import time

SUMMARY_SKIP = {"mavpackettype"}


def summarize(message, max_items=8):
    """MAVLink message -> {'type', 'src', 'time_boot_ms'?, key fields}; arrays are truncated, NaN becomes None."""
    try:
        fields = message.to_dict()
    except Exception:
        return {"msg": message.get_type()}
    out = {"msg": message.get_type(), "src": message.get_srcSystem()}
    for key, value in fields.items():
        if key in SUMMARY_SKIP:
            continue
        if isinstance(value, (list, tuple)):
            value = [_clean(v) for v in value[:max_items]]
        elif isinstance(value, (bytes, bytearray)):
            value = bytes(value).split(b"\0")[0].decode("ascii", "replace")
        else:
            value = _clean(value)
        out[key] = value
    return out


def _clean(value):
    if isinstance(value, float):
        return round(value, 5) if math.isfinite(value) else None
    return value


class DebugLog:
    def __init__(self, path, maxsize=20000, clock=time.monotonic):
        self._clock = clock
        self._queue = queue.Queue(maxsize=maxsize)
        self.dropped = 0
        self._file = open(path, "w", buffering=1)
        self._thread = threading.Thread(target=self._run, name="debug-log", daemon=True)
        self._thread.start()

    def log(self, kind, **fields):
        item = (self._clock(), time.time(), kind, fields)
        try:
            self._queue.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    __call__ = log

    def _run(self):
        while True:
            item = self._queue.get()
            if item is None:
                return
            t, wall, kind, fields = item
            record = {"t": round(t, 4), "wall": round(wall, 3), "kind": kind}
            message = fields.pop("msg", None)
            if message is not None:
                record.update(summarize(message))
            record.update(fields)
            try:
                self._file.write(json.dumps(record, separators=(",", ":"), default=str) + "\n")
            except (OSError, ValueError):
                return

    def close(self):
        self.log("close", dropped=self.dropped)
        self._queue.put(None)
        self._thread.join(2.0)
        self._file.close()
