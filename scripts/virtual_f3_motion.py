"""Synthetic F3 motion and sensor exchanges for the in-memory robot fixture."""

from itertools import count
import struct

from openmbot import SensorSample
from openmbot.f3 import F3Session, _encode, _FrameDecoder
from openmbot.virtual_serial import VirtualSerial


HEADER = struct.Struct("<8sHc")
VELOCITY = struct.Struct("<ddd")
DRIVE, READ, STOP, SENSE = b"D", b"R", b"S", b"T"
_SENSOR_SAMPLE = struct.Struct("<ddH")
_MISSING_RANGE = 0xFFFF
_SENSOR_DELAY_S = 0.001


def request_body(frame):
    body, = _FrameDecoder(max_body_bytes=HEADER.size + VELOCITY.size).feed(frame)
    return body


def exchange(session, body):
    reply = session.exchange(body, reply_prefix=body[:HEADER.size], max_reply_body_bytes=32)
    return reply[HEADER.size:]


class _LoopbackClient:
    def __init__(self, session, *, first_id, clock):
        self._session = session
        self._ids = count(first_id)
        self._clock = clock

    def _request(self, operation, payload=b""):
        return exchange(self._session, HEADER.pack(b"fixture:", next(self._ids), operation) + payload)

    def _command(self, operation, payload=b""):
        result = self._request(operation, payload)
        if result != b"ack":
            raise RuntimeError(result.decode("ascii"))

    def read_sensors(self):
        left, right, range_mm = _SENSOR_SAMPLE.unpack(self._request(SENSE))
        distance = None if range_mm == _MISSING_RANGE else range_mm / 1000
        return SensorSample(left, right, distance, self._clock(), "host_receipt")

    def command_velocity(self, linear_mps, angular_rps, duration_s):
        self._command(DRIVE, VELOCITY.pack(linear_mps, angular_rps, duration_s))

    def stop(self):
        self._command(STOP)


class MotionFixture:
    """Drive only the supplied simulator model over VirtualSerial."""

    def __init__(self, model):
        self.robot = model
        self.writes = []
        self.accepted_drives = []
        self.armed_port = None
        self.latest_motion_id = -1

    def connect(self, peer=None, *, first_id=1):
        port = VirtualSerial(self.peer if peer is None else peer)
        session = F3Session(port, clock=port.monotonic)
        return port, session, _LoopbackClient(session, first_id=first_id, clock=port.monotonic)

    def peer(self, frame, port, *, reply_delay_s=0.0):
        self.writes.append(frame)
        body = request_body(frame)
        domain, request_id, operation = HEADER.unpack_from(body)
        payload = body[HEADER.size:]
        if domain != b"fixture:" or operation not in (DRIVE, READ, STOP, SENSE):
            raise ValueError("Invalid synthetic F3 motion request")
        if operation != DRIVE and payload:
            raise ValueError("Unexpected payload in synthetic F3 motion request")

        if operation == SENSE:
            sample = self.robot.read_sensors()
            range_mm = _MISSING_RANGE if sample.range_m is None else round(sample.range_m * 1000)
            result = _SENSOR_SAMPLE.pack(sample.left_encoder_rad, sample.right_encoder_rad, range_mm)
            reply_delay_s += _SENSOR_DELAY_S
        elif operation == READ:
            result = f"{self.robot.read().x_m:.3f}".encode("ascii")
        elif operation == STOP:
            self.robot.stop()
            if port is self.armed_port:
                self.latest_motion_id = max(self.latest_motion_id, request_id)
            result = b"ack"
        elif port is not self.armed_port:
            result = b"disarmed"
        elif request_id <= self.latest_motion_id:
            result = b"stale"
        else:
            self.robot.command_velocity(*VELOCITY.unpack(payload))
            self.latest_motion_id = request_id
            self.accepted_drives.append(request_id)
            result = b"ack"
        port.queue_rx(_encode(body[:HEADER.size] + result), delay_s=reply_delay_s)
