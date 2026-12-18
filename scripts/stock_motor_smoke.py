"""Run one supervised, timed motor pulse on the raised stock mBot2."""

import argparse
import json
from math import isfinite
from time import monotonic, sleep

from openmbot.stock import _read_value
from openmbot.stock_robot import StockRobot


_FIRMWARE = "44.01.011"
_STATE = b"(mbot2.EM_get_angle(1),mbot2.EM_get_angle(2),mbot2.EM_get_speed(1),mbot2.EM_get_speed(2))"
_PULSE = b"(mbot2.forward(15,0.3),1)[1]"
_STOP = b'(mbot2.EM_stop("all"),1)[1]'


def report(event, **fields):
    print(json.dumps({"event": event, **fields}), flush=True)


def run_pulse(robot):
    version = robot.read_firmware_version()
    if version != _FIRMWARE:
        raise ValueError(f"bench pulse was verified on stock firmware {_FIRMWARE}, found {version}")

    session = robot._session
    session._timeout = 1.15

    def read(request):
        return _read_value(session, request, request_id=robot._next_request_id(), reply_limit=128)

    def state():
        raw = read(_STATE)
        if type(raw) not in (tuple, list) or len(raw) != 4 or any(
            type(value) not in (int, float) or not isfinite(value) for value in raw
        ):
            raise ValueError("invalid encoder angle or speed reply")
        left_deg, right_deg, left_rpm, right_rpm = raw
        return [left_deg, -right_deg, left_rpm, -right_rpm]

    before = [state() for _ in range(3)]
    report("baseline", version=version, angles_and_rpm=before)
    if any(sample != before[0] or max(map(abs, sample[2:])) > 1 for sample in before):
        raise RuntimeError("wheels must be stationary before the pulse")

    started = monotonic()
    report("pulse", rpm=15, duration_s=0.3)
    try:
        acknowledgement = read(_PULSE)
        if type(acknowledgement) is not int or acknowledgement != 1:
            raise RuntimeError("unexpected pulse acknowledgement")
        report("returned", elapsed_s=round(monotonic() - started, 3))

        after = []
        for _ in range(3):
            value = state()
            after.append(value)
            elapsed = monotonic() - started
            report("sample", elapsed_s=round(elapsed, 3), angles_and_rpm=value)
            if elapsed >= 0.8 and max(map(abs, value[2:])) > 2:
                raise RuntimeError("wheel speed persisted past the planned pulse")
            sleep(0.13)
        if max(map(abs, after[-1][2:])) > 1 or after[-1][:2] != after[-2][:2]:
            raise RuntimeError("the final two samples must show stationary wheels")
        turn = [end - initial for end, initial in zip(after[-1][:2], before[-1][:2])]
        if min(turn) <= 0:
            raise RuntimeError(f"both wheels must advance during the pulse, measured {turn}")
        report("result", forward_degrees=turn, stationary_at_end=True, host_stop_sent=False)
    except (Exception, KeyboardInterrupt):
        report("abort", operator_action="Turn off chassis power if either wheel is moving")
        if session._port is not None:
            try:
                read(_STOP)
            except (OSError, ValueError):
                pass
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="exclusive local USB serial device")
    args = parser.parse_args()
    with StockRobot.connect_usb(args.port, timeout_s=10, startup_timeout_s=13, boot_wait_s=4) as robot:
        run_pulse(robot)


if __name__ == "__main__":
    main()
