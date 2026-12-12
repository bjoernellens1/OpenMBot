"""Run the simulator demo or make an explicit stock USB sensor read."""

import argparse
from dataclasses import asdict
import json

from . import Robot, StockRobot


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m openmbot", description=__doc__)
    parser.add_argument("--stock-port", metavar="DEVICE", help="read from one stock USB serial port")
    parser.add_argument("--timeout", type=float, metavar="SECONDS", help="stock exchange timeout (default 1)")
    parser.add_argument("--boot-wait", type=float, metavar="SECONDS", help="wait after opening a stock port")
    args = parser.parse_args(argv)
    if args.stock_port is None:
        if args.timeout is not None:
            parser.error("--timeout requires --stock-port")
        if args.boot_wait is not None:
            parser.error("--boot-wait requires --stock-port")
        with Robot.connect("sim") as robot:
            print("SIMULATION ONLY")
            print("Initial:", robot.read())
            robot.drive(linear_mps=0.1, angular_rps=0.0, duration_s=2.0)
            print("After finite motion:", robot.read())
        return 0

    timeout_s = 1.0 if args.timeout is None else args.timeout
    boot_wait_s = 0.0 if args.boot_wait is None else args.boot_wait
    try:
        with StockRobot.connect_usb(args.stock_port, timeout_s=timeout_s, boot_wait_s=boot_wait_s) as robot:
            version = robot.read_firmware_version()
            sample = robot.read_sensors()
    except (ImportError, OSError, ValueError) as error:
        parser.exit(1, f"Stock USB read failed: {error}\n")
    print(json.dumps({"firmware_version": version, "sensors": asdict(sample)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
