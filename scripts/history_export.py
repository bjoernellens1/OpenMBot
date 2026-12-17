"""Export and decode the Core RAM history (history v2, docs/HISTORY.md).

  python -m scripts.history_export --usb /dev/ttyUSB0 --out hist/            # CSV per channel
  python -m scripts.history_export --usb /dev/ttyUSB0 --raw hist.omh2 --mcap hist.mcap
  python -m scripts.history_export --input hist.omh2 --out hist/              # decode a saved dump

--usb enters Link MAINTENANCE (motion stays disarmed) and reads native_core.history_blocks() through
the raw REPL, exactly like the v1 recording export. There is no Link op for it, so --host (TCP)
is not available: MAINTENANCE is refused over TCP.
"""

import argparse
import sys

from openmbot import history


def _fetch_usb(device):
    from openmbot import _usb
    from scripts import usb_install

    _usb.validate_device(device)
    port = _usb.open_port(device, 10.0)
    try:
        usb_install._enter_maintenance(port)
        usb_install._enter_raw_repl(port)
        run = lambda code: usb_install._run_repl(port, code, timeout_s=60.0)  # noqa: E731
        info = history.status(run)
        if not info[1]:
            raise SystemExit("history is unavailable on this image")
        print("history: %d sealed blocks of %d B, ring %d blocks" % (info[4], info[2], info[3]), file=sys.stderr)
        _, data = history.fetch_blocks(run, 0)
        port.write(b"\x02")
        return data
    finally:
        port.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--usb", metavar="PORT", help="serial port of the robot (USB maintenance)")
    source.add_argument("--host", metavar="HOST", help="not available: no Link op exists (see module help)")
    source.add_argument("--input", metavar="FILE", help="decode a raw dump written with --raw")
    parser.add_argument("--raw", metavar="FILE", help="save the raw blocks")
    parser.add_argument("--out", metavar="DIR", help="write one CSV per channel here")
    parser.add_argument("--offset-us", type=int, default=0, metavar="US",
                        help="add this to every device time (host time = device time + offset; docs/TIMING.md)")
    parser.add_argument("--mcap", metavar="FILE", help="write an MCAP file (needs the mcap package)")
    args = parser.parse_args(argv)
    if args.host:
        parser.error("--host is not available: history export needs USB maintenance (docs/HISTORY.md)")
    if args.input:
        with open(args.input, "rb") as handle:
            data = handle.read()
    else:
        data = _fetch_usb(args.usb)
    if args.raw:
        with open(args.raw, "wb") as handle:
            handle.write(data)
    result = history.decode(data)
    print("%d blocks (seq %s..%s), %d rejected, %d missing, span %.1f s, %d writer-dropped ticks" % (
        result.blocks, result.first_seq, result.last_seq, len(result.bad_blocks),
        sum(count for _, count in result.missing_blocks), result.span_us / 1e6, result.dropped_ticks))
    for name, channel in result.channels.items():
        print("  %-8s %7d samples" % (name, len(channel)))
    if args.out:
        history.to_csv(result, args.out, args.offset_us)
    if args.mcap:
        history.to_mcap(result, args.mcap, args.offset_us)
    return 0


if __name__ == "__main__":
    sys.exit(main())
