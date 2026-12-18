#!/usr/bin/env python3
"""Read the raw IMU capture ring and frozen windows from a robot running OPENMBOT_CONTACT=1 (docs/CONTACT.md "Capture").

    scripts/contact_capture_read.py --host 192.168.1.50 --key ~/.config/openmbot/link.key --out ~/captures/wall1   # ring + frozen windows
    scripts/contact_capture_read.py --host ... --key ... --mark                                                  # freeze a +-1 s window now

Writes <out>.npz (ring and slot0..slot3 as structured arrays), <out>.manifest.json and, with --jsonl, <out>.jsonl. The robot serves it
only while no motion lease is active ("robot is armed"): disarm first. The reads are rate limited by the firmware and never run during motion.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from openmbot import contact_capture as cc  # noqa: E402


def save(out_prefix, manifest, buffers, jsonl=False):
    out = Path(out_prefix)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(f"{out}.npz", **buffers)
    Path(f"{out}.manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True))
    if jsonl:
        with open(f"{out}.jsonl", "w") as handle:
            for name, recs in buffers.items():
                for row in cc.to_jsonl_rows(name, recs):
                    handle.write(json.dumps(row) + "\n")


def main(argv=None):
    import ota_wifi
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", required=True)
    p.add_argument("--key", required=True, help="Link key file (same as scripts/ota_wifi.py)")
    p.add_argument("--port", type=int, default=ota_wifi.PORT)
    p.add_argument("--out", help="output prefix")
    p.add_argument("--mark", action="store_true", help="only ask the robot to freeze a window around now, then exit")
    p.add_argument("--jsonl", action="store_true")
    args = p.parse_args(argv)
    session = ota_wifi.Session.connect(args.host, ota_wifi.load_key(args.key), port=args.port)
    try:
        if args.mark:
            cc.request_mark(session.call)
            print("mark requested: a window of -1 s .. +1 s is frozen within the next 2 s")
            return 0
        if not args.out:
            p.error("--out is required unless --mark")
        manifest, buffers = cc.read_capture(session.call)
        save(args.out, manifest, buffers, args.jsonl)
        print(json.dumps({k: manifest[k] for k in ("buffers", "sample_rate_hz", "clipped_samples_in_ring", "gaps", "read_overwritten_chunks",
                                                   "trigger_dropped", "image_sha16", "slots_overwritten_during_export", "timing")}, sort_keys=True))
        imu, acq = manifest["imu"], manifest["acquisition"]
        print(json.dumps({"imu_mode": imu["mode"], "read_mode": imu["read_mode"], "fifo_stage": imu["fifo_stage"], "fifo_stage_meaning": imu["fifo_stage_meaning"],
                          "retry_state": imu["retry_state"], "fifo_attempts": imu["fifo_attempts"], "fifo_retries": imu["fifo_retries"],
                          "fifo_deferrals": imu["fifo_deferrals"], "configured_rate_hz": imu["configured_rate_hz"], "resolution": acq["resolution_text"]}, sort_keys=True))
    finally:
        session.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
