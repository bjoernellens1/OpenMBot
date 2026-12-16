#!/usr/bin/env python3
"""Replay qualification of the passive IMU contact detector (docs/CONTACT.md).

Runs firmware/core/contact_logic.c (host build, real attitude filter) over the labelled synthetic corpus and, when a directory
of Gazebo traces is given, over every limit-trial segment in it; compares with the host IMPACT rule of sensor_events.
Usage: python3 scripts/contact_qualify.py [--gazebo ~/.cache/openmbot-gazebo] [--confirm 0.15] [--json out.json]
"""
import argparse
import json
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from openmbot import contact_replay as R  # noqa: E402


def table(groups):
    lines = ["| group | clips | min | contacts | hit | miss | false events | FP/min | latency ms (min/med/max) | IMPACT 200 Hz hit/FP/min | IMPACT 50 Hz hit/FP/min |",
             "|---|---|---|---|---|---|---|---|---|---|---|"]
    for g, r in groups.items():
        lat = r.get("latency_ms")
        lines.append(f"| {g} | {r['clips']} | {r['minutes']} | {r['contacts']} | {r['hit']} | {r['miss']} | {r['extra']} | "
                     f"{'n/a' if r['fp_per_min'] is None else r['fp_per_min']} | "
                     f"{'-' if not lat else '%d/%d/%d' % (lat['min'], lat['median'], lat['max'])} | "
                     f"{r['impact200']['hit']}/{r['impact200']['fp_per_min']} | {r['impact50']['hit']}/{r['impact50']['fp_per_min']} |")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--gazebo", default=None, help="directory of Gazebo limit-trial *.jsonl traces")
    ap.add_argument("--confirm", type=float, default=0.0, help="confirm delay in s (drops events followed by a lift)")
    ap.add_argument("--seeds", type=int, default=4)
    ap.add_argument("--json", default=None)
    args = ap.parse_args()
    summary = R.qualify(args.gazebo, args.confirm, args.seeds)
    print("## synthetic\n" + table(summary["synthetic"]["groups"]))
    print("\nconfusion:", json.dumps(summary["synthetic"]["confusion"], indent=1))
    print("\nby sonar state / speed:", json.dumps(summary["synthetic"]["by_sonar_and_speed"], indent=1))
    print("\npeak sweep:", json.dumps(summary["synthetic"]["peak_sweep"]))
    if "gazebo" in summary:
        print("\n## gazebo (%d files, %d segments)\n%s" % (summary["gazebo"]["files"], summary["gazebo"]["segments"], table(summary["gazebo"]["groups"])))
        print("\nconfusion:", json.dumps(summary["gazebo"]["confusion"], indent=1))
        print("\npeak sweep:", json.dumps(summary["gazebo"]["peak_sweep"]))
    if args.json:
        pathlib.Path(args.json).write_text(json.dumps(summary, indent=1, sort_keys=True) + "\n")


if __name__ == "__main__":
    main()
