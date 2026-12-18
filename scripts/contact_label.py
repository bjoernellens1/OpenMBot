#!/usr/bin/env python3
"""Label and score raw IMU captures of the contact detector (docs/CONTACT.md "Capture").

    contact_label.py template CAP.npz LABELS.csv            candidate windows (detector events, host IMPACT pulses) as an empty CSV
    contact_label.py label    CAP.npz LABELS.csv            interactive: plots each candidate, keys c/s/b/h/r/t/p/o label it (c: click the onset)
    contact_label.py score    CAP.npz LABELS.csv [--json]   run contact_logic and the host IMPACT rule over the capture, print the capture's mode/rate/resolution
                                           (from CAP.manifest.json and the records' source flags), then the contact_qualify table; --source fifo|direct
    contact_label.py candidates CAP.npz                     list candidates, no files

CSV columns: buffer, kind (contact|negative), group (contact, seam, cable, hard_stop, reversal, turn, pickup, other), t0, t1 (s on the capture clock),
truth (contact onset, s; several separated by ;), note. Rows with an empty kind are ignored. `label` and `score` need no robot.
"""
import argparse
import json
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from openmbot import contact_label as L  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=("template", "label", "score", "candidates"))
    ap.add_argument("capture")
    ap.add_argument("labels", nargs="?")
    ap.add_argument("--buffer", default="ring", help="ring or slot0..slot3")
    ap.add_argument("--source", choices=("all", "fifo", "direct"), default="all", help="score only the FIFO or only the direct-read records of a mixed capture")
    ap.add_argument("--accel-lsb", type=float, default=None, help="LSB per g (default: inferred from the rest norm)")
    ap.add_argument("--confirm", type=float, default=0.0)
    ap.add_argument("--json", default=None)
    args = ap.parse_args(argv)
    clip = L.load_capture(args.capture, args.buffer, args.accel_lsb, args.source)
    print("\n".join(L.resolution_report(clip)), file=sys.stderr if args.command == "label" else sys.stdout)
    if args.command == "candidates":
        for c in L.candidates(clip, args.confirm):
            print(f"{c['t']:8.3f} s  detector={bool(c.get('detector'))}  impact200={bool(c.get('impact200'))}")
        return 0
    if not args.labels:
        ap.error("a labels CSV path is required")
    if args.command == "template":
        L.write_template(args.labels, clip, args.buffer, confirm_s=args.confirm)
    elif args.command == "label":
        rows = L.read_labels(args.labels) if pathlib.Path(args.labels).exists() else []
        done = {round(r["t0"], 3) for r in rows}
        todo = [c for c in L.candidates(clip, args.confirm) if round(max(c["t"] - 1.0, 0.0), 3) not in done]
        L.write_labels(args.labels, L.interactive(clip, todo, rows))
    else:
        from contact_qualify import table
        results, summary = L.score(clip, L.read_labels(args.labels), args.confirm)
        text = table(summary)
        if clip.meta["acquisition"]["degraded"]:   # the host IMPACT columns run on the capture's own samples: do not label them 200 / 50 Hz
            full, quarter = L.rate_labels(clip)
            text = text.replace("IMPACT 200 Hz", f"IMPACT {full}").replace("IMPACT 50 Hz", f"IMPACT {quarter}")
        print(text)
        if args.json:
            pathlib.Path(args.json).write_text(json.dumps({"acquisition": clip.meta["acquisition"], "manifest": clip.meta.get("manifest"), "results": results, "summary": summary}, indent=1, sort_keys=True, default=float) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
