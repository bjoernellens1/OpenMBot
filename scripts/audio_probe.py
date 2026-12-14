#!/usr/bin/env python3
"""Find the robot's speaker data-out pin and microphone mode by listening (docs/AUDIO.md).

    python scripts/audio_probe.py speaker            # one candidate pin at a time, you listen
    python scripts/audio_probe.py mic                # speak or clap when asked
    python scripts/audio_probe.py speaker --pins 5 27 --yes

Runs over USB through scripts/robot_repl.py (the robot enters maintenance, so motion is blocked, and
is reset afterwards). Needs firmware with audio support (native_core.audio_probe_tone). GPIO 26 is
the LCD SPI MISO and is only tried with --allow-26.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot_repl import run  # noqa: E402

CANDIDATES = (5, 27, 25, 26)
MODES = ("i2s", "pdm")


def tone_snippet(pin, hz, ms, force):
    return ("import native_core as c\n"
            "c.audio_volume(80)\n"
            "c.audio_probe_tone(%d, %d, %d, %s)\n"
            "print('done', c.audio_status()['error'])\n" % (pin, hz, ms, bool(force)))


def mic_snippet(mode, windows, window_ms):
    return ("import native_core as c\n"
            "print(c.mic_probe(%r, %d, %d))\n" % (mode, windows, window_ms))


def ask(prompt, assume_yes, input_fn=input):
    if assume_yes:
        print(prompt + " [auto-continue]")
        return True
    return input_fn(prompt + " [Enter to continue, q to stop] ").strip().lower() != "q"


def probe_speaker(device, pins, hz, ms, allow_26, assume_yes, runner=run, input_fn=input, out=print):
    heard = []
    for pin in pins:
        if pin == 26 and not allow_26:
            out("GPIO26 is the LCD SPI MISO: skipped (pass --allow-26 to drive it)")
            continue
        if not ask("Next candidate: GPIO%d. Listen now" % pin, assume_yes, input_fn):
            break
        out("playing %d Hz on GPIO%d ..." % (hz, pin))
        text, err = runner(device, tone_snippet(pin, hz, ms, pin == 26), timeout=30)
        if err:
            out("  error: %s" % err.strip())
            continue
        out("  " + text.strip())
        if not assume_yes:
            answer = input_fn("  Did you hear it? [y/N] ").strip().lower()
            if answer == "y":
                heard.append(pin)
    if heard:
        out("Speaker data-out pin(s) heard: %s. Set native_core.audio_pins(dout=%d) in your startup." % (heard, heard[0]))
    return heard


def probe_mic(device, modes, windows, window_ms, assume_yes, runner=run, input_fn=input, out=print):
    results = {}
    for mode in modes:
        if not ask("Mode %s: stay silent for the first half, then speak or clap. Start" % mode, assume_yes, input_fn):
            break
        text, err = runner(device, mic_snippet(mode, windows, window_ms), timeout=30)
        if err:
            out("  error: %s" % err.strip())
            continue
        out("  %s RMS windows: %s" % (mode, text.strip()))
        results[mode] = text.strip()
    out("The right mode shows clearly larger values while you make noise; 0 or a constant means no data.")
    return results


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("target", choices=("speaker", "mic"))
    ap.add_argument("--device", default="/dev/ttyUSB0")
    ap.add_argument("--pins", type=int, nargs="+", default=list(CANDIDATES))
    ap.add_argument("--hz", type=int, default=1000)
    ap.add_argument("--ms", type=int, default=600)
    ap.add_argument("--allow-26", action="store_true")
    ap.add_argument("--modes", nargs="+", choices=MODES, default=list(MODES))
    ap.add_argument("--windows", type=int, default=8)
    ap.add_argument("--window-ms", type=int, default=250)
    ap.add_argument("--yes", action="store_true", help="do not pause for the human")
    args = ap.parse_args(argv)
    if args.target == "speaker":
        probe_speaker(args.device, args.pins, args.hz, args.ms, args.allow_26, args.yes)
    else:
        probe_mic(args.device, args.modes, args.windows, args.window_ms, args.yes)
    return 0


if __name__ == "__main__":
    sys.exit(main())
