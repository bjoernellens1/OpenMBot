#!/usr/bin/env python3
"""Speak text on the robot: host-side TTS (espeak-ng or piper) streamed to the speaker (docs/AUDIO.md).

    python scripts/say.py "hello" --host 10.42.0.230 --key ~/.config/openmbot/link.key
    python scripts/say.py "hello" --render-only out.raw     # 16 kHz mono s16le, no robot needed
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from openmbot import speech  # noqa: E402


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("text", nargs="?")
    ap.add_argument("--host", default="10.42.0.230")
    ap.add_argument("--port", type=int, default=speech.PORT)
    ap.add_argument("--key", default="~/.config/openmbot/link.key")
    ap.add_argument("--backend", choices=("espeak-ng", "piper"), help="default: piper if configured, else espeak-ng")
    ap.add_argument("--voice", help="espeak-ng voice, e.g. en-us or de")
    ap.add_argument("--wpm", type=int, help="espeak-ng speed in words per minute")
    ap.add_argument("--model", help="piper voice model (.onnx); default $OPENMBOT_PIPER_MODEL")
    ap.add_argument("--render-only", metavar="FILE", help="write the PCM to FILE instead of sending it")
    ap.add_argument("--no-wait", action="store_true", help="return once the audio is queued")
    ap.add_argument("--list-backends", action="store_true")
    args = ap.parse_args(argv)
    if args.list_backends:
        print("\n".join(speech.available_backends()) or "none found")
        return 0
    if not args.text:
        ap.error("give the text to speak")
    try:
        pcm = speech.render(args.text, args.backend, voice=args.voice, wpm=args.wpm, model=args.model)
        if args.render_only:
            Path(args.render_only).write_bytes(pcm)
            print("wrote %d bytes (%.2f s)" % (len(pcm), len(pcm) / 2 / speech.RATE))
            return 0
        key = Path(args.key).expanduser().read_bytes()
        if len(key) != 32:
            raise SystemExit("key file must hold exactly 32 bytes")
        seconds = speech.stream_pcm(args.host, key, pcm, port=args.port, wait=not args.no_wait)
    except (speech.SpeechError, OSError, ConnectionError) as error:
        raise SystemExit("say failed: %s" % error)
    print("spoke %.2f s" % seconds)
    return 0


if __name__ == "__main__":
    sys.exit(main())
