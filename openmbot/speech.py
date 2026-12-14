"""Host-side speech: render text with a local TTS engine and stream the PCM to the robot speaker.

The robot has no on-device TTS. This module runs espeak-ng or piper (if installed) on the host,
converts the result to 16 kHz mono signed 16-bit PCM and sends it over a small authenticated TCP
stream (default port 7449, docs/AUDIO.md). The stream reuses the Link TCP handshake and PSK
(docs/LINK-TCP.md); records are `len u16 LE | payload | HMAC tag[:8]` with their own direction bytes
(5 client to server, 6 server to client). LAN only, authenticated and integrity-protected, not encrypted.
"""

import hmac
import io
import os
import shutil
import socket
import struct
import subprocess
import wave
from array import array

from .link_auth import _mac, client_handshake

PORT = 7449
RATE = 16000
CLIENT_TO_SERVER = 5
SERVER_TO_CLIENT = 6
TAG_SIZE = 8
CHUNK_BYTES = 1024
MAX_PAYLOAD = 1 + CHUNK_BYTES
OP_BEGIN, OP_PCM, OP_END, OP_STATUS, OP_STOP = 1, 2, 3, 4, 5
STATUS = {1: "bad request", 2: "unexpected operation", 3: "timed out", 4: "audio unavailable on the robot"}


class SpeechError(Exception):
    """No TTS engine, a failed render, or a stream refused by the robot."""


# ---- PCM helpers ----

def resample_s16(pcm, src_rate, dst_rate=RATE):
    """Linear resample of s16le mono PCM (bytes)."""
    if src_rate == dst_rate or not pcm:
        return bytes(pcm)
    samples = array("h")
    samples.frombytes(bytes(pcm[:len(pcm) // 2 * 2]))
    if struct.pack("=H", 1) != struct.pack("<H", 1):
        samples.byteswap()
    n_in = len(samples)
    n_out = n_in * dst_rate // src_rate
    out = array("h")
    step = src_rate / dst_rate
    for j in range(n_out):
        pos = j * step
        i = int(pos)
        frac = pos - i
        a = samples[i]
        b = samples[i + 1] if i + 1 < n_in else a
        out.append(int(a + (b - a) * frac))
    if struct.pack("=H", 1) != struct.pack("<H", 1):
        out.byteswap()
    return out.tobytes()


def wav_to_pcm(data):
    """Decode a WAV file (bytes) to (s16le mono PCM, rate)."""
    with wave.open(io.BytesIO(data)) as w:
        if w.getsampwidth() != 2:
            raise SpeechError("TTS output is not 16-bit PCM")
        frames = w.readframes(w.getnframes())
        channels, rate = w.getnchannels(), w.getframerate()
    if channels == 2:
        stereo = array("h")
        stereo.frombytes(frames)
        mono = array("h", (stereo[i] for i in range(0, len(stereo), 2)))
        frames = mono.tobytes()
    elif channels != 1:
        raise SpeechError("unsupported channel count %d" % channels)
    return frames, rate


# ---- TTS backends ----

class EspeakBackend:
    """espeak-ng (or espeak): `--stdout` yields a WAV."""

    name = "espeak-ng"

    def __init__(self, executable, voice=None, wpm=None, run=subprocess.run):
        self.executable, self.voice, self.wpm, self._run = executable, voice, wpm, run

    def synthesize(self, text):
        cmd = [self.executable, "--stdout"]
        if self.voice:
            cmd += ["-v", self.voice]
        if self.wpm:
            cmd += ["-s", str(int(self.wpm))]
        cmd += ["--", text]
        result = self._run(cmd, capture_output=True, timeout=60, check=False)
        if result.returncode != 0 or not result.stdout:
            raise SpeechError("%s failed: %s" % (self.executable, (result.stderr or b"").decode(errors="replace").strip()))
        return wav_to_pcm(result.stdout)


class PiperBackend:
    """piper with a voice model: raw 16-bit mono PCM on stdout, rate from the model's .json."""

    name = "piper"

    def __init__(self, executable, model, run=subprocess.run):
        self.executable, self.model, self._run = executable, model, run

    def _model_rate(self):
        import json
        try:
            with open(self.model + ".json") as handle:
                return int(json.load(handle)["audio"]["sample_rate"])
        except (OSError, KeyError, ValueError):
            return 22050

    def synthesize(self, text):
        cmd = [self.executable, "--model", self.model, "--output-raw"]
        result = self._run(cmd, input=text.encode(), capture_output=True, timeout=120, check=False)
        if result.returncode != 0 or not result.stdout:
            raise SpeechError("piper failed: %s" % (result.stderr or b"").decode(errors="replace").strip())
        return result.stdout, self._model_rate()


def available_backends(*, which=shutil.which, environ=os.environ):
    """Names of the TTS engines found on this host, preferred first."""
    found = []
    if which("piper") and environ.get("OPENMBOT_PIPER_MODEL"):
        found.append("piper")
    if which("espeak-ng") or which("espeak"):
        found.append("espeak-ng")
    return found


def find_backend(name=None, *, voice=None, wpm=None, model=None, which=shutil.which, environ=os.environ,
                 run=subprocess.run):
    """Pick a backend: `name` ('piper' or 'espeak-ng') or the first available; SpeechError if none."""
    wanted = [name] if name else ["piper", "espeak-ng"]
    for candidate in wanted:
        if candidate == "piper":
            exe = which("piper")
            model_path = model or environ.get("OPENMBOT_PIPER_MODEL")
            if exe and model_path:
                return PiperBackend(exe, model_path, run=run)
        elif candidate in ("espeak-ng", "espeak"):
            exe = which("espeak-ng") or which("espeak")
            if exe:
                return EspeakBackend(exe, voice=voice, wpm=wpm, run=run)
        else:
            raise SpeechError("unknown TTS backend %r (use 'piper' or 'espeak-ng')" % candidate)
    raise SpeechError(
        "no TTS engine found: install espeak-ng (apt/dnf install espeak-ng) or piper with "
        "OPENMBOT_PIPER_MODEL=/path/voice.onnx")


def render(text, backend=None, **options):
    """Render text to 16 kHz mono s16le PCM. `backend` is a backend object, a name, or None (auto);
    voice/wpm/model options apply only to a named or automatic backend."""
    if not isinstance(text, str) or not text.strip():
        raise ValueError("text must be a non-empty string")
    if backend is None or isinstance(backend, str):
        backend = find_backend(backend, **options)
    pcm, rate = backend.synthesize(text)
    return resample_s16(pcm, rate, RATE)


# ---- stream client ----

def encode_record(key, direction, counter, payload):
    if not 1 <= len(payload) <= MAX_PAYLOAD:
        raise ValueError("speech record payload must be 1..%d bytes" % MAX_PAYLOAD)
    head = struct.pack("<H", len(payload))
    tag = _mac(key, bytes((direction,)), struct.pack("<I", counter), head, payload)[:TAG_SIZE]
    return head + payload + tag


def pcm_records(pcm, chunk=CHUNK_BYTES):
    """Split PCM into OP_PCM payloads of whole samples (at most `chunk` bytes of audio each)."""
    chunk -= chunk % 2
    end = len(pcm) - len(pcm) % 2
    for offset in range(0, end, chunk):
        yield bytes((OP_PCM,)) + bytes(pcm[offset:min(offset + chunk, end)])


class SpeechStream:
    """One authenticated speech-stream connection."""

    def __init__(self, sock, key):
        self.sock = sock
        self.key = client_handshake(sock, key)
        self.tx = self.rx = 0

    @classmethod
    def connect(cls, host, key, port=PORT, timeout=5.0):
        sock = socket.create_connection((host, port), timeout=timeout)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            stream = cls(sock, key)
        except Exception:
            sock.close()
            raise
        sock.settimeout(timeout)
        return stream

    def send(self, payload):
        self.sock.sendall(encode_record(self.key, CLIENT_TO_SERVER, self.tx, payload))
        self.tx += 1

    def _recv_exact(self, size):
        data = bytearray()
        while len(data) < size:
            chunk = self.sock.recv(size - len(data))
            if not chunk:
                raise SpeechError("robot closed the speech stream")
            data.extend(chunk)
        return bytes(data)

    def recv(self):
        head = self._recv_exact(2)
        length = struct.unpack("<H", head)[0]
        if not 1 <= length <= MAX_PAYLOAD:
            raise SpeechError("invalid reply length")
        payload = self._recv_exact(length)
        tag = self._recv_exact(TAG_SIZE)
        expected = _mac(self.key, bytes((SERVER_TO_CLIENT,)), struct.pack("<I", self.rx), head, payload)[:TAG_SIZE]
        if not hmac.compare_digest(tag, expected):
            raise SpeechError("invalid reply tag")
        self.rx += 1
        return payload[0], payload[1:]

    def call(self, payload, timeout=None):
        self.send(payload)
        if timeout is not None:
            self.sock.settimeout(timeout)
        status, extra = self.recv()
        if status:
            raise SpeechError(STATUS.get(status, "error %d" % status))
        return extra

    def begin(self):
        self.call(struct.pack("<BH", OP_BEGIN, RATE))

    def send_pcm(self, pcm):
        for payload in pcm_records(pcm):
            self.send(payload)

    def end(self, duration_s=0.0):
        """Wait until the robot has played everything it was sent."""
        self.call(bytes((OP_END,)), timeout=duration_s + 30.0)

    def stop(self):
        self.call(bytes((OP_STOP,)))

    def free_bytes(self):
        return struct.unpack("<I", self.call(bytes((OP_STATUS,))))[0]

    def close(self):
        self.sock.close()


def stream_pcm(host, key, pcm, *, port=PORT, wait=True, timeout=5.0):
    """Send 16 kHz mono s16le PCM to the robot speaker; with wait, return once it has been played."""
    if len(pcm) < 2:
        raise ValueError("no audio to send")
    stream = SpeechStream.connect(host, key, port, timeout=timeout)
    try:
        stream.begin()
        stream.sock.settimeout(60.0)  # TCP backpressure holds sendall while the 1 s ring drains
        stream.send_pcm(pcm)
        duration = len(pcm) / 2 / RATE
        if wait:
            stream.end(duration)
    finally:
        stream.close()
    return len(pcm) / 2 / RATE


def say(host, key, text, *, backend=None, port=PORT, wait=True, voice=None, wpm=None, model=None):
    """Render `text` on this host and speak it on the robot; returns the audio length in seconds."""
    pcm = render(text, backend, voice=voice, wpm=wpm, model=model)
    return stream_pcm(host, key, pcm, port=port, wait=wait)
