"""Audio: C synthesizer/mixer on the host, emoji table, speech stream framing, TTS with a fake backend,
probe script flow and static guards (firmware/core/drivers/audio*.c, audio_stream.c, audio.py)."""
import ctypes
import hashlib
import hmac
import importlib.util
import pathlib
import re
import shutil
import struct
import subprocess
import sys
import types

import pytest

from openmbot import link_auth, speech

ROOT = pathlib.Path(__file__).resolve().parents[1]
DRIVERS = ROOT / "firmware/core/drivers"
CORE = ROOT / "firmware/core"
RATE = 16000


# ---- host-compiled synthesizer ----

@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if not cc:
        pytest.skip("no host C compiler")
    out = tmp_path_factory.mktemp("audio") / "audio_host.so"
    subprocess.run([cc, "-O2", "-shared", "-fPIC", "-std=c11", "-Wall", "-Werror", "-I", str(DRIVERS),
                    str(ROOT / "tests/audio_synth_host.c"), str(DRIVERS / "audio_synth.c"), "-lm",
                    "-o", str(out)], check=True)
    handle = ctypes.CDLL(str(out))
    handle.ah_level.restype = ctypes.c_uint32
    handle.ah_underruns.restype = ctypes.c_uint32
    return handle


def synth(lib, hz0, ms, *, hz1=0, wave=0, amp=100, attack=0, decay=0, sustain=0, release=0, volume=100, extra=3):
    lib.ah_reset(volume)
    assert lib.ah_push_note(hz0, hz1, ms, wave, amp, attack, decay, sustain, release)
    blocks = ms * RATE // 1000 // 160 + extra
    buf = (ctypes.c_int16 * (blocks * 160))()
    lib.ah_mix(blocks, buf)
    return list(buf)


def crossings(samples):
    return sum(1 for a, b in zip(samples, samples[1:]) if a < 0 <= b)


@pytest.mark.parametrize(("range_mm", "near", "period_ms"), [
    (-1, True, 0), (0, False, 0), (30, False, 150), (240, False, 500),
    (400, False, 850), (401, False, 0), (401, True, 850), (441, True, 0), (300000, True, 0),
])
def test_park_cadence(lib, range_mm, near, period_ms):
    assert lib.audio_park_period_ms(range_mm, near) == period_ms


@pytest.mark.parametrize("wave", [0, 1, 2])
@pytest.mark.parametrize("hz", [440, 1000, 2500])
def test_frequency_by_zero_crossings(lib, wave, hz):
    ms = 200
    samples = synth(lib, hz, ms, wave=wave)[:ms * RATE // 1000]
    measured = crossings(samples) * 1000 / ms
    assert abs(measured - hz) <= hz * 0.03 + 5


def test_sweep_goes_up_and_down(lib):
    up = synth(lib, 500, 400, hz1=2000)
    first, last = crossings(up[:RATE // 10]), crossings(up[RATE * 3 // 10:RATE * 4 // 10])
    assert last > first * 2
    down = synth(lib, 2000, 400, hz1=500)
    assert crossings(down[:RATE // 10]) > crossings(down[RATE * 3 // 10:RATE * 4 // 10]) * 2


def test_envelope_attack_release_and_peak(lib):
    samples = synth(lib, 1000, 200, attack=40, release=60)
    n = 200 * RATE // 1000

    def peak(lo, hi):
        return max(abs(s) for s in samples[lo:hi])
    assert peak(0, 64) < peak(n // 2 - 80, n // 2 + 80) * 0.25  # attack ramps up
    assert peak(n - 48, n) < peak(n // 2 - 80, n // 2 + 80) * 0.25  # release ramps down
    assert peak(n // 2 - 80, n // 2 + 80) > 15000
    assert all(s == 0 for s in samples[n:])  # silence after the note


def test_decay_to_zero_sustain_is_a_ding(lib):
    samples = synth(lib, 1568, 400, attack=2, decay=350, sustain=0, release=20)
    n = RATE * 400 // 1000
    assert max(abs(s) for s in samples[:400]) > 15000
    assert max(abs(s) for s in samples[n - 400:n - 100]) < 3500


def test_amp_and_volume_scale_linearly_and_quadratically(lib):
    full = max(abs(s) for s in synth(lib, 1000, 100))
    half_amp = max(abs(s) for s in synth(lib, 1000, 100, amp=50))
    half_vol = max(abs(s) for s in synth(lib, 1000, 100, volume=50))
    assert abs(half_amp / full - 0.5) < 0.03
    assert abs(half_vol / full - 0.25) < 0.03  # quadratic volume curve
    assert max(abs(s) for s in synth(lib, 1000, 100, volume=0)) == 0
    lib.ah_reset(70)
    assert lib.ah_volume() in (69, 70)


def test_rest_is_silent_and_notes_chain(lib):
    lib.ah_reset(100)
    for note in ((800, 50), (0, 50), (800, 50)):
        assert lib.ah_push_note(note[0], 0, note[1], 0, 100, 0, 0, 0, 0)
    buf = (ctypes.c_int16 * (160 * 16))()
    lib.ah_mix(16, buf)
    samples = list(buf)
    seg = 50 * RATE // 1000
    assert max(abs(s) for s in samples[:seg]) > 10000
    assert max(abs(s) for s in samples[seg + 8:2 * seg - 8]) == 0
    assert max(abs(s) for s in samples[2 * seg:3 * seg]) > 10000
    assert not lib.ah_busy()


def test_note_queue_rejects_overflow(lib):
    lib.ah_reset(100)
    results = [lib.ah_push_note(500, 0, 100, 0, 100, 0, 0, 0, 0) for _ in range(40)]
    assert results.count(1) == 32 and results[-1] == 0


def test_underrun_produces_silence(lib):
    lib.ah_reset(100)
    pcm = (ctypes.c_int16 * 100)(*([12000] * 100))
    assert lib.ah_write_pcm(pcm, 100, 0) == 100
    buf = (ctypes.c_int16 * 320)()
    lib.ah_mix(2, buf)
    out = list(buf)
    assert out[:100] == [12000 * 0.36 // 1] * 100 or all(s > 0 for s in out[:100])
    assert all(s == 0 for s in out[100:])
    assert lib.ah_underruns() == 1  # one dry spell, counted once even across later blocks


def test_finished_stream_is_not_an_underrun(lib):
    lib.ah_reset(100)
    pcm = (ctypes.c_int16 * 100)(*([5000] * 100))
    lib.ah_write_pcm(pcm, 100, 1)
    buf = (ctypes.c_int16 * 320)()
    lib.ah_mix(2, buf)
    assert lib.ah_underruns() == 0
    assert all(s == 0 for s in list(buf)[100:])


def test_pcm_passes_through_with_gain_and_clips(lib):
    lib.ah_reset(100)
    pcm = (ctypes.c_int16 * 160)(*([32767, -32768] * 80))
    lib.ah_write_pcm(pcm, 160, 1)
    buf = (ctypes.c_int16 * 160)()
    lib.ah_mix(1, buf)
    assert list(buf) == [32767, -32768] * 80


def test_mic_level_is_rms_about_the_mean(lib):
    n = 160 * 10
    square = (ctypes.c_int16 * n)(*([3000, -3000] * (n // 2)))
    assert abs(lib.ah_level(square, n) - 3000) <= 1
    offset = (ctypes.c_int16 * n)(*([8000 + 1000, 8000 - 1000] * (n // 2)))
    assert abs(lib.ah_level(offset, n) - 1000) <= 1  # DC removed
    assert lib.ah_level((ctypes.c_int16 * n)(), n) == 0


# ---- robot-side Python API ----

class FakeCore:
    def __init__(self):
        self.tones = []
        self.mic = []
        self.calls = []
        self.vol = 60
        self.is_busy = False

    def audio_tone(self, hz, ms, wave=0, hz_end=0, amp=100, attack=0, decay=0, sustain=0, release=0):
        self.tones.append((hz, ms, wave, hz_end, amp, attack, decay, sustain, release))
        return True

    def audio_status(self):
        return {"busy": self.is_busy}

    def audio_volume(self, v=None):
        if v is not None:
            self.vol = v
        return self.vol

    def audio_play(self, buf, rate=16000, end=True):
        take = min(len(buf) // 2, 100)
        self.calls.append(("play", take, rate))
        return take

    def audio_stop(self):
        self.calls.append(("stop",))

    def mic_level(self):
        return 123

    def mic_read(self, n, flush=False):
        self.calls.append(("mic", n, flush))
        return self.mic.pop(0)[:n * 2] if self.mic else b""

    def audio_pins(self, **kw):
        self.calls.append(("pins", kw))
        return kw


@pytest.fixture
def audio(monkeypatch):
    core = FakeCore()
    monkeypatch.setitem(sys.modules, "native_core", core)
    spec = importlib.util.spec_from_file_location("audio_under_test", CORE / "audio.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module._sleep_ms = lambda ms: None
    return module, core


EXPECTED = {"\U0001F600": "happy", "\U0001F622": "sad", "\U0001F62E": "surprised", "⚠️": "alert",
            "\U0001F634": "sleepy", "\U0001F44B": "wake", "❌": "error", "✅": "ok",
            "❤️": "love", "\U0001F602": "laugh"}


def test_emoji_table_is_complete(audio):
    module, core = audio
    assert set(module.SOUNDS) == set(EXPECTED.values())
    for char, name in EXPECTED.items():
        core.tones.clear()
        module.emoji(char)
        expected = len(module.SOUNDS[name])
        assert len(core.tones) == expected, name
        core.tones.clear()
        module.emoji(name)
        assert len(core.tones) == expected
    for name, notes in module.SOUNDS.items():
        for hz, hz_end, ms, wave, amp, *_ in notes:
            assert 0 <= hz <= 8000 and 0 <= hz_end <= 8000 and 10 <= ms <= 800 and wave in (0, 1, 2) and 0 <= amp <= 100
        assert sum(n[2] for n in notes) <= 1500, "emoji sounds stay short"
    with pytest.raises(KeyError):
        module.emoji("nope")


def test_emoji_maps_arguments_to_native_order(audio):
    module, core = audio
    module.emoji("happy")
    hz, ms, wave, hz_end, amp, *_ = core.tones[0]
    assert (hz, hz_end, ms) == (600, 1000, 110)
    assert core.tones[0][5:] == (0, 0, 0, 0)
    module.emoji("sad")
    assert core.tones[-1] == (700, 450, 0, 280, 80, 20, 0, 0, 120)


def test_beep_tone_play_record_level(audio):
    module, core = audio
    module.beep(880, 50)
    module.tone(500, 100, hz_end=900, wave="square", amp=40)
    assert core.tones[0][:3] == (880, 50, 0)
    assert core.tones[1] == (500, 100, 1, 900, 40, 0, 0, 0, 0)
    assert module.volume(30) == 30 and module.volume() == 30
    assert module.level() == 123
    assert module.play(bytes(500), rate=8000, wait=False) == 250
    assert [c[1] for c in core.calls if c[0] == "play"] == [100, 100, 50]
    core.mic = [b"", bytes(2000), bytes(2000), bytes(2000)]
    assert len(module.record(0.1)) == 3200
    first_mic = [c for c in core.calls if c[0] == "mic"][0]
    assert first_mic == ("mic", 0, True)


# ---- speech stream framing ----

KEY = bytes(range(32))


def test_record_framing_matches_documented_layout():
    payload = bytes((speech.OP_PCM,)) + b"\x01\x02" * 4
    record = speech.encode_record(KEY, speech.CLIENT_TO_SERVER, 7, payload)
    assert struct.unpack("<H", record[:2])[0] == len(payload)
    assert record[2:2 + len(payload)] == payload
    tag = hmac.new(KEY, bytes((5,)) + struct.pack("<I", 7) + record[:2] + payload, hashlib.sha256).digest()[:8]
    assert record[-8:] == tag
    assert speech.CLIENT_TO_SERVER not in (3, 4, 1, 2) and speech.SERVER_TO_CLIENT == 6  # not replayable as OTA/Link
    with pytest.raises(ValueError):
        speech.encode_record(KEY, 5, 0, b"")
    with pytest.raises(ValueError):
        speech.encode_record(KEY, 5, 0, bytes(speech.MAX_PAYLOAD + 1))


def test_pcm_records_split_whole_samples():
    pcm = bytes(range(256)) * 10 + b"\x01"  # odd tail dropped
    records = list(speech.pcm_records(pcm))
    assert all(r[0] == speech.OP_PCM and 2 <= len(r) <= speech.MAX_PAYLOAD for r in records)
    assert all((len(r) - 1) % 2 == 0 for r in records)
    assert b"".join(r[1:] for r in records) == pcm[:-1]
    assert len(records) == 3


class ScriptedRobot:
    """Server half of the speech stream over a socketpair, driven from a thread."""

    def __init__(self, sock, key, replies=None):
        self.sock, self.key = sock, key
        self.received = []
        self.replies = replies or {}

    def run(self):
        s = self.sock
        server_nonce = bytes(16)
        s.sendall(link_auth.MAGIC + server_nonce)
        data = _read(s, 48)
        client_nonce = data[:16]
        expected = link_auth._mac(self.key, link_auth._LABEL + b"client", server_nonce, client_nonce)
        if not hmac.compare_digest(data[16:], expected):
            s.close()  # like the robot: a bad key is closed without a reply
            return
        s.sendall(link_auth._mac(self.key, link_auth._LABEL + b"server", client_nonce, server_nonce))
        session = link_auth._mac(self.key, link_auth._LABEL + b"session", server_nonce, client_nonce)
        rx = tx = 0
        while True:
            head = _read(s, 2, allow_eof=True)
            if not head:
                return
            length = struct.unpack("<H", head)[0]
            payload = _read(s, length)
            tag = _read(s, 8)
            want = link_auth._mac(session, bytes((5,)), struct.pack("<I", rx), head, payload)[:8]
            assert hmac.compare_digest(tag, want), "bad client tag"
            rx += 1
            self.received.append(payload)
            op = payload[0]
            if op == speech.OP_PCM:
                continue
            status = self.replies.get(op, 0)
            reply = bytes((status,))
            rhead = struct.pack("<H", len(reply))
            rtag = link_auth._mac(session, bytes((6,)), struct.pack("<I", tx), rhead, reply)[:8]
            s.sendall(rhead + reply + rtag)
            tx += 1


def _read(sock, n, allow_eof=False):
    data = b""
    while len(data) < n:
        chunk = sock.recv(n - len(data))
        if not chunk:
            if allow_eof and not data:
                return b""
            raise EOFError
        data += chunk
    return data


def _stream_with_fake_robot(replies=None):
    import socket
    import threading
    a, b = socket.socketpair()
    robot = ScriptedRobot(b, KEY, replies)
    thread = threading.Thread(target=robot.run, daemon=True)
    thread.start()
    return a, robot, thread


def test_stream_client_against_scripted_robot():
    sock, robot, thread = _stream_with_fake_robot()
    stream = speech.SpeechStream(sock, KEY)
    pcm = struct.pack("<2500h", *range(2500))
    stream.begin()
    stream.send_pcm(pcm)
    stream.end(0.1)
    stream.close()
    thread.join(2)
    assert robot.received[0] == struct.pack("<BH", speech.OP_BEGIN, 16000)
    assert b"".join(p[1:] for p in robot.received if p[0] == speech.OP_PCM) == pcm
    assert robot.received[-1] == bytes((speech.OP_END,))


def test_stream_reports_robot_refusal():
    sock, robot, thread = _stream_with_fake_robot({speech.OP_BEGIN: 4})
    stream = speech.SpeechStream(sock, KEY)
    with pytest.raises(speech.SpeechError, match="unavailable"):
        stream.begin()
    stream.close()


def test_wrong_key_is_rejected_by_client():
    sock, robot, thread = _stream_with_fake_robot()
    with pytest.raises((ConnectionError, EOFError, OSError)):
        speech.SpeechStream(sock, bytes(32))
    sock.close()


# ---- TTS with a fake backend and fake subprocess ----

class FakeBackend:
    name = "fake"

    def __init__(self, rate=8000):
        self.rate = rate
        self.texts = []

    def synthesize(self, text):
        self.texts.append(text)
        return struct.pack("<800h", *([1000] * 800)), self.rate


def test_render_resamples_to_16k():
    backend = FakeBackend(8000)
    pcm = speech.render("hello", backend)
    assert backend.texts == ["hello"]
    assert len(pcm) == 2 * 1600
    with pytest.raises(ValueError):
        speech.render("  ", backend)


def test_resample_preserves_dc_and_length():
    pcm = struct.pack("<441h", *([500] * 441))
    out = speech.resample_s16(pcm, 22050, 16000)
    assert abs(len(out) // 2 - 320) <= 1
    assert set(struct.unpack("<%dh" % (len(out) // 2), out)) == {500}


def test_espeak_backend_parses_wav():
    import io
    import wave
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(22050)
        w.writeframes(struct.pack("<2205h", *([300] * 2205)))
    seen = {}

    def run(cmd, **kw):
        seen["cmd"] = cmd
        return types.SimpleNamespace(returncode=0, stdout=buf.getvalue(), stderr=b"")

    backend = speech.find_backend("espeak-ng", voice="de", wpm=150, which=lambda n: "/usr/bin/" + n, run=run)
    pcm = speech.render("Hallo", backend)
    assert seen["cmd"][:2] == ["/usr/bin/espeak-ng", "--stdout"] and "-v" in seen["cmd"] and seen["cmd"][-1] == "Hallo"
    assert abs(len(pcm) // 2 - 1600) <= 1


def test_backend_selection_and_clear_error():
    which_none = lambda name: None  # noqa: E731
    assert speech.available_backends(which=which_none, environ={}) == []
    with pytest.raises(speech.SpeechError, match="install espeak-ng"):
        speech.find_backend(which=which_none, environ={})
    found = speech.available_backends(which=lambda n: "/x/" + n if n == "espeak-ng" else None, environ={})
    assert found == ["espeak-ng"]
    both = speech.available_backends(which=lambda n: "/x/" + n, environ={"OPENMBOT_PIPER_MODEL": "/m.onnx"})
    assert both == ["piper", "espeak-ng"]
    with pytest.raises(speech.SpeechError, match="unknown"):
        speech.find_backend("festival", which=lambda n: "/x/" + n)


def test_piper_backend_uses_stdin_and_model_rate(tmp_path):
    model = tmp_path / "v.onnx"
    (tmp_path / "v.onnx.json").write_text('{"audio": {"sample_rate": 16000}}')
    seen = {}

    def run(cmd, **kw):
        seen.update(cmd=cmd, input=kw["input"])
        return types.SimpleNamespace(returncode=0, stdout=struct.pack("<10h", *range(10)), stderr=b"")

    backend = speech.PiperBackend("/usr/bin/piper", str(model), run=run)
    pcm = speech.render("hi", backend)
    assert seen["input"] == b"hi" and "--output-raw" in seen["cmd"] and len(pcm) == 20


def test_say_streams_rendered_audio(monkeypatch):
    sent = {}

    def fake_stream(host, key, pcm, **kw):
        sent.update(host=host, key=key, pcm=pcm, **kw)
        return len(pcm) / 2 / 16000

    monkeypatch.setattr(speech, "stream_pcm", fake_stream)
    seconds = speech.say("10.0.0.2", KEY, "hello", backend=FakeBackend(16000))
    assert sent["host"] == "10.0.0.2" and sent["port"] == 7449 and len(sent["pcm"]) == 1600 and seconds == 0.05


def test_robot_say_needs_tcp_connection():
    from openmbot.native_robot import NativeRobot
    robot = NativeRobot.__new__(NativeRobot)
    with pytest.raises(RuntimeError, match="connect_tcp"):
        robot.say("hi")


# ---- probe script ----

def test_probe_script_walks_candidates_one_at_a_time():
    sys.path.insert(0, str(ROOT / "scripts"))
    try:
        import audio_probe
    finally:
        sys.path.pop(0)
    snippets, lines = [], []

    def runner(device, code, timeout=30):
        snippets.append(code)
        return "done 0\n", ""

    answers = iter(["", "n", "", "y", "", "n"])
    heard = audio_probe.probe_speaker("/dev/x", (5, 27, 26), 1000, 600, False, False, runner=runner,
                                      input_fn=lambda p: next(answers), out=lines.append)
    assert heard == [27]
    assert len(snippets) == 2 and "audio_probe_tone(5," in snippets[0] and "audio_probe_tone(27," in snippets[1]
    assert any("GPIO26" in line and "skipped" in line for line in lines)
    assert any("dout=27" in line for line in lines)
    out = audio_probe.probe_mic("/dev/x", ("i2s", "pdm"), 4, 250, True, runner=runner, out=lines.append)
    assert set(out) == {"i2s", "pdm"} and "mic_probe('pdm', 4, 250)" in snippets[-1]


# ---- static guards ----

def _text(path):
    text = path.read_text()
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _body(text, name):
    match = re.search(r"^[A-Za-z_][^\n;{}]*?\b%s\([^;{}]*\)\s*\{" % name, text, re.M)
    assert match, name
    depth, i = 1, match.end()
    while depth and i < len(text):
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[match.end():i]


ALLOC = re.compile(r"\b(?:m|c|re)alloc\s*\(|\bheap_caps_|\bpvPortMalloc|\bm_new|\bxQueueCreate\(|\bxTaskCreate\w*\(|\bi2s_new_channel|\bi2s_del_channel")
FLOAT = re.compile(r"\b(float|double|sinf?|cosf?|sqrtf?|lrint)\b|\d\.\d")


def test_playback_loop_has_no_allocation_or_blocking_forever():
    body = _body(_text(DRIVERS / "audio.c"), "audio_task")
    assert not ALLOC.search(body.replace("hw_apply", "")), "no allocation in the playback loop"
    assert "portMAX_DELAY" in body  # fully idle task sleeps with no wakeups
    assert "ulTaskNotifyTake" in body
    assert "printf" not in body and "ESP_LOG" not in body
    assert "audio_mix(" in body and "i2s_channel_write(" in body


def test_render_and_mix_paths_are_integer_and_allocation_free():
    text = _text(DRIVERS / "audio_synth.c")
    for name in ("audio_voice_render", "audio_mix", "wave_at", "envelope", "audio_ring_write", "audio_ring_read",
                 "audio_level_push", "audio_level_rms"):
        body = _body(text, name)
        assert not ALLOC.search(body), name
        assert not FLOAT.search(body), name
    assert "malloc" not in text


def test_underrun_path_writes_silence_not_stale_data():
    body = _body(_text(DRIVERS / "audio_synth.c"), "audio_mix")
    assert "memset(acc, 0" in body  # missing PCM stays zero in the accumulator
    assert "underruns" in body and "ended" in body
    task = _body(_text(DRIVERS / "audio.c"), "audio_task")
    assert "auto_clear_after_cb" in _text(DRIVERS / "audio.c") and "stereo[2 * i]" in task


def test_task_is_pinned_to_cpu1_priority_3_and_idles_after_5_s():
    text = _text(DRIVERS / "audio.c")
    assert re.search(r"AUDIO_CORE\s*=\s*1\b", text) and re.search(r"AUDIO_PRIORITY\s*=\s*3\b", text)
    assert "AUDIO_IDLE_US 5000000LL" in text
    assert "hw_down()" in _body(text, "hw_apply")
    assert re.search(r"PCM_RING_SAMPLES\s*=\s*16384", text)  # 32 KiB of int16
    assert "MALLOC_CAP_SPIRAM" in text


def test_new_i2s_driver_only():
    text = _text(DRIVERS / "audio.c")
    assert '"driver/i2s_std.h"' in text and '"driver/i2s_pdm.h"' in text
    assert "driver/i2s.h" not in text and "i2s_driver_install" not in text


def test_pin_26_needs_force():
    text = _text(DRIVERS / "audio.c")
    assert re.search(r"used\[\]\s*=\s*\{[^}]*\b26\b", text) and "force" in text


def test_stream_uses_own_directions_fixed_buffers_and_flow_control():
    text = _text(CORE / "audio_stream.c")
    assert re.search(r"DIR_CLIENT\s*=\s*5\b", text) and re.search(r"DIR_SERVER\s*=\s*6\b", text)
    per_record = text.replace(_body(text, "openmbot_audio_stream_open"), "")
    assert not ALLOC.search(per_record) and "mbedtls_md_hmac(" not in text  # allocation only at connect
    assert re.search(r"uint8_t rx\[HEADER_BYTES \+ MAX_PAYLOAD \+ TAG_BYTES\]", text)
    assert "mbedtls_ct_memcmp" in text
    assert "openmbot_audio_space_bytes() >= DATA_BYTES" in _body(text, "openmbot_audio_stream_fd")
    tcp = _text(CORE / "native_link_tcp.c")
    assert "openmbot_audio_stream_open(" in tcp and "openmbot_audio_stream_service(" in tcp
    # the speech stream never evicts the Link session or touches motion
    assert "motion" not in text.lower()


def test_native_core_registers_every_audio_entry():
    text = (CORE / "native_core.c").read_text()
    for name in ("audio_pins", "audio_tone", "audio_play", "audio_stop", "audio_volume", "audio_status",
                 "audio_probe_tone", "mic_level", "mic_read", "mic_probe"):
        assert "MP_QSTR_%s)" % name in text, name
    cmake = (CORE / "micropython.cmake").read_text()
    assert "drivers/audio.c" in cmake and "drivers/audio_synth.c" in cmake and "audio_stream.c" in cmake


class _FakeWifiRobot:
    def __init__(self):
        self.calls = []
        self.closed = False

    def audio_test(self, pin, hz=1000, ms=600, keep=False):
        self.calls.append((pin, hz, ms, keep))
        if pin == 25:
            raise RuntimeError("robot refused the audio test: armed")
        return {"pin": pin if keep else None, "error": 0}

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.closed = True


def _probe_module():
    sys.path.insert(0, str(ROOT / "scripts"))
    try:
        import audio_probe
    finally:
        sys.path.pop(0)
    return audio_probe


def test_probe_over_wifi_asks_per_pin_and_skips_26_and_reports_refusals():
    audio_probe = _probe_module()
    robot, lines = _FakeWifiRobot(), []
    answers = iter(["", "n", "", "", "y"])  # pin 5: continue, not heard; pin 25: continue (refused); pin 27: continue, heard
    heard = audio_probe.probe_speaker_wifi(robot, (5, 25, 26, 27), 1000, 600, False, False,
                                           input_fn=lambda p: next(answers), out=lines.append)
    assert heard == [27]
    assert robot.calls == [(5, 1000, 600, False), (25, 1000, 600, False), (27, 1000, 600, False)]  # never 26, never kept
    assert any("GPIO26" in line and "skipped" in line for line in lines)
    assert any("refused" in line for line in lines)
    assert any("--save 27" in line for line in lines)


def test_probe_cli_wifi_mode_and_save(monkeypatch):
    audio_probe = _probe_module()
    from openmbot import mavlink_robot
    robot, seen = _FakeWifiRobot(), []

    def connect(host, key=None, **_):
        seen.append((host, key))
        return robot

    monkeypatch.setattr(mavlink_robot.MavlinkRobot, "connect", staticmethod(connect))
    assert audio_probe.main(["speaker", "--wifi", "10.0.0.7", "--pins", "5", "27", "--yes", "--ms", "300"]) == 0
    assert seen == [("10.0.0.7", None)] and robot.calls == [(5, 1000, 300, False), (27, 1000, 300, False)]
    robot.calls.clear()
    assert audio_probe.main(["speaker", "--wifi", "10.0.0.7", "--save", "27"]) == 0
    assert robot.calls == [(27, 0, 0, True)] and robot.closed
    with pytest.raises(SystemExit):  # GPIO26 only with the explicit override
        audio_probe.main(["speaker", "--wifi", "10.0.0.7", "--save", "26"])
    with pytest.raises(SystemExit):  # --save without --wifi would silently do nothing over USB
        audio_probe.main(["speaker", "--save", "27"])
    assert robot.calls == [(27, 0, 0, True)]
