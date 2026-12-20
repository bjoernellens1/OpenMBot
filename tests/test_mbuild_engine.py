"""Host tests for the pipelined mBuild engine (firmware/core/drivers/mbuild_engine.c) and static
guards for its use in mbuild.c / native_core.c. The engine and the stream parser are the firmware
C files compiled with the host compiler; a simulated bus (reply latency per module, out-of-order
arrival, garbage, silence) drives them on a simulated timeline that mirrors mbuild_poll()."""
import pathlib
import re
import shutil
import subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware/core"
DRIVERS = CORE / "drivers"

HARNESS = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mbuild_engine.h"
#include "mbuild_frames.h"

enum { BATT, LEFT, RIGHT, SONAR };
// Same table as sched[] in mbuild.c (checked by the test) and the query headers.
static const struct { uint32_t period, timeout, backoff; uint8_t header[4]; int8_t port; uint8_t body; } cfg[4] = {
    {1000000, 50000, 0, {1, 0x67, 0x07, 0x71}, -1, 10},
    {20000, 20000, 0, {1, 0x67, 0x07, 0x1a}, 0, 11},
    {20000, 20000, 0, {1, 0x67, 0x07, 0x1a}, 1, 11},
    {25000, 300000, 500000, {1, 0x63, 0x0f, 0x01}, -1, 10},
};
typedef struct { int64_t at; uint8_t bytes[16]; int n; } ev_t;
static ev_t q[512];
static int qn;

static int build(int s, uint8_t *o) {
    int n = 0;
    o[n++] = 0xf0;
    for (int i = 0; i < 4; ++i) o[n++] = cfg[s].header[i];
    if (cfg[s].port >= 0) o[n++] = (uint8_t)cfg[s].port;
    for (int i = 0; i < 5; ++i) o[n++] = 0;
    unsigned sum = 0;
    for (int i = 1; i < n; ++i) sum += o[i];
    o[n++] = sum & 0x7f;
    o[n++] = 0xf7;
    return n;
}
static void sched_ev(int64_t at, const uint8_t *b, int n) { q[qn].at = at; memcpy(q[qn].bytes, b, n); q[qn++].n = n; }

int main(int argc, char **argv) {
    long lat[4]; for (int i = 0; i < 4; ++i) lat[i] = atol(argv[1 + i]);
    long run_ms = atol(argv[5]); int inject = atoi(argv[6]); int sonar_off = atoi(argv[7]);
    mbuild_engine_t e; mbuild_stream_t st; memset(&st, 0, sizeof st);
    mbuild_engine_init(&e, 3);
    for (int i = 0; i < 4; ++i)
        mbuild_engine_set_slot(&e, i, cfg[i].header, cfg[i].port, cfg[i].body, cfg[i].period, cfg[i].timeout, cfg[i].backoff, i * 3000);
    if (sonar_off) mbuild_engine_enable(&e, SONAR, false);
    uint32_t got[4] = {0}, unmatched = 0; int max_out = 0;
    uint32_t enc_gap_max = 0; int64_t last_enc = 0;
    for (int64_t t = 0; t < run_ms * 1000; t += 500) {
        // deliver arrived bytes in arrival order
        for (int k = 0; k < qn; ++k) {
            if (q[k].at < 0 || q[k].at > t) continue;
            for (int i = 0; i < q[k].n; ++i) {
                if (!mbuild_stream_feed(&st, q[k].bytes[i])) continue;
                int s = mbuild_engine_match(&e, st.body, st.length, t);
                if (s < 0) { ++unmatched; continue; }
                mbuild_engine_complete(&e, s, t, true);
                ++got[s];
                if (s == LEFT) { if (last_enc) { uint32_t g = (uint32_t)(t - last_enc); if (g > enc_gap_max) enc_gap_max = g; } last_enc = t; }
            }
            q[k].at = -1;
        }
        mbuild_engine_expire(&e, t);
        int s, sent = 0;
        while (sent < 2 && (s = mbuild_engine_next(&e, t, 0)) >= 0) {
            mbuild_engine_sent(&e, s, t);
            mbuild_engine_note_tx(&e, 8, t);
            ++sent;
            if (e.outstanding > max_out) max_out = e.outstanding;
            if (lat[s] >= 0) { uint8_t b[16]; int n = build(s, b); sched_ev(t + lat[s], b, n);
                if (s == LEFT || s == RIGHT) mbuild_engine_note_rx(&e, n, t); }
        }
        if (inject && (t % 50000) == 0) {
            // stray byte, truncated frame, wrong checksum, wrong-port encoder reply
            uint8_t junk[] = {0x55, 0xf0, 0x01, 0x67, 0xf7};
            sched_ev(t + 100, junk, sizeof junk);
            uint8_t bad[16]; int n = build(BATT, bad); bad[n - 2] ^= 1; sched_ev(t + 200, bad, n);
        }
        if (qn > 480) { int w = 0; for (int k = 0; k < qn; ++k) if (q[k].at >= 0) q[w++] = q[k]; qn = w; }
    }
    double secs = run_ms / 1000.0;
    for (int i = 0; i < 4; ++i)
        printf("slot%d sent=%u replies=%u misses=%u late=%u hz=%.1f maxlat=%u\n", i, e.slot[i].sent, e.slot[i].replies, e.slot[i].misses, e.slot[i].late, got[i] / secs, e.slot[i].max_latency_us);
    printf("max_out=%d unmatched=%u malformed=%u enc_gap_max=%u tx_bps=%u\n", max_out, unmatched, st.bad, enc_gap_max, e.tx_bps);
    return 0;
}
"""


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no host C compiler")
    out = tmp_path_factory.mktemp("engine")
    src = out / "h.c"
    src.write_text(HARNESS)
    exe = out / "h"
    subprocess.run([cc, "-O1", "-Wall", "-Werror", f"-I{DRIVERS}", str(src), str(DRIVERS / "mbuild_engine.c"),
                    str(DRIVERS / "mbuild_frames.c"), "-o", str(exe), "-lm"], check=True)
    return exe


def run(exe, batt=1000, left=1000, right=1000, sonar=60000, ms=10000, inject=0, sonar_off=0):
    text = subprocess.run([str(exe), *map(str, (batt, left, right, sonar, ms, inject, sonar_off))],
                          check=True, capture_output=True, text=True).stdout
    slots = [dict(kv.split("=") for kv in line.split()[1:]) for line in text.splitlines() if line.startswith("slot")]
    tail = dict(kv.split("=") for kv in text.splitlines()[-1].split())
    return [{k: float(v) for k, v in s.items()} for s in slots], {k: float(v) for k, v in tail.items()}


def test_slow_ultrasonic_does_not_stall_encoders(harness):
    slots, tail = run(harness, sonar=60000)
    assert slots[1]["hz"] >= 48 and slots[2]["hz"] >= 48          # encoders keep 50 Hz
    assert tail["enc_gap_max"] <= 21000                              # never a gap beyond one period + a step
    assert 14 <= slots[3]["hz"] <= 17                                # ultrasonic as fast as it answers
    assert slots[0]["hz"] == pytest.approx(1.0, abs=0.2)             # battery 1 Hz
    assert slots[3]["misses"] == 0 and tail["max_out"] <= 3  # plain rule: cap 3


def test_ultrasonic_at_measured_worst_latency_still_keeps_encoders(harness):
    slots, tail = run(harness, sonar=250000)
    assert slots[1]["hz"] >= 48 and slots[3]["hz"] >= 3.5 and slots[3]["misses"] == 0


def test_fast_module_is_limited_to_its_rate_cap(harness):
    slots, _ = run(harness, sonar=2000)
    assert 38 <= slots[3]["hz"] <= 40.5


def test_out_of_order_replies_are_matched_by_header_and_port(harness):
    slots, tail = run(harness, left=9000, right=1000, batt=15000, sonar=5000)
    assert slots[1]["hz"] >= 48 and slots[2]["hz"] >= 48 and slots[0]["misses"] == 0
    assert tail["unmatched"] == 0


def test_silent_ultrasonic_times_out_backs_off_and_encoders_are_unaffected(harness):
    slots, tail = run(harness, sonar=-1)
    assert slots[3]["misses"] >= 10 and slots[3]["replies"] == 0
    assert slots[3]["sent"] <= 30                                    # back-off, not a 25 ms hammer
    assert slots[1]["hz"] >= 48 and slots[2]["hz"] >= 48


def test_miss_then_retry_recovers(harness):
    slots, _ = run(harness, sonar=400000)                            # beyond timeout, inside the grace
    assert slots[3]["misses"] > 0 and slots[3]["late"] > 0
    assert slots[1]["hz"] >= 48


def test_late_encoder_reply_is_not_accepted(harness):
    slots, tail = run(harness, left=30000)                           # 30 ms > 20 ms timeout
    assert slots[1]["misses"] > 0 and slots[1]["late"] == 0 and tail["unmatched"] > 0
    assert slots[2]["hz"] >= 48                                      # the other wheel is unaffected


def test_malformed_bytes_are_dropped_not_matched(harness):
    slots, tail = run(harness, inject=1)
    assert tail["malformed"] > 0
    assert slots[0]["hz"] == pytest.approx(1.0, abs=0.2) and slots[1]["hz"] >= 48


def test_pushing_module_is_not_polled(harness):
    slots, tail = run(harness, sonar_off=1)
    assert slots[3]["sent"] == 0 and slots[1]["hz"] >= 48


def test_harness_constants_match_firmware():
    # The generic engine harness above uses the plain rule with the old 20 ms encoder budget; the periods and the
    # slow modules' budgets must still equal the firmware table (mbuild_schedule.h, run as is by test_mbuild_schedule.py).
    text = (DRIVERS / "mbuild_schedule.h").read_text()
    rows = re.findall(r"\[MBUILD_SCHED_\w+\] = \{(\d+), (\d+), (\d+), (\d+), (?:true|false)\}", text)
    assert [(r[0], r[2]) for r in rows] == [("1000000", "0"), ("20000", "0"), ("20000", "0"), ("25000", "500000"),
                                           ("167000", "0")]
    assert (rows[0][1], rows[3][1]) == ("50000", "300000")
    assert "enum { MAX_OUTSTANDING = MBUILD_SCHED_MAX_OUTSTANDING };" in (DRIVERS / "mbuild.c").read_text()


def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def _function(text, signature):
    start = text.index(signature)
    brace = text.index("{", start)
    depth, i = 1, brace + 1
    while depth:
        depth += {"{": 1, "}": -1}.get(text[i], 0)
        i += 1
    return text[brace:i]


FORBIDDEN = re.compile(r"\b(malloc|calloc|realloc|free|printf|snprintf|ESP_LOG\w*|heap_caps_\w+|m_new\w*|"
                       r"uart_flush_input|vTaskDelay)\s*\(")


def test_steady_state_has_no_flush_allocation_or_printf():
    mbuild = _strip((DRIVERS / "mbuild.c").read_text())
    for signature in ("static void pump(", "size_t mbuild_poll(", "static void request_frame(",
                      "static void publish_bus(", "static void engine_start("):
        assert not FORBIDDEN.search(_function(mbuild, signature)), signature
    engine = _strip((DRIVERS / "mbuild_engine.c").read_text())
    assert not FORBIDDEN.search(engine)
    core = _strip((CORE / "native_core.c").read_text())
    acquire = _function(core, "static void acquire(void *arg)")
    assert "mbuild_poll(" in acquire and "mbuild_read(" not in acquire and "uart_flush_input" not in acquire
    assert "mbuild_set_polled(MBUILD_SONAR" in acquire
    assert not re.search(r"\b(malloc|calloc|realloc|free|printf|snprintf|ESP_LOG\w*|heap_caps_\w+)\s*\(", acquire)


def test_only_bringup_paths_flush_the_receive_ring():
    mbuild = _strip((DRIVERS / "mbuild.c").read_text())
    users = [m.group(0) for m in re.finditer(r"(?:static |\w+ )[\w *]+\(([^)]*)\) \{", mbuild)
             if "uart_flush_input" in _function(mbuild, m.group(0))]
    assert all(("ask_frame" in u or "mbuild_probe" in u or "mbuild_enumerate" in u
                or "mbuild_reset_bus" in u
                or "recover_query" in u or "mbuild_recover" in u) for u in users), users
