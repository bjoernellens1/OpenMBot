"""Encoder polling schedule (firmware/core/drivers/mbuild_schedule.h + mbuild_engine.c on the host).

The harness runs the firmware's own schedule table and policy through a simulated mbuild_poll() loop against a
simulated shield: replies after a per-module latency (optionally jittered), or a shield that serves requests one
at a time (so a slow getter delays the encoder replies behind it), a ultrasonic that is slow or silent, and the
quad colour poll counted as an extra outstanding request. The old schedule (plain earliest-due, bus cap 3, 20 ms
timeout and no priority) is run for comparison. Target: encoders >= 95 Hz together (two wheels x 50 Hz).
Also a micro-benchmark of one schedule step and static guards on the acquisition path."""
import pathlib
import re
import shutil
import subprocess

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
DRIVERS = ROOT / "firmware/core/drivers"

HARNESS = r"""
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "mbuild_engine.h"
#include "mbuild_frames.h"
#include "mbuild_schedule.h"

// Request headers as in mbuild.c (battery, left, right, sonar, power getter 117).
static const struct { uint8_t header[4]; int8_t port; uint8_t body; } cfg[5] = {
    {{1, 0x67, 0x07, 0x71}, -1, 10}, {{1, 0x67, 0x07, 0x1a}, 0, 11}, {{1, 0x67, 0x07, 0x1a}, 1, 11},
    {{1, 0x63, 0x0f, 0x01}, -1, 10}, {{1, 0x67, 0x07, 117}, -1, 6},
};
typedef struct { int64_t at; uint8_t bytes[16]; int n; } ev_t;
static ev_t q[1024];
static int qn;
static uint32_t rng = 12345;
static uint32_t rnd(void) { rng = rng * 1664525u + 1013904223u; return rng >> 8; }

static int build(int s, uint8_t *o) {
    int n = 0;
    o[n++] = 0xf0;
    for (int i = 0; i < 4; ++i) o[n++] = cfg[s].header[i];
    if (cfg[s].port >= 0) o[n++] = (uint8_t)cfg[s].port;
    for (int i = 0; i < cfg[s].body - 5 - (cfg[s].port >= 0 ? 1 : 0); ++i) o[n++] = 0;
    unsigned sum = 0;
    for (int i = 1; i < n; ++i) sum += o[i];
    o[n++] = sum & 0x7f;
    o[n++] = 0xf7;
    return n;
}

int main(int argc, char **argv) {
    int legacy = atoi(argv[1]), serial = atoi(argv[2]);
    long svc_enc = atol(argv[3]), svc_slow = atol(argv[4]), sonar_lat = atol(argv[5]), jitter = atol(argv[6]);
    long run_ms = atol(argv[7]); int colour_extra = atoi(argv[8]); int bench = atoi(argv[9]);
    mbuild_engine_t e; mbuild_stream_t st; memset(&st, 0, sizeof st);
    mbuild_engine_init(&e, legacy ? 3 : MBUILD_SCHED_MAX_OUTSTANDING);
    for (int i = 0; i < 5; ++i) {
        uint32_t period = mbuild_sched[i].period_us, timeout = mbuild_sched[i].timeout_us;
        if (legacy && (i == MBUILD_SCHED_LEFT || i == MBUILD_SCHED_RIGHT)) timeout = 20000;
        mbuild_engine_set_slot(&e, i, cfg[i].header, cfg[i].port, cfg[i].body, period, timeout,
                               mbuild_sched[i].max_backoff_us, i == 2 ? MBUILD_SCHED_RIGHT_PHASE_US : i * 3000);
    }
    if (!legacy) mbuild_schedule_policy(&e);
    int64_t shield_free = 0;
    uint32_t got[5] = {0}, unmatched = 0; int max_out = 0;
    int64_t extra_until = 0, next_extra = 0;
    volatile unsigned sink = 0; (void)sink;
    for (int64_t t = 0; t < run_ms * 1000; t += 250) {
        for (int k = 0; k < qn; ++k) {
            if (q[k].at < 0 || q[k].at > t) continue;
            for (int i = 0; i < q[k].n; ++i) {
                if (!mbuild_stream_feed(&st, q[k].bytes[i])) continue;
                int s = mbuild_engine_match(&e, st.body, st.length, t);
                if (s < 0) { ++unmatched; continue; }
                mbuild_engine_complete(&e, s, t, true);
                ++got[s];
            }
            q[k].at = -1;
        }
        mbuild_engine_expire(&e, t);
        if (colour_extra && t >= next_extra) { extra_until = t + 50000; next_extra = t + 100000; }
        unsigned extra = t < extra_until ? 1 : 0;
        int s, sent = 0;
        while (sent < 2 && (s = mbuild_engine_next(&e, t, extra)) >= 0) {
            mbuild_engine_sent(&e, s, t);
            ++sent;
            if (e.outstanding + extra > max_out) max_out = e.outstanding + extra;
            int64_t done;
            long svc = (s == MBUILD_SCHED_LEFT || s == MBUILD_SCHED_RIGHT) ? svc_enc : svc_slow;
            if (s == MBUILD_SCHED_SONAR) {
                done = sonar_lat < 0 ? -1 : t + sonar_lat;
            } else if (serial) {
                int64_t start = shield_free > t ? shield_free : t;
                shield_free = start + svc + (jitter ? (long)(rnd() % (jitter + 1)) : 0);
                done = shield_free;
            } else {
                done = t + svc + (jitter ? (long)(rnd() % (jitter + 1)) : 0);
            }
            if (done >= 0) { uint8_t b[16]; int n = build(s, b); q[qn].at = done; memcpy(q[qn].bytes, b, n); q[qn++].n = n; }
        }
        mbuild_engine_roll_rates(&e, t);
        if (qn > 900) { int w = 0; for (int k = 0; k < qn; ++k) if (q[k].at >= 0) q[w++] = q[k]; qn = w; }
    }
    double secs = run_ms / 1000.0;
    printf("enc_hz=%.1f left=%.1f right=%.1f batt=%.2f power=%.2f sonar=%.1f enc_misses=%u max_out=%d unmatched=%u "
           "late=%u max_lag=%u max_lat=%u\n",
           (got[1] + got[2]) / secs, got[1] / secs, got[2] / secs, got[0] / secs, got[4] / secs, got[3] / secs,
           e.slot[1].misses + e.slot[2].misses, max_out, unmatched, e.slot[1].late + e.slot[2].late,
           e.slot[1].max_lag_us > e.slot[2].max_lag_us ? e.slot[1].max_lag_us : e.slot[2].max_lag_us,
           e.slot[1].max_latency_us > e.slot[2].max_latency_us ? e.slot[1].max_latency_us : e.slot[2].max_latency_us);
    if (bench) {  // cost of one schedule step: expire + next + sent + roll on the host
        mbuild_engine_t b; mbuild_engine_init(&b, MBUILD_SCHED_MAX_OUTSTANDING);
        for (int i = 0; i < 5; ++i)
            mbuild_engine_set_slot(&b, i, cfg[i].header, cfg[i].port, cfg[i].body, mbuild_sched[i].period_us,
                                   mbuild_sched[i].timeout_us, mbuild_sched[i].max_backoff_us, 0);
        mbuild_schedule_policy(&b);
        struct timespec a, c;
        const int iterations = 2000000;
        clock_gettime(CLOCK_MONOTONIC, &a);
        for (int i = 0; i < iterations; ++i) {
            int64_t t = (int64_t)i * 100;
            sink += mbuild_engine_expire(&b, t);
            int s = mbuild_engine_next(&b, t, 0);
            if (s >= 0) { mbuild_engine_sent(&b, s, t); mbuild_engine_complete(&b, s, t + 50, true); }
            mbuild_engine_roll_rates(&b, t);
        }
        clock_gettime(CLOCK_MONOTONIC, &c);
        printf("step_ns=%.1f\n", ((c.tv_sec - a.tv_sec) * 1e9 + (c.tv_nsec - a.tv_nsec)) / iterations);
    }
    return 0;
}
"""


@pytest.fixture(scope="module")
def harness(tmp_path_factory):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no host C compiler")
    out = tmp_path_factory.mktemp("schedule")
    src = out / "h.c"
    src.write_text(HARNESS)
    exe = out / "h"
    subprocess.run([cc, "-O2", "-Wall", "-Werror", f"-I{DRIVERS}", str(src), str(DRIVERS / "mbuild_engine.c"),
                    str(DRIVERS / "mbuild_frames.c"), "-o", str(exe), "-lm"], check=True)
    return exe


def run(exe, legacy=0, serial=0, enc=3000, slow=3000, sonar=120000, jitter=0, ms=10000, colour=1, bench=0):
    text = subprocess.run([str(exe), *map(str, (legacy, serial, enc, slow, sonar, jitter, ms, colour, bench))],
                          check=True, capture_output=True, text=True).stdout
    return {k: float(v) for line in text.splitlines() for k, v in (kv.split("=") for kv in line.split())}


def test_encoders_reach_95_hz_with_measured_shield_latency(harness):
    result = run(harness, enc=2500, slow=4000)           # TIMING.md: 1 to 3 ms round trip
    assert result["enc_hz"] >= 95 and result["enc_misses"] == 0
    assert result["batt"] == pytest.approx(1.0, abs=0.2) and 5 <= result["power"] <= 7   # low-rate slots still served


def test_encoders_keep_95_hz_with_jitter_and_a_polled_sonar_and_colour_poll(harness):
    result = run(harness, enc=1500, slow=4000, jitter=7000, sonar=250000, colour=1)
    assert result["enc_hz"] >= 95 and result["max_out"] <= 4


def test_a_slow_shield_getter_that_blocks_the_shield_does_not_cost_encoder_samples(harness):
    result = run(harness, serial=1, enc=1500, slow=6000, jitter=2000)
    assert result["enc_hz"] >= 95


def test_a_reply_after_the_budget_but_before_the_next_request_is_still_used(harness):
    result = run(harness, enc=15000, slow=3000)          # beyond the 12 ms budget, inside the 20 ms period
    assert result["enc_hz"] >= 95 and result["late"] > 0


def test_old_schedule_loses_encoder_samples_when_slow_requests_fill_the_bus(harness):
    # Battery / getter replies that take 45 ms (near their timeout), a polled sonar and the colour poll together
    # fill the old cap of three: encoders waited for them. The reserved capacity and gap rule remove that.
    load = dict(enc=2000, slow=45000, sonar=250000, colour=1)
    old, new = run(harness, legacy=1, **load), run(harness, legacy=0, **load)
    assert old["enc_hz"] < 95 and old["max_lag"] >= 40000
    assert new["enc_hz"] >= 95 and new["max_lag"] <= 5000
    assert new["batt"] == pytest.approx(1.0, abs=0.2)


def test_low_rate_slots_never_starve_with_a_silent_sonar(harness):
    result = run(harness, sonar=-1, enc=2000, slow=5000)
    assert result["enc_hz"] >= 95 and result["batt"] == pytest.approx(1.0, abs=0.2) and result["power"] >= 5


def test_schedule_step_microbenchmark(harness):
    result = run(harness, bench=1, ms=1000)
    print(f"schedule step: {result['step_ns']:.0f} ns on the host")
    assert result["step_ns"] < 1500      # a few slots, no allocation: the ESP32 is about 30x slower, still < 50 us


def _strip(text):
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r"//[^\n]*", "", text)


def test_schedule_constants_are_the_documented_ones():
    text = (DRIVERS / "mbuild_schedule.h").read_text()
    rows = re.findall(r"\[MBUILD_SCHED_\w+\] = \{(\d+), (\d+), (\d+), (\d+), (true|false)\}", text)
    assert rows == [("1000000", "50000", "0", "0", "false"), ("20000", "12000", "0", "7000", "true"),
                    ("20000", "12000", "0", "7000", "true"), ("25000", "300000", "500000", "0", "false"),
                    ("167000", "50000", "0", "0", "false")]
    assert "MBUILD_SCHED_MAX_OUTSTANDING = 4" in text and "MBUILD_SCHED_RESERVE = 2" in text
    # The reply budget is shorter than the period, which is what keeps a miss from costing a whole period.
    assert 12000 < 20000 and 12000 + 7000 < 20000


def test_schedule_step_has_no_allocation_blocking_or_float():
    forbidden = re.compile(r"\b(malloc|calloc|realloc|free|printf|vTaskDelay|usleep|sleep|ESP_LOG\w*|heap_caps_\w+)\s*\(")
    engine = _strip((DRIVERS / "mbuild_engine.c").read_text())
    assert not forbidden.search(engine)
    assert not re.search(r"\b(float|double)\b", engine)
    mbuild = _strip((DRIVERS / "mbuild.c").read_text())
    poll = mbuild[mbuild.index("size_t mbuild_poll("):]
    poll = poll[:poll.index("static bool ask_frame(")]
    assert not forbidden.search(poll) and "uart_flush_input" not in poll
    # The only wait in the acquisition path is the one-tick UART read when there was nothing to do.
    assert poll.count("pump(wait_ticks") == 1 and "if (sent == 0 && count == 0 && wait_ticks > 0)" in poll
    schedule = _strip((DRIVERS / "mbuild_schedule.h").read_text())
    assert not forbidden.search(schedule)
