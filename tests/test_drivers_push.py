"""Host tests for the hardware drivers (firmware/core/drivers): report-mode frames, pushed-frame
parser, ultrasonic decode at the enumerated block, push/poll fallback, shield motor policy and
the driver registry. The C sources are ESP-free and compiled with the host compiler."""
import shutil
import subprocess
from pathlib import Path

import pytest

CORE = Path(__file__).resolve().parents[1] / "firmware" / "core" / "drivers"

DRIVER = r"""
#include <stdio.h>
#include <string.h>
#include "drivers.h"
#include "mbuild_frames.h"
#include "quad_color.h"
#include "shield_motor.h"
#include "ultrasonic.h"

static void dump(const char *tag, const uint8_t *f, size_t n) {
    printf("%s", tag);
    for (size_t i = 0; i < n; ++i) printf(" %02x", f[i]);
    printf("\n");
}
static size_t unhex(const char *s, uint8_t *out) {
    size_t n = 0;
    unsigned v;
    int used;
    while (sscanf(s, "%x%n", &v, &used) == 1) { out[n++] = (uint8_t)v; s += used; }
    return n;
}
// Feed a whole frame (with F0/F7) through the stream parser and the ultrasonic driver.
static int feed(mbuild_stream_t *st, const char *hex, ultrasonic_t *u, int64_t now) {
    uint8_t b[64];
    size_t n = unhex(hex, b);
    int hits = 0;
    for (size_t i = 0; i < n; ++i) {
        if (mbuild_stream_feed(st, b[i])) {
            hits += ultrasonic_on_frame(u, st->body, st->length, now, now - 100);
        }
    }
    return hits;
}

int main(void) {
    uint8_t f[MBUILD_FRAME_MAX];
    dump("rm1", f, mbuild_frame_report_mode(f, 3, 0x630f, MBUILD_CMD_ULTRASONIC_REPORT, 1, 50));
    dump("rm2", f, mbuild_frame_report_mode(f, 3, 0x630f, MBUILD_CMD_ULTRASONIC_REPORT, 0, 0));
    dump("rm3", f, mbuild_frame_report_mode(f, 1, 0x630f, MBUILD_CMD_ULTRASONIC_REPORT, 1, 100000));
    dump("rm4", f, mbuild_frame_report_mode(f, 4, 0x6320, MBUILD_CMD_QUAD_COLOR_REPORT, 1, 100));
    dump("rm5", f, mbuild_frame_report_mode(f, 4, 0x6320, MBUILD_CMD_QUAD_ALL_DATA_REPORT, 1, 300));
    dump("q1", f, mbuild_frame_query(f, 4, 0x6320, MBUILD_CMD_QUAD_GET_COLOR));
    dump("bc1", f, mbuild_frame_byte_command(f, 2, 0x6320, 16, 5));

    // Measured reply at block 3: 300.0 cm = out of range (no echo).
    ultrasonic_t u;
    mbuild_stream_t st;
    memset(&st, 0, sizeof st);
    ultrasonic_init(&u);
    ultrasonic_set_block(&u, 3);
    mbuild_result_t r; int32_t mm; int64_t rt, stamp;
    printf("hit_measured %d\n", feed(&st, "f0 03 63 0f 01 00 00 58 1c 04 6e f7", &u, 1000));
    int got = ultrasonic_take(&u, &r, &mm, &rt, &stamp);
    printf("take_measured %d result %d mm %d rt %lld\n", got, r, mm, (long long)rt);
    got = ultrasonic_take(&u, &r, &mm, &rt, &stamp);
    printf("take_again %d\n", got);
    printf("hit_valid %d\n", feed(&st, "f0 03 63 0f 01 4d 19 5b 17 04 52 f7", &u, 2000));
    got = ultrasonic_take(&u, &r, &mm, &rt, &stamp);
    printf("take_valid %d result %d mm %d\n", got, r, mm);
    printf("hit_wrong_block %d\n", feed(&st, "f0 01 63 0f 01 00 00 20 0a 04 22 f7", &u, 3000));
    int bad_hit = feed(&st, "f0 03 63 0f 01 4d 19 5b 17 04 53 f7", &u, 3000);
    printf("hit_bad_checksum %d bad %u\n", bad_hit, st.bad);
    // Noise before and a frame split across feeds.
    printf("hit_noise %d\n", feed(&st, "12 34 f0 03 63 0f 01 4d 19 5b 17 04 52 f7 7f", &u, 3500));
    printf("counters push %u no_echo %u bad %u\n", u.push_rx, u.no_echo, u.bad_frames);

    // Push/poll state machine.
    ultrasonic_t v;
    ultrasonic_init(&v);
    printf("cfg_unenumerated %zu\n", ultrasonic_config_frame(&v, 0, f));
    ultrasonic_set_block(&v, 3);
    printf("active_before %d\n", ultrasonic_push_active(&v, 0));
    size_t n = ultrasonic_config_frame(&v, 1000000, f);
    dump("cfg", f, n);
    printf("cfg_again %zu\n", ultrasonic_config_frame(&v, 1010000, f));
    printf("active_no_push %d\n", ultrasonic_push_active(&v, 1100000));
    mbuild_stream_t st2; memset(&st2, 0, sizeof st2);
    feed(&st2, "f0 03 63 0f 01 4d 19 5b 17 04 52 f7", &v, 1200000);
    printf("active_after_push %d\n", ultrasonic_push_active(&v, 1230000));
    printf("active_59ms %d\n", ultrasonic_push_active(&v, 1259000));
    int act = ultrasonic_push_active(&v, 1261000);
    printf("active_61ms %d fallbacks %u\n", act, v.fallbacks);
    printf("retry_early %zu\n", ultrasonic_config_frame(&v, 1500000, f));
    printf("retry_late %zu\n", ultrasonic_config_frame(&v, 3100000, f));
    ultrasonic_configure(&v, 0, 50);
    n = ultrasonic_config_frame(&v, 3200000, f);
    dump("cfg_off", f, n);
    printf("active_off %d\n", ultrasonic_push_active(&v, 3200000));

    // Quad colour: configuration, poll fallback, pushed vs polled bookkeeping.
    quad_color_t q;
    quad_color_init(&q);
    quad_color_configure(&q, MBUILD_REPORT_PERIODIC, 100);  // the periodic push scenario below; on-change follows
    printf("q_idle %zu\n", quad_color_next_frame(&q, 0, f));
    quad_color_set_block(&q, 4);
    n = quad_color_next_frame(&q, 1000000, f); dump("q_cfg", f, n);
    n = quad_color_next_frame(&q, 1300000, f); dump("q_poll", f, n);
    uint8_t body[16]; size_t bl = unhex("04 63 20 06 01 02 03 04 17", body);
    int hit = quad_color_on_frame(&q, body, bl, 1301000, 1300900);
    printf("q_reply %d poll_rx %u push_rx %u\n", hit, q.poll_rx, q.push_rx);
    hit = quad_color_on_frame(&q, body, bl, 1400000, 1399900);
    printf("q_push %d poll_rx %u push_rx %u\n", hit, q.poll_rx, q.push_rx);
    printf("q_quiet %zu\n", quad_color_next_frame(&q, 1450000, f));
    uint8_t vals[4]; int64_t rtq; uint32_t seq;
    int any = quad_color_read(&q, vals, &rtq, &seq);
    printf("q_read %d %d%d%d%d seq %u\n", any, vals[0], vals[1], vals[2], vals[3], seq);
    n = quad_color_next_frame(&q, 1700000, f);  // pushes stopped (>2 periods): poll again
    dump("q_poll2", f, n);
    printf("q_fallbacks %u\n", q.fallbacks);

    // Quad colour on-change mode (the default): quiet is normal, a keep-alive query proves the module is alive.
    quad_color_t o;
    quad_color_init(&o);
    printf("oc_mode %d fresh_us %lld\n", o.mode, (long long)quad_color_fresh_us(&o));
    quad_color_set_block(&o, 4);
    n = quad_color_next_frame(&o, 1000000, f); dump("oc_cfg", f, n);
    uint8_t b1[16], b2[16];
    size_t l1 = unhex("04 63 20 06 01 02 03 04 17", b1), l2 = unhex("04 63 20 06 09 02 03 04 1f", b2);
    n = quad_color_next_frame(&o, 1050000, f); dump("oc_first_poll", f, n);  // nothing heard yet: poll like before
    quad_color_on_frame(&o, b1, l1, 1052000, 1051900);                          // its reply
    printf("oc_quiet %zu\n", quad_color_next_frame(&o, 1500000, f));         // 450 ms silent: still alive, no poll
    quad_color_on_frame(&o, b2, l2, 1600000, 1599900);                          // a push (value changed)
    printf("oc_pushes %u pushing %d\n", o.push_rx, o.pushing);
    printf("oc_quiet2 %zu\n", quad_color_next_frame(&o, 2500000, f));        // 0.9 s since the frame
    n = quad_color_next_frame(&o, 2650000, f); dump("oc_keepalive", f, n);    // 1.05 s: keep-alive query
    printf("oc_keepalives %u pending %d\n", o.keepalives, o.poll_pending);
    quad_color_on_frame(&o, b2, l2, 2655000, 2654900);                          // same values: nothing was missed
    printf("oc_after_ka poll_rx %u missed %u mode %d\n", o.poll_rx, o.missed_changes, o.mode);
    // Two keep-alive replies that differ from the last sample without a push: demote to periodic push.
    n = quad_color_next_frame(&o, 3700000, f);
    quad_color_on_frame(&o, b1, l1, 3702000, 3701900);
    printf("oc_missed1 %u mode %d\n", o.missed_changes, o.mode);
    n = quad_color_next_frame(&o, 4800000, f);
    quad_color_on_frame(&o, b2, l2, 4802000, 4801900);
    printf("oc_missed2 %u mode %d demotions %u\n", o.missed_changes, o.mode, o.demotions);
    n = quad_color_next_frame(&o, 4900000, f); dump("oc_periodic_cfg", f, n);
    // Staleness: nothing at all for 2 keep-alive periods ends "pushing" and falls back to polling.
    quad_color_t d;
    quad_color_init(&d);
    quad_color_set_block(&d, 4);
    quad_color_next_frame(&d, 1000000, f);
    quad_color_on_frame(&d, b1, l1, 1100000, 1099900);
    printf("oc_alive %d\n", quad_color_next_frame(&d, 1200000, f) == 0 && d.pushing);
    n = quad_color_next_frame(&d, 3200000, f);
    printf("oc_dead pushing %d poll_len %zu fallbacks %u\n", d.pushing, n, d.fallbacks);

    // Shield motor policy.
    shield_motor_t m;
    shield_motor_init(&m);
    printf("m1 %d\n", shield_motor_decide(&m, true, 10, 10, false, 100000));
    printf("m_same_10ms %d\n", shield_motor_decide(&m, true, 10, 10, false, 110000));
    printf("m_change_10ms %d\n", shield_motor_decide(&m, true, 12, 12, false, 110000));
    printf("m_change_30ms %d\n", shield_motor_decide(&m, true, 12, 12, false, 130000));
    printf("m_same_70ms %d\n", shield_motor_decide(&m, true, 12, 12, false, 200000));
    printf("m_same_80ms %d\n", shield_motor_decide(&m, true, 12, 12, false, 205000));
    printf("m_same_after %d\n", shield_motor_decide(&m, true, 12, 12, false, 210000));
    printf("m_stop %d\n", shield_motor_decide(&m, false, 0, 0, true, 220000));
    shield_motor_stop_sent(&m);
    printf("m_resume %d\n", shield_motor_decide(&m, true, 12, 12, false, 225000));
    printf("m_counts changed %u keepalive %u stops %u\n", m.sent_changed, m.sent_keepalive, m.stops);
    printf("m_request_lost %d\n", shield_motor_decide(&m, false, 0, 0, false, 226000));
    printf("m_failed_stop_blocks_speed %d\n", shield_motor_decide(&m, true, 12, 12, false, 240000));
    printf("m_retry_has_priority %d\n", shield_motor_decide(&m, true, 12, 12, false, 246000));
    shield_motor_stop_sent(&m);
    printf("m_resume_after_stop %d\n", shield_motor_decide(&m, true, 12, 12, false, 247000));
    printf("m_explicit_stop_has_priority %d\n", shield_motor_decide(&m, true, 12, 12, true, 248000));

    // Registry.
    drivers_reset();
    drivers_set_present(DRV_ULTRASONIC, true, 3, 0);
    for (int i = 0; i < 21; ++i) drivers_note_ok(DRV_ULTRASONIC, 1000000 + i * 50000);
    drivers_note_error(DRV_ULTRASONIC);
    driver_health_t h = drivers_get(DRV_ULTRASONIC);
    printf("reg ok %d block %d errors %u events %u rate_mhz %u last %lld name %s\n", h.ok, h.block, h.errors,
           h.events, h.rate_mhz, (long long)h.last_us, drivers_name(DRV_ULTRASONIC));
    driver_health_t p = {.ok = true, .addr = 0x69, .errors = 2};
    drivers_publish(DRV_IMU, &p);
    driver_health_t g = drivers_get(DRV_IMU);
    printf("pub %d 0x%x %u %s\n", g.ok, g.addr, g.errors, drivers_name(DRV_IMU));
    printf("sensor_map %d %d %d %d %d\n", (int)drivers_for_sensor(0), (int)drivers_for_sensor(1),
           (int)drivers_for_sensor(2), (int)drivers_for_sensor(3), (int)drivers_for_sensor(9));
    for (int i = 0; i < DRV_COUNT; ++i) printf("name %s\n", drivers_name(i));
    return 0;
}
"""

# Golden bytes: the owner's private registry encoder (makeblock/mbuild/engine.build_request,
# registry.py:76-84 0x630F set_report_mode = 127 ('BYTE','long'); :341-359 0x6320 report modes
# 123..127, get_color = 6), reproduced with its codec; the get_centimeter reply decodes with the
# registry to 300.0 (frame.build/codec.encode_value for the synthetic 123.4 cm reply).
EXPECTED_FRAMES = {
    "rm1": "f0 03 63 0f 7f 01 32 00 00 00 00 27 f7",
    "rm2": "f0 03 63 0f 7f 00 00 00 00 00 00 74 f7",
    "rm3": "f0 01 63 0f 7f 01 20 0d 06 00 00 26 f7",
    "rm4": "f0 04 63 20 7c 01 64 00 00 00 00 68 f7",
    "rm5": "f0 04 63 20 7b 01 2c 02 00 00 00 31 f7",
    "q1": "f0 04 63 20 06 0d f7",
}


@pytest.fixture(scope="module")
def lines(tmp_path_factory):
    if shutil.which("cc") is None:
        pytest.skip("no host C compiler")
    tmp = tmp_path_factory.mktemp("drivers")
    source = tmp / "driver.c"
    source.write_text(DRIVER)
    binary = tmp / "driver"
    result = subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Werror", f"-I{CORE}", str(source),
         *(str(CORE / name) for name in ("mbuild_frames.c", "drivers.c", "ultrasonic.c",
                                         "quad_color.c", "shield_motor.c")),
         "-lm", "-o", str(binary)],
        capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    out = subprocess.run([str(binary)], capture_output=True, text=True, check=True).stdout
    return out.splitlines()


def _get(lines, prefix):
    matches = [line for line in lines if line.startswith(prefix + " ") or line == prefix]
    assert len(matches) == 1, (prefix, matches)
    return matches[0]


def test_report_mode_frames_match_registry_encoder(lines):
    for tag, expected in EXPECTED_FRAMES.items():
        assert _get(lines, tag) == f"{tag} {expected}"
    assert _get(lines, "bc1") == "bc1 f0 02 63 20 10 05 1a f7"


def test_measured_block3_reply_decodes_to_no_echo(lines):
    # f0 03 63 0f 01 00 00 58 1c 04 6e f7: the registry decodes 300.0 cm -> out of range.
    assert _get(lines, "hit_measured") == "hit_measured 1"
    assert _get(lines, "take_measured") == "take_measured 1 result 1 mm 0 rt 1000"  # MBUILD_NO_ECHO
    assert _get(lines, "take_again") == "take_again 0"


def test_valid_reply_at_enumerated_block(lines):
    assert _get(lines, "hit_valid") == "hit_valid 1"
    assert _get(lines, "take_valid") == "take_valid 1 result 2 mm 1234"  # MBUILD_SAMPLE, 123.4 cm


def test_other_block_bad_checksum_and_noise(lines):
    assert _get(lines, "hit_wrong_block") == "hit_wrong_block 0"
    assert _get(lines, "hit_bad_checksum") == "hit_bad_checksum 0 bad 1"
    assert _get(lines, "hit_noise") == "hit_noise 1"
    assert _get(lines, "counters") == "counters push 3 no_echo 1 bad 0"


def test_push_poll_state_machine(lines):
    assert _get(lines, "cfg_unenumerated") == "cfg_unenumerated 0"
    assert _get(lines, "active_before") == "active_before 0"
    assert _get(lines, "cfg") == "cfg f0 03 63 0f 7f 02 1e 00 00 00 00 14 f7"
    assert _get(lines, "cfg_again") == "cfg_again 0"
    assert _get(lines, "active_no_push") == "active_no_push 0"  # polling until a push arrives
    assert _get(lines, "active_after_push") == "active_after_push 1"
    assert _get(lines, "active_59ms") == "active_59ms 1"
    assert _get(lines, "active_61ms") == "active_61ms 0 fallbacks 1"  # no push in 2 periods
    assert _get(lines, "retry_early") == "retry_early 0"
    assert _get(lines, "retry_late") == "retry_late 13"  # report mode re-sent after 2 s
    assert _get(lines, "cfg_off") == "cfg_off f0 03 63 0f 7f 00 00 00 00 00 00 74 f7"
    assert _get(lines, "active_off") == "active_off 0"


def test_quad_color_push_and_poll(lines):
    assert _get(lines, "q_idle") == "q_idle 0"
    assert _get(lines, "q_cfg") == "q_cfg f0 04 63 20 7c 02 64 00 00 00 00 69 f7"
    assert _get(lines, "q_poll") == "q_poll f0 04 63 20 06 0d f7"
    assert _get(lines, "q_reply") == "q_reply 1 poll_rx 1 push_rx 0"
    assert _get(lines, "q_push") == "q_push 1 poll_rx 1 push_rx 1"
    assert _get(lines, "q_quiet") == "q_quiet 0"
    assert _get(lines, "q_read") == "q_read 1 1234 seq 2"
    assert _get(lines, "q_poll2") == "q_poll2 f0 04 63 20 06 0d f7"
    assert _get(lines, "q_fallbacks") == "q_fallbacks 1"


def test_quad_color_on_change_with_keepalive_and_demotion(lines):
    assert _get(lines, "oc_mode") == "oc_mode 1 fresh_us 2000000"
    assert _get(lines, "oc_cfg") == "oc_cfg f0 04 63 20 7c 01 64 00 00 00 00 68 f7"       # report mode byte 1
    assert _get(lines, "oc_first_poll") == "oc_first_poll f0 04 63 20 06 0d f7"
    assert _get(lines, "oc_quiet") == "oc_quiet 0"
    assert _get(lines, "oc_pushes") == "oc_pushes 1 pushing 1"
    assert _get(lines, "oc_quiet2") == "oc_quiet2 0"
    assert _get(lines, "oc_keepalive") == "oc_keepalive f0 04 63 20 06 0d f7"
    assert _get(lines, "oc_keepalives") == "oc_keepalives 1 pending 1"
    assert _get(lines, "oc_after_ka") == "oc_after_ka poll_rx 2 missed 0 mode 1"
    assert _get(lines, "oc_missed1") == "oc_missed1 1 mode 1"
    assert _get(lines, "oc_missed2") == "oc_missed2 0 mode 2 demotions 1"
    assert _get(lines, "oc_periodic_cfg") == "oc_periodic_cfg f0 04 63 20 7c 02 64 00 00 00 00 69 f7"
    assert _get(lines, "oc_alive") == "oc_alive 1"
    assert _get(lines, "oc_dead") == "oc_dead pushing 0 poll_len 13 fallbacks 1"  # silent: report mode re-sent, polling follows


def test_shield_motor_sends_on_change_plus_keepalive(lines):
    # 0 idle, 1 send speed, 2 send stop
    assert _get(lines, "m1") == "m1 1"
    assert _get(lines, "m_same_10ms") == "m_same_10ms 0"
    assert _get(lines, "m_change_10ms") == "m_change_10ms 0"  # rate limit 20 ms
    assert _get(lines, "m_change_30ms") == "m_change_30ms 1"
    assert _get(lines, "m_same_70ms") == "m_same_70ms 0"       # 70 ms since last frame: below the 75 ms keep-alive
    assert _get(lines, "m_same_80ms") == "m_same_80ms 1"       # keep-alive at 75 ms
    assert _get(lines, "m_same_after") == "m_same_after 0"
    assert _get(lines, "m_stop") == "m_stop 2"
    assert _get(lines, "m_resume") == "m_resume 1"
    assert _get(lines, "m_counts") == "m_counts changed 3 keepalive 1 stops 1"


def test_shield_motor_retries_failed_stop_before_admitting_speed(lines):
    assert _get(lines, "m_request_lost") == "m_request_lost 2"
    assert _get(lines, "m_failed_stop_blocks_speed") == "m_failed_stop_blocks_speed 0"
    assert _get(lines, "m_retry_has_priority") == "m_retry_has_priority 2"
    assert _get(lines, "m_resume_after_stop") == "m_resume_after_stop 1"
    assert _get(lines, "m_explicit_stop_has_priority") == "m_explicit_stop_has_priority 2"


def test_driver_registry(lines):
    reg = _get(lines, "reg").split()
    assert reg[:9] == ["reg", "ok", "1", "block", "3", "errors", "1", "events", "21"]
    assert reg[-1] == "ultrasonic"
    rate = int(reg[reg.index("rate_mhz") + 1])
    assert 19000 <= rate <= 22000  # 50 ms events -> about 20 Hz
    assert _get(lines, "pub") == "pub 1 0x69 2 imu"
    assert _get(lines, "sensor_map") == "sensor_map 4 1 1 2 10"
    names = [line.split()[1] for line in lines if line.startswith("name ")]
    assert names == ["shield_motor", "encoders", "ultrasonic", "quad_color", "battery", "chain",
                     "leds", "lcd_pins", "imu", "gamepad"]
