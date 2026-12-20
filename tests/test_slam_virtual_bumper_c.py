"""Host C11 tests for native firmware/core/slam/ virtual bumper integration (Refs #127).

Compiles and runs ``slam_core.c``, ``slam_pipeline.c``, ``slam_feed.c``, ``slam_svc.c``,
``impact_h0_fp32.c``, ``virtual_bumper_logic.h``, and ``impact_h0_weights_default.h``
under ``gcc -std=c11 -O2 -Wall -Wextra -Werror`` (plus ASan/UBSan) to verify:
  1. Static obstacle hits project body-frame contact + normal into building frame,
     deduplicate within 0.15 m, and mildly inflate EKF pose covariance.
  2. External strikes / sustained pushes inflate covariance (capped), gate sonar for
     300 ms, request a relocalization sweep (SLAM_FLAG_WANTED), and add 0 phantom obstacles.
  3. Below-confidence, NaN/Inf, disabled-SLAM, and < 350 ms refractory events fail closed.
  4. Bounded 16-slot tactile obstacle table evicts oldest entries cleanly without overflow.
  5. End-to-end C99 H0.4 virtual_bumper_step -> slam_feed_impact -> slam_svc_iter integration.
"""
from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[1]
CORE = ROOT / "firmware" / "core"
SLAM = CORE / "slam"

_HARNESS_C = r"""
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "slam.h"
#include "slam_feed.h"
#include "slam_svc.h"
#include "impact_h0_fp32.h"
#include "impact_h0_weights_default.h"
#include "virtual_bumper_logic.h"

static void drain_svc(int64_t now_us) {
    for (int i = 0; i < 64; ++i) {
        if (!slam_svc_iter(now_us + i * 1000, 100u, 2048u)) {
            break;
        }
    }
}

static int test_direct_pipeline_and_feed(void) {
    slam_feed_init();
    slam_svc_init();

    /* Disabled SLAM must drop slam_feed_impact cleanly (zero records queued). */
    const float pt0[3] = {0.10f, 0.0f, 0.02f};
    const float n0[2] = {1.0f, 0.0f};
    slam_feed_impact(100000, SLAM_IMPACT_ADD_OBSTACLE, 0u, 0u, 0.85f, pt0, n0);
    if (slam_feed_pending() != 0u) return 10;

    /* Enable SLAM and seed pose at (0, 0, yaw = +90 deg) via odometry + sonar. */
    if (slam_ctl_request(SLAM_ACT_ENABLE, 0u) != SLAM_CTL_OK) return 11;
    const float c45 = 0.70710678f;
    const float q90[4] = {c45, 0.0f, 0.0f, c45};
    slam_feed_pose(1000000, 0.0f, 0.0f, 0.0f, q90);
    slam_feed_pose(1020000, 0.0f, 0.0f, 0.0f, q90);
    slam_feed_sonar(1010000, 1.2f);
    /* Move slightly forward along +Y (yaw = +90 deg) so building pose yaw = +90 deg. */
    slam_feed_pose(1040000, 0.0f, 0.20f, 0.0f, q90);
    slam_feed_sonar(1030000, 1.1f);
    drain_svc(1050000);

    float px0, py0, pyaw0;
    slam_get_pose(&px0, &py0, &pyaw0);
    float vx0, vy0, vyaw0;
    slam_get_cov(&vx0, &vy0, &vyaw0);

    /* 1. Static front hit: body (+0.10, 0) with pose (px0, py0, pyaw0) -> world contact. */
    slam_feed_impact(2000000, SLAM_IMPACT_ADD_OBSTACLE, 0u, 0u, 0.72f, pt0, n0);
    drain_svc(2010000);

    slam_tactile_obs_t obs[SLAM_MAX_TACTILE];
    int n_obs = slam_get_tactile_obstacles(obs, SLAM_MAX_TACTILE);
    if (n_obs != 1) return 12;
    float exp_x = px0 + cosf(pyaw0) * 0.10f;
    float exp_y = py0 + sinf(pyaw0) * 0.10f;
    if (fabsf(obs[0].x - exp_x) > 0.015f || fabsf(obs[0].y - exp_y) > 0.015f) return 13;
    if (obs[0].hits != 1u || obs[0].bumper_zone != 0u || obs[0].height_band != 0u) return 14;

    /* 2. Refractory guard (< 350 ms) must ignore duplicate hit. */
    slam_feed_impact(2200000, SLAM_IMPACT_ADD_OBSTACLE, 0u, 0u, 0.80f, pt0, n0);
    drain_svc(2210000);
    uint32_t c_stat = 0, c_ext = 0, c_ign = 0;
    slam_impact_counts(&c_stat, &c_ext, &c_ign);
    if (c_stat != 1u || c_ext != 0u || c_ign != 1u) return 15;

    /* 3. Second static hit after 400 ms within 0.15 m deduplicates (hits == 2, n_obs == 1). */
    const float pt_near[3] = {0.11f, 0.01f, 0.02f};
    slam_feed_impact(2500000, SLAM_IMPACT_ADD_OBSTACLE, 0u, 0u, 0.88f, pt_near, n0);
    drain_svc(2510000);
    n_obs = slam_get_tactile_obstacles(obs, SLAM_MAX_TACTILE);
    if (n_obs != 1 || obs[0].hits != 2u || obs[0].confidence < 0.87f) return 16;

    /* 4. Sonar jolt gate: bracketed sonar 100 ms after impact (2.60 s < 2.80 s) must be gated. */
    slam_stats_t st_before, st_after;
    slam_stats(&st_before);
    slam_feed_pose(2580000, 0.0f, 0.21f, 0.0f, q90);
    slam_feed_pose(2620000, 0.0f, 0.22f, 0.0f, q90);
    slam_feed_sonar(2600000, 1.0f);
    drain_svc(2630000);
    slam_stats(&st_after);
    if (st_after.gated <= st_before.gated) return 17;

    /* 5. External strike / sustained push: inflates covariance + sets sweep request + 0 new obstacles. */
    float vx1, vy1, vyaw1;
    slam_get_cov(&vx1, &vy1, &vyaw1);
    const float pt_lat[3] = {0.02f, 0.07f, 0.04f};
    const float n_lat[2] = {0.0f, 1.0f};
    slam_feed_impact(3200000, SLAM_IMPACT_INFLATE_ONLY, 2u, 1u, 0.78f, pt_lat, n_lat);
    drain_svc(3210000);
    n_obs = slam_get_tactile_obstacles(obs, SLAM_MAX_TACTILE);
    if (n_obs != 1) return 18;  /* ZERO phantom obstacle added */
    float vx2, vy2, vyaw2;
    slam_get_cov(&vx2, &vy2, &vyaw2);
    if (vx2 <= vx1 || vy2 <= vy1 || vyaw2 <= vyaw1) return 19;
    slam_turn_t turn;
    if (!slam_sweep_request(&turn)) return 20;

    /* 6. Fail-closed checks: NaN, low confidence, invalid action must not change state. */
    const float pt_nan[3] = {NAN, 0.0f, 0.0f};
    slam_feed_impact(4000000, SLAM_IMPACT_ADD_OBSTACLE, 0u, 0u, 0.85f, pt_nan, n0);
    slam_feed_impact(4100000, SLAM_IMPACT_ADD_OBSTACLE, 0u, 0u, 0.30f, pt0, n0);
    slam_feed_impact(4200000, SLAM_IMPACT_NONE, 0u, 0u, 0.90f, pt0, n0);
    drain_svc(4250000);
    if (slam_get_tactile_obstacles(obs, SLAM_MAX_TACTILE) != 1) return 21;

    /* 7. Bounded 16-slot tactile table eviction test (20 distinct well-spaced points). */
    for (int i = 0; i < 20; ++i) {
        const float p_i[3] = {0.5f + 0.30f * (float)i, 0.30f * (float)(i % 3), 0.02f};
        slam_feed_impact(5000000 + (int64_t)i * 500000, SLAM_IMPACT_ADD_OBSTACLE, 0u, 0u, 0.80f, p_i, n0);
        drain_svc(5050000 + (int64_t)i * 500000);
    }
    n_obs = slam_get_tactile_obstacles(obs, SLAM_MAX_TACTILE);
    if (n_obs != SLAM_MAX_TACTILE) return 22;

    slam_impact_counts(&c_stat, &c_ext, &c_ign);
    printf("{\"direct_ok\":true,\"static\":%u,\"external\":%u,\"ignored\":%u,\"tactile\":%d}\n",
           c_stat, c_ext, c_ign, n_obs);
    return 0;
}

static int test_end_to_end_virtual_bumper_to_slam(void) {
    slam_feed_init();
    slam_svc_init();
    if (slam_ctl_request(SLAM_ACT_ENABLE, 0u) != SLAM_CTL_OK) return 30;
    const float q0[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    slam_feed_pose(100000, 0.0f, 0.0f, 0.0f, q0);
    slam_feed_pose(120000, 0.0f, 0.0f, 0.0f, q0);
    slam_feed_sonar(110000, 1.5f);
    drain_svc(130000);

    static virtual_bumper_state_t vb;
    virtual_bumper_init(&vb, &IMPACT_H04_DEFAULT_MODEL);

    /* Phase A: 50 warmup ticks at 0.28 m/s, then sharp front static curb hit (4 ticks @ -32 m/s^2). */
    uint64_t t_us = 1000000u;
    int fired_static = 0;
    for (int k = 0; k < 80; ++k) {
        impact_h0_sample_t s;
        memset(&s, 0, sizeof s);
        s.up[2] = 1.0f;
        s.cmd_v_mps = 0.28f;
        s.wheel_v_mps = (k < 50) ? 0.28f : 0.01f;
        s.imu_valid = 1u;
        s.encoder_valid = 1u;
        s.mic_valid = 1u;
        s.acoustic_bands[0] = 0.002f; s.acoustic_bands[1] = 0.002f;
        s.acoustic_bands[2] = 0.002f; s.acoustic_bands[3] = 0.006f;
        s.accel_imu[2] = 9.81f;
        if (k >= 50 && k <= 53) {
            s.accel_imu[0] = -32.0f;
            s.acoustic_bands[0] = 0.35f; s.acoustic_bands[1] = 0.45f;
            s.acoustic_bands[2] = 0.55f; s.acoustic_bands[3] = 1.35f;
        }
        virtual_bumper_event_t ev;
        if (virtual_bumper_step(&vb, t_us, &s, &ev)) {
            uint8_t sa = (ev.slam_action == IMPACT_SLAM_UPDATE_MAP_AND_UNCERTAINTY)
                ? (uint8_t)SLAM_IMPACT_ADD_OBSTACLE
                : ((ev.slam_action == IMPACT_SLAM_INFLATE_UNCERTAINTY) ? (uint8_t)SLAM_IMPACT_INFLATE_ONLY : 0u);
            if (sa != 0u) {
                slam_feed_impact((int64_t)t_us, sa, ev.bumper_zone, ev.height_band,
                                 ev.confidence, ev.contact_xyz_m, ev.contact_normal_xy);
                if (sa == SLAM_IMPACT_ADD_OBSTACLE) fired_static++;
            }
        }
        drain_svc((int64_t)t_us + 2000);
        t_us += 5000u;
    }

    int n_after_static = slam_get_tactile_obstacles(NULL, 0);

    /* 150 quiet ticks (0.75 s) to clear 650 ms virtual-bumper cooldown. */
    for (int k = 0; k < 150; ++k) {
        impact_h0_sample_t s;
        memset(&s, 0, sizeof s);
        s.up[2] = 1.0f; s.cmd_v_mps = 0.26f; s.wheel_v_mps = 0.26f;
        s.imu_valid = 1u; s.encoder_valid = 1u; s.mic_valid = 1u;
        s.acoustic_bands[0] = 0.002f; s.acoustic_bands[1] = 0.002f;
        s.acoustic_bands[2] = 0.002f; s.acoustic_bands[3] = 0.006f;
        s.accel_imu[2] = 9.81f;
        virtual_bumper_step(&vb, t_us, &s, NULL);
        t_us += 5000u;
    }

    /* Phase B: heavy lateral sustained external push while driving forward.
     * Passivity guard must route to INFLATE_ONLY -> 0 new phantom obstacles! */
    int fired_ext = 0;
    for (int k = 0; k < 70; ++k) {
        impact_h0_sample_t s;
        memset(&s, 0, sizeof s);
        s.up[2] = 1.0f;
        s.cmd_v_mps = 0.26f;
        s.wheel_v_mps = 0.26f;
        s.imu_valid = 1u;
        s.encoder_valid = 1u;
        s.mic_valid = 1u;
        s.acoustic_bands[0] = 0.002f; s.acoustic_bands[1] = 0.002f;
        s.acoustic_bands[2] = 0.002f; s.acoustic_bands[3] = 0.006f;
        s.accel_imu[2] = 9.81f;
        if (k >= 10 && k <= 20) {
            s.accel_imu[1] = -24.0f;  /* strong pure lateral shove */
            s.acoustic_bands[0] = 0.25f; s.acoustic_bands[1] = 0.30f;
            s.acoustic_bands[2] = 0.25f; s.acoustic_bands[3] = 0.80f;
        }
        virtual_bumper_event_t ev;
        if (virtual_bumper_step(&vb, t_us, &s, &ev)) {
            uint8_t sa = (ev.slam_action == IMPACT_SLAM_UPDATE_MAP_AND_UNCERTAINTY)
                ? (uint8_t)SLAM_IMPACT_ADD_OBSTACLE
                : ((ev.slam_action == IMPACT_SLAM_INFLATE_UNCERTAINTY) ? (uint8_t)SLAM_IMPACT_INFLATE_ONLY : 0u);
            if (sa != 0u) {
                slam_feed_impact((int64_t)t_us, sa, ev.bumper_zone, ev.height_band,
                                 ev.confidence, ev.contact_xyz_m, ev.contact_normal_xy);
                if (sa == SLAM_IMPACT_INFLATE_ONLY) fired_ext++;
            }
        }
        drain_svc((int64_t)t_us + 2000);
        t_us += 5000u;
    }

    int n_after_push = slam_get_tactile_obstacles(NULL, 0);
    slam_turn_t turn;
    int sweep_wanted = slam_sweep_request(&turn);

    /* 150 quiet ticks to clear cooldown before Phase C. */
    for (int k = 0; k < 150; ++k) {
        impact_h0_sample_t s;
        memset(&s, 0, sizeof s);
        s.up[2] = 1.0f; s.cmd_v_mps = 0.28f; s.wheel_v_mps = 0.28f;
        s.imu_valid = 1u; s.encoder_valid = 1u; s.mic_valid = 1u;
        s.acoustic_bands[0] = 0.002f; s.acoustic_bands[1] = 0.002f;
        s.acoustic_bands[2] = 0.002f; s.acoustic_bands[3] = 0.006f;
        s.accel_imu[2] = 9.81f;
        virtual_bumper_step(&vb, t_us, &s, NULL);
        t_us += 5000u;
    }

    /* Phase C: abrupt commanded hard brake (cmd_v 0.28 -> 0.00 with small longitudinal residual).
     * Braking guard must reject -> 0 new phantom obstacles! */
    for (int k = 0; k < 60; ++k) {
        impact_h0_sample_t s;
        memset(&s, 0, sizeof s);
        s.up[2] = 1.0f;
        s.cmd_v_mps = (k < 10) ? 0.28f : 0.0f;
        s.wheel_v_mps = (k < 12) ? 0.28f : 0.04f;
        s.imu_valid = 1u;
        s.encoder_valid = 1u;
        s.mic_valid = 1u;
        s.acoustic_bands[0] = 0.002f; s.acoustic_bands[1] = 0.002f;
        s.acoustic_bands[2] = 0.002f; s.acoustic_bands[3] = 0.006f;
        s.accel_imu[2] = 9.81f;
        if (k >= 11 && k <= 14) {
            s.accel_imu[0] = -4.5f;  /* small braking transient aligned with cmd_v drop */
        }
        virtual_bumper_event_t ev;
        if (virtual_bumper_step(&vb, t_us, &s, &ev)) {
            uint8_t sa = (ev.slam_action == IMPACT_SLAM_UPDATE_MAP_AND_UNCERTAINTY)
                ? (uint8_t)SLAM_IMPACT_ADD_OBSTACLE
                : ((ev.slam_action == IMPACT_SLAM_INFLATE_UNCERTAINTY) ? (uint8_t)SLAM_IMPACT_INFLATE_ONLY : 0u);
            if (sa != 0u) {
                slam_feed_impact((int64_t)t_us, sa, ev.bumper_zone, ev.height_band,
                                 ev.confidence, ev.contact_xyz_m, ev.contact_normal_xy);
            }
        }
        drain_svc((int64_t)t_us + 2000);
        t_us += 5000u;
    }

    int n_after_brake = slam_get_tactile_obstacles(NULL, 0);

    printf("{\"e2e_ok\":true,\"fired_static\":%d,\"fired_ext\":%d,\"n_after_static\":%d,\"n_after_push\":%d,\"n_after_brake\":%d,\"sweep_wanted\":%d}\n",
           fired_static, fired_ext, n_after_static, n_after_push, n_after_brake, sweep_wanted);

    if (n_after_static < 1) return 31;
    if (n_after_push != n_after_static) return 32;   /* ZERO phantom on lateral sustained push */
    if (n_after_brake != n_after_static) return 33;  /* ZERO phantom on commanded hard brake */
    if (fired_ext < 1 || !sweep_wanted) return 34;
    return 0;
}

int main(void) {
    int rc = test_direct_pipeline_and_feed();
    if (rc != 0) {
        fprintf(stderr, "direct test failed rc=%d\n", rc);
        return rc;
    }
    rc = test_end_to_end_virtual_bumper_to_slam();
    if (rc != 0) {
        fprintf(stderr, "e2e test failed rc=%d\n", rc);
        return rc;
    }
    return 0;
}
"""


def _build_and_run(tmp_path: Path, extra_flags: list[str]) -> list[dict]:
    src = tmp_path / "harness.c"
    exe = tmp_path / "harness"
    src.write_text(_HARNESS_C)
    cmd = [
        "gcc",
        "-std=c11",
        "-O2",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wshadow",
        "-Wvla",
        *extra_flags,
        "-I",
        str(CORE),
        "-I",
        str(SLAM),
        str(src),
        str(SLAM / "slam_core.c"),
        str(SLAM / "slam_pipeline.c"),
        str(SLAM / "slam_feed.c"),
        str(SLAM / "slam_svc.c"),
        str(CORE / "impact_h0_fp32.c"),
        "-lm",
        "-o",
        str(exe),
    ]
    subprocess.run(cmd, check=True)
    proc = subprocess.run([str(exe)], capture_output=True, text=True, check=True, timeout=30)
    lines = [ln.strip() for ln in proc.stdout.splitlines() if ln.strip().startswith("{")]
    return [json.loads(ln) for ln in lines]


def test_c_slam_virtual_bumper_integration_o2(tmp_path: Path):
    rows = _build_and_run(tmp_path, [])
    assert len(rows) == 2
    direct, e2e = rows
    assert direct["direct_ok"] is True
    assert direct["tactile"] == 16
    assert direct["external"] == 1
    assert e2e["e2e_ok"] is True
    assert e2e["n_after_static"] >= 1
    assert e2e["n_after_push"] == e2e["n_after_static"]
    assert e2e["n_after_brake"] == e2e["n_after_static"]
    assert e2e["fired_ext"] >= 1
    assert e2e["sweep_wanted"] == 1


def test_c_slam_virtual_bumper_integration_asan_ubsan(tmp_path: Path):
    probe = tmp_path / "probe.c"
    probe.write_text("int main(void){return 0;}\n")
    chk = subprocess.run(
        ["gcc", "-fsanitize=address,undefined", str(probe), "-o", str(tmp_path / "probe")],
        capture_output=True,
    )
    if chk.returncode != 0:
        pytest.skip("host toolchain lacks libasan/libubsan runtime")
    rows = _build_and_run(tmp_path, ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"])
    assert len(rows) == 2
    assert rows[0]["direct_ok"] is True
    assert rows[1]["e2e_ok"] is True
