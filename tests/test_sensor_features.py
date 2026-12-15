"""Feature extraction on the synthetic session (openmbot/sensor_synth.py): pitch, onsets, IMU, colour."""
import numpy as np
import pytest

from openmbot import sensor_features as F
from openmbot.sensor_synth import BASE_US, IMPACTS, AUDIO_ONLY, IMU_ONLY, LINES, PITCH_A, PITCH_B, make_session


@pytest.fixture(scope="module")
def data():
    return make_session(seed=0)


@pytest.fixture(scope="module")
def pitch(data):
    x = data.audio.astype(float) / 32768
    times, freqs, power = F.spectrogram(x, data.audio_rate)
    return F.track_motor_pitch(power, freqs, times), (times, freqs, power)


def test_pitch_tracking_error(data, pitch):
    track, _ = pitch
    truth = data.meta["truth"]
    f0 = np.interp(track.t_s, truth["f0_t_s"], truth["f0_hz"])
    # compare where the whine is steady (not within 0.6 s of a speed change) and no impact burst is near
    steady = np.interp(track.t_s, truth["f0_t_s"], np.abs(np.gradient(truth["f0_hz"], truth["f0_t_s"]))) < 20
    for te in list(IMPACTS) + list(AUDIO_ONLY):
        steady &= np.abs(track.t_s - te) > 0.2
    sel = steady & (f0 > 100)
    err = np.abs(track.f0_hz[sel] - f0[sel])
    assert sel.sum() > 800
    assert np.isfinite(err).mean() > 0.97, "whine must be tracked in nearly every steady frame"
    assert np.nanmedian(err) < 5.0
    assert np.nanpercentile(err, 95) < 20.0


def test_pitch_silent_when_idle(data, pitch):
    track, _ = pitch
    idle = (track.t_s > 0.5) & (track.t_s < 3.5)
    assert np.isnan(track.f0_hz[idle]).mean() > 0.9


def test_speed_to_pitch_map_is_learned(data, pitch):
    track, _ = pitch
    t_us = data.audio_t0_us + track.t_s * 1e6
    wt, vl, vr = F.wheel_side_speeds(data.wheel_t_us, data.wheel_left_m, data.wheel_right_m)
    speed = F.sample_at(t_us, wt, 0.5 * (np.abs(vl) + np.abs(vr)))
    fit = F.fit_pitch_speed(speed, track.f0_hz, track.conf)
    assert fit["b"] == pytest.approx(PITCH_B, rel=0.04)
    assert fit["a"] == pytest.approx(PITCH_A, abs=12)
    assert fit["sigma"] < 8


def test_pitch_residual_is_negative_under_load():
    fit = {"a": 120.0, "b": 1100.0}
    res = F.pitch_residual([0.2, 0.2], [340.0, 250.0], fit)
    assert res[0] == pytest.approx(0, abs=1e-9) and res[1] == pytest.approx(-90)


def test_fit_needs_enough_voiced_frames():
    assert np.isnan(F.fit_pitch_speed([0.2] * 3, [300.0] * 3)["a"])


def test_onsets_find_every_burst_and_no_motor_start(data):
    on = F.detect_onsets(data.audio.astype(float) / 32768, data.audio_rate)
    truth = sorted(list(IMPACTS) + list(AUDIO_ONLY))
    lat = data.meta["truth"]["audio_latency_s"]
    pairs = F.match_times(np.array(truth) + lat, on.t_s, 0.03)
    assert len(pairs) == len(truth)
    assert len(on.t_s) == len(truth), "no extra onsets (motor starts, floor noise)"
    assert (on.flatness > 0.3).all() and (on.decay_db > 8).all()


def test_band_energy_and_centroid_separate_the_floors(data):
    x = data.audio.astype(float) / 32768
    times, freqs, power = F.spectrogram(x, data.audio_rate)
    cen = F.spectral_centroid(power, freqs)
    a = cen[(times > 16) & (times < 19)].mean()      # floor A, 0.4 m/s
    b = cen[(times > 36) & (times < 43)].mean()      # floor B
    assert b > 1.5 * a
    bands = F.band_energies(power, freqs)
    assert bands["air"][(times > 36) & (times < 43)].mean() > 10 * bands["air"][(times > 16) & (times < 19)].mean()


def test_goertzel_matches_the_fft_bin():
    rate, n = 16000, 256
    t = np.arange(n * 4) / rate
    x = np.sin(2 * np.pi * 1000 * t)             # 1000 Hz is exactly bin 16 of 256
    times, p = F.goertzel_power(x, rate, [500, 1000, 2000], block=n)
    assert p.shape == (4, 3) and (p[:, 1] > 100 * p[:, 0]).all() and (p[:, 1] > 100 * p[:, 2]).all()
    fft = np.abs(np.fft.rfft(x[:n])) ** 2 / n
    assert p[0, 1] == pytest.approx(fft[16], rel=1e-6)


def test_remove_gravity_keeps_a_spike_and_drops_the_offset():
    t = np.arange(0, 6, 0.02) * 1e6
    acc = np.tile([0.0, 0.0, 1.0], (len(t), 1))
    acc[150, 0] += 0.5
    hp = F.remove_gravity(t, acc, tau_s=0.5)
    assert abs(hp[100:140, 2]).max() < 1e-3 and abs(hp[150, 0]) > 0.4


def test_vibration_band_is_clipped_to_the_stream_rate(data):
    hp = F.remove_gravity(data.imu_t_us, data.imu_acc)
    t, power, band = F.vibration_band_power(data.imu_t_us, hp)
    assert band[1] <= 0.45 * 50 + 1e-9, "50 Hz SCALED_IMU cannot see 50 Hz vibration"
    drive = power[(t - BASE_US > 36e6) & (t - BASE_US < 43e6)].mean()
    still = power[(t - BASE_US > 21e6) & (t - BASE_US < 25e6)].mean()
    assert drive > 5 * still


def test_impulses_match_the_impacts(data):
    hp = data.imu_acc - np.stack([F.moving_median(data.imu_acc[:, i], 7) for i in range(3)], axis=1)
    t, g, z = F.detect_impulses(data.imu_t_us, hp)
    truth = sorted(list(IMPACTS) + list(IMU_ONLY))
    pairs = F.match_times((np.array(truth) * 1e6) + BASE_US, t, 30_000)
    assert len(pairs) == len(truth) and len(t) == len(truth)


def test_tilt_and_jerk(data):
    roll, pitch = F.tilt_deg(np.array([[0, 0, 1.0], [-0.5, 0, 0.866]]))
    assert pitch[0] == pytest.approx(0) and pitch[1] == pytest.approx(30, abs=0.1) and roll[1] == pytest.approx(0)
    j = F.jerk(np.array([0, 1e6, 2e6]), np.array([[0, 0, 0], [1, 0, 0], [1, 0, 0.0]]))
    assert j.tolist() == [0.0, 1.0, 0.0]


def test_wheel_motion_and_hold(data):
    t, v, w = F.wheel_motion(data.wheel_t_us, data.wheel_left_m, data.wheel_right_m)
    sel = (t - BASE_US > 8e6) & (t - BASE_US < 12e6)
    assert v[sel].mean() == pytest.approx(0.2, abs=0.01) and abs(w[sel].mean()) < 0.02
    spin = (t - BASE_US > 66e6) & (t - BASE_US < 69e6)
    assert w[spin].mean() == pytest.approx(1.0, abs=0.05)
    assert F.hold_at(np.array([0.5, 1.5, 2.5]), np.array([1.0, 2.0]), np.array([10.0, 20.0])).tolist() == [0.0, 10.0, 20.0]


def test_range_rate_tracks_closing_speed(data):
    rr = F.range_rate(data.sonar_t_us, data.sonar_m)
    sel = (data.sonar_t_us - BASE_US > 6e6) & (data.sonar_t_us - BASE_US < 12e6)
    assert -rr[sel].mean() == pytest.approx(0.2, abs=0.02)


def test_line_angle_from_four_crossing_times():
    y = np.array(F.DEFAULT_SPOT_Y_M)
    for angle in (0.0, 0.2, -0.3):
        v = 0.25
        t_us = (1.0 + y * np.tan(angle) / v) * 1e6
        got, rms = F.line_angle(t_us, v)
        assert got == pytest.approx(angle, abs=1e-6) and rms < 1
    assert F.line_angle([1e6, np.nan, np.nan, 2e6], 0.2) is None
    assert F.line_angle(t_us, 0.0) is None


def test_spot_crossings_detect_both_lines(data):
    crossings = F.spot_crossings(data.colour_t_us, data.colour)
    assert len(crossings) == 4 and all(len(c) == 2 for c in crossings)
    first = [(c[0] - BASE_US) / 1e6 for c in crossings]
    assert max(first) - min(first) > 0.02   # the tilted line reaches the spots at different times
    assert all(abs(f - LINES[0][0]) < 0.1 for f in first)


def test_resample_and_matching():
    t, x = F.resample_uniform(np.array([0, 1e6, 3e6]), np.array([0.0, 1.0, 3.0]), 2.0)
    assert t.tolist() == [0.0, 5e5, 1e6, 1.5e6, 2e6, 2.5e6] and x[3] == pytest.approx(1.5)
    assert F.match_times([1.0, 5.0], [1.02, 9.0], 0.05) == [(0, 0, pytest.approx(0.02))]
