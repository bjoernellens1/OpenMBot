"""Instrumented limit manoeuvres for the Gazebo mBot2 bench."""

import math

import numpy as np

from sim.gazebo.bench import measure_motion, place, window
from openmbot.model.mbot2_spec import SONAR_TUBE_FRONT_X, WHEEL_RADIUS_M, WHEEL_TRACK_M


# Values are body command linear speed in m/s, yaw rate in rad/s, and duration.
MANOEUVRES = {
    "full_throttle": ((-1.24, 0.05, 0), ((0.85, 0, 2.2), (0, 0, 0.75))),
    "spin_360": ((-0.25, -0.10, 0), ((0, 4.0, 3.2), (0, 0, 0.45))),
    "hard_corners": ((-0.65, -0.02, 0), ((0.76, 0, 0.44), (0.60, 3.5, 0.51),
                                        (0.60, -3.5, 0.60), (0.55, -1.7, 0.25), (0, 0, 0.65))),
    "constant_arc": ((-1.11, -0.61, 0), ((0.55, 0.95, 2.2), (0, 0, 0.45))),
    "split_traction": ((-0.95, 0.49, 0), ((0.78, 0, 1.0), (0, 0, 0.85))),
    "small_obstacles": ((-0.62, -0.42, 0), ((0.66, 0, 1.65), (0, 0, 0.55))),
    "left_wheel_chock": ((0.85, 0.20, 0), ((0.64, 0, 0.72), (0, 0, 0.6))),
    "wall_approach": ((0.55, -0.01, 0), ((0.65, 0, 2.2), (0, 0, 0.45))),
    "tip_recovery": ((-0.12, -0.10, 0), ((-0.78, 0, 0.85), (0.85, 0, 0.83),
                                          (0.40, 4.0, 0.44), (0, 0, 0.8))),
}

# Selectable only with --manoeuvre, so the default suite stays unchanged. Both
# start with the left tyre on the slick lane edge, as split_traction does.
EXTRA_MANOEUVRES = {
    "reverse_split_traction": ((-0.10, 0.49, 0), ((-0.78, 0, 1.0), (0, 0, 0.85))),
    "reversal_split": ((-0.95, 0.49, 0), ((0.80, 0, 0.55), (-0.75, 0, 0.75), (0, 0, 0.85))),
}


def score_segment(samples):
    truth = samples["truth"]
    wheels = samples["wheels"]
    stamps = np.array([t for t, _ in truth])
    pose = np.array([row for _, row in truth])
    w, x, y, z = pose[:, 3:].T
    yaw = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y*y + z*z)))
    roll = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x*x + y*y))
    heading = np.column_stack((1 - 2 * (y*y + z*z), 2 * (w*z + x*y), 2 * (x*z - w*y)))
    vel = np.gradient(pose[:, :3], stamps, axis=0)
    forward = (vel * heading).sum(axis=1)
    yaw_rate = np.gradient(yaw, stamps)
    pitch = np.arcsin(np.clip(-heading[:, 2], -1.0, 1.0))
    # Wheel encoders measure joint motion relative to the pitching chassis.
    tread_center = forward + WHEEL_RADIUS_M * np.gradient(pitch, stamps)
    expected = tread_center[:, None] + yaw_rate[:, None] * np.array([-WHEEL_TRACK_M, WHEEL_TRACK_M]) * 0.5
    wheel_t = np.array([t for t, _ in wheels])
    tread = WHEEL_RADIUS_M * np.array([row for _, row in wheels])[:, :, 1]
    measured = np.column_stack([np.interp(stamps, wheel_t, col) for col in tread.T])
    slip = np.max(np.abs(measured - expected), axis=1)
    masks = []
    for kind, samples_for_kind in samples.items():
        if not kind.startswith("contact"):
            continue
        hit_times = np.array([t for t, value in samples_for_kind if value])
        markers = np.clip(np.searchsorted(hit_times, stamps), 0, len(hit_times) - 1)
        if len(hit_times):
            before = np.maximum(0, markers - 1)
            offset = np.minimum(np.abs(hit_times[markers] - stamps), np.abs(hit_times[before] - stamps))
            masks.append(offset <= 0.012)
    results = measure_motion(truth, wheels, occupied=np.logical_or.reduce(masks) if masks else None)
    results.update({
        "peak_abs_chassis_m_s": round(float(np.max(np.abs(forward))), 3),
        "accel_abs_p99_m_s2": round(float(np.percentile(np.abs(np.gradient(forward, stamps)), 99)), 2),
        "yaw_travel_deg": round(float(np.degrees(np.abs(np.diff(yaw)).sum())), 1),
        "yaw_net_deg": round(float(np.degrees(yaw[-1] - yaw[0])), 1),
        "peak_abs_roll_deg": round(float(np.degrees(np.max(np.abs(roll)))), 2),
        "wheel_slip_p95_m_s": round(float(np.percentile(slip, 95)), 3),
        "peak_axle_rise_mm": round(float(np.max(pose[:, 2] - pose[0, 2]) * 1000), 2),
    })
    commands = [(t, request) for t, request in samples.get("command", ()) if request is not None]
    if commands:
        command_stamps = np.array([t for t, _ in commands])
        command_yaw = np.array([request[1] for _, request in commands])
        active = np.searchsorted(command_stamps, stamps, side="right") - 1
        requested_yaw = np.where(active >= 0, command_yaw[active], 0.0)
        results["yaw_rate_rms_error_rad_s"] = round(float(np.sqrt(np.mean((requested_yaw - yaw_rate)**2))), 3)
        changes = np.concatenate(([0.0], np.cumsum(np.diff(command_stamps) * command_yaw[:-1])))
        index = np.maximum(0, active)
        reference = np.where(active >= 0, changes[index] + requested_yaw * (stamps - command_stamps[index]), 0.0)
        error = yaw - yaw[0] - reference
        results["heading_rms_error_deg"] = round(float(np.degrees(np.sqrt(np.mean(error**2)))), 2)
        if commands[-1][1] == [0, 0]:
            stop = min(np.searchsorted(stamps, commands[-1][0]), len(stamps) - 1)
            if len(commands) == 2 and all(commands[0][1]):
                speed, rate = commands[0][1]
                start = min(np.searchsorted(stamps, commands[0][0]), stop)
                radius = speed / rate
                center = pose[start, :2] + radius * np.array([-np.sin(yaw[start]), np.cos(yaw[start])])
                radial_error = np.linalg.norm(pose[start:stop + 1, :2] - center, axis=1) - abs(radius)
                results["arc_radius_rms_error_m"] = round(float(np.sqrt(np.mean(radial_error**2))), 4)
            distance = np.dot(pose[-1, :3] - pose[stop, :3], heading[stop])
            results["forward_travel_after_stop_m"] = round(float(distance), 4)

    # The left tyre is constrained only when its motor pushes against a contact
    # while that tyre turns much more slowly than the free right tyre.
    motor = samples["motor_left"]
    motor_t = np.array([t for t, _ in motor])
    motor_target = np.array([row[0] for _, row in motor])
    torque = np.array([row[2] for _, row in motor])
    left_contact_t = np.array([t for t, value in samples["contact_left"] if value])
    if len(left_contact_t):
        nearest = np.clip(np.searchsorted(left_contact_t, stamps), 0, len(left_contact_t) - 1)
        blocked = ((measured[:, 0] < 0.06) & (measured[:, 0] > -0.06) & (measured[:, 1] > 0.18)
                   & (np.interp(stamps, motor_t, torque) > 0.04)
                   & (np.interp(stamps, motor_t, motor_target) > 5)
                   & (np.abs(left_contact_t[nearest] - stamps) <= 0.020))
        results["left_wheel_stall_ms"] = round(float(np.diff(stamps, prepend=stamps[0])[blocked].sum() * 1000), 1)
    results.pop("slip_p95_m_s")
    return results


def spin_complete(bench):
    previous = None
    rotation = 0.0
    last_stamp = -math.inf

    def complete():
        nonlocal previous, rotation, last_stamp
        with bench.lock:
            t, state = bench.samples["truth"][-1]
        if t == last_stamp:
            return False
        w, x, y, z = state[3:]
        heading = math.atan2(2 * (w * z + x * y), 1 - 2 * (y*y + z*z))
        if previous is not None:
            rotation += math.remainder(heading - previous, math.tau)
        previous, last_stamp = heading, t
        return rotation >= math.tau - 0.10

    return complete


def run_limits(bench, surface, manoeuvre=None):
    results = {}
    bench.record(bench.clock, "scenario_set", {"name": "gazebo-limits-v2", "surface": surface})
    selected = MANOEUVRES if manoeuvre is None else {manoeuvre: {**MANOEUVRES, **EXTRA_MANOEUVRES}[manoeuvre]}
    for name, ((x, y, yaw), commands) in selected.items():
        bench.drive(0.35)  # Stop before moving to the next start position.
        place(x, y, yaw)
        bench.record(bench.clock, "segment", name)
        bench.drive(0.55)
        start = bench.clock
        for linear, angular, duration in commands:
            until = spin_complete(bench) if name == "spin_360" and angular != 0.0 else None
            bench.drive(duration, linear=linear, yaw_rate=angular, until=until)
        with bench.lock:
            data = {kind: window(rows, (start, bench.clock)) for kind, rows in bench.samples.items()}
        for kind in ("truth", "wheels", "motor_left", "contact_left"):
            if not data.get(kind):
                raise RuntimeError(f"limit trial {name} has no {kind} samples; use a world with --limit-fixtures")
        results[name] = score_segment(data)
        if name == "wall_approach":
            # Use known world geometry for scoring only, beyond the feedback path.
            results[name]["wall_clearance_m"] = round(1.50 - SONAR_TUBE_FRONT_X - max(p[0] for _, p in data["truth"]), 3)
        if data.get("controller"):
            results[name]["range_limits"] = sum(row[2].get("range_limited", False) for _, row in data["controller"])
    if surface == "office" and manoeuvre is None and (results["full_throttle"]["peak_abs_chassis_m_s"] < 0.65
                                or not 348 <= results["spin_360"]["yaw_net_deg"] <= 380):
        raise RuntimeError("office benchmark missed its speed or spin target: " + str(results))
    return results
