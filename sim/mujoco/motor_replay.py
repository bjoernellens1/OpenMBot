"""Replay a physical v12 paired PWM trace on a simulated mBot2 stand."""
import argparse
import csv
from dataclasses import asdict, replace
import json
from pathlib import Path

import mujoco
import numpy as np

from sim.mujoco.drive import MotorPlant, ShieldDrive
from sim.mujoco.robot_model import stock_model


def read_trace(path):
    trials = json.loads(path.read_text())["trials"]
    rows = trials["raw_pair_feedback"]["drive_trace"]
    if len(rows) < 30:
        raise ValueError("Calibration needs at least 30 paired motor writes")
    writes = np.array([row["write_offset_us"] for row in rows])
    rpm = np.array([[row[f"{side}_rpm"] for side in ("left", "right")] for row in rows])
    age = np.array([[row[f"{side}_encoder_age_us"] for side in ("left", "right")] for row in rows])
    duty = .01*np.array([[row[f"{side}_duty_pct"] for side in ("left", "right")] for row in rows])
    return writes, rpm, age, duty


def validate(model, trace, plant):
    """Use actual packet times and duty. Compare each wheel at its encoder sample time."""
    write_us, rpm, age, duty = trace
    data = mujoco.MjData(model)
    drive = ShieldDrive(plant)
    dofs = [model.joint(f"{side}_hinge").dofadr[0] for side in ("left", "right")]
    steps = np.arange(0, write_us[-1]+3000, 1000)
    wheel_rpm = np.empty((len(steps), 2))
    next_write = 0
    for i, t in enumerate(steps):
        wheel_rpm[i] = data.qvel[dofs]*(60/np.pi/2)
        while next_write < len(write_us) and t >= write_us[next_write]:
            drive.command(duty[next_write], ())
            next_write += 1
        data.ctrl[:] = drive.advance(data.qvel[dofs])
        mujoco.mj_step(model, data)
    times = write_us[:, None] - age
    predicted = np.column_stack([np.interp(times[:, i], steps, wheel_rpm[:, i]) for i in range(2)])
    return predicted, predicted-rpm


def fit(model, trace, baseline):
    """Fit effective low-duty gain and lag. Leave loaded torque and full-duty prior fixed."""
    from scipy.optimize import least_squares

    fitting = slice(0, 20)
    # The coarse transport delay from the stand fit is fixed to keep this identifiable.
    def parameters(x):
        return replace(baseline, low_duty_rpm=tuple(x[:2]), voltage_lag_s=tuple(.001*x[2:]))

    x0 = (*baseline.low_duty_rpm, *(1000*v for v in baseline.voltage_lag_s))
    result = least_squares(
        lambda values: validate(model, trace, parameters(values))[1][fitting].ravel(),
        x0, bounds=([120,120,2,2],[320,320,45,45]), max_nfev=24, diff_step=.01,
    )
    return parameters(result.x)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--fit", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    trace = read_trace(args.trace)
    model = mujoco.MjModel.from_xml_string(*stock_model(stand=True))
    plant = fit(model, trace, MotorPlant()) if args.fit else MotorPlant()
    predicted, residual = validate(model, trace, plant)
    with (args.out/"stand-replay.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("write_time_us", "left_sample_us", "right_sample_us",
                         "left_measured_rpm", "right_measured_rpm", "left_sim_rpm", "right_sim_rpm"))
        for t, rpm, age, sim in zip(*trace[:3], predicted):
            writer.writerow((t, *(t-age), *rpm, *sim))
    report = {
        "sample_count": len(predicted), "plant": asdict(plant), "fitted_now": args.fit,
        "rms_rpm_first_20": np.sqrt(np.mean(residual[:20]**2, axis=0)).tolist(),
        "rms_rpm_last_10": np.sqrt(np.mean(residual[-10:]**2, axis=0)).tolist(),
        "peak_measured_rpm": np.max(trace[1], axis=0).tolist(),
        "peak_simulated_rpm": np.max(predicted, axis=0).tolist(),
    }
    text = json.dumps(report, indent=2)+"\n"
    (args.out/"stand-replay.json").write_text(text)
    print(text, end="")


if __name__ == "__main__":
    main()
