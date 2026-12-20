"""Render native holdouts from train_oval_ball_mjx with fixed world cameras."""

import argparse
import json
from pathlib import Path
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from render_ball_preload import BACK, DIM, FPS, PANEL, SIZE, WHITE, fonts, panel
from sim.mujoco.ball_balance import Ball, sphere_model


def render(results, holdout, output):
    native_report = results / "native.json"
    if native_report.is_file():
        report = json.loads(native_report.read_bytes())
    else:
        report = json.loads((results / "comparison.json").read_bytes())
    cases = json.loads(holdout.read_bytes())["cases"]
    rows = report["native_holdout"]
    selected = report.get("selected", "pose")
    baseline = report.get(
        "baseline", "survival" if "selected_candidates" in report else "initializer"
    )
    moving_rows = [row for row in rows if any(row["release_velocity_xy_mps"])]
    if selected == "initializer":
        title = "Oval-ball release with the retained controller"
        moving = max(moving_rows, key=lambda row: row["hold_s"])
        rest = next(
            r
            for r in rows
            if r["case"] == moving["case"] and not any(r["release_velocity_xy_mps"])
        )
        pair = ((rest, "Released from rest"), (moving, "Released while rolling"))
    else:
        title = "Native replay of oval-ball recovery"
        ready = {row["case"]: row for row in moving_rows if row["name"] == baseline}
        comparisons = [row for row in moving_rows if row["name"] == selected]
        if "capture_witness" in report:
            title = "Turning and settling on a rolling oval ball"
            learned = next(
                row for row in comparisons if row["case"] == report["capture_witness"]
            )
            labels = ("Original turn recovery", "Slow turn with pitch control")
        elif baseline == "survival":
            title = "What the reward changes on a rolling ball"
            metric = "peak_abs_heading_change_deg"
            comparisons.sort(key=lambda row: ready[row["case"]][metric] - row[metric])
            learned = comparisons[len(comparisons) // 2]
            labels = ("Survival-weighted selection", "Position and heading selection")
        else:
            if report.get("training_pose_fitness"):
                title = "After training for heading and position"
                metric = "peak_abs_heading_change_deg"
                comparisons.sort(
                    key=lambda row: ready[row["case"]][metric] - row[metric]
                )
                learned = comparisons[len(comparisons) // 2]
            else:
                learned = max(
                    comparisons,
                    key=lambda row: abs(row["hold_s"] - ready[row["case"]]["hold_s"]),
                )
            labels = ("Initial controller", "MJX-trained controller")
        pair = ((ready[learned["case"]], labels[0]), (learned, labels[1]))
    case = next(row for row in cases if row["case"] == pair[0][0]["case"])
    ball = Ball(**case["ball"], axis_scale=case["axis_scale"])
    model = sphere_model(ball, 0.0005, visuals=True, paint_ribs=True)
    state = mujoco.MjData(model)
    model.vis.global_.offwidth, model.vis.global_.offheight = PANEL
    model.vis.headlight.ambient[:] = 0.47
    model.vis.headlight.diffuse[:] = 0.73
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (0.04, 0.02, ball.radius + 0.055)
    camera.azimuth, camera.elevation, camera.distance = 55.0, -20.0, 1.55

    traces = []
    for trial, _ in pair:
        kind = "rolling" if any(trial["release_velocity_xy_mps"]) else "rest"
        path = (
            results / "holdout-traces" / f"{trial['name']}-{trial['case']}-{kind}.jsonl"
        )
        events = [json.loads(line) for line in path.read_text().splitlines()]
        traces.append(
            (
                np.array([r["time_s"] for r in events]),
                np.array([r["sphere_xy_m"] for r in events]),
                events,
            )
        )
    stop = max(trace[0][-1] for trace in traces)
    rate = np.clip(stop / 8.0, 0.4, 3.0)
    slow_until = min(3.2, stop) if "capture_witness" in report else 0.0
    times = np.r_[
        np.arange(0.0, slow_until, 0.70 / FPS),
        np.arange(slow_until, stop, rate / FPS),
        np.full(40, stop),
    ]
    command = [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-s",
        f"{SIZE[0]}x{SIZE[1]}",
        "-r",
        str(FPS),
        "-i",
        "-",
        "-an",
        "-c:v",
        "libx264",
        "-threads",
        "3",
        "-crf",
        "20",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(output),
    ]
    with (
        mujoco.Renderer(model, height=PANEL[1], width=PANEL[0]) as renderer,
        subprocess.Popen(command, stdin=subprocess.PIPE) as encoder,
    ):
        for now in times:
            frame = Image.new("RGB", SIZE, BACK)
            draw = ImageDraw.Draw(frame)
            draw.text(
                (21, 14),
                title,
                font=fonts(29, True),
                fill=WHITE,
            )
            draw.text(
                (22, 53),
                f"Native MuJoCo replay · {ball.diameter_mm} mm ball · stock motor duty cap 23%",
                font=fonts(18),
                fill=DIM,
            )
            for column, ((_, label), trace) in enumerate(
                zip(pair, traces, strict=True)
            ):
                panel(
                    draw,
                    frame,
                    renderer,
                    model,
                    state,
                    camera,
                    trace,
                    14 + column * 624,
                    now,
                    label,
                    show_heading=True,
                )
            draw.line((0, 616, SIZE[0], 616), fill="#445b71", width=2)
            playback = 0.70 if now < slow_until else rate
            draw.text(
                (22, 627),
                f"{now:05.2f} s simulated · {playback:.2f}× playback · 10 cm floor grid · traces end at loss of support",
                font=fonts(17),
                fill=DIM,
            )
            encoder.stdin.write(frame.tobytes())
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("Failed to encode transfer video")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    parser.add_argument("holdout", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    render(args.results, args.holdout, args.output)


if __name__ == "__main__":
    main()
