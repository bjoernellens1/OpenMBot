"""Render matched out-of-round release trials from screen_ball_initial_drift."""

import argparse
from functools import cache
import json
from pathlib import Path
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from sim.mujoco.ball_balance import Ball, sphere_model

SIZE = (1264, 658)
FPS = 30
PANEL = (610, 424)
BACK = "#101923"
WHITE = "#edf4fb"
DIM = "#a9bed1"
MINT = "#6ce1bc"
RED = "#ffa18e"


@cache
def fonts(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    return ImageFont.truetype(name, size)


def connector(scene, start, end, radius, rgba):
    if np.linalg.norm(np.subtract(start, end)) < 1e-8:
        return
    geom = scene.geoms[scene.ngeom]
    kind = mujoco.mjtGeom.mjGEOM_CAPSULE
    mujoco.mjv_initGeom(
        geom,
        kind,
        np.zeros(3),
        np.zeros(3),
        np.eye(3).ravel(),
        np.array(rgba, dtype=np.float32),
    )
    mujoco.mjv_connector(geom, kind, radius, np.array(start), np.array(end))
    scene.ngeom += 1


def panel(
    draw,
    frame,
    renderer,
    model,
    data,
    camera,
    trace,
    x,
    now,
    label,
    *,
    show_heading=False,
):
    t, xy, rows = trace
    idx = np.clip(np.searchsorted(t, now, side="right") - 1, 0, len(t) - 1)
    row = rows[idx]
    data.qpos[:] = row["qpos"]
    mujoco.mj_kinematics(model, data)
    renderer.update_scene(data, camera=camera)
    scene = renderer.scene
    for pos in np.arange(-0.5, 0.51, 0.1):
        connector(
            scene, (pos, -0.5, 0.002), (pos, 0.5, 0.002), 0.001, (0.33, 0.45, 0.55, 1.0)
        )
        connector(
            scene, (-0.5, pos, 0.002), (0.5, pos, 0.002), 0.001, (0.33, 0.45, 0.55, 1.0)
        )
    path = np.linspace(0, idx, min(idx + 1, 180), dtype=int)
    for j, k in zip(path[:-1], path[1:], strict=True):
        connector(
            scene, (*xy[j], 0.005), (*xy[k], 0.005), 0.003, (0.26, 0.95, 0.70, 1.0)
        )
    frame.paste(Image.fromarray(renderer.render()), (x, 118))
    draw.text((x + 10, 87), label, font=fonts(21, True), fill=WHITE)
    supported = row["support"] >= 0 and row["support"] & 3 == 3
    if supported:
        status = "Both tyres loaded"
    elif row["support"] < 0:
        status = f"Chassis contact at {t[idx]:.3f} s"
    else:
        status = f"Tyre liftoff at {t[idx]:.3f} s"
    draw.text(
        (x + 10, 554), status, font=fonts(19, True), fill=MINT if supported else RED
    )
    distance_text = f"Ball center {np.linalg.norm(xy[idx]) * 100:.1f} cm from start"
    if show_heading:
        w, qx, qy, qz = rows[0]["qpos"][3:7]
        first_heading = np.arctan2(2 * (qx * qy + w * qz), 1 - 2 * (qy * qy + qz * qz))
        heading = np.arctan2(
            data.xmat[model.body("chassis").id, 3],
            data.xmat[model.body("chassis").id, 0],
        )
        delta = (np.rad2deg(heading - first_heading) + 180.0) % 360.0 - 180.0
        distance_text += f" · heading {delta:+.0f}°"
    draw.text((x + 10, 581), distance_text, font=fonts(18), fill=DIM)


def render(directory, output):
    report = json.loads((directory / "placement-drift.json").read_bytes())
    case = next(c for c in report["cases"] if c["case"] == "soft-higher-grip-2")
    ball = Ball(**case["ball"], axis_scale=case["axis_scale"])
    model = sphere_model(ball, 0.0005, visuals=True, paint_ribs=True)
    data = mujoco.MjData(model)
    model.vis.global_.offwidth, model.vis.global_.offheight = PANEL
    model.vis.headlight.ambient[:] = 0.47
    model.vis.headlight.diffuse[:] = 0.73
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (0.04, 0.02, ball.radius + 0.055)
    camera.azimuth, camera.elevation, camera.distance = 55.0, -20.0, 1.43
    cmd = [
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
        subprocess.Popen(cmd, stdin=subprocess.PIPE) as process,
    ):
        for released_moving in (True, False):
            kind = "rolling" if released_moving else "rest"
            traces = []
            for suffix in ("", "-preloaded"):
                file = (
                    directory / f"{case['case']}-oval-{kind}{suffix}-controlled.jsonl"
                )
                rows = [json.loads(line) for line in file.read_text().splitlines()]
                traces.append(
                    (
                        np.array([r["time_s"] for r in rows]),
                        np.array([r["sphere_xy_m"] for r in rows]),
                        rows,
                    )
                )
            stop = traces[1][0][-1]
            rate = 0.65 if released_moving else 3.0
            times = np.r_[np.arange(0.0, stop, rate / FPS), np.full(32, stop)]
            speed = np.linalg.norm(case["velocity_xy"]) if released_moving else 0.0
            for now in times:
                frame = Image.new("RGB", SIZE, BACK)
                draw = ImageDraw.Draw(frame)
                title = (
                    "Release on an already rolling ball"
                    if released_moving
                    else "Release on the same ball from rest"
                )
                draw.text((21, 14), title, font=fonts(29, True), fill=WHITE)
                diam = case["ball"]["diameter_mm"]
                subtitle = f"MuJoCo 4.2 · {diam} mm out-of-round ball · {speed * 1000:.1f} mm/s at release · same IMU/encoder controller"
                draw.text((22, 53), subtitle, font=fonts(18), fill=DIM)
                for column, (trace, label) in enumerate(
                    zip(
                        traces,
                        ("Geometric placement", "Placement under load"),
                        strict=True,
                    )
                ):
                    panel(
                        draw,
                        frame,
                        renderer,
                        model,
                        data,
                        camera,
                        trace,
                        14 + column * 624,
                        now,
                        label,
                    )
                draw.line((0, 616, SIZE[0], 616), fill="#445b71", width=2)
                draw.text(
                    (22, 627),
                    f"{now:05.2f} s simulated · {rate:g}× playback · 10 cm floor grid · traces end at first loss of support",
                    font=fonts(17),
                    fill=DIM,
                )
                process.stdin.write(frame.tobytes())
        process.stdin.close()
        if process.wait():
            raise RuntimeError("Failed to encode placement video")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    render(args.directory, args.output)


if __name__ == "__main__":
    main()
