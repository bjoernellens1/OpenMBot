"""Render matched stock-robot releases on the explicit pressurized shell."""

import argparse
import json
from pathlib import Path
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw

from release_pressurized_ball import ReleaseRig
from render_ball_preload import (
    BACK,
    DIM,
    FPS,
    MINT,
    PANEL,
    SIZE,
    WHITE,
    connector,
    fonts,
)


def render(directory, output, *, course=False):
    report_file = "balance.json" if course else "release.json"
    report = json.loads((directory / report_file).read_bytes())
    if course:
        rows = report["results"]
        dt = report["dt_s"]
        filenames = [f"{r['scenario']}-{dt:g}-{r['name']}" for r in rows]
        rig = ReleaseRig(dt, 2, pressure_pa=rows[0]["pressure_pa"], visuals=True)
        titles = ("Left-turn command", "Right-turn command")
    else:
        rows = sorted(
            (r for r in report["results"] if r["motor_pulse"] and r["dt_s"] == 0.0005),
            key=lambda r: r["damp_rate_per_s"],
        )
        filenames = [row["name"] for row in rows]
        rig = ReleaseRig(
            0.0005,
            rows[0]["subdivision"],
            pressure_pa=report["gauge_pressure_pa"],
            visuals=True,
        )
        titles = ("Reference shell", "Added deformation damping")
    model, data = rig.model, rig.data
    model.vis.global_.offwidth, model.vis.global_.offheight = PANEL
    model.vis.headlight.ambient[:] = 0.46
    model.vis.headlight.diffuse[:] = 0.70
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (0.035, 0.0, 0.33)
    camera.azimuth, camera.elevation, camera.distance = 65.0, -15.0, 1.44
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    option.flags[mujoco.mjtVisFlag.mjVIS_FLEXFACE] = 1
    traces = []
    for filename in filenames:
        path = directory / (filename + ".jsonl")
        samples = [json.loads(line) for line in path.read_text().splitlines()]
        traces.append((np.array([s["time_s"] for s in samples]), samples))
    end = max(t[-1] for t, _ in traces)
    playback = 3.0 if course else 0.28
    timestamps = np.r_[np.arange(0.0, end, playback / FPS), np.full(45, end)]
    centers = []
    if course:
        for _, samples in traces:
            data.qpos[:] = samples[0]["qpos"]
            mujoco.mj_fwdPosition(model, data)
            centers.append(
                np.average(data.flexvert_xpos, weights=rig.node_mass, axis=0)[:2]
            )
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
        for now in timestamps:
            frame = Image.new("RGB", SIZE, BACK)
            draw = ImageDraw.Draw(frame)
            draw.text(
                (21, 14),
                "Steering the pressurized ball"
                if course
                else "Releasing the stock robot onto a pressurized shell",
                font=fonts(28, True),
                fill=WHITE,
            )
            draw.text(
                (22, 53),
                "600 mm MuJoCo Flex shell · measured travel · 10 cm floor grid"
                if course
                else "600 mm MuJoCo Flex shell · matched placement and motor pulse · 10 cm floor grid",
                font=fonts(18),
                fill=DIM,
            )
            for col, ((t, samples), label) in enumerate(
                zip(traces, titles, strict=True)
            ):
                x = 14 + col * 624
                i = int(
                    np.clip(np.searchsorted(t, now, side="right") - 1, 0, len(t) - 1)
                )
                row = samples[i]
                data.qpos[:] = row["qpos"]
                mujoco.mj_fwdPosition(model, data)
                renderer.update_scene(data, camera=camera, scene_option=option)
                for pos in np.arange(-0.50, 0.51, 0.1):
                    connector(
                        renderer.scene,
                        (pos, -0.5, 0.002),
                        (pos, 0.5, 0.002),
                        0.001,
                        (0.33, 0.45, 0.55, 1.0),
                    )
                    connector(
                        renderer.scene,
                        (-0.5, pos, 0.002),
                        (0.5, pos, 0.002),
                        0.001,
                        (0.33, 0.45, 0.55, 1.0),
                    )
                if course:
                    track = (
                        np.array(
                            [s["sphere_xy_m"] for s in samples[:i:20]]
                            + [row["sphere_xy_m"]]
                        )
                        + centers[col]
                    )
                    for start, finish in zip(track[:-1], track[1:], strict=True):
                        if np.linalg.norm(finish - start) > 0.0001:
                            connector(
                                renderer.scene,
                                (*start, 0.006),
                                (*finish, 0.006),
                                0.004,
                                (0.36, 0.94, 0.78, 1.0),
                            )
                frame.paste(Image.fromarray(renderer.render()), (x, 118))
                draw.text((x + 10, 87), label, font=fonts(21, True), fill=WHITE)
                left, right, caster = row["loads_n"]
                draw.text(
                    (x + 10, 552),
                    f"Left tyre {left:.2f} N   Right tyre {right:.2f} N   Caster {caster:.2f} N",
                    font=fonts(17),
                    fill=DIM,
                )
                if course:
                    distance = np.linalg.norm(row["sphere_xy_m"]) * 100
                    metric = f"Ball displacement {distance:.1f} cm   ·   Heading {row['heading_deg']:+.1f}°"
                    if now > t[-1] and rows[col]["reason"] != "window_complete":
                        metric += (
                            "   ·   Fell"
                            if rows[col]["reason"] == "fallen"
                            else "   ·   Chassis contact"
                        )
                else:
                    energy = row["shell_positive_post_release_j"] * 1000
                    metric = (
                        f"Positive shell-to-robot work after release   {energy:.2f} mJ"
                    )
                draw.text(
                    (x + 10, 580),
                    metric,
                    font=fonts(17, True),
                    fill=MINT,
                )
            if course:
                support = "Hold" if now < 1.5 or now >= 22.5 else "Forward and steer"
            else:
                support = (
                    "Support ramping down"
                    if now < report["release_s"]
                    else "Support off"
                )
            draw.line((0, 616, SIZE[0], 616), fill="#445b71", width=2)
            draw.text(
                (22, 627),
                f"{now:.2f} s simulated · {support} · {playback:g}× playback",
                font=fonts(17),
                fill=DIM,
            )
            encoder.stdin.write(frame.tobytes())
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("Failed to encode shell release video")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument(
        "--course", action="store_true", help="render the matched steering trials"
    )
    args = parser.parse_args()
    render(args.directory, args.output, course=args.course)


if __name__ == "__main__":
    main()
