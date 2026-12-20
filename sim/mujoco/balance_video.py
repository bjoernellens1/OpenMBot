"""Render a recorded balance policy using the canonical mBot2 visual meshes."""
import argparse
from dataclasses import fields
import json
from pathlib import Path
import subprocess

import mujoco

from sim.mujoco.balance_search import BalancePolicy, WheelieTrial, episode
from sim.mujoco.drive import MotorPlant


def render_report(report, output):
    best = report["best_policy"]
    policy = BalancePolicy(**{f.name: best[f.name] for f in fields(BalancePolicy)})
    env = WheelieTrial(MotorPlant(**report["plant"]), report["horizon"], visuals=True, mode=report["mode"])
    for name in ("left_tread", "right_tread"):
        env.model.geom(name).friction[0] = report["tread_friction"]
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.distance = .38
    camera.azimuth = 133
    camera.elevation = -22
    width, height = 960, 720
    env.model.vis.global_.offwidth = width
    env.model.vis.global_.offheight = height
    with mujoco.Renderer(env.model, height=height, width=width) as renderer:
        with subprocess.Popen(
            ["ffmpeg", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
             "-s", f"{width}x{height}", "-r", "25", "-i", "-", "-an", "-c:v", "libx264",
             "-preset", "fast", "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
             str(output)], stdin=subprocess.PIPE,
        ) as video:
            class Frames:
                def writerow(self, row):
                    camera.lookat[:] = (row["x_m"]+.014, 0, .051)
                    renderer.update_scene(env.data, camera=camera)
                    video.stdin.write(renderer.render().tobytes())

            try:
                replay = episode(env, policy, None, (0.,0.,0.), Frames(), best["episode"],
                                 best["generation"], best["candidate"])
                if replay != best:
                    raise RuntimeError("Visual replay changed the recorded outcome")
            finally:
                video.stdin.close()
            if video.wait() != 0:
                raise RuntimeError("ffmpeg failed to encode the replay")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("report", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    render_report(json.loads(args.report.read_text()), args.output)


if __name__ == "__main__":
    main()
