#!/usr/bin/env python3
"""Tune the robot's motion control from commanded versus measured speed (docs/CONTROL.md).

  sim     run the whole procedure on the simulator's motor model and print before/after (no robot).
  plan    print the supervised test plan.
  run     record the plan on the robot (stand or floor), fit, and with --apply write the parameters.
  fit     fit a saved trace (npz) and optionally --apply.
  get     print the robot's control parameters.     set NAME VALUE   write one parameter.

Hardware commands move the robot: they need --confirm, a signed Link key and a supervisor at the robot
(raised wheels for --mode stand; a 2 m tape line and clear floor for --mode floor). The robot refuses
parameter writes while any controller owns motion.
"""

from __future__ import annotations

import argparse
import json
import sys

import numpy as np

from openmbot import control_id as cid


def _fmt(value):
    return "inf" if isinstance(value, float) and np.isinf(value) else (f"{value:.4g}" if isinstance(value, float) else str(value))


def print_identification(ident):
    for side, fit in (("left", ident.left), ("right", ident.right)):
        print(f"{side:>5} wheel: gain {fit.gain:.4f}  tau {fit.tau_s * 1000:.0f} ms  dead {fit.dead_s * 1000:.0f} ms  "
              f"min {fit.min_rpm:.1f} rpm  slew up {_fmt(fit.rate_up)} down {_fmt(fit.rate_down)} rpm/s  "
              f"fit rmse {fit.rmse_deg:.2f} deg")
    b = ident.body
    if b.radius_m:
        print(f" body: radius {b.radius_m * 1000:.2f} mm (tape)")
    if b.half_track_m:
        print(f"       half track {b.half_track_m * 1000:.2f} mm (gyro), track {2000 * b.half_track_m:.1f} mm; "
              f"turn spread {100 * (b.slip_turn_std or 0):.2f} %")
    if b.slip_straight is not None:
        print(f"       straight-line slip proxy {100 * b.slip_straight:.1f} % (fused path vs wheel path)")
    if b.w_gain:
        print(f"       open-loop yaw: gain {b.w_gain:.3f} tau {b.w_tau_s * 1000:.0f} ms dead {b.w_dead_s * 1000:.0f} ms")
    if ident.jitter.get("two_sample_cv") is not None:
        print(f" speed jitter at 0.12 m/s: two-sample {100 * ident.jitter['two_sample_cv']:.1f} % -> "
              f"least-squares {100 * (ident.jitter['ls_cv'] or 0):.1f} %")
    for note in ident.notes:
        print(f" note: {note}")


def print_before_after(before, after):
    def row(name, b, a, unit=""):
        print(f"  {name:<34}{b:>12.3f}{a:>12.3f} {unit}")
    print(f"  {'':<34}{'before':>12}{'after':>12}")
    for key, label in (("step_0.12", "step to 0.12 m/s"), ("step_down_0.24_to_0.12", "step down 0.24 -> 0.12 m/s")):
        b, a = before[key], after[key]
        print(f" {label}")
        row("rise time 10-90 %", b["rise_10_90_s"], a["rise_10_90_s"], "s")
        row("steady-state error", b["steady_error_pct"], a["steady_error_pct"], "%")
        row("overshoot", b["overshoot_pct"], a["overshoot_pct"], "%")
    b, a = before["straight_2m"], after["straight_2m"]
    print(" straight 2 m at 0.2 m/s")
    row("lateral error (truth)", b["truth"]["lateral_m"], a["truth"]["lateral_m"], "m")
    row("heading error (truth)", b["truth"]["heading_deg"], a["truth"]["heading_deg"], "deg")
    row("heading error (fused pose)", b["fused"]["heading_deg"], a["fused"]["heading_deg"], "deg")
    b, a = before["turn_360"], after["turn_360"]
    print(" 360 degree turn at 1 rad/s")
    row("angle error (truth)", b["error_truth_deg"], a["error_truth_deg"], "deg")
    row("angle error (fused gyro yaw)", b["error_fused_deg"], a["error_fused_deg"], "deg")
    if "slope_7deg" in after:
        print(f" 7 deg slope at 0.12 m/s: speed {after['slope_7deg']['slope_mps']:.4f} m/s "
              f"({after['slope_7deg']['error_pct']:+.1f} %)")


def cmd_sim(args):
    from openmbot.control_eval import tune_in_simulator
    from openmbot.control_sim import RobotModel
    model = RobotModel(slope_droop_mps=args.slope_droop)
    result = tune_in_simulator(model, mode=args.mode, with_slope=args.slope_droop > 0)
    print(f"simulated robot: left gain {model.left.gain}, right gain {model.right.gain}, "
          f"tau {model.left.tau_s}/{model.right.tau_s} s, radius {model.radius_m} m, half track {model.half_track_m} m")
    print_identification(result["identification"])
    print("parameters:", json.dumps(result["params"]))
    print_before_after(result["before"], result["after"])
    if args.json:
        with open(args.json, "w") as handle:
            json.dump({"params": result["params"], "before": result["before"], "after": result["after"]}, handle,
                      indent=1, default=float)
    return 0


def cmd_plan(args):
    plan = cid.make_plan(args.mode, straight_m=args.tape or 2.0)
    for seg in plan:
        print(f"{seg.t0:7.1f} s  {seg.duration:5.1f} s  {seg.role:<9} {seg.name}")
    print(f"total {cid.plan_duration(plan):.0f} s")
    return 0


def _connect(args):
    from openmbot.control_link import ControlLink
    from openmbot.mavlink_robot import MavlinkRobot
    robot = MavlinkRobot.connect(args.host, args.key)
    return robot, ControlLink(robot)


def _fit_and_report(trace, plan, args):
    ident = cid.identify(trace, plan, tape_m=args.tape)
    print_identification(ident)
    params = ident.to_params()
    print("parameters:", json.dumps(params))
    return ident, params


def cmd_run(args):
    if not args.confirm:
        print("refusing to move the robot without --confirm (see docs/CONTROL.md bench protocol)", file=sys.stderr)
        return 2
    if args.mode == "floor" and args.tape is None:
        print("note: no --tape: the wheel radius and track stay at their current values", file=sys.stderr)
    plan = cid.make_plan(args.mode, straight_m=args.tape or 2.0)
    robot, link = _connect(args)
    try:
        print(f"recording {cid.plan_duration(plan):.0f} s ({args.mode}); keep a hand on the robot")
        trace = link.record_plan(plan)
        if args.trace:
            cid.save_trace(trace, args.trace)
        _, params = _fit_and_report(trace, plan, args)
        if args.apply:
            print("applied:", link.apply(params, save=not args.no_save))
    finally:
        link.close()
        robot.close()
    return 0


def cmd_fit(args):
    plan = cid.make_plan(args.mode, straight_m=args.tape or 2.0)
    trace = cid.load_trace(args.trace)
    _, params = _fit_and_report(trace, plan, args)
    if args.apply:
        robot, link = _connect(args)
        try:
            print("applied:", link.apply(params, save=not args.no_save))
        finally:
            link.close()
            robot.close()
    return 0


def cmd_get(args):
    robot, link = _connect(args)
    try:
        for name, value in sorted(link.param_list().items()):
            print(f"{name:<18}{value:.5g}")
    finally:
        link.close()
        robot.close()
    return 0


def cmd_set(args):
    robot, link = _connect(args)
    try:
        print(link.param_set(args.name, args.value))
        if args.save:
            link.param_set("CTL_SAVE", 1.0)
    finally:
        link.close()
        robot.close()
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)

    def robot_args(p):
        p.add_argument("--host", required=True, help="robot address")
        p.add_argument("--key", default=None, help="Link key file (default ~/.config/openmbot/link.key)")

    def fit_args(p):
        p.add_argument("--mode", choices=("stand", "floor"), default="floor")
        p.add_argument("--tape", type=float, default=None, help="measured chord of the 2 m straight segment, metres")
        p.add_argument("--apply", action="store_true", help="write the fitted parameters to the robot (and NVS)")
        p.add_argument("--no-save", action="store_true", help="with --apply: keep them in RAM only")

    p = sub.add_parser("sim")
    p.add_argument("--mode", choices=("stand", "floor"), default="floor")
    p.add_argument("--slope-droop", type=float, default=0.0, help="simulated gravity droop, m/s per unit sin(pitch)")
    p.add_argument("--json")
    p.set_defaults(func=cmd_sim)
    p = sub.add_parser("plan")
    p.add_argument("--mode", choices=("stand", "floor"), default="floor")
    p.add_argument("--tape", type=float, default=None)
    p.set_defaults(func=cmd_plan)
    p = sub.add_parser("run")
    robot_args(p)
    fit_args(p)
    p.add_argument("--confirm", action="store_true", help="the robot is supervised and may move")
    p.add_argument("--trace", help="save the recorded trace (npz)")
    p.set_defaults(func=cmd_run)
    p = sub.add_parser("fit")
    robot_args(p)
    fit_args(p)
    p.add_argument("trace")
    p.set_defaults(func=cmd_fit)
    p = sub.add_parser("get")
    robot_args(p)
    p.set_defaults(func=cmd_get)
    p = sub.add_parser("set")
    robot_args(p)
    p.add_argument("name")
    p.add_argument("value", type=float)
    p.add_argument("--save", action="store_true")
    p.set_defaults(func=cmd_set)
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
