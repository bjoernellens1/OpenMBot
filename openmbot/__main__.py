"""Runnable simulator demonstration; intentionally no hardware access."""

from . import Robot

with Robot.connect("sim") as robot:
    print("SIMULATION ONLY")
    print("Initial:", robot.read())
    robot.drive(linear_mps=0.1, angular_rps=0.0, duration_s=2.0)
    print("After finite motion:", robot.read())
