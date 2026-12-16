"""Simulation-only navigation slice: sensor-derived inflated occupancy, A*, waypoint control, watchdogs and a gated SLAM correction.

Nothing here runs on the robot. Ground truth never enters this package; it is used only by the Gazebo scorer in sim/gazebo/nav.py.
"""
