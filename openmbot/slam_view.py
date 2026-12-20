"""Align the optional onboard SLAM wall map with the dashboard's odometry frame."""

import math

from .sparse_map import PoseTrack


class SlamView:
    # The firmware sends a state heartbeat at about 2 Hz.
    STATE_TIMEOUT_S = 3.0

    def __init__(self):
        self.poses = PoseTrack(maxlen=256)
        self.last_pose_us = 0
        self._reset_alignment()

    def _reset_alignment(self):
        self.generation = None
        self.state_stamp = None
        self.state_at = 0.0
        self.pose_stamp = self.odom = None
        self.slam_pose = self.transform = None
        self._key = None
        self.overlay = None

    def add_pose(self, stamp_us, x, y, yaw):
        if stamp_us < self.last_pose_us - 1_000_000:
            self.poses.h.clear()
            self.last_pose_us = 0
            self._reset_alignment()
        if stamp_us > self.last_pose_us:
            self.poses.add(stamp_us / 1e6, x, y, yaw)
            self.last_pose_us = stamp_us

    def update(self, state, walls, now):
        if state is None or state['frame_id'] != 1:
            self._reset_alignment()
            return None
        generation = state['map_generation']
        stamp = state['time_us']
        if generation != self.generation or (self.state_stamp is not None and stamp < self.state_stamp):
            self._reset_alignment()
            self.generation = generation
        if stamp != self.state_stamp:
            self.state_stamp, self.state_at = stamp, now
        if now - self.state_at > self.STATE_TIMEOUT_S:
            self._show(None, None)
            return None

        pose_us = state['pose_time_us']
        if not state['pose_valid']:
            self.pose_stamp = self.odom = self.slam_pose = self.transform = None
        else:
            slam_pose = (pose_us, state['x'], state['y'], state['yaw'])
            if slam_pose != self.slam_pose:
                odom = self.odom if pose_us == self.pose_stamp else self._odom_at(pose_us / 1e6)
                if odom is not None and all(map(math.isfinite, slam_pose[1:])):
                    x, y, yaw = odom
                    _, sx, sy, heading = slam_pose
                    angle = math.remainder(yaw - heading, math.tau)
                    c, s = math.cos(angle), math.sin(angle)
                    self.transform = (x - c * sx + s * sy, y - s * sx - c * sy, angle)
                    self.pose_stamp, self.odom, self.slam_pose = pose_us, odom, slam_pose

        self._show(walls if walls is not None and walls.map_generation == generation else None,
                   self.transform)
        return {key: state[key] for key in ('enabled', 'sweep_active', 'sweep_wanted', 'sweep_auto_ended',
                                             'map_generation', 'sweeps', 'walls', 'ring_drops', 'bracket_rejects')}

    def _odom_at(self, stamp):
        # A delayed SLAM packet may still have a tight bracket deeper in our history.
        after = None
        for pose in reversed(self.poses.h):
            if pose[0] == stamp:
                return pose[1:]
            if pose[0] < stamp:
                if after is not None and after - pose[0] <= 0.15:
                    return self.poses.at(stamp)
                break
            after = pose[0]
        return None

    def _show(self, walls, transform):
        if walls is None or not walls.rows or transform is None:
            self._key = self.overlay = None
            return
        key = (walls.map_generation, walls.cycle, walls.time_us, transform)
        if key != self._key:
            self._key = key
            rows = [(w.x0, w.y0, w.x1, w.y1) for w in walls.rows]
            cycle = key[:3]
            if self.overlay is not None and self.overlay['cycle'][0] == walls.map_generation and rows == self.overlay['rows']:
                if transform == self.overlay['transform']:
                    return  # the radio repeats a frozen wall set so late joiners can assemble it
                cycle = self.overlay['cycle']
            self.overlay = {'cycle': cycle, 'transform': transform, 'rows': rows}
