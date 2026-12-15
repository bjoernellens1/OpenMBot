"""One-line choice of the robot protocol for apps: MAVLink 2 (default) or OpenMBot Link."""

import os

PROTOCOLS = ("mavlink", "link")


def connect_robot(host: str, protocol: str = "mavlink", *, key=None, timeout_s: float = 2.0, port: int | None = None,
                  allow_motion: bool = True):
    """Connect and return an object with arm, command_velocity, stop, status_flags, read_sensors, close.

    `key` is the 32-byte Link key or a key file path (default ~/.config/openmbot/link.key). MAVLink derives its
    message-signing key from it, so one secret serves both protocols.
    """
    if protocol == "mavlink":
        from .mavlink_robot import DEFAULT_PORT, MavlinkRobot
        return MavlinkRobot.connect(host, key=key, port=port or DEFAULT_PORT, timeout_s=timeout_s)
    if protocol == "link":
        from .mavlink_robot import DEFAULT_KEY_PATH
        from .native_robot import NativeRobot
        if key is None:
            key = os.path.expanduser(DEFAULT_KEY_PATH)
        return NativeRobot.connect_tcp(host, port or 7447, key=key, timeout_s=timeout_s, allow_motion=allow_motion)
    raise ValueError(f"unknown protocol {protocol!r}; choose one of {PROTOCOLS}")
