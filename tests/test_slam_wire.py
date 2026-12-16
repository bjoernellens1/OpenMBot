"""Host decoder of the SLAM test release (openmbot/slam_wire.py, MavlinkRobot.slam_snapshot / slam_control, docs/SLAM.md "Firmware test
release"): packets packed by the firmware's generated C headers decode to the documented values, cycles assemble atomically, late and
rebooted datagrams are handled, and a concurrent reader never sees a mixed cycle or generation."""
import shutil
import socket
import subprocess
import sys
import threading
import xml.etree.ElementTree as ET

import pytest

pytest.importorskip("pymavlink")
from pymavlink.dialects.v20 import common as mav2  # noqa: E402

from openmbot import mavlink_openmbot as dialect  # noqa: E402
from openmbot import slam_wire  # noqa: E402
from openmbot.mavlink_robot import MavlinkRobot  # noqa: E402
from pathlib import Path  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
ENC = dialect.MAVLink(None, 1, 1)
DEC = dialect.MAVLink(None)
DEC.robust_parsing = True


def state_frame(time_us=1_000_000, gen=1, walls=0, cycle=1, flags=1, encoder=ENC, **kw):
    f = dict(time_us=time_us, pose_time_us=time_us - 1000, x=0.0, y=0.0, yaw=0.0, cov_x=0.0, cov_y=0.0, cov_yaw=0.0, wheel_scale=1.0,
             gyro_bias=0.0, cpu_us_per_s=0, sweeps=0, closures=0, rejected=0, ring_drops=0, bracket_rejects=0, map_generation=gen,
             walls=walls, wall_cycle=cycle, stack_free_bytes=3000, frame_id=1, flags=flags)
    f.update(kw)
    return dialect.MAVLink_openmbot_slam_state_message(**f).pack(encoder)


def wall_frame(index, count, gen=1, cycle=1, time_us=1_000_000, x0=0.0, last_obs_us=5, k=0, obs=3):
    return dialect.MAVLink_openmbot_slam_wall_message(time_us=time_us, last_obs_us=last_obs_us, x0=x0, y0=1.0, x1=x0 + 1.0, y1=1.0, obs=obs,
                                                     map_generation=gen, cycle=cycle, wall_index=index, wall_count=count, k=k,
                                                     frame_id=1).pack(ENC)


@pytest.fixture
def robot():
    r = MavlinkRobot(None, b"\0" * 32)
    return r


def feed(robot, *frames):
    for frame in frames:
        robot._read_slam(frame, 102.0)


def test_slam_messages_use_their_reserved_ids():
    nodes = ET.parse(ROOT / "firmware/core/mavlink/openmbot.xml").findall("./messages/message")
    ids = [int(message.attrib["id"]) for message in nodes]
    assert len(set(ids)) == len(ids)
    assert all(42000 <= ident <= 42299 for ident in ids)
    assert {message.attrib["name"]: int(message.attrib["id"]) for message in nodes if "_SLAM_" in message.attrib["name"]} == {
        "OPENMBOT_SLAM_STATE": 42260, "OPENMBOT_SLAM_WALL": 42261,
    }


@pytest.mark.skipif(sys.platform == "win32", reason="C header witness uses the POSIX host compiler")
def test_c_headers_and_python_decoder_agree(tmp_path):
    cc = shutil.which("cc") or shutil.which("gcc")
    if cc is None:
        pytest.skip("no C compiler")
    exe = tmp_path / "wire"
    subprocess.run([cc, "-O2", "-Wall", "-Wno-address-of-packed-member", "-o", str(exe), str(ROOT / "tests/slam_wire_host.c")], check=True, timeout=60)
    lines = dict(line.split() for line in subprocess.check_output([str(exe)], text=True).splitlines())
    state = slam_wire.decode_state(DEC.decode(bytearray.fromhex(lines["STATE"])))
    assert state["time_us"] == 123456789012 and state["pose_time_us"] == 123456000000
    assert (state["x"], state["y"], state["yaw"]) == (1.5, -0.25, 0.75)
    assert state["map_generation"] == 42 and state["walls"] == 3 and state["wall_cycle"] == 1234 and state["stack_free_bytes"] == 6000
    assert state["sweeps"] == 3 and state["closures"] == 1 and state["rejected"] == 2 and state["ring_drops"] == 5 and state["bracket_rejects"] == 7
    assert state["enabled"] and state["sweep_active"] and not state["sweep_wanted"] and state["pose_valid"] and state["sweep_auto_ended"]
    assert state["frame_id"] == 1 and state["cpu_us_per_s"] == 4200
    gen, cycle, t, count, wall = slam_wire.decode_wall(DEC.decode(bytearray.fromhex(lines["WALL"])))
    assert (gen, cycle, t, count) == (42, 1234, 123456789012, 3)
    assert wall == slam_wire.SlamWall(1, 3, 2.5, -1.5, 2.5, 1.75, 77, 123400000000)
    assert ENC is not None and dialect.MAVLINK_MSG_ID_OPENMBOT_SLAM_STATE == slam_wire.MSG_ID_SLAM_STATE == 42260
    assert dialect.MAVLINK_MSG_ID_OPENMBOT_SLAM_WALL == slam_wire.MSG_ID_SLAM_WALL == 42261
    assert mav2.MAV_CMD_USER_5 != slam_wire.MAV_CMD_SLAM_CONTROL == 42120


def test_private_packets_reach_the_snapshot_over_udp(robot):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        receiver.bind(("127.0.0.1", 0))
        receiver.settimeout(0.1)
        robot._sock = receiver
        received = threading.Event()
        robot.on_datagram = lambda _data, _now: received.set()
        thread = threading.Thread(target=robot._read_loop)
        thread.start()
        try:
            foreign = dialect.MAVLink(None, 2, 1)
            packet = state_frame(encoder=foreign, time_us=2_000_000, gen=9)
            packet += state_frame(walls=1, flags=9) + wall_frame(0, 1)
            sender.sendto(packet, receiver.getsockname())
            assert received.wait(2.0)
            state, walls = robot.slam_snapshot()
            assert state["pose_valid"] and state["map_generation"] == walls.map_generation == 1
            assert len(walls.rows) == 1
        finally:
            robot._closing.set()
            thread.join(2.0)


def test_snapshot_is_a_copy_and_walls_are_immutable(robot):
    feed(robot, state_frame(walls=2, cycle=4), wall_frame(0, 2, cycle=4), wall_frame(1, 2, cycle=4, x0=3.0))
    state, walls = robot.slam_snapshot()
    assert state["walls"] == 2 and isinstance(walls, slam_wire.SlamWalls) and len(walls.rows) == 2 and walls.cycle == 4
    state["x"] = 99.0
    assert robot.slam_state["x"] == 0.0 and robot.slam_walls == walls
    with pytest.raises(AttributeError):
        walls.cycle = 5
    with pytest.raises(AttributeError):
        walls.rows[0].obs = 1


def test_partial_cycle_is_not_published_until_complete(robot):
    feed(robot, state_frame(walls=3, cycle=2), wall_frame(0, 3, cycle=2), wall_frame(2, 3, cycle=2))
    assert robot.slam_snapshot()[1] is None
    feed(robot, wall_frame(1, 3, cycle=2))
    assert [w.index for w in robot.slam_snapshot()[1].rows] == [0, 1, 2]


def test_wall_removed_by_a_complete_cycle_and_empty_map_replaces(robot):
    feed(robot, state_frame(walls=2, cycle=1), wall_frame(0, 2, cycle=1), wall_frame(1, 2, cycle=1))
    feed(robot, state_frame(time_us=2_000_000, walls=1, cycle=2), wall_frame(0, 1, cycle=2, time_us=2_000_000))
    assert len(robot.slam_snapshot()[1].rows) == 1
    feed(robot, state_frame(time_us=3_000_000, walls=0, cycle=3))                  # empty-map pass: no wall packets at all
    walls = robot.slam_snapshot()[1]
    assert walls.rows == () and walls.cycle == 3


def test_new_generation_voids_older_walls_and_late_old_packets(robot):
    feed(robot, state_frame(gen=1, walls=1, cycle=1), wall_frame(0, 1, gen=1, cycle=1))
    assert robot.slam_snapshot()[1].map_generation == 1
    feed(robot, state_frame(time_us=2_000_000, gen=2, walls=1, cycle=2))
    assert robot.slam_snapshot()[1] is None                                       # generation 1 walls never shown against generation 2
    feed(robot, wall_frame(0, 1, gen=1, cycle=9, time_us=2_500_000))              # a late packet of the old generation
    assert robot.slam_snapshot()[1] is None
    feed(robot, wall_frame(0, 1, gen=2, cycle=2, time_us=2_000_000))
    assert robot.slam_snapshot()[1].map_generation == 2


def test_late_older_state_is_ignored(robot):
    """Review fix 1a: a datagram that overtook a newer one never reinstates an older state or generation."""
    feed(robot, state_frame(time_us=5_000_000, gen=3, x=2.0))
    feed(robot, state_frame(time_us=2_700_000, gen=3, x=1.0))
    assert robot.slam_state["x"] == 2.0
    feed(robot, state_frame(time_us=5_200_000, gen=2, x=7.0))                     # an older generation, even with a newer clock
    assert robot.slam_state["x"] == 2.0 and robot.slam_state["map_generation"] == 3


def clock_exchange(robot, host, device_us):
    token = int(host * 1e9)
    robot._pending_sync[token] = host
    robot._on_message(mav2.MAVLink_timesync_message(int(device_us * 1000), token), host + 0.01)


def test_reboot_restarts_epoch_and_new_walls_assemble(robot):
    """A confirmed clock restart removes the previous boot's map and rejects its delayed packets."""
    feed(robot, state_frame(time_us=900_000_000, gen=7, walls=1, cycle=500), wall_frame(0, 1, gen=7, cycle=500, time_us=900_000_000))
    assert robot.slam_snapshot()[1].map_generation == 7
    clock_exchange(robot, 100, 900_000_000)
    clock_exchange(robot, 101, 2_000_000)
    assert robot.slam_snapshot() == (None, None)
    feed(robot, state_frame(time_us=900_500_000, gen=7, walls=1), wall_frame(0, 1, gen=7, time_us=900_500_000))
    assert robot.slam_snapshot() == (None, None)
    feed(robot, state_frame(time_us=2_000_000, gen=1, walls=2, cycle=1))
    state, walls = robot.slam_snapshot()
    assert state["map_generation"] == 1 and walls is None
    feed(robot, wall_frame(0, 2, gen=1, cycle=1, time_us=2_000_000), wall_frame(1, 2, gen=1, cycle=1, time_us=2_000_000, x0=4.0))
    walls = robot.slam_snapshot()[1]
    assert walls.map_generation == 1 and len(walls.rows) == 2


def test_delayed_wall_snapshot_cannot_reset_the_epoch(robot):
    feed(robot, state_frame(time_us=900_000_000, gen=7, walls=1, cycle=500), wall_frame(0, 1, gen=7, cycle=500, time_us=900_000_000))
    feed(robot, wall_frame(0, 1, gen=7, cycle=498, time_us=895_000_000))
    state, walls = robot.slam_snapshot()
    assert state["map_generation"] == walls.map_generation == 7 and walls.cycle == 500


def test_mixed_passes_with_packet_loss_never_mix(robot):
    """Review fix 2: two passes of a frozen list with different contents (different cycle and time_us) and lost packets never combine."""
    a = [wall_frame(i, 3, gen=1, cycle=10, time_us=1_000_000, x0=float(i)) for i in range(3)]
    b = [wall_frame(i, 3, gen=1, cycle=11, time_us=1_250_000, x0=10.0 + i) for i in range(3)]
    feed(robot, state_frame(walls=3, cycle=11, time_us=1_250_000), a[0], b[1], a[2], b[0])     # a is incomplete, b is missing wall 2
    assert robot.slam_snapshot()[1] is None
    feed(robot, b[2])
    walls = robot.slam_snapshot()[1]
    assert walls.cycle == 11 and [w.x0 for w in walls.rows] == [10.0, 11.0, 12.0]
    feed(robot, a[1])                                                                           # a late packet of the older pass
    assert robot.slam_snapshot()[1].cycle == 11


def test_same_cycle_number_with_new_time_resets_the_partial(robot):
    asm = slam_wire.WallAssembler()
    msg = lambda frame: DEC.decode(bytearray(frame))  # noqa: E731
    assert asm.feed(msg(wall_frame(0, 2, cycle=5, time_us=100, x0=1.0))) is None
    assert asm.feed(msg(wall_frame(1, 2, cycle=5, time_us=200, x0=9.0))) is None               # same cycle id, a different snapshot
    done = asm.feed(msg(wall_frame(0, 2, cycle=5, time_us=200, x0=8.0)))
    assert [w.x0 for w in done.rows] == [8.0, 9.0] and done.time_us == 200


def test_order_change_between_passes_gives_a_clean_new_cycle(robot):
    asm = slam_wire.WallAssembler()
    msg = lambda frame: DEC.decode(bytearray(frame))  # noqa: E731
    asm.feed(msg(wall_frame(0, 2, cycle=1, time_us=100, k=0, x0=1.0)))
    first = asm.feed(msg(wall_frame(1, 2, cycle=1, time_us=100, k=3, x0=2.0)))
    second_a = asm.feed(msg(wall_frame(0, 2, cycle=2, time_us=300, k=3, x0=2.0)))
    second = asm.feed(msg(wall_frame(1, 2, cycle=2, time_us=300, k=0, x0=1.5)))
    assert [w.k for w in first.rows] == [0, 3] and second_a is None and [w.k for w in second.rows] == [3, 0] and second.cycle == 2


def test_concurrent_updates_never_yield_a_mixed_cycle_or_generation(robot):
    """x0 encodes (generation, cycle, index): a reader holding any snapshot must see one generation and one cycle in all rows."""
    stop = threading.Event()
    bad = []

    def writer():
        t = 1_000_000
        for gen in range(1, 6):
            for cycle in range(1, 60):
                t += 1000
                count = 1 + (cycle % 4)
                feed(robot, state_frame(time_us=t, gen=gen, walls=count, cycle=cycle))
                for index in range(count):
                    feed(robot, wall_frame(index, count, gen=gen, cycle=cycle, time_us=t, x0=gen * 10000 + cycle * 10 + index))
        stop.set()

    def reader():
        while not stop.is_set():
            state, walls = robot.slam_snapshot()
            if walls is None:
                continue
            if state is not None and walls.map_generation != state["map_generation"]:
                bad.append("generation")
            for row in walls.rows:
                if int(row.x0) // 10000 != walls.map_generation or (int(row.x0) // 10) % 1000 != walls.cycle:
                    bad.append((walls.map_generation, walls.cycle, row))

    threads = [threading.Thread(target=writer)] + [threading.Thread(target=reader) for _ in range(3)]
    for t in threads:
        t.start()
    for t in threads:
        t.join(30)
    assert not bad


def test_wait_slam_applied_returns_on_the_published_flag_and_times_out(robot):
    feed(robot, state_frame(flags=1))
    threading.Timer(0.05, lambda: feed(robot, state_frame(time_us=1_500_000, flags=3))).start()
    state = robot.wait_slam_applied(lambda s: s["sweep_active"], timeout=2.0)
    assert state["sweep_active"]
    with pytest.raises(TimeoutError):
        robot.wait_slam_applied(lambda s: s["sweep_wanted"], timeout=0.05)


def test_corrupt_packets_do_not_raise(robot):
    feed(robot, b"\xfd\x01\x00\x00\x00\x01\x01\x94\xa4\x00garbage")
    assert robot.slam_snapshot() == (None, None)


def test_slam_control_sends_command_42120_and_reports_duplicates(robot, monkeypatch):
    sent = []
    replies = iter([
        mav2.MAVLink_command_ack_message(42120, mav2.MAV_RESULT_ACCEPTED),
        mav2.MAVLink_command_ack_message(42120, mav2.MAV_RESULT_ACCEPTED, result_param2=20),
        mav2.MAVLink_command_ack_message(42120, mav2.MAV_RESULT_DENIED, result_param2=19),
    ])

    def send(command, *params):
        sent.append((command, *params))
        return next(replies)

    monkeypatch.setattr(robot, "_command", send)
    assert robot.slam_control(slam_wire.SLAM_SWEEP_BEGIN, 7) == {"accepted": True, "duplicate": False, "reason": 0, "result": 0}
    assert robot.slam_control(slam_wire.SLAM_SWEEP_BEGIN, 7)["duplicate"]
    refused = robot.slam_control(slam_wire.SLAM_SWEEP_END, 8)
    assert not refused["accepted"] and refused["reason"] == slam_wire.SLAM_GENERATION_MISMATCH
    assert sent == [(42120, 4.0, 7.0), (42120, 4.0, 7.0), (42120, 5.0, 8.0)]
