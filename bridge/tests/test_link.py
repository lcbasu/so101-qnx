import errno
import shutil

from fakes import RecordingOps, make_tree

from so101_bridge.clock import FakeClock
from so101_bridge.contract import JOINTS
from so101_bridge.link import Backoff, GoalLink
from so101_bridge.sim import SimJointStore
from so101_bridge.store import FsJointStore


def _link(store, clock, lines):
    return GoalLink(store, clock, lines.append, Backoff(first_ms=20, cap_ms=100))


def test_first_flush_opens_every_goal_file_and_writes_nothing(tmp_path):
    ops = RecordingOps()
    link = _link(FsJointStore(str(make_tree(tmp_path)), ops), FakeClock(), [])
    link.flush()
    assert link.is_open
    assert len(ops.open_for_writing()) == len(JOINTS)
    assert ops.writes == []


def test_latest_goal_per_joint_wins(tmp_path):
    ops = RecordingOps()
    link = _link(FsJointStore(str(make_tree(tmp_path)), ops), FakeClock(), [])
    link.submit("elbow_flex", 2300)
    link.submit("elbow_flex", 2310)
    link.submit("gripper", 1950)
    link.flush()
    assert [(path.rsplit("/", 2)[1], data) for path, data in ops.writes] == [
        ("elbow_flex", b"2310\n"),
        ("gripper", b"1950\n"),
    ]
    assert link.pending() == {}


def test_close_closes_every_goal_fd(tmp_path):
    ops = RecordingOps()
    link = _link(FsJointStore(str(make_tree(tmp_path)), ops), FakeClock(), [])
    link.flush()
    link.submit("gripper", 1950)
    link.close()
    assert ops.open_for_writing() == []
    assert link.pending() == {}
    link.flush()  # a closed link never reopens
    assert ops.open_for_writing() == []


def test_driver_vanish_buffers_then_flushes_one_goal_per_joint():
    clock = FakeClock()
    sim = SimJointStore(clock, bridge_pid=1)
    lines = []
    link = _link(sim, clock, lines)
    link.flush()
    sim.restart_driver(down_ms=290)
    for step, joint in enumerate(JOINTS):
        link.submit(joint.name, 2000 + step)
    link.flush()
    assert link.is_down
    assert len(link.pending()) == 6
    assert lines == ["scsbus-bridge: /dev/so101 gone, buffering 6 goals, LeRobot not told"]
    for joint in JOINTS:
        link.submit(joint.name, 2100)  # LeRobot keeps sending; only the latest survives
    clock.advance(100)
    link.flush()  # still restarting: retry fails quietly
    assert link.is_down
    assert len(lines) == 1
    clock.advance(300)
    link.flush()
    assert not link.is_down
    assert link.pending() == {}
    assert lines[-1] == "scsbus-bridge: /dev/so101 back, flushed 1 goal per joint"
    assert sim.read_joint("elbow_flex").goal == 2100
    assert sim.read_status().clients == 1


def test_retry_waits_for_backoff():
    clock = FakeClock()
    sim = SimJointStore(clock, bridge_pid=1)
    link = _link(sim, clock, [])
    link.flush()
    sim.restart_driver(down_ms=10_000)
    link.submit("gripper", 1950)
    link.flush()
    assert link.retry_in_ms() == 20
    clock.advance(20)
    link.flush()
    assert link.retry_in_ms() == 40
    clock.advance(10)
    link.flush()  # not due yet: no attempt, delay unchanged
    assert link.retry_in_ms() == 30


def test_backoff_doubles_to_its_cap_and_resets():
    backoff = Backoff(first_ms=20, cap_ms=100)
    assert [backoff.next_delay_ms() for _ in range(5)] == [20, 40, 80, 100, 100]
    backoff.reset()
    assert backoff.next_delay_ms() == 20


def test_session_starting_while_driver_is_absent_retries_until_it_appears(tmp_path):
    clock = FakeClock()
    root = tmp_path / "so101"
    lines = []
    link = _link(FsJointStore(str(root)), clock, lines)
    link.submit("gripper", 1950)
    link.flush()
    assert link.is_down
    assert lines[0].startswith("scsbus-bridge: cannot open goal files (")
    make_tree(root)
    clock.advance(20)
    link.flush()
    assert (root / "gripper" / "goal").read_text() == "1950\n"
    assert lines[-1] == "scsbus-bridge: /dev/so101 back, flushed goals for 1 of 6 joints"


def test_driver_vanishing_mid_session_on_real_files(tmp_path):
    clock = FakeClock()
    root = make_tree(tmp_path / "so101")
    ops = RecordingOps()
    lines = []
    link = _link(FsJointStore(str(root), ops), clock, lines)
    link.flush()
    ops.fail_write["/goal"] = errno.EBADF
    link.submit("elbow_flex", 2300)
    link.flush()
    assert link.is_down
    assert not link.is_open
    assert ops.open_for_writing() == []
    shutil.rmtree(root)
    clock.advance(20)
    link.flush()
    assert link.is_down
    assert link.pending() == {"elbow_flex": 2300}


def test_rejected_goal_is_logged_and_dropped(tmp_path):
    ops = RecordingOps()
    ops.fail_write["/elbow_flex/goal"] = errno.EINVAL
    lines = []
    link = _link(FsJointStore(str(make_tree(tmp_path)), ops), FakeClock(), lines)
    link.submit("elbow_flex", 2300)
    link.submit("gripper", 1950)
    link.flush()
    assert lines == ["scsbus-bridge: goal 2300 for elbow_flex not written: Invalid argument"]
    assert link.pending() == {}
    assert not link.is_down
