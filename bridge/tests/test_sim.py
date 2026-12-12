import pytest

from so101_bridge.clock import FakeClock
from so101_bridge.contract import JOINTS
from so101_bridge.sim import REST_POSE, SimJointStore
from so101_bridge.store import DriverGone, StoreError, WriteRefused

BRIDGE_PID = 402003


@pytest.fixture
def clock():
    return FakeClock()


@pytest.fixture
def sim(clock):
    return SimJointStore(clock, bridge_pid=BRIDGE_PID)


def test_starts_in_the_mock_pose_and_live(sim):
    assert [sim.read_position(j.name) for j in JOINTS] == [2047, 1580, 2214, 2630, 2048, 1920]
    status = sim.read_status()
    assert status.mode == "live"
    assert status.fault == ()
    assert status.pid == 319510
    assert sim.read_events()[-1].kind == "start"


def test_moves_toward_the_goal_with_limited_speed(sim, clock):
    writer = sim.open_goals()
    writer.write("elbow_flex", 2600)
    clock.advance(100)
    midway = sim.read_position("elbow_flex")
    assert 2214 < midway < 2600
    assert midway - 2214 <= 1800 * 0.1 + 1
    clock.advance(1000)
    assert sim.read_position("elbow_flex") == 2600
    assert sim.read_joint("elbow_flex").goal == 2600


def test_effort_raises_load_while_moving(sim, clock):
    idle = sim.read_joint("shoulder_lift").load
    sim.open_goals().write("shoulder_lift", 2400)
    clock.advance(20)
    assert sim.read_joint("shoulder_lift").load > idle


def test_goal_outside_limits_is_clamped_and_logged(sim, clock):
    sim.open_goals().write("elbow_flex", 9999)
    clock.advance(2000)
    assert sim.read_joint("elbow_flex").goal == 3010
    assert sim.read_events()[-1].text == "elbow_flex goal 9999 clamped to 3010"


def test_failed_servo_freezes_its_reading_and_pauses_goals(sim, clock):
    writer = sim.open_goals()
    sim.fail_servo(4)
    status = sim.read_status()
    assert status.fault == (4,)
    assert status.answering == 5
    assert status.mode == "paused"
    writer.write("elbow_flex", 2600)
    clock.advance(500)
    assert sim.read_position("elbow_flex") == 2214
    clock.advance(500)
    assert sim.read_status().timeouts >= 9
    sim.heal_servo(4)
    clock.advance(1000)
    assert sim.read_position("elbow_flex") == 2600
    assert sim.read_status().mode == "live"


def test_unknown_servo_cannot_fail():
    with pytest.raises(ValueError, match="no servo with id 9"):
        SimJointStore(FakeClock()).fail_servo(9)


def test_driver_restart_vanishes_then_returns_with_a_new_pid(sim, clock):
    writer = sim.open_goals()
    sim.restart_driver(down_ms=290)
    with pytest.raises(DriverGone):
        sim.read_status()
    with pytest.raises(DriverGone):
        writer.write("elbow_flex", 2300)
    clock.advance(200)
    with pytest.raises(DriverGone):
        sim.read_position("elbow_flex")
    clock.advance(100)
    status = sim.read_status()
    assert status.pid == 327704
    assert status.clients == 0
    events = sim.read_events()
    assert len(events) == 1
    assert events[0].kind == "start"
    assert "goal := present, max delta 0 ticks, attached in 290 ms" in events[0].text
    assert "resumed at seq" in events[0].text


def test_restart_mid_motion_holds_then_resumes_without_a_jump(sim, clock):
    """Regression: the simulated servos kept chasing the client's far target while the
    driver was down, then braked and overshot ~270 ticks after the restart."""
    sim.open_goals().write("elbow_flex", 1300)
    clock.advance(600)  # cruising at full speed
    at_kill = sim.read_position("elbow_flex")
    assert 1300 < at_kill < 1800
    sim.restart_driver(down_ms=290)
    clock.advance(290)
    assert abs(sim.read_position("elbow_flex") - at_kill) <= 1
    last = at_kill
    for _ in range(100):  # 1 s at 10 ms: the resumed motion never steps more than speed allows
        clock.advance(10)
        now = sim.read_position("elbow_flex")
        assert abs(now - last) <= 1800 * 0.01 + 1
        assert now <= last or abs(now - 1300) <= 1  # no overshoot back up
        last = now
    assert sim.read_position("elbow_flex") == 1300


def test_restart_after_a_long_outage_holds_still(sim, clock):
    sim.open_goals().write("elbow_flex", 1300)
    clock.advance(300)
    sim.restart_driver(down_ms=1500)
    clock.advance(1500)
    held = sim.read_position("elbow_flex")
    clock.advance(1000)
    assert sim.read_position("elbow_flex") == held
    assert "holding (state too old)" in sim.read_events()[-1].text


def test_old_writer_stays_dead_after_restart_and_a_new_one_works(sim, clock):
    old = sim.open_goals()
    sim.restart_driver(down_ms=290)
    clock.advance(300)
    with pytest.raises(DriverGone):
        old.write("gripper", 2000)
    old.close()
    assert sim.read_status().mode == "live"
    sim.open_goals().write("gripper", 2000)
    clock.advance(1000)
    assert sim.read_position("gripper") == 2000


def test_last_writer_closing_ramps_to_rest_then_drops_torque(sim, clock):
    writer = sim.open_goals()
    writer.close()
    assert sim.read_status().mode == "resting"
    assert sim.read_events()[-1].text.endswith("ramp to rest 1500 ms")
    clock.advance(1400)
    assert sim.read_status().mode == "resting"
    clock.advance(2000)
    assert sim.read_status().mode == "rest"
    for joint in JOINTS:
        reading = sim.read_joint(joint.name)
        assert reading.goal == REST_POSE[joint.name]
        # Regression: torque used to drop on the clock, leaving joints short of the pose.
        assert abs(reading.position - REST_POSE[joint.name]) <= 1
        assert reading.torque is (joint.name == "gripper")
    last = sim.read_events()[-1]
    assert (last.kind, last.text) == (
        "rest",
        "rest pose reached · torque off on 5 joints · gripper holds",
    )


def test_new_writer_after_rest_restores_torque(sim, clock):
    sim.open_goals().close()
    clock.advance(2000)
    sim.open_goals()
    assert sim.read_status().mode == "live"
    assert all(sim.read_joint(j.name).torque for j in JOINTS)


def test_closing_a_writer_twice_is_harmless(sim):
    writer = sim.open_goals()
    writer.close()
    writer.close()
    with pytest.raises(StoreError, match="not open"):
        writer.write("gripper", 2000)


def test_clients_lists_each_open_writer_as_the_bridge(sim):
    sim.open_goals()
    clients = sim.read_clients()
    assert [(c.pid, c.rights, c.name) for c in clients] == [(BRIDGE_PID, "goals", "scsbus-bridge")]


def test_id_write_is_refused_without_setup_rights(sim):
    with pytest.raises(WriteRefused) as caught:
        sim.write_id("elbow_flex", 7)
    assert str(caught.value) == "/dev/so101/elbow_flex/id: Permission denied"


def test_id_write_allowed_with_setup_rights(clock):
    SimJointStore(clock, setup_rights=True).write_id("elbow_flex", 7)


def test_timing_histogram_sums_to_the_window(sim):
    timing = sim.read_timing()
    assert sum(timing.hist) == timing.window_cycles == 5000
    assert len(timing.hist) == 20


def test_long_idle_gap_settles_without_stepping_forever(sim, clock):
    sim.open_goals().write("elbow_flex", 2600)
    clock.advance(3_600_000)
    assert sim.read_position("elbow_flex") == 2600
