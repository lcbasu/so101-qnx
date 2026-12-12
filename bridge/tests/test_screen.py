from dataclasses import replace

import pytest

from so101_bridge.contract import Status
from so101_bridge.screen import INITIAL, Kind, Observation, Screen, next_screen

LIVE = Status(
    answering=6,
    total=6,
    cycle_us=2000,
    missed=0,
    crc_err=0,
    timeouts=0,
    clients=1,
    seq=18190,
    mode="live",
    pid=319510,
    up_ms=872000,
    fault=(),
)
STARTING = replace(LIVE, mode="starting", answering=3)
FAULT_4 = replace(LIVE, mode="paused", answering=5, fault=(4,))
RESTING = replace(LIVE, mode="resting", clients=0)
REST = replace(LIVE, mode="rest", clients=0)
NEW_PID = replace(LIVE, pid=327704, up_ms=4000)


def run(states, start=INITIAL, step_ms=10.0):
    """Feed (status or None) samples step_ms apart; return every screen in order."""
    screen = start
    seen = []
    for index, status in enumerate(states):
        mono_ms = (index + 1) * step_ms
        screen = next_screen(screen, Observation(mono_ms, 1_000_000 + int(mono_ms), status))
        seen.append(screen)
    return seen


def kinds(screens):
    return [screen.kind for screen in screens]


def test_connecting_until_the_driver_is_live():
    screens = run([None, None, STARTING, LIVE])
    assert kinds(screens) == [Kind.CONNECTING, Kind.CONNECTING, Kind.CONNECTING, Kind.LIVE]
    assert screens[2].pid == 319510


def test_live_keeps_its_since_time():
    screens = run([LIVE, LIVE, LIVE])
    assert {screen.since_ms for screen in screens} == {10.0}


def test_servo_error_and_back_to_live():
    screens = run([LIVE, FAULT_4, FAULT_4, LIVE])
    assert kinds(screens) == [Kind.LIVE, Kind.SERVO_ERROR, Kind.SERVO_ERROR, Kind.LIVE]
    assert screens[1].fault == (4,)
    assert screens[2].since_ms == screens[1].since_ms


def test_a_second_silent_servo_restarts_the_error_screen():
    both = replace(FAULT_4, fault=(4, 5))
    screens = run([FAULT_4, both])
    assert screens[1].fault == (4, 5)
    assert screens[1].since_ms > screens[0].since_ms


def test_restart_measures_the_gap_from_vanish_to_return():
    screens = run([LIVE] + [None] * 29 + [NEW_PID])
    assert screens[1].kind is Kind.RESTARTING
    assert screens[1].vanished_ms == 20.0
    assert screens[1].vanished_epoch_ms == 1_000_020
    assert screens[1].pid == 319510
    assert all(screen.kind is Kind.RESTARTING for screen in screens[1:30])
    recovered = screens[30]
    assert recovered.kind is Kind.RECOVERED
    assert recovered.gap_ms == 290
    assert recovered.pid == 327704


def test_restart_while_the_new_driver_is_still_starting_keeps_restarting():
    screens = run([LIVE, None, STARTING, NEW_PID])
    assert kinds(screens) == [Kind.LIVE, Kind.RESTARTING, Kind.RESTARTING, Kind.RECOVERED]
    assert screens[3].gap_ms == 20


def test_recovered_holds_then_returns_to_live():
    screens = run([LIVE, None, NEW_PID, NEW_PID], step_ms=4000.0)
    assert kinds(screens) == [Kind.LIVE, Kind.RESTARTING, Kind.RECOVERED, Kind.RECOVERED]
    later = next_screen(screens[-1], Observation(30_000.0, 0, NEW_PID))
    assert later.kind is Kind.LIVE


def test_recovered_then_resting_after_the_hold():
    screens = run([LIVE, None, replace(NEW_PID, mode="rest")], step_ms=10.0)
    assert screens[-1].kind is Kind.RECOVERED
    later = next_screen(screens[-1], Observation(20_000.0, 0, replace(NEW_PID, mode="rest")))
    assert later.kind is Kind.RESTING


def test_pid_change_between_samples_counts_as_a_restart_with_unknown_gap():
    screens = run([LIVE, NEW_PID])
    assert screens[1].kind is Kind.RECOVERED
    assert screens[1].gap_ms is None


def test_client_loss_goes_to_resting_and_back_to_live():
    screens = run([LIVE, RESTING, REST, LIVE])
    assert kinds(screens) == [Kind.LIVE, Kind.RESTING, Kind.RESTING, Kind.LIVE]
    assert screens[2].since_ms == screens[1].since_ms


def test_servo_error_outranks_resting_and_recovered():
    assert run([LIVE, replace(REST, fault=(2,))])[1].kind is Kind.SERVO_ERROR
    assert run([LIVE, None, replace(NEW_PID, fault=(2,))])[2].kind is Kind.SERVO_ERROR


def test_driver_missing_before_it_was_ever_seen_stays_connecting():
    assert kinds(run([None, None])) == [Kind.CONNECTING, Kind.CONNECTING]


@pytest.mark.parametrize("kind", [Kind.LIVE, Kind.SERVO_ERROR, Kind.RESTING, Kind.RECOVERED])
def test_every_shown_screen_goes_to_restarting_when_files_vanish(kind):
    start = Screen(kind, 0.0, pid=319510, fault=(4,) if kind is Kind.SERVO_ERROR else ())
    after = next_screen(start, Observation(5.0, 7, None))
    assert after.kind is Kind.RESTARTING
    assert after.pid == 319510
