"""Which console screen to show: a pure state machine over what the bridge observes.

Screens (mock numbers): connecting (16), live (17), servo not answering (18), driver
restarting (20), recovered (21), no client and resting (24). Precedence when several apply:
connecting, then restarting, then servo error, then recovered, then resting, then live.
The restart gap is measured here, from the first sample that found /dev/so101 gone to the
first sample that found it back.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from enum import Enum

from .contract import RESTING_MODES, Status

RECOVERED_HOLD_MS = 10_000.0  # how long the green "driver back" banner stays up
STARTING = "starting"


class Kind(str, Enum):
    """The console's screen states."""

    CONNECTING = "connecting"
    LIVE = "live"
    SERVO_ERROR = "servo_error"
    RESTARTING = "restarting"
    RECOVERED = "recovered"
    RESTING = "resting"


@dataclass(frozen=True)
class Observation:
    """One sample: when it was taken and the driver's status (None when /dev/so101 is gone)."""

    mono_ms: float
    epoch_ms: int
    status: Status | None


@dataclass(frozen=True)
class Screen:
    """The screen shown, since when, and what it needs to explain itself."""

    kind: Kind
    since_ms: float
    pid: int | None = None
    vanished_ms: float | None = None
    vanished_epoch_ms: int | None = None
    gap_ms: int | None = None
    fault: tuple[int, ...] = ()


INITIAL = Screen(Kind.CONNECTING, 0.0)


def next_screen(prev: Screen, obs: Observation, hold_ms: float = RECOVERED_HOLD_MS) -> Screen:
    """The screen after ``obs``, given the screen before it."""
    status = obs.status
    if status is None:
        return _driver_absent(prev, obs)
    if status.mode == STARTING and prev.kind in (Kind.CONNECTING, Kind.RESTARTING):
        return replace(prev, pid=status.pid) if prev.kind is Kind.CONNECTING else prev
    if status.fault:
        return _stay_or_enter(prev, Kind.SERVO_ERROR, obs, status, fault=status.fault)
    if prev.kind is Kind.RESTARTING:
        vanished_ms = obs.mono_ms if prev.vanished_ms is None else prev.vanished_ms
        return _recovered(prev, obs, status, round(obs.mono_ms - vanished_ms))
    if _pid_changed(prev, status):
        return _recovered(prev, obs, status, None)
    if prev.kind is Kind.RECOVERED and obs.mono_ms - prev.since_ms < hold_ms:
        return replace(prev, pid=status.pid)
    if status.mode in RESTING_MODES:
        return _stay_or_enter(prev, Kind.RESTING, obs, status)
    return _stay_or_enter(prev, Kind.LIVE, obs, status)


def _driver_absent(prev: Screen, obs: Observation) -> Screen:
    if prev.kind in (Kind.CONNECTING, Kind.RESTARTING):
        return prev
    return Screen(
        kind=Kind.RESTARTING,
        since_ms=obs.mono_ms,
        pid=prev.pid,
        vanished_ms=obs.mono_ms,
        vanished_epoch_ms=obs.epoch_ms,
    )


def _pid_changed(prev: Screen, status: Status) -> bool:
    """A new driver pid without a gap we saw: it restarted between two samples."""
    seen = prev.kind not in (Kind.CONNECTING, Kind.RESTARTING)
    return seen and prev.pid is not None and prev.pid != status.pid


def _recovered(prev: Screen, obs: Observation, status: Status, gap_ms: int | None) -> Screen:
    return Screen(
        kind=Kind.RECOVERED,
        since_ms=obs.mono_ms,
        pid=status.pid,
        vanished_ms=prev.vanished_ms,
        vanished_epoch_ms=prev.vanished_epoch_ms,
        gap_ms=gap_ms,
    )


def _stay_or_enter(
    prev: Screen,
    kind: Kind,
    obs: Observation,
    status: Status,
    fault: tuple[int, ...] = (),
) -> Screen:
    same = prev.kind is kind and prev.fault == fault
    since_ms = prev.since_ms if same else obs.mono_ms
    return Screen(kind=kind, since_ms=since_ms, pid=status.pid, fault=fault)
