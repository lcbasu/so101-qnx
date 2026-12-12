"""An in-memory SO-101 that honours the /dev/so101 contract, for laptops and tests.

It moves like a position-controlled servo (speed- and acceleration-limited toward its goal),
reports load from the effort it spends and drifts temperature slowly. Faults can be injected:
a servo that stops answering, a driver restart (the files vanish, then return with a new pid)
and the rest ramp the real driver performs when its last goal writer goes away. Every number
it produces is simulated, and the console labels it so.
"""

from __future__ import annotations

import errno
import math
import os
import threading
from dataclasses import dataclass

from .clock import Clock
from .contract import (
    JOINT_BY_ID,
    JOINT_BY_NAME,
    JOINTS,
    MAX_TICK,
    MIN_TICK,
    Client,
    Event,
    Limits,
    Status,
    Timing,
)
from .store import DriverGone, JointReading, StoreError, WriteRefused

SIM_ROOT = "/dev/so101"
STEP_MS = 2.0
MAX_CATCH_UP_STEPS = 5000  # 10 s of physics; longer idle gaps settle at the goal instantly
ACCEL_UNIT = 100.0  # ticks/s^2 per unit of the limits file's accel (assumed STS units)
SETTLE_TICKS = 0.5
SETTLE_SPEED = 40.0
EFFORT_LOAD = 20.0  # extra load percent at full acceleration
HEAT_PER_LOAD = 0.1  # degrees C above the joint's idle temperature per load percent
THERMAL_TAU_S = 120.0
CYCLE_US = 2000
US_PER_MS = 1000
RETRY_MS = 100.0  # the driver's retry period for a silent servo
REST_RAMP_MS = 1500.0
RESTART_DOWN_MS = 290.0
RESUME_WINDOW_MS = 1000.0  # the driver resumes saved targets younger than this
REST_ARRIVED_TICKS = 1.0
RESTART_PID_STEP = 8194
FIRST_PID = 319510
STATE_AGE_MS = 4
MAX_EVENTS = 64
GRIPPER = "gripper"
BRIDGE_NAME = "scsbus-bridge"
HIST_LO_US = -40
HIST_BIN_US = 4
HIST_BINS = 20
HIST_SIGMA_US = 7.0
WINDOW_CYCLES = 5000
ERR_P50_US = 0.4
ERR_P99_US = 17.8
ERR_MAX_BASE_US = 34.0
ERR_MAX_SWING_US = 7.0
ERR_MAX_PERIOD_S = 9.0
RTT_P50_US = 1312.0
RTT_P99_US = 1388.0

# Starting pose, limits, idle load % and idle temperature, from the mock's live screen.
_START = {
    "shoulder_pan": (2047, Limits(1024, 3072, 1800, 40), 4.0, 33.0),
    "shoulder_lift": (1580, Limits(819, 2998, 1800, 40), 18.0, 36.0),
    "elbow_flex": (2214, Limits(1024, 3010, 1800, 40), 12.0, 38.0),
    "wrist_flex": (2630, Limits(901, 3100, 1800, 40), 6.0, 34.0),
    "wrist_roll": (2048, Limits(0, 4095, 1800, 40), 1.0, 31.0),
    "gripper": (1920, Limits(1900, 2900, 1800, 40), 9.0, 32.0),
}
# Where the simulated driver eases the arm when its last client leaves (from the mock).
REST_POSE = {
    "shoulder_pan": 2047,
    "shoulder_lift": 1010,
    "elbow_flex": 3000,
    "wrist_flex": 2850,
    "wrist_roll": 2048,
    "gripper": 1910,
}


@dataclass
class _Joint:
    position: float
    velocity: float
    goal: int
    limits: Limits
    torque: bool
    idle_load: float
    idle_temp: float
    load: float
    temp: float


@dataclass
class _Ramp:
    start_ms: float
    start: dict[str, float]


class _SimGoalWriter:
    """Goal files opened by one client of the simulated driver."""

    def __init__(self, store: SimJointStore, generation: int) -> None:
        self._store = store
        self.generation = generation
        self.closed = False

    def write(self, joint: str, ticks: int) -> None:
        self._store._write_goal(self, joint, ticks)

    def close(self) -> None:
        self._store._close_writer(self)


def _histogram() -> tuple[int, ...]:
    """A fixed bell-shaped loop-error histogram summing to WINDOW_CYCLES."""
    weights = []
    for index in range(HIST_BINS):
        centre = HIST_LO_US + HIST_BIN_US * (index + 0.5)
        weights.append(math.exp(-0.5 * (centre / HIST_SIGMA_US) ** 2))
    total = sum(weights)
    counts = [int(WINDOW_CYCLES * weight / total) for weight in weights]
    counts[HIST_BINS // 2] += WINDOW_CYCLES - sum(counts)
    return tuple(counts)


class SimJointStore:
    """A simulated devs-scsbus with six servos, driven by an injectable clock."""

    def __init__(
        self,
        clock: Clock,
        bridge_pid: int | None = None,
        setup_rights: bool = False,
    ) -> None:
        self.root = SIM_ROOT
        self._clock = clock
        self._lock = threading.RLock()
        self._bridge_pid = os.getpid() if bridge_pid is None else bridge_pid
        self._setup_rights = setup_rights
        self._joints = {
            name: _Joint(
                position=float(ticks),
                velocity=0.0,
                goal=ticks,
                limits=limits,
                torque=True,
                idle_load=load,
                idle_temp=temp,
                load=load,
                temp=temp,
            )
            for name, (ticks, limits, load, temp) in _START.items()
        }
        now = clock.monotonic_ms()
        self._last_step_ms = now
        self._started_ms = now
        self._pid = FIRST_PID
        self._mode = "live"
        self._faults: dict[int, int] = {}  # servo id -> position frozen at the fault
        self._fault_ms = 0.0
        self._paused_goals: dict[str, int] = {}
        self._down_until_ms: float | None = None
        self._down_since_ms = now
        self._resume_goals: dict[str, int] = {}
        self._seq_base = 0
        self._generation = 0
        self._writers: list[_SimGoalWriter] = []
        self._ramp: _Ramp | None = None
        self._events: list[Event] = []
        self._event_seq = 0
        self._clamped: dict[str, int] = {}
        self._hist = _histogram()
        self._add_event(now, "start", f"devs-scsbus pid {self._pid} attached /dev/so101, 6 servos")

    @property
    def pid(self) -> int:
        return self._pid

    def fail_servo(self, servo_id: int) -> None:
        """Servo ``servo_id`` stops answering; the driver pauses new goals."""
        with self._lock:
            now = self._advance()
            joint = self._joint_name(servo_id)
            self._faults[servo_id] = round(self._joints[joint].position)
            text = f"id {servo_id} no status packet · bus otherwise healthy"
            self._add_event(now, "bus", text)

    def heal_servo(self, servo_id: int) -> None:
        """Servo ``servo_id`` answers again; paused goals apply."""
        with self._lock:
            now = self._advance()
            if self._faults.pop(servo_id, None) is None:
                return
            self._add_event(now, "bus", f"id {servo_id} answering again")
            if not self._faults:
                for joint, ticks in self._paused_goals.items():
                    self._joints[joint].goal = ticks
                self._paused_goals.clear()

    def restart_driver(self, down_ms: float = RESTART_DOWN_MS) -> None:
        """The driver dies: files vanish for ``down_ms``, then a new pid attaches.

        The real driver feeds each servo a speed-limited setpoint a cycle ahead of where it
        is, so when it dies every servo holds within a few ticks of its present position.
        The new driver reads where they are, then resumes the saved targets.
        """
        with self._lock:
            now = self._advance()
            self._seq_base = self._seq(now) + 1
            self._down_since_ms = now
            self._down_until_ms = now + down_ms
            self._generation += 1
            self._writers.clear()
            self._ramp = None
            self._resume_goals = {}
            for name, state in self._joints.items():
                self._resume_goals[name] = state.goal
                state.goal = round(state.position)
                state.velocity = 0.0

    def path(self, joint: str, leaf: str) -> str:
        return f"{self.root}/{joint}/{leaf}"

    def read_position(self, joint: str) -> int:
        with self._lock:
            self._present(self.path(joint, "position"))
            return self._reported_position(joint)

    def read_joint(self, joint: str) -> JointReading:
        with self._lock:
            self._present(self.path(joint, "goal"))
            state = self._joints[joint]
            return JointReading(
                position=self._reported_position(joint),
                goal=state.goal,
                load=round(state.load),
                temp=round(state.temp),
                torque=state.torque,
                limits=state.limits,
            )

    def read_status(self) -> Status:
        with self._lock:
            now = self._present(f"{self.root}/status")
            up_ms = round(now - self._started_ms)
            mode = "paused" if self._faults and self._mode == "live" else self._mode
            return Status(
                answering=len(JOINTS) - len(self._faults),
                total=len(JOINTS),
                cycle_us=CYCLE_US,
                missed=0,
                crc_err=0,
                timeouts=int(self._fault_ms // RETRY_MS),
                clients=len(self._writers),
                seq=self._seq(now),
                mode=mode,
                pid=self._pid,
                up_ms=up_ms,
                fault=tuple(sorted(self._faults)),
            )

    def read_timing(self) -> Timing:
        with self._lock:
            now = self._present(f"{self.root}/timing")
            phase = 2.0 * math.pi * now / (ERR_MAX_PERIOD_S * 1000.0)
            return Timing(
                window_cycles=WINDOW_CYCLES,
                target_us=CYCLE_US,
                missed=0,
                err_p50_us=ERR_P50_US,
                err_p99_us=ERR_P99_US,
                err_max_us=round(ERR_MAX_BASE_US + ERR_MAX_SWING_US * math.sin(phase), 1),
                rtt_p50_us=RTT_P50_US,
                rtt_p99_us=RTT_P99_US,
                crc_err=0,
                hist_lo_us=HIST_LO_US,
                hist_bin_us=HIST_BIN_US,
                hist=self._hist,
            )

    def read_events(self) -> list[Event]:
        with self._lock:
            self._present(f"{self.root}/events")
            return list(self._events)

    def read_clients(self) -> list[Client]:
        with self._lock:
            self._present(f"{self.root}/clients")
            return [Client(self._bridge_pid, "goals", BRIDGE_NAME) for _ in self._writers]

    def write_id(self, joint: str, new_id: int) -> None:
        path = self.path(joint, "id")
        with self._lock:
            self._present(path)
            if not self._setup_rights:
                raise WriteRefused(path, os.strerror(errno.EACCES))

    def open_goals(self) -> _SimGoalWriter:
        with self._lock:
            now = self._present(f"{self.root}/{JOINTS[0].name}/goal")
            writer = _SimGoalWriter(self, self._generation)
            self._writers.append(writer)
            if self._mode in ("resting", "rest"):
                self._ramp = None
                self._mode = "live"
                for state in self._joints.values():
                    state.torque = True
                    state.goal = round(state.position)
            self._add_event(now, "client", f"{BRIDGE_NAME} opened {len(JOINTS)} joints")
            return writer

    def _write_goal(self, writer: _SimGoalWriter, joint: str, ticks: int) -> None:
        path = self.path(joint, "goal")
        with self._lock:
            now = self._advance()
            if writer.generation != self._generation or self._is_down(now):
                raise DriverGone(path, os.strerror(errno.EBADF))
            if writer.closed:
                raise StoreError(path, "goal file is not open")
            state = self._joints.get(joint)
            if state is None:
                raise StoreError(path, os.strerror(errno.ENOENT))
            goal = min(max(ticks, state.limits.minimum), state.limits.maximum)
            if goal != ticks and self._clamped.get(joint) != ticks:
                self._add_event(now, "limit", f"{joint} goal {ticks} clamped to {goal}")
            self._clamped[joint] = ticks
            if self._faults:
                self._paused_goals[joint] = goal
            elif self._ramp is None:
                state.goal = goal

    def _close_writer(self, writer: _SimGoalWriter) -> None:
        with self._lock:
            now = self._advance()
            if writer.closed:
                return
            writer.closed = True
            if writer not in self._writers:
                return
            self._writers.remove(writer)
            if self._writers:
                return
            self._mode = "resting"
            self._ramp = _Ramp(now, {n: s.position for n, s in self._joints.items()})
            text = f"{BRIDGE_NAME} closed (pid {self._bridge_pid}) · ramp to rest 1500 ms"
            self._add_event(now, "client", text)

    def _seq(self, now: float) -> int:
        return self._seq_base + round(now - self._started_ms) * US_PER_MS // CYCLE_US

    def _joint_name(self, servo_id: int) -> str:
        joint = JOINT_BY_ID.get(servo_id)
        if joint is None:
            raise ValueError(f"no servo with id {servo_id}; ids are 1..{len(JOINTS)}")
        return joint.name

    def _reported_position(self, joint: str) -> int:
        frozen = self._faults.get(JOINT_BY_NAME[joint].servo_id)
        if frozen is not None:
            return frozen
        return round(self._joints[joint].position)

    def _is_down(self, now: float) -> bool:
        return self._down_until_ms is not None and now < self._down_until_ms

    def _present(self, path: str) -> float:
        """Advance the simulation; raise DriverGone while the driver is restarting."""
        now = self._advance()
        if self._is_down(now):
            raise DriverGone(path, os.strerror(errno.ENOENT))
        return now

    def _advance(self) -> float:
        now = self._clock.monotonic_ms()
        steps = int((now - self._last_step_ms) // STEP_MS)
        if steps > MAX_CATCH_UP_STEPS:
            self._settle_all()
            self._last_step_ms = now
            steps = 0
        for _ in range(steps):
            self._last_step_ms += STEP_MS
            self._step(self._last_step_ms)
        return now

    def _settle_all(self) -> None:
        for state in self._joints.values():
            if state.torque:
                state.position = float(state.goal)
            state.velocity = 0.0

    def _step(self, at_ms: float) -> None:
        self._finish_restart(at_ms)
        self._follow_ramp(at_ms)
        dt = STEP_MS / 1000.0
        for state in self._joints.values():
            _move(state, dt)
        self._fault_ms += STEP_MS * len(self._faults)

    def _finish_restart(self, at_ms: float) -> None:
        if self._down_until_ms is None or at_ms < self._down_until_ms:
            return
        down_ms = round(at_ms - self._down_since_ms)
        resume = down_ms < RESUME_WINDOW_MS
        self._down_until_ms = None
        self._pid += RESTART_PID_STEP
        self._started_ms = at_ms
        self._mode = "live"
        self._events.clear()
        for name, state in self._joints.items():
            state.goal = round(state.position)  # goal := present: the first command
            state.torque = True
            if resume and name in self._resume_goals:
                state.goal = self._resume_goals[name]  # then carry on, speed-limited
        self._resume_goals = {}
        where = f"resumed at seq {self._seq_base}" if resume else "holding (state too old)"
        text = (
            f"devs-scsbus pid {self._pid} restored state age {STATE_AGE_MS} ms, "
            f"goal := present, max delta 0 ticks, attached in {down_ms} ms; {where}"
        )
        self._add_event(at_ms, "start", text)

    def _follow_ramp(self, at_ms: float) -> None:
        ramp = self._ramp
        if ramp is None:
            return
        fraction = min(1.0, (at_ms - ramp.start_ms) / REST_RAMP_MS)
        for name, state in self._joints.items():
            start = ramp.start[name]
            state.goal = round(start + (REST_POSE[name] - start) * fraction)
        if fraction < 1.0:
            return
        if any(
            abs(state.position - state.goal) > REST_ARRIVED_TICKS
            for state in self._joints.values()
            if state.torque
        ):
            return  # like the driver: rest is reached when the arm is there, not the clock
        self._ramp = None
        self._mode = "rest"
        for name, state in self._joints.items():
            state.torque = name == GRIPPER
        text = f"rest pose reached · torque off on {len(JOINTS) - 1} joints · gripper holds"
        self._add_event(at_ms, "rest", text)

    def _add_event(self, at_ms: float, kind: str, text: str) -> None:
        self._event_seq += 1
        epoch_ms = self._clock.epoch_ms() - round(self._clock.monotonic_ms() - at_ms)
        self._events.append(Event(self._event_seq, epoch_ms, kind, text))
        del self._events[:-MAX_EVENTS]


def _move(state: _Joint, dt: float) -> None:
    """One physics step: accelerate toward the goal, brake in time, never exceed speed."""
    if not state.torque:
        state.velocity = 0.0
        _relax(state, 0.0, dt)
        return
    error = state.goal - state.position
    accel = max(1.0, state.limits.accel * ACCEL_UNIT)
    reachable = math.sqrt(2.0 * accel * abs(error))
    target = math.copysign(min(float(state.limits.speed), reachable), error)
    max_dv = accel * dt
    dv = min(max(target - state.velocity, -max_dv), max_dv)
    state.velocity += dv
    state.position = min(max(state.position + state.velocity * dt, MIN_TICK), MAX_TICK)
    if abs(state.goal - state.position) < SETTLE_TICKS and abs(state.velocity) < SETTLE_SPEED:
        state.position = float(state.goal)
        state.velocity = 0.0
    effort = abs(dv) / max_dv
    _relax(state, state.idle_load + EFFORT_LOAD * effort, dt)


def _relax(state: _Joint, load: float, dt: float) -> None:
    """Load follows effort at once; temperature drifts toward its load's steady state."""
    state.load = load
    steady = state.idle_temp + HEAT_PER_LOAD * (load - state.idle_load)
    state.temp += (steady - state.temp) * dt / THERMAL_TAU_S
