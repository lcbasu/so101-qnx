"""What the bridge knows about the arm: the latest /dev/so101 sample and its own measurements.

The poller feeds samples in. The emulated bus reads :meth:`Monitor.live` to answer LeRobot
(last known values while the driver is away). The console reads everything else through
:mod:`so101_bridge.view`. All methods run on the event loop thread.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass

from .bus import LiveServo
from .contract import JOINT_BY_NAME, JOINTS, Client, Event, Status, Timing
from .screen import INITIAL, Kind, Observation, Screen, next_screen
from .store import JointReading, JointStore

ELBOW = "elbow_flex"
ELBOW_WINDOW_MS = 3000.0
PERIOD_WINDOW_MS = 60_000.0
PERIOD_SAMPLE_MS = 1000.0
MAX_BRIDGE_EVENTS = 16
ERROR_LOG_INTERVAL_MS = 5000.0
MS_PER_S = 1000.0


@dataclass(frozen=True)
class FastSample:
    """Read every control cycle of the poller: status and positions."""

    status: Status
    positions: dict[str, int]


@dataclass(frozen=True)
class SlowSample:
    """Read a few times a second: everything else."""

    joints: dict[str, JointReading]
    timing: Timing
    events: tuple[Event, ...]
    clients: tuple[Client, ...]


def read_fast(store: JointStore) -> FastSample:
    """Blocking: runs on the poll I/O thread."""
    status = store.read_status()
    positions = {joint.name: store.read_position(joint.name) for joint in JOINTS}
    return FastSample(status=status, positions=positions)


def read_slow(store: JointStore) -> SlowSample:
    """Blocking: runs on the poll I/O thread."""
    return SlowSample(
        joints={joint.name: store.read_joint(joint.name) for joint in JOINTS},
        timing=store.read_timing(),
        events=tuple(store.read_events()),
        clients=tuple(store.read_clients()),
    )


@dataclass
class Gap:
    """A stretch with /dev/so101 gone, in monotonic ms; ``end_ms`` is None while it lasts."""

    start_ms: float
    end_ms: float | None = None


@dataclass(frozen=True)
class Session:
    """The TCP client the bridge is serving."""

    peer: str
    since_epoch_ms: int


@dataclass(frozen=True)
class Disconnect:
    """How the last TCP client left."""

    peer: str
    reason: str
    epoch_ms: int


class Monitor:
    """Latest driver state, short histories for the charts, and the screen state."""

    def __init__(self, log: Callable[[str], None], bridge_pid: int) -> None:
        self._log = log
        self.bridge_pid = bridge_pid
        self.screen: Screen = INITIAL
        self.status: Status | None = None
        self.timing: Timing | None = None
        self.joints: dict[str, JointReading] = {}
        self.positions: dict[str, int] = {}
        self.speeds: dict[str, int] = {}
        self.events: tuple[Event, ...] = ()
        self.clients: tuple[Client, ...] = ()
        self.bridge_events: deque[Event] = deque(maxlen=MAX_BRIDGE_EVENTS)
        self.elbow: deque[tuple[float, int]] = deque()
        self.period: deque[tuple[float, float]] = deque()
        self.gaps: deque[Gap] = deque()
        self.session: Session | None = None
        self.last_disconnect: Disconnect | None = None
        self.last_error: str | None = None
        self._last_sample_ms: float | None = None
        self._next_period_ms = 0.0
        self._error_logged_ms: float | None = None
        self._bridge_seq = 0

    def live(self, joint: str) -> LiveServo | None:
        """The emulated servo's view of one joint; None until both samples have landed."""
        reading = self.joints.get(joint)
        position = self.positions.get(joint)
        if reading is None or position is None:
            return None
        fault = self.status.fault if self.status is not None else ()
        return LiveServo(
            position=position,
            goal=reading.goal,
            speed=self.speeds.get(joint, 0),
            load=reading.load,
            temp=reading.temp,
            answering=JOINT_BY_NAME[joint].servo_id not in fault,
        )

    def on_fast(self, sample: FastSample, mono_ms: float, epoch_ms: int) -> None:
        self._update_speeds(sample.positions, mono_ms)
        self.positions = dict(sample.positions)
        self.status = sample.status
        self.elbow.append((mono_ms, sample.positions[ELBOW]))
        self._observe(Observation(mono_ms, epoch_ms, sample.status))
        self._prune(mono_ms)

    def on_slow(self, sample: SlowSample, mono_ms: float) -> None:
        self.joints = dict(sample.joints)
        self.timing = sample.timing
        self.events = sample.events
        self.clients = sample.clients
        if mono_ms >= self._next_period_ms:
            self.period.append((mono_ms, sample.timing.err_max_us))
            self._next_period_ms = mono_ms + PERIOD_SAMPLE_MS

    def on_driver_absent(self, mono_ms: float, epoch_ms: int) -> None:
        self.speeds = {}
        self._last_sample_ms = None
        self._observe(Observation(mono_ms, epoch_ms, None))
        self._prune(mono_ms)

    def on_sample_error(self, err: Exception, mono_ms: float) -> None:
        """A file was readable but broke the contract: log it, at most every few seconds."""
        self.last_error = str(err)
        last_ms = self._error_logged_ms
        if last_ms is None or mono_ms - last_ms >= ERROR_LOG_INTERVAL_MS:
            self._error_logged_ms = mono_ms
            self._log(f"scsbus-bridge: ignoring a bad /dev/so101 sample: {err}")

    def client_connected(self, peer: str, epoch_ms: int) -> None:
        self.session = Session(peer=peer, since_epoch_ms=epoch_ms)

    def client_disconnected(self, peer: str, reason: str, epoch_ms: int) -> None:
        self.session = None
        self.last_disconnect = Disconnect(peer=peer, reason=reason, epoch_ms=epoch_ms)

    def add_bridge_event(self, kind: str, text: str, epoch_ms: int) -> None:
        """Something the bridge itself saw, shown alongside the driver's events."""
        self._bridge_seq += 1
        self.bridge_events.append(Event(-self._bridge_seq, epoch_ms, kind, text))

    def recent_events(self, limit: int) -> list[tuple[Event, bool]]:
        """Newest first, the driver's and the bridge's events merged; the flag marks ours."""
        merged = [(event, False) for event in self.events]
        merged += [(event, True) for event in self.bridge_events]
        merged.sort(key=lambda item: (item[0].epoch_ms, item[1], item[0].seq), reverse=True)
        return merged[:limit]

    def _observe(self, obs: Observation) -> None:
        before = self.screen
        self.screen = next_screen(before, obs)
        entered = self.screen.kind is Kind.RESTARTING and before.kind is not Kind.RESTARTING
        left = before.kind is Kind.RESTARTING and self.screen.kind is not Kind.RESTARTING
        if entered:
            self.gaps.append(Gap(start_ms=obs.mono_ms))
            pid = "?" if before.pid is None else str(before.pid)
            text = f"devs-scsbus pid {pid} gone: /dev/so101 vanished"
            self.add_bridge_event("exit", text, obs.epoch_ms)
            self._log("scsbus-bridge: /dev/so101 vanished; answering from last known values")
        elif left and self.gaps:
            self.gaps[-1].end_ms = obs.mono_ms

    def _update_speeds(self, positions: dict[str, int], mono_ms: float) -> None:
        last_ms = self._last_sample_ms
        self._last_sample_ms = mono_ms
        if last_ms is None or mono_ms <= last_ms:
            return
        seconds = (mono_ms - last_ms) / MS_PER_S
        self.speeds = {
            joint: round((ticks - self.positions.get(joint, ticks)) / seconds)
            for joint, ticks in positions.items()
        }

    def _prune(self, mono_ms: float) -> None:
        elbow_from = mono_ms - ELBOW_WINDOW_MS
        while self.elbow and self.elbow[0][0] < elbow_from:
            self.elbow.popleft()
        while self.gaps and self.gaps[0].end_ms is not None and self.gaps[0].end_ms < elbow_from:
            self.gaps.popleft()
        period_from = mono_ms - PERIOD_WINDOW_MS
        while self.period and self.period[0][0] < period_from:
            self.period.popleft()
