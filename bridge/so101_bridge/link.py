"""The bridge's goal files for one TCP session, kept across driver restarts.

While LeRobot is connected the bridge holds every ``<joint>/goal`` open for writing, so the
driver counts it as one live client; closing them is how the driver learns the client is
gone (close_ocb, then the rest pose). If the driver vanishes the link keeps the latest goal
per joint, retries with backoff and flushes one goal per joint when /dev/so101 is back.
LeRobot is never told.

``submit`` runs on the event loop; ``flush`` and ``close`` run on the bridge's single goal
I/O thread, so only the pending-goal dict needs a lock.
"""

from __future__ import annotations

import threading
from collections.abc import Callable

from .clock import Clock
from .contract import JOINTS
from .store import DriverGone, GoalWriter, JointStore, StoreError

RETRY_FIRST_MS = 20.0
RETRY_CAP_MS = 100.0
RETRY_FACTOR = 2.0


class Backoff:
    """Doubling retry delay with a cap, reset on success."""

    def __init__(self, first_ms: float = RETRY_FIRST_MS, cap_ms: float = RETRY_CAP_MS) -> None:
        self._first_ms = first_ms
        self._cap_ms = cap_ms
        self._next_ms = first_ms

    def next_delay_ms(self) -> float:
        delay = self._next_ms
        self._next_ms = min(self._cap_ms, delay * RETRY_FACTOR)
        return delay

    def reset(self) -> None:
        self._next_ms = self._first_ms


class GoalLink:
    """One session's goal files, with the latest goal per joint buffered while they are gone."""

    def __init__(
        self,
        store: JointStore,
        clock: Clock,
        log: Callable[[str], None],
        backoff: Backoff | None = None,
    ) -> None:
        self._store = store
        self._clock = clock
        self._log = log
        self._backoff = backoff or Backoff()
        self._lock = threading.Lock()
        self._pending: dict[str, int] = {}
        self._writer: GoalWriter | None = None
        self._down = False
        self._ever_open = False
        self._retry_at_ms = 0.0
        self._closed = False

    @property
    def is_open(self) -> bool:
        """True while the goal files are held open."""
        return self._writer is not None

    @property
    def is_down(self) -> bool:
        """True while the driver is away and goals are being buffered."""
        return self._down

    def pending(self) -> dict[str, int]:
        """Goals not yet written, by joint."""
        with self._lock:
            return dict(self._pending)

    def retry_in_ms(self) -> float:
        """How long until the next reopen attempt is due."""
        return max(0.0, self._retry_at_ms - self._clock.monotonic_ms())

    def submit(self, joint: str, ticks: int) -> None:
        """Queue a goal in driver ticks; a newer goal for the same joint replaces it."""
        with self._lock:
            self._pending[joint] = ticks

    def flush(self) -> None:
        """Open the goal files if needed and write every pending goal."""
        if self._closed:
            return
        batch = self._take()
        if self._writer is None and not self._reopen(batch):
            return
        self._write_batch(batch)

    def close(self) -> None:
        """Close the goal files (the driver sees the client leave) and drop pending goals."""
        self._closed = True
        self._drop_writer()
        with self._lock:
            self._pending.clear()

    def _take(self) -> dict[str, int]:
        with self._lock:
            batch = self._pending
            self._pending = {}
        return batch

    def _requeue(self, goals: dict[str, int]) -> None:
        with self._lock:
            for joint, ticks in goals.items():
                self._pending.setdefault(joint, ticks)

    def _reopen(self, batch: dict[str, int]) -> bool:
        if self._down and self._clock.monotonic_ms() < self._retry_at_ms:
            self._requeue(batch)
            return False
        try:
            self._writer = self._store.open_goals()
        except StoreError as err:
            self._requeue(batch)
            self._went_down(err)
            return False
        self._ever_open = True
        return True

    def _write_batch(self, batch: dict[str, int]) -> None:
        writer = self._writer
        if writer is None:
            return
        unsent = dict(batch)
        for joint, ticks in batch.items():
            try:
                writer.write(joint, ticks)
            except DriverGone as err:
                self._drop_writer()
                self._requeue(unsent)
                self._went_down(err)
                return
            except StoreError as err:
                self._log(f"scsbus-bridge: goal {ticks} for {joint} not written: {err.reason}")
            del unsent[joint]
        if self._down:
            self._came_back(len(batch))

    def _went_down(self, err: StoreError) -> None:
        self._retry_at_ms = self._clock.monotonic_ms() + self._backoff.next_delay_ms()
        if self._down:
            return
        self._down = True
        if not self._ever_open:
            self._log(f"scsbus-bridge: cannot open goal files ({err}); retrying")
            return
        count = len(self.pending())
        self._log(f"scsbus-bridge: /dev/so101 gone, buffering {count} goals, LeRobot not told")

    def _came_back(self, flushed: int) -> None:
        self._down = False
        self._backoff.reset()
        if flushed == len(JOINTS):
            self._log("scsbus-bridge: /dev/so101 back, flushed 1 goal per joint")
        elif flushed:
            text = f"flushed goals for {flushed} of {len(JOINTS)} joints"
            self._log(f"scsbus-bridge: /dev/so101 back, {text}")
        else:
            self._log("scsbus-bridge: /dev/so101 back, no goals were waiting")

    def _drop_writer(self) -> None:
        writer = self._writer
        self._writer = None
        if writer is not None:
            writer.close()
