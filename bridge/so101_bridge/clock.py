"""Time sources: the system clock in production, a hand-advanced clock in tests."""

from __future__ import annotations

import time
from typing import Protocol

MS_PER_S = 1000.0
NS_PER_MS = 1_000_000
FAKE_EPOCH_MS = 1_765_917_738_000  # 16 Dec 2025, an arbitrary fixed start for tests


class Clock(Protocol):
    """Monotonic milliseconds for durations, wall-clock epoch milliseconds for display."""

    def monotonic_ms(self) -> float: ...

    def epoch_ms(self) -> int: ...


class SystemClock:
    """The real clocks."""

    def monotonic_ms(self) -> float:
        return time.monotonic() * MS_PER_S

    def epoch_ms(self) -> int:
        return time.time_ns() // NS_PER_MS


class FakeClock:
    """A clock that moves only when a test advances it."""

    def __init__(self, epoch_ms: int = FAKE_EPOCH_MS, monotonic_ms: float = 0.0) -> None:
        self._epoch_ms = epoch_ms
        self._monotonic_ms = monotonic_ms

    def monotonic_ms(self) -> float:
        return self._monotonic_ms

    def epoch_ms(self) -> int:
        return self._epoch_ms + round(self._monotonic_ms)

    def advance(self, ms: float) -> None:
        if ms < 0:
            raise ValueError(f"a clock cannot go back {ms} ms")
        self._monotonic_ms += ms
