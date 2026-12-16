"""Samples /dev/so101 into the monitor: status and positions at 100 Hz, the rest at 10 Hz."""

from __future__ import annotations

import asyncio

from .clock import Clock
from .contract import ContractError
from .iorunner import Io, IoTimeout
from .monitor import Monitor, read_fast, read_slow
from .store import DriverGone, JointStore, StoreError

FAST_PERIOD_MS = 10.0
SLOW_PERIOD_MS = 100.0
MS_PER_S = 1000.0


async def sample_fast(store: JointStore, monitor: Monitor, io: Io, clock: Clock) -> None:
    """One status-and-positions sample; a missing driver is news, a bad file is logged."""
    try:
        sample = await io.run(read_fast, store)
    except (DriverGone, IoTimeout):
        monitor.on_driver_absent(clock.monotonic_ms(), clock.epoch_ms())
    except (StoreError, ContractError) as err:
        monitor.on_sample_error(err, clock.monotonic_ms())
    else:
        monitor.on_fast(sample, clock.monotonic_ms(), clock.epoch_ms())


async def sample_slow(store: JointStore, monitor: Monitor, io: Io, clock: Clock) -> None:
    """One sample of everything else; the fast sample owns the driver-gone decision."""
    try:
        sample = await io.run(read_slow, store)
    except (DriverGone, IoTimeout):
        return
    except (StoreError, ContractError) as err:
        monitor.on_sample_error(err, clock.monotonic_ms())
    else:
        monitor.on_slow(sample, clock.monotonic_ms())


async def poll_forever(store: JointStore, monitor: Monitor, io: Io, clock: Clock) -> None:
    """Sample at a steady cadence until cancelled."""
    next_slow_ms = clock.monotonic_ms()
    while True:
        started_ms = clock.monotonic_ms()
        await sample_fast(store, monitor, io, clock)
        if started_ms >= next_slow_ms:
            await sample_slow(store, monitor, io, clock)
            next_slow_ms = started_ms + SLOW_PERIOD_MS
        elapsed_ms = clock.monotonic_ms() - started_ms
        await asyncio.sleep(max(0.0, FAST_PERIOD_MS - elapsed_ms) / MS_PER_S)
