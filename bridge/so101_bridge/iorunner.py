"""Blocking /dev/so101 calls run off the event loop, one at a time, each with a deadline.

A resource manager that hangs would block a read forever. Each runner owns one thread, so
calls stay ordered; a call that misses its deadline raises IoTimeout, and while it is still
blocked the runner refuses new calls instead of queueing them without bound.
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from typing import Any, Protocol, TypeVar

T = TypeVar("T")
MS_PER_S = 1000.0


class IoTimeout(Exception):
    """A /dev/so101 call did not finish in time; the driver may be hung or stopped."""


class Io(Protocol):
    """Something that can run a blocking call for the event loop."""

    async def run(self, fn: Callable[..., T], *args: Any) -> T: ...

    def run_later(self, fn: Callable[[], Any]) -> None: ...


class IoRunner:
    """One worker thread for blocking calls, each bounded by ``timeout_s``."""

    def __init__(self, name: str, timeout_s: float) -> None:
        self._name = name
        self._timeout_s = timeout_s
        self._executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix=name)
        self._inflight: Future[Any] | None = None

    async def run(self, fn: Callable[..., T], *args: Any) -> T:
        if self._inflight is not None and not self._inflight.done():
            raise IoTimeout(f"{self._name}: an earlier call is still blocked")
        future = self._executor.submit(fn, *args)
        self._inflight = future
        try:
            return await asyncio.wait_for(asyncio.wrap_future(future), self._timeout_s)
        except asyncio.TimeoutError as err:
            limit_ms = self._timeout_s * MS_PER_S
            raise IoTimeout(f"{self._name}: no answer within {limit_ms:.0f} ms") from err

    def run_later(self, fn: Callable[[], Any]) -> None:
        """Queue ``fn`` behind whatever is running, without waiting for it."""
        self._executor.submit(fn)

    def shutdown(self) -> None:
        self._executor.shutdown(wait=False)


class InlineIo:
    """Runs calls directly on the caller's thread: for tests and the simulator."""

    async def run(self, fn: Callable[..., T], *args: Any) -> T:
        return fn(*args)

    def run_later(self, fn: Callable[[], Any]) -> None:
        fn()
