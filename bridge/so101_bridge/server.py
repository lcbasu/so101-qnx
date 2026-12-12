"""The TCP side LeRobot connects to (through socat), one client at a time.

Each session parses Feetech frames from the stream, lets the emulated bus answer them, and
hands goals to a GoalLink that holds the driver's goal files open for exactly as long as the
TCP connection lives. When the client goes (close or reset) the goal files close, which is
how devs-scsbus learns its client died and eases the arm to rest.
"""

from __future__ import annotations

import asyncio
import contextlib
import socket
from collections.abc import Callable

from .bus import IdForward, ServoBus
from .clock import Clock
from .feetech import Frame, FrameParser
from .iorunner import Io, IoTimeout
from .link import GoalLink
from .monitor import Monitor
from .shadow import save_calibration
from .store import JointStore, StoreError

READ_SIZE = 4096
STALL_TIMEOUT_S = 0.05  # a partial frame older than this is a false header: skip a byte
KEEPALIVE_IDLE_S = 2
KEEPALIVE_INTERVAL_S = 1
KEEPALIVE_COUNT = 3
CONNECTION_RESET = "connection reset"
CLOSED = "closed"
MS_PER_S = 1000.0


def peer_label(writer: asyncio.StreamWriter) -> str:
    """The client's address without the port, as the mocks show it."""
    peer = writer.get_extra_info("peername")
    if isinstance(peer, tuple) and peer:
        return str(peer[0])
    return "local client"


def tune_socket(writer: asyncio.StreamWriter) -> None:
    """No Nagle delay (LeRobot waits for every reply) and keepalive to notice a pulled cable."""
    sock = writer.get_extra_info("socket")
    if sock is None or sock.family not in (socket.AF_INET, socket.AF_INET6):
        return
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    for name, value in (
        ("TCP_KEEPIDLE", KEEPALIVE_IDLE_S),
        ("TCP_KEEPINTVL", KEEPALIVE_INTERVAL_S),
        ("TCP_KEEPCNT", KEEPALIVE_COUNT),
    ):
        option = getattr(socket, name, None)
        if option is not None:
            with contextlib.suppress(OSError):
                sock.setsockopt(socket.IPPROTO_TCP, option, value)


class BridgeServer:
    """Serves the emulated bus to one TCP client at a time."""

    def __init__(
        self,
        store: JointStore,
        monitor: Monitor,
        bus: ServoBus,
        io: Io,
        clock: Clock,
        log: Callable[[str], None],
        calibration_path: str | None = None,
    ) -> None:
        self._store = store
        self._monitor = monitor
        self._bus = bus
        self._io = io
        self._clock = clock
        self._log = log
        self._calibration_path = calibration_path
        self._active: str | None = None

    @property
    def active_peer(self) -> str | None:
        return self._active

    async def handle_client(
        self,
        reader: asyncio.StreamReader,
        writer: asyncio.StreamWriter,
    ) -> None:
        peer = peer_label(writer)
        if self._active is not None:
            busy = f"{self._active} is connected (one client at a time)"
            self._log(f"scsbus-bridge: refused {peer}: {busy}")
            await _close(writer)
            return
        self._active = peer
        tune_socket(writer)
        link = GoalLink(self._store, self._clock, self._log)
        wake = asyncio.Event()
        stop = asyncio.Event()
        self._monitor.client_connected(peer, self._clock.epoch_ms())
        self._log(f"scsbus-bridge: {peer} connected")
        flusher = asyncio.ensure_future(self._flush_forever(link, wake, stop))
        reason = CLOSED
        try:
            wake.set()
            reason = await self._serve(reader, writer, link, wake)
        finally:
            # Python 3.9's wait_for can swallow a cancel that lands as an I/O call
            # finishes, so the flusher also stops on its own when told to.
            stop.set()
            wake.set()
            flusher.cancel()
            with contextlib.suppress(asyncio.CancelledError):
                await flusher
            await self._close_link(link)
            self._active = None
            self._monitor.client_disconnected(peer, reason, self._clock.epoch_ms())
            self._log(f"scsbus-bridge: {peer} closed ({reason})")
            await _close(writer)

    async def _serve(
        self,
        reader: asyncio.StreamReader,
        writer: asyncio.StreamWriter,
        link: GoalLink,
        wake: asyncio.Event,
    ) -> str:
        parser = FrameParser()
        while True:
            try:
                frames = await self._next_frames(reader, parser)
            except OSError as err:
                return _lost(err)
            if frames is None:
                return CLOSED
            for frame in frames:
                replies = await self._answer(frame, link, wake)
                if not replies:
                    continue
                writer.write(replies)
                try:
                    await writer.drain()
                except OSError as err:
                    return _lost(err)

    async def _next_frames(
        self,
        reader: asyncio.StreamReader,
        parser: FrameParser,
    ) -> list[Frame] | None:
        """The next complete frames; None at end of stream."""
        if not parser.pending:
            data = await reader.read(READ_SIZE)
            return None if not data else parser.feed(data)
        try:
            data = await asyncio.wait_for(reader.read(READ_SIZE), STALL_TIMEOUT_S)
        except asyncio.TimeoutError:
            return parser.skip_stalled()
        return None if not data else parser.feed(data)

    async def _answer(self, frame: Frame, link: GoalLink, wake: asyncio.Event) -> bytes:
        result = self._bus.handle(frame, self._monitor)
        for joint, ticks in result.goals.items():
            link.submit(joint, ticks)
        if result.goals:
            wake.set()
        replies = list(result.replies)
        if result.forward is not None:
            error = await self._forward_id(result.forward)
            replies += self._bus.finish_forward(result.forward, error)
        if self._bus.calibration_dirty:
            await self._save_calibration()
        return b"".join(replies)

    async def _forward_id(self, forward: IdForward) -> str | None:
        """Write a new id to ``<joint>/id``; returns the OS's refusal, or None when it worked."""
        path = self._store.path(forward.joint, "id")
        try:
            await self._io.run(self._store.write_id, forward.joint, forward.new_id)
        except StoreError as err:
            reason = err.reason
        except IoTimeout as err:
            reason = str(err)
        else:
            done = f"WRITE id {forward.servo_id} reg 0x05 -> {path}: now id {forward.new_id}"
            self._log(f"bridge: {done}")
            return None
        line = f"WRITE id {forward.servo_id} reg 0x05 -> {path}: {reason}"
        self._log(f"bridge: {line}")
        self._monitor.add_bridge_event("refused", line, self._clock.epoch_ms())
        return reason

    async def _save_calibration(self) -> None:
        self._bus.calibration_dirty = False
        path = self._calibration_path
        if path is None:
            return
        try:
            await self._io.run(save_calibration, path, self._bus.calibration())
        except (OSError, IoTimeout) as err:
            self._log(f"scsbus-bridge: calibration not saved to {path}: {err}")

    async def _flush_forever(
        self,
        link: GoalLink,
        wake: asyncio.Event,
        stop: asyncio.Event,
    ) -> None:
        """Write goals as they arrive; while the driver is away, retry on the backoff clock."""
        while not stop.is_set():
            if link.is_down:
                await _wait(stop, link.retry_in_ms() / MS_PER_S)
            else:
                await wake.wait()
            if stop.is_set():
                return
            wake.clear()
            try:
                await self._io.run(link.flush)
            except IoTimeout as err:
                self._log(f"scsbus-bridge: goal write stalled ({err}); keeping the latest goals")
                await _wait(wake, STALL_TIMEOUT_S)
                wake.set()

    async def _close_link(self, link: GoalLink) -> None:
        try:
            await self._io.run(link.close)
        except IoTimeout:
            self._log("scsbus-bridge: goal files busy; closing them when the driver answers")
            self._io.run_later(link.close)


def _lost(err: OSError) -> str:
    """How a connection ended, in the words the mocks use."""
    if isinstance(err, ConnectionResetError):
        return CONNECTION_RESET
    return f"connection lost: {err.strerror or err}"


async def _wait(event: asyncio.Event, timeout_s: float) -> None:
    """Wait for ``event`` or ``timeout_s``, whichever comes first."""
    with contextlib.suppress(asyncio.TimeoutError):
        await asyncio.wait_for(event.wait(), timeout_s)


async def _close(writer: asyncio.StreamWriter) -> None:
    writer.close()
    with contextlib.suppress(OSError, asyncio.CancelledError):
        await writer.wait_closed()
