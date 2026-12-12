"""The TCP session end to end over a socketpair: no network, a fake clock, inline I/O."""

import asyncio
import contextlib
import errno
import socket

from fakes import RecordingOps, make_tree

from so101_bridge.bus import ERR_REFUSED, ServoBus
from so101_bridge.clock import FakeClock
from so101_bridge.contract import JOINTS
from so101_bridge.feetech import (
    BROADCAST_ID,
    FrameParser,
    Instruction,
    encode_instruction,
    read_u16_le,
    sync_read_params,
    sync_write_params,
    u16_le,
)
from so101_bridge.iorunner import InlineIo
from so101_bridge.monitor import Monitor
from so101_bridge.poller import sample_fast, sample_slow
from so101_bridge.server import CONNECTION_RESET, BridgeServer, _lost
from so101_bridge.sim import SimJointStore
from so101_bridge.store import FsJointStore

BRIDGE_PID = 402003
TIMEOUT_S = 2.0
STATUS_LEN = 6
POSITION_REPLY_LEN = 8


class Harness:
    def __init__(self, store, clock):
        self.store = store
        self.clock = clock
        self.lines = []
        self.monitor = Monitor(self.lines.append, BRIDGE_PID)
        self.io = InlineIo()
        self.server = BridgeServer(
            store,
            self.monitor,
            ServoBus(self.lines.append),
            self.io,
            clock,
            self.lines.append,
        )

    async def sample(self):
        await sample_fast(self.store, self.monitor, self.io, self.clock)
        await sample_slow(self.store, self.monitor, self.io, self.clock)

    async def connect(self):
        server_sock, client_sock = socket.socketpair()
        reader, writer = await asyncio.open_connection(sock=server_sock)
        session = asyncio.ensure_future(self.server.handle_client(reader, writer))
        client_reader, client_writer = await asyncio.open_connection(sock=client_sock)
        await asyncio.sleep(0.01)  # let the session open its goal files
        return session, client_reader, client_writer


async def ask(reader, writer, packet, reply_len):
    writer.write(packet)
    await writer.drain()
    data = await asyncio.wait_for(reader.readexactly(reply_len), TIMEOUT_S)
    return FrameParser().feed(data)


async def hang_up(session, writer):
    writer.close()
    await asyncio.wait_for(session, TIMEOUT_S)


def sim_harness():
    clock = FakeClock()
    return Harness(SimJointStore(clock, bridge_pid=BRIDGE_PID), clock)


def test_lerobot_style_exchange_reads_positions_and_moves_the_arm():
    harness = sim_harness()

    async def scenario():
        await harness.sample()
        session, reader, writer = await harness.connect()
        pong = await ask(reader, writer, encode_instruction(1, Instruction.PING), STATUS_LEN)
        assert pong[0].servo_id == 1
        ids = [joint.servo_id for joint in JOINTS]
        packet = encode_instruction(
            BROADCAST_ID,
            Instruction.SYNC_READ,
            sync_read_params(56, 2, ids),
        )
        replies = await ask(reader, writer, packet, POSITION_REPLY_LEN * len(ids))
        assert [read_u16_le(frame.params) for frame in replies] == [
            2047,
            1580,
            2214,
            2630,
            2048,
            1920,
        ]
        goals = sync_write_params(42, 2, [(3, u16_le(2400))])
        writer.write(encode_instruction(BROADCAST_ID, Instruction.SYNC_WRITE, goals))
        await writer.drain()
        await asyncio.sleep(0.05)
        assert harness.store.read_joint("elbow_flex").goal == 2400
        assert harness.store.read_status().clients == 1
        assert harness.monitor.session.peer == "local client"
        await hang_up(session, writer)
        assert harness.store.read_status().mode == "resting"
        assert harness.monitor.session is None
        assert harness.monitor.last_disconnect.reason == "closed"
        assert harness.server.active_peer is None

    asyncio.run(scenario())
    assert harness.lines[0] == "scsbus-bridge: local client connected"
    assert harness.lines[-1] == "scsbus-bridge: local client closed (closed)"


def test_disconnect_closes_every_goal_fd(tmp_path):
    clock = FakeClock()
    ops = RecordingOps()
    harness = Harness(FsJointStore(str(make_tree(tmp_path)), ops), clock)

    async def scenario():
        await harness.sample()
        session, reader, writer = await harness.connect()
        await ask(reader, writer, encode_instruction(3, Instruction.PING), STATUS_LEN)
        held = ops.open_for_writing()
        assert held == sorted(f"{tmp_path}/{joint.name}/goal" for joint in JOINTS)
        await hang_up(session, writer)
        assert ops.open_for_writing() == []

    asyncio.run(scenario())


class SwallowsCancelIo(InlineIo):
    """Python 3.9's wait_for: a cancel that lands as the call finishes is swallowed."""

    async def run(self, fn, *args):
        result = fn(*args)
        with contextlib.suppress(asyncio.CancelledError):
            await asyncio.sleep(0.1)  # the session ends while this call is in flight
        return result


def test_session_ends_even_if_a_cancel_is_swallowed():
    """Regression: on Python 3.9 the session hung after a quick ping-and-close, and every
    later client was refused as "one client at a time"."""
    harness = sim_harness()
    harness.io = SwallowsCancelIo()
    harness.server = BridgeServer(
        harness.store,
        harness.monitor,
        ServoBus(harness.lines.append),
        harness.io,
        harness.clock,
        harness.lines.append,
    )

    async def scenario():
        await harness.sample()
        for _ in range(3):
            session, reader, writer = await harness.connect()
            await ask(reader, writer, encode_instruction(1, Instruction.PING), STATUS_LEN)
            await hang_up(session, writer)
            assert harness.server.active_peer is None

    asyncio.run(scenario())
    assert not any("refused" in line for line in harness.lines)


def test_one_client_at_a_time():
    harness = sim_harness()

    async def scenario():
        await harness.sample()
        first, reader, writer = await harness.connect()
        second, second_reader, _ = await harness.connect()
        await asyncio.wait_for(second, TIMEOUT_S)
        assert await asyncio.wait_for(second_reader.read(), TIMEOUT_S) == b""
        pong = await ask(reader, writer, encode_instruction(2, Instruction.PING), STATUS_LEN)
        assert pong[0].servo_id == 2
        assert harness.store.read_status().clients == 1
        await hang_up(first, writer)

    asyncio.run(scenario())
    busy = "local client is connected (one client at a time)"
    assert f"scsbus-bridge: refused local client: {busy}" in harness.lines


def test_refused_id_write_answers_error_2_and_logs_like_the_mock():
    harness = sim_harness()

    async def scenario():
        await harness.sample()
        session, reader, writer = await harness.connect()
        packet = encode_instruction(3, Instruction.WRITE, bytes((5, 7)))
        reply = await ask(reader, writer, packet, STATUS_LEN)
        assert (reply[0].servo_id, reply[0].code) == (3, ERR_REFUSED)
        await hang_up(session, writer)

    asyncio.run(scenario())
    line = "bridge: WRITE id 3 reg 0x05 -> /dev/so101/elbow_flex/id: Permission denied"
    assert line in harness.lines
    event = harness.monitor.bridge_events[-1]
    assert (event.kind, event.text) == ("refused", line.removeprefix("bridge: "))


def test_driver_restart_mid_session_buffers_and_flushes():
    harness = sim_harness()

    async def scenario():
        await harness.sample()
        session, reader, writer = await harness.connect()
        harness.store.restart_driver(down_ms=290)
        await harness.sample()
        pong = await ask(reader, writer, encode_instruction(3, Instruction.PING), STATUS_LEN)
        assert pong[0].servo_id == 3  # still answering from the last known values
        goals = sync_write_params(42, 2, [(3, u16_le(2400)), (6, u16_le(2000))])
        writer.write(encode_instruction(BROADCAST_ID, Instruction.SYNC_WRITE, goals))
        await writer.drain()
        await asyncio.sleep(0.05)
        gone = "scsbus-bridge: /dev/so101 gone, buffering 2 goals, LeRobot not told"
        assert gone in harness.lines
        harness.clock.advance(400)
        await asyncio.sleep(0.3)
        assert harness.store.read_joint("elbow_flex").goal == 2400
        assert harness.store.read_joint("gripper").goal == 2000
        await hang_up(session, writer)

    asyncio.run(scenario())
    back = "scsbus-bridge: /dev/so101 back, flushed goals for 2 of 6 joints"
    assert back in harness.lines


def test_stalled_false_header_is_skipped_and_the_next_frame_answered():
    harness = sim_harness()

    async def scenario():
        await harness.sample()
        session, reader, writer = await harness.connect()
        false_header = bytes.fromhex("FFFF0150")
        packet = false_header + encode_instruction(1, Instruction.PING)
        pong = await ask(reader, writer, packet, STATUS_LEN)
        assert pong[0].servo_id == 1
        await hang_up(session, writer)

    asyncio.run(scenario())


def test_connection_end_reasons_match_the_mocks():
    assert _lost(ConnectionResetError(errno.ECONNRESET, "reset")) == CONNECTION_RESET
    assert CONNECTION_RESET == "connection reset"
    lost = _lost(TimeoutError(errno.ETIMEDOUT, "Operation timed out"))
    assert lost == "connection lost: Operation timed out"
