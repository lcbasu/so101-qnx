"""Six emulated STS3215 servos that answer LeRobot, backed by the driver's files.

LeRobot's stock FeetechMotorsBus talks to this as if it were a real bus:

* present position, speed, load and temperature come from the latest /dev/so101 sample,
  and keep coming from the last known values while the driver restarts;
* Goal_Position writes become driver goals;
* Homing_Offset is applied here: present = (driver - offset) mod 4096 and
  goal = (client + offset) mod 4096;
* configuration and calibration writes (torque, lock, mode, PID, return delay, acceleration,
  position limits, homing offset) stay in the bridge's shadow registers, because the
  driver's own limits are the authority;
* ID writes are forwarded to ``<joint>/id`` and normally refused by secpol; baud writes are
  refused here, because the driver owns the bus baud rate.

The bus is pure: it returns replies and goals, and the session does the I/O.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Protocol

from . import registers as reg
from .contract import JOINTS, MAX_TICK
from .feetech import (
    BROADCAST_ID,
    Frame,
    Instruction,
    ProtocolError,
    encode_status,
    parse_sync_read,
    parse_sync_write,
)

ERR_NONE = 0x00
ERR_REFUSED = 0x02  # what LeRobot sees when the driver or the bridge refuses a write
ERR_INSTRUCTION = 0x40  # malformed or unknown instruction
KEPT = "kept in bridge; driver limits unchanged"


@dataclass(frozen=True)
class LiveServo:
    """What the driver last reported for one joint, in driver ticks (no homing offset)."""

    position: int
    goal: int
    speed: int
    load: int
    temp: int
    answering: bool


class ArmView(Protocol):
    """The latest known state of each joint; None until the first sample lands."""

    def live(self, joint: str) -> LiveServo | None: ...


@dataclass(frozen=True)
class IdForward:
    """An ID write that must reach ``<joint>/id`` before the servo can answer."""

    servo_id: int
    joint: str
    new_id: int


@dataclass
class BusResult:
    """What one instruction produced: status packets, driver goals, a pending ID write."""

    replies: list[bytes] = field(default_factory=list)
    goals: dict[str, int] = field(default_factory=dict)
    forward: IdForward | None = None


Handler = Callable[[Frame, ArmView, BusResult], None]


class ServoBus:
    """The emulated bus: one shadow register file per servo plus the homing-offset maths."""

    def __init__(
        self,
        log: Callable[[str], None],
        calibration: dict[int, dict[str, int]] | None = None,
    ) -> None:
        self._log = log
        self._joint_by_id = {joint.servo_id: joint.name for joint in JOINTS}
        self._regs = {joint.servo_id: reg.RegisterFile(joint.servo_id) for joint in JOINTS}
        self._client_goal: set[int] = set()
        self._staged: dict[int, tuple[int, bytes]] = {}
        self.calibration_dirty = False
        self._handlers: dict[Instruction, Handler] = {
            Instruction.PING: self._ping,
            Instruction.READ: self._read,
            Instruction.WRITE: self._write,
            Instruction.REG_WRITE: self._reg_write,
            Instruction.ACTION: self._action,
            Instruction.SYNC_READ: self._sync_read,
            Instruction.SYNC_WRITE: self._sync_write,
        }
        for servo_id, values in (calibration or {}).items():
            self._restore(servo_id, values)

    def handle(self, frame: Frame, view: ArmView) -> BusResult:
        """Act on one instruction frame and return what a real bus would answer."""
        result = BusResult()
        try:
            instruction = Instruction(frame.code)
        except ValueError:
            code = f"0x{frame.code:02X}"
            self._log(f"scsbus-bridge: unknown instruction {code} for id {frame.servo_id}")
            self._error_reply(frame.servo_id, view, result)
            return result
        try:
            self._handlers[instruction](frame, view, result)
        except ProtocolError as err:
            self._log(f"scsbus-bridge: bad {instruction.name} for id {frame.servo_id}: {err}")
            self._error_reply(frame.servo_id, view, result)
        return result

    def finish_forward(self, forward: IdForward, error: str | None) -> list[bytes]:
        """Status reply for a forwarded ID write, once the driver has answered it."""
        if error is not None:
            return [encode_status(forward.servo_id, ERR_REFUSED)]
        self._renumber(forward.servo_id, forward.new_id)
        # The SDK checks the reply id against the id it addressed, so answer as the old id.
        return [encode_status(forward.servo_id, ERR_NONE)]

    def calibration(self) -> dict[int, dict[str, int]]:
        """The persisted shadow registers (what LeRobot's calibration reads back), by id."""
        saved = {}
        for servo_id, regs in self._regs.items():
            saved[servo_id] = {register.name: regs.get(register) for register in reg.PERSISTED}
        return saved

    def homing_offset(self, servo_id: int) -> int:
        """Signed homing offset in ticks for one servo."""
        return reg.decode_homing_offset(self._regs[servo_id].get(reg.HOMING_OFFSET))

    def _ping(self, frame: Frame, view: ArmView, result: BusResult) -> None:
        for servo_id in self._targets(frame.servo_id):
            if self._live(servo_id, view) is not None:
                result.replies.append(encode_status(servo_id, ERR_NONE))

    def _read(self, frame: Frame, view: ArmView, result: BusResult) -> None:
        if len(frame.params) != 2:
            raise ProtocolError("READ needs an address and a length")
        live = self._live(frame.servo_id, view)
        if frame.servo_id == BROADCAST_ID or live is None:
            return
        address, length = frame.params
        data = self._memory(frame.servo_id, live, address, length)
        result.replies.append(encode_status(frame.servo_id, ERR_NONE, data))

    def _write(self, frame: Frame, view: ArmView, result: BusResult) -> None:
        address, data = _address_and_data(frame.params, "WRITE")
        if frame.servo_id == BROADCAST_ID:
            for servo_id in self._answering(self._targets(BROADCAST_ID), view):
                self._apply(servo_id, address, data, "WRITE", result, unicast=False)
            return
        if self._live(frame.servo_id, view) is None:
            return
        error = self._apply(frame.servo_id, address, data, "WRITE", result, unicast=True)
        if result.forward is None:
            result.replies.append(encode_status(frame.servo_id, error))

    def _reg_write(self, frame: Frame, view: ArmView, result: BusResult) -> None:
        address, data = _address_and_data(frame.params, "REG_WRITE")
        reg.checked_end(address, len(data))
        for servo_id in self._answering(self._targets(frame.servo_id), view):
            self._staged[servo_id] = (address, data)
        if frame.servo_id != BROADCAST_ID and self._live(frame.servo_id, view) is not None:
            result.replies.append(encode_status(frame.servo_id, ERR_NONE))

    def _action(self, frame: Frame, view: ArmView, result: BusResult) -> None:
        for servo_id in self._answering(self._targets(frame.servo_id), view):
            staged = self._staged.pop(servo_id, None)
            if staged is not None:
                self._apply(servo_id, staged[0], staged[1], "ACTION", result, unicast=False)
        if frame.servo_id != BROADCAST_ID and self._live(frame.servo_id, view) is not None:
            result.replies.append(encode_status(frame.servo_id, ERR_NONE))

    def _sync_read(self, frame: Frame, view: ArmView, result: BusResult) -> None:
        address, length, servo_ids = parse_sync_read(frame.params)
        for servo_id in servo_ids:
            live = self._live(servo_id, view)
            if live is not None:
                data = self._memory(servo_id, live, address, length)
                result.replies.append(encode_status(servo_id, ERR_NONE, data))

    def _sync_write(self, frame: Frame, view: ArmView, result: BusResult) -> None:
        address, _, items = parse_sync_write(frame.params)
        for servo_id, data in items:
            if self._live(servo_id, view) is not None:
                self._apply(servo_id, address, data, "SYNC_WRITE", result, unicast=False)

    def _apply(
        self,
        servo_id: int,
        address: int,
        data: bytes,
        origin: str,
        result: BusResult,
        unicast: bool,
    ) -> int:
        """Apply one write to one servo's shadow registers; returns the status error byte."""
        where = f"bridge: {origin} id {servo_id} reg 0x{address:02X}"
        hit = reg.touched(address, len(data))
        if reg.BAUD_RATE in hit:
            self._log(f"{where} refused: devs-scsbus owns the bus baud rate")
            return ERR_REFUSED
        if reg.ID in hit:
            return self._stage_id_write(servo_id, address, data, where, result, unicast)
        read_only = [register for register in hit if register.access is reg.Access.READ_ONLY]
        if read_only:
            self._log(f"{where} refused: {reg.names(read_only)} is read-only")
            return ERR_INSTRUCTION
        regs = self._regs[servo_id]
        regs.write(address, data)
        if reg.GOAL_POSITION in hit:
            self._client_goal.add(servo_id)
            joint = self._joint_by_id[servo_id]
            goal = min(regs.get(reg.GOAL_POSITION), MAX_TICK)
            result.goals[joint] = reg.to_driver_frame(goal, self.homing_offset(servo_id))
        kept = [register for register in hit if register is not reg.GOAL_POSITION]
        if kept or not hit:
            self._log(f"{where} {reg.names(kept) or 'unmapped bytes'} {KEPT}")
        if any(register in reg.PERSISTED for register in hit):
            self.calibration_dirty = True
        return ERR_NONE

    def _stage_id_write(
        self,
        servo_id: int,
        address: int,
        data: bytes,
        where: str,
        result: BusResult,
        unicast: bool,
    ) -> int:
        if address != reg.ID.address or len(data) != 1:
            self._log(f"{where} refused: write the ID register on its own")
            return ERR_REFUSED
        if not unicast or result.forward is not None:
            self._log(f"{where} refused: an ID change needs a single-servo WRITE")
            return ERR_REFUSED
        joint = self._joint_by_id[servo_id]
        result.forward = IdForward(servo_id=servo_id, joint=joint, new_id=data[0])
        return ERR_NONE

    def _memory(self, servo_id: int, live: LiveServo, address: int, length: int) -> bytes:
        """Shadow bytes with the live registers laid over them."""
        data = bytearray(self._regs[servo_id].read(address, length))
        reg.overlay(data, address, self._live_registers(servo_id, live))
        return bytes(data)

    def _live_registers(self, servo_id: int, live: LiveServo) -> dict[reg.Register, int]:
        offset = self.homing_offset(servo_id)
        values = {
            reg.PRESENT_POSITION: reg.to_servo_frame(live.position, offset),
            reg.PRESENT_VELOCITY: reg.encode_velocity(live.speed),
            reg.PRESENT_LOAD: reg.encode_load(live.load),
            reg.PRESENT_TEMPERATURE: max(0, min(live.temp, reg.U8_MAX)),
            reg.MOVING: 1 if live.speed else 0,
        }
        if servo_id not in self._client_goal:
            values[reg.GOAL_POSITION] = reg.to_servo_frame(live.goal, offset)
        return values

    def _targets(self, servo_id: int) -> list[int]:
        if servo_id == BROADCAST_ID:
            return sorted(self._joint_by_id)
        return [servo_id]

    def _answering(self, servo_ids: list[int], view: ArmView) -> list[int]:
        return [servo_id for servo_id in servo_ids if self._live(servo_id, view) is not None]

    def _live(self, servo_id: int, view: ArmView) -> LiveServo | None:
        """The servo's live state if it is on the bus and answering, else None."""
        joint = self._joint_by_id.get(servo_id)
        if joint is None:
            return None
        live = view.live(joint)
        if live is None or not live.answering:
            return None
        return live

    def _error_reply(self, servo_id: int, view: ArmView, result: BusResult) -> None:
        if servo_id != BROADCAST_ID and self._live(servo_id, view) is not None:
            result.replies.append(encode_status(servo_id, ERR_INSTRUCTION))

    def _renumber(self, old_id: int, new_id: int) -> None:
        if old_id == new_id:
            return
        self._joint_by_id[new_id] = self._joint_by_id.pop(old_id)
        regs = self._regs.pop(old_id)
        regs.set(reg.ID, new_id)
        self._regs[new_id] = regs
        if old_id in self._client_goal:
            self._client_goal.discard(old_id)
            self._client_goal.add(new_id)
        self._staged.pop(old_id, None)

    def _restore(self, servo_id: int, values: dict[str, int]) -> None:
        regs = self._regs.get(servo_id)
        if regs is None:
            return
        for name, value in values.items():
            register = reg.PERSISTED_BY_NAME.get(name)
            if register is not None:
                regs.set(register, value)


def _address_and_data(params: bytes, what: str) -> tuple[int, bytes]:
    if len(params) < 2:
        raise ProtocolError(f"{what} needs an address and at least one byte")
    return params[0], bytes(params[1:])
