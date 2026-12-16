"""Feetech SCS/STS serial-bus packet codec.

Every packet on the bus is one frame::

    FF FF <id> <len> <body...> <checksum>

``body`` is ``<instruction> <params...>`` from host to servo and ``<error> <data...>`` from
servo to host. ``len`` counts the body plus the checksum, and
``checksum = ~(id + len + sum(body)) & 0xFF``. Multi-byte values are little-endian (STS
series). TCP delivers frames split and merged at arbitrary points, so :class:`FrameParser`
is incremental and resynchronises after garbage or a bad checksum.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from enum import IntEnum

HEADER = bytes((0xFF, 0xFF))
PREFIX_LEN = 4  # FF FF id len
BROADCAST_ID = 0xFE
INVALID_ID = 0xFF
MIN_LENGTH = 2  # one instruction or error byte, plus the checksum
MAX_FRAME_LENGTH = 128  # bridge limit; frames on a six-servo bus stay far below it
BYTE_MASK = 0xFF
U16_MAX = 0xFFFF


class Instruction(IntEnum):
    """Host-to-servo instruction codes."""

    PING = 0x01
    READ = 0x02
    WRITE = 0x03
    REG_WRITE = 0x04
    ACTION = 0x05
    SYNC_READ = 0x82
    SYNC_WRITE = 0x83


class ProtocolError(ValueError):
    """A frame or parameter block that does not follow the Feetech protocol."""


@dataclass(frozen=True)
class Frame:
    """One checksum-verified frame: the id and the body between length and checksum."""

    servo_id: int
    body: bytes

    @property
    def code(self) -> int:
        """Instruction code (host frames) or error byte (status frames)."""
        return self.body[0]

    @property
    def params(self) -> bytes:
        """Parameters (host frames) or data (status frames)."""
        return self.body[1:]


def checksum(servo_id: int, length: int, body: bytes) -> int:
    """The inverted low byte of the sum of every byte from id to the end of the body."""
    return ~(servo_id + length + sum(body)) & BYTE_MASK


def encode_frame(servo_id: int, body: bytes) -> bytes:
    """Frame ``body`` for ``servo_id``; raises ProtocolError for an id or size out of range."""
    if not 0 <= servo_id <= BROADCAST_ID:
        raise ProtocolError(f"servo id {servo_id} is outside 0..{BROADCAST_ID}")
    length = len(body) + 1
    if not MIN_LENGTH <= length <= MAX_FRAME_LENGTH:
        raise ProtocolError(f"frame length {length} is outside {MIN_LENGTH}..{MAX_FRAME_LENGTH}")
    check = checksum(servo_id, length, body)
    return HEADER + bytes((servo_id, length)) + body + bytes((check,))


def encode_instruction(servo_id: int, instruction: int, params: bytes = b"") -> bytes:
    """Build a host-to-servo instruction frame."""
    return encode_frame(servo_id, bytes((instruction,)) + params)


def encode_status(servo_id: int, error: int, data: bytes = b"") -> bytes:
    """Build a servo-to-host status frame."""
    return encode_frame(servo_id, bytes((error,)) + data)


def u16_le(value: int) -> bytes:
    """Encode an unsigned 16-bit value, little-endian."""
    if not 0 <= value <= U16_MAX:
        raise ProtocolError(f"{value} does not fit in 16 bits")
    return value.to_bytes(2, "little")


def read_u16_le(data: bytes, offset: int = 0) -> int:
    """Decode the unsigned little-endian 16-bit value at ``offset``."""
    end = offset + 2
    if end > len(data):
        raise ProtocolError(f"need 2 bytes at offset {offset}, have {len(data)}")
    return int.from_bytes(data[offset:end], "little")


def encode_sign_magnitude(value: int, sign_bit: int) -> int:
    """Encode ``value`` as sign-magnitude with the sign in bit ``sign_bit``."""
    sign = 1 << sign_bit
    magnitude = abs(value)
    if magnitude >= sign:
        raise ProtocolError(f"{value} does not fit below sign bit {sign_bit}")
    return magnitude | sign if value < 0 else magnitude


def decode_sign_magnitude(raw: int, sign_bit: int) -> int:
    """Decode a sign-magnitude value with the sign in bit ``sign_bit``."""
    sign = 1 << sign_bit
    magnitude = raw & (sign - 1)
    return -magnitude if raw & sign else magnitude


def sync_read_params(address: int, size: int, servo_ids: Sequence[int]) -> bytes:
    """Parameters of a SYNC_READ: start address, bytes per servo, then the ids."""
    return bytes((address, size, *servo_ids))


def parse_sync_read(params: bytes) -> tuple[int, int, tuple[int, ...]]:
    """Split SYNC_READ parameters into (address, size, ids)."""
    if len(params) < 3:
        raise ProtocolError("SYNC_READ needs an address, a size and at least one id")
    if params[1] == 0:
        raise ProtocolError("SYNC_READ size must be at least 1 byte")
    return params[0], params[1], tuple(params[2:])


def sync_write_params(address: int, size: int, items: Sequence[tuple[int, bytes]]) -> bytes:
    """Parameters of a SYNC_WRITE: start address, bytes per servo, then id + data per servo."""
    out = bytearray((address, size))
    for servo_id, data in items:
        if len(data) != size:
            raise ProtocolError(f"id {servo_id} has {len(data)} bytes, SYNC_WRITE size is {size}")
        out.append(servo_id)
        out += data
    return bytes(out)


def parse_sync_write(params: bytes) -> tuple[int, int, list[tuple[int, bytes]]]:
    """Split SYNC_WRITE parameters into (address, size, [(id, data), ...])."""
    if len(params) < 2:
        raise ProtocolError("SYNC_WRITE needs an address and a size")
    address, size = params[0], params[1]
    if size == 0:
        raise ProtocolError("SYNC_WRITE size must be at least 1 byte")
    body = params[2:]
    stride = size + 1
    if not body or len(body) % stride:
        raise ProtocolError(f"SYNC_WRITE body of {len(body)} bytes is not a multiple of {stride}")
    items: list[tuple[int, bytes]] = []
    for start in range(0, len(body), stride):
        end = start + stride
        chunk = body[start:end]
        items.append((chunk[0], bytes(chunk[1:])))
    return address, size, items


class FrameParser:
    """Incremental parser for a byte stream that may split, merge or corrupt frames."""

    def __init__(self, max_length: int = MAX_FRAME_LENGTH) -> None:
        self._buf = bytearray()
        self._max_length = max_length
        self.discarded_bytes = 0
        self.bad_checksums = 0

    @property
    def pending(self) -> int:
        """Bytes held back waiting for the rest of a frame."""
        return len(self._buf)

    def feed(self, data: bytes) -> list[Frame]:
        """Add ``data`` and return every complete, valid frame now available, in order."""
        self._buf += data
        frames: list[Frame] = []
        frame = self._next_frame()
        while frame is not None:
            frames.append(frame)
            frame = self._next_frame()
        return frames

    def skip_stalled(self) -> list[Frame]:
        """Drop the first held byte (a false header that never completed) and parse again."""
        self._discard(min(1, len(self._buf)))
        return self.feed(b"")

    def _next_frame(self) -> Frame | None:
        while True:
            start = self._buf.find(HEADER)
            if start < 0:
                self._discard(len(self._buf) - self._trailing_header_byte())
                return None
            self._discard(start)
            if len(self._buf) < PREFIX_LEN:
                return None
            servo_id = self._buf[2]
            length = self._buf[3]
            if servo_id == INVALID_ID or not MIN_LENGTH <= length <= self._max_length:
                self._discard(1)
                continue
            total = PREFIX_LEN + length
            if len(self._buf) < total:
                return None
            check_at = total - 1
            body = bytes(self._buf[PREFIX_LEN:check_at])
            if checksum(servo_id, length, body) != self._buf[check_at]:
                self.bad_checksums += 1
                self._discard(1)
                continue
            del self._buf[:total]
            return Frame(servo_id, body)

    def _trailing_header_byte(self) -> int:
        """1 when the buffer ends in 0xFF, which may be the first half of a header."""
        return 1 if self._buf[-1:] == HEADER[:1] else 0

    def _discard(self, count: int) -> None:
        if count > 0:
            del self._buf[:count]
            self.discarded_bytes += count
