"""STS3215 control table and the bridge's per-servo emulated register file.

Every address and default below was written from memory of the Feetech STS3215 control
table as LeRobot's feetech tables name it. None was checked against the Feetech datasheet.
Copy this list into VERIFY.md and tick each one off against the datasheet:

    addr  name                     size  bridge behaviour
    0     Firmware_Major_Version   1     reports 3
    1     Firmware_Minor_Version   1     reports 10
    3     Model_Number             2     reports 777 (STS3215)
    5     ID                       1     write forwarded to <joint>/id
    6     Baud_Rate                1     write refused (driver owns the bus baud)
    7     Return_Delay_Time        1     shadow only
    9     Min_Position_Limit       2     shadow only (driver limits rule)
    11    Max_Position_Limit       2     shadow only (driver limits rule)
    21    P_Coefficient            1     shadow only
    22    D_Coefficient            1     shadow only
    23    I_Coefficient            1     shadow only
    31    Homing_Offset            2     sign-magnitude, sign bit 11; applied by the bridge
    33    Operating_Mode           1     shadow only
    40    Torque_Enable            1     shadow only
    41    Acceleration             1     shadow only
    42    Goal_Position            2     becomes <joint>/goal (+ homing offset)
    44    Goal_Time                2     shadow only
    46    Goal_Velocity            2     shadow only
    48    Torque_Limit             2     shadow only
    55    Lock                     1     shadow only
    56    Present_Position         2     <joint>/position (- homing offset)
    58    Present_Velocity         2     sign-magnitude, sign bit 15; bridge-derived
    60    Present_Load             2     <joint>/load x 10 (0..1000 = 0.1 %), direction bit 10
    62    Present_Voltage          1     0.1 V; not in /dev/so101, fixed nominal 7.4 V
    63    Present_Temperature      1     <joint>/temp, degrees C
    66    Moving                   1     bridge-derived from position changes
    85    Maximum_Acceleration     1     shadow only

Least certain: firmware 3.10, model 777, baud code 0 = 1 Mbaud, the load scale and its
direction bit, the voltage unit, and Maximum_Acceleration at 85.
"""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass
from enum import Enum

from .feetech import (
    ProtocolError,
    decode_sign_magnitude,
    encode_sign_magnitude,
    read_u16_le,
    u16_le,
)

TABLE_SIZE = 128
TICKS_PER_TURN = 4096
MAX_TICK = TICKS_PER_TURN - 1
HOMING_SIGN_BIT = 11
SPEED_SIGN_BIT = 15
MAX_SPEED_MAGNITUDE = (1 << SPEED_SIGN_BIT) - 1
LOAD_SCALE = 10  # register units per percent (0..1000 = 0.1 %)
MAX_LOAD_RAW = 1000
U8_MAX = 0xFF


class Access(Enum):
    """Whether a client may write the register."""

    READ_ONLY = "r"
    READ_WRITE = "rw"


@dataclass(frozen=True)
class Register:
    """One control-table entry."""

    name: str
    address: int
    size: int
    access: Access = Access.READ_WRITE

    @property
    def end(self) -> int:
        """First address after this register."""
        return self.address + self.size

    def overlaps(self, address: int, length: int) -> bool:
        """True when the byte range starting at ``address`` touches this register."""
        return address < self.end and self.address < address + length


FIRMWARE_MAJOR = Register("Firmware_Major_Version", 0, 1, Access.READ_ONLY)
FIRMWARE_MINOR = Register("Firmware_Minor_Version", 1, 1, Access.READ_ONLY)
MODEL_NUMBER = Register("Model_Number", 3, 2, Access.READ_ONLY)
ID = Register("ID", 5, 1)
BAUD_RATE = Register("Baud_Rate", 6, 1)
RETURN_DELAY = Register("Return_Delay_Time", 7, 1)
MIN_POSITION_LIMIT = Register("Min_Position_Limit", 9, 2)
MAX_POSITION_LIMIT = Register("Max_Position_Limit", 11, 2)
P_COEFFICIENT = Register("P_Coefficient", 21, 1)
D_COEFFICIENT = Register("D_Coefficient", 22, 1)
I_COEFFICIENT = Register("I_Coefficient", 23, 1)
HOMING_OFFSET = Register("Homing_Offset", 31, 2)
OPERATING_MODE = Register("Operating_Mode", 33, 1)
TORQUE_ENABLE = Register("Torque_Enable", 40, 1)
ACCELERATION = Register("Acceleration", 41, 1)
GOAL_POSITION = Register("Goal_Position", 42, 2)
GOAL_TIME = Register("Goal_Time", 44, 2)
GOAL_VELOCITY = Register("Goal_Velocity", 46, 2)
TORQUE_LIMIT = Register("Torque_Limit", 48, 2)
LOCK = Register("Lock", 55, 1)
PRESENT_POSITION = Register("Present_Position", 56, 2, Access.READ_ONLY)
PRESENT_VELOCITY = Register("Present_Velocity", 58, 2, Access.READ_ONLY)
PRESENT_LOAD = Register("Present_Load", 60, 2, Access.READ_ONLY)
PRESENT_VOLTAGE = Register("Present_Voltage", 62, 1, Access.READ_ONLY)
PRESENT_TEMPERATURE = Register("Present_Temperature", 63, 1, Access.READ_ONLY)
MOVING = Register("Moving", 66, 1, Access.READ_ONLY)
MAX_ACCELERATION = Register("Maximum_Acceleration", 85, 1)

REGISTERS = (
    FIRMWARE_MAJOR,
    FIRMWARE_MINOR,
    MODEL_NUMBER,
    ID,
    BAUD_RATE,
    RETURN_DELAY,
    MIN_POSITION_LIMIT,
    MAX_POSITION_LIMIT,
    P_COEFFICIENT,
    D_COEFFICIENT,
    I_COEFFICIENT,
    HOMING_OFFSET,
    OPERATING_MODE,
    TORQUE_ENABLE,
    ACCELERATION,
    GOAL_POSITION,
    GOAL_TIME,
    GOAL_VELOCITY,
    TORQUE_LIMIT,
    LOCK,
    PRESENT_POSITION,
    PRESENT_VELOCITY,
    PRESENT_LOAD,
    PRESENT_VOLTAGE,
    PRESENT_TEMPERATURE,
    MOVING,
    MAX_ACCELERATION,
)

# What LeRobot's calibration writes and later reads back to decide whether it must recalibrate.
PERSISTED = (HOMING_OFFSET, MIN_POSITION_LIMIT, MAX_POSITION_LIMIT)
PERSISTED_BY_NAME = {register.name: register for register in PERSISTED}

FIRMWARE_MAJOR_VALUE = 3
FIRMWARE_MINOR_VALUE = 10
STS3215_MODEL = 777
BAUD_1M_CODE = 0
NOMINAL_DECIVOLTS = 74
DEFAULT_P = 32
DEFAULT_D = 32
DEFAULT_TORQUE_LIMIT = 1000
EEPROM_LOCKED = 1


def factory_defaults(servo_id: int) -> dict[Register, int]:
    """What a fresh STS3215 with ``servo_id`` reports before anyone writes to it."""
    return {
        FIRMWARE_MAJOR: FIRMWARE_MAJOR_VALUE,
        FIRMWARE_MINOR: FIRMWARE_MINOR_VALUE,
        MODEL_NUMBER: STS3215_MODEL,
        ID: servo_id,
        BAUD_RATE: BAUD_1M_CODE,
        MIN_POSITION_LIMIT: 0,
        MAX_POSITION_LIMIT: MAX_TICK,
        P_COEFFICIENT: DEFAULT_P,
        D_COEFFICIENT: DEFAULT_D,
        TORQUE_ENABLE: 1,
        TORQUE_LIMIT: DEFAULT_TORQUE_LIMIT,
        LOCK: EEPROM_LOCKED,
        PRESENT_VOLTAGE: NOMINAL_DECIVOLTS,
    }


def touched(address: int, length: int) -> list[Register]:
    """Every known register that the byte range starting at ``address`` overlaps."""
    return [register for register in REGISTERS if register.overlaps(address, length)]


def encode_value(register: Register, value: int) -> bytes:
    """Little-endian bytes of ``value`` sized for ``register``."""
    if register.size == 1:
        if not 0 <= value <= U8_MAX:
            raise ProtocolError(f"{register.name} value {value} does not fit in one byte")
        return bytes((value,))
    return u16_le(value)


def overlay(data: bytearray, start: int, values: dict[Register, int]) -> None:
    """Write live register values into ``data`` (which holds bytes from ``start`` on)."""
    for register, value in values.items():
        for index, byte in enumerate(encode_value(register, value)):
            position = register.address + index - start
            if 0 <= position < len(data):
                data[position] = byte


class RegisterFile:
    """Shadow control table of one emulated servo. It never touches the driver."""

    def __init__(self, servo_id: int) -> None:
        self._mem = bytearray(TABLE_SIZE)
        for register, value in factory_defaults(servo_id).items():
            self.set(register, value)

    def get(self, register: Register) -> int:
        data = self.read(register.address, register.size)
        return data[0] if register.size == 1 else read_u16_le(data)

    def set(self, register: Register, value: int) -> None:
        self.write(register.address, encode_value(register, value))

    def read(self, address: int, length: int) -> bytes:
        end = checked_end(address, length)
        return bytes(self._mem[address:end])

    def write(self, address: int, data: bytes) -> None:
        end = checked_end(address, len(data))
        self._mem[address:end] = data


def checked_end(address: int, length: int) -> int:
    """End of a byte range inside the table; raises ProtocolError when it falls outside."""
    end = address + length
    if length < 1 or address < 0 or end > TABLE_SIZE:
        raise ProtocolError(f"bytes {address}..{end - 1} are outside the {TABLE_SIZE}-byte table")
    return end


def decode_homing_offset(raw: int) -> int:
    """Homing_Offset register value to signed ticks."""
    return decode_sign_magnitude(raw, HOMING_SIGN_BIT)


def encode_homing_offset(ticks: int) -> int:
    """Signed ticks to the Homing_Offset register value."""
    return encode_sign_magnitude(ticks, HOMING_SIGN_BIT)


def to_servo_frame(driver_ticks: int, offset: int) -> int:
    """What the emulated servo reports: driver position minus the homing offset, mod 4096."""
    return (driver_ticks - offset) % TICKS_PER_TURN


def to_driver_frame(servo_ticks: int, offset: int) -> int:
    """What the driver is asked for: client goal plus the homing offset, mod 4096."""
    return (servo_ticks + offset) % TICKS_PER_TURN


def encode_velocity(ticks_per_s: int) -> int:
    """Present_Velocity register value: sign-magnitude, saturated to 15 bits."""
    magnitude = min(abs(ticks_per_s), MAX_SPEED_MAGNITUDE)
    signed = -magnitude if ticks_per_s < 0 else magnitude
    return encode_sign_magnitude(signed, SPEED_SIGN_BIT)


def encode_load(percent: int) -> int:
    """Present_Load register value from the driver's load percent (magnitude only)."""
    return max(0, min(percent * LOAD_SCALE, MAX_LOAD_RAW))


def names(registers: Iterable[Register]) -> str:
    """Comma-separated register names for log lines."""
    return ", ".join(register.name for register in registers)
