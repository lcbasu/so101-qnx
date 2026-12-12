"""The /dev/so101 file contract shared with devs-scsbus, and strict parsers for it.

Every file is text, one value or record per line, newline-terminated. The parsers reject
anything else loudly (ContractError names the file and quotes the text) and ignore unknown
keys where the contract says to, so a newer driver can add fields without breaking us.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

TICKS_PER_TURN = 4096
MIN_TICK = 0
MAX_TICK = TICKS_PER_TURN - 1
CENTER_TICK = 2048
DEGREES_PER_TURN = 360.0
MAX_LOAD_PERCENT = 100
MIN_TEMP_C = -40
MAX_TEMP_C = 150
MIN_SERVO_ID = 1
MAX_SERVO_ID = 253
US_PER_S = 1_000_000
HIST_BINS = 20
MAX_QUOTE = 80

MODES = frozenset({"starting", "live", "paused", "resting", "rest"})
RESTING_MODES = frozenset({"resting", "rest"})
EVENT_KINDS = frozenset({"start", "exit", "client", "limit", "bus", "rest", "state"})
RIGHTS = frozenset({"goals", "all", "read"})
NO_FAULT = "none"
_MODE_LIST = ", ".join(sorted(MODES))
_KIND_LIST = ", ".join(sorted(EVENT_KINDS))
_RIGHTS_LIST = ", ".join(sorted(RIGHTS))

POSITION = "position"
GOAL = "goal"
LOAD = "load"
TEMP = "temp"
LIMITS = "limits"
TORQUE = "torque"
ID = "id"
STATUS = "status"
TIMING = "timing"
EVENTS = "events"
CLIENTS = "clients"

STATUS_KEYS = (
    "joints",
    "cycle",
    "missed",
    "crc_err",
    "timeouts",
    "clients",
    "seq",
    "mode",
    "pid",
    "up_ms",
    "fault",
)
TIMING_KEYS = (
    "window_cycles",
    "target_us",
    "missed",
    "err_p50_us",
    "err_p99_us",
    "err_max_us",
    "rtt_p50_us",
    "rtt_p99_us",
    "crc_err",
    "hist_lo_us",
    "hist_bin_us",
    "hist",
)

_INTEGER = re.compile(r"-?[0-9]+")
_NUMBER = re.compile(r"-?[0-9]+(?:\.[0-9]+)?")


@dataclass(frozen=True)
class Joint:
    """One SO-101 joint: its LeRobot name and its servo id on the bus."""

    name: str
    servo_id: int


JOINTS = (
    Joint("shoulder_pan", 1),
    Joint("shoulder_lift", 2),
    Joint("elbow_flex", 3),
    Joint("wrist_flex", 4),
    Joint("wrist_roll", 5),
    Joint("gripper", 6),
)
JOINT_BY_NAME = {joint.name: joint for joint in JOINTS}
JOINT_BY_ID = {joint.servo_id: joint for joint in JOINTS}


@dataclass(frozen=True)
class Limits:
    """``<joint>/limits``: position range, speed (ticks/s) and acceleration (driver units)."""

    minimum: int
    maximum: int
    speed: int
    accel: int


@dataclass(frozen=True)
class Status:
    """``/dev/so101/status``."""

    answering: int
    total: int
    cycle_us: int
    missed: int
    crc_err: int
    timeouts: int
    clients: int
    seq: int
    mode: str
    pid: int
    up_ms: int
    fault: tuple[int, ...]

    @property
    def rate_hz(self) -> int:
        """Control-loop rate implied by the cycle period."""
        return round(US_PER_S / self.cycle_us)


@dataclass(frozen=True)
class Timing:
    """``/dev/so101/timing``: the driver's own loop statistics over its last window."""

    window_cycles: int
    target_us: int
    missed: int
    err_p50_us: float
    err_p99_us: float
    err_max_us: float
    rtt_p50_us: float
    rtt_p99_us: float
    crc_err: int
    hist_lo_us: int
    hist_bin_us: int
    hist: tuple[int, ...]


@dataclass(frozen=True)
class Event:
    """One ``/dev/so101/events`` record."""

    seq: int
    epoch_ms: int
    kind: str
    text: str


@dataclass(frozen=True)
class Client:
    """One ``/dev/so101/clients`` record."""

    pid: int
    rights: str
    name: str


class ContractError(ValueError):
    """A /dev/so101 file whose text does not follow the contract."""

    def __init__(self, path: str, problem: str, text: str) -> None:
        shown = text if len(text) <= MAX_QUOTE else text[:MAX_QUOTE] + "..."
        super().__init__(f"{path}: {problem}; got {shown!r}")
        self.path = path
        self.problem = problem


class _Fields:
    """Error-reporting field helpers bound to one file's path and text."""

    def __init__(self, path: str, text: str) -> None:
        self.path = path
        self.text = text

    def fail(self, problem: str) -> ContractError:
        return ContractError(self.path, problem, self.text)

    def lines(self) -> list[str]:
        """Newline-terminated records; empty text means no records."""
        if not self.text:
            return []
        if not self.text.endswith("\n"):
            raise self.fail("last line is not newline-terminated")
        lines = self.text[:-1].split("\n")
        if any(not line.strip() for line in lines):
            raise self.fail("blank line")
        return lines

    def one_line(self) -> str:
        lines = self.lines()
        if len(lines) != 1:
            raise self.fail(f"expected exactly one line, found {len(lines)}")
        return lines[0]

    def integer(self, token: str, what: str) -> int:
        if _INTEGER.fullmatch(token) is None:
            raise self.fail(f"{what} {token!r} is not an integer")
        return int(token)

    def number(self, token: str, what: str) -> float:
        if _NUMBER.fullmatch(token) is None:
            raise self.fail(f"{what} {token!r} is not a number")
        return float(token)

    def bounded(self, value: int, what: str, low: int, high: int) -> int:
        if not low <= value <= high:
            raise self.fail(f"{what} {value} is outside {low}..{high}")
        return value

    def pairs(self, tokens: list[str]) -> dict[str, str]:
        if len(tokens) % 2:
            raise self.fail("expected key value pairs")
        pairs: dict[str, str] = {}
        for index in range(0, len(tokens), 2):
            key = tokens[index]
            if key in pairs:
                raise self.fail(f"key {key!r} appears twice")
            pairs[key] = tokens[index + 1]
        return pairs

    def require(self, values: dict[str, str], keys: tuple[str, ...]) -> None:
        missing = [key for key in keys if key not in values]
        if missing:
            raise self.fail(f"missing {', '.join(missing)}")


def joint_file(root: str, joint: str, leaf: str) -> str:
    """Path of one joint's file, e.g. /dev/so101/elbow_flex/goal."""
    return f"{root}/{joint}/{leaf}"


def ticks_to_degrees(ticks: int) -> float:
    """Joint angle from the centre tick: (ticks - 2048) * 360 / 4096."""
    return (ticks - CENTER_TICK) * DEGREES_PER_TURN / TICKS_PER_TURN


def format_angle(ticks: int) -> str:
    """Signed angle to 0.1 degree, e.g. ``+14.6°``."""
    return f"{ticks_to_degrees(ticks):+.1f}°"


def parse_ticks(text: str, path: str) -> int:
    """``position`` or ``goal``: one tick count, 0..4095."""
    fields = _Fields(path, text)
    value = fields.integer(fields.one_line(), "ticks")
    return fields.bounded(value, "ticks", MIN_TICK, MAX_TICK)


def parse_load(text: str, path: str) -> int:
    """``load``: percent of maximum torque, 0..100."""
    fields = _Fields(path, text)
    value = fields.integer(fields.one_line(), "load")
    return fields.bounded(value, "load", 0, MAX_LOAD_PERCENT)


def parse_temp(text: str, path: str) -> int:
    """``temp``: degrees Celsius."""
    fields = _Fields(path, text)
    value = fields.integer(fields.one_line(), "temperature")
    return fields.bounded(value, "temperature", MIN_TEMP_C, MAX_TEMP_C)


def parse_torque(text: str, path: str) -> bool:
    """``torque``: ``on`` or ``off``."""
    fields = _Fields(path, text)
    word = fields.one_line()
    if word not in ("on", "off"):
        raise fields.fail("torque must be 'on' or 'off'")
    return word == "on"


def parse_servo_id(text: str, path: str) -> int:
    """``id``: the servo's bus id."""
    fields = _Fields(path, text)
    value = fields.integer(fields.one_line(), "id")
    return fields.bounded(value, "id", MIN_SERVO_ID, MAX_SERVO_ID)


def parse_limits(text: str, path: str) -> Limits:
    """``limits``: ``min 1024 max 3010 speed 1800/s accel 40``."""
    fields = _Fields(path, text)
    tokens = fields.one_line().split()
    if len(tokens) != 8 or tokens[0::2] != ["min", "max", "speed", "accel"]:
        raise fields.fail("expected 'min <t> max <t> speed <n>/s accel <n>'")
    speed = tokens[5]
    if not speed.endswith("/s"):
        raise fields.fail("speed must end in /s")
    minimum = fields.bounded(fields.integer(tokens[1], "min"), "min", MIN_TICK, MAX_TICK)
    maximum = fields.bounded(fields.integer(tokens[3], "max"), "max", minimum, MAX_TICK)
    return Limits(
        minimum=minimum,
        maximum=maximum,
        speed=fields.bounded(fields.integer(speed[:-2], "speed"), "speed", 1, US_PER_S),
        accel=fields.bounded(fields.integer(tokens[7], "accel"), "accel", 0, US_PER_S),
    )


def parse_status(text: str, path: str) -> Status:
    """``status``: one line of key value pairs; unknown keys are ignored."""
    fields = _Fields(path, text)
    values = fields.pairs(fields.one_line().split())
    fields.require(values, STATUS_KEYS)
    answering, total = _joint_count(values["joints"], fields)
    cycle = values["cycle"]
    if not cycle.endswith("us"):
        raise fields.fail("cycle must end in us")
    mode = values["mode"]
    if mode not in MODES:
        raise fields.fail(f"mode {mode!r} is not one of {_MODE_LIST}")
    return Status(
        answering=answering,
        total=total,
        cycle_us=fields.bounded(fields.integer(cycle[:-2], "cycle"), "cycle", 1, US_PER_S),
        missed=_count(values, "missed", fields),
        crc_err=_count(values, "crc_err", fields),
        timeouts=_count(values, "timeouts", fields),
        clients=_count(values, "clients", fields),
        seq=_count(values, "seq", fields),
        mode=mode,
        pid=_count(values, "pid", fields),
        up_ms=_count(values, "up_ms", fields),
        fault=_fault_ids(values["fault"], fields),
    )


def _count(values: dict[str, str], key: str, fields: _Fields) -> int:
    value = fields.integer(values[key], key)
    if value < 0:
        raise fields.fail(f"{key} {value} is negative")
    return value


def _joint_count(token: str, fields: _Fields) -> tuple[int, int]:
    answering, slash, total = token.partition("/")
    if not slash:
        raise fields.fail(f"joints {token!r} is not <answering>/<total>")
    total_count = fields.integer(total, "joints total")
    answering_count = fields.integer(answering, "joints answering")
    return fields.bounded(answering_count, "joints answering", 0, total_count), total_count


def _fault_ids(token: str, fields: _Fields) -> tuple[int, ...]:
    if token == NO_FAULT:
        return ()
    ids = []
    for part in token.split(","):
        servo_id = fields.integer(part, "fault id")
        ids.append(fields.bounded(servo_id, "fault id", MIN_SERVO_ID, MAX_SERVO_ID))
    if len(set(ids)) != len(ids):
        raise fields.fail("fault lists a servo twice")
    return tuple(ids)


def parse_timing(text: str, path: str) -> Timing:
    """``timing``: one ``key value`` per line; unknown keys are ignored."""
    fields = _Fields(path, text)
    values: dict[str, str] = {}
    for line in fields.lines():
        key, _, rest = line.partition(" ")
        if not rest:
            raise fields.fail(f"line {line!r} has no value")
        if key in values:
            raise fields.fail(f"key {key!r} appears twice")
        values[key] = rest
    fields.require(values, TIMING_KEYS)
    hist = tuple(fields.integer(token, "hist count") for token in values["hist"].split())
    if len(hist) != HIST_BINS or min(hist) < 0:
        raise fields.fail(f"hist must be {HIST_BINS} counts of 0 or more")
    bin_us = fields.integer(values["hist_bin_us"], "hist_bin_us")
    return Timing(
        window_cycles=_count(values, "window_cycles", fields),
        target_us=fields.bounded(_count(values, "target_us", fields), "target_us", 1, US_PER_S),
        missed=_count(values, "missed", fields),
        err_p50_us=fields.number(values["err_p50_us"], "err_p50_us"),
        err_p99_us=fields.number(values["err_p99_us"], "err_p99_us"),
        err_max_us=fields.number(values["err_max_us"], "err_max_us"),
        rtt_p50_us=fields.number(values["rtt_p50_us"], "rtt_p50_us"),
        rtt_p99_us=fields.number(values["rtt_p99_us"], "rtt_p99_us"),
        crc_err=_count(values, "crc_err", fields),
        hist_lo_us=fields.integer(values["hist_lo_us"], "hist_lo_us"),
        hist_bin_us=fields.bounded(bin_us, "hist_bin_us", 1, US_PER_S),
        hist=hist,
    )


def parse_events(text: str, path: str) -> list[Event]:
    """``events``: ``<seq> <epoch_ms> <kind> <text>`` per line, oldest first."""
    fields = _Fields(path, text)
    events = []
    for line in fields.lines():
        parts = line.split(" ", 3)
        if len(parts) != 4 or not parts[3]:
            raise fields.fail(f"event {line!r} is not '<seq> <epoch_ms> <kind> <text>'")
        seq, epoch_ms, kind, message = parts
        if kind not in EVENT_KINDS:
            raise fields.fail(f"event kind {kind!r} is not one of {_KIND_LIST}")
        events.append(
            Event(
                seq=fields.integer(seq, "event seq"),
                epoch_ms=fields.integer(epoch_ms, "event epoch_ms"),
                kind=kind,
                text=message,
            ),
        )
    return events


def parse_clients(text: str, path: str) -> list[Client]:
    """``clients``: ``<pid> <rights> <name>`` per open client."""
    fields = _Fields(path, text)
    clients = []
    for line in fields.lines():
        parts = line.split(" ", 2)
        if len(parts) != 3 or not parts[2]:
            raise fields.fail(f"client {line!r} is not '<pid> <rights> <name>'")
        pid, rights, name = parts
        if rights not in RIGHTS:
            raise fields.fail(f"rights {rights!r} is not one of {_RIGHTS_LIST}")
        clients.append(Client(pid=fields.integer(pid, "client pid"), rights=rights, name=name))
    return clients
