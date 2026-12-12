"""Where the bridge reads and writes joint state: the driver's /dev/so101 files.

:class:`JointStore` is the contract every store meets. :class:`FsJointStore` implements it
on the real files; :class:`so101_bridge.sim.SimJointStore` implements it in memory. Reads use
``pread`` at offset 0 on a held descriptor, so every read is a fresh snapshot.
"""

from __future__ import annotations

import contextlib
import errno
import os
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from typing import Protocol, TypeVar

from . import contract
from .contract import JOINTS, Client, ContractError, Event, Limits, Status, Timing

T = TypeVar("T")

GONE_ERRNOS = frozenset({errno.ENOENT, errno.ENXIO, errno.EBADF, errno.ENODEV, errno.ESRCH})
REFUSED_ERRNOS = frozenset({errno.EACCES, errno.EPERM})
READ_CHUNK = 16384
MAX_FILE_BYTES = 65536


class StoreError(Exception):
    """A /dev/so101 call failed; ``reason`` is the OS's own words, e.g. Permission denied."""

    def __init__(self, path: str, reason: str) -> None:
        super().__init__(f"{path}: {reason}")
        self.path = path
        self.reason = reason


class DriverGone(StoreError):
    """The driver's files are missing or went stale: devs-scsbus exited or is restarting."""


class WriteRefused(StoreError):
    """The driver refused a write: the bridge's secpol type may not change this."""


def store_error(path: str, err: OSError) -> StoreError:
    """Classify an OSError raised by a /dev/so101 call."""
    reason = os.strerror(err.errno) if err.errno else str(err)
    if err.errno in GONE_ERRNOS:
        return DriverGone(path, reason)
    if err.errno in REFUSED_ERRNOS:
        return WriteRefused(path, reason)
    return StoreError(path, reason)


@dataclass(frozen=True)
class JointReading:
    """Everything one joint's files say at one moment."""

    position: int
    goal: int
    load: int
    temp: int
    torque: bool
    limits: Limits


class GoalWriter(Protocol):
    """Goal files held open for one client session; closing them tells the driver it left."""

    def write(self, joint: str, ticks: int) -> None: ...

    def close(self) -> None: ...


class JointStore(Protocol):
    """The /dev/so101 contract as the bridge uses it. Every call may raise StoreError."""

    root: str

    def path(self, joint: str, leaf: str) -> str: ...

    def read_position(self, joint: str) -> int: ...

    def read_joint(self, joint: str) -> JointReading: ...

    def read_status(self) -> Status: ...

    def read_timing(self) -> Timing: ...

    def read_events(self) -> list[Event]: ...

    def read_clients(self) -> list[Client]: ...

    def write_id(self, joint: str, new_id: int) -> None: ...

    def open_goals(self) -> GoalWriter: ...


class FileOps:
    """The os calls FsJointStore makes; tests substitute a recording subclass."""

    def open(self, path: str, flags: int) -> int:
        return os.open(path, flags)

    def close(self, fd: int) -> None:
        os.close(fd)

    def pread(self, fd: int, size: int, offset: int) -> bytes:
        return os.pread(fd, size, offset)

    def write(self, fd: int, data: bytes) -> int:
        return os.write(fd, data)


def _close_all(ops: FileOps, fds: Iterable[int]) -> None:
    for fd in list(fds):
        with contextlib.suppress(OSError):
            ops.close(fd)


def _write_all(ops: FileOps, fd: int, path: str, data: bytes) -> None:
    try:
        written = ops.write(fd, data)
    except OSError as err:
        raise store_error(path, err) from err
    if written != len(data):
        raise StoreError(path, f"short write ({written} of {len(data)} bytes)")


class FsGoalWriter:
    """Every joint's goal file held open for writing during one client session."""

    def __init__(self, ops: FileOps, fds: dict[str, int], paths: dict[str, str]) -> None:
        self._ops = ops
        self._fds = fds
        self._paths = paths

    @classmethod
    def open(cls, ops: FileOps, paths: dict[str, str]) -> FsGoalWriter:
        fds: dict[str, int] = {}
        for joint, path in paths.items():
            try:
                fds[joint] = ops.open(path, os.O_WRONLY)
            except OSError as err:
                _close_all(ops, fds.values())
                raise store_error(path, err) from err
        return cls(ops, fds, paths)

    def write(self, joint: str, ticks: int) -> None:
        path = self._paths.get(joint, joint)
        fd = self._fds.get(joint)
        if fd is None:
            raise StoreError(path, "goal file is not open")
        _write_all(self._ops, fd, path, f"{ticks}\n".encode())

    def close(self) -> None:
        fds = list(self._fds.values())
        self._fds.clear()
        _close_all(self._ops, fds)


class FsJointStore:
    """The driver's real files under ``root`` (normally /dev/so101)."""

    def __init__(self, root: str, ops: FileOps | None = None) -> None:
        self.root = root.rstrip("/") or "/"
        self._ops = ops or FileOps()
        self._fds: dict[str, int] = {}

    def path(self, joint: str, leaf: str) -> str:
        return contract.joint_file(self.root, joint, leaf)

    def read_position(self, joint: str) -> int:
        return self._joint_value(joint, contract.POSITION, contract.parse_ticks)

    def read_joint(self, joint: str) -> JointReading:
        return JointReading(
            position=self.read_position(joint),
            goal=self._joint_value(joint, contract.GOAL, contract.parse_ticks),
            load=self._joint_value(joint, contract.LOAD, contract.parse_load),
            temp=self._joint_value(joint, contract.TEMP, contract.parse_temp),
            torque=self._joint_value(joint, contract.TORQUE, contract.parse_torque),
            limits=self._joint_value(joint, contract.LIMITS, contract.parse_limits),
        )

    def read_status(self) -> Status:
        return self._root_value(contract.STATUS, contract.parse_status)

    def read_timing(self) -> Timing:
        return self._root_value(contract.TIMING, contract.parse_timing)

    def read_events(self) -> list[Event]:
        return self._root_value(contract.EVENTS, contract.parse_events)

    def read_clients(self) -> list[Client]:
        return self._root_value(contract.CLIENTS, contract.parse_clients)

    def write_id(self, joint: str, new_id: int) -> None:
        path = self.path(joint, contract.ID)
        try:
            fd = self._ops.open(path, os.O_WRONLY)
        except OSError as err:
            raise store_error(path, err) from err
        try:
            _write_all(self._ops, fd, path, f"{new_id}\n".encode())
        finally:
            _close_all(self._ops, (fd,))

    def open_goals(self) -> FsGoalWriter:
        paths = {joint.name: self.path(joint.name, contract.GOAL) for joint in JOINTS}
        return FsGoalWriter.open(self._ops, paths)

    def close(self) -> None:
        """Drop the cached read descriptors."""
        fds = list(self._fds.values())
        self._fds.clear()
        _close_all(self._ops, fds)

    def _joint_value(self, joint: str, leaf: str, parse: Callable[[str, str], T]) -> T:
        path = self.path(joint, leaf)
        return parse(self._read(path), path)

    def _root_value(self, name: str, parse: Callable[[str, str], T]) -> T:
        path = f"{self.root}/{name}"
        return parse(self._read(path), path)

    def _read(self, path: str) -> str:
        try:
            data = self._pread_all(self._fd(path))
        except OSError as err:
            self.close()
            raise store_error(path, err) from err
        try:
            return data.decode("utf-8")
        except UnicodeDecodeError as err:
            text = data.decode("utf-8", "replace")
            raise ContractError(path, "not UTF-8 text", text) from err

    def _fd(self, path: str) -> int:
        fd = self._fds.get(path)
        if fd is None:
            fd = self._ops.open(path, os.O_RDONLY)
            self._fds[path] = fd
        return fd

    def _pread_all(self, fd: int) -> bytes:
        data = b""
        while True:
            chunk = self._ops.pread(fd, READ_CHUNK, len(data))
            data += chunk
            if len(chunk) < READ_CHUNK:
                return data
            if len(data) > MAX_FILE_BYTES:
                raise OSError(errno.EFBIG, os.strerror(errno.EFBIG))
