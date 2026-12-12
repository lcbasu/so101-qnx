"""Shared test doubles: a /dev/so101 tree of plain files and a recording FileOps."""

from __future__ import annotations

import os
from pathlib import Path

from so101_bridge.contract import JOINTS
from so101_bridge.store import FileOps

STATUS_LINE = (
    "joints 6/6 cycle 2000us missed 0 crc_err 0 timeouts 0 clients 1 seq 18190 "
    "mode live pid 319510 up_ms 872000 fault none\n"
)
TIMING_TEXT = (
    "window_cycles 5000\ntarget_us 2000\nmissed 0\nerr_p50_us 0.4\nerr_p99_us 17.8\n"
    "err_max_us 41.2\nrtt_p50_us 1312\nrtt_p99_us 1388\ncrc_err 0\nhist_lo_us -40\n"
    "hist_bin_us 4\nhist 0 0 0 0 0 5 13 30 55 82 100 100 82 55 30 13 5 0 0 4\n"
)
EVENTS_TEXT = "917 1765917738600 client scsbus-bridge opened 6 joints for 192.168.1.23\n"
CLIENTS_TEXT = "402003 goals scsbus-bridge\n"


def make_tree(root: Path, position: int = 2214) -> Path:
    """Write a complete /dev/so101 tree of plain files under ``root``."""
    for joint in JOINTS:
        folder = root / joint.name
        folder.mkdir(parents=True, exist_ok=True)
        (folder / "position").write_text(f"{position}\n")
        (folder / "goal").write_text(f"{position}\n")
        (folder / "load").write_text("12\n")
        (folder / "temp").write_text("38\n")
        (folder / "torque").write_text("on\n")
        (folder / "limits").write_text("min 1024 max 3010 speed 1800/s accel 40\n")
        (folder / "id").write_text(f"{joint.servo_id}\n")
    (root / "status").write_text(STATUS_LINE)
    (root / "timing").write_text(TIMING_TEXT)
    (root / "events").write_text(EVENTS_TEXT)
    (root / "clients").write_text(CLIENTS_TEXT)
    return root


class RecordingOps(FileOps):
    """Real file calls, recorded, with errno injection per path suffix."""

    def __init__(self) -> None:
        self.opened: dict[int, tuple[str, int]] = {}
        self.closed: list[str] = []
        self.writes: list[tuple[str, bytes]] = []
        self.fail_open: dict[str, int] = {}
        self.fail_write: dict[str, int] = {}

    def open(self, path: str, flags: int) -> int:
        for suffix, code in self.fail_open.items():
            if path.endswith(suffix):
                raise OSError(code, os.strerror(code), path)
        fd = super().open(path, flags)
        self.opened[fd] = (path, flags)
        return fd

    def close(self, fd: int) -> None:
        path, _ = self.opened.pop(fd)
        self.closed.append(path)
        super().close(fd)

    def write(self, fd: int, data: bytes) -> int:
        path, _ = self.opened[fd]
        for suffix, code in self.fail_write.items():
            if path.endswith(suffix):
                raise OSError(code, os.strerror(code), path)
        self.writes.append((path, data))
        return super().write(fd, data)

    def open_for_writing(self) -> list[str]:
        """Paths currently held open write-only."""
        return sorted(path for path, flags in self.opened.values() if flags & os.O_WRONLY)
