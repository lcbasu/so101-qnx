"""Saved shadow calibration, so LeRobot finds its calibration after a bridge restart.

A real STS3215 keeps Homing_Offset and its position limits in EEPROM. The bridge keeps
them in memory, so without this file LeRobot would ask to recalibrate every time the bridge
restarts. The file is small JSON, written atomically.
"""

from __future__ import annotations

import json
import os

from .feetech import U16_MAX
from .registers import PERSISTED_BY_NAME


class CalibrationError(Exception):
    """The calibration file exists but cannot be used."""


def load_calibration(path: str) -> dict[int, dict[str, int]]:
    """Read the saved calibration; a missing file means none has been saved yet."""
    try:
        with open(path, encoding="utf-8") as handle:
            raw = json.load(handle)
    except FileNotFoundError:
        return {}
    except (OSError, ValueError) as err:
        raise CalibrationError(f"{path}: {err}; fix or delete the file and restart") from err
    return _validated(raw, path)


def save_calibration(path: str, calibration: dict[int, dict[str, int]]) -> None:
    """Write the calibration atomically (temp file, fsync, rename)."""
    temp = f"{path}.tmp"
    data = {str(servo_id): values for servo_id, values in sorted(calibration.items())}
    with open(temp, "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2, sort_keys=True)
        handle.write("\n")
        handle.flush()
        os.fsync(handle.fileno())
    os.replace(temp, path)


def _validated(raw: object, path: str) -> dict[int, dict[str, int]]:
    if not isinstance(raw, dict):
        raise CalibrationError(f"{path}: expected an object of servo ids")
    calibration: dict[int, dict[str, int]] = {}
    for key, values in raw.items():
        if not str(key).isdigit() or not isinstance(values, dict):
            raise CalibrationError(f"{path}: entry {key!r} is not '<servo id>': {{...}}")
        checked: dict[str, int] = {}
        for name, value in values.items():
            if name not in PERSISTED_BY_NAME:
                raise CalibrationError(f"{path}: servo {key} has unknown register {name!r}")
            if not isinstance(value, int) or not 0 <= value <= U16_MAX:
                raise CalibrationError(f"{path}: servo {key} {name} = {value!r} is not 0..65535")
            checked[name] = value
        calibration[int(key)] = checked
    return calibration
