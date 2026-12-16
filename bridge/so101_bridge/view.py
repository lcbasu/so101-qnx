"""The console's JSON: every word and number the page shows, decided here in one place.

The page only lays this out. Every number comes from /dev/so101 (through the monitor) or
from the bridge's own measurements; anything unknown is None and the page shows a dash.
Copy follows the mocks (screens 16, 17, 18, 20, 21, 24); where the bridge cannot know a
fact the mock states (the signal that killed the driver, SLM's own progress), the copy
says only what the bridge saw.
"""

from __future__ import annotations

import platform
import re
import socket
import time
from collections.abc import Callable
from dataclasses import dataclass
from typing import Any

from .contract import JOINT_BY_ID, JOINTS, Event, Status, Timing, format_angle, ticks_to_degrees
from .monitor import ELBOW_WINDOW_MS, PERIOD_WINDOW_MS, Monitor
from .poller import FAST_PERIOD_MS
from .screen import Kind, Screen

EVENT_ROWS = 3
PERIOD_LINE_US = 40.0
MS_PER_S = 1000.0
US_PER_MS = 1000.0
US_PER_S = 1_000_000.0
SECONDS_PER_HOUR = 3600
SECONDS_PER_MINUTE = 60
TITLE = "so101 console"
HOLDING = "Other joints are holding; new goals are paused."
RIGHTS_LABEL = {"goals": "goals only", "all": "all", "read": "read only"}
_EVENT_TONES = {"start": "ok", "exit": "warn", "bus": "bad", "refused": "bad"}
_JUMP = re.compile(r"max delta (\d+) ticks")
_ATTACHED = re.compile(r"attached in (\d+) ms")
_RESUME_SEQ = re.compile(r"\bseq (\d+)")

StructTime = Callable[[float], time.struct_time]


@dataclass(frozen=True)
class ConsoleInfo:
    """Facts about the machine and mode the console reports in its header."""

    hostname: str
    platform_label: str
    simulated: bool

    @classmethod
    def detect(cls, simulated: bool, board: str | None) -> ConsoleInfo:
        uname = platform.uname()
        label = f"{uname.system} {uname.release} · {board or uname.machine}"
        return cls(hostname=socket.gethostname(), platform_label=label, simulated=simulated)


def clock_text(epoch_ms: int, to_struct: StructTime = time.localtime) -> str:
    """Wall-clock time to the millisecond, e.g. 20:42:18.408."""
    whole = time.strftime("%H:%M:%S", to_struct(epoch_ms // 1000))
    return f"{whole}.{epoch_ms % 1000:03d}"


def uptime_text(up_ms: int) -> str:
    """Driver uptime as HH:MM:SS."""
    seconds = up_ms // 1000
    hours, rest = divmod(seconds, SECONDS_PER_HOUR)
    minutes, secs = divmod(rest, SECONDS_PER_MINUTE)
    return f"{hours:02d}:{minutes:02d}:{secs:02d}"


def build_view(
    monitor: Monitor,
    info: ConsoleInfo,
    mono_ms: float,
    to_struct: StructTime = time.localtime,
) -> dict[str, Any]:
    """Everything the page renders for one frame."""
    screen = monitor.screen
    status = monitor.status
    return {
        "screen": screen.kind.value,
        "title": _title(screen),
        "tag": _tag(screen, status),
        "meta": _meta(screen, status, info),
        "banner": _banner(monitor, mono_ms, to_struct),
        "steps": _steps(status, info) if screen.kind is Kind.CONNECTING else None,
        "pose": _pose(monitor),
        "clients": _clients(monitor),
        "joints": _joints(monitor),
        "elbow": _elbow(monitor, mono_ms),
        "timing": _timing(monitor.timing, info),
        "period": _period(monitor, mono_ms),
        "events": _events(monitor, to_struct),
    }


def _servo_list(ids: tuple[int, ...]) -> str:
    noun = "Servo" if len(ids) == 1 else "Servos"
    return f"{noun} {', '.join(str(servo_id) for servo_id in ids)}"


_TITLE_SUFFIX = {
    Kind.CONNECTING: "",
    Kind.LIVE: " · live",
    Kind.RESTARTING: " · restarting",
    Kind.RECOVERED: " · recovered",
    Kind.RESTING: " · resting",
}


def _title(screen: Screen) -> str:
    if screen.kind is Kind.SERVO_ERROR:
        return f"{TITLE} · {_servo_list(screen.fault).lower()}"
    return TITLE + _TITLE_SUFFIX[screen.kind]


def _tag(screen: Screen, status: Status | None) -> dict[str, str]:
    if screen.kind is Kind.CONNECTING:
        return {"tone": "neutral", "text": "Connecting"}
    if screen.kind is Kind.RESTARTING:
        return {"tone": "warn", "text": "Driver restarting"}
    if screen.kind is Kind.SERVO_ERROR:
        return {"tone": "bad", "text": f"{_servo_list(screen.fault)} not answering"}
    if screen.kind is Kind.RESTING:
        return {"tone": "warn", "text": "No client · resting"}
    rate = f" · {status.rate_hz} Hz" if status is not None else ""
    return {"tone": "ok", "text": f"Live{rate}"}


def _meta(screen: Screen, status: Status | None, info: ConsoleInfo) -> dict[str, Any]:
    meta: dict[str, Any] = {
        "host": info.hostname,
        "platform": info.platform_label,
        "pid": None,
        "up": None,
        "simulated": info.simulated,
    }
    if status is None or screen.kind is Kind.CONNECTING:
        return meta
    meta["up"] = uptime_text(status.up_ms)
    if screen.kind is not Kind.RESTARTING:
        meta["pid"] = str(status.pid)
    return meta


def _banner(monitor: Monitor, mono_ms: float, to_struct: StructTime) -> dict[str, str] | None:
    screen = monitor.screen
    if screen.kind is Kind.SERVO_ERROR:
        return _servo_banner(screen.fault)
    if screen.kind is Kind.RESTARTING:
        return _restart_banner(screen, mono_ms, to_struct)
    if screen.kind is Kind.RECOVERED:
        return _recovered_banner(screen, monitor.events)
    if screen.kind is Kind.RESTING:
        return _resting_banner(monitor, to_struct)
    return None


def _servo_banner(fault: tuple[int, ...]) -> dict[str, str]:
    names = [_servo_name(servo_id) for servo_id in fault]
    subject = names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1]
    first = min(fault)
    before = "the bus board" if first == 1 else f"servo {first - 1}"
    pronoun = "it answers" if len(fault) == 1 else "they answer"
    return {
        "tone": "bad",
        "icon": "x",
        "title": f"{subject} stopped answering. {HOLDING}",
        "body": (
            f"Check the 3-pin cable between {before} and servo {first}. "
            f"The driver retries every 100 ms and resumes on its own when {pronoun}."
        ),
    }


def _servo_name(servo_id: int) -> str:
    joint = JOINT_BY_ID.get(servo_id)
    return f"servo {servo_id}" if joint is None else f"{joint.name} (id {servo_id})"


def _restart_banner(screen: Screen, mono_ms: float, to_struct: StructTime) -> dict[str, str]:
    vanished_ms = mono_ms if screen.vanished_ms is None else screen.vanished_ms
    elapsed_s = max(0.0, mono_ms - vanished_ms) / MS_PER_S
    epoch_ms = screen.vanished_epoch_ms
    at = "" if epoch_ms is None else f" at {clock_text(epoch_ms, to_struct)}"
    return {
        "tone": "warn",
        "icon": "restart",
        "title": f"devs-scsbus stopped{at}. The arm is holding its last goal.",
        "body": (
            "Servos keep torque on and hold position on their own. "
            f"Waiting for SLM to start a new driver · {elapsed_s:.2f} s so far."
        ),
    }


def _recovered_banner(screen: Screen, events: tuple[Event, ...]) -> dict[str, str]:
    start = _latest_start(events)
    attached = None if start is None else _ATTACHED.search(start.text)
    if screen.gap_ms is None and attached is not None:
        # The console missed the gap (e.g. its poller stalled); the driver's own start event knows.
        back = f"Driver back in {attached.group(1)} ms."
    elif screen.gap_ms is None:
        back = f"Driver back (it restarted within one {FAST_PERIOD_MS:g} ms sample)."
    else:
        back = f"Driver back in {screen.gap_ms} ms."
    jump = None if start is None else _JUMP.search(start.text)
    jump_text = "unknown (no start event yet)" if jump is None else f"{jump.group(1)} ticks"
    return {
        "tone": "ok",
        "icon": "check",
        "title": f"{back} Largest joint jump: {jump_text}.",
        "body": _resume_text(start),
    }


def _resume_text(start: Event | None) -> str:
    if start is None or "goal := present" not in start.text:
        return "The driver's start event does not say it held the arm; check /dev/so101/events."
    seq = _RESUME_SEQ.search(start.text)
    where = "" if seq is None else f" (seq {seq.group(1)})"
    return (
        "New driver read every servo before writing anything, then resumed from where "
        f"it was held{where}."
    )


def _latest_start(events: tuple[Event, ...]) -> Event | None:
    starts = [event for event in events if event.kind == "start"]
    return max(starts, key=lambda event: event.seq) if starts else None


def _resting_banner(monitor: Monitor, to_struct: StructTime) -> dict[str, str]:
    left = monitor.last_disconnect
    if left is None:
        who = "The last client disconnected."
    else:
        who = f"LeRobot disconnected at {clock_text(left.epoch_ms, to_struct)}."
    status = monitor.status
    if status is not None and status.mode == "rest":
        then = "The arm is at the rest pose."
    else:
        then = "Easing to the rest pose over 1.5 s, then torque off."
    return {
        "tone": "warn",
        "icon": "laptop",
        "title": f"{who} {then}",
        "body": (
            "The driver saw the client's connection close (disconnect pulse) and took over. "
            "No one has to be fast enough to hit a stop button."
        ),
    }


def _steps(status: Status | None, info: ConsoleInfo) -> list[dict[str, Any]]:
    if status is None:
        waiting = " · devs-scsbus has not attached it yet"
    else:
        scanning = min(status.answering + 1, status.total)
        waiting = f" · devs-scsbus is scanning the bus (id {scanning} of {status.total})"
    return [
        {"state": "done", "parts": [{"text": "Reached "}, {"host": True}]},
        {"state": "done", "parts": [{"text": f"{info.platform_label} · scsbus-bridge running"}]},
        {
            "state": "active",
            "parts": [
                {"text": "Waiting for "},
                {"text": "/dev/so101", "mono": True},
                {"text": waiting},
            ],
        },
        {"state": "todo", "parts": [{"text": "Live joint stream"}]},
    ]


def _pose(monitor: Monitor) -> dict[str, Any]:
    positions = monitor.positions
    degrees = {name: round(ticks_to_degrees(ticks), 1) for name, ticks in positions.items()}
    return {"known": len(degrees) == len(JOINTS), "degrees": degrees}


def _clients(monitor: Monitor) -> list[dict[str, str]]:
    rows = []
    seen: set[tuple[int, str]] = set()
    for client in monitor.clients:
        key = (client.pid, client.rights)
        if key in seen:
            continue
        seen.add(key)
        rows.append(
            {
                "name": client.name,
                "detail": _client_detail(monitor, client.pid, client.rights),
                "rights": RIGHTS_LABEL[client.rights],
            },
        )
    return rows


def _client_detail(monitor: Monitor, pid: int, rights: str) -> str:
    if pid != monitor.bridge_pid:
        return f"pid {pid}"
    if rights == "read":
        return "this console · reads /dev/so101"
    if monitor.session is None:
        return "no TCP client"
    return f"→ {monitor.session.peer} · LeRobot"


def _joints(monitor: Monitor) -> list[dict[str, Any]]:
    fault = monitor.status.fault if monitor.status is not None else ()
    rows = []
    for joint in JOINTS:
        reading = monitor.joints.get(joint.name)
        present = monitor.positions.get(joint.name)
        if present is None and reading is not None:
            present = reading.position
        rows.append(
            {
                "name": joint.name,
                "id": joint.servo_id,
                "present": present,
                "goal": None if reading is None else reading.goal,
                "min": None if reading is None else reading.limits.minimum,
                "max": None if reading is None else reading.limits.maximum,
                "angle": None if present is None else format_angle(present),
                "load": None if reading is None else f"{reading.load}%",
                "temp": None if reading is None else f"{reading.temp}°C",
                "torque": None if reading is None else ("on" if reading.torque else "off"),
                "stale": joint.servo_id in fault,
            },
        )
    return rows


def _elbow(monitor: Monitor, mono_ms: float) -> dict[str, Any]:
    start_ms = mono_ms - ELBOW_WINDOW_MS
    points = [
        [round((at_ms - start_ms) / MS_PER_S, 3), ticks]
        for at_ms, ticks in monitor.elbow
        if at_ms >= start_ms
    ]
    gaps = []
    for gap in monitor.gaps:
        end_ms = mono_ms if gap.end_ms is None else gap.end_ms
        if end_ms < start_ms:
            continue
        gaps.append(
            {
                "from": round(max(0.0, gap.start_ms - start_ms) / MS_PER_S, 3),
                "to": round((end_ms - start_ms) / MS_PER_S, 3),
                "down_ms": None if gap.end_ms is None else round(gap.end_ms - gap.start_ms),
            },
        )
    jump = None
    if monitor.screen.kind is Kind.RECOVERED:
        start = _latest_start(monitor.events)
        found = None if start is None else _JUMP.search(start.text)
        jump = None if found is None else f"so101-qnx: {found.group(1)} ticks"
    window_s = ELBOW_WINDOW_MS / MS_PER_S
    return {"window_s": window_s, "points": points, "gaps": gaps, "jump": jump}


def _timing(timing: Timing | None, info: ConsoleInfo) -> dict[str, Any] | None:
    if timing is None:
        return None
    seconds = timing.window_cycles * timing.target_us / US_PER_S
    subtitle = f"last {seconds:g} s · {timing.window_cycles:,} cycles"
    if info.simulated:
        subtitle += " · simulated"
    return {
        "subtitle": subtitle,
        "lo_us": timing.hist_lo_us,
        "bin_us": timing.hist_bin_us,
        "hist": list(timing.hist),
        "kv": [
            ["target", f"{timing.target_us} µs"],
            ["p50", f"{timing.err_p50_us:+.1f}"],
            ["p99", f"{timing.err_p99_us:+.1f}"],
            ["max", f"{timing.err_max_us:+.1f}"],
            ["missed", str(timing.missed)],
        ],
    }


def _period(monitor: Monitor, mono_ms: float) -> dict[str, Any]:
    start_ms = mono_ms - PERIOD_WINDOW_MS
    points = [
        [round((at_ms - start_ms) / MS_PER_S, 2), err_us]
        for at_ms, err_us in monitor.period
        if at_ms >= start_ms
    ]
    timing = monitor.timing
    kv = []
    if timing is not None:
        kv = [
            ["bus round trip p50", f"{timing.rtt_p50_us / US_PER_MS:.2f} ms"],
            ["p99", f"{timing.rtt_p99_us / US_PER_MS:.2f} ms"],
            ["CRC errors", str(timing.crc_err)],
        ]
    window_s = PERIOD_WINDOW_MS / MS_PER_S
    return {"window_s": window_s, "line_us": PERIOD_LINE_US, "points": points, "kv": kv}


def _events(monitor: Monitor, to_struct: StructTime) -> list[dict[str, str]]:
    rows = []
    for event, ours in monitor.recent_events(EVENT_ROWS):
        rows.append(
            {
                "time": clock_text(event.epoch_ms, to_struct),
                "kind": event.kind,
                "tone": _event_tone(event),
                "text": f"scsbus-bridge: {event.text}" if ours else event.text,
            },
        )
    return rows


def _event_tone(event: Event) -> str:
    if event.kind == "client":
        return "warn" if "closed" in event.text else "ok"
    return _EVENT_TONES.get(event.kind, "neutral")
