"""The console end to end on the simulated arm: samples in, screen JSON out, per mock screen."""

import asyncio
import time

import pytest

from so101_bridge.clock import FakeClock
from so101_bridge.contract import ContractError
from so101_bridge.iorunner import InlineIo
from so101_bridge.monitor import Monitor
from so101_bridge.poller import sample_fast, sample_slow
from so101_bridge.sim import SimJointStore
from so101_bridge.view import ConsoleInfo, build_view, clock_text, uptime_text

BRIDGE_PID = 402003
INFO = ConsoleInfo(hostname="qnx-pi5", platform_label="QNX 8.0.0 · Pi 5", simulated=False)


class Rig:
    def __init__(self):
        self.clock = FakeClock()
        self.sim = SimJointStore(self.clock, bridge_pid=BRIDGE_PID)
        self.lines = []
        self.monitor = Monitor(self.lines.append, BRIDGE_PID)
        self.io = InlineIo()

    def sample(self, slow=True):
        asyncio.run(sample_fast(self.sim, self.monitor, self.io, self.clock))
        if slow:
            asyncio.run(sample_slow(self.sim, self.monitor, self.io, self.clock))

    def run_for(self, ms, step_ms=10):
        for _ in range(int(ms // step_ms)):
            self.clock.advance(step_ms)
            self.sample()

    def view(self):
        return build_view(self.monitor, INFO, self.clock.monotonic_ms(), time.gmtime)

    def at(self, mono_ms):
        """Wall-clock text of an earlier monotonic instant."""
        ago_ms = round(self.clock.monotonic_ms() - mono_ms)
        return clock_text(self.clock.epoch_ms() - ago_ms, time.gmtime)


@pytest.fixture
def rig():
    return Rig()


def test_screen_16_connecting_names_each_start_up_step(rig):
    view = rig.view()
    assert view["screen"] == "connecting"
    assert view["title"] == "so101 console"
    assert view["tag"] == {"tone": "neutral", "text": "Connecting"}
    assert view["meta"]["pid"] is None
    assert view["meta"]["up"] is None
    assert view["banner"] is None
    assert [step["state"] for step in view["steps"]] == ["done", "done", "active", "todo"]
    assert view["steps"][1]["parts"][0]["text"] == "QNX 8.0.0 · Pi 5 · scsbus-bridge running"
    waiting = "".join(part["text"] for part in view["steps"][2]["parts"])
    assert waiting == "Waiting for /dev/so101 · devs-scsbus has not attached it yet"
    assert view["pose"]["known"] is False


def test_screen_17_live_shows_every_number_from_the_driver(rig):
    rig.sample()
    view = rig.view()
    assert view["screen"] == "live"
    assert view["title"] == "so101 console · live"
    assert view["tag"] == {"tone": "ok", "text": "Live · 500 Hz"}
    assert view["meta"]["pid"] == "319510"
    assert view["meta"]["up"] == "00:00:00"
    assert view["banner"] is None
    assert view["steps"] is None
    elbow = view["joints"][2]
    assert elbow == {
        "name": "elbow_flex",
        "id": 3,
        "present": 2214,
        "goal": 2214,
        "min": 1024,
        "max": 3010,
        "angle": "+14.6°",
        "load": "12%",
        "temp": "38°C",
        "torque": "on",
        "stale": False,
    }
    assert [row["angle"] for row in view["joints"]] == [
        "-0.1°",
        "-41.1°",
        "+14.6°",
        "+51.2°",
        "+0.0°",
        "-11.2°",
    ]
    assert view["pose"]["known"] is True
    assert view["timing"]["subtitle"] == "last 10 s · 5,000 cycles"
    assert view["timing"]["kv"][0] == ["target", "2000 µs"]
    assert view["timing"]["kv"][1] == ["p50", "+0.4"]
    assert view["period"]["kv"][0] == ["bus round trip p50", "1.31 ms"]
    assert view["events"][0]["kind"] == "start"


def test_screen_17_clients_name_the_tcp_peer(rig):
    rig.monitor.client_connected("192.168.1.23", rig.clock.epoch_ms())
    rig.sim.open_goals()
    rig.sample()
    assert rig.view()["clients"] == [
        {"name": "scsbus-bridge", "detail": "→ 192.168.1.23 · LeRobot", "rights": "goals only"},
    ]


def test_screen_18_servo_not_answering_spells_out_the_fix(rig):
    rig.sample()
    rig.sim.fail_servo(4)
    rig.run_for(10)
    view = rig.view()
    assert view["screen"] == "servo_error"
    assert view["title"] == "so101 console · servo 4"
    assert view["tag"] == {"tone": "bad", "text": "Servo 4 not answering"}
    assert view["banner"] == {
        "tone": "bad",
        "icon": "x",
        "title": (
            "wrist_flex (id 4) stopped answering. Other joints are holding; new goals are paused."
        ),
        "body": (
            "Check the 3-pin cable between servo 3 and servo 4. The driver retries every "
            "100 ms and resumes on its own when it answers."
        ),
    }
    assert [row["stale"] for row in view["joints"]] == [False, False, False, True, False, False]
    assert rig.monitor.live("wrist_flex").answering is False
    assert view["events"][0]["tone"] == "bad"


def test_screen_18_first_servo_points_at_the_bus_board(rig):
    rig.sample()
    rig.sim.fail_servo(1)
    rig.sim.fail_servo(2)
    rig.run_for(10)
    banner = rig.view()["banner"]
    assert banner["title"].startswith("shoulder_pan (id 1) and shoulder_lift (id 2) stopped")
    assert "between the bus board and servo 1" in banner["body"]
    assert banner["body"].endswith("when they answer.")


def test_screen_20_restarting_counts_seconds_and_blanks_the_pid(rig):
    rig.sample()
    rig.sim.restart_driver(down_ms=290)
    rig.run_for(190)
    view = rig.view()
    assert view["screen"] == "restarting"
    assert view["title"] == "so101 console · restarting"
    assert view["tag"] == {"tone": "warn", "text": "Driver restarting"}
    assert view["meta"]["pid"] is None
    assert view["meta"]["up"] == "00:00:00"
    assert view["banner"] == {
        "tone": "warn",
        "icon": "restart",
        "title": f"devs-scsbus stopped at {rig.at(10)}. The arm is holding its last goal.",
        "body": (
            "Servos keep torque on and hold position on their own. "
            "Waiting for SLM to start a new driver · 0.18 s so far."
        ),
    }
    assert view["joints"][2]["present"] == 2214
    assert rig.monitor.live("elbow_flex").position == 2214
    assert view["elbow"]["gaps"][0]["to"] == 3.0
    assert view["elbow"]["gaps"][0]["down_ms"] is None
    assert rig.lines == ["scsbus-bridge: /dev/so101 vanished; answering from last known values"]


def test_screen_21_recovered_reports_the_gap_the_bridge_measured(rig):
    rig.sample()
    rig.sim.restart_driver(down_ms=290)
    rig.run_for(300)
    view = rig.view()
    assert view["screen"] == "recovered"
    assert view["title"] == "so101 console · recovered"
    assert view["tag"] == {"tone": "ok", "text": "Live · 500 Hz"}
    assert view["meta"]["pid"] == "327704"
    assert view["banner"] == {
        "tone": "ok",
        "icon": "check",
        "title": "Driver back in 280 ms. Largest joint jump: 0 ticks.",
        "body": (
            "New driver read every servo before writing anything, then resumed from where "
            "it was held (seq 1)."
        ),
    }
    gap = view["elbow"]["gaps"][0]
    assert gap["down_ms"] == 280
    assert view["elbow"]["jump"] == "so101-qnx: 0 ticks"
    kinds = [(event["kind"], event["tone"]) for event in view["events"]]
    assert kinds[:2] == [("start", "ok"), ("exit", "warn")]
    assert view["events"][1]["text"] == (
        "scsbus-bridge: devs-scsbus pid 319510 gone: /dev/so101 vanished"
    )


def test_screen_21_uses_the_drivers_own_restart_time_when_the_poller_missed_the_gap(rig):
    """Regression: a stalled poller never saw /dev/so101 vanish and claimed the driver came back
    "within one 10 ms sample" right after the driver itself logged 290 ms."""
    rig.sample()
    rig.sim.restart_driver(down_ms=290)
    rig.clock.advance(300)  # the poller is stalled for the whole outage
    rig.sample()
    view = rig.view()
    assert view["screen"] == "recovered"
    # 290 ms is the driver's own "attached in" figure from its start event
    assert view["banner"]["title"].startswith("Driver back in 290 ms.")
    assert "within one" not in view["banner"]["title"]


def test_screen_21_gives_way_to_live_after_the_hold(rig):
    rig.sample()
    rig.sim.restart_driver(down_ms=290)
    rig.run_for(300)
    rig.clock.advance(11_000)
    rig.sample()
    assert rig.view()["screen"] == "live"


def test_screen_24_resting_after_lerobot_disconnects(rig):
    rig.monitor.client_connected("192.168.1.23", rig.clock.epoch_ms())
    writer = rig.sim.open_goals()
    rig.sample()
    rig.clock.advance(10)
    left_at = rig.clock.epoch_ms()
    rig.monitor.client_disconnected("192.168.1.23", "connection reset", left_at)
    writer.close()
    rig.sample()
    view = rig.view()
    assert view["screen"] == "resting"
    assert view["title"] == "so101 console · resting"
    assert view["tag"] == {"tone": "warn", "text": "No client · resting"}
    assert view["banner"] == {
        "tone": "warn",
        "icon": "laptop",
        "title": (
            f"LeRobot disconnected at {clock_text(left_at, time.gmtime)}. "
            "Easing to the rest pose over 1.5 s, then torque off."
        ),
        "body": (
            "The driver saw the client's connection close (disconnect pulse) and took over. "
            "No one has to be fast enough to hit a stop button."
        ),
    }
    assert view["events"][0]["tone"] == "warn"
    rig.run_for(2000, step_ms=100)
    view = rig.view()
    assert view["banner"]["title"].endswith("The arm is at the rest pose.")
    assert [row["torque"] for row in view["joints"]] == ["off"] * 5 + ["on"]


def test_bad_sample_is_logged_once_per_interval_and_keeps_the_screen(rig):
    rig.sample()
    error = ContractError("/dev/so101/status", "mode 'x' is not one of ...", "mode x\n")
    rig.monitor.on_sample_error(error, 0.0)
    rig.monitor.on_sample_error(error, 1000.0)
    rig.monitor.on_sample_error(error, 6000.0)
    assert len(rig.lines) == 2
    assert rig.lines[0].startswith("scsbus-bridge: ignoring a bad /dev/so101 sample: ")
    assert rig.view()["screen"] == "live"


def test_speed_is_derived_from_position_changes(rig):
    writer = rig.sim.open_goals()
    rig.sample()
    writer.write("elbow_flex", 2600)
    rig.run_for(200)
    assert rig.monitor.live("elbow_flex").speed > 0
    rig.run_for(1000)
    assert rig.monitor.live("elbow_flex").speed == 0


def test_simulated_console_says_so():
    rig = Rig()
    rig.sample()
    info = ConsoleInfo(hostname="laptop", platform_label="Darwin · arm64", simulated=True)
    view = build_view(rig.monitor, info, rig.clock.monotonic_ms(), time.gmtime)
    assert view["meta"]["simulated"] is True
    assert view["timing"]["subtitle"].endswith("· simulated")


def test_uptime_and_clock_formatting():
    assert uptime_text(872_000) == "00:14:32"
    assert uptime_text(90_061_000) == "25:01:01"
    assert clock_text(1_765_917_738_408, time.gmtime) == "20:42:18.408"
