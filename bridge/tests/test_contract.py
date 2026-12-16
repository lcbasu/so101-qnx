import pytest

from so101_bridge import contract
from so101_bridge.contract import (
    Client,
    ContractError,
    Event,
    Limits,
    format_angle,
    parse_clients,
    parse_events,
    parse_limits,
    parse_load,
    parse_servo_id,
    parse_status,
    parse_temp,
    parse_ticks,
    parse_timing,
    parse_torque,
)

STATUS_LINE = (
    "joints 6/6 cycle 2000us missed 0 crc_err 0 timeouts 0 clients 2 seq 18190 "
    "mode live pid 319510 up_ms 872000 fault none\n"
)
TIMING_TEXT = (
    "window_cycles 5000\n"
    "target_us 2000\n"
    "missed 0\n"
    "err_p50_us 0.4\n"
    "err_p99_us 17.8\n"
    "err_max_us 41.2\n"
    "rtt_p50_us 1312\n"
    "rtt_p99_us 1388\n"
    "crc_err 0\n"
    "hist_lo_us -40\n"
    "hist_bin_us 4\n"
    "hist 0 0 0 0 0 5 13 30 55 82 100 100 82 55 30 13 5 0 0 4\n"
)
START_EVENT = (
    "918 1765917738695 start devs-scsbus pid 327704 restored state age 4 ms, "
    "goal := present, max delta 0 ticks, attached in 287 ms\n"
)


def test_parse_status_from_the_contract_example():
    status = parse_status(STATUS_LINE, "/dev/so101/status")
    assert status.answering == 6
    assert status.total == 6
    assert status.cycle_us == 2000
    assert status.rate_hz == 500
    assert status.clients == 2
    assert status.seq == 18190
    assert status.mode == "live"
    assert status.pid == 319510
    assert status.up_ms == 872000
    assert status.fault == ()


def test_parse_status_ignores_unknown_keys():
    text = STATUS_LINE.replace("fault none", "fault none bus_v 7.4 future thing")
    assert parse_status(text, "status").pid == 319510


def test_parse_status_reads_fault_ids():
    text = STATUS_LINE.replace("joints 6/6", "joints 4/6").replace("fault none", "fault 4,5")
    status = parse_status(text, "status")
    assert status.fault == (4, 5)
    assert status.answering == 4


@pytest.mark.parametrize(
    "text,problem",
    [
        (STATUS_LINE.replace(" pid 319510", ""), "missing pid"),
        (STATUS_LINE.replace("mode live", "mode dancing"), "mode 'dancing'"),
        (STATUS_LINE.replace("cycle 2000us", "cycle 2000"), "cycle must end in us"),
        (STATUS_LINE.replace("joints 6/6", "joints 7/6"), "joints answering 7"),
        (STATUS_LINE.replace("joints 6/6", "joints six"), "not <answering>/<total>"),
        (STATUS_LINE.replace("seq 18190", "seq -1"), "seq -1 is negative"),
        (STATUS_LINE.replace("fault none", "fault 4,4"), "twice"),
        (STATUS_LINE.replace("fault none", "fault 0"), "fault id 0"),
        (STATUS_LINE.replace("fault none", "fault"), "key value pairs"),
        (STATUS_LINE.replace("missed 0", "missed 0 missed 1"), "appears twice"),
        (STATUS_LINE.rstrip("\n"), "newline-terminated"),
        (STATUS_LINE + STATUS_LINE, "exactly one line"),
        ("", "exactly one line"),
    ],
)
def test_parse_status_rejects_malformed_lines_loudly(text, problem):
    with pytest.raises(ContractError, match=problem) as caught:
        parse_status(text, "/dev/so101/status")
    assert str(caught.value).startswith("/dev/so101/status: ")


def test_parse_timing_from_the_contract_example():
    timing = parse_timing(TIMING_TEXT, "/dev/so101/timing")
    assert timing.window_cycles == 5000
    assert timing.target_us == 2000
    assert timing.err_p50_us == pytest.approx(0.4)
    assert timing.err_p99_us == pytest.approx(17.8)
    assert timing.err_max_us == pytest.approx(41.2)
    assert timing.rtt_p50_us == 1312
    assert timing.hist_lo_us == -40
    assert timing.hist_bin_us == 4
    assert len(timing.hist) == 20
    assert sum(timing.hist) == 574


def test_parse_timing_ignores_unknown_keys():
    timing = parse_timing(TIMING_TEXT + "cpu_pct 3.1\n", "timing")
    assert timing.missed == 0


@pytest.mark.parametrize(
    "text,problem",
    [
        (TIMING_TEXT.replace("target_us 2000\n", ""), "missing target_us"),
        (TIMING_TEXT.replace("err_p99_us 17.8", "err_p99_us fast"), "not a number"),
        (TIMING_TEXT.replace("hist 0 0 ", "hist 0 "), "20 counts"),
        (TIMING_TEXT.replace("hist 0 0 ", "hist -1 0 "), "20 counts"),
        (TIMING_TEXT.replace("hist_bin_us 4", "hist_bin_us 0"), "hist_bin_us 0"),
        (TIMING_TEXT.replace("missed 0\n", "missed\n"), "has no value"),
        (TIMING_TEXT + "missed 1\n", "appears twice"),
        (TIMING_TEXT + "\n", "blank line"),
    ],
)
def test_parse_timing_rejects_malformed_text(text, problem):
    with pytest.raises(ContractError, match=problem):
        parse_timing(text, "/dev/so101/timing")


def test_parse_events_from_the_contract_example():
    events = parse_events(START_EVENT, "/dev/so101/events")
    assert events == [
        Event(
            seq=918,
            epoch_ms=1765917738695,
            kind="start",
            text=(
                "devs-scsbus pid 327704 restored state age 4 ms, goal := present, "
                "max delta 0 ticks, attached in 287 ms"
            ),
        ),
    ]


def test_parse_events_keeps_order_and_allows_empty_file():
    text = START_EVENT + "919 1765917738700 client scsbus-bridge opened 6 joints\n"
    assert [e.seq for e in parse_events(text, "events")] == [918, 919]
    assert parse_events("", "events") == []


@pytest.mark.parametrize(
    "line,problem",
    [
        ("918 1765917738695 start\n", "is not '<seq>"),
        ("918 1765917738695 party time\n", "event kind 'party'"),
        ("x 1765917738695 start hello\n", "event seq"),
        ("918 soon start hello\n", "event epoch_ms"),
    ],
)
def test_parse_events_rejects_malformed_lines(line, problem):
    with pytest.raises(ContractError, match=problem):
        parse_events(line, "/dev/so101/events")


def test_parse_clients_keeps_names_with_spaces():
    text = "402003 goals scsbus-bridge\n1201 all sh (root)\n"
    assert parse_clients(text, "clients") == [
        Client(pid=402003, rights="goals", name="scsbus-bridge"),
        Client(pid=1201, rights="all", name="sh (root)"),
    ]


@pytest.mark.parametrize(
    "line,problem",
    [
        ("402003 goals\n", "is not '<pid>"),
        ("402003 root scsbus-bridge\n", "rights 'root'"),
        ("me goals scsbus-bridge\n", "client pid"),
    ],
)
def test_parse_clients_rejects_malformed_lines(line, problem):
    with pytest.raises(ContractError, match=problem):
        parse_clients(line, "/dev/so101/clients")


def test_parse_limits_from_the_contract_example():
    limits = parse_limits("min 1024 max 3010 speed 1800/s accel 40\n", "limits")
    assert limits == Limits(minimum=1024, maximum=3010, speed=1800, accel=40)


@pytest.mark.parametrize(
    "text,problem",
    [
        ("min 1024 max 3010 speed 1800 accel 40\n", "speed must end in /s"),
        ("min 3010 max 1024 speed 1800/s accel 40\n", "max 1024 is outside"),
        ("max 3010 min 1024 speed 1800/s accel 40\n", "expected 'min"),
        ("min 1024 max 5000 speed 1800/s accel 40\n", "max 5000"),
    ],
)
def test_parse_limits_rejects_malformed_text(text, problem):
    with pytest.raises(ContractError, match=problem):
        parse_limits(text, "limits")


def test_single_value_files():
    assert parse_ticks("2214\n", "position") == 2214
    assert parse_load("18\n", "load") == 18
    assert parse_temp("32\n", "temp") == 32
    assert parse_torque("on\n", "torque") is True
    assert parse_torque("off\n", "torque") is False
    assert parse_servo_id("3\n", "id") == 3


@pytest.mark.parametrize(
    "parser,text,problem",
    [
        (parse_ticks, "4096\n", "outside 0..4095"),
        (parse_ticks, "12.5\n", "not an integer"),
        (parse_ticks, "+12\n", "not an integer"),
        (parse_ticks, "12", "newline-terminated"),
        (parse_load, "101\n", "outside 0..100"),
        (parse_torque, "1\n", "'on' or 'off'"),
        (parse_servo_id, "254\n", "outside 1..253"),
    ],
)
def test_single_value_files_reject_bad_text(parser, text, problem):
    with pytest.raises(ContractError, match=problem):
        parser(text, "/dev/so101/elbow_flex/position")


@pytest.mark.parametrize(
    "ticks,text",
    [(2047, "-0.1°"), (2048, "+0.0°"), (1580, "-41.1°"), (2214, "+14.6°"), (2630, "+51.2°")],
)
def test_angle_matches_the_mock_to_a_tenth_of_a_degree(ticks, text):
    assert format_angle(ticks) == text


def test_joint_names_and_ids_follow_lerobot():
    assert [(j.name, j.servo_id) for j in contract.JOINTS] == [
        ("shoulder_pan", 1),
        ("shoulder_lift", 2),
        ("elbow_flex", 3),
        ("wrist_flex", 4),
        ("wrist_roll", 5),
        ("gripper", 6),
    ]
    assert contract.joint_file("/dev/so101", "elbow_flex", "goal") == "/dev/so101/elbow_flex/goal"
