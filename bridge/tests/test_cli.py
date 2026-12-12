import pytest

from so101_bridge.cli import build_parser, main


def test_defaults_match_the_mocks():
    args = build_parser().parse_args([])
    assert args.listen == 6101
    assert args.web == 8101
    assert args.bind == "0.0.0.0"
    assert args.web_bind == "0.0.0.0"
    assert args.root == "/dev/so101"
    assert args.sim is False
    assert args.calibration is None


def test_short_flags_from_the_secpol_mock():
    args = build_parser().parse_args(["-l", "7000", "-w", "7001", "--web-bind", "127.0.0.1"])
    assert (args.listen, args.web, args.web_bind) == (7000, 7001, "127.0.0.1")


@pytest.mark.parametrize("value", ["0", "65536", "http"])
def test_bad_ports_are_rejected_with_a_reason(value, capsys):
    with pytest.raises(SystemExit):
        build_parser().parse_args(["-l", value])
    assert "-l/--listen" in capsys.readouterr().err


def test_unusable_calibration_file_exits_2_with_the_fix(tmp_path, capsys):
    path = tmp_path / "calibration.json"
    path.write_text("[]")
    assert main(["--sim", "--calibration", str(path)]) == 2
    assert "expected an object of servo ids" in capsys.readouterr().err
