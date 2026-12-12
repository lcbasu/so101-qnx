import pytest

from so101_bridge import registers as reg
from so101_bridge.bus import ERR_INSTRUCTION, ERR_REFUSED, KEPT, IdForward, LiveServo, ServoBus
from so101_bridge.contract import JOINTS
from so101_bridge.feetech import (
    BROADCAST_ID,
    Frame,
    FrameParser,
    Instruction,
    encode_instruction,
    read_u16_le,
    sync_read_params,
    sync_write_params,
    u16_le,
)
from so101_bridge.shadow import CalibrationError, load_calibration, save_calibration

POSITIONS = {
    "shoulder_pan": 2047,
    "shoulder_lift": 1580,
    "elbow_flex": 2214,
    "wrist_flex": 2630,
    "wrist_roll": 2048,
    "gripper": 1920,
}


class FakeArm:
    def __init__(self):
        self.servos = {
            name: LiveServo(position=ticks, goal=ticks, speed=0, load=12, temp=38, answering=True)
            for name, ticks in POSITIONS.items()
        }

    def live(self, joint):
        return self.servos.get(joint)

    def silence(self, joint):
        self.servos[joint] = LiveServo(0, 0, 0, 0, 0, answering=False)


@pytest.fixture
def arm():
    return FakeArm()


@pytest.fixture
def lines():
    return []


@pytest.fixture
def bus(lines):
    return ServoBus(lines.append)


def run(bus, arm, servo_id, instruction, params=b""):
    frames = FrameParser().feed(encode_instruction(servo_id, instruction, params))
    assert len(frames) == 1
    return bus.handle(frames[0], arm)


def statuses(result):
    return FrameParser().feed(b"".join(result.replies))


def test_ping_answers_with_the_mock_vector(bus, arm):
    result = run(bus, arm, 1, Instruction.PING)
    assert result.replies == [bytes.fromhex("FFFF010200FC")]


def test_broadcast_ping_gets_one_answer_per_servo_in_id_order(bus, arm):
    arm.silence("wrist_flex")
    result = run(bus, arm, BROADCAST_ID, Instruction.PING)
    assert [frame.servo_id for frame in statuses(result)] == [1, 2, 3, 5, 6]


def test_ping_to_an_absent_id_gets_no_answer(bus, arm):
    assert run(bus, arm, 9, Instruction.PING).replies == []


def test_read_present_position_matches_the_mock_vector(bus, arm):
    arm.servos["shoulder_pan"] = LiveServo(2048, 2048, 0, 4, 33, answering=True)
    result = run(bus, arm, 1, Instruction.READ, bytes((0x38, 2)))
    assert result.replies == [bytes.fromhex("FFFF0104000008F2")]


def test_read_model_and_firmware(bus, arm):
    model = statuses(run(bus, arm, 3, Instruction.READ, bytes((3, 2))))[0]
    assert read_u16_le(model.params) == 777
    firmware = statuses(run(bus, arm, 3, Instruction.READ, bytes((0, 2))))[0]
    assert tuple(firmware.params) == (3, 10)


def test_read_load_temperature_and_moving(bus, arm):
    arm.servos["elbow_flex"] = LiveServo(2214, 2230, -150, 18, 38, answering=True)
    frame = statuses(run(bus, arm, 3, Instruction.READ, bytes((58, 9))))[0]
    data = frame.params
    assert read_u16_le(data, 0) == 0x8000 | 150
    assert read_u16_le(data, 2) == 180
    assert data[5] == 38
    assert data[8] == 1


def test_sync_read_answers_each_id_in_request_order(bus, arm):
    params = sync_read_params(56, 2, [6, 1, 3])
    replies = statuses(run(bus, arm, BROADCAST_ID, Instruction.SYNC_READ, params))
    assert [(f.servo_id, read_u16_le(f.params)) for f in replies] == [
        (6, 1920),
        (1, 2047),
        (3, 2214),
    ]


def test_sync_read_skips_a_silent_servo(bus, arm):
    arm.silence("wrist_flex")
    params = sync_read_params(56, 2, [joint.servo_id for joint in JOINTS])
    replies = statuses(run(bus, arm, BROADCAST_ID, Instruction.SYNC_READ, params))
    assert [f.servo_id for f in replies] == [1, 2, 3, 5, 6]


def test_sync_write_goal_becomes_driver_goals_without_replies(bus, arm, lines):
    items = [(1, u16_le(2100)), (3, u16_le(2400))]
    params = sync_write_params(42, 2, items)
    result = run(bus, arm, BROADCAST_ID, Instruction.SYNC_WRITE, params)
    assert result.replies == []
    assert result.goals == {"shoulder_pan": 2100, "elbow_flex": 2400}
    assert lines == []


def test_goal_and_present_apply_the_homing_offset(bus, arm):
    run(bus, arm, 3, Instruction.WRITE, bytes((31,)) + u16_le(reg.encode_homing_offset(166)))
    present = statuses(run(bus, arm, 3, Instruction.READ, bytes((56, 2))))[0]
    assert read_u16_le(present.params) == 2048
    result = run(bus, arm, 3, Instruction.WRITE, bytes((42,)) + u16_le(2000))
    assert result.goals == {"elbow_flex": 2166}


def test_negative_homing_offset_wraps_around_zero(bus, arm):
    arm.servos["wrist_roll"] = LiveServo(50, 50, 0, 1, 31, answering=True)
    run(bus, arm, 5, Instruction.WRITE, bytes((31,)) + u16_le(reg.encode_homing_offset(100)))
    present = statuses(run(bus, arm, 5, Instruction.READ, bytes((56, 2))))[0]
    assert read_u16_le(present.params) == 4046
    result = run(bus, arm, 5, Instruction.WRITE, bytes((42,)) + u16_le(4090))
    assert result.goals == {"wrist_roll": 94}


def test_goal_register_reads_the_driver_goal_until_the_client_writes_one(bus, arm):
    arm.servos["elbow_flex"] = LiveServo(2214, 2230, 0, 12, 38, answering=True)
    before = statuses(run(bus, arm, 3, Instruction.READ, bytes((42, 2))))[0]
    assert read_u16_le(before.params) == 2230
    run(bus, arm, 3, Instruction.WRITE, bytes((42,)) + u16_le(2500))
    after = statuses(run(bus, arm, 3, Instruction.READ, bytes((42, 2))))[0]
    assert read_u16_le(after.params) == 2500


def test_goal_beyond_one_turn_is_clamped_before_translation(bus, arm):
    result = run(bus, arm, 3, Instruction.WRITE, bytes((42,)) + u16_le(9999))
    assert result.goals == {"elbow_flex": 4095}


def test_configure_writes_stay_in_the_bridge_and_are_logged(bus, arm, lines):
    result = run(bus, arm, 3, Instruction.WRITE, bytes((40, 0)))
    assert statuses(result)[0].code == 0
    assert result.goals == {}
    assert lines == [f"bridge: WRITE id 3 reg 0x28 Torque_Enable {KEPT}"]
    readback = statuses(run(bus, arm, 3, Instruction.READ, bytes((40, 1))))[0]
    assert tuple(readback.params) == (0,)


def test_unmapped_register_writes_are_kept_too(bus, arm, lines):
    run(bus, arm, 6, Instruction.WRITE, bytes((28,)) + u16_le(250))
    assert lines == [f"bridge: WRITE id 6 reg 0x1C unmapped bytes {KEPT}"]
    assert KEPT == "kept in bridge; driver limits unchanged"


def test_id_write_is_forwarded_and_its_refusal_answers_error_2(bus, arm):
    result = run(bus, arm, 3, Instruction.WRITE, bytes((5, 7)))
    assert result.replies == []
    assert result.forward == IdForward(servo_id=3, joint="elbow_flex", new_id=7)
    reply = FrameParser().feed(b"".join(bus.finish_forward(result.forward, "Permission denied")))
    assert reply == [Frame(3, bytes((ERR_REFUSED,)))]
    assert run(bus, arm, 3, Instruction.PING).replies != []


def test_allowed_id_write_renumbers_the_servo(bus, arm):
    result = run(bus, arm, 3, Instruction.WRITE, bytes((5, 7)))
    reply = FrameParser().feed(b"".join(bus.finish_forward(result.forward, None)))
    assert reply == [Frame(3, bytes((0,)))]
    assert run(bus, arm, 3, Instruction.PING).replies == []
    assert statuses(run(bus, arm, 7, Instruction.READ, bytes((5, 1))))[0].params == bytes((7,))


def test_baud_write_is_refused_by_the_bridge(bus, arm, lines):
    result = run(bus, arm, 3, Instruction.WRITE, bytes((6, 1)))
    assert statuses(result)[0].code == ERR_REFUSED
    assert result.forward is None
    assert lines == ["bridge: WRITE id 3 reg 0x06 refused: devs-scsbus owns the bus baud rate"]


def test_id_change_inside_a_sync_write_is_refused(bus, arm, lines):
    params = sync_write_params(5, 1, [(3, bytes((7,)))])
    result = run(bus, arm, BROADCAST_ID, Instruction.SYNC_WRITE, params)
    assert result.forward is None
    refusal = "refused: an ID change needs a single-servo WRITE"
    assert lines == [f"bridge: SYNC_WRITE id 3 reg 0x05 {refusal}"]


def test_present_registers_are_read_only(bus, arm):
    result = run(bus, arm, 3, Instruction.WRITE, bytes((56,)) + u16_le(100))
    assert statuses(result)[0].code == ERR_INSTRUCTION


def test_silent_servo_neither_answers_nor_takes_goals(bus, arm):
    arm.silence("wrist_flex")
    result = run(bus, arm, 4, Instruction.WRITE, bytes((42,)) + u16_le(2000))
    assert result.replies == []
    assert result.goals == {}


def test_servo_does_not_answer_before_the_first_sample(lines):
    class Empty:
        def live(self, joint):
            return None

    result = ServoBus(lines.append).handle(Frame(1, bytes((Instruction.PING,))), Empty())
    assert result.replies == []


def test_reg_write_then_action_applies_the_staged_goal(bus, arm):
    staged = run(bus, arm, 2, Instruction.REG_WRITE, bytes((42,)) + u16_le(1700))
    assert statuses(staged)[0].code == 0
    assert staged.goals == {}
    action = run(bus, arm, BROADCAST_ID, Instruction.ACTION)
    assert action.replies == []
    assert action.goals == {"shoulder_lift": 1700}


def test_malformed_and_unknown_instructions_answer_error(bus, arm, lines):
    bad_read = run(bus, arm, 3, Instruction.READ, bytes((56,)))
    assert statuses(bad_read)[0].code == ERR_INSTRUCTION
    unknown = bus.handle(Frame(3, bytes((0x7A,))), arm)
    assert statuses(unknown)[0].code == ERR_INSTRUCTION
    assert lines[-1] == "scsbus-bridge: unknown instruction 0x7A for id 3"


def test_read_past_the_table_answers_error(bus, arm):
    result = run(bus, arm, 3, Instruction.READ, bytes((127, 4)))
    assert statuses(result)[0].code == ERR_INSTRUCTION


def test_calibration_round_trips_through_the_shadow_file(bus, arm, tmp_path, lines):
    run(bus, arm, 3, Instruction.WRITE, bytes((31,)) + u16_le(reg.encode_homing_offset(-120)))
    run(bus, arm, 3, Instruction.WRITE, bytes((9,)) + u16_le(900))
    assert bus.calibration_dirty
    path = str(tmp_path / "calibration.json")
    save_calibration(path, bus.calibration())
    restored = ServoBus(lines.append, load_calibration(path))
    assert restored.homing_offset(3) == -120
    assert restored.calibration()[3]["Min_Position_Limit"] == 900
    assert not restored.calibration_dirty


def test_missing_calibration_file_means_none(tmp_path):
    assert load_calibration(str(tmp_path / "absent.json")) == {}


@pytest.mark.parametrize(
    "text,problem",
    [
        ("not json", "fix or delete"),
        ("[]", "expected an object"),
        ('{"x": {}}', "is not '<servo id>'"),
        ('{"3": {"Lock": 1}}', "unknown register 'Lock'"),
        ('{"3": {"Homing_Offset": -1}}', "is not 0..65535"),
    ],
)
def test_bad_calibration_file_is_rejected_with_a_fix(tmp_path, text, problem):
    path = tmp_path / "calibration.json"
    path.write_text(text)
    with pytest.raises(CalibrationError, match=problem):
        load_calibration(str(path))
