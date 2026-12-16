import pytest

from so101_bridge import registers as reg
from so101_bridge.feetech import ProtocolError


def test_factory_defaults_match_an_sts3215():
    regs = reg.RegisterFile(3)
    assert regs.get(reg.FIRMWARE_MAJOR) == 3
    assert regs.get(reg.FIRMWARE_MINOR) == 10
    assert regs.get(reg.MODEL_NUMBER) == 777
    assert regs.get(reg.ID) == 3
    assert regs.get(reg.MIN_POSITION_LIMIT) == 0
    assert regs.get(reg.MAX_POSITION_LIMIT) == 4095
    assert regs.get(reg.HOMING_OFFSET) == 0


def test_model_number_is_little_endian_in_memory():
    assert reg.RegisterFile(1).read(3, 2) == bytes((0x09, 0x03))


def test_register_addresses_match_the_brief():
    expected = {
        "Firmware_Major_Version": 0,
        "Firmware_Minor_Version": 1,
        "Model_Number": 3,
        "ID": 5,
        "Baud_Rate": 6,
        "Return_Delay_Time": 7,
        "Min_Position_Limit": 9,
        "Max_Position_Limit": 11,
        "P_Coefficient": 21,
        "D_Coefficient": 22,
        "I_Coefficient": 23,
        "Homing_Offset": 31,
        "Operating_Mode": 33,
        "Torque_Enable": 40,
        "Acceleration": 41,
        "Goal_Position": 42,
        "Goal_Time": 44,
        "Goal_Velocity": 46,
        "Torque_Limit": 48,
        "Lock": 55,
        "Present_Position": 56,
        "Present_Velocity": 58,
        "Present_Load": 60,
        "Present_Voltage": 62,
        "Present_Temperature": 63,
        "Moving": 66,
        "Maximum_Acceleration": 85,
    }
    assert {r.name: r.address for r in reg.REGISTERS} == expected


def test_registers_do_not_overlap_each_other():
    ordered = sorted(reg.REGISTERS, key=lambda r: r.address)
    for first, second in zip(ordered, ordered[1:]):
        assert first.end <= second.address, (first.name, second.name)


def test_touched_finds_partial_overlaps():
    assert reg.touched(42, 2) == [reg.GOAL_POSITION]
    assert reg.touched(43, 1) == [reg.GOAL_POSITION]
    assert reg.touched(42, 6) == [reg.GOAL_POSITION, reg.GOAL_TIME, reg.GOAL_VELOCITY]
    assert reg.touched(5, 2) == [reg.ID, reg.BAUD_RATE]
    assert reg.touched(28, 2) == []


def test_write_then_read_round_trips_bytes():
    regs = reg.RegisterFile(1)
    regs.write(42, bytes((0x00, 0x08)))
    assert regs.get(reg.GOAL_POSITION) == 2048
    regs.set(reg.TORQUE_ENABLE, 0)
    assert regs.read(40, 1) == bytes((0,))


def test_out_of_table_access_is_rejected():
    regs = reg.RegisterFile(1)
    with pytest.raises(ProtocolError, match="outside"):
        regs.read(127, 2)
    with pytest.raises(ProtocolError):
        regs.write(200, bytes((1,)))
    with pytest.raises(ProtocolError):
        regs.read(10, 0)


def test_one_byte_register_rejects_wide_values():
    with pytest.raises(ProtocolError, match="one byte"):
        reg.RegisterFile(1).set(reg.TORQUE_ENABLE, 256)


def test_overlay_writes_only_the_overlapping_bytes():
    data = bytearray(4)  # addresses 55..58
    reg.overlay(data, 55, {reg.PRESENT_POSITION: 0x0102, reg.PRESENT_VELOCITY: 0x0304})
    assert data == bytearray((0, 0x02, 0x01, 0x04))


@pytest.mark.parametrize(
    "ticks,raw",
    [(0, 0), (100, 100), (-100, 0x800 | 100), (2047, 2047), (-2047, 0xFFF)],
)
def test_homing_offset_is_sign_magnitude_on_bit_11(ticks, raw):
    assert reg.encode_homing_offset(ticks) == raw
    assert reg.decode_homing_offset(raw) == ticks


@pytest.mark.parametrize(
    "driver,offset,servo",
    [
        (2214, 0, 2214),
        (2214, 166, 2048),
        (2214, -100, 2314),
        (50, 100, 4046),  # wraps below zero
        (4090, -10, 4),  # wraps above 4095
    ],
)
def test_homing_offset_translation_round_trips(driver, offset, servo):
    assert reg.to_servo_frame(driver, offset) == servo
    assert reg.to_driver_frame(servo, offset) == driver


def test_velocity_is_sign_magnitude_on_bit_15_and_saturates():
    assert reg.encode_velocity(120) == 120
    assert reg.encode_velocity(-120) == 0x8000 | 120
    assert reg.encode_velocity(10**6) == 0x7FFF


def test_load_scales_percent_to_tenths_and_clamps():
    assert reg.encode_load(18) == 180
    assert reg.encode_load(250) == 1000
    assert reg.encode_load(-5) == 0


def test_persisted_registers_are_what_lerobot_calibration_reads_back():
    assert [r.name for r in reg.PERSISTED] == [
        "Homing_Offset",
        "Min_Position_Limit",
        "Max_Position_Limit",
    ]
