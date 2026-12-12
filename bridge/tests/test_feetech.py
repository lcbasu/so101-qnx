import pytest

from so101_bridge.feetech import (
    BROADCAST_ID,
    Frame,
    FrameParser,
    Instruction,
    ProtocolError,
    checksum,
    decode_sign_magnitude,
    encode_frame,
    encode_instruction,
    encode_sign_magnitude,
    encode_status,
    parse_sync_read,
    parse_sync_write,
    read_u16_le,
    sync_read_params,
    sync_write_params,
    u16_le,
)

PING_1 = bytes.fromhex("FFFF010201FB")
PING_1_REPLY = bytes.fromhex("FFFF010200FC")
READ_1_POSITION = bytes.fromhex("FFFF0104023802BE")
READ_1_POSITION_REPLY = bytes.fromhex("FFFF0104000008F2")


def test_known_good_vectors_encode_exactly():
    assert encode_instruction(1, Instruction.PING) == PING_1
    assert encode_status(1, 0) == PING_1_REPLY
    assert encode_instruction(1, Instruction.READ, bytes((0x38, 2))) == READ_1_POSITION
    assert encode_status(1, 0, u16_le(2048)) == READ_1_POSITION_REPLY


def test_known_good_vectors_parse_exactly():
    frames = FrameParser().feed(READ_1_POSITION_REPLY)
    assert frames == [Frame(1, bytes((0, 0x00, 0x08)))]
    assert frames[0].code == 0
    assert read_u16_le(frames[0].params) == 2048


def test_checksum_matches_hand_computed_value():
    assert checksum(1, 2, bytes((1,))) == 0xFB
    assert checksum(1, 4, bytes((2, 0x38, 2))) == 0xBE


@pytest.mark.parametrize(
    "servo_id,body",
    [
        (1, bytes((Instruction.PING,))),
        (6, bytes((Instruction.WRITE, 42, 0x00, 0x08))),
        (BROADCAST_ID, bytes((Instruction.SYNC_READ, 56, 2, 1, 2, 3, 4, 5, 6))),
        (0, bytes((0x00,))),
    ],
)
def test_round_trip(servo_id, body):
    assert FrameParser().feed(encode_frame(servo_id, body)) == [Frame(servo_id, body)]


def test_frame_split_at_every_byte_boundary():
    stream = PING_1 + READ_1_POSITION
    for cut in range(1, len(stream)):
        parser = FrameParser()
        first = parser.feed(stream[:cut])
        second = parser.feed(stream[cut:])
        assert [f.code for f in first + second] == [Instruction.PING, Instruction.READ], cut
        assert parser.pending == 0


def test_frame_fed_one_byte_at_a_time():
    parser = FrameParser()
    frames = []
    for byte in READ_1_POSITION:
        frames += parser.feed(bytes((byte,)))
    assert frames == [Frame(1, bytes((Instruction.READ, 0x38, 2)))]


def test_merged_frames_come_out_in_order():
    stream = PING_1 + READ_1_POSITION + PING_1
    assert [f.code for f in FrameParser().feed(stream)] == [1, 2, 1]


def test_resync_after_leading_garbage():
    parser = FrameParser()
    assert parser.feed(bytes.fromhex("0012FE33") + PING_1) == [Frame(1, bytes((1,)))]
    assert parser.discarded_bytes == 4


def test_resync_after_bad_checksum():
    corrupt = PING_1[:-1] + bytes((0x00,))
    parser = FrameParser()
    assert parser.feed(corrupt + READ_1_POSITION) == [Frame(1, bytes((2, 0x38, 2)))]
    assert parser.bad_checksums == 1


def test_extra_ff_before_header_is_skipped():
    assert FrameParser().feed(bytes((0xFF,)) + PING_1) == [Frame(1, bytes((1,)))]


def test_impossible_length_is_skipped():
    bad = bytes.fromhex("FFFF0101")  # length 1 cannot hold a body and a checksum
    assert FrameParser().feed(bad + PING_1) == [Frame(1, bytes((1,)))]


def test_trailing_ff_is_kept_as_possible_header():
    parser = FrameParser()
    assert parser.feed(bytes((0x10, 0xFF))) == []
    assert parser.pending == 1
    assert parser.feed(PING_1[1:]) == [Frame(1, bytes((1,)))]


def test_stalled_false_header_can_be_skipped():
    parser = FrameParser()
    false_header = bytes.fromhex("FFFF0150")  # promises 0x50 bytes that never arrive
    assert parser.feed(false_header + PING_1) == []
    assert parser.skip_stalled() == [Frame(1, bytes((1,)))]
    assert parser.pending == 0


def test_skip_stalled_on_empty_buffer_is_harmless():
    assert FrameParser().skip_stalled() == []


def test_encode_rejects_out_of_range_id_and_size():
    with pytest.raises(ProtocolError, match="servo id 255"):
        encode_frame(0xFF, bytes((1,)))
    with pytest.raises(ProtocolError, match="frame length"):
        encode_frame(1, bytes(200))
    with pytest.raises(ProtocolError, match="frame length"):
        encode_frame(1, b"")


def test_u16_helpers():
    assert u16_le(0x1234) == bytes((0x34, 0x12))
    assert read_u16_le(bytes((9, 0x34, 0x12)), 1) == 0x1234
    with pytest.raises(ProtocolError):
        u16_le(0x10000)
    with pytest.raises(ProtocolError):
        read_u16_le(bytes((1,)))


@pytest.mark.parametrize(
    "value,bit,raw",
    [(0, 11, 0), (100, 11, 100), (-100, 11, 0x800 | 100), (-1, 15, 0x8001), (2047, 11, 2047)],
)
def test_sign_magnitude(value, bit, raw):
    assert encode_sign_magnitude(value, bit) == raw
    assert decode_sign_magnitude(raw, bit) == value


def test_sign_magnitude_overflow_is_rejected():
    with pytest.raises(ProtocolError):
        encode_sign_magnitude(2048, 11)


def test_sync_read_params_round_trip():
    params = sync_read_params(56, 2, [1, 2, 3, 4, 5, 6])
    assert params == bytes((56, 2, 1, 2, 3, 4, 5, 6))
    assert parse_sync_read(params) == (56, 2, (1, 2, 3, 4, 5, 6))


def test_sync_read_rejects_missing_ids_and_zero_size():
    with pytest.raises(ProtocolError):
        parse_sync_read(bytes((56, 2)))
    with pytest.raises(ProtocolError):
        parse_sync_read(bytes((56, 0, 1)))


def test_sync_write_params_round_trip():
    items = [(1, u16_le(2047)), (3, u16_le(2230))]
    params = sync_write_params(42, 2, items)
    assert params == bytes((42, 2, 1, 0xFF, 0x07, 3, 0xB6, 0x08))
    assert parse_sync_write(params) == (42, 2, items)


def test_sync_write_rejects_ragged_body():
    with pytest.raises(ProtocolError, match="multiple of 3"):
        parse_sync_write(bytes((42, 2, 1, 0xFF)))
    with pytest.raises(ProtocolError):
        parse_sync_write(bytes((42, 0, 1)))
    with pytest.raises(ProtocolError):
        sync_write_params(42, 2, [(1, bytes((1,)))])
