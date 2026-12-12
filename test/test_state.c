/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Persisted restart state: layout, CRC, torn writes, newest-slot choice. */
#include "so101_state.h"
#include "test.h"

static struct so101_state sample(uint64_t seq)
{
	struct so101_state st = { 0 };
	st.seq = seq;
	st.mono_ns = 123456789012ull;
	st.pid = 319510;
	st.mode = 1;
	st.clean = 0;
	for (int j = 0; j < SO101_NJOINT; j++) {
		st.target[j] = 2000 + j;
		st.commanded[j] = -(1000 + j); /* negative survives the trip */
	}
	return st;
}

TEST(crc32_known_vector)
{
	/* The standard check value for "123456789". */
	CHECK_EQ_INT(so101_crc32((const uint8_t *)"123456789", 9),
		     0xCBF43926u);
}

TEST(encode_decode_round_trip)
{
	uint8_t wire[SO101_STATE_WIRE];
	struct so101_state in = sample(18232), out;
	so101_state_encode(&in, wire);
	CHECK_EQ_INT(so101_state_decode(wire, &out), SO101_STATE_OK);
	CHECK_EQ_INT(out.seq, in.seq);
	CHECK_EQ_INT(out.mono_ns, in.mono_ns);
	CHECK_EQ_INT(out.pid, in.pid);
	CHECK_EQ_INT(out.mode, in.mode);
	for (int j = 0; j < SO101_NJOINT; j++) {
		CHECK_EQ_INT(out.target[j], in.target[j]);
		CHECK_EQ_INT(out.commanded[j], in.commanded[j]);
	}
}

TEST(layout_is_little_endian_and_fixed)
{
	uint8_t wire[SO101_STATE_WIRE];
	struct so101_state in = sample(0x0102030405060708ull);
	so101_state_encode(&in, wire);
	CHECK_MEM(wire, "S101", 4);
	CHECK_EQ_INT(wire[4], SO101_STATE_VERSION);
	CHECK_EQ_INT(wire[12], 0x08);
	CHECK_EQ_INT(wire[19], 0x01);
}

TEST(decode_rejects_blank_memory)
{
	uint8_t wire[SO101_STATE_WIRE] = { 0 };
	struct so101_state out;
	CHECK_EQ_INT(so101_state_decode(wire, &out), SO101_STATE_E_MAGIC);
}

TEST(decode_rejects_other_version)
{
	uint8_t wire[SO101_STATE_WIRE];
	struct so101_state in = sample(1), out;
	so101_state_encode(&in, wire);
	wire[4] = SO101_STATE_VERSION + 1;
	CHECK_EQ_INT(so101_state_decode(wire, &out), SO101_STATE_E_VERSION);
}

TEST(decode_rejects_every_single_bit_flip)
{
	uint8_t wire[SO101_STATE_WIRE];
	struct so101_state in = sample(7), out;
	so101_state_encode(&in, wire);
	for (size_t byte = 0; byte < SO101_STATE_WIRE; byte++) {
		for (int bit = 0; bit < 8; bit++) {
			wire[byte] ^= (uint8_t)(1u << bit);
			CHECK(so101_state_decode(wire, &out) != SO101_STATE_OK);
			wire[byte] ^= (uint8_t)(1u << bit);
		}
	}
}

TEST(slots_alternate_and_newest_wins)
{
	struct so101_state_slots slots;
	struct so101_state a = sample(100), b = sample(101), out;
	memset(&slots, 0, sizeof slots);
	CHECK_EQ_INT(so101_state_load(&slots, &out), SO101_STATE_E_NONE);
	so101_state_store(&slots, &a);
	so101_state_store(&slots, &b);
	CHECK_EQ_INT(so101_state_load(&slots, &out), SO101_STATE_OK);
	CHECK_EQ_INT(out.seq, 101);
}

TEST(torn_write_falls_back_to_previous_slot)
{
	struct so101_state_slots slots;
	struct so101_state a = sample(100), b = sample(101), out;
	memset(&slots, 0, sizeof slots);
	so101_state_store(&slots, &a);
	so101_state_store(&slots, &b);
	/* Killed halfway through writing seq 102 into slot 0. */
	memset(&slots.slot[0][SO101_STATE_WIRE / 2], 0xA5,
	       SO101_STATE_WIRE / 2);
	slots.slot[0][12] = 102;
	CHECK_EQ_INT(so101_state_load(&slots, &out), SO101_STATE_OK);
	CHECK_EQ_INT(out.seq, 101);
}

int main(void)
{
	RUN(crc32_known_vector);
	RUN(encode_decode_round_trip);
	RUN(layout_is_little_endian_and_fixed);
	RUN(decode_rejects_blank_memory);
	RUN(decode_rejects_other_version);
	RUN(decode_rejects_every_single_bit_flip);
	RUN(slots_alternate_and_newest_wins);
	RUN(torn_write_falls_back_to_previous_slot);
	return test_report();
}
