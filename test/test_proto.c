/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/* Packet build and parse, against byte vectors that real STS3215s send. */
#include "scs_proto.h"
#include "test.h"

/* From the codelab (mock screen 6), checked by hand. */
static const uint8_t PING1[] = { 0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB };
static const uint8_t PING1_REPLY[] = { 0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC };
static const uint8_t READ1_POS[] = { 0xFF, 0xFF, 0x01, 0x04,
				     0x02, 0x38, 0x02, 0xBE };
static const uint8_t READ1_POS_REPLY[] = { 0xFF, 0xFF, 0x01, 0x04,
					   0x00, 0x00, 0x08, 0xF2 };

TEST(ping_matches_vector)
{
	uint8_t out[16];
	size_t n = scs_build_ping(out, sizeof out, 1);
	CHECK_EQ_INT(n, sizeof PING1);
	CHECK_MEM(out, PING1, n);
}

TEST(read_matches_vector)
{
	uint8_t out[16];
	size_t n = scs_build_read(out, sizeof out, 1, SCS_REG_PRESENT_POSITION, 2);
	CHECK_EQ_INT(n, sizeof READ1_POS);
	CHECK_MEM(out, READ1_POS, n);
}

TEST(checksum_is_inverted_sum)
{
	CHECK_EQ_INT(scs_checksum(PING1, sizeof PING1), 0xFB);
	CHECK_EQ_INT(scs_checksum(READ1_POS_REPLY, sizeof READ1_POS_REPLY),
		     0xF2);
}

TEST(parse_status_reply)
{
	struct scs_packet p;
	size_t used;
	CHECK_EQ_INT(scs_parse(READ1_POS_REPLY, sizeof READ1_POS_REPLY, &p,
			       &used),
		     SCS_OK);
	CHECK_EQ_INT(used, sizeof READ1_POS_REPLY);
	CHECK_EQ_INT(p.id, 1);
	CHECK_EQ_INT(p.code, 0);
	CHECK_EQ_INT(p.nparams, 2);
	CHECK_EQ_INT(scs_get_u16(p.params), 2048);
}

TEST(parse_ping_reply_has_no_params)
{
	struct scs_packet p;
	size_t used;
	CHECK_EQ_INT(scs_parse(PING1_REPLY, sizeof PING1_REPLY, &p, &used),
		     SCS_OK);
	CHECK_EQ_INT(p.nparams, 0);
}

TEST(parse_incomplete_asks_for_more)
{
	struct scs_packet p;
	size_t used = 99;
	for (size_t n = 0; n < sizeof READ1_POS_REPLY; n++) {
		CHECK_EQ_INT(scs_parse(READ1_POS_REPLY, n, &p, &used),
			     SCS_E_SHORT);
		CHECK_EQ_INT(used, 0);
	}
}

TEST(parse_skips_garbage_before_header)
{
	uint8_t buf[] = { 0x00, 0x13, 0x42, 0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC };
	struct scs_packet p;
	size_t used;
	CHECK_EQ_INT(scs_parse(buf, sizeof buf, &p, &used), SCS_E_HEADER);
	CHECK_EQ_INT(used, 3);
	CHECK_EQ_INT(scs_parse(buf + used, sizeof buf - used, &p, &used),
		     SCS_OK);
	CHECK_EQ_INT(p.id, 1);
}

TEST(parse_triple_ff_uses_last_two)
{
	uint8_t buf[] = { 0xFF, 0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC };
	struct scs_packet p;
	size_t used;
	CHECK_EQ_INT(scs_parse(buf, sizeof buf, &p, &used), SCS_E_HEADER);
	CHECK_EQ_INT(used, 1);
	CHECK_EQ_INT(scs_parse(buf + 1, sizeof buf - 1, &p, &used), SCS_OK);
}

TEST(parse_keeps_trailing_ff_for_next_read)
{
	uint8_t buf[] = { 0x11, 0x22, 0xFF };
	struct scs_packet p;
	size_t used;
	CHECK_EQ_INT(scs_parse(buf, sizeof buf, &p, &used), SCS_E_HEADER);
	CHECK_EQ_INT(used, 2);
}

TEST(parse_bad_checksum_drops_one_byte)
{
	uint8_t buf[sizeof READ1_POS_REPLY];
	struct scs_packet p;
	size_t used;
	memcpy(buf, READ1_POS_REPLY, sizeof buf);
	buf[sizeof buf - 1] ^= 0x01;
	CHECK_EQ_INT(scs_parse(buf, sizeof buf, &p, &used), SCS_E_CHECKSUM);
	CHECK_EQ_INT(used, 1);
}

TEST(parse_impossible_length)
{
	uint8_t buf[] = { 0xFF, 0xFF, 0x01, 0x01, 0x00, 0x00 };
	struct scs_packet p;
	size_t used;
	CHECK_EQ_INT(scs_parse(buf, sizeof buf, &p, &used), SCS_E_LENGTH);
	CHECK_EQ_INT(used, 1);
}

TEST(write_round_trips)
{
	uint8_t data[2], out[32];
	struct scs_packet p;
	size_t used, n;
	scs_put_u16(data, 2400);
	n = scs_build_write(out, sizeof out, 3, SCS_REG_GOAL_POSITION, data, 2);
	CHECK_EQ_INT(n, 9);
	CHECK_EQ_INT(scs_parse(out, n, &p, &used), SCS_OK);
	CHECK_EQ_INT(p.id, 3);
	CHECK_EQ_INT(p.code, SCS_INST_WRITE);
	CHECK_EQ_INT(p.params[0], SCS_REG_GOAL_POSITION);
	CHECK_EQ_INT(scs_get_u16(&p.params[1]), 2400);
}

TEST(sync_read_lists_ids)
{
	const uint8_t ids[] = { 1, 2, 3, 4, 5, 6 };
	uint8_t out[32];
	struct scs_packet p;
	size_t used, n;
	n = scs_build_sync_read(out, sizeof out, ids, 6, SCS_FEEDBACK_ADDR,
				SCS_FEEDBACK_LEN);
	CHECK_EQ_INT(n, SCS_OVERHEAD + 2 + 6);
	CHECK_EQ_INT(scs_parse(out, n, &p, &used), SCS_OK);
	CHECK_EQ_INT(p.id, SCS_BROADCAST_ID);
	CHECK_EQ_INT(p.code, SCS_INST_SYNC_READ);
	CHECK_EQ_INT(p.params[0], 0x38);
	CHECK_EQ_INT(p.params[1], 8);
	CHECK_MEM(&p.params[2], ids, 6);
}

TEST(sync_write_interleaves_id_and_data)
{
	const uint8_t ids[] = { 1, 2 };
	const uint8_t data[] = { 0xAA, 0xBB, 0xCC, 0xDD };
	const uint8_t want[] = { 0x2A, 0x02, 0x01, 0xAA, 0xBB, 0x02, 0xCC, 0xDD };
	uint8_t out[32];
	struct scs_packet p;
	size_t used, n;
	n = scs_build_sync_write(out, sizeof out, ids, 2, 0x2A, data, 2);
	CHECK(n > 0);
	CHECK_EQ_INT(scs_parse(out, n, &p, &used), SCS_OK);
	CHECK_EQ_INT(p.nparams, sizeof want);
	CHECK_MEM(p.params, want, sizeof want);
}

TEST(build_rejects_bad_arguments)
{
	uint8_t out[8], big[300] = { 0 };
	const uint8_t bad_ids[] = { 1, 0xFE };
	CHECK_EQ_INT(scs_build_ping(out, 5, 1), 0); /* too small */
	CHECK_EQ_INT(scs_build_ping(out, sizeof out, 0xFF), 0);
	CHECK_EQ_INT(scs_build_read(out, sizeof out, 1, 0, 0), 0);
	CHECK_EQ_INT(scs_build_write(big, sizeof big, 1, 0, big, 254), 0);
	CHECK_EQ_INT(scs_build_sync_read(big, sizeof big, bad_ids, 2, 0, 2), 0);
	CHECK_EQ_INT(scs_build_status(out, sizeof out, 0xFE, 0, NULL, 0), 0);
}

TEST(sign_magnitude)
{
	CHECK_EQ_INT(scs_decode_sm(0x0005, 15), 5);
	CHECK_EQ_INT(scs_decode_sm(0x8005, 15), -5);
	CHECK_EQ_INT(scs_decode_sm(0x0405, 10), -5);
	CHECK_EQ_INT(scs_encode_sm(-5, 15), 0x8005);
	CHECK_EQ_INT(scs_encode_sm(5, 10), 0x0005);
	CHECK_EQ_INT(scs_encode_sm(5000, 10), 0x03FF); /* saturates */
	CHECK_EQ_INT(scs_encode_sm(-5000, 10), 0x07FF);
}

/* Deterministic xorshift: the parser must never crash or stall on noise. */
TEST(parse_fuzz_always_progresses)
{
	uint32_t x = 0x9E3779B9u;
	uint8_t buf[512];
	for (int round = 0; round < 2000; round++) {
		size_t n = 0, off = 0;
		for (size_t i = 0; i < sizeof buf; i++) {
			x ^= x << 13;
			x ^= x >> 17;
			x ^= x << 5;
			buf[i] = (x & 3u) == 0 ? 0xFF : (uint8_t)x;
		}
		n = (x % sizeof buf) + 1;
		while (off < n) {
			struct scs_packet p;
			size_t used;
			int rc = scs_parse(buf + off, n - off, &p, &used);
			if (rc == SCS_E_SHORT)
				break;
			CHECK(used > 0);
			CHECK(used <= n - off);
			if (rc == SCS_OK)
				CHECK(p.nparams + SCS_OVERHEAD == used);
			off += used;
		}
	}
}

int main(void)
{
	RUN(ping_matches_vector);
	RUN(read_matches_vector);
	RUN(checksum_is_inverted_sum);
	RUN(parse_status_reply);
	RUN(parse_ping_reply_has_no_params);
	RUN(parse_incomplete_asks_for_more);
	RUN(parse_skips_garbage_before_header);
	RUN(parse_triple_ff_uses_last_two);
	RUN(parse_keeps_trailing_ff_for_next_read);
	RUN(parse_bad_checksum_drops_one_byte);
	RUN(parse_impossible_length);
	RUN(write_round_trips);
	RUN(sync_read_lists_ids);
	RUN(sync_write_interleaves_id_and_data);
	RUN(build_rejects_bad_arguments);
	RUN(sign_magnitude);
	RUN(parse_fuzz_always_progresses);
	return test_report();
}
