/* SPDX-License-Identifier: MIT OR Apache-2.0 */
/*
 * A tiny test harness: no dependencies, one executable per test file.
 *
 *   TEST(name) { CHECK(cond); CHECK_EQ_INT(a, b); }
 *   int main(void) { RUN(name); return test_report(); }
 *
 * A failed check prints file:line and the values, marks the test failed and
 * returns from it; the remaining tests still run.
 */
#ifndef SO101_TEST_H
#define SO101_TEST_H

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static int test_failures;
static int test_count;
static int test_current_failed;

#define TEST(name) static void name(void)

#define RUN(name)                                                         \
	do {                                                              \
		test_current_failed = 0;                                  \
		test_count++;                                             \
		name();                                                   \
		printf("%s %s\n", test_current_failed ? "FAIL" : "ok  ", \
		       #name);                                            \
		if (test_current_failed)                                  \
			test_failures++;                                  \
	} while (0)

#define FAIL_AT(...)                                                  \
	do {                                                          \
		fprintf(stderr, "  %s:%d: ", __FILE__, __LINE__);     \
		fprintf(stderr, __VA_ARGS__);                         \
		fputc('\n', stderr);                                  \
		test_current_failed = 1;                              \
		return;                                               \
	} while (0)

#define CHECK(cond)                                    \
	do {                                           \
		if (!(cond))                           \
			FAIL_AT("check failed: %s", #cond); \
	} while (0)

#define CHECK_EQ_INT(a, b)                                                  \
	do {                                                                \
		long long va_ = (long long)(a), vb_ = (long long)(b);       \
		if (va_ != vb_)                                             \
			FAIL_AT("%s == %s: %lld != %lld", #a, #b, va_, vb_); \
	} while (0)

#define CHECK_NEAR(a, b, tol)                                             \
	do {                                                              \
		double va_ = (double)(a), vb_ = (double)(b);              \
		if (fabs(va_ - vb_) > (tol))                              \
			FAIL_AT("%s ~= %s: %g vs %g (tol %g)", #a, #b, va_, \
				vb_, (double)(tol));                      \
	} while (0)

#define CHECK_STR(a, b)                                                   \
	do {                                                              \
		const char *sa_ = (a), *sb_ = (b);                        \
		if (strcmp(sa_, sb_) != 0)                                \
			FAIL_AT("%s == %s:\n    got  \"%s\"\n    want \"%s\"", \
				#a, #b, sa_, sb_);                        \
	} while (0)

#define CHECK_MEM(a, b, n)                                              \
	do {                                                            \
		const unsigned char *ma_ = (const unsigned char *)(a);  \
		const unsigned char *mb_ = (const unsigned char *)(b);  \
		for (size_t i_ = 0; i_ < (size_t)(n); i_++)             \
			if (ma_[i_] != mb_[i_])                         \
				FAIL_AT("%s[%zu] = 0x%02X, want 0x%02X", \
					#a, i_, ma_[i_], mb_[i_]);      \
	} while (0)

static int test_report(void)
{
	printf("%d tests, %d failed\n", test_count, test_failures);
	return test_failures ? 1 : 0;
}

#endif /* SO101_TEST_H */
