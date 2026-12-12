// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include "gs-wake.h"

static void sample(struct gs_wake_history *h, enum gs_wake_event event, int value)
{
	gs_wake_append(h, &(struct gs_wake_sample) { .event = event, .value = value });
}

static void gs_wake_window_test(struct kunit *test)
{
	struct gs_wake_history *h = kunit_kzalloc(test, sizeof(*h), GFP_KERNEL);
	const struct gs_wake_cycle *c;

	KUNIT_ASSERT_NOT_NULL(test, h);
	sample(h, GS_WAKE_TX, 3);
	KUNIT_EXPECT_EQ(test, h->number, 0);
	sample(h, GS_WAKE_SLEEP, 60);
	sample(h, GS_WAKE_ASLEEP, 0);
	sample(h, GS_WAKE_PREPARE, 0);
	sample(h, GS_WAKE_TX, 4);
	sample(h, GS_WAKE_PREPARED, 0);
	sample(h, GS_WAKE_BLACK, 60);
	sample(h, GS_WAKE_START, 100);
	sample(h, GS_WAKE_LATCH, 0);
	sample(h, GS_WAKE_DONE, 100);
	sample(h, GS_WAKE_WAIT, 0);
	sample(h, GS_WAKE_ENABLE, 0);
	sample(h, GS_WAKE_TX, -ETIMEDOUT);
	sample(h, GS_WAKE_ENABLED, 0);
	sample(h, GS_WAKE_TX, 5);
	sample(h, GS_WAKE_PLANE, 1);
	c = gs_wake_cycle(h, 1);
	KUNIT_ASSERT_EQ(test, c->count, 14);
	KUNIT_EXPECT_EQ(test, c->samples[11].value, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, c->samples[13].event, GS_WAKE_PLANE);
	KUNIT_EXPECT_FALSE(test, h->recording);
}

static void gs_wake_failed_prepare_test(struct kunit *test)
{
	struct gs_wake_history *h = kunit_kzalloc(test, sizeof(*h), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, h);
	sample(h, GS_WAKE_SLEEP, 60);
	sample(h, GS_WAKE_PREPARED, -EIO);
	sample(h, GS_WAKE_TX, 4);
	KUNIT_EXPECT_EQ(test, gs_wake_cycle(h, 1)->count, 2);
	sample(h, GS_WAKE_SLEEP, 60);
	KUNIT_EXPECT_TRUE(test, h->recording);
	sample(h, GS_WAKE_ASLEEP, -EIO);
	KUNIT_EXPECT_FALSE(test, h->recording);
	KUNIT_EXPECT_EQ(test, gs_wake_cycle(h, 1)->samples[1].value, -EIO);
}

static void gs_wake_wrap_test(struct kunit *test)
{
	struct gs_wake_history *h = kunit_kzalloc(test, sizeof(*h), GFP_KERNEL);
	const struct gs_wake_cycle *c;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, h);
	sample(h, GS_WAKE_SLEEP, 60);
	c = gs_wake_cycle(h, 1);
	for (i = 0; i < ARRAY_SIZE(c->samples); i++)
		sample(h, GS_WAKE_TX, i);
	sample(h, GS_WAKE_ENABLED, 0);
	KUNIT_EXPECT_EQ(test, c->count, ARRAY_SIZE(c->samples));
	KUNIT_EXPECT_EQ(test, c->dropped, 2);
	KUNIT_EXPECT_EQ(test, c->samples[0].event, GS_WAKE_SLEEP);
	KUNIT_EXPECT_FALSE(test, h->recording);
	for (i = 0; i < ARRAY_SIZE(h->cycles); i++)
		sample(h, GS_WAKE_SLEEP, i);
	KUNIT_EXPECT_EQ(test, c->count, 1);
	KUNIT_EXPECT_EQ(test, c->dropped, 0);
	KUNIT_EXPECT_EQ(test, c->samples[0].value, i - 1);
	KUNIT_EXPECT_EQ(test, gs_wake_cycle(h, 2)->samples[0].value, 0);
}

static void gs_wake_packet_test(struct kunit *test)
{
	const u8 dbv[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, 0x03, 0x99 };
	const u8 pixel[] = { MIPI_DCS_WRITE_MEMORY_START, 1, 2 };
	const u8 data[] = { 0xb9, 1, 2, 3, 4, 5, 6, 7 };
	struct gs_wake_sample s = {};

	KUNIT_EXPECT_FALSE(test, gs_wake_packet(&s, MIPI_DSI_DCS_LONG_WRITE, NULL, 0));
	KUNIT_EXPECT_FALSE(test, gs_wake_packet(&s, MIPI_DSI_DCS_READ, dbv, 1));
	KUNIT_EXPECT_FALSE(test, gs_wake_packet(&s, MIPI_DSI_DCS_LONG_WRITE, pixel, 3));
	KUNIT_ASSERT_TRUE(test, gs_wake_packet(&s, MIPI_DSI_DCS_LONG_WRITE, dbv, 3));
	KUNIT_EXPECT_EQ(test, s.len, 3);
	KUNIT_EXPECT_MEMEQ(test, s.bytes, dbv, 3);
	KUNIT_ASSERT_TRUE(test, gs_wake_packet(&s, MIPI_DSI_DCS_LONG_WRITE, data, 8));
	KUNIT_EXPECT_EQ(test, s.len, sizeof(s.bytes));
	KUNIT_EXPECT_MEMEQ(test, s.bytes, data, sizeof(s.bytes));
	KUNIT_ASSERT_TRUE(test, gs_wake_packet(&s, MIPI_DSI_PICTURE_PARAMETER_SET, data, 8));
	KUNIT_EXPECT_EQ(test, s.len, 0);
}

static struct kunit_case gs_wake_tests[] = {
	KUNIT_CASE(gs_wake_packet_test),
	KUNIT_CASE(gs_wake_window_test),
	KUNIT_CASE(gs_wake_failed_prepare_test),
	KUNIT_CASE(gs_wake_wrap_test),
	{}
};

static struct kunit_suite gs_wake_suite = {
	.name = "gs-wake",
	.test_cases = gs_wake_tests,
};

kunit_test_suite(gs_wake_suite);

MODULE_LICENSE("GPL");
