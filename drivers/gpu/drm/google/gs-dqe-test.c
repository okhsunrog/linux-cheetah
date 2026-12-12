// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include "gs-dqe.h"

static void gs_dqe_scale_test(struct kunit *test)
{
	u32 x;

	KUNIT_EXPECT_EQ(test, gs_dqe_sample(0), 0U);
	KUNIT_EXPECT_EQ(test, gs_dqe_sample(0x8000), 2048U);
	KUNIT_EXPECT_EQ(test, gs_dqe_sample(0xffff), 4096U);
	for (x = 0; x <= 4096; x++)
		KUNIT_ASSERT_EQ(test, gs_dqe_sample(DIV_ROUND_CLOSEST(x * 65535, 4096)), x);
}

static void gs_dqe_pair_test(struct kunit *test)
{
	struct drm_color_lut lut[GS_DQE_POINTS] = {
		[0] = { .red = 65535, .blue = 32768 },
		[1] = { .green = 65535, .blue = 16384 },
		[64] = { .red = 65535 },
	};

	KUNIT_EXPECT_EQ(test, gs_dqe_pair(lut, 0, 0), 0x1000U);
	KUNIT_EXPECT_EQ(test, gs_dqe_pair(lut, 0, 1), 0x10000000U);
	KUNIT_EXPECT_EQ(test, gs_dqe_pair(lut, 0, 2), 0x04000800U);
	KUNIT_EXPECT_EQ(test, gs_dqe_pair(lut, 64, 0), 0x1000U);
}

static void gs_dqe_check_test(struct kunit *test)
{
	struct drm_color_lut lut[GS_DQE_POINTS] = {};
	struct drm_property_blob blob = { .length = sizeof(lut), .data = lut };

	KUNIT_EXPECT_EQ(test, gs_dqe_check_lut(NULL, true), 0);
	KUNIT_EXPECT_EQ(test, gs_dqe_check_lut(&blob, true), 0);
	lut[64].blue = 1;
	KUNIT_EXPECT_EQ(test, gs_dqe_check_lut(&blob, true), -EINVAL);
	KUNIT_EXPECT_EQ(test, gs_dqe_check_lut(&blob, false), 0);
	blob.length++;
	KUNIT_EXPECT_EQ(test, gs_dqe_check_lut(&blob, false), -EINVAL);
	blob.length -= 2;
	KUNIT_EXPECT_EQ(test, gs_dqe_check_lut(&blob, true), -EINVAL);
}

static void gs_dqe_formats_test(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, gs_dqe_10bit(DRM_FORMAT_XRGB2101010));
	KUNIT_EXPECT_TRUE(test, gs_dqe_10bit(DRM_FORMAT_ARGB2101010));
	KUNIT_EXPECT_FALSE(test, gs_dqe_10bit(DRM_FORMAT_XRGB8888));
	KUNIT_EXPECT_FALSE(test, gs_dqe_10bit(DRM_FORMAT_ABGR2101010));
}

static void gs_dqe_depth_test(struct kunit *test)
{
	/* XR24 boot, XR24 with a LUT, XR30/AR30, then park. */
	KUNIT_EXPECT_EQ(test, gs_dqe_io(0x80, false, false), 0x80U);
	KUNIT_EXPECT_EQ(test, gs_dqe_io(0x80, true, false), 0xc0U);
	KUNIT_EXPECT_EQ(test, gs_dqe_io(0x80, true, true), 0x41U);
	KUNIT_EXPECT_EQ(test, gs_dqe_io(0x80, false, true), 0x80U);
	KUNIT_EXPECT_EQ(test, GS_DMA_BGRA1010102, 16);
}

static void gs_cgc_test(struct kunit *test)
{
	struct drm_color_lut *lut;
	unsigned int i = GS_CGC_POINTS - 1;

	lut = kunit_kcalloc(test, GS_CGC_POINTS, sizeof(*lut), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, lut);
	lut[i].blue = 65535;
	KUNIT_EXPECT_EQ(test, i, 4912U);
	KUNIT_EXPECT_EQ(test, gs_dqe_pack(lut, GS_CGC_POINTS, i, 2), 4096U);
	KUNIT_EXPECT_EQ(test, gs_dqe_pack(lut, GS_CGC_POINTS, i, 1), 0U);
	KUNIT_EXPECT_EQ(test, GS_CGC_SHADOW | GS_DQE_SHADOW, 0x50000000UL);
}

static struct kunit_case gs_dqe_tests[] = {
	KUNIT_CASE(gs_cgc_test),
	KUNIT_CASE(gs_dqe_scale_test),
	KUNIT_CASE(gs_dqe_pair_test),
	KUNIT_CASE(gs_dqe_check_test),
	KUNIT_CASE(gs_dqe_formats_test),
	KUNIT_CASE(gs_dqe_depth_test),
	{}
};

static struct kunit_suite gs_dqe_suite = {
	.name = "gs-dqe",
	.test_cases = gs_dqe_tests,
};
kunit_test_suite(gs_dqe_suite);

MODULE_LICENSE("GPL");
