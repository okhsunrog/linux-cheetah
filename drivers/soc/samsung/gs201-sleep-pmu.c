// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cheetah PMU wake routing and last-CPU handshake. Values and order from
 * gs201.dtsi /exynos-pm and Samsung's flexpmu_cal_system_gs201.h
 * (Copyright (c) 2021 Samsung Electronics Co., Ltd.).
 */
#include <linux/bitfield.h>
#include <linux/mfd/syscon.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>
#include "gs201-sleep.h"

#define GS201_SLEEP_HINT		4
#define GS201_CPU0_INT_EN		0x1044
#define GS201_CPU0_WAKE			BIT(3)
#define GS201_WAKE_ENABLE		0x1001f0bf
#define GS201_WAKE2_ENABLE		0x1f0
#define GS201_MODEM_PHY			0x3ec0
#define GS201_WIFI_PHY			0x3ec4
#define GS201_UFS_PHY			0x3ec8
#define GS201_EINT_POWER		43
#define GS201_EINT_RESERVED		19
#define GS201_SYSTEM_REQUEST		BIT(14)
#define GS201_BID_ENABLE(group)		((group) * 0x100)
#define GS201_BID_PENDING(group)	(GS201_BID_ENABLE(group) + 8)
#define GS201_BID_CLEAR(group)		(GS201_BID_ENABLE(group) + 12)

static const u16 secondary_status[] = {
	0x1084, 0x1104, 0x1184, 0x1304, 0x1384, 0x1504, 0x1584,
	0x1404, 0x1604, /* mid and big clusters */
};

/* Clock cycles, in EXT_REGULATOR_MIF_DURATION .. TCXO_DURATION order. */
static const u32 wake_duration[] = {
	0x29e, 0xa0, 0xa0, 0xa0, 0xbe, 0xa0, 0x66c,
};

static int pmu_expect(struct gs201_sleep *s, u32 offset, u32 expected, u32 mask)
{
	u32 value;
	int ret;

	ret = regmap_read(s->pmu, offset, &value);
	if (ret)
		return ret;
	if ((expected ^ value) & mask) {
		s->wake.bad_reg = offset;
		s->wake.bad_value = value;
		return -EIO;
	}
	return 0;
}

static int pmu_set(struct gs201_sleep *s, u32 offset, u32 value, u32 mask)
{
	int ret;

	ret = regmap_write(s->pmu, offset, value);
	if (ret)
		return ret;
	return pmu_expect(s, offset, value, mask);
}

static int clear_pending(struct gs201_sleep *s, unsigned int group, u32 mask)
{
	u32 pending;
	int ret;

	ret = regmap_read(s->intr, GS201_BID_PENDING(group), &pending);
	if (ret)
		return ret;
	return regmap_write(s->intr, GS201_BID_CLEAR(group), pending & mask);
}

static void aoc_put(void *data)
{
	put_device(data);
}

int gs201_wake_init(struct gs201_sleep *s)
{
	struct device_node *np __free(device_node) = NULL;
	struct platform_device *pdev;
	struct resource res;
	int idx, ret;

	s->intr = syscon_regmap_lookup_by_compatible("google,gs201-pmu-intr-gen");
	if (IS_ERR(s->intr))
		return PTR_ERR(s->intr);

	np = of_find_compatible_node(NULL, NULL, "google,gs201-aoc");
	if (!np || !of_device_is_available(np))
		return 0;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -ENODEV;
	s->aoc = &pdev->dev;
	ret = devm_add_action_or_reset(s->dev, aoc_put, s->aoc);
	if (ret)
		return ret;

	/*
	 * Read only the request and its acknowledgment in the ALIVE block.
	 * BLK_AOC itself can be gated. Its registers must never be sampled here.
	 */
	idx = of_property_match_string(np, "reg-names", "aoc_req");
	if (idx < 0 || of_address_to_resource(np, idx, &res) ||
	    res.start != 0x181d0000 || resource_size(&res) < 0x44)
		return -EINVAL;
	s->aoc_req = devm_ioremap(s->dev, res.start, 0x44);
	return s->aoc_req ? 0 : -ENOMEM;
}

/* A boot with older modules must fail closed even if suspend was requested. */
int gs201_aoc_check(struct gs201_sleep *s, u32 requests)
{
	if (!s->aoc || !s->aoc->driver)
		return (requests & BIT(1)) ? -EBUSY : 0;
	if (!readl(s->aoc_req) || !readl(s->aoc_req + 0x40))
		return -EBUSY;
	return 0;
}

int gs201_check_hint(struct gs201_sleep *s)
{
	return pmu_expect(s, GS101_CPU_INFORM(0), GS201_SLEEP_HINT, U32_MAX);
}

/*
 * Pinctrl owns the three EINT masks and applies the drivers' wake votes
 * in late suspend. Do not overwrite them with a static list of GPIOs.
 */
int gs201_wake_check(struct gs201_sleep *s)
{
	struct gs201_wake *w = &s->wake;
	u32 value;
	unsigned int i;
	int ret;

	gs201_mark(s, 0x201);
	for (i = 0; i < ARRAY_SIZE(w->eint); i++) {
		ret = regmap_read(s->pmu, GS101_EINT_WAKEUP_MASK + i * 4, &w->eint[i]);
		if (ret)
			return ret;
	}
	if (!(w->eint[0] & BIT(GS201_EINT_RESERVED)) ||
	    (w->eint[1] & BIT(GS201_EINT_POWER - 32)))
		return -ENXIO;

	gs201_mark(s, 0x202);
	for (i = 0; i < ARRAY_SIZE(secondary_status); i++) {
		ret = pmu_expect(s, secondary_status[i], 0, BIT(0));
		if (ret)
			return ret;
	}
	ret = pmu_expect(s, GS201_MODEM_PHY, 0, BIT(0));
	if (ret)
		return ret;
	ret = pmu_expect(s, GS201_WIFI_PHY, 0, BIT(0));
	if (ret)
		return ret;
	ret = pmu_expect(s, GS201_UFS_PHY, 0, BIT(0));
	if (ret)
		return ret;

	gs201_mark(s, 0x203);
	ret = pmu_expect(s, GS101_TOP_INT_EN, 0, U32_MAX);
	if (ret)
		return ret;
	ret = pmu_expect(s, GS101_WAKEUP2_INT_EN, 0, U32_MAX);
	if (ret)
		return ret;
	ret = pmu_expect(s, GS101_CPU_INFORM(0), 0, U32_MAX);
	if (ret)
		return ret;
	ret = pmu_expect(s, GS201_CPU0_INT_EN, 0, GS201_CPU0_WAKE);
	if (ret)
		return ret;
	ret = regmap_read(s->intr, GS101_GRP2_INTR_BID_ENABLE, &value);
	if (ret || (value & BIT(0)))
		return ret ?: -EBUSY;

	gs201_mark(s, 0x204);
	for (i = 0; i < ARRAY_SIZE(wake_duration); i++) {
		ret = regmap_read(s->pmu, GS101_EXT_REGULATOR_MIF_DURATION + i * 4,
				  &w->original[i]);
		if (ret)
			return ret;
	}
	gs201_mark(s, 0x205);
	return gs201_read_wakeup(s);
}

int gs201_read_wakeup(struct gs201_sleep *s)
{
	int ret;

	ret = regmap_read(s->pmu, GS101_WAKEUP_STAT, &s->wake.status[0]);
	if (ret)
		return ret;
	return regmap_read(s->pmu, GS201_WAKEUP2_STAT, &s->wake.status[1]);
}

int gs201_wake_arm(struct gs201_sleep *s)
{
	struct gs201_wake *w = &s->wake;
	u32 value;
	unsigned int i;
	int ret;

	/* All actions after the first write are unwound even on readback failure. */
	BUILD_BUG_ON(ARRAY_SIZE(w->original) != ARRAY_SIZE(wake_duration));
	gs201_mark(s, 0x210);
	for (i = 0; i < ARRAY_SIZE(wake_duration); i++) {
		u32 reg = GS101_EXT_REGULATOR_MIF_DURATION + i * 4;
		u32 mask = reg == GS101_TCXO_DURATION ? GENMASK(19, 0) : U32_MAX;

		value = (w->original[i] & ~mask) | wake_duration[i];
		if (w->original[i] == value)
			continue;

		w->durations |= BIT(i);
		ret = pmu_set(s, reg, value, mask);
		if (ret)
			return ret;
	}

	gs201_mark(s, 0x211);
	w->routed = true;
	ret = regmap_write(s->pmu, GS101_WAKEUP_STAT, 0);
	if (ret)
		return ret;
	/* Cheetah's monitor may consume the AOC mailbox enable at bit 7. */
	ret = pmu_set(s, GS101_TOP_INT_EN, GS201_WAKE_ENABLE, U32_MAX ^ BIT(7));
	if (ret)
		return ret;
	ret = regmap_write(s->pmu, GS201_WAKEUP2_STAT, 0);
	if (ret)
		return ret;
	ret = pmu_set(s, GS101_WAKEUP2_INT_EN, GS201_WAKE2_ENABLE, U32_MAX);
	if (ret)
		return ret;

	gs201_mark(s, 0x212);
	w->hint = true;
	ret = pmu_set(s, GS101_CPU_INFORM(0), GS201_SLEEP_HINT, U32_MAX);
	if (ret)
		return ret;

	return 0;
}

int gs201_wake_enter(struct gs201_sleep *s)
{
	u32 val;
	int ret;

	gs201_mark(s, 0x220);
	s->wake.handshake = true;
	ret = regmap_set_bits(s->intr, GS101_GRP2_INTR_BID_ENABLE, BIT(0));
	if (ret)
		return ret;
	ret = clear_pending(s, 1, BIT(0));
	if (ret)
		return ret;
	ret = regmap_set_bits(s->pmu, GS201_CPU0_INT_EN, GS201_CPU0_WAKE);
	if (ret)
		return ret;
	ret = regmap_read(s->intr, GS101_GRP2_INTR_BID_ENABLE, &val);
	if (ret || !(val & BIT(0)))
		return ret ?: -EIO;
	ret = pmu_expect(s, GS201_CPU0_INT_EN, GS201_CPU0_WAKE, GS201_CPU0_WAKE);
	if (ret)
		return ret;
	gs201_mark(s, 0x221);
	return gs201_check_hint(s);
}

/* Complete every cleanup operation even if an earlier one failed. */
static void keep_error(int *rc, int ret)
{
	if (!*rc)
		*rc = ret;
}

int gs201_wake_disarm(struct gs201_sleep *s, bool collapsed)
{
	struct gs201_wake *w = &s->wake;
	int i, rc = 0;

	gs201_mark(s, 0x230);
	if (w->hint)
		keep_error(&rc, pmu_set(s, GS101_CPU_INFORM(0), 0, U32_MAX));
	if (w->routed) {
		keep_error(&rc, pmu_set(s, GS101_TOP_INT_EN, 0, U32_MAX));
		keep_error(&rc, pmu_set(s, GS101_WAKEUP2_INT_EN, 0, U32_MAX));
	}
	if (w->handshake) {
		keep_error(&rc, clear_pending(s, 27, U32_MAX));
		keep_error(&rc, clear_pending(s, 31, U32_MAX));
		keep_error(&rc, regmap_clear_bits(s->intr, GS101_GRP2_INTR_BID_ENABLE, BIT(0)));
		keep_error(&rc, clear_pending(s, collapsed ? 2 : 1, BIT(0)));
		keep_error(&rc, regmap_clear_bits(s->pmu, GS201_CPU0_INT_EN, GS201_CPU0_WAKE));
		keep_error(&rc, pmu_expect(s, GS201_CPU0_INT_EN, 0, GS201_CPU0_WAKE));
		if (!collapsed) {
			keep_error(&rc, regmap_clear_bits(s->pmu, GS101_SYSTEM_CTRL,
							 GS201_SYSTEM_REQUEST));
			keep_error(&rc, clear_pending(s, 4, BIT(0)));
		}
	}
	gs201_mark(s, 0x231);
	for (i = ARRAY_SIZE(wake_duration) - 1; i >= 0; i--) {
		if (w->durations & BIT(i))
			keep_error(&rc, pmu_set(s, GS101_EXT_REGULATOR_MIF_DURATION + i * 4,
					       w->original[i], U32_MAX));
	}
	return rc;
}
