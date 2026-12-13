// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cheetah sleep registers outside Linux clock and pinctrl ownership.
 *
 * GS201 PMUCAL register layout and ordering from Google's GS kernel
 * 057ab18a9cc0, cal-if/gs201/flexpmu_cal_{system,local}_gs201.h,
 * Copyright (c) 2021 Samsung Electronics Co., Ltd. The HSI/MISC context
 * requirements were also identified in the Pixel 7 Pro suspend work
 * in Cube-Oakley/omarchy-mobile.
 */
#include <linux/device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>
#include "gs201-sleep.h"

/*
 * Preserve PMUCAL order within and between CMUs. Of 341 candidates,
 * 169 already belong to samsung_clk_resume(). The diagnostic READ and
 * COND_READ entries in the vendor list are never restored.
 */
static const u32 extra_clocks[] = {
	0x18001800, 0x18001804, 0x18001808, 0x1800180c, 0x18001810, 0x18001814,
	0x18001000, 0x18001004, 0x11800600, 0x11800610, 0x18003000, 0x1800303c,
	0x18003040, 0x18003044, 0x18003048, 0x1800304c, 0x18003050, 0x18003054,
	0x18003058, 0x1800305c, 0x18003060, 0x18003064, 0x18003068, 0x1800306c,
	0x18003070, 0x18003074, 0x18003078, 0x1800307c, 0x18003080, 0x18003084,
	0x18003088, 0x1800308c, 0x18003090, 0x18003094, 0x18003098, 0x1800309c,
	0x180030a0, 0x180030a4, 0x180030a8, 0x180030ac, 0x180030b0, 0x180030b4,
	0x180030b8, 0x180030bc, 0x180030c0, 0x180030c4, 0x180030c8, 0x180030cc,
	0x180030d0, 0x180030d4, 0x180030d8, 0x180030dc, 0x180030e0, 0x180030e4,
	0x180030e8, 0x180030ec, 0x180030f0, 0x180030f4, 0x180030f8, 0x180030fc,
	0x18003100, 0x18003104, 0x18003108, 0x1800310c, 0x18003110, 0x18003114,
	0x18003118, 0x1800311c, 0x18003120, 0x18003124, 0x18003128, 0x1800312c,
	0x18003130, 0x11803000, 0x11803004, 0x11803018, 0x1180301c, 0x11803020,
	0x11803024, 0x11803028, 0x1180302c, 0x11803030, 0x11803034, 0x11803038,
	0x1180303c, 0x11803040, 0x11803044, 0x11803048, 0x1180304c, 0x11803050,
	0x11803054, 0x11803058, 0x1180305c, 0x11803060, 0x11803064, 0x11803068,
	0x1180306c, 0x11803070, 0x11803074, 0x11803078, 0x1180307c, 0x11803080,
	0x11803084, 0x11803088, 0x1180308c, 0x11803090, 0x11803094, 0x18000810,
	0x1e080810, 0x20c00810, 0x20c00814, 0x20c10810, 0x20c20810, 0x11800810,
	0x20800810, 0x20900810, 0x20a00810, 0x20b00810, 0x10010810, 0x10800810,
	0x10c00810, 0x18000800, 0x20c00800, 0x20c00804, 0x20c10800, 0x20c20800,
	0x11800800, 0x20800800, 0x20900800, 0x20a00800, 0x20b00800, 0x1e080850,
	0x20c00844, 0x20c00848, 0x20c00840, 0x20c10854, 0x20c10858, 0x20c10850,
	0x20c20854, 0x20c2085c, 0x20c20850, 0x20800850, 0x20900850, 0x20a00850,
	0x20b00850, 0x20c00834, 0x20c1083c, 0x20c2083c, 0x20c10834, 0x20c20834,
	0x20c10838, 0x20c20838, 0x20c10840, 0x20c20840, 0x20c10844, 0x20c20844,
	0x20c00838, 0x20c00830, 0x20c10830, 0x20c20830, 0x20c00824, 0x20c00820,
	0x20c10820, 0x20c20820, 0x27f00820, 0x20800820, 0x20900820, 0x20a00820,
	0x20b00820, 0x1cc00820, 0x25a00820, 0x1e000820,
};

/* Additional per-domain registers not covered by the clock driver. */
static const u32 local_regs[] = {
	0x11020104, 0x11020108,	/* HSI0 */
	0x14420104, 0x14420108,	/* HSI2. IOCC is restored by the UFS driver. */
	0x1c020104, 0x1c020108,	/* DPU */
	0x1c0b0140, 0x1c0b1140, 0x1c0b2140, 0x1c0b3140, 0x1c0b4140,
	0x1c0b5140, 0x1c0bc140, 0x1c0b0f14, 0x1c0b2f14, 0x1c0b4f14,
	0x1c220104, 0x1c220108,	/* DISP */
};

/* On a non-protected host, restore only CTRL0, never translation tables. */
static const u32 units[] = {
	0x11880000, 0x145e0000, 0x101e0000, 0x20c70000,
};

/* Bus clock gating in exit_sleep order. */
static const u32 drcg[] = {
	0x18020104, 0x20020104, 0x1e820104, 0x1f020104, 0x1e020104,
	0x1e02010c, 0x20c40104, 0x20c4010c, 0x27f20104, 0x11820104,
	0x14420104, 0x20820104, 0x20920104, 0x20a20104, 0x20b20104,
	0x10820104, 0x10c20104, 0x10030104,
};

/* NOCL0, NOCL1A, NOCL1B, NOCL2A reference clock change handshakes. */
static const u32 noc_ref[] = { 0x1e000840, 0x20000840, 0x1e800840, 0x1f000840 };

static const u32 dmc[] = {
	0x2084f23c, 0x2094f23c, 0x20a4f23c, 0x20b4f23c,
};

#define UFS_MISC	0x147011b4
#define TREX_NOCL1A	0x20512000
#define RELEASE_PADS	(BIT(7) | BIT(9) | GENMASK(14, 11))

/* Only touch a conditional region while its PMU status bit is high. */
struct gs201_region {
	u32 base;
	u16 status;
};

static const struct gs201_region regions[] = {
	{ 0x10010000 }, { 0x10030000 }, { 0x101e0000 },
	{ 0x10800000 }, { 0x10820000 }, { 0x10c00000 }, { 0x10c20000 },
	{ 0x11020000, 0x2084 }, { 0x11800000, 0x2104 },
	{ 0x11820000, 0x2104 }, { 0x11880000, 0x2104 },
	{ 0x14420000, 0x2184 }, { 0x145e0000, 0x2184 }, { 0x14700000, 0x2184 },
	{ 0x18000000 }, { 0x18020000 },
	{ 0x1c020000, 0x2204 }, { 0x1c0b0000, 0x2204 }, { 0x1c220000, 0x2284 },
	{ 0x1cc00000, 0x2904 }, { 0x1e000000, 0x1b84 }, { 0x1e020000, 0x1b84 },
	{ 0x20000000, 0x1b04 }, { 0x1e800000, 0x1a04 }, { 0x1f000000, 0x1a84 },
	{ 0x1e080000 }, { 0x1e820000, 0x1a04 }, { 0x1f020000, 0x1a84 },
	{ 0x20020000, 0x1b04 }, { 0x20510000, 0x1b04 },
	{ 0x20800000 }, { 0x20820000 }, { 0x20840000 },
	{ 0x20900000 }, { 0x20920000 }, { 0x20940000 },
	{ 0x20a00000 }, { 0x20a20000 }, { 0x20a40000 },
	{ 0x20b00000 }, { 0x20b20000 }, { 0x20b40000 },
	{ 0x20c00000 }, { 0x20c10000, 0x1404 }, { 0x20c20000, 0x1604 },
	{ 0x20c40000 }, { 0x20c70000 },
	{ 0x25a00000, 0x2984 }, { 0x27f00000, 0x1e04 }, { 0x27f20000, 0x1e04 },
};

struct gs201_reg {
	void __iomem *addr;
	unsigned int region;
	u32 value;
	u32 mask;
	bool valid;
};

struct gs201_context {
	void __iomem *base[ARRAY_SIZE(regions)];
	bool on[ARRAY_SIZE(regions)];
	struct gs201_reg clock[ARRAY_SIZE(extra_clocks)];
	struct gs201_reg local[ARRAY_SIZE(local_regs)];
	struct gs201_reg unit[ARRAY_SIZE(units)];
	struct gs201_reg bus[ARRAY_SIZE(drcg)];
	struct gs201_reg noc[ARRAY_SIZE(noc_ref)];
	struct gs201_reg memory[ARRAY_SIZE(dmc)];
	struct gs201_reg ufs;
	struct gs201_reg trex;
};

static int map_regs(struct gs201_context *c, struct gs201_reg *out, const u32 *list, size_t nr)
{
	unsigned int i, j;

	for (i = 0; i < nr; i++) {
		u32 addr = list[i];

		for (j = 0; j < ARRAY_SIZE(regions); j++)
			if (regions[j].base == (addr & GENMASK(31, 16)))
				break;
		if (j == ARRAY_SIZE(regions) || !IS_ALIGNED(addr, 4))
			return -EINVAL;
		out[i].addr = c->base[j] + (addr & 0xffff);
		out[i].region = j;
		switch (addr) {
		case 0x27f00820:	/* G3D, TPU and AUR SHORTSTOP */
		case 0x1cc00820:
		case 0x25a00820:
			out[i].mask = BIT(0);
			break;
		default:
			out[i].mask = U32_MAX;
			break;
		}
	}
	return 0;
}

int gs201_context_init(struct gs201_sleep *s)
{
	struct gs201_context *c;
	unsigned int i;
	int ret;

	c = devm_kzalloc(s->dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		c->base[i] = devm_ioremap(s->dev, regions[i].base, SZ_64K);
		if (!c->base[i])
			return -ENOMEM;
	}
	ret = map_regs(c, c->clock, extra_clocks, ARRAY_SIZE(extra_clocks));
	if (!ret)
		ret = map_regs(c, c->local, local_regs, ARRAY_SIZE(local_regs));
	if (!ret)
		ret = map_regs(c, c->unit, units, ARRAY_SIZE(units));
	if (!ret)
		ret = map_regs(c, c->bus, drcg, ARRAY_SIZE(drcg));
	if (!ret)
		ret = map_regs(c, c->noc, noc_ref, ARRAY_SIZE(noc_ref));
	if (!ret)
		ret = map_regs(c, c->memory, dmc, ARRAY_SIZE(dmc));
	if (!ret)
		ret = map_regs(c, &c->ufs, (u32[]){ UFS_MISC }, 1);
	if (!ret)
		ret = map_regs(c, &c->trex, (u32[]){ TREX_NOCL1A }, 1);
	if (ret)
		return ret;
	s->context = c;
	return 0;
}

static int read_domains(struct gs201_sleep *s)
{
	struct gs201_context *c = s->context;
	u32 value;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(regions); i++) {
		gs201_mark(s, 0x400 + i);
		if (!regions[i].status) {
			c->on[i] = true;
			continue;
		}
		ret = regmap_read(s->pmu, regions[i].status, &value);
		if (ret)
			return ret;
		c->on[i] = value & BIT(0);
	}
	if (!c->on[c->ufs.region] || !c->on[c->trex.region])
		return -EHOSTDOWN;
	return 0;
}

static unsigned int capture(struct gs201_sleep *s, struct gs201_reg *regs, size_t count,
			    u32 step)
{
	unsigned int i, saved = 0;

	for (i = 0; i < count; i++) {
		struct gs201_reg *r = regs + i;

		r->valid = s->context->on[r->region];
		if (!r->valid)
			continue;

		gs201_mark(s, step + i);
		r->value = readl(r->addr) & r->mask;
		saved++;
	}
	return saved;
}

int gs201_context_save(struct gs201_sleep *s)
{
	struct gs201_context *c = s->context;
	int ret;
	unsigned int i;

	s->saved = 0;
	s->changed = 0;
	s->saved_units = 0;
	ret = read_domains(s);
	if (ret)
		return ret;
	s->saved = capture(s, c->clock, ARRAY_SIZE(c->clock), 0x500);
	s->saved += capture(s, c->local, ARRAY_SIZE(c->local), 0x600);
	s->saved_units = capture(s, c->unit, ARRAY_SIZE(c->unit), 0x640);
	for (i = 0; i < ARRAY_SIZE(c->unit); i++)
		if (c->unit[i].valid && (c->unit[i].value & BIT(0)))
			return -EOPNOTSUPP;
	gs201_mark(s, 0x650);
	return 0;
}

static int restore(struct gs201_sleep *s, struct gs201_reg *regs, size_t count,
		   bool verify)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		struct gs201_reg *r = regs + i;
		u32 cur, value;

		if (!r->valid)
			continue;
		if (!s->context->on[r->region])
			return -EHOSTDOWN;
		cur = readl(r->addr);
		value = (cur & ~r->mask) | r->value;
		if (cur == value)
			continue;

		writel(value, r->addr);
		s->changed++;
		if (verify && readl(r->addr) != value)
			return -EIO;
	}
	return 0;
}

/*
 * pmucal_lpm_init sets up the interconnect before the first MIF power
 * transition. exit_sleep alone would only set DRCG after a successful
 * transition. Preserve the running system's policy across an abort.
 */
int gs201_bus_prepare(struct gs201_sleep *s)
{
	struct gs201_context *c = s->context;
	unsigned int i;
	u32 current_val;

	capture(s, c->noc, ARRAY_SIZE(noc_ref), 0x810);
	capture(s, c->bus, ARRAY_SIZE(drcg), 0x820);
	s->gating = true;
	for (i = 0; i < ARRAY_SIZE(noc_ref); i++) {
		struct gs201_reg *r = c->noc + i;

		if (!r->valid || (r->value & BIT(0)))
			continue;
		gs201_mark(s, 0x840 + i);
		writel(r->value | BIT(0), r->addr);
		if (!(readl(r->addr) & BIT(0)))
			return -EIO;
		s->noc_enabled |= BIT(i);
	}
	for (i = 0; i < ARRAY_SIZE(drcg); i++) {
		struct gs201_reg *r = c->bus + i;

		if (!r->valid)
			continue;

		gs201_mark(s, 0x850 + i);
		writel(U32_MAX, r->addr);
		current_val = readl(r->addr);
		if (current_val != r->value)
			s->bus_enabled |= BIT(i);
	}
	return 0;
}

int gs201_bus_finish(struct gs201_sleep *s)
{
	struct gs201_context *c = s->context;
	int ret;

	if (!s->gating)
		return 0;
	s->gating = false;
	gs201_mark(s, 0x870);
	ret = restore(s, c->bus, ARRAY_SIZE(drcg), true);
	if (ret)
		return ret;
	return restore(s, c->noc, ARRAY_SIZE(noc_ref), true);
}

int gs201_context_restore_units(struct gs201_sleep *s)
{
	struct gs201_context *c = s->context;
	int ret;

	ret = read_domains(s);
	if (ret)
		return ret;
	gs201_mark(s, 0x660);
	return restore(s, c->unit, ARRAY_SIZE(c->unit), true);
}

/* Power was lost. This sequence must never run for an early wakeup. */
int gs201_context_exit(struct gs201_sleep *s)
{
	struct gs201_context *c = s->context;
	unsigned int i;
	int ret;

	gs201_mark(s, 0x670);
	for (i = 0; i < ARRAY_SIZE(c->memory); i++) {
		void __iomem *reg = c->memory[i].addr;

		writel(readl(reg) & ~BIT(31), reg);
	}
	for (i = 0; i < ARRAY_SIZE(c->bus); i++)
		if (c->on[c->bus[i].region])
			writel(U32_MAX, c->bus[i].addr);
	writel(readl(c->ufs.addr) | BIT(8), c->ufs.addr);

	/* The caller restored GPIO configuration while the pads were latched. */
	gs201_mark(s, 0x671);
	ret = regmap_set_bits(s->pmu, GS101_TOP_OUT, RELEASE_PADS);
	if (ret)
		return ret;
	writel(0xf000, c->trex.addr);
	gs201_mark(s, 0x672);
	ret = restore(s, c->clock, ARRAY_SIZE(c->clock), false);
	if (ret)
		return ret;
	return restore(s, c->local, ARRAY_SIZE(c->local), false);
}
