// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cheetah sleep-domain handshakes. EH has a direct coherent link to NOCL0.
 * Its clock state must survive both a real collapse and a cancelled attempt.
 *
 * Register order from Samsung's GS201 flexpmu_cal_local_gs201.h, eh_save,
 * Copyright (c) 2021 Samsung Electronics Co., Ltd. The secure handoff uses
 * the runtime PM group in Google's exynos-pd_el3.c and gs201-pm-domains.dtsi.
 */
#include <linux/arm-smccc.h>
#include <linux/device.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>

#include "gs201-sleep.h"

#define GS201_SMC_PD_CONTEXT	0x82000410
#define GS201_TZPC_RUNTIME	2

#define EH_CONFIG		0x1c00
#define EH_TZPC			0x17010204
#define EH_CLK_OPTION		0x0800
#define EH_AUTO_GATE		BIT(24)
#define EH_DRCG			0x0104
#define EH_MEMCLK		0x0108

static const u16 eh_clocks[] = {
	0x1800, 0x1804, 0x1004, 0x0600, 0x0610, 0x3018, 0x301c, 0x3020,
	0x3024, 0x3028, 0x302c, 0x3030, 0x3034, 0x3038, 0x303c, 0x3040,
	0x3044, 0x3048, 0x304c, 0x3050, 0x3054, EH_CLK_OPTION,
};

struct gs201_eh {
	void __iomem *cmu;
	void __iomem *sysreg;
	u32 values[ARRAY_SIZE(eh_clocks)];
	u32 drcg;
	u32 memclk;
	bool saved;
};

int gs201_domain_switch(struct gs201_sleep *s, u32 domain, bool on)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(s->pmu, domain, BIT(0), on ? BIT(0) : 0);
	if (ret)
		return ret;
	return regmap_read_poll_timeout_atomic(s->pmu, GS101_SUBBLK_STATUS(domain),
					       val, !!(val & BIT(0)) == on, 10, 100000);
}

int gs201_domain_context(u32 tzpc, bool restore)
{
	struct arm_smccc_res res;

	arm_smccc_smc(GS201_SMC_PD_CONTEXT, restore, tzpc, GS201_TZPC_RUNTIME,
		      0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

int gs201_eh_init(struct gs201_sleep *s)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "google,eh");
	struct gs201_eh *eh;

	/* A future EH device must own its clocks, IOMMU and genpd itself. */
	if (np && of_device_is_available(np))
		return -EBUSY;

	eh = devm_kzalloc(s->dev, sizeof(*eh), GFP_KERNEL);
	if (!eh)
		return -ENOMEM;
	if (!devm_request_mem_region(s->dev, 0x17000000, SZ_16K, "gs201-eh-cmu") ||
	    !devm_request_mem_region(s->dev, 0x17020000, SZ_4K, "gs201-eh-sysreg"))
		return -EBUSY;
	eh->cmu = devm_ioremap(s->dev, 0x17000000, SZ_16K);
	eh->sysreg = devm_ioremap(s->dev, 0x17020000, SZ_4K);
	if (!eh->cmu || !eh->sysreg)
		return -ENOMEM;
	s->eh = eh;
	return 0;
}

int gs201_eh_down(struct gs201_sleep *s)
{
	struct gs201_eh *eh = s->eh;
	unsigned int i, cfg, state;
	int ret;

	gs201_mark(s, 0x180);
	ret = regmap_read(s->pmu, EH_CONFIG, &cfg);
	if (!ret)
		ret = regmap_read(s->pmu, GS101_SUBBLK_STATUS(EH_CONFIG), &state);
	if (ret)
		return ret;
	if ((cfg ^ state) & BIT(0))
		return -EBUSY;
	/* No accesses, including during resume, if we found it off. */
	if (!(state & BIT(0)))
		return 0;

	gs201_mark(s, 0x181);
	for (i = 0; i < ARRAY_SIZE(eh_clocks); i++)
		eh->values[i] = readl(eh->cmu + eh_clocks[i]);
	eh->drcg = readl(eh->sysreg + EH_DRCG);
	eh->memclk = readl(eh->sysreg + EH_MEMCLK);

	gs201_mark(s, 0x182);
	ret = gs201_domain_context(EH_TZPC, false);
	if (ret)
		return ret;
	eh->saved = true;
	writel(readl(eh->cmu + EH_CLK_OPTION) & ~EH_AUTO_GATE, eh->cmu + EH_CLK_OPTION);
	if (readl(eh->cmu + EH_CLK_OPTION) & EH_AUTO_GATE)
		return -EIO;

	gs201_mark(s, 0x183);
	return gs201_domain_switch(s, EH_CONFIG, false);
}

int gs201_eh_up(struct gs201_sleep *s)
{
	struct gs201_eh *eh = s->eh;
	unsigned int i;
	int ret;

	if (!eh->saved)
		return 0;
	gs201_mark(s, 0x190);
	ret = gs201_domain_switch(s, EH_CONFIG, true);
	if (ret)
		return ret;
	ret = gs201_domain_context(EH_TZPC, true);
	if (ret)
		return ret;

	gs201_mark(s, 0x191);
	for (i = 0; i < ARRAY_SIZE(eh_clocks); i++)
		if (readl(eh->cmu + eh_clocks[i]) != eh->values[i])
			writel(eh->values[i], eh->cmu + eh_clocks[i]);
	writel(eh->drcg, eh->sysreg + EH_DRCG);
	writel(eh->memclk, eh->sysreg + EH_MEMCLK);
	eh->saved = false;

	for (i = 0; i < ARRAY_SIZE(eh_clocks); i++)
		if (readl(eh->cmu + eh_clocks[i]) != eh->values[i])
			return -EIO;
	if (readl(eh->sysreg + EH_DRCG) != eh->drcg ||
	    readl(eh->sysreg + EH_MEMCLK) != eh->memclk)
		return -EIO;
	return 0;
}
