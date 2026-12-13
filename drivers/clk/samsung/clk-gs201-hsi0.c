// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GS201 HSI0 power management for Cheetah.
 *
 * The clock controller and its registers live on the island they serve.
 * Use clock runtime references as the ownership boundary. The last clock
 * may drop only after DWC3 has stopped DMA and isolated both PHYs. This
 * also keeps CCF operations from touching a powered-off register bank.
 *
 * The register order is from Samsung's GS201 flexpmu_cal_local_gs201.h,
 * Copyright (c) 2021 Samsung Electronics Co., Ltd. The secure handoff uses
 * the runtime PM group in Google's exynos-pd_el3.c and GS201 board DT.
 */
#include <linux/clk-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/iopoll.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>

#include "clk.h"
#include "clk-exynos-arm64.h"
#include "clk-gs201-hsi0.h"

#define HSI0_CFG		GS101_SUBBBLK_OFFSET_HSI0
#define HSI0_STAT		GS101_SUBBLK_STATUS(HSI0_CFG)
#define HSI0_TZPC		0x11010204
#define HSI0_PM_CONTEXT		0x82000410
#define HSI0_RUNTIME_GROUP	2
#define HSI0_CMU_OPTION		0x0800
#define HSI0_AUTO_GATE		BIT(24)
#define HSI0_PLL_SEL		0x0140
#define HSI0_PLL_MUX		BIT(4)
#define HSI0_PLL_CTL		0x014c
#define HSI0_PLL_ENABLE		BIT(31)
#define HSI0_PLL_LOCKED		BIT(29)
#define HSI0_SYSREG		0x11020000
#define HSI0_DRCG		0x104
#define HSI0_MEMCLK		0x108
#define HSI0_S2MPU_CTRL0	0x11070000

/* Restore the PLL controls before switching the mux back to the PLL. */
static const u16 hsi0_cal_offsets[] = {
	0x0004, 0x0148, 0x0150, 0x1800, 0x1804, 0x1808, 0x1000, 0x1004,
	0x1008, 0x0600, 0x0610, 0x0620, 0x0630, 0x0640, 0x0650, 0x0660,
	0x014c, 0x0140, 0x0144,
	0x3034, 0x3038, 0x303c, 0x3040, 0x3044, 0x3048, 0x304c, 0x3050,
	0x3054, 0x3058, 0x305c, 0x3060, 0x3064, 0x3068, 0x306c, 0x3070,
	0x3074, 0x3078, 0x307c, 0x3080, 0x3084, 0x3088, 0x308c, 0x3090,
	0x3094, 0x3098, 0x309c, 0x30a0, 0x30a4, 0x30a8, 0x30ac, 0x0800,
};

struct gs201_hsi0 {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *cmu;
	void __iomem *sysreg;
	void __iomem *s2mpu;
	struct regulator *vdd;
	struct regulator *pll;
	u32 values[ARRAY_SIZE(hsi0_cal_offsets)];
	u32 drcg;
	u32 memclk;
	u32 ctrl0;
	bool saved;
	bool pll_on;
	bool vdd_on;
	bool veto;
};

static int hsi0_switch(struct gs201_hsi0 *h, bool on)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(h->pmu, HSI0_CFG, BIT(0), on ? BIT(0) : 0);
	if (ret)
		return ret;
	return regmap_read_poll_timeout(h->pmu, HSI0_STAT, val,
					!!(val & BIT(0)) == on, 10, 100000);
}

static int hsi0_tz(bool restore)
{
	struct arm_smccc_res res;

	arm_smccc_smc(HSI0_PM_CONTEXT, restore, HSI0_TZPC, HSI0_RUNTIME_GROUP, 0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

static int hsi0_get_supplies(struct gs201_hsi0 *h)
{
	int ret;

	if (!h->vdd_on) {
		ret = regulator_enable(h->vdd);
		if (ret)
			return ret;
		h->vdd_on = true;
	}
	if (!h->pll_on) {
		ret = regulator_enable(h->pll);
		if (ret)
			return ret;
		h->pll_on = true;
	}
	return 0;
}

static void hsi0_put_supplies(struct gs201_hsi0 *h)
{
	int ret;

	/* Keep failed votes accounted for. A later wake must not double vote. */
	if (h->pll_on) {
		ret = regulator_disable(h->pll);
		if (ret) {
			dev_err(h->dev, "USB PLL supply release failed: %d\n", ret);
			return;
		}
		h->pll_on = false;
	}
	if (h->vdd_on) {
		ret = regulator_disable(h->vdd);
		if (ret) {
			dev_err(h->dev, "HSI0 supply release failed: %d\n", ret);
			return;
		}
		h->vdd_on = false;
	}
}

static int gs201_hsi0_restore(struct gs201_hsi0 *h)
{
	u32 val;
	int ret;
	unsigned int i;

	if (!h->saved || h->ctrl0)
		return -EACCES;
	ret = hsi0_get_supplies(h);
	if (ret)
		return ret;
	ret = hsi0_switch(h, true);
	if (ret)
		return ret;
	ret = hsi0_tz(true);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(hsi0_cal_offsets); i++) {
		void __iomem *reg = h->cmu + hsi0_cal_offsets[i];

		if (readl(reg) != h->values[i])
			writel(h->values[i], reg);
		if (hsi0_cal_offsets[i] == HSI0_PLL_CTL && (h->values[i] & HSI0_PLL_ENABLE)) {
			ret = readl_poll_timeout(reg, val, val & HSI0_PLL_LOCKED, 5, 5000);
			if (ret)
				return ret;
		}
	}
	writel(h->drcg, h->sysreg + HSI0_DRCG);
	writel(h->memclk, h->sysreg + HSI0_MEMCLK);
	if (readl(h->sysreg + HSI0_DRCG) != h->drcg || readl(h->sysreg + HSI0_MEMCLK) != h->memclk)
		return -EIO;
	/*
	 * Only replay the native context captured while both PHYs were
	 * isolated. A managed S2MPU vetoes suspend before the first write.
	 * As with gs201_gpu_up(), do this before allowing any DMA.
	 */
	if (readl(h->s2mpu) != h->ctrl0) {
		if (h->ctrl0 || !h->saved)
			return -EACCES;
		writel(h->ctrl0, h->s2mpu);
		if (readl(h->s2mpu) != h->ctrl0)
			return -EIO;
	}
	h->saved = false;
	return 0;
}

static int gs201_hsi0_suspend(struct device *dev)
{
	struct gs201_hsi0 *h = dev_get_drvdata(dev);
	unsigned int i, val;
	int ret;

	if (!h)
		return 0;
	if (h->veto)
		return -EBUSY;
	if (regmap_read(h->pmu, HSI0_CFG, &val) || !(val & BIT(0)) ||
	    regmap_read(h->pmu, HSI0_STAT, &val) || !(val & BIT(0)))
		return -EBUSY;
	if (regmap_read(h->pmu, GS101_PHY_CTRL_USB20, &val) || (val & EXYNOS4_PHY_ENABLE) ||
	    regmap_read(h->pmu, GS101_PHY_CTRL_USBDP, &val) || (val & EXYNOS4_PHY_ENABLE))
		return -EBUSY;
	h->ctrl0 = readl(h->s2mpu);
	if (h->ctrl0)
		return -EBUSY;
	for (i = 0; i < ARRAY_SIZE(hsi0_cal_offsets); i++)
		h->values[i] = readl(h->cmu + hsi0_cal_offsets[i]);
	h->drcg = readl(h->sysreg + HSI0_DRCG);
	h->memclk = readl(h->sysreg + HSI0_MEMCLK);

	ret = hsi0_tz(false);
	if (ret) {
		dev_err(dev, "HSI0 context save failed: %d\n", ret);
		h->veto = true;
		return -EBUSY;
	}
	h->saved = true;
	writel(readl(h->cmu + HSI0_CMU_OPTION) & ~HSI0_AUTO_GATE,
	       h->cmu + HSI0_CMU_OPTION);
	writel(readl(h->cmu + HSI0_PLL_SEL) & ~HSI0_PLL_MUX, h->cmu + HSI0_PLL_SEL);
	readl(h->cmu + HSI0_PLL_SEL);
	ret = hsi0_switch(h, false);
	if (ret) {
		h->veto = true;
		dev_err(dev, "HSI0 refused collapse: %d\n", ret);
		if (!gs201_hsi0_restore(h))
			return -EBUSY;
		/* Preserve suspended status until restore has succeeded. */
		return 0;
	}
	hsi0_put_supplies(h);
	dev_dbg(dev, "HSI0 suspended\n");
	return 0;
}

static int gs201_hsi0_resume(struct device *dev)
{
	struct gs201_hsi0 *h = dev_get_drvdata(dev);
	int ret;

	if (!h || !h->saved)
		return 0;
	ret = gs201_hsi0_restore(h);
	if (ret)
		dev_err(dev, "HSI0 restore failed: %d\n", ret);
	else
		dev_dbg(dev, "HSI0 resumed\n");
	return ret;
}

static int gs201_hsi0_sleep(struct device *dev)
{
	return dev_get_drvdata(dev) ? pm_runtime_force_suspend(dev) : 0;
}

static int gs201_hsi0_wake(struct device *dev)
{
	return dev_get_drvdata(dev) ? pm_runtime_force_resume(dev) : 0;
}

void gs201_cmu_shutdown(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;

	if (dev_get_drvdata(dev) && pm_runtime_resume_and_get(dev) < 0)
		dev_err(dev, "HSI0 resume at shutdown failed\n");
}

const struct dev_pm_ops gs201_cmu_pm_ops = {
	SET_RUNTIME_PM_OPS(gs201_hsi0_suspend, gs201_hsi0_resume, NULL)
	SET_LATE_SYSTEM_SLEEP_PM_OPS(gs201_hsi0_sleep, gs201_hsi0_wake)
};

int __init gs201_hsi0_probe(struct platform_device *pdev,
				  const struct samsung_cmu_info *cmu)
{
	struct device *dev = &pdev->dev;
	struct samsung_cmu_info info = *cmu;
	struct samsung_gate_clock *gates;
	struct samsung_clk_provider *ctx;
	struct gs201_hsi0 *h;
	struct clk *bus;
	unsigned int val, i;
	int ret;

	h = devm_kzalloc(dev, sizeof(*h), GFP_KERNEL);
	if (!h)
		return -ENOMEM;
	h->dev = dev;
	h->pmu = exynos_get_pmu_regmap();
	if (IS_ERR(h->pmu))
		return dev_err_probe(dev, PTR_ERR(h->pmu), "PMU unavailable\n");
	h->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(h->vdd))
		return dev_err_probe(dev, PTR_ERR(h->vdd), "HSI0 supply\n");
	h->pll = devm_regulator_get(dev, "pll");
	if (IS_ERR(h->pll))
		return dev_err_probe(dev, PTR_ERR(h->pll), "USB PLL supply\n");
	bus = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(bus))
		return dev_err_probe(dev, PTR_ERR(bus), "bus\n");
	h->cmu = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(h->cmu))
		return PTR_ERR(h->cmu);
	h->sysreg = devm_ioremap(dev, HSI0_SYSREG, SZ_4K);
	h->s2mpu = devm_ioremap(dev, HSI0_S2MPU_CTRL0, sizeof(u32));
	if (!h->sysreg || !h->s2mpu)
		return -ENOMEM;
	gates = devm_kmemdup(dev, cmu->gate_clks, sizeof(*gates) * cmu->nr_gate_clks, GFP_KERNEL);
	if (!gates)
		return -ENOMEM;
	for (i = 0; i < cmu->nr_gate_clks; i++) {
		if (gates[i].flags & CLK_IS_CRITICAL) {
			gates[i].flags &= ~CLK_IS_CRITICAL;
			gates[i].flags |= CLK_IGNORE_UNUSED;
		}
	}
	info.gate_clks = gates;
	ret = regmap_read(h->pmu, HSI0_STAT, &val);
	if (ret || !(val & BIT(0)))
		return dev_err_probe(dev, ret ?: -ENODEV, "HSI0 initially off\n");
	ret = hsi0_get_supplies(h);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, h);
	exynos_arm64_init_clocks(dev->of_node, &info);
	ctx = samsung_clk_init(dev, h->cmu, info.nr_clk_ids);
	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	samsung_cmu_register_clocks(ctx, &info, dev->of_node);
	samsung_clk_of_add_provider(dev->of_node, ctx);
	dev_info(dev, "HSI0 clock runtime PM enabled\n");
	pm_runtime_put_sync(dev);
	return 0;
}
