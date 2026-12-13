// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cheetah G3D context at system sleep. The device driver has already
 * suspended GPU firmware, MMUs, clocks and devfreq. No runtime PM changes.
 *
 * Register order from Samsung GS201 flexpmu_cal_local_gs201.h, g3d_save,
 * Copyright (c) 2021 Samsung Electronics Co., Ltd. Secure context sequencing
 * follows Google's exynos-pd_el3.c and the GS201 G3D domain implementation
 * in Cube-Oakley/omarchy-mobile, devices/pixel7pro/kernel/display-v27.
 */
#include <linux/arm-smccc.h>
#include <linux/device.h>
#include <linux/iopoll.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>

#include "gs201-sleep.h"

#define G3D_TOP			0x1e00
#define G3D_CORES		0x2000
#define G3D_OPTION		0x0800
#define G3D_AUTO_GATE		BIT(24)
#define G3D_TZPC		0x27f10204
#define GS201_SMC_PD_CONTEXT	0x82000410
#define GS201_TZPC_RUNTIME	2
#define GS201_SMC_PROTECTION	0x82002010
#define GS201_PROT_G3D		12

static const u16 g3d_cmu[] = {
	0x1800, 0x1804, 0x1808, 0x180c, 0x1810, 0x1814, 0x1000, 0x1004,
	0x1008, 0x0004, 0x0008, 0x0104, 0x0144, 0x0108, 0x0148, 0x010c,
	0x014c, 0x0100, 0x0140, 0x0600, 0x0610, 0x0620, 0x0630, 0x0640,
	0x0650, 0x302c, 0x3030, 0x3034, 0x3038, 0x303c, 0x3040, 0x3044,
	0x3048, 0x304c, 0x3050, 0x3054, 0x3058, 0x305c, 0x3060, 0x3064,
	0x3068, 0x306c, 0x3070, 0x3074, 0x0800, 0x0804,
};

struct gs201_gpu {
	struct device *dev;
	void __iomem *cmu;
	void __iomem *sysreg;
	void __iomem *s2mpu;
	u32 saved[ARRAY_SIZE(g3d_cmu)];
	u32 drcg;
	u32 memclk;
	u32 ctrl0;
	u32 option;
	bool saved_valid;
	bool cores_off;
	bool top_off;
	bool context_saved;
	bool protection;
};

static void gpu_put(void *data)
{
	put_device(data);
}

int gs201_gpu_init(struct gs201_sleep *s)
{
	struct device_node *np __free(device_node) =
		of_find_compatible_node(NULL, NULL, "google,gs201-mali");
	struct platform_device *pdev;
	struct gs201_gpu *gpu;
	int ret;

	/* Stop here if a separate genpd provider owns the GPU. */
	if (!np || !of_device_is_available(np) || of_property_present(np, "power-domains"))
		return -ENODEV;

	gpu = devm_kzalloc(s->dev, sizeof(*gpu), GFP_KERNEL);
	if (!gpu)
		return -ENOMEM;
	pdev = of_find_device_by_node(np);
	if (!pdev)
		return -ENODEV;
	gpu->dev = &pdev->dev;
	ret = devm_add_action_or_reset(s->dev, gpu_put, gpu->dev);
	if (ret)
		return ret;

	gpu->cmu = devm_ioremap(s->dev, 0x27f00000, SZ_16K);
	gpu->sysreg = devm_ioremap(s->dev, 0x27f20000, SZ_4K);
	/* Only CTRL0 has to survive a power cycle. Never probe nearby words. */
	gpu->s2mpu = devm_ioremap(s->dev, 0x20080000, sizeof(u32));
	if (!gpu->cmu || !gpu->sysreg || !gpu->s2mpu)
		return -ENOMEM;
	s->gpu = gpu;
	return 0;
}

static int gpu_switch(struct gs201_sleep *s, u32 domain, bool on)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(s->pmu, domain, BIT(0), on ? BIT(0) : 0);
	if (ret)
		return ret;
	return regmap_read_poll_timeout_atomic(s->pmu, GS101_SUBBLK_STATUS(domain),
					       val, !!(val & BIT(0)) == on, 10, 100000);
}

static int gpu_context(bool restore)
{
	struct arm_smccc_res res;

	arm_smccc_smc(GS201_SMC_PD_CONTEXT, restore, G3D_TZPC, GS201_TZPC_RUNTIME,
		      0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

static int gpu_protect(struct gs201_gpu *gpu, bool enable)
{
	struct arm_smccc_res res;

	if (gpu->protection == enable)
		return 0;
	arm_smccc_smc(GS201_SMC_PROTECTION, 0, GS201_PROT_G3D, enable, 0, 0, 0, 0, &res);
	if (res.a0)
		return -EIO;
	gpu->protection = enable;
	return 0;
}

int gs201_gpu_save(struct gs201_sleep *s)
{
	struct gs201_gpu *gpu = s->gpu;
	unsigned int top, cores, i;
	int ret;

	gpu->saved_valid = false;
	if (!gpu->dev->driver || strcmp(gpu->dev->driver->name, "panthor") ||
	    (!pm_runtime_status_suspended(gpu->dev) && !gpu->dev->power.needs_force_resume))
		return -EBUSY;

	gs201_mark(s, 0x100);
	ret = regmap_read(s->pmu, GS101_SUBBLK_STATUS(G3D_TOP), &top);
	if (ret)
		return ret;
	ret = regmap_read(s->pmu, GS101_SUBBLK_STATUS(G3D_CORES), &cores);
	if (ret)
		return ret;
	if (!(top & cores & BIT(0)))
		return -EHOSTDOWN;

	gs201_mark(s, 0x101);
	gpu->ctrl0 = readl(gpu->s2mpu);
	/* This helper cannot recreate a translation table owned by a hypervisor. */
	if (gpu->ctrl0 & BIT(0))
		return -EOPNOTSUPP;

	gs201_mark(s, 0x102);
	for (i = 0; i < ARRAY_SIZE(g3d_cmu); i++)
		gpu->saved[i] = readl(gpu->cmu + g3d_cmu[i]);
	gpu->option = readl(gpu->cmu + G3D_OPTION);
	gpu->drcg = readl(gpu->sysreg + 0x104);
	gpu->memclk = readl(gpu->sysreg + 0x108);
	gpu->saved_valid = true;
	gs201_mark(s, 0x103);
	return 0;
}

int gs201_gpu_down(struct gs201_sleep *s)
{
	struct gs201_gpu *gpu = s->gpu;
	int ret;

	if (!gpu->saved_valid)
		return -EINVAL;

	/* Mark operations before a transition that could time out. */
	gs201_mark(s, 0x110);
	gpu->cores_off = true;
	ret = gpu_switch(s, G3D_CORES, false);
	if (ret)
		return ret;
	gs201_mark(s, 0x111);
	ret = gpu_protect(gpu, false);
	if (ret)
		return ret;
	gs201_mark(s, 0x112);
	ret = gpu_context(false);
	if (ret)
		return ret;
	gpu->context_saved = true;

	gs201_mark(s, 0x113);
	writel(gpu->option & ~G3D_AUTO_GATE, gpu->cmu + G3D_OPTION);
	gpu->top_off = true;
	ret = gpu_switch(s, G3D_TOP, false);
	if (!ret)
		gs201_mark(s, 0x114);
	return ret;
}

int gs201_gpu_up(struct gs201_sleep *s)
{
	struct gs201_gpu *gpu = s->gpu;
	unsigned int i;
	int ret;

	if (!gpu->saved_valid)
		return 0;
	if (gpu->top_off) {
		gs201_mark(s, 0x120);
		ret = gpu_switch(s, G3D_TOP, true);
		if (ret)
			return ret;
		gpu->top_off = false;
	}
	if (gpu->context_saved) {
		gs201_mark(s, 0x121);
		ret = gpu_context(true);
		if (ret)
			return ret;
		gs201_mark(s, 0x122);
		for (i = 0; i < ARRAY_SIZE(g3d_cmu); i++)
			writel(gpu->saved[i], gpu->cmu + g3d_cmu[i]);
		writel(gpu->drcg, gpu->sysreg + 0x104);
		writel(gpu->memclk, gpu->sysreg + 0x108);
		if (readl(gpu->s2mpu) != gpu->ctrl0) {
			writel(gpu->ctrl0, gpu->s2mpu);
			if (readl(gpu->s2mpu) != gpu->ctrl0)
				return -EIO;
		}
		gpu->context_saved = false;
	}
	if (gpu->cores_off) {
		gs201_mark(s, 0x123);
		ret = gpu_switch(s, G3D_CORES, true);
		if (ret)
			return ret;
		gs201_mark(s, 0x124);
		ret = gpu_protect(gpu, true);
		if (ret)
			return ret;
		gpu->cores_off = false;
	}
	gpu->saved_valid = false;
	gs201_mark(s, 0x125);
	return 0;
}
