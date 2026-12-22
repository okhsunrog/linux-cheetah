// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google GS201 clock controllers inside power domains that Linux switches off
 *
 * Such a controller loses its registers with the power, and so does the block's bus configuration.
 * Both have to be back before any other device of the domain is used, so this driver works from
 * the domain's power notifiers: before the domain goes off, and right after it is on.
 *
 * Every domain that Linux switches needs this, even one without a user: genpd turns some on for a
 * moment when the system resumes, and the ACPM firmware hangs if it then finds the clock
 * controller in its reset state.
 *
 * That includes the block's S2MPUs, filters for physical addresses between a System MMU and the
 * bus. The bootloader leaves them off, but after a power cycle they are on and let nothing pass.
 *
 * The registers and their order are from Samsung's flexpmu_cal_local_gs201.h,
 * Copyright (c) 2021 Samsung Electronics Co., Ltd.
 */
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include <dt-bindings/clock/google,gs201.h>

#include "clk.h"

#define CONTROLLER_OPTION	0x0800
/* Has to be off when the power goes */
#define OPTION_AUTO_GATING	BIT(24)
#define S2MPU_CTRL0		0x0000
#define MAX_S2MPUS		5

/* The block's SYSREG, at this offset from its CMU unless the table has another one */
#define SYSREG_OFFSET		0x20000
#define BUS_COMPONENT_DRCG_EN	0x0104
#define MEMCLK			0x0108
#define BUS_COMPONENT_DRCG_EN1	0x010c

#define SMC_PROTECTION_SET	0x82002010
#define PROT_G3D		12

struct gs201_regs {
	u16 first;
	u16 last;
};

struct gs201_pd_cmu_info {
	struct samsung_cmu_info cmu;	/* no clocks if none is used from here */
	const struct gs201_regs *regs;	/* to restore, in this order */
	unsigned int nr_regs;
	u32 sysreg;			/* offset, if not SYSREG_OFFSET */
	bool drcg_en1;			/* BUS_COMPONENT_DRCG_EN1 exists */
	bool cores;			/* the GPU: its cores are in a second domain */
};

struct gs201_pd_cmu {
	const struct gs201_pd_cmu_info *info;
	void __iomem *base;
	void __iomem *sysreg;
	void __iomem *s2mpu[MAX_S2MPUS];
	unsigned int nr_s2mpus;
	struct notifier_block nb;
	struct notifier_block cores_nb;
	struct dev_pm_domain_list *domains;
	u32 *values;
	u32 drcg[2];
	u32 memclk;
	bool saved;
};

/* None of this is __initconst: the probe can be deferred until after init. */

/* BLK_BO: the AV1 decoder */
#define PLL_CON0_MUX_CLKCMU_BO_NOC_USER	0x0600
#define CLK_CON_DIV_DIV_CLK_BO_NOCP	0x1800

static const char * const mout_bo_noc_user_p[] = { "oscclk", "dout_cmu_bo_noc" };

static const struct samsung_mux_clock bo_mux_clks[] = {
	MUX(CLK_MOUT_BO_NOC_USER, "mout_bo_noc_user", mout_bo_noc_user_p,
	    PLL_CON0_MUX_CLKCMU_BO_NOC_USER, 4, 1),
};

static const struct samsung_div_clock bo_div_clks[] = {
	DIV(CLK_DOUT_BO_NOCP, "dout_bo_nocp", "mout_bo_noc_user",
	    CLK_CON_DIV_DIV_CLK_BO_NOCP, 0, 3),
};

/* Dividers and multiplexers, then the Q-channels (automatic gating) */
static const struct gs201_regs bo_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x3014, 0x3044 }, { 0x0800, 0x0800 },
};

static const struct gs201_pd_cmu_info bo_info = {
	.cmu = {
		.mux_clks	= bo_mux_clks,
		.nr_mux_clks	= ARRAY_SIZE(bo_mux_clks),
		.div_clks	= bo_div_clks,
		.nr_div_clks	= ARRAY_SIZE(bo_div_clks),
		.nr_clk_ids	= CLK_DOUT_BO_NOCP + 1,
	},
	.regs = bo_regs,
	.nr_regs = ARRAY_SIZE(bo_regs),
};

/* BLK_MFC: the H.264, HEVC, VP8 and VP9 codec */
#define PLL_CON0_MUX_CLKCMU_MFC_MFC_USER	0x0600
#define CLK_CON_DIV_DIV_CLK_MFC_NOCP		0x1800

static const char * const mout_mfc_mfc_user_p[] = { "oscclk", "dout_cmu_mfc_mfc" };

static const struct samsung_mux_clock mfc_mux_clks[] = {
	MUX(CLK_MOUT_MFC_MFC_USER, "mout_mfc_mfc_user", mout_mfc_mfc_user_p,
	    PLL_CON0_MUX_CLKCMU_MFC_MFC_USER, 4, 1),
};

static const struct samsung_div_clock mfc_div_clks[] = {
	DIV(CLK_DOUT_MFC_NOCP, "dout_mfc_nocp", "mout_mfc_mfc_user",
	    CLK_CON_DIV_DIV_CLK_MFC_NOCP, 0, 3),
};

static const struct gs201_regs mfc_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x3010, 0x301c }, { 0x3024, 0x3054 },
	{ 0x0800, 0x0800 },
};

static const struct gs201_pd_cmu_info mfc_info = {
	.cmu = {
		.mux_clks	= mfc_mux_clks,
		.nr_mux_clks	= ARRAY_SIZE(mfc_mux_clks),
		.div_clks	= mfc_div_clks,
		.nr_div_clks	= ARRAY_SIZE(mfc_div_clks),
		.nr_clk_ids	= CLK_DOUT_MFC_NOCP + 1,
	},
	.regs = mfc_regs,
	.nr_regs = ARRAY_SIZE(mfc_regs),
};

/* The camera: receivers (CSIS), then the image processing Linux does not use */
static const struct gs201_regs csis_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x3050, 0x30a8 }, { 0x30b0, 0x3100 },
	{ 0x3108, 0x3120 }, { 0x0800, 0x0800 },
};

static const struct gs201_regs pdp_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x0610, 0x0610 }, { 0x3050, 0x309c },
	{ 0x30a4, 0x30d8 }, { 0x0800, 0x0800 },
};

static const struct gs201_regs ipp_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x3040, 0x3080 }, { 0x3088, 0x3104 },
	{ 0x0800, 0x0800 },
};

static const struct gs201_regs g3aa_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x3024, 0x3044 }, { 0x304c, 0x3060 },
	{ 0x0800, 0x0800 },
};

static const struct gs201_regs itp_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x3018, 0x3034 }, { 0x303c, 0x304c },
	{ 0x0800, 0x0800 },
};

static const struct gs201_regs dns_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x3044, 0x3090 }, { 0x3098, 0x30bc },
	{ 0x0800, 0x0800 },
};

static const struct gs201_regs mcsc_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x0610, 0x0610 }, { 0x303c, 0x3080 },
	{ 0x3088, 0x30f4 }, { 0x0800, 0x0800 },
};

static const struct gs201_regs gdc_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x0610, 0x0610 }, { 0x0620, 0x0620 },
	{ 0x303c, 0x3088 }, { 0x3090, 0x3108 }, { 0x0800, 0x0800 },
};

static const struct gs201_regs tnr_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x3030, 0x305c }, { 0x3064, 0x30fc },
	{ 0x0800, 0x0800 },
};

/* The 2D engine, the TPU and the DSP of the camera and speech (AUR), none used by Linux */
static const struct gs201_regs g2d_regs[] = {
	{ 0x1800, 0x1800 }, { 0x0600, 0x0600 }, { 0x0610, 0x0610 }, { 0x3014, 0x3030 },
	{ 0x3038, 0x306c }, { 0x0800, 0x0800 },
};

static const struct gs201_regs tpu_regs[] = {
	{ 0x0000, 0x0000 }, { 0x0108, 0x0108 }, { 0x0110, 0x0110 }, { 0x1800, 0x1810 },
	{ 0x1000, 0x1004 }, { 0x0600, 0x0600 }, { 0x0610, 0x0610 }, { 0x0620, 0x0620 },
	{ 0x0630, 0x0630 }, { 0x010c, 0x010c }, { 0x0100, 0x0104 }, { 0x302c, 0x305c },
	{ 0x3068, 0x307c }, { 0x0800, 0x0800 },
};

static const struct gs201_regs aur_regs[] = {
	{ 0x0000, 0x0000 }, { 0x0108, 0x0108 }, { 0x0110, 0x0110 }, { 0x1800, 0x1810 },
	{ 0x1000, 0x1000 }, { 0x0600, 0x0600 }, { 0x0610, 0x0610 }, { 0x0620, 0x0620 },
	{ 0x010c, 0x010c }, { 0x0100, 0x0104 }, { 0x3028, 0x305c }, { 0x3064, 0x3084 },
	{ 0x0800, 0x0800 },
};

/* The GPU. The PLLs' settings go before the PLLs, whose rates the ACPM firmware sets. */
static const struct gs201_regs g3d_regs[] = {
	{ 0x1800, 0x1814 }, { 0x1000, 0x1008 }, { 0x0004, 0x0008 }, { 0x0104, 0x0104 },
	{ 0x0144, 0x0144 }, { 0x0108, 0x0108 }, { 0x0148, 0x0148 }, { 0x010c, 0x010c },
	{ 0x014c, 0x014c }, { 0x0100, 0x0100 }, { 0x0140, 0x0140 }, { 0x0600, 0x0600 },
	{ 0x0610, 0x0610 }, { 0x0620, 0x0620 }, { 0x0630, 0x0630 }, { 0x0640, 0x0640 },
	{ 0x0650, 0x0650 }, { 0x302c, 0x3074 }, { 0x0800, 0x0804 },
};

#define PD_INFO(_name, ...)					\
static const struct gs201_pd_cmu_info _name##_info = {		\
	.regs = _name##_regs,					\
	.nr_regs = ARRAY_SIZE(_name##_regs),			\
	__VA_ARGS__						\
}

PD_INFO(csis);
PD_INFO(pdp);
PD_INFO(ipp);
PD_INFO(g3aa);
PD_INFO(itp);
PD_INFO(dns);
PD_INFO(mcsc);
PD_INFO(gdc);
PD_INFO(tnr, .drcg_en1 = true);
PD_INFO(g2d);
PD_INFO(tpu);
PD_INFO(aur, .sysreg = 0x40000);
PD_INFO(g3d, .cores = true);

static int gs201_pd_protect_gpu(bool on)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SMC_PROTECTION_SET, 0, PROT_G3D, on, 0, 0, 0, 0, &res);
	return res.a0 ? -EIO : 0;
}

static int gs201_pd_cmu_save(struct gs201_pd_cmu *cmu)
{
	const struct gs201_regs *regs = cmu->info->regs;
	u32 *value = cmu->values;
	unsigned int i, reg;
	int ret;

	/* An S2MPU someone has set up would need more than its first register restored. */
	for (i = 0; i < cmu->nr_s2mpus; i++)
		if (readl(cmu->s2mpu[i] + S2MPU_CTRL0))
			return -EBUSY;

	if (cmu->info->cores) {
		ret = gs201_pd_protect_gpu(false);
		if (ret)
			return ret;
	}

	for (i = 0; i < cmu->info->nr_regs; i++)
		for (reg = regs[i].first; reg <= regs[i].last; reg += 4)
			*value++ = readl(cmu->base + reg);
	cmu->drcg[0] = readl(cmu->sysreg + BUS_COMPONENT_DRCG_EN);
	if (cmu->info->drcg_en1)
		cmu->drcg[1] = readl(cmu->sysreg + BUS_COMPONENT_DRCG_EN1);
	cmu->memclk = readl(cmu->sysreg + MEMCLK);
	cmu->saved = true;
	writel(readl(cmu->base + CONTROLLER_OPTION) & ~OPTION_AUTO_GATING,
	       cmu->base + CONTROLLER_OPTION);
	return 0;
}

static void gs201_pd_cmu_restore(struct gs201_pd_cmu *cmu)
{
	const struct gs201_regs *regs = cmu->info->regs;
	const u32 *value = cmu->values;
	unsigned int i, reg;

	if (!cmu->saved)
		return;
	for (i = 0; i < cmu->info->nr_regs; i++)
		for (reg = regs[i].first; reg <= regs[i].last; reg += 4, value++)
			if (readl(cmu->base + reg) != *value)
				writel(*value, cmu->base + reg);
	writel(cmu->drcg[0], cmu->sysreg + BUS_COMPONENT_DRCG_EN);
	if (cmu->info->drcg_en1)
		writel(cmu->drcg[1], cmu->sysreg + BUS_COMPONENT_DRCG_EN1);
	writel(cmu->memclk, cmu->sysreg + MEMCLK);
	for (i = 0; i < cmu->nr_s2mpus; i++) {
		writel(0, cmu->s2mpu[i] + S2MPU_CTRL0);
		/* It has to be open before the block's first DMA. */
		readl(cmu->s2mpu[i] + S2MPU_CTRL0);
	}
	cmu->saved = false;
}

static int gs201_pd_cmu_notify(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct gs201_pd_cmu *cmu = container_of(nb, struct gs201_pd_cmu, nb);

	switch (event) {
	case GENPD_NOTIFY_PRE_OFF:
		return notifier_from_errno(gs201_pd_cmu_save(cmu));
	case GENPD_NOTIFY_ON:
		gs201_pd_cmu_restore(cmu);
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

/* The cores go on after and off before the rest of the GPU. */
static int gs201_pd_cores_notify(struct notifier_block *nb, unsigned long event, void *unused)
{
	if (event != GENPD_NOTIFY_ON)
		return NOTIFY_DONE;
	if (gs201_pd_protect_gpu(true))
		pr_err("gs201-pd-cmu: the firmware refused to protect the GPU\n");
	return NOTIFY_OK;
}

static int gs201_pd_cmu_probe(struct platform_device *pdev)
{
	static const char * const g3d_domains[] = { "top", "cores" };
	const struct dev_pm_domain_attach_data attach = {
		.pd_names = g3d_domains,
		.num_pd_names = ARRAY_SIZE(g3d_domains),
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct device *dev = &pdev->dev;
	const struct gs201_pd_cmu_info *info = of_device_get_match_data(dev);
	struct samsung_clk_provider *ctx;
	struct gs201_pd_cmu *cmu;
	struct device *domain = dev;
	unsigned int i, nr_values = 0;
	struct resource *res;
	struct clk *bus;
	int ret;

	cmu = devm_kzalloc(dev, sizeof(*cmu), GFP_KERNEL);
	if (!cmu)
		return -ENOMEM;
	cmu->info = info;
	for (i = 0; i < info->nr_regs; i++)
		nr_values += (info->regs[i].last - info->regs[i].first) / 4 + 1;
	cmu->values = devm_kcalloc(dev, nr_values, sizeof(*cmu->values), GFP_KERNEL);
	if (!cmu->values)
		return -ENOMEM;
	cmu->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(cmu->base))
		return PTR_ERR(cmu->base);
	/* Not a resource of this device: other drivers use the SYSREG too. */
	cmu->sysreg = devm_ioremap(dev, res->start + (info->sysreg ?: SYSREG_OFFSET), SZ_4K);
	if (!cmu->sysreg)
		return -ENOMEM;
	/* The S2MPUs follow the clock controller. */
	while (cmu->nr_s2mpus < MAX_S2MPUS &&
	       platform_get_resource(pdev, IORESOURCE_MEM, 1 + cmu->nr_s2mpus)) {
		void __iomem *s2mpu = devm_platform_ioremap_resource(pdev, 1 + cmu->nr_s2mpus);

		if (IS_ERR(s2mpu))
			return PTR_ERR(s2mpu);
		cmu->s2mpu[cmu->nr_s2mpus++] = s2mpu;
	}

	/*
	 * The gate in CMU_TOP must not close when the last clock here is disabled: the block's
	 * registers are still accessed after that, by the firmware when it saves the D_TZPC.
	 */
	bus = devm_clk_get_optional_enabled(dev, "bus");
	if (IS_ERR(bus))
		return dev_err_probe(dev, PTR_ERR(bus), "no bus clock\n");

	if (info->cores) {
		ret = devm_pm_domain_attach_list(dev, &attach, &cmu->domains);
		if (ret < 0)
			return dev_err_probe(dev, ret, "no power domains\n");
		domain = cmu->domains->pd_devs[0];
		/* As after every power cycle */
		ret = gs201_pd_protect_gpu(true);
		if (ret)
			return dev_err_probe(dev, ret, "cannot protect the GPU\n");
	}
	platform_set_drvdata(pdev, cmu);

	/*
	 * On since boot, and genpd keeps it on until all of its users have probed. The clocks take
	 * their runtime PM references once this is enabled.
	 */
	pm_runtime_get_noresume(dev);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	cmu->nb.notifier_call = gs201_pd_cmu_notify;
	ret = dev_pm_genpd_add_notifier(domain, &cmu->nb);
	if (!ret && info->cores) {
		cmu->cores_nb.notifier_call = gs201_pd_cores_notify;
		ret = dev_pm_genpd_add_notifier(cmu->domains->pd_devs[1], &cmu->cores_nb);
	}
	if (ret) {
		dev_pm_genpd_remove_notifier(domain);
		pm_runtime_disable(dev);
		pm_runtime_put_noidle(dev);
		return dev_err_probe(dev, ret, "no notifications from the power domain\n");
	}

	if (info->cmu.nr_clk_ids) {
		ctx = samsung_clk_init(dev, cmu->base, info->cmu.nr_clk_ids);
		samsung_cmu_register_clocks(ctx, &info->cmu, dev->of_node);
		samsung_clk_of_add_provider(dev->of_node, ctx);
	}
	pm_runtime_put(dev);
	return 0;
}

/* The next kernel, after kexec, expects the block as the bootloader left it. */
static void gs201_pd_cmu_shutdown(struct platform_device *pdev)
{
	struct gs201_pd_cmu *cmu = platform_get_drvdata(pdev);
	unsigned int i;
	int ret = 0;

	if (cmu->domains)
		for (i = 0; i < cmu->domains->num_pds && ret >= 0; i++)
			ret = pm_runtime_resume_and_get(cmu->domains->pd_devs[i]);
	else
		ret = pm_runtime_resume_and_get(&pdev->dev);
	if (ret < 0)
		dev_err(&pdev->dev, "cannot power the block for the next kernel\n");
}

static const struct of_device_id gs201_pd_cmu_of_match[] = {
	{ .compatible = "google,gs201-cmu-aur", .data = &aur_info },
	{ .compatible = "google,gs201-cmu-bo", .data = &bo_info },
	{ .compatible = "google,gs201-cmu-csis", .data = &csis_info },
	{ .compatible = "google,gs201-cmu-dns", .data = &dns_info },
	{ .compatible = "google,gs201-cmu-g2d", .data = &g2d_info },
	{ .compatible = "google,gs201-cmu-g3aa", .data = &g3aa_info },
	{ .compatible = "google,gs201-cmu-g3d", .data = &g3d_info },
	{ .compatible = "google,gs201-cmu-gdc", .data = &gdc_info },
	{ .compatible = "google,gs201-cmu-ipp", .data = &ipp_info },
	{ .compatible = "google,gs201-cmu-itp", .data = &itp_info },
	{ .compatible = "google,gs201-cmu-mcsc", .data = &mcsc_info },
	{ .compatible = "google,gs201-cmu-mfc", .data = &mfc_info },
	{ .compatible = "google,gs201-cmu-pdp", .data = &pdp_info },
	{ .compatible = "google,gs201-cmu-tnr", .data = &tnr_info },
	{ .compatible = "google,gs201-cmu-tpu", .data = &tpu_info },
	{ }
};

static struct platform_driver gs201_pd_cmu_driver = {
	.driver = {
		.name = "gs201-pd-cmu",
		.of_match_table = gs201_pd_cmu_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = gs201_pd_cmu_probe,
	.shutdown = gs201_pd_cmu_shutdown,
};

static int __init gs201_pd_cmu_init(void)
{
	return platform_driver_register(&gs201_pd_cmu_driver);
}
core_initcall(gs201_pd_cmu_init);
