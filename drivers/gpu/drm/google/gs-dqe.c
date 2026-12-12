// SPDX-License-Identifier: GPL-2.0-only
/* GS201 DQE0. Offsets include the DQE_V3 adjustments from Google's
 * cal_common/dqe_cal.h on top of cal_9845/regs-dqe.h.
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <drm/drm_crtc.h>

#include "gs-dqe.h"

#define GLOBAL_CON		0x0020
#define GLOBAL_TEN_BPC		BIT(20)
#define DATA_PATH		0x0200
#define PATH_DQE		BIT(13)
#define PATH_DITHER		BIT(12)
#define DPP_IO			0x0038
#define IMG_SIZE		0x0004
#define FRAME_SIZE		0x0008
#define FRAME_PIXELS		0x000c
#define PARTIAL_START		0x0010
#define PARTIAL_CON		0x0014
#define GAMMA_MATRIX		0x1400
#define LINEAR_MATRIX		0x1c00
#define CGC_CON			0x2000
#define CGC_DITHER		0x2800
#define CGC_LUT(c)		(0x4000 + (c) * 0x4000)
#define CGC_END			(CGC_LUT(2) + DIV_ROUND_UP(GS_CGC_POINTS, 2) * 4)
#define DEGAMMA			0x1800
#define REGAMMA			0x2400
#define LUT_STRIDE		0x0084
#define DISP_DITHER		0x2c00
/* Temporal dither, frame offset 0, tables B/A/B (cheetah golden profile). */
#define DITHER_10_TO_8		(BIT(7) | BIT(5) | BIT(2) | BIT(0))

static unsigned int dqe;
module_param(dqe, uint, 0444);
MODULE_PARM_DESC(dqe, "GS201: 0 off (default), 1 log boot state, 2 KMS color, 3 also 10-bit scanout");

bool gs_dqe_requested(void)
{
	return dqe != GS_DQE_OFF;
}

static void __iomem *gs_map(struct platform_device *pdev, const char *name, u32 size)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	/* The original cheetah boot DT names only DECON0 and DMA0. Accept
	 * precisely that layout until the boot image carries the new DT.
	 */
	static struct resource color = DEFINE_RES_MEM(0x1c2a0000, 0xf000);
	static struct resource dpp = DEFINE_RES_MEM(0x1c0d0000, 0x1000);

	if (!res && of_machine_is_compatible("google,gs201-cheetah") &&
	    !platform_get_resource(pdev, IORESOURCE_MEM, 2)) {
		struct resource *main = platform_get_resource_byname(pdev, IORESOURCE_MEM, "main");
		struct resource *dma = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dma");

		if (main && dma && main->start == 0x1c240000 && dma->start == 0x1c0b0000 &&
		    resource_size(main) == 0x6000 && resource_size(dma) == 0x1000) {
			dev_info_once(&pdev->dev, "using legacy cheetah DQE0 resources\n");
			res = !strcmp(name, "dqe") ? &color : &dpp;
		}
	}
	if (!res || resource_size(res) < size)
		return ERR_PTR(-EINVAL);

	return devm_ioremap_resource(&pdev->dev, res);
}

int gs_dqe_probe(struct platform_device *pdev, struct gs_dqe *q, void __iomem *decon)
{
	static const u32 controls[] = {
		0x0400, 0x0800, 0x1400, DEGAMMA, 0x1c00, 0x2000, REGAMMA, 0x2800, DISP_DITHER
	};
	struct device *dev = &pdev->dev;
	u32 path, global, val;
	bool busy;

	if (dqe > GS_DQE_10BIT)
		return -EINVAL;

	q->regs = gs_map(pdev, "dqe", CGC_END);
	if (IS_ERR(q->regs))
		return dev_err_probe(dev, PTR_ERR(q->regs), "DQE0 registers\n");
	q->dpp = gs_map(pdev, "dpp", DPP_IO + 4);
	if (IS_ERR(q->dpp))
		return dev_err_probe(dev, PTR_ERR(q->dpp), "DPP0 registers\n");

	q->decon = decon;
	path = readl(decon + DATA_PATH);
	global = readl(decon + GLOBAL_CON);
	q->boot_io = readl(q->dpp + DPP_IO);
	dev_info(dev, "DQE0: path=%#x global=%#x DPP0 IO=%#x\n", path, global, q->boot_io);
	busy = (path & (PATH_DQE | PATH_DITHER)) || (global & GLOBAL_TEN_BPC) ||
	       (q->boot_io & (GS_DPP_TEN_BPC | GS_DPP_FORMAT));
	for (unsigned int i = 0; i < ARRAY_SIZE(controls); i++) {
		val = readl(q->regs + controls[i]);
		dev_info(dev, "DQE0[%#06x]=%#x\n", controls[i], val);
		busy |= !!(val & BIT(0));
	}

	q->mode = dqe;
	if (busy && q->mode > GS_DQE_INSPECT) {
		dev_warn(dev, "keeping inherited color pipeline, inspection only\n");
		q->mode = GS_DQE_INSPECT;
	}
	return 0;
}

int gs_dqe_init(struct gs_dqe *q, struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;

	drm_crtc_enable_color_mgmt(crtc, GS_DQE_POINTS, true, GS_DQE_POINTS);
	q->gamma_matrix = drm_property_create(dev, DRM_MODE_PROP_BLOB, "GS_GAMMA_MATRIX", 0);
	q->cgc = drm_property_create(dev, DRM_MODE_PROP_BLOB, "GS_CGC_LUT", 0);
	if (!q->gamma_matrix || !q->cgc)
		return -ENOMEM;
	drm_object_attach_property(&crtc->base, q->gamma_matrix, 0);
	drm_object_attach_property(&crtc->base, q->cgc, 0);
	return 0;
}

/* The gamma matrix is signed Q2.12 and the linear matrix Q2.14.
 * Both are row major, with two coefficients per register.
 */
static void gs_matrix(struct gs_dqe *q, u32 reg, const struct drm_property_blob *blob)
{
	if (blob) {
		const struct drm_color_ctm *ctm = blob->data;
		unsigned int frac = reg == LINEAR_MATRIX ? 14 : 12;
		u32 mask = (1U << (frac + 2)) - 1;
		u32 val[10] = {};

		for (int i = 0; i < 9; i++)
			val[i] = drm_color_ctm_s31_32_to_qm_n(ctm->matrix[i], 2, frac) & mask;
		for (int i = 0; i < 10; i += 2)
			writel(val[i] | (val[i + 1] << 16), q->regs + reg + 4 + 2 * i);
		writel(0, q->regs + reg + 0x18);
		writel(0, q->regs + reg + 0x1c);
	}
	writel(!!blob, q->regs + reg);
}

/* Populate the shadow SRAM before taking the frame-start IRQ lock. Only
 * the control registers and shadow request need to be updated under it.
 */
void gs_dqe_prepare(struct gs_dqe *q, const struct drm_crtc_state *old,
		    const struct drm_crtc_state *state)
{
	const struct drm_property_blob *blob = gs_state(state)->cgc;
	const struct drm_color_lut *lut;

	/* CGC_CON and the SRAM have a separate shadow request on GS201.
	 * Latch even a disable when another block keeps the DQE path on.
	 */
	q->cgc_pending = blob != gs_state(old)->cgc ||
			 (blob && (!q->active || !old->active));
	if (!blob || !q->cgc_pending)
		return;

	lut = blob->data;
	for (unsigned int i = 0; i < GS_CGC_POINTS; i += 2)
		for (unsigned int c = 0; c < 3; c++)
			writel_relaxed(gs_dqe_pack(lut, GS_CGC_POINTS, i, c),
				       q->regs + CGC_LUT(c) + i * 2);
}

static void gs_dqe_lut(struct gs_dqe *q, u32 reg, const struct drm_property_blob *blob,
		       unsigned int channels)
{
	void __iomem *base = q->regs + reg + 4;

	if (blob) {
		for (unsigned int c = 0; c < channels; c++, base += LUT_STRIDE)
			for (unsigned int i = 0; i < GS_DQE_POINTS; i += 2)
				writel(gs_dqe_pair(blob->data, i, c), base + i * 2);
	}
	writel(!!blob, q->regs + reg);
}

static void gs_dqe_depth(struct gs_dqe *q, bool enable, bool ten)
{
	u32 global = readl(q->decon + GLOBAL_CON) & ~GLOBAL_TEN_BPC;

	/* The primary is opaque. Leave the DSC/DSI link at 8 bpc. */
	if (enable)
		global |= GLOBAL_TEN_BPC;
	writel(gs_dqe_io(q->boot_io, enable, ten), q->dpp + DPP_IO);
	writel(global, q->decon + GLOBAL_CON);
	writel(enable ? DITHER_10_TO_8 : 0, q->regs + DISP_DITHER);
	q->ten_bit = ten;
}

/* Stage all changes before the same shadow request as the DMA address.
 * A NULL state parks the controller on its 8-bit black framebuffer.
 */
bool gs_dqe_update(struct gs_dqe *q, const struct drm_crtc_state *state, bool ten)
{
	bool lut = state && (state->gamma_lut || state->degamma_lut);
	const struct gs_crtc_state *extra = state ? gs_state(state) : NULL;
	bool enable = lut || ten || (state && (state->ctm || extra->cgc || extra->gamma_matrix));
	u32 path;

	if (q->mode < GS_DQE_LUT || (!enable && !q->active))
		return false;
	if (q->active && state && !state->color_mgmt_changed &&
	    !state->active_changed && q->ten_bit == ten)
		return false;

	if (enable && !q->active) {
		u32 w = state->mode.hdisplay, h = state->mode.vdisplay;

		writel(w | (h << 16), q->regs + IMG_SIZE);
		writel(w | (h << 16), q->regs + FRAME_SIZE);
		writel(w * h, q->regs + FRAME_PIXELS);
		writel(0, q->regs + PARTIAL_START);
		writel(0, q->regs + PARTIAL_CON);
	}
	if (!q->active || !state || state->color_mgmt_changed) {
		bool cgc = extra && extra->cgc;

		gs_matrix(q, GAMMA_MATRIX, extra ? extra->gamma_matrix : NULL);
		gs_matrix(q, LINEAR_MATRIX, state ? state->ctm : NULL);
		if (!state)
			q->cgc_pending = true;
		writel(cgc, q->regs + CGC_CON);
		writel(cgc ? 0x45 : 0, q->regs + CGC_DITHER);
		gs_dqe_lut(q, DEGAMMA, lut ? state->degamma_lut : NULL, 1);
		gs_dqe_lut(q, REGAMMA, lut ? state->gamma_lut : NULL, 3);
	}
	if (ten != q->ten_bit || enable != q->active)
		gs_dqe_depth(q, enable, ten);

	path = readl(q->decon + DATA_PATH) & ~(PATH_DQE | PATH_DITHER);
	if (enable)
		path |= PATH_DQE | PATH_DITHER;
	writel(path, q->decon + DATA_PATH);
	q->active = enable;
	return true;
}
