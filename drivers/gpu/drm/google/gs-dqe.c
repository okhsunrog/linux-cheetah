// SPDX-License-Identifier: GPL-2.0-only
/* GS201 DQE0. Offsets include the DQE_V3 adjustments from Google's
 * cal_common/dqe_cal.h on top of cal_9845/regs-dqe.h.
 */
#include <linux/module.h>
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
#define DEGAMMA			0x1800
#define REGAMMA			0x2400
#define LUT_STRIDE		0x0084
#define DISP_DITHER		0x2c00
/* Temporal dither, frame offset 0, tables B/A/B (cheetah golden profile). */
#define DITHER_10_TO_8		(BIT(7) | BIT(5) | BIT(2) | BIT(0))

static unsigned int dqe;
module_param(dqe, uint, 0444);
MODULE_PARM_DESC(dqe, "GS201: 0 off (default), 1 log boot state, 2 KMS LUTs, 3 also 10-bit scanout");

bool gs_dqe_requested(void)
{
	return dqe != GS_DQE_OFF;
}

static void __iomem *gs_map(struct platform_device *pdev, const char *name, u32 size)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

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

	q->regs = gs_map(pdev, "dqe", DISP_DITHER + 4);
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
	bool enable = lut || ten;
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
