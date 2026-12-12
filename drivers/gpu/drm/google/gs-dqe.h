/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __GS_DQE_H__
#define __GS_DQE_H__

#include <linux/io.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_fourcc.h>

struct platform_device;
struct drm_crtc_state;

#define GS_DQE_POINTS		65
#define GS_DQE_SHADOW		BIT(28)
/* GS201 DMA uses byte order. XR30/AR30 need BGRA1010102, not ID 19. */
#define GS_DMA_XRGB8888		4
#define GS_DMA_BGRA1010102	16

#define GS_DPP_PIXEL_ALPHA	BIT(7)
#define GS_DPP_TEN_BPC		BIT(6)
#define GS_DPP_FORMAT		GENMASK(2, 0)
#define GS_DPP_ARGB8101010	1

/* The DQE runs in 10 bits even when DMA fetches XR24. */
static inline u32 gs_dqe_io(u32 boot_io, bool enable, bool ten)
{
	if (!enable)
		return boot_io;
	if (ten) {
		boot_io &= ~(GS_DPP_PIXEL_ALPHA | GS_DPP_FORMAT);
		boot_io |= GS_DPP_ARGB8101010;
	}
	return boot_io | GS_DPP_TEN_BPC;
}

enum gs_dqe_mode {
	GS_DQE_OFF,
	GS_DQE_INSPECT,
	GS_DQE_LUT,
	GS_DQE_10BIT,
};

struct gs_dqe {
	void __iomem *regs;
	void __iomem *dpp;
	void __iomem *decon;
	enum gs_dqe_mode mode;
	bool active;
	bool ten_bit;
	u32 boot_io;
};

int gs_dqe_probe(struct platform_device *pdev, struct gs_dqe *dqe,
		 void __iomem *decon);
bool gs_dqe_requested(void);
bool gs_dqe_update(struct gs_dqe *q, const struct drm_crtc_state *state, bool ten);

static inline bool gs_dqe_10bit(u32 fourcc)
{
	return fourcc == DRM_FORMAT_XRGB2101010 || fourcc == DRM_FORMAT_ARGB2101010;
}

static inline int gs_dqe_check_lut(const struct drm_property_blob *blob, bool shared)
{
	if (!blob)
		return 0;
	if (blob->length != GS_DQE_POINTS * sizeof(struct drm_color_lut))
		return -EINVAL;

	return drm_color_lut_check(blob, shared ? DRM_COLOR_LUT_EQUAL_CHANNELS : 0);
}

/* DRM unity is 65535. GS201's 13-bit field represents unity as 4096. */
static inline u32 gs_dqe_sample(u16 v)
{
	return DIV_ROUND_CLOSEST((u32)v * 4096, 65535);
}

static inline u32 gs_dqe_pair(const struct drm_color_lut *lut, unsigned int i,
			      unsigned int channel)
{
	u32 lo, hi = 0;

	lo = channel == 0 ? lut[i].red : channel == 1 ? lut[i].green : lut[i].blue;
	if (i + 1 < GS_DQE_POINTS) {
		i++;
		hi = channel == 0 ? lut[i].red : channel == 1 ? lut[i].green : lut[i].blue;
	}

	return gs_dqe_sample(lo) | (gs_dqe_sample(hi) << 16);
}

#endif
