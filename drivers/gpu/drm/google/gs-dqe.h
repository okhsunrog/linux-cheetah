/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __GS_DQE_H__
#define __GS_DQE_H__

#include <linux/io.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_crtc.h>

struct platform_device;
#define GS_CGC_POINTS (17 * 17 * 17)

struct gs_crtc_state {
	struct drm_crtc_state base;
	struct drm_property_blob *gamma_matrix;
	struct drm_property_blob *cgc;
};

#define gs_state(s) container_of_const(s, struct gs_crtc_state, base)

#define GS_DQE_POINTS		65
#define GS_CGC_SHADOW		BIT(30)
#define GS_DQE_SHADOW		BIT(28)
/* GS201 DMA uses byte order. XR30/AR30 need BGRA1010102, not ID 19. */
#define GS_DMA_XRGB8888		4
#define GS_DMA_XBGR8888		5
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
	bool cgc_pending;
	u32 boot_io;
	struct drm_property *gamma_matrix;
	struct drm_property *cgc;
};

int gs_dqe_probe(struct platform_device *pdev, struct gs_dqe *dqe,
		 void __iomem *decon);
int gs_dqe_init(struct gs_dqe *q, struct drm_crtc *crtc);
void gs_dqe_prepare(struct gs_dqe *q, const struct drm_crtc_state *old,
		    const struct drm_crtc_state *state);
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

static inline u32 gs_dqe_pack(const struct drm_color_lut *lut, unsigned int n, unsigned int i,
			      unsigned int channel)
{
	u32 lo, hi = 0;

	lo = channel == 0 ? lut[i].red : channel == 1 ? lut[i].green : lut[i].blue;
	if (i + 1 < n) {
		i++;
		hi = channel == 0 ? lut[i].red : channel == 1 ? lut[i].green : lut[i].blue;
	}

	return gs_dqe_sample(lo) | (gs_dqe_sample(hi) << 16);
}

static inline u32 gs_dqe_pair(const struct drm_color_lut *lut, unsigned int i, unsigned int c)
{
	return gs_dqe_pack(lut, GS_DQE_POINTS, i, c);
}

#endif
