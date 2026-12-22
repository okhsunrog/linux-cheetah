/* SPDX-License-Identifier: GPL-2.0-only */
/* Google BigOcean AV1 decoder (gs201) */
#ifndef _BIGOCEAN_H_
#define _BIGOCEAN_H_

#include <linux/completion.h>
#include <linux/workqueue.h>
#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>

#include "bigocean_probs.h"

#define BIGO_REGS		(0x550 / 4)
#define BIGO_REG_PRODUCT	0x000
#define BIGO_REG_CFG		0x004
#define BIGO_REG_STAT		0x008
#define BIGO_STAT_ENABLE	BIT(0)
#define BIGO_STAT_TIMEOUT	BIT(2)
#define BIGO_STAT_BUS_ERROR	BIT(3)
#define BIGO_STAT_DEC_ERROR	BIT(5)
#define BIGO_STAT_IRQ		BIT(6)
#define BIGO_STAT_IRQMASK	GENMASK(6, 2)

#define BIGO_MAX_SIZE		4096
/* The tile buffer has room for the sizes of this many tiles before the positions. */
#define BIGO_MAX_TILES		128
#define BIGO_MODES		16

struct bigo_dev;

struct bigo_mem {
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

/* Probabilities as the hardware has them, and the intra block copy vectors' */
struct bigo_probs {
	struct av1cdfs cdfs;
	struct mvcdfs ndvc;
};

/* What a decoded frame leaves for the ones that refer to it */
struct bigo_ref {
	struct bigo_mem data;		/* compressed samples */
	struct bigo_mem header;		/* compression headers */
	struct bigo_mem motion;		/* motion vectors and segment map */
	struct bigo_probs *probs;
	u8 modes[BIGO_MODES];
	u32 order_hint;
	u32 ref_hints[V4L2_AV1_REFS_PER_FRAME];
	u32 width;			/* after superres */
	u32 coded_width;
	u32 height;
	bool intra;
	bool valid;
};

struct bigo_buffer {
	struct v4l2_m2m_buffer base;
	struct bigo_ref ref;
};

struct bigo_grain_scratch {
	s32 ar_y[24];
	s32 ar_cb[25];
	s32 ar_cr[25];
	s32 luma[73][82];
	s32 cb[38][44];
	s32 cr[38][44];
};

struct bigo_ctx {
	struct v4l2_fh fh;
	struct bigo_dev *bigo;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_format out_fmt;
	struct v4l2_format cap_fmt;
	u8 bit_depth;

	/* Buffers of fixed size, allocated while streaming */
	struct bigo_mem work;		/* used by the hardware only */
	struct bigo_mem tables;		/* written by the driver for each frame */
	struct bigo_mem filter;		/* depends on the height */
	struct bigo_grain_scratch *grain;

	/* The frame being decoded */
	u32 regs[BIGO_REGS];
	struct bigo_ref *cur;
	bool intra;
	bool update_probs;
	bool wrong_stride;
	u8 modes[BIGO_MODES];		/* for the next frame */
};

struct bigo_dev {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct clk *mif;		/* memory interface, optional */
	struct clk *bus;		/* keeps the clock controller up */
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex vdev_lock;		/* ioctls and buffer queues */
	unsigned int level;		/* of the clocks, 0 is idle */
	struct delayed_work watchdog;
	u32 status;
};

struct bigo_run {
	const struct v4l2_ctrl_av1_sequence *seq;
	const struct v4l2_ctrl_av1_frame *frame;
	const struct v4l2_ctrl_av1_film_grain *grain;	/* NULL if not given */
	const struct v4l2_ctrl_av1_tile_group_entry *tiles;
	unsigned int num_tiles;
	dma_addr_t src;
	size_t src_size;
	dma_addr_t dst;
	u32 stride;
	u32 dst_height;
	struct bigo_ref *cur;
	struct bigo_ref *refs[V4L2_AV1_REFS_PER_FRAME];
};

int bigo_mem_alloc(struct bigo_dev *bigo, struct bigo_mem *mem, size_t size,
		   unsigned long attrs);
void bigo_mem_free(struct bigo_dev *bigo, struct bigo_mem *mem, unsigned long attrs);

int bigo_av1_start(struct bigo_ctx *ctx);
void bigo_av1_stop(struct bigo_ctx *ctx);
int bigo_av1_ref_init(struct bigo_ctx *ctx, struct bigo_ref *ref, u32 width, u32 height);
void bigo_av1_ref_free(struct bigo_ctx *ctx, struct bigo_ref *ref);
int bigo_av1_prepare(struct bigo_ctx *ctx, const struct bigo_run *run);
void bigo_av1_done(struct bigo_ctx *ctx);

#endif
