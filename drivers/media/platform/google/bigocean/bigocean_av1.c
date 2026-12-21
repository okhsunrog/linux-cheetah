// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google BigOcean AV1 decoder: register image and tables of a frame
 *
 * There is no public description of the hardware. The layout was derived by comparing the headers
 * of test streams with the registers and buffers of the vendor's driver, and verified by building
 * the same images for all of them.
 */
#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/log2.h>
#include <linux/slab.h>

#include "bigocean.h"
#include "bigocean_grain.h"

/* Bus addresses: the low word; the high one is in the register before. */
#define REG_WORK_COLUMNS	0x02c
#define REG_STREAM		0x03c
#define REG_CUR_DATA		0x0bc
#define REG_CUR_HEADER0		0x0c4
#define REG_CUR_HEADER1		0x0e4
#define REG_PROBS_IN		0x0f4
#define REG_PROBS_OUT		0x0fc
#define REG_FILTER0		0x104
#define REG_FILTER1		0x10c
#define REG_CUR_MOTION		0x11c
#define REG_TILES		0x134
#define REG_WORK_MAIN		0x13c
#define REG_WORK_154		0x154
#define REG_GLOBAL_MOTION	0x164
#define REG_OUT_Y		0x16c
#define REG_OUT_UV		0x174
#define REG_OUT_V		0x17c
#define REG_WORK_184		0x184
#define REG_WORK_18C		0x18c
#define REG_WORK_194		0x194
#define REG_WORK_19C		0x19c
#define REG_WORK_1A4		0x1a4
#define REG_REF_DESCR		0x1b4
#define REG_GRAIN		0x21c
#define REG_SEG_MAP		0x234

/* Offsets in the buffer only the hardware uses */
#define WORK_MAIN		0
#define WORK_COLUMNS		0x66000
#define WORK_18C		0x50c000
#define WORK_194		(WORK_18C + 0x1100)
#define WORK_19C		0x510000
#define WORK_1A4		0x519000
#define WORK_154		0x51b000
#define WORK_184		0x581000
#define WORK_PROBS_OUT		0x5c5000
#define WORK_SIZE		0x5c8000

/* Offsets in the buffer for the driver's tables */
#define TABLES_PROBS		0
#define TABLES_TILES		0x3000
#define TABLES_MOTION		0x4000
#define TABLES_DESCR		0x5000
#define TABLES_GRAIN		0x6000
#define TABLES_SIZE		0xa000

#define TILES_DATA		0x100

/* Descriptor of the reference decompressor, bit-packed */
#define DESCR_SIZE		496
#define DESCR_ADDR(i)		(60 + 64 * (i))
#define DESCR_LUMA_DIM(i)	(2716 + 28 * (i))
#define DESCR_CHROMA_DIM(p, i)	(2912 + 182 * (p) + 26 * (i))
#define DESCR_MODES(i, p, m)	(3276 + 72 * (i) + 24 * (p) + 3 * (m))
#define DESCR_HBD		3858
#define DESCR_INTRABC		3879

/* Compression modes, most frequent first, and the counters they come from */
#define MODES_REG		0x330
#define MODES_BIT(i)		(21 + 3 * (i))
#define COUNTERS_REG		0x338
#define COUNTERS_BIT(i)		(5 + 24 * (i))

struct bigo_pos {
	u16 reg;
	u8 bit;
};

/* First address of a reference; two for the headers follow, 8 bytes apart */
static const u16 ref_addr[] = { 0x074, 0x08c, 0x0a4, 0x1bc, 0x1d4, 0x1ec, 0x204 };

/* Width, 14 bits, then height, 13 bits */
static const struct bigo_pos ref_size[] = {
	{ 0x2c8, 4 }, { 0x2c8, 31 }, { 0x2cc, 26 }, { 0x3d0, 17 },
	{ 0x3d4, 12 }, { 0x3d8, 7 }, { 0x3dc, 2 },
};

/* Horizontal, then vertical scale, 16 bits each */
static const struct bigo_pos ref_scale[] = {
	{ 0x2d0, 22 }, { 0x388, 15 }, { 0x38c, 15 }, { 0x3dc, 29 },
	{ 0x3e0, 29 }, { 0x3e4, 29 }, { 0x3e8, 29 },
};

/* Set if the reference is shown after the frame */
static const struct bigo_pos ref_sign[] = {
	{ 0x2e4, 10 }, { 0x2e4, 11 }, { 0x2e4, 12 }, { 0x3ec, 29 },
	{ 0x3ec, 30 }, { 0x3ec, 31 }, { 0x3f0, 0 },
};

/* Segment features ALT_LF_*, 7 bits for each segment */
static const struct bigo_pos seg_lf[] = {
	{ 0x3fc, 29 }, { 0x404, 21 }, { 0x40c, 13 }, { 0x414, 5 },
};

/* Motion vectors of the projected references */
static const u16 motion_addr[] = { 0x114, 0x224, 0x22c };

static const u8 default_modes[BIGO_MODES] = { 2, 3, 4, 1, 0, 5, 6, 7, 1, 2, 0, 3, 4, 5, 6, 7 };

struct bigo_grain_mem {
	u8 scaling_y[256];
	u8 scaling_cb[256];
	u8 scaling_cr[256];
	s16 luma[64][64];
	s16 cb[32][32];
	s16 cr[32][32];
};

static_assert(sizeof(struct av1cdfs) == 0x2fe0);
static_assert(offsetof(struct av1cdfs, mv_cdf) == 0x890);
static_assert(sizeof(struct bigo_grain_mem) <= TABLES_SIZE - TABLES_GRAIN);

/* Set a field that may continue in the next word. @bit may be past the first one. */
static void put(u32 *words, unsigned int reg, unsigned int bit, unsigned int width, u32 val)
{
	u32 *w = words + reg / 4 + bit / 32;
	u64 mask, v;

	bit %= 32;
	mask = GENMASK_ULL(width - 1, 0) << bit;
	v = ((u64)val << bit) & mask;
	w[0] = (w[0] & ~lower_32_bits(mask)) | lower_32_bits(v);
	if (upper_32_bits(mask))
		w[1] = (w[1] & ~upper_32_bits(mask)) | upper_32_bits(v);
}

static u32 get(const u32 *words, unsigned int reg, unsigned int bit, unsigned int width)
{
	const u32 *w = words + reg / 4 + bit / 32;
	u64 v = w[0];

	bit %= 32;
	if (bit + width > 32)
		v |= (u64)w[1] << 32;
	return (v >> bit) & GENMASK(width - 1, 0);
}

static void put_addr(u32 *regs, unsigned int reg, dma_addr_t addr)
{
	regs[reg / 4 - 1] = upper_32_bits(addr);
	regs[reg / 4] = lower_32_bits(addr);
}

/* get_relative_dist() of the specification */
static int rel_dist(const struct v4l2_ctrl_av1_sequence *seq, u32 a, u32 b)
{
	int diff, m;

	if (!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_ORDER_HINT) || !seq->order_hint_bits)
		return 0;
	m = BIT(seq->order_hint_bits - 1);
	diff = a - b;
	return (diff & (m - 1)) - (diff & m);
}

static bool is_intra(const struct v4l2_ctrl_av1_frame *f)
{
	return f->frame_type == V4L2_AV1_KEY_FRAME || f->frame_type == V4L2_AV1_INTRA_ONLY_FRAME;
}

static bool coded_lossless(const struct v4l2_ctrl_av1_frame *f)
{
	const struct v4l2_av1_quantization *q = &f->quantization;
	const struct v4l2_av1_segmentation *s = &f->segmentation;
	int i;

	if (q->delta_q_y_dc || q->delta_q_u_dc || q->delta_q_u_ac || q->delta_q_v_dc ||
	    q->delta_q_v_ac)
		return false;
	if (!(s->flags & V4L2_AV1_SEGMENTATION_FLAG_ENABLED))
		return !q->base_q_idx;
	for (i = 0; i < V4L2_AV1_MAX_SEGMENTS; i++) {
		int qidx = q->base_q_idx;

		if (s->feature_enabled[i] & BIT(V4L2_AV1_SEG_LVL_ALT_Q))
			qidx += s->feature_data[i][V4L2_AV1_SEG_LVL_ALT_Q];
		if (qidx > 0)
			return false;
	}
	return true;
}

static void ref_scales(const struct v4l2_ctrl_av1_frame *f, const struct bigo_ref *ref, u32 *x,
		       u32 *y)
{
	u32 w = f->frame_width_minus_1 + 1, h = f->frame_height_minus_1 + 1;

	*x = ((ref->width << 14) + w / 2) / w;
	*y = ((ref->height << 14) + h / 2) / h;
}

static bool ref_scaled(const struct v4l2_ctrl_av1_frame *f, const struct bigo_ref *ref)
{
	u32 x, y;

	ref_scales(f, ref, &x, &y);
	return x != 1 << 14 || y != 1 << 14;
}

static bool same_blocks(const struct v4l2_ctrl_av1_frame *f, const struct bigo_ref *ref)
{
	return DIV_ROUND_UP(ref->coded_width, 8) == DIV_ROUND_UP(f->frame_width_minus_1 + 1, 8) &&
	       DIV_ROUND_UP(ref->height, 8) == DIV_ROUND_UP(f->frame_height_minus_1 + 1, 8);
}

static bool usable_motion(const struct v4l2_ctrl_av1_frame *f, const struct bigo_ref *ref)
{
	return !ref->intra && same_blocks(f, ref);
}

/* References whose motion vectors are projected (motion field estimation of the specification) */
static int motion_refs(const struct bigo_run *run, u8 *list)
{
	const struct v4l2_ctrl_av1_sequence *seq = run->seq;
	const struct v4l2_ctrl_av1_frame *f = run->frame;
	int i, n = 0, left = 2;

	if (!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_ORDER_HINT))
		return 0;

	if (run->refs[0]->ref_hints[6] != run->refs[3]->order_hint &&
	    usable_motion(f, run->refs[0]))
		list[n++] = 0;
	for (i = 4; i < 7; i++) {
		if (i == 6 && left <= 0)
			break;
		if (rel_dist(seq, run->refs[i]->order_hint, f->order_hint) > 0 &&
		    usable_motion(f, run->refs[i])) {
			list[n++] = i;
			left--;
		}
	}
	if (left > 0 && usable_motion(f, run->refs[1]))
		list[n++] = 1;
	return n;
}

static void set_superres(u32 *r, const struct v4l2_ctrl_av1_frame *f)
{
	bool on = f->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES;
	u32 step[2] = { 14, 14 }, x0[2] = {};
	int p;

	if (on) {
		for (p = 0; p < 2; p++) {
			int up = DIV_ROUND_UP(f->upscaled_width, 1 << p);
			int w = DIV_ROUND_UP(f->frame_width_minus_1 + 1, 1 << p);
			int err;

			step[p] = ((w << 14) + up / 2) / up;
			err = up * (int)step[p] - (w << 14);
			x0[p] = ((-((up - w) << 13) + up / 2) / up + 128 - err / 2) & 0x3fff;
		}
		put(r, 0x458, 8, 3, f->superres_denom - 9);
	}
	put(r, 0x458, 7, 1, on);
	put(r, 0x458, 11, 14, f->upscaled_width);
	put(r, 0x458, 25, 14, step[0]);
	put(r, 0x45c, 7, 14, step[1]);
	put(r, 0x45c, 21, 14, x0[0]);
	put(r, 0x460, 3, 14, x0[1]);
}

static void set_quantization(u32 *r, const struct v4l2_av1_quantization *q)
{
	bool qm = q->flags & V4L2_AV1_QUANTIZATION_FLAG_USING_QMATRIX;

	put(r, 0x3a0, 23, 8, q->base_q_idx);
	put(r, 0x2a8, 13, 7, q->delta_q_y_dc);
	put(r, 0x2a8, 20, 7, q->delta_q_u_dc);
	put(r, 0x2a8, 27, 7, q->delta_q_u_ac);
	put(r, 0x3f8, 21, 7, q->delta_q_v_dc);
	put(r, 0x3f8, 28, 7, q->delta_q_v_ac);
	put(r, 0x3c8, 10, 4, qm ? q->qm_y : 15);
	put(r, 0x3c8, 14, 4, qm ? q->qm_u : 15);
	put(r, 0x3c8, 18, 4, qm ? q->qm_v : 15);
	if (q->flags & V4L2_AV1_QUANTIZATION_FLAG_DELTA_Q_PRESENT) {
		put(r, 0x3cc, 30, 1, 1);
		put(r, 0x3cc, 31, 2, q->delta_q_res);
	}
}

static void set_segmentation(u32 *r, const struct v4l2_av1_segmentation *s, bool intra,
			     bool have_map)
{
	int i, k;

	if (!(s->flags & V4L2_AV1_SEGMENTATION_FLAG_ENABLED))
		return;

	put(r, 0x008, 14, 1, 1);
	put(r, 0x008, 15, 1, !!(s->flags & V4L2_AV1_SEGMENTATION_FLAG_UPDATE_MAP));
	put(r, 0x008, 16, 1, !!(s->flags & V4L2_AV1_SEGMENTATION_FLAG_TEMPORAL_UPDATE));
	put(r, 0x41c, 13, 1, have_map);
	put(r, 0x46c, 20, 1, !!(s->flags & V4L2_AV1_SEGMENTATION_FLAG_SEG_ID_PRE_SKIP));
	put(r, 0x46c, 21, 3, s->last_active_seg_id);

	for (i = 0; i < V4L2_AV1_MAX_SEGMENTS; i++) {
		const s16 *data = s->feature_data[i];
		u8 on = s->feature_enabled[i];

		if (on & BIT(V4L2_AV1_SEG_LVL_ALT_Q)) {
			put(r, 0x2ac, 2 + 8 * i, 8, abs(data[V4L2_AV1_SEG_LVL_ALT_Q]));
			put(r, 0x3cc, 21 + i, 1, data[V4L2_AV1_SEG_LVL_ALT_Q] < 0);
		}
		for (k = 0; k < ARRAY_SIZE(seg_lf); k++)
			if (on & BIT(V4L2_AV1_SEG_LVL_ALT_LF_Y_V + k))
				put(r, seg_lf[k].reg, seg_lf[k].bit + 7 * i, 7,
				    data[V4L2_AV1_SEG_LVL_ALT_LF_Y_V + k]);
		if ((on & BIT(V4L2_AV1_SEG_LVL_REF_FRAME)) && !intra)
			put(r, 0x37c, 26 + 4 * i, 4, data[V4L2_AV1_SEG_LVL_REF_FRAME] + 1);
		put(r, 0x380, 26 + i, 1, !!(on & BIT(V4L2_AV1_SEG_LVL_REF_SKIP)));
		put(r, 0x418, 29 + i, 1, !!(on & BIT(V4L2_AV1_SEG_LVL_REF_GLOBALMV)));
	}
}

static void set_filters(u32 *r, const struct bigo_run *run)
{
	const struct v4l2_ctrl_av1_frame *f = run->frame;
	const struct v4l2_av1_loop_filter *l = &f->loop_filter;
	const struct v4l2_av1_loop_restoration *lr = &f->loop_restoration;
	const struct v4l2_av1_cdef *c = &f->cdef;
	/* All off in lossless frames and with intra block copy */
	bool on = !coded_lossless(f) && !(f->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC);
	int i;

	put(r, 0x2c0, 19, 1, l->level[0] >= 32);
	put(r, 0x2c8, 0, 1, !l->level[0] && !l->level[1]);
	put(r, 0x2c8, 1, 3, l->sharpness);
	for (i = 0; i < 4; i++)
		put(r, 0x3fc, 5 + 6 * i, 6, l->level[i]);
	if (on && (l->flags & V4L2_AV1_LOOP_FILTER_FLAG_DELTA_ENABLED)) {
		for (i = 0; i < 2; i++)
			put(r, 0x2c0, 20 + 7 * i, 7, l->mode_deltas[i]);
		for (i = 0; i < 4; i++) {
			put(r, 0x2c4, 2 + 7 * i, 7, l->ref_deltas[i]);
			put(r, 0x448, 7 + 7 * i, 7, l->ref_deltas[4 + i]);
		}
	}
	put(r, 0x41c, 5, 1, !!(l->flags & V4L2_AV1_LOOP_FILTER_FLAG_DELTA_LF_PRESENT));
	put(r, 0x41c, 6, 1, !!(l->flags & V4L2_AV1_LOOP_FILTER_FLAG_DELTA_LF_MULTI));
	put(r, 0x41c, 7, 2, l->delta_lf_res);

	if (on && (run->seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_CDEF)) {
		put(r, 0x44c, 3, 2, c->damping_minus_3);
		put(r, 0x44c, 5, 2, c->bits);
		for (i = 0; i < 1 << (c->bits & 3); i++) {
			put(r, 0x44c, 7 + 4 * i, 4, c->y_pri_strength[i]);
			/* 4 is coded as 3 */
			put(r, 0x450, 7 + 2 * i, 2, min_t(u8, c->y_sec_strength[i], 3));
			put(r, 0x450, 23 + 4 * i, 4, c->uv_pri_strength[i]);
			put(r, 0x454, 23 + 2 * i, 2, min_t(u8, c->uv_sec_strength[i], 3));
		}
	}

	for (i = 0; i < V4L2_AV1_NUM_PLANES_MAX; i++) {
		u32 type = 0, size = 3;

		if (lr->flags & V4L2_AV1_LOOP_RESTORATION_FLAG_USES_LR) {
			type = lr->frame_restoration_type[i];
			size = lr->loop_restoration_size[i] >= 64 ?
			       ilog2(lr->loop_restoration_size[i]) - 5 : 1;
		}
		put(r, 0x460, 17 + 2 * i, 2, type);
		put(r, 0x460, 23 + 2 * i, 2, size);
	}
}

static int set_tiles(struct bigo_ctx *ctx, u32 *r, const struct bigo_run *run)
{
	const struct v4l2_av1_tile_info *t = &run->frame->tile_info;
	u8 *mem = ctx->tables.cpu + TABLES_TILES;
	unsigned int n = t->tile_cols * t->tile_rows, i;
	u32 start, end = 0;
	dma_addr_t addr;

	if (!n || n > BIGO_MAX_TILES || run->num_tiles < n)
		return -EINVAL;

	start = run->tiles[0].tile_offset;
	for (i = 0; i < n; i++) {
		const struct v4l2_ctrl_av1_tile_group_entry *e = &run->tiles[i];
		__le32 *pos = (__le32 *)(mem + TILES_DATA) + 2 * i;

		if (e->tile_offset < start || e->tile_offset > run->src_size ||
		    e->tile_size > run->src_size - e->tile_offset)
			return -EINVAL;
		/* Not from mi_col_starts: FFmpeg's are in superblocks. */
		mem[2 * i] = t->width_in_sbs_minus_1[i % t->tile_cols] + 1;
		mem[2 * i + 1] = t->height_in_sbs_minus_1[i / t->tile_cols] + 1;
		pos[0] = cpu_to_le32(e->tile_offset - start);
		pos[1] = cpu_to_le32(e->tile_offset - start + e->tile_size);
		end = max(end, e->tile_offset - start + e->tile_size);
	}
	if (!end)
		return -EINVAL;
	put_addr(r, REG_TILES, ctx->tables.dma + TABLES_TILES);

	addr = run->src + start;
	put_addr(r, REG_STREAM, ALIGN_DOWN(addr, 32));
	put(r, 0x384, 2, 5, addr & 31);
	put(r, 0x384, 7, 30, end + (addr & 31));

	put(r, 0x388, 8, 3, order_base_2(t->tile_cols));
	put(r, 0x388, 14, 1, n > 1);
	put(r, 0x3c8, 24, 7, t->tile_cols);
	put(r, 0x3c8, 31, 7, t->tile_rows);
	put(r, 0x3cc, 6, 12, t->context_update_tile_id);
	put(r, 0x26c, 21, 1, t->context_update_tile_id % t->tile_cols == 0);
	put(r, 0x3a0, 12, 2, n > 1 ? t->tile_size_bytes - 1 : 3);
	if (t->tile_cols > 1) {
		put_addr(r, REG_FILTER0, ctx->filter.dma);
		put_addr(r, REG_FILTER1, ctx->filter.dma);
	}
	return 0;
}

/* The compressed samples of the three planes of a reference follow each other. */
static void set_descriptor(struct bigo_ctx *ctx, u32 *r, const struct bigo_run *run)
{
	u32 d[DESCR_SIZE / 4 + 1] = {};
	int i, p, m;

	/* The same in every image of the vendor's driver */
	put(d, 0, 0, 10, 938);
	put(d, 0, 10, 1, 1);
	put(d, 0, 15, 5, 6);
	put(d, 0, 20, 5, 2);
	put(d, 0, 25, 1, 1);
	put(d, 0, 26, 2, 1);
	put(d, 0, 3785, 1, 1);
	put(d, 0, 3788, 1, 1);
	put(d, 0, 3861, 1, 1);

	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++) {
		const struct bigo_ref *ref = run->refs[i];
		u32 w = ALIGN(ref->width, 8), h = ALIGN(ref->height, 8);
		u32 luma = DIV_ROUND_UP(w, 64) * (h / 4) * 384;
		u32 chroma = DIV_ROUND_UP(w / 2, 32) * DIV_ROUND_UP(h / 2, 4) * 192;
		dma_addr_t addr[6] = {
			ref->data.dma, ref->data.dma + luma, ref->data.dma + luma + chroma,
			ref->header.dma, ref->header.dma, ref->header.dma,
		};

		for (p = 0; p < ARRAY_SIZE(addr); p++) {
			put(d, 0, DESCR_ADDR(7 * p + i) - 32, 32, upper_32_bits(addr[p]));
			put(d, 0, DESCR_ADDR(7 * p + i), 32, lower_32_bits(addr[p]));
		}
		put(d, 0, DESCR_LUMA_DIM(i), 14, w);
		put(d, 0, DESCR_LUMA_DIM(i) + 14, 14, h);
		for (p = 0; p < 2; p++) {
			put(d, 0, DESCR_CHROMA_DIM(p, i), 13, w / 2);
			put(d, 0, DESCR_CHROMA_DIM(p, i) + 13, 13, h / 2);
		}
		for (m = 0; m < 8; m++) {
			put(d, 0, DESCR_MODES(i, 0, m), 3, ref->modes[m]);
			put(d, 0, DESCR_MODES(i, 1, m), 3, ref->modes[8 + m]);
			put(d, 0, DESCR_MODES(i, 2, m), 3, ref->modes[8 + m]);
		}
	}
	put(d, 0, DESCR_HBD, 1, run->seq->bit_depth > 8);
	put(d, 0, DESCR_INTRABC, 1, !!(run->frame->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC));

	memcpy(ctx->tables.cpu + TABLES_DESCR, d, DESCR_SIZE);
	put_addr(r, REG_REF_DESCR, ctx->tables.dma + TABLES_DESCR);
}

/* Round2Signed() of the specification */
static s64 round_signed(s64 x, int n)
{
	s64 half = 1LL << (n - 1);

	return x < 0 ? -((half - x) >> n) : (x + half) >> n;
}

/* setup_shear() of the specification */
static void shear_params(const s32 *p, s16 *out)
{
	s64 v, w, y, gamma, delta;
	int shift, n, i;
	s32 e, f;
	s64 res[4];

	memset(out, 0, 4 * sizeof(*out));
	if (p[2] <= 0)
		return;

	n = ilog2(p[2]);
	e = p[2] - (1 << n);
	f = n > 8 ? (e + (1 << (n - 9))) >> (n - 8) : e << (8 - n);
	y = ((1 << 22) + (256 + f) / 2) / (256 + f);
	shift = n + 14;

	v = (s64)p[4] << 16;
	gamma = clamp_t(s64, round_signed(v * y, shift), S16_MIN, S16_MAX);
	w = (s64)p[3] * p[4];
	delta = clamp_t(s64, p[5] - round_signed(w * y, shift) - 65536, S16_MIN, S16_MAX);

	res[0] = clamp_t(s64, p[2] - 65536, S16_MIN, S16_MAX);
	res[1] = clamp_t(s64, p[3], S16_MIN, S16_MAX);
	res[2] = gamma;
	res[3] = delta;
	for (i = 0; i < 4; i++)
		out[i] = round_signed(res[i], 6) * 64;
}

static void set_global_motion(struct bigo_ctx *ctx, u32 *r, const struct bigo_run *run)
{
	const struct v4l2_av1_global_motion *gm = &run->frame->global_motion;
	u8 *mem = ctx->tables.cpu + TABLES_MOTION;
	int i, k;

	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++) {
		__le32 *p = (__le32 *)(mem + 32 * i);
		__le16 *q = (__le16 *)(p + 6);
		s16 shear[4];

		for (k = 0; k < 6; k++)
			p[k] = cpu_to_le32(gm->params[i + 1][k]);
		/* No warped motion with a scaled reference */
		if (!run->refs[i] || !ref_scaled(run->frame, run->refs[i]))
			shear_params(gm->params[i + 1], shear);
		else
			for (k = 0; k < 4; k++)
				shear[k] = S16_MIN;
		for (k = 0; k < 4; k++)
			q[k] = cpu_to_le16(shear[k]);
		put(r, 0x3d0, 3 + 2 * i, 2, run->refs[i] ? gm->type[i + 1] : 0);
	}
	put_addr(r, REG_GLOBAL_MOTION, ctx->tables.dma + TABLES_MOTION);
}

static void set_refs(struct bigo_ctx *ctx, u32 *r, const struct bigo_run *run, bool intra)
{
	const struct v4l2_ctrl_av1_sequence *seq = run->seq;
	const struct v4l2_ctrl_av1_frame *f = run->frame;
	bool scaled = false;
	u8 list[4];
	int i, k, n;

	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++) {
		const struct bigo_ref *ref = run->refs[i];
		/* With intra block copy the frame refers to itself. */
		u32 x = 1 << 14, y = 1 << 14, w = f->frame_width_minus_1 + 1, h = ref->height;

		if (!intra) {
			ref_scales(f, ref, &x, &y);
			w = ref->width;
			scaled |= ref_scaled(f, ref);
		}
		put_addr(r, ref_addr[i], ref->data.dma);
		put_addr(r, ref_addr[i] + 8, ref->header.dma);
		put_addr(r, ref_addr[i] + 16, ref->header.dma);
		put(r, ref_size[i].reg, ref_size[i].bit, 14, w);
		put(r, ref_size[i].reg, ref_size[i].bit + 14, 13, h);
		put(r, ref_scale[i].reg, ref_scale[i].bit, 16, x);
		put(r, ref_scale[i].reg, ref_scale[i].bit + 16, 16, y);
	}
	put_addr(r, motion_addr[0], run->refs[0]->motion.dma);
	set_descriptor(ctx, r, run);
	if (intra)
		return;

	put(r, 0x2d0, 21, 1, scaled);
	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++) {
		int d = rel_dist(seq, f->order_hint, run->refs[i]->order_hint);

		put(r, ref_sign[i].reg, ref_sign[i].bit, 1,
		    rel_dist(seq, run->refs[i]->order_hint, f->order_hint) > 0);
		put(r, 0x41c, 14 + 9 * i, 9, d);
		put(r, 0x424, 13 + 9 * i, 9, -d);
	}

	if (!(f->flags & V4L2_AV1_FRAME_FLAG_USE_REF_FRAME_MVS))
		return;
	n = min_t(int, motion_refs(run, list), ARRAY_SIZE(motion_addr));
	for (k = 0; k < n; k++) {
		const struct bigo_ref *ref = run->refs[list[k]];

		if (abs(rel_dist(seq, f->order_hint, ref->order_hint)) > 31)
			continue;
		put(r, 0x41c, 10 + k, 1, 1);
		put(r, 0x42c, 12 + 3 * k, 3, list[k] + 1);
		for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
			put(r, 0x42c, 21 + 63 * k + 9 * i, 9,
			    rel_dist(seq, ref->order_hint, ref->ref_hints[i]));
		put_addr(r, motion_addr[k], ref->motion.dma);
	}
}

static void grain_scaling(const u8 *values, const u8 *scaling, int n, u8 *lut)
{
	int p, x;

	if (!n) {
		memset(lut, 0, 256);
		return;
	}
	memset(lut, scaling[0], values[0]);
	for (p = 0; p < n - 1; p++) {
		int dx = values[p + 1] - values[p];
		int delta = dx > 0 ? (scaling[p + 1] - scaling[p]) * ((65536 + dx / 2) / dx) : 0;

		for (x = 0; x < dx; x++)
			lut[values[p] + x] = scaling[p] + ((x * delta + 32768) >> 16);
	}
	memset(lut + values[n - 1], scaling[n - 1], 256 - values[n - 1]);
}

static void set_grain(struct bigo_ctx *ctx, u32 *r, const struct bigo_run *run)
{
	const struct v4l2_ctrl_av1_film_grain *g = run->grain;
	bool from_luma = g->flags & V4L2_AV1_FILM_GRAIN_FLAG_CHROMA_SCALING_FROM_LUMA;
	struct bigo_grain_mem *mem = ctx->tables.cpu + TABLES_GRAIN;
	struct bigo_grain_scratch *s = ctx->grain;
	int depth = run->seq->bit_depth;
	int center = 128 << (depth - 8);
	int shift = g->ar_coeff_shift_minus_6 + 6;
	int i, j;

	put(r, 0x460, 29, 1, 1);
	put(r, 0x460, 30, 1, g->num_y_points > 0);
	put(r, 0x460, 31, 1, g->num_cb_points > 0);
	put(r, 0x464, 0, 1, g->num_cr_points > 0);
	put(r, 0x464, 1, 4, g->grain_scaling_minus_8 + 8);
	put(r, 0x464, 5, 8, from_luma ? 0 : g->cb_mult - 128);
	put(r, 0x464, 13, 8, from_luma ? 64 : g->cb_luma_mult - 128);
	put(r, 0x464, 21, 9, from_luma ? 0 : g->cb_offset - 256);
	put(r, 0x464, 30, 8, from_luma ? 0 : g->cr_mult - 128);
	put(r, 0x468, 6, 8, from_luma ? 64 : g->cr_luma_mult - 128);
	put(r, 0x468, 14, 9, from_luma ? 0 : g->cr_offset - 256);
	put(r, 0x468, 23, 1, !!(g->flags & V4L2_AV1_FILM_GRAIN_FLAG_OVERLAP));
	put(r, 0x468, 24, 1, !!(g->flags & V4L2_AV1_FILM_GRAIN_FLAG_CLIP_TO_RESTRICTED_RANGE));
	put(r, 0x468, 25, 1, from_luma);
	put(r, 0x468, 26, 16, g->grain_seed);

	grain_scaling(g->point_y_value, g->point_y_scaling, g->num_y_points, mem->scaling_y);
	if (from_luma) {
		memcpy(mem->scaling_cb, mem->scaling_y, sizeof(mem->scaling_cb));
		memcpy(mem->scaling_cr, mem->scaling_y, sizeof(mem->scaling_cr));
	} else {
		grain_scaling(g->point_cb_value, g->point_cb_scaling, g->num_cb_points,
			      mem->scaling_cb);
		grain_scaling(g->point_cr_value, g->point_cr_scaling, g->num_cr_points,
			      mem->scaling_cr);
	}

	for (i = 0; i < ARRAY_SIZE(s->ar_cb); i++) {
		if (i < ARRAY_SIZE(s->ar_y))
			s->ar_y[i] = g->ar_coeffs_y_plus_128[i] - 128;
		s->ar_cb[i] = g->ar_coeffs_cb_plus_128[i] - 128;
		s->ar_cr[i] = g->ar_coeffs_cr_plus_128[i] - 128;
	}
	bigo_generate_luma_grain_block(&s->luma, depth, g->num_y_points, g->grain_scale_shift,
				       g->ar_coeff_lag, &s->ar_y, shift, -center, center - 1,
				       g->grain_seed);
	bigo_generate_chroma_grain_block(&s->luma, &s->cb, &s->cr, depth, g->num_y_points,
					 g->num_cb_points, g->num_cr_points, g->grain_scale_shift,
					 g->ar_coeff_lag, &s->ar_cb, &s->ar_cr, shift, -center,
					 center - 1, from_luma, g->grain_seed);
	for (i = 0; i < 64; i++)
		for (j = 0; j < 64; j++)
			mem->luma[i][j] = s->luma[i + 9][j + 9];
	for (i = 0; i < 32; i++) {
		for (j = 0; j < 32; j++) {
			mem->cb[i][j] = s->cb[i + 6][j + 6];
			mem->cr[i][j] = s->cr[i + 6][j + 6];
		}
	}
	put_addr(r, REG_GRAIN, ctx->tables.dma + TABLES_GRAIN);
}

static void set_probs(struct bigo_ctx *ctx, u32 *r, const struct bigo_run *run,
		      const struct bigo_ref *prev, bool intra)
{
	struct bigo_probs *probs = run->cur->probs;
	struct av1cdfs *mem = ctx->tables.cpu + TABLES_PROBS;

	if (prev) {
		if (prev->probs != probs)
			*probs = *prev->probs;
	} else {
		memset(probs, 0, sizeof(*probs));
		bigo_set_default_cdfs(&probs->cdfs, &probs->ndvc);
		bigo_default_coeff_probs(run->frame->quantization.base_q_idx, &probs->cdfs);
	}
	memcpy(mem, &probs->cdfs, sizeof(*mem));
	if (intra)
		memcpy(&mem->mv_cdf, &probs->ndvc, sizeof(mem->mv_cdf));
	put_addr(r, REG_PROBS_IN, ctx->tables.dma + TABLES_PROBS);
	put_addr(r, REG_PROBS_OUT, ctx->work.dma + WORK_PROBS_OUT);
}

int bigo_av1_prepare(struct bigo_ctx *ctx, const struct bigo_run *run)
{
	static const struct { u16 reg; u32 val; } constant[] = {
		{ 0x008, 0x00243802 }, { 0x01c, 0x000003e0 }, { 0x26c, 0x6c000000 },
		{ 0x270, 0x0000025f }, { 0x370, 0x00010000 }, { 0x374, 0x00000001 },
		{ 0x394, 0x00000004 }, { 0x3a0, 0x00000f00 }, { 0x3cc, 0x00180000 },
		{ 0x53c, 0x00083000 }, { 0x540, 0x00000008 },
	};
	const struct v4l2_ctrl_av1_sequence *seq = run->seq;
	const struct v4l2_ctrl_av1_frame *f = run->frame;
	u32 w = f->frame_width_minus_1 + 1, h = f->frame_height_minus_1 + 1;
	u32 w8 = DIV_ROUND_UP(w, 8), h8 = DIV_ROUND_UP(h, 8);
	bool hbd = seq->bit_depth > 8, intra = is_intra(f);
	bool intrabc = f->flags & V4L2_AV1_FRAME_FLAG_ALLOW_INTRABC;
	bool output = f->flags & (V4L2_AV1_FRAME_FLAG_SHOW_FRAME |
				  V4L2_AV1_FRAME_FLAG_SHOWABLE_FRAME);
	bool resilient = f->flags & V4L2_AV1_FRAME_FLAG_ERROR_RESILIENT_MODE;
	const struct bigo_ref *prev = NULL;
	struct bigo_ref *cur = run->cur;
	u32 *r = ctx->regs;
	bool have_map;
	int i, ret;

	memset(r, 0, sizeof(ctx->regs));
	for (i = 0; i < ARRAY_SIZE(constant); i++)
		r[constant[i].reg / 4] = constant[i].val;

	cur->valid = false;
	cur->order_hint = f->order_hint;
	cur->width = f->upscaled_width;
	cur->coded_width = w;
	cur->height = h;
	cur->intra = intra;
	memcpy(cur->modes, ctx->modes, sizeof(cur->modes));
	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++)
		cur->ref_hints[i] = intra ? 0 : run->refs[i]->order_hint;
	if (intra)
		memset(cur->motion.cpu, 0, cur->motion.size);
	else if (f->primary_ref_frame < V4L2_AV1_REFS_PER_FRAME)
		prev = run->refs[f->primary_ref_frame];
	if (prev && !prev->valid)
		prev = NULL;
	have_map = prev && same_blocks(f, prev) && !resilient;

	ret = set_tiles(ctx, r, run);
	if (ret)
		return ret;

	for (i = 0; i < BIGO_MODES; i++)
		put(r, MODES_REG, MODES_BIT(i), 3, ctx->modes[i]);

	put(r, 0x00c, 16, 1, output);
	put(r, 0x00c, 17, 1, output && hbd);
	put(r, 0x00c, 18, 2, 1);		/* linear, not AFBC */
	put(r, 0x388, 7, 1, hbd);
	put(r, 0x3c8, 23, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_MONO_CHROME));

	put(r, 0x274, 19, 11, w8);
	put(r, 0x278, 1, 10, h8);
	put(r, 0x3b0, 22, 10, h8);
	put(r, 0x3b4, 5, 10, w8);
	put(r, 0x3b4, 18, 10, h8);
	put(r, 0x370, 5, 3, -w & 7);
	put(r, 0x370, 8, 3, -h & 7);
	set_superres(r, f);

	put(r, 0x294, 18, 1, !intra);
	put(r, 0x2e4, 15, 3, f->tx_mode == V4L2_AV1_TX_MODE_ONLY_4X4 ? 0 :
			     f->tx_mode == V4L2_AV1_TX_MODE_LARGEST ? 3 : 4);
	put(r, 0x2e4, 18, 1, coded_lossless(f));
	put(r, 0x394, 1, 1, resilient || (prev && !same_blocks(f, prev)));
	put(r, 0x3a0, 14, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_REDUCED_TX_SET));
	put(r, 0x3a0, 15, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_ALLOW_SCREEN_CONTENT_TOOLS));
	put(r, 0x3a0, 16, 1, intrabc);
	put(r, 0x3a0, 17, 1, !intra && (f->flags & V4L2_AV1_FRAME_FLAG_FORCE_INTEGER_MV));
	put(r, 0x3f8, 17, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_SHOW_FRAME));
	put(r, 0x3f8, 18, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_DUAL_FILTER));
	put(r, 0x3f8, 19, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_JNT_COMP));
	put(r, 0x3f8, 20, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_CDEF));
	put(r, 0x3fc, 3, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_INTRA_EDGE_FILTER));
	put(r, 0x3fc, 4, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_FILTER_INTRA));
	put(r, 0x3d0, 1, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_INTERINTRA_COMPOUND));
	put(r, 0x3d0, 2, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_ENABLE_MASKED_COMPOUND));
	put(r, 0x46c, 19, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_DISABLE_CDF_UPDATE));
	put(r, 0x46c, 24, 1, !!(seq->flags & V4L2_AV1_SEQUENCE_FLAG_USE_128X128_SUPERBLOCK));
	if (!intra) {
		put(r, 0x2e0, 31, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_REFERENCE_SELECT));
		put(r, 0x2e4, 13, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_ALLOW_HIGH_PRECISION_MV));
		put(r, 0x2e4, 14, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_USE_REF_FRAME_MVS));
		put(r, 0x2e4, 19, 3, f->interpolation_filter);
		put(r, 0x41c, 9, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_IS_MOTION_MODE_SWITCHABLE));
		if (f->flags & V4L2_AV1_FRAME_FLAG_SKIP_MODE_PRESENT) {
			put(r, 0x46c, 10, 1, 1);
			put(r, 0x46c, 11, 4, f->skip_mode_frame[0]);
			put(r, 0x46c, 15, 4, f->skip_mode_frame[1]);
		}
		put(r, 0x46c, 25, 1, !!(f->flags & V4L2_AV1_FRAME_FLAG_ALLOW_WARPED_MOTION));
	}

	set_quantization(r, &f->quantization);
	set_segmentation(r, &f->segmentation, intra, have_map);
	set_filters(r, run);
	set_global_motion(ctx, r, run);
	if (!intra || intrabc)
		set_refs(ctx, r, run, intra);
	if (get(r, 0x41c, 13, 1))
		put_addr(r, REG_SEG_MAP, prev->motion.dma);
	set_probs(ctx, r, run, prev, intra);
	if (output && run->grain && (run->grain->flags & V4L2_AV1_FILM_GRAIN_FLAG_APPLY_GRAIN))
		set_grain(ctx, r, run);

	put_addr(r, REG_CUR_DATA, cur->data.dma);
	put_addr(r, REG_CUR_HEADER0, cur->header.dma);
	put_addr(r, REG_CUR_HEADER1, cur->header.dma);
	put_addr(r, REG_CUR_MOTION, cur->motion.dma);
	put_addr(r, REG_WORK_MAIN, ctx->work.dma + WORK_MAIN);
	put_addr(r, REG_WORK_COLUMNS, ctx->work.dma + WORK_COLUMNS);
	put_addr(r, REG_WORK_154, ctx->work.dma + WORK_154);
	put_addr(r, REG_WORK_18C, ctx->work.dma + WORK_18C);
	put_addr(r, REG_WORK_194, ctx->work.dma + WORK_194);
	put_addr(r, REG_WORK_19C, ctx->work.dma + WORK_19C);
	put_addr(r, REG_WORK_1A4, ctx->work.dma + WORK_1A4);
	if (output) {
		dma_addr_t uv = run->dst + run->stride * run->dst_height;

		put_addr(r, REG_OUT_Y, run->dst);
		put_addr(r, REG_OUT_UV, uv);
		put_addr(r, REG_OUT_V, uv + run->stride * run->dst_height / 4);
		put_addr(r, REG_WORK_184, ctx->work.dma + WORK_184);
	}

	ctx->cur = cur;
	ctx->intra = intra;
	ctx->update_probs = !(f->flags & V4L2_AV1_FRAME_FLAG_DISABLE_FRAME_END_UPDATE_CDF);
	return 0;
}

/* Take over what the next frames need, from the registers read back in ctx->regs. */
void bigo_av1_done(struct bigo_ctx *ctx)
{
	const struct av1cdfs *out = ctx->work.cpu + WORK_PROBS_OUT;
	struct bigo_probs *probs = ctx->cur->probs;
	int g, i, k;

	if (ctx->update_probs) {
		struct mvcdfs mv = probs->cdfs.mv_cdf;

		memcpy(&probs->cdfs, out, sizeof(probs->cdfs));
		if (ctx->intra) {
			probs->ndvc = probs->cdfs.mv_cdf;
			probs->cdfs.mv_cdf = mv;
		}
	}

	for (g = 0; g < BIGO_MODES; g += 8) {
		u32 count[8];

		/* Insertion sort, the most frequent first; equal ones keep their order */
		for (i = 0; i < 8; i++) {
			u32 n = get(ctx->regs, COUNTERS_REG, COUNTERS_BIT(g + i), 24);

			for (k = i; k > 0 && count[k - 1] < n; k--) {
				count[k] = count[k - 1];
				ctx->modes[g + k] = ctx->modes[g + k - 1];
			}
			count[k] = n;
			ctx->modes[g + k] = i;
		}
	}
	ctx->cur->valid = true;
}

int bigo_av1_ref_init(struct bigo_ctx *ctx, struct bigo_ref *ref, u32 width, u32 height)
{
	struct bigo_dev *bigo = ctx->bigo;
	u32 w = DIV_ROUND_UP(width, 64), h = DIV_ROUND_UP(height, 64);
	int ret;

	ref->valid = false;
	ref->probs = kzalloc_obj(*ref->probs);
	if (!ref->probs)
		return -ENOMEM;
	ret = bigo_mem_alloc(bigo, &ref->data, w * h * 0x2400, DMA_ATTR_NO_KERNEL_MAPPING);
	if (!ret)
		ret = bigo_mem_alloc(bigo, &ref->header, ALIGN(w * 8, 64) * h * 32,
				     DMA_ATTR_NO_KERNEL_MAPPING);
	if (!ret)
		ret = bigo_mem_alloc(bigo, &ref->motion, w * h * 0x400, 0);
	if (ret)
		bigo_av1_ref_free(ctx, ref);
	return ret;
}

void bigo_av1_ref_free(struct bigo_ctx *ctx, struct bigo_ref *ref)
{
	struct bigo_dev *bigo = ctx->bigo;

	bigo_mem_free(bigo, &ref->data, DMA_ATTR_NO_KERNEL_MAPPING);
	bigo_mem_free(bigo, &ref->header, DMA_ATTR_NO_KERNEL_MAPPING);
	bigo_mem_free(bigo, &ref->motion, 0);
	kfree(ref->probs);
	ref->probs = NULL;
	ref->valid = false;
}

int bigo_av1_start(struct bigo_ctx *ctx)
{
	u32 height = ctx->cap_fmt.fmt.pix_mp.height;
	int ret;

	memcpy(ctx->modes, default_modes, sizeof(ctx->modes));
	ctx->grain = kvzalloc_obj(*ctx->grain);
	if (!ctx->grain)
		return -ENOMEM;
	ret = bigo_mem_alloc(ctx->bigo, &ctx->work, WORK_SIZE, 0);
	if (!ret)
		ret = bigo_mem_alloc(ctx->bigo, &ctx->tables, TABLES_SIZE, 0);
	if (!ret)
		ret = bigo_mem_alloc(ctx->bigo, &ctx->filter, ALIGN(height, 64) / 4 * 0xa0,
				     DMA_ATTR_NO_KERNEL_MAPPING);
	if (ret)
		bigo_av1_stop(ctx);
	return ret;
}

void bigo_av1_stop(struct bigo_ctx *ctx)
{
	bigo_mem_free(ctx->bigo, &ctx->work, 0);
	bigo_mem_free(ctx->bigo, &ctx->tables, 0);
	bigo_mem_free(ctx->bigo, &ctx->filter, DMA_ATTR_NO_KERNEL_MAPPING);
	kvfree(ctx->grain);
	ctx->grain = NULL;
}
