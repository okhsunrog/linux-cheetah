// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google BigOcean AV1 decoder (gs201): V4L2 stateless decoder
 *
 * The output with film grain is separate from the reference frames, which the hardware keeps in its
 * own compressed format in buffers of the driver. So a capture buffer is only written once, and
 * the references are tied to it by its index.
 */
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "bigocean.h"

#define BIGO_NAME		"bigocean"
#define BIGO_PD_STATUS_ON	BIT(0)
#define BIGO_TIMEOUT_MS		500
#define BIGO_AUTOSUSPEND_MS	100
#define BIGO_MIN_SIZE		16

/*
 * Clock rates by frame size. The frame rate is not known here, so they are for 60 Hz; the decoder's
 * are those of the vendor's driver. The memory interface would stay at its lowest rate otherwise,
 * because the CPU has little to do meanwhile, and 2160p would only reach 48 frames per second.
 */
static const struct bigo_level {
	u32 pixels;
	unsigned long rate;
	unsigned long mif;
} bigo_levels[] = {
	{ 0, 95000000, 0 },
	{ 1920 * 1088, 222000000, 0 },
	{ 2560 * 1440, 400000000, 676000000 },
	{ U32_MAX, 620000000, 1014000000 },
};

static inline struct bigo_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct bigo_ctx, fh);
}

static inline struct bigo_ref *vb2_to_ref(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	return &container_of(vbuf, struct bigo_buffer, base.vb)->ref;
}

int bigo_mem_alloc(struct bigo_dev *bigo, struct bigo_mem *mem, size_t size, unsigned long attrs)
{
	mem->size = PAGE_ALIGN(size);
	mem->cpu = dma_alloc_attrs(bigo->dev, mem->size, &mem->dma, GFP_KERNEL | __GFP_ZERO,
				   attrs);
	return mem->cpu ? 0 : -ENOMEM;
}

void bigo_mem_free(struct bigo_dev *bigo, struct bigo_mem *mem, unsigned long attrs)
{
	if (mem->cpu)
		dma_free_attrs(bigo->dev, mem->size, mem->cpu, mem->dma, attrs);
	memset(mem, 0, sizeof(*mem));
}

/* Clocks */

static int bigo_set_level(struct bigo_dev *bigo, unsigned int level)
{
	const struct bigo_level *l = &bigo_levels[level];
	int ret;

	if (level == bigo->level)
		return 0;
	ret = clk_set_min_rate(bigo->mif, l->mif);
	if (!ret)
		ret = clk_set_rate(bigo->clk, l->rate);
	if (ret)
		dev_err_ratelimited(bigo->dev, "cannot set the clocks: %d\n", ret);
	else
		bigo->level = level;
	return ret;
}

/* Only raise them: another stream may need more. They go down when all are idle. */
static int bigo_start_clocks(struct bigo_ctx *ctx)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->cap_fmt.fmt.pix_mp;
	struct bigo_dev *bigo = ctx->bigo;
	unsigned int level = 1;
	int ret;

	while (pix->width * pix->height > bigo_levels[level].pixels)
		level++;
	ret = pm_runtime_resume_and_get(bigo->dev);
	if (ret)
		return ret;
	ret = bigo_set_level(bigo, max(level, bigo->level));
	if (ret)
		pm_runtime_put_autosuspend(bigo->dev);
	return ret;
}

/* Jobs */

static void bigo_finish(struct bigo_ctx *ctx, enum vb2_buffer_state state)
{
	struct bigo_dev *bigo = ctx->bigo;

	pm_runtime_put_autosuspend(bigo->dev);
	v4l2_m2m_buf_done_and_job_finish(bigo->m2m_dev, ctx->fh.m2m_ctx, state);
}

static void *ctrl_data(struct bigo_ctx *ctx, u32 id)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrls, id);

	return ctrl ? ctrl->p_cur.p : NULL;
}

static int bigo_check_frame(struct bigo_ctx *ctx, const struct bigo_run *run)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->cap_fmt.fmt.pix_mp;
	const struct v4l2_ctrl_av1_frame *f = run->frame;
	u32 w = f->frame_width_minus_1 + 1, h = f->frame_height_minus_1 + 1;
	bool superres = f->flags & V4L2_AV1_FRAME_FLAG_USE_SUPERRES;

	if (run->seq->bit_depth != ctx->bit_depth)
		return -EINVAL;
	if (superres ? f->superres_denom < 9 || f->superres_denom > 16 || f->upscaled_width < w :
		       f->upscaled_width != w)
		return -EINVAL;
	if (f->upscaled_width > pix->width || h > pix->height)
		return -EINVAL;
	/*
	 * The hardware derives the stride from the width of the frame, so the lines of a smaller
	 * one are not where the format says. It is still good as a reference, for example as the
	 * lower layer of a scalable stream.
	 */
	ctx->wrong_stride = ALIGN(f->upscaled_width, 64) << (ctx->bit_depth > 8) != run->stride;
	return 0;
}

static int bigo_setup_job(struct bigo_ctx *ctx, struct vb2_v4l2_buffer *src,
			  struct vb2_v4l2_buffer *dst)
{
	const struct v4l2_pix_format_mplane *pix = &ctx->cap_fmt.fmt.pix_mp;
	struct vb2_queue *cap_q = v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
						  V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
	const struct v4l2_ctrl *tiles = v4l2_ctrl_find(&ctx->ctrls,
						       V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY);
	struct bigo_run run = {
		.seq = ctrl_data(ctx, V4L2_CID_STATELESS_AV1_SEQUENCE),
		.frame = ctrl_data(ctx, V4L2_CID_STATELESS_AV1_FRAME),
		.grain = ctrl_data(ctx, V4L2_CID_STATELESS_AV1_FILM_GRAIN),
		.tiles = tiles->p_cur.p,
		.num_tiles = tiles->elems,
		.src = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0),
		.src_size = vb2_get_plane_payload(&src->vb2_buf, 0),
		.dst = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0),
		.stride = pix->plane_fmt[0].bytesperline,
		.dst_height = pix->height,
		.cur = vb2_to_ref(&dst->vb2_buf),
	};
	int i, ret;

	ret = bigo_check_frame(ctx, &run);
	if (ret)
		return ret;

	for (i = 0; i < V4L2_AV1_REFS_PER_FRAME; i++) {
		int slot = run.frame->ref_frame_idx[i];
		struct vb2_buffer *vb = NULL;

		if (slot >= 0 && slot < V4L2_AV1_TOTAL_REFS_PER_FRAME)
			vb = vb2_find_buffer(cap_q, run.frame->reference_frame_ts[slot]);
		/* A missing reference gives a wrong picture, but no access outside. */
		run.refs[i] = vb && vb2_to_ref(vb)->valid ? vb2_to_ref(vb) : run.cur;
	}
	return bigo_av1_prepare(ctx, &run);
}

static void bigo_device_run(void *priv)
{
	struct bigo_ctx *ctx = priv;
	struct bigo_dev *bigo = ctx->bigo;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	struct media_request *req = src->vb2_buf.req_obj.req;
	u32 stat;
	int ret;

	if (req)
		v4l2_ctrl_request_setup(req, &ctx->ctrls);
	v4l2_m2m_buf_copy_metadata(src, dst);
	ret = bigo_setup_job(ctx, src, dst);
	if (req)
		v4l2_ctrl_request_complete(req, &ctx->ctrls);
	if (!ret)
		ret = bigo_start_clocks(ctx);
	if (ret) {
		dev_dbg(bigo->dev, "cannot decode this frame: %d\n", ret);
		v4l2_m2m_buf_done_and_job_finish(bigo->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_ERROR);
		return;
	}

	schedule_delayed_work(&bigo->watchdog, msecs_to_jiffies(BIGO_TIMEOUT_MS));
	memcpy_toio(bigo->base, ctx->regs, sizeof(ctx->regs));
	/* The tables have to be in memory before the start. */
	wmb();
	stat = readl(bigo->base + BIGO_REG_STAT);
	writel(stat | BIGO_STAT_ENABLE, bigo->base + BIGO_REG_STAT);
}

static irqreturn_t bigo_irq(int irq, void *arg)
{
	struct bigo_dev *bigo = arg;
	u32 stat = readl(bigo->base + BIGO_REG_STAT);

	if (!(stat & BIGO_STAT_IRQ))
		return IRQ_NONE;

	bigo->status = stat;
	writel(stat & ~BIGO_STAT_IRQMASK, bigo->base + BIGO_REG_STAT);
	return IRQ_WAKE_THREAD;
}

static void bigo_wait_idle(struct bigo_dev *bigo)
{
	u32 stat;

	if (readl_poll_timeout(bigo->base + BIGO_REG_STAT, stat, !(stat & BIGO_STAT_ENABLE), 20,
			       10000))
		dev_err(bigo->dev, "still running, status %#x\n", stat);
}

static irqreturn_t bigo_irq_thread(int irq, void *arg)
{
	struct bigo_dev *bigo = arg;
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;
	struct bigo_ctx *ctx;

	/* The watchdog finishes the job if it was first. */
	if (!cancel_delayed_work(&bigo->watchdog))
		return IRQ_HANDLED;
	ctx = v4l2_m2m_get_curr_priv(bigo->m2m_dev);
	if (WARN_ON(!ctx))
		return IRQ_HANDLED;

	bigo_wait_idle(bigo);
	if (bigo->status & (BIGO_STAT_TIMEOUT | BIGO_STAT_BUS_ERROR | BIGO_STAT_DEC_ERROR)) {
		dev_err_ratelimited(bigo->dev, "decoding failed, status %#x\n", bigo->status);
		state = VB2_BUF_STATE_ERROR;
	} else {
		memcpy_fromio(ctx->regs, bigo->base, sizeof(ctx->regs));
		bigo_av1_done(ctx);
		if (ctx->wrong_stride)
			state = VB2_BUF_STATE_ERROR;
	}
	bigo_finish(ctx, state);
	return IRQ_HANDLED;
}

static void bigo_watchdog(struct work_struct *work)
{
	struct bigo_dev *bigo = container_of(to_delayed_work(work), struct bigo_dev, watchdog);
	struct bigo_ctx *ctx = v4l2_m2m_get_curr_priv(bigo->m2m_dev);
	u32 stat;

	if (!ctx)
		return;
	stat = readl(bigo->base + BIGO_REG_STAT);
	dev_err(bigo->dev, "timeout, status %#x\n", stat);
	writel(stat & ~(BIGO_STAT_ENABLE | BIGO_STAT_IRQMASK), bigo->base + BIGO_REG_STAT);
	bigo_wait_idle(bigo);
	bigo_finish(ctx, VB2_BUF_STATE_ERROR);
}

static const struct v4l2_m2m_ops bigo_m2m_ops = {
	.device_run = bigo_device_run,
};

/* Formats */

static u32 bigo_pixfmt(const struct bigo_ctx *ctx)
{
	return ctx->bit_depth > 8 ? V4L2_PIX_FMT_P010 : V4L2_PIX_FMT_NV12;
}

static void bigo_fill_cap_fmt(struct bigo_ctx *ctx, struct v4l2_pix_format_mplane *pix)
{
	const struct v4l2_pix_format_mplane *out = &ctx->out_fmt.fmt.pix_mp;

	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	memset(pix->reserved, 0, sizeof(pix->reserved));
	pix->pixelformat = bigo_pixfmt(ctx);
	pix->width = ALIGN(clamp(out->width, BIGO_MIN_SIZE, BIGO_MAX_SIZE), 8);
	pix->height = ALIGN(clamp(out->height, BIGO_MIN_SIZE, BIGO_MAX_SIZE), 16);
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	pix->colorspace = out->colorspace;
	pix->ycbcr_enc = out->ycbcr_enc;
	pix->quantization = out->quantization;
	pix->xfer_func = out->xfer_func;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = ALIGN(pix->width, 64) << (ctx->bit_depth > 8);
	pix->plane_fmt[0].sizeimage = pix->plane_fmt[0].bytesperline * pix->height * 3 / 2;
}

static void bigo_fill_out_fmt(struct v4l2_pix_format_mplane *pix)
{
	u32 size = pix->plane_fmt[0].sizeimage;

	pix->pixelformat = V4L2_PIX_FMT_AV1_FRAME;
	pix->width = clamp(pix->width, BIGO_MIN_SIZE, BIGO_MAX_SIZE);
	pix->height = clamp(pix->height, BIGO_MIN_SIZE, BIGO_MAX_SIZE);
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;
	pix->num_planes = 1;
	memset(pix->reserved, 0, sizeof(pix->reserved));
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	/* A compressed frame can be larger than this, but hardly is. */
	size = max3(size, pix->width * pix->height, SZ_64K);
	pix->plane_fmt[0].sizeimage = min_t(u32, size, SZ_64M);
}

static int bigo_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, BIGO_NAME, sizeof(cap->driver));
	strscpy(cap->card, BIGO_NAME, sizeof(cap->card));
	return 0;
}

static int bigo_enum_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_AV1_FRAME;
	return 0;
}

static int bigo_enum_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = bigo_pixfmt(file_to_ctx(file));
	return 0;
}

static int bigo_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *f)
{
	if (f->index || f->pixel_format != V4L2_PIX_FMT_AV1_FRAME)
		return -EINVAL;
	f->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;
	f->stepwise.min_width = BIGO_MIN_SIZE;
	f->stepwise.max_width = BIGO_MAX_SIZE;
	f->stepwise.step_width = 1;
	f->stepwise.min_height = BIGO_MIN_SIZE;
	f->stepwise.max_height = BIGO_MAX_SIZE;
	f->stepwise.step_height = 1;
	return 0;
}

static int bigo_g_out(struct file *file, void *priv, struct v4l2_format *f)
{
	*f = file_to_ctx(file)->out_fmt;
	return 0;
}

static int bigo_g_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	*f = file_to_ctx(file)->cap_fmt;
	return 0;
}

static int bigo_try_out(struct file *file, void *priv, struct v4l2_format *f)
{
	bigo_fill_out_fmt(&f->fmt.pix_mp);
	return 0;
}

static int bigo_try_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	/* No scaling: the size is that of the stream. */
	bigo_fill_cap_fmt(file_to_ctx(file), &f->fmt.pix_mp);
	return 0;
}

static int bigo_s_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bigo_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_queue *cap_q = v4l2_m2m_get_vq(m2m, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);

	/* The capture format follows this one. */
	if (vb2_is_busy(v4l2_m2m_get_vq(m2m, f->type)) || vb2_is_busy(cap_q))
		return -EBUSY;
	bigo_fill_out_fmt(&f->fmt.pix_mp);
	ctx->out_fmt = *f;
	bigo_fill_cap_fmt(ctx, &ctx->cap_fmt.fmt.pix_mp);
	return 0;
}

static int bigo_s_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct bigo_ctx *ctx = file_to_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	bigo_fill_cap_fmt(ctx, &f->fmt.pix_mp);
	ctx->cap_fmt = *f;
	return 0;
}

static const struct v4l2_ioctl_ops bigo_ioctl_ops = {
	.vidioc_querycap = bigo_querycap,
	.vidioc_enum_framesizes = bigo_enum_framesizes,
	.vidioc_enum_fmt_vid_out = bigo_enum_out,
	.vidioc_enum_fmt_vid_cap = bigo_enum_cap,
	.vidioc_g_fmt_vid_out_mplane = bigo_g_out,
	.vidioc_g_fmt_vid_cap_mplane = bigo_g_cap,
	.vidioc_try_fmt_vid_out_mplane = bigo_try_out,
	.vidioc_try_fmt_vid_cap_mplane = bigo_try_cap,
	.vidioc_s_fmt_vid_out_mplane = bigo_s_out,
	.vidioc_s_fmt_vid_cap_mplane = bigo_s_cap,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_remove_bufs = v4l2_m2m_ioctl_remove_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_decoder_cmd = v4l2_m2m_ioctl_stateless_decoder_cmd,
	.vidioc_try_decoder_cmd = v4l2_m2m_ioctl_stateless_try_decoder_cmd,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* Controls */

static int bigo_try_ctrl(struct v4l2_ctrl *ctrl)
{
	const struct v4l2_ctrl_av1_sequence *seq;

	if (ctrl->id != V4L2_CID_STATELESS_AV1_SEQUENCE)
		return 0;
	seq = ctrl->p_new.p_av1_sequence;
	/* Main profile */
	return seq->seq_profile || (seq->bit_depth != 8 && seq->bit_depth != 10) ? -EINVAL : 0;
}

static int bigo_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bigo_ctx *ctx = container_of(ctrl->handler, struct bigo_ctx, ctrls);
	const struct v4l2_ctrl_av1_sequence *seq;

	if (ctrl->id != V4L2_CID_STATELESS_AV1_SEQUENCE)
		return 0;
	seq = ctrl->p_new.p_av1_sequence;
	if (seq->bit_depth == ctx->bit_depth)
		return 0;
	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;
	ctx->bit_depth = seq->bit_depth;
	bigo_fill_cap_fmt(ctx, &ctx->cap_fmt.fmt.pix_mp);
	return 0;
}

static const struct v4l2_ctrl_ops bigo_ctrl_ops = {
	.try_ctrl = bigo_try_ctrl,
	.s_ctrl = bigo_s_ctrl,
};

static const struct v4l2_ctrl_config bigo_ctrls[] = {
	{ .id = V4L2_CID_STATELESS_AV1_SEQUENCE, .ops = &bigo_ctrl_ops },
	{ .id = V4L2_CID_STATELESS_AV1_FRAME },
	{ .id = V4L2_CID_STATELESS_AV1_TILE_GROUP_ENTRY, .dims = { BIGO_MAX_TILES } },
	{ .id = V4L2_CID_STATELESS_AV1_FILM_GRAIN },
	{
		.id = V4L2_CID_MPEG_VIDEO_AV1_PROFILE,
		.min = V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN,
		.max = V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN,
		.def = V4L2_MPEG_VIDEO_AV1_PROFILE_MAIN,
	},
};

static int bigo_init_ctrls(struct bigo_ctx *ctx)
{
	int i;

	v4l2_ctrl_handler_init(&ctx->ctrls, ARRAY_SIZE(bigo_ctrls));
	for (i = 0; i < ARRAY_SIZE(bigo_ctrls); i++)
		v4l2_ctrl_new_custom(&ctx->ctrls, &bigo_ctrls[i], NULL);
	if (ctx->ctrls.error) {
		int ret = ctx->ctrls.error;

		v4l2_ctrl_handler_free(&ctx->ctrls);
		return ret;
	}
	ctx->fh.ctrl_handler = &ctx->ctrls;
	return v4l2_ctrl_handler_setup(&ctx->ctrls);
}

/* Queues */

static const struct v4l2_pix_format_mplane *bigo_q_fmt(struct vb2_queue *q)
{
	struct bigo_ctx *ctx = vb2_get_drv_priv(q);

	return V4L2_TYPE_IS_OUTPUT(q->type) ? &ctx->out_fmt.fmt.pix_mp : &ctx->cap_fmt.fmt.pix_mp;
}

static int bigo_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			    unsigned int *num_planes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	u32 size = bigo_q_fmt(q)->plane_fmt[0].sizeimage;

	if (*num_planes)
		return *num_planes != 1 || sizes[0] < size ? -EINVAL : 0;
	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int bigo_buf_init(struct vb2_buffer *vb)
{
	struct bigo_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *pix = &ctx->cap_fmt.fmt.pix_mp;

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		return 0;
	return bigo_av1_ref_init(ctx, vb2_to_ref(vb), pix->width, pix->height);
}

static void bigo_buf_cleanup(struct vb2_buffer *vb)
{
	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type))
		bigo_av1_ref_free(vb2_get_drv_priv(vb->vb2_queue), vb2_to_ref(vb));
}

static int bigo_buf_prepare(struct vb2_buffer *vb)
{
	u32 size = bigo_q_fmt(vb->vb2_queue)->plane_fmt[0].sizeimage;

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		return 0;
	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static int bigo_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;
	return 0;
}

static void bigo_buf_queue(struct vb2_buffer *vb)
{
	struct bigo_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void bigo_buf_request_complete(struct vb2_buffer *vb)
{
	struct bigo_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrls);
}

static void bigo_return_buffers(struct vb2_queue *q, enum vb2_buffer_state state)
{
	struct bigo_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	while (true) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req, &ctx->ctrls);
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int bigo_start_streaming(struct vb2_queue *q, unsigned int count)
{
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		return 0;

	ret = bigo_av1_start(vb2_get_drv_priv(q));
	if (ret)
		bigo_return_buffers(q, VB2_BUF_STATE_QUEUED);
	return ret;
}

/* The m2m core has waited for the running job. */
static void bigo_stop_streaming(struct vb2_queue *q)
{
	bigo_return_buffers(q, VB2_BUF_STATE_ERROR);
	if (V4L2_TYPE_IS_CAPTURE(q->type))
		bigo_av1_stop(vb2_get_drv_priv(q));
}

static const struct vb2_ops bigo_queue_ops = {
	.queue_setup = bigo_queue_setup,
	.buf_init = bigo_buf_init,
	.buf_cleanup = bigo_buf_cleanup,
	.buf_prepare = bigo_buf_prepare,
	.buf_queue = bigo_buf_queue,
	.buf_out_validate = bigo_buf_out_validate,
	.buf_request_complete = bigo_buf_request_complete,
	.start_streaming = bigo_start_streaming,
	.stop_streaming = bigo_stop_streaming,
};

static int bigo_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct bigo_ctx *ctx = priv;
	int ret;

	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src->io_modes = VB2_MMAP | VB2_DMABUF;
	src->drv_priv = ctx;
	src->ops = &bigo_queue_ops;
	src->mem_ops = &vb2_dma_contig_memops;
	src->dma_attrs = DMA_ATTR_ALLOC_SINGLE_PAGES | DMA_ATTR_NO_KERNEL_MAPPING;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->bigo->vdev_lock;
	src->dev = ctx->bigo->dev;
	src->supports_requests = true;
	src->requires_requests = true;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst->io_modes = VB2_MMAP | VB2_DMABUF;
	dst->drv_priv = ctx;
	dst->ops = &bigo_queue_ops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->dma_attrs = DMA_ATTR_ALLOC_SINGLE_PAGES | DMA_ATTR_NO_KERNEL_MAPPING;
	dst->buf_struct_size = sizeof(struct bigo_buffer);
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->bigo->vdev_lock;
	dst->dev = ctx->bigo->dev;
	return vb2_queue_init(dst);
}

/* Device */

static int bigo_open(struct file *file)
{
	struct bigo_dev *bigo = video_drvdata(file);
	struct bigo_ctx *ctx;
	int ret;

	ctx = kvzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->bigo = bigo;
	ctx->bit_depth = 8;
	ctx->out_fmt.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	ctx->out_fmt.fmt.pix_mp.width = BIGO_MIN_SIZE;
	ctx->out_fmt.fmt.pix_mp.height = BIGO_MIN_SIZE;
	bigo_fill_out_fmt(&ctx->out_fmt.fmt.pix_mp);
	ctx->cap_fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	bigo_fill_cap_fmt(ctx, &ctx->cap_fmt.fmt.pix_mp);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(bigo->m2m_dev, ctx, bigo_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}
	ret = bigo_init_ctrls(ctx);
	if (ret)
		goto err_m2m;
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_m2m:
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kvfree(ctx);
	return ret;
}

static int bigo_release(struct file *file)
{
	struct bigo_ctx *ctx = file_to_ctx(file);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kvfree(ctx);
	return 0;
}

static const struct v4l2_file_operations bigo_fops = {
	.owner = THIS_MODULE,
	.open = bigo_open,
	.release = bigo_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int bigo_req_validate(struct media_request *req)
{
	unsigned int count = vb2_request_buffer_cnt(req);

	if (!count)
		return -ENOENT;
	if (count > 1)
		return -EINVAL;
	return vb2_request_validate(req);
}

static const struct media_device_ops bigo_media_ops = {
	.req_validate = bigo_req_validate,
	.req_queue = v4l2_m2m_request_queue,
};

static int bigo_register(struct bigo_dev *bigo)
{
	struct video_device *vdev = &bigo->vdev;
	int ret;

	ret = v4l2_device_register(bigo->dev, &bigo->v4l2_dev);
	if (ret)
		return ret;
	bigo->m2m_dev = v4l2_m2m_init(&bigo_m2m_ops);
	if (IS_ERR(bigo->m2m_dev)) {
		ret = PTR_ERR(bigo->m2m_dev);
		goto err_v4l2;
	}

	bigo->mdev.dev = bigo->dev;
	strscpy(bigo->mdev.model, BIGO_NAME, sizeof(bigo->mdev.model));
	media_device_init(&bigo->mdev);
	bigo->mdev.ops = &bigo_media_ops;
	bigo->v4l2_dev.mdev = &bigo->mdev;

	strscpy(vdev->name, BIGO_NAME, sizeof(vdev->name));
	vdev->lock = &bigo->vdev_lock;
	vdev->v4l2_dev = &bigo->v4l2_dev;
	vdev->fops = &bigo_fops;
	vdev->ioctl_ops = &bigo_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_VIDEO_M2M_MPLANE;
	video_set_drvdata(vdev, bigo);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_media;
	ret = v4l2_m2m_register_media_controller(bigo->m2m_dev, vdev,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto err_video;
	ret = media_device_register(&bigo->mdev);
	if (ret)
		goto err_mc;
	return 0;

err_mc:
	v4l2_m2m_unregister_media_controller(bigo->m2m_dev);
err_video:
	video_unregister_device(vdev);
err_media:
	media_device_cleanup(&bigo->mdev);
	v4l2_m2m_release(bigo->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&bigo->v4l2_dev);
	return ret;
}

/* A register access with the power domain off resets the SoC. */
static int bigo_check_power(struct device *dev)
{
	struct regmap *pmu;
	unsigned int reg, val;
	int ret;

	pmu = syscon_regmap_lookup_by_phandle_args(dev->of_node, "samsung,pmu-syscon", 1, &reg);
	if (IS_ERR(pmu))
		return dev_err_probe(dev, PTR_ERR(pmu), "no PMU regmap\n");
	ret = regmap_read(pmu, reg, &val);
	if (ret)
		return dev_err_probe(dev, ret, "no power domain status\n");
	if (!(val & BIGO_PD_STATUS_ON))
		return dev_err_probe(dev, -ENXIO, "power domain is off (%#x)\n", val);
	return 0;
}

static int bigo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bigo_dev *bigo;
	int irq, ret;

	bigo = devm_kzalloc(dev, sizeof(*bigo), GFP_KERNEL);
	if (!bigo)
		return -ENOMEM;
	bigo->dev = dev;
	mutex_init(&bigo->vdev_lock);
	INIT_DELAYED_WORK(&bigo->watchdog, bigo_watchdog);
	platform_set_drvdata(pdev, bigo);

	ret = bigo_check_power(dev);
	if (ret)
		return ret;
	bigo->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(bigo->base))
		return PTR_ERR(bigo->base);
	bigo->clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(bigo->clk))
		return dev_err_probe(dev, PTR_ERR(bigo->clk), "no clock\n");
	bigo->mif = devm_clk_get_optional(dev, "mif");
	if (IS_ERR(bigo->mif))
		return dev_err_probe(dev, PTR_ERR(bigo->mif), "no memory clock\n");
	ret = clk_set_rate(bigo->clk, bigo_levels[0].rate);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set the clock\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, bigo_irq, bigo_irq_thread, 0, dev_name(dev),
					bigo);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, BIGO_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = bigo_register(bigo);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register\n");
	dev_info(dev, "AV1 decoder %#x as %s\n", readl(bigo->base + BIGO_REG_PRODUCT),
		 video_device_node_name(&bigo->vdev));
	return 0;
}

static void bigo_remove(struct platform_device *pdev)
{
	struct bigo_dev *bigo = platform_get_drvdata(pdev);

	media_device_unregister(&bigo->mdev);
	v4l2_m2m_unregister_media_controller(bigo->m2m_dev);
	video_unregister_device(&bigo->vdev);
	media_device_cleanup(&bigo->mdev);
	v4l2_m2m_release(bigo->m2m_dev);
	v4l2_device_unregister(&bigo->v4l2_dev);
	cancel_delayed_work_sync(&bigo->watchdog);
	/* Do not leave the clocks up if the autosuspend is still pending. */
	pm_runtime_suspend(&pdev->dev);
}

/* The power domain stays on; only the clocks go down. */
static int bigo_runtime_suspend(struct device *dev)
{
	return bigo_set_level(dev_get_drvdata(dev), 0);
}

static int bigo_runtime_resume(struct device *dev)
{
	return 0;
}

static int bigo_suspend(struct device *dev)
{
	struct bigo_dev *bigo = dev_get_drvdata(dev);
	int ret;

	v4l2_m2m_suspend(bigo->m2m_dev);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		v4l2_m2m_resume(bigo->m2m_dev);
	return ret;
}

static int bigo_resume(struct device *dev)
{
	struct bigo_dev *bigo = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	v4l2_m2m_resume(bigo->m2m_dev);
	return ret;
}

static const struct dev_pm_ops bigo_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(bigo_suspend, bigo_resume)
	RUNTIME_PM_OPS(bigo_runtime_suspend, bigo_runtime_resume, NULL)
};

static const struct of_device_id bigo_of_match[] = {
	{ .compatible = "google,gs201-bigocean" },
	{ }
};
MODULE_DEVICE_TABLE(of, bigo_of_match);

static struct platform_driver bigo_driver = {
	.probe = bigo_probe,
	.remove = bigo_remove,
	.driver = {
		.name = BIGO_NAME,
		.of_match_table = bigo_of_match,
		.pm = pm_ptr(&bigo_pm_ops),
	},
};
module_platform_driver(bigo_driver);

MODULE_DESCRIPTION("Google BigOcean AV1 decoder");
MODULE_LICENSE("GPL");
