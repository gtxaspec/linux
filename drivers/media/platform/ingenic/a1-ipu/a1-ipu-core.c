// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic A1 IPU: V4L2 memory-to-memory driver of the 2D engine.
 *
 * Scales, crops, flips and converts frames in memory. The source is YUV (NV12,
 * NV21, NV16, NV61) or RGB, the destination RGB; the colour matrix of a YUV
 * source follows the colorimetry of the OUTPUT queue. The block has no power
 * management and the platform no system sleep, so there is nothing to do on
 * suspend.
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <media/v4l2-common.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>

#include "a1-ipu.h"

#define A1IPU_DEF_WIDTH		640
#define A1IPU_DEF_HEIGHT	480

/*
 * The names are those of V4L2: the byte order in memory. The block names its
 * 32 bit orders by the value (ARGB, ABGR, RGBA, BGRA, most significant byte
 * first), so XBGR32 is its order 0 and RGBX32, BGRX32 and XRGB32 are its
 * orders 5, 8 and 13.
 */
static const struct a1ipu_fmt a1ipu_formats[] = {
	{ V4L2_PIX_FMT_XBGR32, A1IPU_T_ARGB8888, 0, 4, false, false },
	{ V4L2_PIX_FMT_RGBX32, A1IPU_T_ARGB8888, 5, 4, false, false },
	{ V4L2_PIX_FMT_BGRX32, A1IPU_T_ARGB8888, 8, 4, false, false },
	{ V4L2_PIX_FMT_XRGB32, A1IPU_T_ARGB8888, 13, 4, false, false },
	{ V4L2_PIX_FMT_BGR24, A1IPU_T_RGB888, 0, 3, false, false },
	{ V4L2_PIX_FMT_RGB24, A1IPU_T_RGB888, 5, 3, false, false },
	{ V4L2_PIX_FMT_RGB565, A1IPU_T_RGB565, 0, 2, false, false },
	{ V4L2_PIX_FMT_ABGR32, A1IPU_T_ARGB8888, 0, 4, false, true },
	{ V4L2_PIX_FMT_RGBA32, A1IPU_T_ARGB8888, 5, 4, false, true },
	{ V4L2_PIX_FMT_BGRA32, A1IPU_T_ARGB8888, 8, 4, false, true },
	{ V4L2_PIX_FMT_ARGB32, A1IPU_T_ARGB8888, 13, 4, false, true },
	{ V4L2_PIX_FMT_NV12, A1IPU_T_NV12, 0, 1, true, false },
	{ V4L2_PIX_FMT_NV21, A1IPU_T_NV21, 0, 1, true, false },
	{ V4L2_PIX_FMT_NV16, A1IPU_T_NV16, 0, 1, true, false },
	{ V4L2_PIX_FMT_NV61, A1IPU_T_NV61, 0, 1, true, false },
};

/*
 * A destination is RGB without alpha: the block writes zero alpha for a
 * YUV source, which a consumer takes for transparent, so there is no format
 * with alpha to write.
 */
static bool a1ipu_fmt_ok(const struct a1ipu_fmt *f, bool capture)
{
	return !capture || (!f->yuv && !f->alpha);
}

const struct a1ipu_fmt *a1ipu_find_fmt(u32 fourcc, bool capture)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(a1ipu_formats); i++)
		if (a1ipu_formats[i].fourcc == fourcc && a1ipu_fmt_ok(&a1ipu_formats[i], capture))
			return &a1ipu_formats[i];
	return NULL;
}

const struct a1ipu_fmt *a1ipu_enum_fmt(unsigned int index, bool capture)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(a1ipu_formats); i++)
		if (a1ipu_fmt_ok(&a1ipu_formats[i], capture) && !index--)
			return &a1ipu_formats[i];
	return NULL;
}

static bool a1ipu_axis_ok(u32 in, u32 out)
{
	return out * A1IPU_MAX_SCALE >= in && in * A1IPU_MAX_SCALE >= out;
}

bool a1ipu_scale_ok(const struct v4l2_rect *in, const struct v4l2_rect *out)
{
	return a1ipu_axis_ok(in->width, out->width) &&
	       a1ipu_axis_ok(in->height, out->height);
}

static struct a1ipu_frame *a1ipu_get_frame(struct a1ipu_ctx *ctx, enum v4l2_buf_type type)
{
	if (type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return &ctx->in;
	if (type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return &ctx->out;
	return NULL;
}

/* ---- the job ---------------------------------------------------------------- */

/*
 * A job takes a few milliseconds, and thirty times that when writers keep
 * the memory busy, so the time after which the block is reset is generous: 2 s
 * and 1 s more for each 4 million pixels, which is also what a hung block
 * costs a stream.
 */
static unsigned int a1ipu_timeout_ms(const struct a1ipu_ctx *ctx)
{
	u32 in = ctx->in.crop.width * ctx->in.crop.height;
	u32 out = ctx->out.crop.width * ctx->out.crop.height;

	return 2000 + max(in, out) / 4096;
}

static void a1ipu_device_run(void *priv)
{
	struct a1ipu_ctx *ctx = priv;
	struct a1ipu_dev *ipu = ctx->ipu;
	struct vb2_v4l2_buffer *src, *dst;
	unsigned long flags;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	src->sequence = ctx->osequence++;

	spin_lock_irqsave(&ipu->slock, flags);
	ipu->curr = ctx;
	ipu->failed = false;
	ipu->timeout_ms = a1ipu_timeout_ms(ctx);
	ipu->deadline = jiffies + msecs_to_jiffies(ipu->timeout_ms);
	if (ipu->gone || ipu->wedged) {
		/*
		 * The watchdog fails the job at once, and after a reset that
		 * did not work it tries the reset again.
		 */
		ipu->failed = true;
		mod_delayed_work(system_percpu_wq, &ipu->wd, 0);
	} else {
		ctx->job_x = ctx->tx;
		ctx->job_y = ctx->ty;
		/* armed first: the end of the job cancels it */
		schedule_delayed_work(&ipu->wd, msecs_to_jiffies(ipu->timeout_ms));
		a1ipu_hw_start(ctx, vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0),
			       vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	}
	spin_unlock_irqrestore(&ipu->slock, flags);
}

/* the job of ctx is over; ipu->curr was taken by the caller */
static void a1ipu_job_done(struct a1ipu_dev *ipu, struct a1ipu_ctx *ctx,
			   enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *src, *dst;

	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_buf_copy_metadata(src, dst);
	dst->sequence = ctx->csequence++;
	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_job_finish(ipu->m2m_dev, ctx->fh.m2m_ctx);
}

static irqreturn_t a1ipu_isr(int irq, void *data)
{
	struct a1ipu_dev *ipu = data;
	struct a1ipu_ctx *ctx = NULL;
	bool failed = false;
	unsigned long flags;
	u32 st;

	spin_lock_irqsave(&ipu->slock, flags);
	st = a1ipu_hw_irq(ipu);
	if (!st) {
		spin_unlock_irqrestore(&ipu->slock, flags);
		return IRQ_NONE;
	}
	/* a chain raises an interrupt when it starts: only its end counts */
	if (ipu->curr && (st & A1IPU_IRQ_DONE)) {
		ctx = ipu->curr;
		ipu->curr = NULL;
		/* the end came before the watchdog got to an earlier error */
		if (ipu->failed)
			st |= A1IPU_IRQ_ERR;
		ipu->failed = false;
	} else if (ipu->curr && (st & A1IPU_IRQ_ERR)) {
		/* an error with the chain still going: reset before the buffers go back */
		ipu->failed = true;
		failed = true;
	}
	spin_unlock_irqrestore(&ipu->slock, flags);

	if (ctx) {
		cancel_delayed_work(&ipu->wd);
		a1ipu_job_done(ipu, ctx, st & A1IPU_IRQ_ERR ? VB2_BUF_STATE_ERROR :
							      VB2_BUF_STATE_DONE);
	} else if (failed) {
		mod_delayed_work(system_percpu_wq, &ipu->wd, 0);
	}
	return IRQ_HANDLED;
}

static void a1ipu_watchdog(struct work_struct *work)
{
	struct a1ipu_dev *ipu = container_of(work, struct a1ipu_dev, wd.work);
	struct a1ipu_ctx *ctx;
	unsigned long flags;
	bool gone, failed;
	int ret = 0;

	spin_lock_irqsave(&ipu->slock, flags);
	ctx = ipu->curr;
	failed = ipu->failed;
	/* the job this was armed for may be over and a younger one running */
	if (ctx && !failed && time_before(jiffies, ipu->deadline)) {
		mod_delayed_work(system_percpu_wq, &ipu->wd, ipu->deadline - jiffies);
		ctx = NULL;
	}
	if (ctx) {
		ipu->curr = NULL;
		ipu->failed = false;
	}
	gone = ipu->gone;
	spin_unlock_irqrestore(&ipu->slock, flags);
	if (!ctx)
		return;

	if (!gone) {
		if (!failed)
			dev_err(ipu->dev, "job did not finish in %u ms, resetting\n",
				ipu->timeout_ms);
		ret = a1ipu_hw_reset(ipu);
		if (ret)
			dev_err(ipu->dev, "the block does not come out of reset\n");
		spin_lock_irqsave(&ipu->slock, flags);
		ipu->wedged = ret;
		spin_unlock_irqrestore(&ipu->slock, flags);
	}
	a1ipu_job_done(ipu, ctx, VB2_BUF_STATE_ERROR);
}

static const struct v4l2_m2m_ops a1ipu_m2m_ops = {
	.device_run = a1ipu_device_run,
};

/* ---- queues ----------------------------------------------------------------- */

static int a1ipu_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			     unsigned int *nplanes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct a1ipu_ctx *ctx = vb2_get_drv_priv(vq);
	struct a1ipu_frame *f = a1ipu_get_frame(ctx, vq->type);

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < f->pix.sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = f->pix.sizeimage;
	return 0;
}

static int a1ipu_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct a1ipu_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct a1ipu_frame *f = a1ipu_get_frame(ctx, vb->vb2_queue->type);

	if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		if (vbuf->field == V4L2_FIELD_ANY)
			vbuf->field = V4L2_FIELD_NONE;
		if (vbuf->field != V4L2_FIELD_NONE)
			return -EINVAL;
	}
	if (vb2_plane_size(vb, 0) < f->pix.sizeimage)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, f->pix.sizeimage);
	return 0;
}

static void a1ipu_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct a1ipu_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void a1ipu_return_buffers(struct vb2_queue *q, enum vb2_buffer_state state)
{
	struct a1ipu_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int a1ipu_prepare_streaming(struct vb2_queue *q)
{
	struct a1ipu_ctx *ctx = vb2_get_drv_priv(q);

	/* the other queue's streamon cannot race: both take the queue lock */
	if (vb2_is_streaming(v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
					     V4L2_TYPE_IS_OUTPUT(q->type) ?
					     V4L2_BUF_TYPE_VIDEO_CAPTURE :
					     V4L2_BUF_TYPE_VIDEO_OUTPUT)) &&
	    !a1ipu_scale_ok(&ctx->in.crop, &ctx->out.crop))
		return -EINVAL;
	return 0;
}

static int a1ipu_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct a1ipu_ctx *ctx = vb2_get_drv_priv(q);

	if (V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->osequence = 0;
	else
		ctx->csequence = 0;
	return 0;
}

static void a1ipu_stop_streaming(struct vb2_queue *q)
{
	a1ipu_return_buffers(q, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops a1ipu_qops = {
	.queue_setup = a1ipu_queue_setup,
	.buf_prepare = a1ipu_buf_prepare,
	.buf_queue = a1ipu_buf_queue,
	.prepare_streaming = a1ipu_prepare_streaming,
	.start_streaming = a1ipu_start_streaming,
	.stop_streaming = a1ipu_stop_streaming,
};

static int a1ipu_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct a1ipu_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->ops = &a1ipu_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->ipu->lock;
	src_vq->dev = ctx->ipu->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->ops = &a1ipu_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	/* lets a program that reads the frames ask for cached buffers */
	dst_vq->allow_cache_hints = true;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->ipu->lock;
	dst_vq->dev = ctx->ipu->dev;
	return vb2_queue_init(dst_vq);
}

/* ---- formats ---------------------------------------------------------------- */

/* the transfer function is only labelled, the block does not touch it */
static void a1ipu_xfer_func(struct v4l2_pix_format *pix)
{
	if (pix->xfer_func != V4L2_XFER_FUNC_709 && pix->xfer_func != V4L2_XFER_FUNC_SRGB)
		pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

/*
 * The colorimetry of a source frame: what was asked for. What is left at
 * DEFAULT stays so and is mapped by the V4L2 rules when the matrix is made.
 */
static void a1ipu_source_colorimetry(struct v4l2_pix_format *pix, const struct a1ipu_fmt *fmt)
{
	if (!fmt->yuv) {
		if (pix->colorspace != V4L2_COLORSPACE_SRGB &&
		    pix->colorspace != V4L2_COLORSPACE_REC709 &&
		    pix->colorspace != V4L2_COLORSPACE_SMPTE170M)
			pix->colorspace = V4L2_COLORSPACE_SRGB;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		if (pix->quantization != V4L2_QUANTIZATION_FULL_RANGE)
			pix->quantization = V4L2_QUANTIZATION_DEFAULT;
		a1ipu_xfer_func(pix);
		return;
	}

	switch (pix->colorspace) {
	case V4L2_COLORSPACE_SMPTE170M:
	case V4L2_COLORSPACE_REC709:
	case V4L2_COLORSPACE_JPEG:
		break;
	default:
		pix->colorspace = pix->width > 720 || pix->height > 576 ?
				  V4L2_COLORSPACE_REC709 : V4L2_COLORSPACE_SMPTE170M;
		break;
	}
	if (pix->ycbcr_enc != V4L2_YCBCR_ENC_601 && pix->ycbcr_enc != V4L2_YCBCR_ENC_709)
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	if (pix->quantization != V4L2_QUANTIZATION_FULL_RANGE &&
	    pix->quantization != V4L2_QUANTIZATION_LIM_RANGE)
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	a1ipu_xfer_func(pix);
}

static const struct a1ipu_fmt *a1ipu_adjust_fmt(struct a1ipu_ctx *ctx, struct v4l2_pix_format *pix,
						bool output)
{
	const struct a1ipu_fmt *fmt = a1ipu_find_fmt(pix->pixelformat, !output);
	bool set_csc = pix->flags & V4L2_PIX_FMT_FLAG_SET_CSC;
	struct v4l2_frmsize_stepwise fs = {
		.min_width = A1IPU_MIN_WIDTH,
		.max_width = A1IPU_MAX_WIDTH,
		.min_height = A1IPU_MIN_HEIGHT,
		.max_height = A1IPU_MAX_HEIGHT,
		.step_width = 1,
		.step_height = 1,
	};

	if (!fmt)
		fmt = &a1ipu_formats[0];
	if (fmt->yuv) {
		fs.step_width = 2;
		fs.step_height = 2;
	}
	v4l2_apply_frmsize_constraints(&pix->width, &pix->height, &fs);
	v4l2_fill_pixfmt_aligned(pix, fmt->fourcc, pix->width, pix->height, A1IPU_STRIDE_ALIGN);
	pix->field = V4L2_FIELD_NONE;
	pix->flags = 0;

	if (output) {
		a1ipu_source_colorimetry(pix, fmt);
	} else {
		/*
		 * The source's colorimetry goes on to the result, as the
		 * compliance test of memory-to-memory devices wants it. The
		 * RGB pixels are always full range, which an application can
		 * ask for with the flag.
		 */
		pix->colorspace = ctx->in.pix.colorspace;
		pix->xfer_func = ctx->in.pix.xfer_func;
		pix->ycbcr_enc = ctx->in.pix.ycbcr_enc;
		if (set_csc)
			pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
		else
			pix->quantization = ctx->in.pix.quantization;
	}
	return fmt;
}

static int a1ipu_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, A1IPU_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Ingenic A1 IPU", sizeof(cap->card));
	return 0;
}

static int a1ipu_enum_fmt_ioctl(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	const struct a1ipu_fmt *fmt = a1ipu_enum_fmt(f->index, V4L2_TYPE_IS_CAPTURE(f->type));

	if (!fmt)
		return -EINVAL;
	f->pixelformat = fmt->fourcc;
	if (V4L2_TYPE_IS_CAPTURE(f->type))
		f->flags |= V4L2_FMT_FLAG_CSC_QUANTIZATION;
	return 0;
}

static int a1ipu_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct a1ipu_ctx *ctx = file_to_ctx(file);

	f->fmt.pix = a1ipu_get_frame(ctx, f->type)->pix;
	return 0;
}

static int a1ipu_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct a1ipu_ctx *ctx = file_to_ctx(file);

	a1ipu_adjust_fmt(ctx, &f->fmt.pix, V4L2_TYPE_IS_OUTPUT(f->type));
	return 0;
}

static int a1ipu_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct a1ipu_ctx *ctx = file_to_ctx(file);
	struct a1ipu_frame *frm = a1ipu_get_frame(ctx, f->type);
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	struct v4l2_rect whole = { };
	const struct a1ipu_fmt *fmt;
	unsigned long flags;
	int slot[2], ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	fmt = a1ipu_adjust_fmt(ctx, &f->fmt.pix, output);
	whole.width = f->fmt.pix.width;
	whole.height = f->fmt.pix.height;
	ret = a1ipu_prepare_tables(ctx, output ? &whole : &ctx->in.crop,
				   output ? &ctx->out.crop : &whole, slot);
	if (ret)
		return ret;
	spin_lock_irqsave(&ctx->ipu->slock, flags);
	ctx->tx = slot[0];
	ctx->ty = slot[1];
	frm->fmt = fmt;
	frm->pix = f->fmt.pix;
	frm->crop.left = 0;
	frm->crop.top = 0;
	frm->crop.width = f->fmt.pix.width;
	frm->crop.height = f->fmt.pix.height;
	if (output) {
		/* the result follows the source's colorimetry */
		ctx->out.pix.colorspace = f->fmt.pix.colorspace;
		ctx->out.pix.xfer_func = f->fmt.pix.xfer_func;
		ctx->out.pix.ycbcr_enc = f->fmt.pix.ycbcr_enc;
		ctx->out.pix.quantization = f->fmt.pix.quantization;
	}
	spin_unlock_irqrestore(&ctx->ipu->slock, flags);
	return 0;
}

static int a1ipu_enum_framesizes(struct file *file, void *priv, struct v4l2_frmsizeenum *fsize)
{
	const struct a1ipu_fmt *fmt = a1ipu_find_fmt(fsize->pixel_format, false);

	if (!fmt || fsize->index)
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = A1IPU_MIN_WIDTH;
	fsize->stepwise.max_width = A1IPU_MAX_WIDTH;
	fsize->stepwise.step_width = fmt->yuv ? 2 : 1;
	fsize->stepwise.min_height = A1IPU_MIN_HEIGHT;
	fsize->stepwise.max_height = A1IPU_MAX_HEIGHT;
	fsize->stepwise.step_height = fmt->yuv ? 2 : 1;
	return 0;
}

static int a1ipu_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct a1ipu_ctx *ctx = file_to_ctx(file);
	struct a1ipu_frame *f = a1ipu_get_frame(ctx, s->type);
	bool output = V4L2_TYPE_IS_OUTPUT(s->type);

	if (!f)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		if (!output)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		if (output)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_CROP:
		if (!output)
			return -EINVAL;
		s->r = f->crop;
		return 0;
	case V4L2_SEL_TGT_COMPOSE:
		if (output)
			return -EINVAL;
		s->r = f->crop;
		return 0;
	default:
		return -EINVAL;
	}
	s->r.left = 0;
	s->r.top = 0;
	s->r.width = f->pix.width;
	s->r.height = f->pix.height;
	return 0;
}

static int a1ipu_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct a1ipu_ctx *ctx = file_to_ctx(file);
	struct a1ipu_frame *f = a1ipu_get_frame(ctx, s->type);
	bool output = V4L2_TYPE_IS_OUTPUT(s->type);
	unsigned int step;
	struct v4l2_rect r = s->r;
	unsigned long flags;
	int slot[2], ret;

	if (!f)
		return -EINVAL;
	step = f->fmt->yuv ? 2 : 1;
	if ((s->target != V4L2_SEL_TGT_CROP || !output) &&
	    (s->target != V4L2_SEL_TGT_COMPOSE || output))
		return -EINVAL;

	/* the rectangle moves to the grid of the format, inside the frame */
	r.width = clamp(round_down(r.width, step), (u32)A1IPU_MIN_WIDTH, f->pix.width);
	r.height = clamp(round_down(r.height, step), (u32)A1IPU_MIN_HEIGHT, f->pix.height);
	r.left = clamp(round_down(max(r.left, 0), step), 0, (int)(f->pix.width - r.width));
	r.top = clamp(round_down(max(r.top, 0), step), 0, (int)(f->pix.height - r.height));

	if (s->flags & V4L2_SEL_FLAG_LE && (r.width > s->r.width || r.height > s->r.height))
		return -ERANGE;
	if (s->flags & V4L2_SEL_FLAG_GE && (r.width < s->r.width || r.height < s->r.height))
		return -ERANGE;

	if (vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)) &&
	    vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) &&
	    !(output ? a1ipu_scale_ok(&r, &ctx->out.crop) : a1ipu_scale_ok(&ctx->in.crop, &r)))
		return -EINVAL;

	ret = a1ipu_prepare_tables(ctx, output ? &r : &ctx->in.crop,
				   output ? &ctx->out.crop : &r, slot);
	if (ret)
		return ret;
	spin_lock_irqsave(&ctx->ipu->slock, flags);
	f->crop = r;
	ctx->tx = slot[0];
	ctx->ty = slot[1];
	spin_unlock_irqrestore(&ctx->ipu->slock, flags);
	s->r = r;
	return 0;
}

static const struct v4l2_ioctl_ops a1ipu_ioctl_ops = {
	.vidioc_querycap = a1ipu_querycap,

	.vidioc_enum_fmt_vid_cap = a1ipu_enum_fmt_ioctl,
	.vidioc_g_fmt_vid_cap = a1ipu_g_fmt,
	.vidioc_try_fmt_vid_cap = a1ipu_try_fmt,
	.vidioc_s_fmt_vid_cap = a1ipu_s_fmt,

	.vidioc_enum_fmt_vid_out = a1ipu_enum_fmt_ioctl,
	.vidioc_g_fmt_vid_out = a1ipu_g_fmt,
	.vidioc_try_fmt_vid_out = a1ipu_try_fmt,
	.vidioc_s_fmt_vid_out = a1ipu_s_fmt,

	.vidioc_enum_framesizes = a1ipu_enum_framesizes,

	.vidioc_g_selection = a1ipu_g_selection,
	.vidioc_s_selection = a1ipu_s_selection,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---- controls and files ----------------------------------------------------- */

static int a1ipu_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct a1ipu_ctx *ctx = container_of(ctrl->handler, struct a1ipu_ctx, hdl);
	unsigned long flags;

	spin_lock_irqsave(&ctx->ipu->slock, flags);
	switch (ctrl->id) {
	case V4L2_CID_HFLIP:
		ctx->hflip = ctrl->val;
		break;
	case V4L2_CID_VFLIP:
		ctx->vflip = ctrl->val;
		break;
	}
	spin_unlock_irqrestore(&ctx->ipu->slock, flags);
	return 0;
}

static const struct v4l2_ctrl_ops a1ipu_ctrl_ops = {
	.s_ctrl = a1ipu_s_ctrl,
};

static void a1ipu_default_frame(struct a1ipu_frame *f, const struct a1ipu_fmt *fmt)
{
	f->fmt = fmt;
	v4l2_fill_pixfmt_aligned(&f->pix, fmt->fourcc, A1IPU_DEF_WIDTH, A1IPU_DEF_HEIGHT,
				 A1IPU_STRIDE_ALIGN);
	f->pix.field = V4L2_FIELD_NONE;
	f->crop.left = 0;
	f->crop.top = 0;
	f->crop.width = A1IPU_DEF_WIDTH;
	f->crop.height = A1IPU_DEF_HEIGHT;
}

static int a1ipu_open(struct file *file)
{
	struct a1ipu_dev *ipu = video_drvdata(file);
	struct a1ipu_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->ipu = ipu;
	ctx->tab = dma_alloc_coherent(ipu->dev, A1IPU_NTAB * A1IPU_TABLE_SLOT,
				      &ctx->tab_dma, GFP_KERNEL);
	if (!ctx->tab) {
		kfree(ctx);
		return -ENOMEM;
	}

	a1ipu_default_frame(&ctx->in, a1ipu_find_fmt(V4L2_PIX_FMT_NV12, false));
	a1ipu_source_colorimetry(&ctx->in.pix, ctx->in.fmt);
	a1ipu_default_frame(&ctx->out, a1ipu_find_fmt(V4L2_PIX_FMT_XBGR32, true));
	ctx->out.pix.colorspace = ctx->in.pix.colorspace;
	ctx->out.pix.xfer_func = ctx->in.pix.xfer_func;
	ctx->out.pix.ycbcr_enc = ctx->in.pix.ycbcr_enc;
	ctx->out.pix.quantization = ctx->in.pix.quantization;

	v4l2_fh_init(&ctx->fh, video_devdata(file));

	v4l2_ctrl_handler_init(&ctx->hdl, 2);
	v4l2_ctrl_new_std(&ctx->hdl, &a1ipu_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&ctx->hdl, &a1ipu_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (ctx->hdl.error) {
		ret = ctx->hdl.error;
		goto err_ctrl;
	}
	ctx->fh.ctrl_handler = &ctx->hdl;

	if (mutex_lock_interruptible(&ipu->lock)) {
		ret = -ERESTARTSYS;
		goto err_ctrl;
	}
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(ipu->m2m_dev, ctx, a1ipu_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&ipu->lock);
		goto err_ctrl;
	}
	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&ipu->lock);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_exit(&ctx->fh);
	dma_free_coherent(ipu->dev, A1IPU_NTAB * A1IPU_TABLE_SLOT, ctx->tab, ctx->tab_dma);
	kfree(ctx);
	return ret;
}

static int a1ipu_release(struct file *file)
{
	struct a1ipu_ctx *ctx = file_to_ctx(file);
	struct a1ipu_dev *ipu = ctx->ipu;

	mutex_lock(&ipu->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ipu->lock);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	dma_free_coherent(ipu->dev, A1IPU_NTAB * A1IPU_TABLE_SLOT, ctx->tab, ctx->tab_dma);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations a1ipu_fops = {
	.owner = THIS_MODULE,
	.open = a1ipu_open,
	.release = a1ipu_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static const struct video_device a1ipu_videodev = {
	.name = A1IPU_NAME,
	.fops = &a1ipu_fops,
	.ioctl_ops = &a1ipu_ioctl_ops,
	.minor = -1,
	.release = video_device_release_empty,
	.vfl_dir = VFL_DIR_M2M,
	.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
};

/* ---- the device ------------------------------------------------------------- */

/* the last reference is gone: no file is open and the device is unbound */
static void a1ipu_v4l2_release(struct v4l2_device *v4l2_dev)
{
	struct a1ipu_dev *ipu = container_of(v4l2_dev, struct a1ipu_dev, v4l2_dev);

	cancel_delayed_work_sync(&ipu->wd);
	v4l2_device_unregister(v4l2_dev);
	if (ipu->m2m_dev)
		v4l2_m2m_release(ipu->m2m_dev);
	mutex_destroy(&ipu->lock);
	kfree(ipu);
}

static int a1ipu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a1ipu_dev *ipu;
	struct clk *div;
	int ret;

	/* freed by the release of the v4l2_device: open files outlive an unbind */
	ipu = kzalloc_obj(*ipu);
	if (!ipu)
		return -ENOMEM;
	ipu->dev = dev;
	mutex_init(&ipu->lock);
	spin_lock_init(&ipu->slock);
	INIT_DELAYED_WORK(&ipu->wd, a1ipu_watchdog);
	ipu->v4l2_dev.release = a1ipu_v4l2_release;

	ipu->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ipu->regs)) {
		ret = PTR_ERR(ipu->regs);
		goto err_free;
	}
	ipu->irq = platform_get_irq(pdev, 0);
	if (ipu->irq < 0) {
		ret = ipu->irq;
		goto err_free;
	}

	div = devm_clk_get(dev, "div_ipu");
	if (IS_ERR(div)) {
		ret = dev_err_probe(dev, PTR_ERR(div), "no div_ipu clock\n");
		goto err_free;
	}
	/* the parent and the rate come from assigned-clocks in the device tree */
	ipu->gate = devm_clk_get_enabled(dev, "gate_ipu");
	if (IS_ERR(ipu->gate)) {
		ret = dev_err_probe(dev, PTR_ERR(ipu->gate), "no gate_ipu clock\n");
		goto err_free;
	}

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_free;
	ipu->desc = dmam_alloc_coherent(dev, PAGE_SIZE, &ipu->desc_dma, GFP_KERNEL);
	if (!ipu->desc) {
		ret = -ENOMEM;
		goto err_free;
	}

	ret = a1ipu_hw_reset(ipu);
	if (ret) {
		dev_err_probe(dev, ret, "the block does not come out of reset\n");
		goto err_free;
	}

	ret = devm_request_irq(dev, ipu->irq, a1ipu_isr, IRQF_SHARED, dev_name(dev), ipu);
	if (ret)
		goto err_free;

	ret = v4l2_device_register(dev, &ipu->v4l2_dev);
	if (ret) {
		devm_free_irq(dev, ipu->irq, ipu);
		goto err_free;
	}
	ipu->m2m_dev = v4l2_m2m_init(&a1ipu_m2m_ops);
	if (IS_ERR(ipu->m2m_dev)) {
		ret = PTR_ERR(ipu->m2m_dev);
		ipu->m2m_dev = NULL;
		goto err_put;
	}

	ipu->vfd = a1ipu_videodev;
	ipu->vfd.lock = &ipu->lock;
	ipu->vfd.v4l2_dev = &ipu->v4l2_dev;
	video_set_drvdata(&ipu->vfd, ipu);
	platform_set_drvdata(pdev, ipu);
	ret = video_register_device(&ipu->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_put;

	dev_info(dev, "registered as /dev/%s, clock %lu Hz\n",
		 video_device_node_name(&ipu->vfd), clk_get_rate(div));
	return 0;

err_put:
	/* the handler must be gone before the structure */
	devm_free_irq(dev, ipu->irq, ipu);
	v4l2_device_put(&ipu->v4l2_dev);
	return ret;
err_free:
	mutex_destroy(&ipu->lock);
	kfree(ipu);
	return ret;
}

static void a1ipu_remove(struct platform_device *pdev)
{
	struct a1ipu_dev *ipu = platform_get_drvdata(pdev);
	struct a1ipu_ctx *ctx;
	unsigned long flags;

	/*
	 * Files may stay open: they keep the structure until they are closed.
	 * From here on a job is failed without touching the block, which the
	 * unbind takes away with its clock and its mapping.
	 */
	spin_lock_irqsave(&ipu->slock, flags);
	ipu->gone = true;
	spin_unlock_irqrestore(&ipu->slock, flags);
	video_unregister_device(&ipu->vfd);
	devm_free_irq(ipu->dev, ipu->irq, ipu);
	a1ipu_hw_reset(ipu);
	do {
		cancel_delayed_work_sync(&ipu->wd);
		spin_lock_irqsave(&ipu->slock, flags);
		ctx = ipu->curr;
		ipu->curr = NULL;
		ipu->failed = false;
		spin_unlock_irqrestore(&ipu->slock, flags);
		if (ctx)
			a1ipu_job_done(ipu, ctx, VB2_BUF_STATE_ERROR);
	} while (ctx);
	v4l2_device_put(&ipu->v4l2_dev);
}

static const struct of_device_id a1ipu_of_match[] = {
	{ .compatible = "ingenic,a1-ipu" },
	{ }
};
MODULE_DEVICE_TABLE(of, a1ipu_of_match);

static struct platform_driver a1ipu_driver = {
	.probe = a1ipu_probe,
	.remove = a1ipu_remove,
	.driver = {
		.name = A1IPU_NAME,
		.of_match_table = a1ipu_of_match,
	},
};
module_platform_driver(a1ipu_driver);

MODULE_DESCRIPTION("Ingenic A1 IPU 2D engine (V4L2 memory-to-memory)");
MODULE_LICENSE("GPL");
