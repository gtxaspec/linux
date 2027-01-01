// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic A1 JPEG encoder, V4L2 memory-to-memory
 *
 * The picture is encoded a stripe at a time, with a restart marker between
 * the stripes. The engine cannot be given the end of a buffer, so it writes
 * into the capture buffer only while the worst case still fits there, and
 * into a bounce buffer otherwise. The engine is free for the decoder between
 * the stripes.
 */

#include <linux/align.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "a1-jpeg.h"

#define A1_JPEG_NAME		"a1-jpeg"
#define A1_JPEG_DEF_WIDTH	640
#define A1_JPEG_DEF_HEIGHT	480
#define A1_JPEG_MIN_CAP		4096
#define A1_JPEG_MAX_CAP		SZ_128M
#define A1_JPEG_MAX_STRIDE	32768

struct a1_jpeg_fmt {
	u32 fourcc;
	u8 planes;
	bool nv21;
};

static const struct a1_jpeg_fmt a1_jpeg_formats[] = {
	{ .fourcc = V4L2_PIX_FMT_NV12, .planes = 1 },
	{ .fourcc = V4L2_PIX_FMT_NV21, .planes = 1, .nv21 = true },
	{ .fourcc = V4L2_PIX_FMT_NV12M, .planes = 2 },
	{ .fourcc = V4L2_PIX_FMT_NV21M, .planes = 2, .nv21 = true },
};

struct a1_jpeg_ctx {
	struct v4l2_fh fh;
	struct a1_jpeg *jpeg;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *quality;

	struct v4l2_pix_format_mplane src;
	struct v4l2_pix_format_mplane dst;
	const struct a1_jpeg_fmt *fmt;
	/* the part of the source frame that is encoded, from its top left */
	u32 width, height;

	void *bounce;
	dma_addr_t bounce_dma;
	size_t bounce_size;

	u32 sequence_out, sequence_cap;
};

static struct a1_jpeg_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct a1_jpeg_ctx, fh);
}

/* jobs */

static int a1_jpeg_encode(struct a1_jpeg_ctx *ctx, struct vb2_v4l2_buffer *src,
			  struct vb2_v4l2_buffer *dst)
{
	struct a1_jpeg *jpeg = ctx->jpeg;
	struct a1_jpeg_job job = {
		.width = ctx->width,
		.height = ctx->height,
		.y_stride = ctx->src.plane_fmt[0].bytesperline,
		.nv21 = ctx->fmt->nv21,
	};
	u32 mbw = DIV_ROUND_UP(ctx->width, A1_JPEG_MCU);
	u32 mbh = DIV_ROUND_UP(ctx->height, A1_JPEG_MCU);
	dma_addr_t out = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	u8 *buf = vb2_plane_vaddr(&dst->vb2_buf, 0);
	size_t size = vb2_plane_size(&dst->vb2_buf, 0);
	size_t pos, end = 0;
	unsigned int i;
	u32 row, rows;
	int len, ret;

	if (!buf || !IS_ALIGNED(out, A1_JPEG_ALIGN))
		return -EINVAL;

	job.y = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	if (ctx->fmt->planes == 2) {
		job.c = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 1);
		job.c_stride = ctx->src.plane_fmt[1].bytesperline;
	} else {
		job.c = job.y + job.y_stride * ctx->src.height;
		job.c_stride = job.y_stride;
	}

	a1_jpeg_hw_set_quality(&job, v4l2_ctrl_g_ctrl(ctx->quality));

	job.stripe_rows = a1_jpeg_stripe_rows(ctx->width, ctx->height);
	job.restart = job.stripe_rows < mbh ? job.stripe_rows * mbw : 0;

	/* the header goes in front, and its size does not depend on the picture */
	if (size < A1_JPEG_HEADER_MAX)
		return -ENOSPC;
	pos = a1_jpeg_write_header(&job, buf);

	ret = pm_runtime_resume_and_get(jpeg->dev);
	if (ret < 0)
		return ret;

	for (row = 0, i = 0; row < mbh; row += rows, i++) {
		bool direct;

		rows = min(job.stripe_rows, mbh - row);

		if (i) {
			/* fill bytes, then the marker, then the next scan data */
			pos = ALIGN(end + 2, A1_JPEG_ALIGN);
			if (pos >= size) {
				ret = -ENOSPC;
				break;
			}
			memset(buf + end, 0xff, pos - 1 - end);
			buf[pos - 1] = 0xd0 + (i - 1) % 8;
		}

		direct = size - pos >= a1_jpeg_stripe_max(ctx->width, rows);
		/*
		 * All of it, before each use: the CPU may have fetched lines
		 * behind what it read of the stripe before.
		 */
		if (!direct)
			dma_sync_single_for_device(jpeg->dev, ctx->bounce_dma,
						   ctx->bounce_size,
						   DMA_FROM_DEVICE);
		len = a1_jpeg_hw_encode(jpeg, &job, row, rows,
					direct ? out + pos : ctx->bounce_dma);
		if (len < 0) {
			ret = len;
			break;
		}

		if (!direct) {
			if (len > size - pos) {
				ret = -ENOSPC;
				break;
			}
			dma_sync_single_for_cpu(jpeg->dev, ctx->bounce_dma, len,
						DMA_FROM_DEVICE);
			memcpy(buf + pos, ctx->bounce, len);
		}
		end = pos + len;
		ret = 0;
	}

	pm_runtime_put_autosuspend(jpeg->dev);

	if (ret)
		return ret;
	if (size - end < 2)
		return -ENOSPC;
	buf[end] = 0xff;
	buf[end + 1] = 0xd9;
	vb2_set_plane_payload(&dst->vb2_buf, 0, end + 2);

	return 0;
}

static void a1_jpeg_eos(struct a1_jpeg_ctx *ctx)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };

	v4l2_event_queue_fh(&ctx->fh, &eos);
}

static void a1_jpeg_work(struct work_struct *work)
{
	struct a1_jpeg *jpeg = container_of(work, struct a1_jpeg, work);
	struct a1_jpeg_ctx *ctx = v4l2_m2m_get_curr_priv(jpeg->m2m_dev);
	struct vb2_v4l2_buffer *src, *dst;
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;

	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence_out++;
	dst->sequence = ctx->sequence_cap++;

	if (a1_jpeg_encode(ctx, src, dst)) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		state = VB2_BUF_STATE_ERROR;
	}

	if (v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		a1_jpeg_eos(ctx);
	}

	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_job_finish(jpeg->m2m_dev, ctx->fh.m2m_ctx);
}

/* the lock and the job sleep, and this can be called from a qbuf */
static void a1_jpeg_device_run(void *priv)
{
	struct a1_jpeg_ctx *ctx = priv;

	queue_work(system_long_wq, &ctx->jpeg->work);
}

static const struct v4l2_m2m_ops a1_jpeg_m2m_ops = {
	.device_run = a1_jpeg_device_run,
};

/* formats */

static const struct a1_jpeg_fmt *a1_jpeg_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(a1_jpeg_formats); i++)
		if (a1_jpeg_formats[i].fourcc == fourcc)
			return &a1_jpeg_formats[i];

	return NULL;
}

static void a1_jpeg_try_colorimetry(struct v4l2_pix_format_mplane *pix)
{
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT) {
		pix->colorspace = V4L2_COLORSPACE_SRGB;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
		pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
		pix->xfer_func = V4L2_XFER_FUNC_SRGB;
	}
}

static const struct a1_jpeg_fmt *
a1_jpeg_try_src(struct v4l2_pix_format_mplane *pix)
{
	const struct a1_jpeg_fmt *fmt = a1_jpeg_find_format(pix->pixelformat);
	u32 width, height, bpl, size;

	if (!fmt)
		fmt = &a1_jpeg_formats[0];

	width = clamp(pix->width, A1_JPEG_MIN_SIZE, A1_JPEG_MAX_SIZE);
	/* whole MCUs are read: the rows and the bytes of a row have to exist */
	height = ALIGN(clamp(pix->height, A1_JPEG_MIN_SIZE, A1_JPEG_MAX_SIZE),
		       A1_JPEG_MCU);
	bpl = clamp_t(u32, pix->plane_fmt[0].bytesperline,
		      ALIGN(width, A1_JPEG_MCU), A1_JPEG_MAX_STRIDE);
	bpl = ALIGN(bpl, 2);

	pix->pixelformat = fmt->fourcc;
	pix->width = width;
	pix->height = height;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = fmt->planes;

	size = bpl * height;
	pix->plane_fmt[0].bytesperline = bpl;
	if (fmt->planes == 2) {
		pix->plane_fmt[0].sizeimage = size;
		pix->plane_fmt[1].bytesperline = bpl;
		pix->plane_fmt[1].sizeimage = size / 2;
	} else {
		pix->plane_fmt[0].sizeimage = size + size / 2;
	}

	a1_jpeg_try_colorimetry(pix);

	return fmt;
}

static void a1_jpeg_try_dst(struct v4l2_pix_format_mplane *pix,
			    u32 width, u32 height)
{
	struct v4l2_plane_pix_format *plane = &pix->plane_fmt[0];
	u32 size = plane->sizeimage;

	if (!size)
		size = ALIGN(width, A1_JPEG_MCU) * ALIGN(height, A1_JPEG_MCU) * 3 / 2 +
		       A1_JPEG_HEADER_MAX;

	pix->pixelformat = V4L2_PIX_FMT_JPEG;
	pix->width = width;
	pix->height = height;
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	plane->bytesperline = 0;
	plane->sizeimage = clamp_t(u32, size, A1_JPEG_MIN_CAP, A1_JPEG_MAX_CAP);
}

/* the capture format follows the visible size and the colours of the source */
static void a1_jpeg_update_dst(struct a1_jpeg_ctx *ctx)
{
	ctx->dst.plane_fmt[0].sizeimage = 0;
	a1_jpeg_try_dst(&ctx->dst, ctx->width, ctx->height);
	ctx->dst.colorspace = ctx->src.colorspace;
	ctx->dst.ycbcr_enc = ctx->src.ycbcr_enc;
	ctx->dst.quantization = ctx->src.quantization;
	ctx->dst.xfer_func = ctx->src.xfer_func;
}

static int a1_jpeg_querycap(struct file *file, void *priv,
			    struct v4l2_capability *cap)
{
	strscpy(cap->driver, A1_JPEG_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Ingenic A1 JPEG encoder", sizeof(cap->card));

	return 0;
}

static int a1_jpeg_enum_fmt_out(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(a1_jpeg_formats))
		return -EINVAL;
	f->pixelformat = a1_jpeg_formats[f->index].fourcc;

	return 0;
}

static int a1_jpeg_enum_fmt_cap(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_JPEG;

	return 0;
}

static int a1_jpeg_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *f)
{
	if (f->index)
		return -EINVAL;
	if (f->pixel_format != V4L2_PIX_FMT_JPEG &&
	    !a1_jpeg_find_format(f->pixel_format))
		return -EINVAL;

	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise.min_width = A1_JPEG_MIN_SIZE;
	f->stepwise.max_width = A1_JPEG_MAX_SIZE;
	f->stepwise.step_width = 1;
	f->stepwise.min_height = A1_JPEG_MIN_SIZE;
	f->stepwise.max_height = A1_JPEG_MAX_SIZE;
	f->stepwise.step_height = 1;

	return 0;
}

static int a1_jpeg_g_fmt_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_ctx(file)->src;

	return 0;
}

static int a1_jpeg_g_fmt_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	f->fmt.pix_mp = file_to_ctx(file)->dst;

	return 0;
}

static int a1_jpeg_try_fmt_out(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	a1_jpeg_try_src(&f->fmt.pix_mp);

	return 0;
}

static int a1_jpeg_try_fmt_cap(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	struct a1_jpeg_ctx *ctx = file_to_ctx(file);

	a1_jpeg_try_dst(&f->fmt.pix_mp, ctx->width, ctx->height);
	f->fmt.pix_mp.colorspace = ctx->src.colorspace;
	f->fmt.pix_mp.ycbcr_enc = ctx->src.ycbcr_enc;
	f->fmt.pix_mp.quantization = ctx->src.quantization;
	f->fmt.pix_mp.xfer_func = ctx->src.xfer_func;

	return 0;
}

static int a1_jpeg_s_fmt_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct a1_jpeg_ctx *ctx = file_to_ctx(file);
	u32 width = f->fmt.pix_mp.width, height = f->fmt.pix_mp.height;

	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	ctx->fmt = a1_jpeg_try_src(&f->fmt.pix_mp);
	ctx->src = f->fmt.pix_mp;
	/* the size as asked for is what is visible, until the selection says */
	ctx->width = clamp(width, A1_JPEG_MIN_SIZE, ctx->src.width);
	ctx->height = clamp(height, A1_JPEG_MIN_SIZE, ctx->src.height);
	a1_jpeg_update_dst(ctx);

	return 0;
}

static int a1_jpeg_s_fmt_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct a1_jpeg_ctx *ctx = file_to_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	a1_jpeg_try_fmt_cap(file, priv, f);
	ctx->dst = f->fmt.pix_mp;

	return 0;
}

static bool a1_jpeg_is_output(u32 type)
{
	return type == V4L2_BUF_TYPE_VIDEO_OUTPUT ||
	       type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
}

static int a1_jpeg_g_selection(struct file *file, void *priv,
			       struct v4l2_selection *s)
{
	struct a1_jpeg_ctx *ctx = file_to_ctx(file);

	if (!a1_jpeg_is_output(s->type))
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r.width = ctx->width;
		s->r.height = ctx->height;
		break;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.width = ctx->src.width;
		s->r.height = ctx->src.height;
		break;
	default:
		return -EINVAL;
	}
	s->r.left = 0;
	s->r.top = 0;

	return 0;
}

static int a1_jpeg_s_selection(struct file *file, void *priv,
			       struct v4l2_selection *s)
{
	struct a1_jpeg_ctx *ctx = file_to_ctx(file);

	if (!a1_jpeg_is_output(s->type) || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	/* any size, but only from the top left */
	s->r.left = 0;
	s->r.top = 0;
	s->r.width = clamp(s->r.width, A1_JPEG_MIN_SIZE, ctx->src.width);
	s->r.height = clamp(s->r.height, A1_JPEG_MIN_SIZE, ctx->src.height);
	ctx->width = s->r.width;
	ctx->height = s->r.height;
	a1_jpeg_update_dst(ctx);

	return 0;
}

static int a1_jpeg_subscribe_event(struct v4l2_fh *fh,
				   const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);

	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int a1_jpeg_encoder_cmd(struct file *file, void *priv,
			       struct v4l2_encoder_cmd *cmd)
{
	struct a1_jpeg_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	/* stop with nothing left to encode ends the stream at once */
	if (cmd->cmd == V4L2_ENC_CMD_STOP &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		a1_jpeg_eos(ctx);

	return 0;
}

static const struct v4l2_ioctl_ops a1_jpeg_ioctl_ops = {
	.vidioc_querycap = a1_jpeg_querycap,

	.vidioc_enum_fmt_vid_cap = a1_jpeg_enum_fmt_cap,
	.vidioc_enum_fmt_vid_out = a1_jpeg_enum_fmt_out,
	.vidioc_enum_framesizes = a1_jpeg_enum_framesizes,
	.vidioc_g_fmt_vid_cap_mplane = a1_jpeg_g_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = a1_jpeg_g_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = a1_jpeg_try_fmt_cap,
	.vidioc_try_fmt_vid_out_mplane = a1_jpeg_try_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = a1_jpeg_s_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = a1_jpeg_s_fmt_out,
	.vidioc_g_selection = a1_jpeg_g_selection,
	.vidioc_s_selection = a1_jpeg_s_selection,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = a1_jpeg_encoder_cmd,

	.vidioc_subscribe_event = a1_jpeg_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* queues */

static int a1_jpeg_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct a1_jpeg_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format_mplane *pix;
	unsigned int i;

	pix = V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->src : &ctx->dst;

	if (*nplanes) {
		if (*nplanes != pix->num_planes)
			return -EINVAL;
		for (i = 0; i < *nplanes; i++)
			if (sizes[i] < pix->plane_fmt[i].sizeimage)
				return -EINVAL;
		return 0;
	}

	*nplanes = pix->num_planes;
	for (i = 0; i < *nplanes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;

	return 0;
}

static int a1_jpeg_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;

	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int a1_jpeg_buf_prepare(struct vb2_buffer *vb)
{
	struct a1_jpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int i;

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		return 0;

	for (i = 0; i < ctx->src.num_planes; i++) {
		unsigned long size = ctx->src.plane_fmt[i].sizeimage;

		if (vb2_plane_size(vb, i) < size)
			return -EINVAL;
		vb2_set_plane_payload(vb, i, size);
	}

	return 0;
}

static void a1_jpeg_buf_queue(struct vb2_buffer *vb)
{
	struct a1_jpeg_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (V4L2_TYPE_IS_CAPTURE(vb->vb2_queue->type) &&
	    vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vbuf->sequence = ctx->sequence_cap++;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		a1_jpeg_eos(ctx);
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void a1_jpeg_return_buffers(struct a1_jpeg_ctx *ctx, u32 type,
				   enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			return;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static void a1_jpeg_free_bounce(struct a1_jpeg_ctx *ctx)
{
	if (ctx->bounce)
		dma_free_noncoherent(ctx->jpeg->dev, ctx->bounce_size,
				     ctx->bounce, ctx->bounce_dma,
				     DMA_FROM_DEVICE);
	ctx->bounce = NULL;
}

static int a1_jpeg_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct a1_jpeg_ctx *ctx = vb2_get_drv_priv(vq);

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->sequence_out = 0;
		return 0;
	}

	ctx->sequence_cap = 0;
	ctx->bounce_size = a1_jpeg_stripe_max(ctx->width,
					      a1_jpeg_stripe_rows(ctx->width,
								  ctx->height));
	ctx->bounce = dma_alloc_noncoherent(ctx->jpeg->dev, ctx->bounce_size,
					    &ctx->bounce_dma, DMA_FROM_DEVICE,
					    GFP_KERNEL);
	if (!ctx->bounce) {
		a1_jpeg_return_buffers(ctx, vq->type, VB2_BUF_STATE_QUEUED);
		return -ENOMEM;
	}

	return 0;
}

static void a1_jpeg_stop_streaming(struct vb2_queue *vq)
{
	struct a1_jpeg_ctx *ctx = vb2_get_drv_priv(vq);

	a1_jpeg_return_buffers(ctx, vq->type, VB2_BUF_STATE_ERROR);
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);
	if (V4L2_TYPE_IS_OUTPUT(vq->type) &&
	    v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
		a1_jpeg_eos(ctx);
	if (!V4L2_TYPE_IS_OUTPUT(vq->type))
		a1_jpeg_free_bounce(ctx);
}

static const struct vb2_ops a1_jpeg_qops = {
	.queue_setup = a1_jpeg_queue_setup,
	.buf_out_validate = a1_jpeg_buf_out_validate,
	.buf_prepare = a1_jpeg_buf_prepare,
	.buf_queue = a1_jpeg_buf_queue,
	.start_streaming = a1_jpeg_start_streaming,
	.stop_streaming = a1_jpeg_stop_streaming,
};

static int a1_jpeg_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct a1_jpeg_ctx *ctx = priv;
	struct a1_jpeg *jpeg = ctx->jpeg;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &a1_jpeg_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &jpeg->lock;
	src_vq->dev = jpeg->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	/* the CPU writes the headers, so the capture buffers are the driver's */
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &a1_jpeg_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &jpeg->lock;
	dst_vq->dev = jpeg->dev;

	return vb2_queue_init(dst_vq);
}

/* controls and files */

static int a1_jpeg_s_ctrl(struct v4l2_ctrl *ctrl)
{
	/* the value is read when a job starts */
	return 0;
}

static const struct v4l2_ctrl_ops a1_jpeg_ctrl_ops = {
	.s_ctrl = a1_jpeg_s_ctrl,
};

static int a1_jpeg_open(struct file *file)
{
	struct a1_jpeg *jpeg = video_drvdata(file);
	struct v4l2_pix_format_mplane src = {
		.pixelformat = V4L2_PIX_FMT_NV12,
		.width = A1_JPEG_DEF_WIDTH,
		.height = A1_JPEG_DEF_HEIGHT,
	};
	struct a1_jpeg_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->jpeg = jpeg;

	v4l2_ctrl_handler_init(&ctx->ctrls, 1);
	ctx->quality = v4l2_ctrl_new_std(&ctx->ctrls, &a1_jpeg_ctrl_ops,
					 V4L2_CID_JPEG_COMPRESSION_QUALITY,
					 1, 100, 1, 75);
	ret = ctx->ctrls.error;
	if (ret)
		goto err_ctrls;

	ctx->fmt = a1_jpeg_try_src(&src);
	ctx->src = src;
	ctx->width = A1_JPEG_DEF_WIDTH;
	ctx->height = A1_JPEG_DEF_HEIGHT;
	a1_jpeg_update_dst(ctx);

	v4l2_fh_init(&ctx->fh, &jpeg->vfd);
	ctx->fh.ctrl_handler = &ctx->ctrls;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(jpeg->m2m_dev, ctx,
					    a1_jpeg_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}
	v4l2_fh_add(&ctx->fh, file);

	return 0;

err_fh:
	v4l2_fh_exit(&ctx->fh);
err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);

	return ret;
}

static int a1_jpeg_release(struct file *file)
{
	struct a1_jpeg_ctx *ctx = file_to_ctx(file);

	/* waits for a running job, and stops the queues */
	mutex_lock(&ctx->jpeg->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ctx->jpeg->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations a1_jpeg_fops = {
	.owner = THIS_MODULE,
	.open = a1_jpeg_open,
	.release = a1_jpeg_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static const struct video_device a1_jpeg_videodev = {
	.name = A1_JPEG_NAME,
	.fops = &a1_jpeg_fops,
	.ioctl_ops = &a1_jpeg_ioctl_ops,
	.minor = -1,
	.release = video_device_release_empty,
	.vfl_dir = VFL_DIR_M2M,
	.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING,
};

/* the device */

/* the last reference is gone: nothing is open any more */
static void a1_jpeg_v4l2_release(struct v4l2_device *v4l2_dev)
{
	struct a1_jpeg *jpeg = container_of(v4l2_dev, struct a1_jpeg, v4l2_dev);

	v4l2_device_unregister(v4l2_dev);
	v4l2_m2m_release(jpeg->m2m_dev);
	mutex_destroy(&jpeg->lock);
	kfree(jpeg);
}

static int a1_jpeg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a1_jpeg *jpeg;
	int ret;

	/* not devm: an open file can outlive the binding */
	jpeg = kzalloc_obj(*jpeg);
	if (!jpeg)
		return -ENOMEM;
	jpeg->dev = dev;
	platform_set_drvdata(pdev, jpeg);
	init_completion(&jpeg->done);
	INIT_WORK(&jpeg->work, a1_jpeg_work);
	mutex_init(&jpeg->lock);
	a1_jpeg_hw_init_tables(jpeg);

	jpeg->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(jpeg->regs)) {
		ret = PTR_ERR(jpeg->regs);
		goto err_free;
	}

	jpeg->clk = devm_clk_get(dev, "gate_jpeg");
	if (IS_ERR(jpeg->clk)) {
		ret = dev_err_probe(dev, PTR_ERR(jpeg->clk), "no clock\n");
		goto err_free;
	}

	jpeg->srbc = syscon_regmap_lookup_by_phandle(dev->of_node, "ingenic,srbc");
	if (IS_ERR(jpeg->srbc)) {
		ret = dev_err_probe(dev, PTR_ERR(jpeg->srbc), "no reset control\n");
		goto err_free;
	}

	jpeg->irq = platform_get_irq(pdev, 0);
	if (jpeg->irq < 0) {
		ret = jpeg->irq;
		goto err_free;
	}
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_free;

	pm_runtime_set_autosuspend_delay(dev, 100);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto err_free;

	/* after runtime PM, which the handler asks before it reads a register */
	ret = devm_request_irq(dev, jpeg->irq, a1_jpeg_irq, 0, dev_name(dev), jpeg);
	if (ret)
		goto err_free;

	ret = a1_jpeg_hw_init(jpeg);
	if (ret) {
		dev_err_probe(dev, ret, "the engine does not stop\n");
		goto err_free;
	}

	ret = v4l2_device_register(dev, &jpeg->v4l2_dev);
	if (ret)
		goto err_free;

	jpeg->m2m_dev = v4l2_m2m_init(&a1_jpeg_m2m_ops);
	if (IS_ERR(jpeg->m2m_dev)) {
		ret = PTR_ERR(jpeg->m2m_dev);
		goto err_v4l2;
	}

	jpeg->v4l2_dev.release = a1_jpeg_v4l2_release;
	jpeg->vfd = a1_jpeg_videodev;
	jpeg->vfd.v4l2_dev = &jpeg->v4l2_dev;
	jpeg->vfd.lock = &jpeg->lock;
	video_set_drvdata(&jpeg->vfd, jpeg);
	ret = video_register_device(&jpeg->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	return 0;

err_m2m:
	v4l2_m2m_release(jpeg->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&jpeg->v4l2_dev);
err_free:
	kfree(jpeg);

	return ret;
}

static void a1_jpeg_remove(struct platform_device *pdev)
{
	struct a1_jpeg *jpeg = platform_get_drvdata(pdev);

	/* an unbind can come with a job running: let it end, and start no more */
	v4l2_m2m_suspend(jpeg->m2m_dev);
	flush_work(&jpeg->work);
	video_unregister_device(&jpeg->vfd);
	/* jpeg can be gone after the put: nothing of it may run later */
	devm_free_irq(&pdev->dev, jpeg->irq, jpeg);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_suspend(&pdev->dev);
	v4l2_device_disconnect(&jpeg->v4l2_dev);
	v4l2_device_put(&jpeg->v4l2_dev);
}

static int a1_jpeg_runtime_suspend(struct device *dev)
{
	struct a1_jpeg *jpeg = dev_get_drvdata(dev);

	clk_disable_unprepare(jpeg->clk);

	return 0;
}

static int a1_jpeg_runtime_resume(struct device *dev)
{
	struct a1_jpeg *jpeg = dev_get_drvdata(dev);

	return clk_prepare_enable(jpeg->clk);
}

static int a1_jpeg_suspend(struct device *dev)
{
	struct a1_jpeg *jpeg = dev_get_drvdata(dev);

	v4l2_m2m_suspend(jpeg->m2m_dev);

	return pm_runtime_force_suspend(dev);
}

static int a1_jpeg_resume(struct device *dev)
{
	struct a1_jpeg *jpeg = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;
	v4l2_m2m_resume(jpeg->m2m_dev);

	return 0;
}

static const struct dev_pm_ops a1_jpeg_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(a1_jpeg_suspend, a1_jpeg_resume)
	RUNTIME_PM_OPS(a1_jpeg_runtime_suspend, a1_jpeg_runtime_resume, NULL)
};

static const struct of_device_id a1_jpeg_of_match[] = {
	{ .compatible = "ingenic,a1-helix" },
	{ }
};
MODULE_DEVICE_TABLE(of, a1_jpeg_of_match);

static struct platform_driver a1_jpeg_driver = {
	.probe = a1_jpeg_probe,
	.remove = a1_jpeg_remove,
	.driver = {
		.name = A1_JPEG_NAME,
		.of_match_table = a1_jpeg_of_match,
		.pm = pm_ptr(&a1_jpeg_pm_ops),
	},
};
module_platform_driver(a1_jpeg_driver);

MODULE_DESCRIPTION("Ingenic A1 JPEG encoder");
MODULE_AUTHOR("Alfonso Gamboa <gtxent@gmail.com>");
MODULE_LICENSE("GPL");
