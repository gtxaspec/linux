// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic A1 IPU: filter tables, colour matrices and descriptors.
 *
 * The scaler fetches, for each output pixel, eight source pixels (three
 * before the sample position, the one it falls in, four after) and the
 * weights of the row of its table that is selected by the fraction of the
 * position in 1/512 pixel. The weights are 11 bit fractions that sum to
 * 2048, stored as 14 bit two's complement. There is one table for each
 * direction, made for the scale factors of the job.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>

#include <media/v4l2-common.h>

#include "a1-ipu.h"

/*
 * Cubic convolution kernel with a = -1/2 (Catmull-Rom), u and the result in
 * 16.16 fixed point. Zero from |u| = 2 on.
 */
static s64 a1ipu_cubic(u32 u)
{
	s64 u2, u3;

	if (u >= 2 << 16)
		return 0;
	u2 = ((s64)u * u) >> 16;
	u3 = (u2 * u) >> 16;
	if (u < 1 << 16)
		return (3 * u3 - 5 * u2) / 2 + (1 << 16);
	return (-u3 + 5 * u2 - 8 * (s64)u + (4 << 16)) / 2;
}

/*
 * The table of one axis for a source of src pixels and a result of dst.
 *
 * The block samples output pixel n at n * src / dst, counted from the first
 * input pixel, and the fraction of that picks the row of the table. A
 * fraction above one half reads the row of its complement with the taps in
 * the opposite order, so the rows are only used from 0 to 256 and the filter
 * has to be symmetric: the kernel is the cubic one, stretched by the
 * reduction, and the weights of a row are brought to a sum of 2048, the
 * rest going to the largest tap.
 */
static void a1ipu_make_table(__le16 *t, u32 src, u32 dst)
{
	unsigned int p, k, big;
	s64 w[A1IPU_TAPS], sum;
	s32 v[A1IPU_TAPS];
	int rest;

	for (p = 0; p < A1IPU_PHASES; p++) {
		sum = 0;
		big = 0;
		for (k = 0; k < A1IPU_TAPS; k++) {
			u32 d = abs((int)(k - 3) * 512 - (int)p);

			/* the distance in input pixels over the reduction, 16.16 */
			w[k] = a1ipu_cubic(src > dst ? div_u64((u64)d * 128 * dst, src) : d * 128);
			sum += w[k];
			if (w[k] > w[big])
				big = k;
		}
		rest = 2048;
		for (k = 0; k < A1IPU_TAPS; k++) {
			v[k] = div64_s64(w[k] * 2048 * 2 + sum, sum * 2);
			rest -= v[k];
		}
		/*
		 * The rest goes to the largest tap; at the middle row two taps
		 * are equal and share it, so the row stays symmetric.
		 */
		if (p == 256 && big == 3) {
			v[3] += rest / 2;
			v[4] += rest - rest / 2;
		} else {
			v[big] += rest;
		}
		for (k = 0; k < A1IPU_TAPS; k++)
			t[p * A1IPU_TAPS + k] = cpu_to_le16(v[k] & 0x3fff);
	}
}

/*
 * The filter tables of a context: A1IPU_NTAB slots, each holding the table of
 * one axis for a pair of sizes. They are made here, in process context, when
 * a size changes, and a job picks its two by index. The block reads the slots
 * of the job that runs and the next job reads those of the rectangles that
 * are set, so neither pair is ever written; that leaves room for two more.
 * Descriptor word 2 points to the table of the vertical direction and word 3
 * to the one of the horizontal direction.
 */
static int a1ipu_slot(struct a1ipu_ctx *ctx, u32 src, u32 dst, unsigned int busy)
{
	unsigned int i;

	for (i = 0; i < A1IPU_NTAB; i++)
		if (ctx->key[i][0] == src && ctx->key[i][1] == dst)
			return i;
	for (i = 0; i < A1IPU_NTAB; i++)
		if (!(busy & BIT(i)))
			break;
	if (i == A1IPU_NTAB)
		return -EBUSY;
	a1ipu_make_table(ctx->tab + i * A1IPU_TABLE_SLOT, src, dst);
	ctx->key[i][0] = src;
	ctx->key[i][1] = dst;
	return i;
}

/*
 * Make the tables for a source and a result of these sizes. Does not touch the
 * slots of the job that runs or of the rectangles that are set; the caller
 * takes the slots with the new rectangles, under the lock of the job.
 */
int a1ipu_prepare_tables(struct a1ipu_ctx *ctx, const struct v4l2_rect *in,
			 const struct v4l2_rect *out, int slot[2])
{
	unsigned long flags;
	unsigned int busy;
	int y, x;

	slot[0] = ctx->tx;
	slot[1] = ctx->ty;
	if (in->width == out->width && in->height == out->height)
		return 0;
	spin_lock_irqsave(&ctx->ipu->slock, flags);
	busy = BIT(ctx->tx) | BIT(ctx->ty) | BIT(ctx->job_x) | BIT(ctx->job_y);
	spin_unlock_irqrestore(&ctx->ipu->slock, flags);

	y = a1ipu_slot(ctx, in->height, out->height, busy);
	if (y < 0)
		return y;
	x = a1ipu_slot(ctx, in->width, out->width, busy | BIT(y));
	if (x < 0)
		return x;
	slot[0] = x;
	slot[1] = y;
	return 0;
}

/* luma weights of the colour spaces, parts per million */
static void a1ipu_kr_kb(u32 enc, u32 *kr, u32 *kb)
{
	if (enc == V4L2_YCBCR_ENC_709) {
		*kr = 212600;
		*kb = 72200;
	} else {
		*kr = 299000;
		*kb = 114000;
	}
}

/* matrix entry in 1/1024, 14 bit two's complement, from ppm x num / den */
static u32 a1ipu_coef(s64 ppm, u32 num, u32 den)
{
	s64 v = div64_s64(ppm * num * 1024 + (ppm < 0 ? -(s64)den * 500000 :
				(s64)den * 500000), (s64)den * 1000000);

	return v & 0x3fff;
}

/*
 * Register block of the colour converter for YCbCr to RGB: the control
 * word (mode 2, the offsets taken off luma and chroma) and nine matrix
 * entries, two to a word, in the order M00 M01 M10 M11 M20 M21 M02 M12
 * M22 with rows R, G, B and columns Y, Cb, Cr.
 */
void a1ipu_csc_matrix(u32 enc, u32 quantization, u32 regs[6])
{
	bool lim = quantization != V4L2_QUANTIZATION_FULL_RANGE;
	u32 kr, kb, ys = lim ? 255 : 1, yd = lim ? 219 : 1;
	u32 cs = lim ? 255 : 1, cd = lim ? 224 : 1;
	s64 kg, rv, bu, gu, gv;
	u32 m[9];

	a1ipu_kr_kb(enc, &kr, &kb);
	kg = 1000000 - kr - kb;
	rv = 2 * (1000000 - (s64)kr);
	bu = 2 * (1000000 - (s64)kb);
	gu = div64_s64(2 * (s64)kb * (1000000 - kb), kg);
	gv = div64_s64(2 * (s64)kr * (1000000 - kr), kg);

	m[0] = a1ipu_coef(1000000, ys, yd);	/* R from Y */
	m[1] = 0;				/* R from Cb */
	m[2] = a1ipu_coef(1000000, ys, yd);	/* G from Y */
	m[3] = a1ipu_coef(-gu, cs, cd);		/* G from Cb */
	m[4] = a1ipu_coef(1000000, ys, yd);	/* B from Y */
	m[5] = a1ipu_coef(bu, cs, cd);		/* B from Cb */
	m[6] = a1ipu_coef(rv, cs, cd);		/* R from Cr */
	m[7] = a1ipu_coef(-gv, cs, cd);		/* G from Cr */
	m[8] = 0;				/* B from Cr */

	regs[0] = 2 | (lim ? 16U : 0U) << 16 | 128U << 24;
	regs[1] = m[0] | m[1] << 16;
	regs[2] = m[2] | m[3] << 16;
	regs[3] = m[4] | m[5] << 16;
	regs[4] = m[6] | m[7] << 16;
	regs[5] = m[8];
}

struct a1ipu_desc {
	u32 *w;
	unsigned int n;
};

static void a1ipu_cmd(struct a1ipu_desc *d, u32 reg, unsigned int cnt, const u32 *v)
{
	unsigned int i;

	d->w[A1IPU_DESC_HDR_WORDS + d->n++] = A1IPU_CMD(reg, cnt);
	for (i = 0; i < cnt; i++)
		d->w[A1IPU_DESC_HDR_WORDS + d->n++] = v[i];
}

/* first byte of the pixel (x, y) of a plane, and the stride that walks it up or down */
static void a1ipu_source(const struct a1ipu_frame *f, const struct v4l2_rect *r,
			 const struct a1ipu_ctx *ctx, dma_addr_t base, u32 v[7])
{
	const struct a1ipu_fmt *fmt = f->fmt;
	u32 stride = f->pix.bytesperline;
	unsigned int sh = fmt->type == A1IPU_T_NV12 || fmt->type == A1IPU_T_NV21;
	dma_addr_t uv = base + (dma_addr_t)stride * f->pix.height;
	s32 ystride = stride, uvstride = fmt->yuv ? stride : 0;
	dma_addr_t y;

	if (ctx->vflip) {
		y = base + (dma_addr_t)(r->top + r->height - 1) * stride;
		uv += (dma_addr_t)(((r->top + r->height) >> sh) - 1) * stride;
		ystride = -ystride;
		uvstride = -uvstride;
	} else {
		y = base + (dma_addr_t)r->top * stride;
		uv += (dma_addr_t)(r->top >> sh) * stride;
	}
	v[PLANE_SIZE] = r->width << 16 | r->height;
	v[PLANE_ADDR] = y + r->left * fmt->depth;
	v[PLANE_ADDR_UV] = fmt->yuv ? uv + r->left : 0;
	v[PLANE_STRIDE] = (ystride & 0xffff) | ((u32)uvstride & 0xffff) << 16;
	v[PLANE_INFO] = PLANE_INFO_ENABLE | fmt->order << 20 | fmt->type << 16 | 0xff;
}

/*
 * The block puts the first output pixel on the first input pixel, and a
 * centred scaling puts it (step - 1) / 2 input pixels further in, with step =
 * src / dst. Move the start in by the whole pixels of that, when reducing, by
 * making the source rectangle start later: the steps stay those of the whole
 * rectangle. The rest, less than a pixel, stays. A chroma pair moves in two
 * pixels and a mirrored row is left alone.
 */
static void a1ipu_centre(const struct a1ipu_ctx *ctx, struct v4l2_rect *r)
{
	const struct a1ipu_frame *in = &ctx->in, *out = &ctx->out;
	u32 kx = 0, ky = 0;

	if (in->crop.width > out->crop.width && !ctx->hflip)
		kx = (in->crop.width - out->crop.width) / (2 * out->crop.width);
	if (in->crop.height > out->crop.height)
		ky = (in->crop.height - out->crop.height) / (2 * out->crop.height);
	if (in->fmt->yuv)
		kx &= ~1;
	if (in->fmt->type == A1IPU_T_NV12 || in->fmt->type == A1IPU_T_NV21)
		ky &= ~1;
	r->left += kx;
	r->width -= kx;
	/* a flipped frame starts at its last row: only the size shrinks */
	if (!ctx->vflip)
		r->top += ky;
	r->height -= ky;
}

void a1ipu_hw_start(struct a1ipu_ctx *ctx, dma_addr_t src, dma_addr_t dst)
{
	struct a1ipu_dev *ipu = ctx->ipu;
	const struct a1ipu_frame *in = &ctx->in, *out = &ctx->out;
	struct a1ipu_desc d = { .w = ipu->desc };
	bool scale = in->crop.width != out->crop.width ||
		     in->crop.height != out->crop.height;
	bool copy = !scale && !in->fmt->yuv && !ctx->hflip &&
		    in->fmt->type == out->fmt->type && in->fmt->order == out->fmt->order;
	struct v4l2_rect rect = in->crop;
	u32 v[7] = { };

	if (scale)
		a1ipu_centre(ctx, &rect);

	v[0] = 1;
	a1ipu_cmd(&d, IIP_JOBRST, 1, v);

	a1ipu_source(in, &rect, ctx, src, v);
	v[PLANE_INFO2] = copy ? 0 : 0x100;
	v[PLANE_INFO3] = 0;
	a1ipu_cmd(&d, IIP_FG, 7, v);

	v[PLANE_SIZE] = out->crop.width << 16 | out->crop.height;
	v[PLANE_ADDR] = dst + out->crop.top * out->pix.bytesperline +
			out->crop.left * out->fmt->depth;
	v[PLANE_ADDR_UV] = 0;
	v[PLANE_STRIDE] = out->pix.bytesperline;
	v[PLANE_INFO] = PLANE_INFO_ENABLE | out->fmt->order << 20 |
			out->fmt->type << 16 | (copy ? PLANE_INFO_COPY | 0xff : 0x80ff) |
			(ctx->hflip ? PLANE_INFO_HMIRROR : 0);
	a1ipu_cmd(&d, IIP_OT, 5, v);

	if (in->fmt->yuv) {
		u32 csc[6];
		u32 enc = in->pix.ycbcr_enc, quant = in->pix.quantization;

		if (enc == V4L2_YCBCR_ENC_DEFAULT)
			enc = V4L2_MAP_YCBCR_ENC_DEFAULT(in->pix.colorspace);
		if (quant == V4L2_QUANTIZATION_DEFAULT)
			quant = V4L2_MAP_QUANTIZATION_DEFAULT(false, in->pix.colorspace, enc);
		a1ipu_csc_matrix(enc, quant, csc);
		a1ipu_cmd(&d, IIP_CSC, 6, csc);
	}
	if (scale) {
		v[0] = 0x11;
		v[1] = (in->crop.width << 14) / out->crop.width;
		v[2] = (in->crop.height << 14) / out->crop.height;
		v[3] = 0;
		v[4] = 0x8080;
		v[5] = 0;
		a1ipu_cmd(&d, IIP_SCALER, 6, v);
	}
	v[0] = 1;
	a1ipu_cmd(&d, IIP_KICK, 1, v);

	d.w[0] = (scale ? 0xe | A1IPU_DESC_SCALE : 0xd) | d.n << 16;
	d.w[1] = A1IPU_DESC_NEXT_NONE;
	d.w[2] = scale ? ctx->tab_dma + ctx->job_y * A1IPU_TABLE_SLOT : 0;
	d.w[3] = scale ? ctx->tab_dma + ctx->job_x * A1IPU_TABLE_SLOT : 0;

	writel(ipu->desc_dma, ipu->regs + IPU_CHAIN_ADDR);
	writel(1, ipu->regs + IPU_CHAIN_GO);
}

u32 a1ipu_hw_irq(struct a1ipu_dev *ipu)
{
	u32 st = readl(ipu->regs + IPU_STATUS);
	u32 iip = readl(ipu->regs + IIP_STATUS);
	u32 ret = 0;

	if (!st && !iip)
		return 0;
	writel(st, ipu->regs + IPU_STATUS_CLR);
	writel(iip, ipu->regs + IIP_STATUS_CLR);
	ret = A1IPU_IRQ_SEEN;
	if (st & IPU_STATUS_DONE)
		ret |= A1IPU_IRQ_DONE;
	if (iip & IIP_ERR_MASK)
		ret |= A1IPU_IRQ_ERR;
	return ret;
}

/* reset both blocks and wait until either one reads back zero, which is what the block does */
int a1ipu_hw_reset(struct a1ipu_dev *ipu)
{
	unsigned int i;

	writel(1, ipu->regs + IIP_RESET);
	writel(1, ipu->regs + IPU_RESET);
	for (i = 0; i < 1000; i++) {
		if (!readl(ipu->regs + IPU_RESET) || !readl(ipu->regs + IIP_RESET))
			break;
		usleep_range(1000, 2000);
	}
	writel(0, ipu->regs + IPU_STATUS_MASK);
	writel(0, ipu->regs + IIP_MASK);
	writel(readl(ipu->regs + IPU_STATUS), ipu->regs + IPU_STATUS_CLR);
	writel(readl(ipu->regs + IIP_STATUS), ipu->regs + IIP_STATUS_CLR);
	return i == 1000 ? -ETIMEDOUT : 0;
}
