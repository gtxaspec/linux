// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic A1: VC8000D decoder behind a command sequencer and a cache block
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/soc/ingenic/a1-vpu.h>

#include "hantro.h"
#include "hantro_hw.h"

#define A1_MAX_SIZE		4096

#define A1_DEC_OFFSET		0x1000
#define A1_DEC_INT		0x1004

#define A1_VCMD_CTRL		0x0040
#define A1_VCMD_CTRL_RESET	BIT(1)
#define A1_VCMD_INT_ENABLE	0x0048
#define A1_VCMD_CORE_INT_MASK	0x0064

#define A1_CACHE_ENABLE		0x2020
#define A1_CACHE_INT		0x202c
#define A1_CACHE_INT_ALL	0xf
#define A1_CACHE_SHAPER_ENABLE	0x2204
#define A1_CACHE_SHAPER_CTRL	0x2208

static const struct hantro_fmt a1_vdec_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12_4L4,
		.codec_mode = HANTRO_MODE_NONE,
		.match_depth = true,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = A1_MAX_SIZE,
			.step_width = 8,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = A1_MAX_SIZE,
			.step_height = 8,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_HEVC_SLICE,
		.codec_mode = HANTRO_MODE_HEVC_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = A1_MAX_SIZE,
			.step_width = 8,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = A1_MAX_SIZE,
			.step_height = 8,
		},
	},
	{
		.fourcc = V4L2_PIX_FMT_H264_SLICE,
		.codec_mode = HANTRO_MODE_H264_DEC,
		.max_depth = 2,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = A1_MAX_SIZE,
			.step_width = MB_DIM,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = A1_MAX_SIZE,
			.step_height = MB_DIM,
		},
	},
};

static const struct hantro_fmt a1_vdec_postproc_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.codec_mode = HANTRO_MODE_NONE,
		.match_depth = true,
		.postprocessed = true,
		.frmsize = {
			.min_width = FMT_MIN_WIDTH,
			.max_width = A1_MAX_SIZE,
			.step_width = 8,
			.min_height = FMT_MIN_HEIGHT,
			.max_height = A1_MAX_SIZE,
			.step_height = 8,
		},
	},
};

/*
 * The decoder's clock must be off while the JPEG encoder works, and the two
 * share a lock for that. A job of the encoder with the clock on leaves the
 * next access to a register of the decoder hanging the SoC. So the clock is on
 * for a job only, and nothing here touches a register outside one.
 *
 * The decoder is driven through its own registers, the blocks around it stay off
 */
static void a1_vdec_job_begin(struct hantro_dev *vpu)
{
	void __iomem *base = vpu->reg_bases[0];

	ingenic_a1_vpu_lock();
	/* the clocks are prepared, and enabling a gate does not fail */
	WARN_ON(clk_bulk_enable(vpu->variant->num_clocks, vpu->clocks));

	writel(A1_VCMD_CTRL_RESET, base + A1_VCMD_CTRL);
	udelay(1);
	writel(0, base + A1_VCMD_CTRL);
	writel(0, base + A1_VCMD_INT_ENABLE);
	writel(0, base + A1_DEC_INT);
	writel(0, base + A1_VCMD_CORE_INT_MASK);

	writel(0, base + A1_CACHE_ENABLE);
	writel(0, base + A1_CACHE_SHAPER_ENABLE);
	writel(0, base + A1_CACHE_SHAPER_CTRL);
	writel(A1_CACHE_INT_ALL, base + A1_CACHE_INT);

	enable_irq(vpu->irq);
}

static void a1_vdec_job_end(struct hantro_dev *vpu)
{
	/* called by the watchdog too: a late handler must be done with the clock */
	disable_irq_nosync(vpu->irq);
	if (!in_hardirq())
		synchronize_irq(vpu->irq);

	clk_bulk_disable(vpu->variant->num_clocks, vpu->clocks);
	ingenic_a1_vpu_unlock();
}

static const struct hantro_codec_ops a1_vdec_codec_ops[] = {
	[HANTRO_MODE_H264_DEC] = {
		.run = hantro_vc8000d_h264_dec_run,
		.reset = hantro_vc8000d_reset,
		.init = hantro_h264_dec_init,
		.exit = hantro_h264_dec_exit,
	},
	[HANTRO_MODE_HEVC_DEC] = {
		.run = hantro_g2_hevc_dec_run,
		.reset = hantro_vc8000d_reset,
		.init = hantro_hevc_dec_init,
		.exit = hantro_hevc_dec_exit,
	},
};

static const struct hantro_irq a1_vdec_irqs[] = {
	{ "vdec", hantro_vc8000d_irq },
};

static const char * const a1_vdec_clk_names[] = { "vdec" };

const struct hantro_variant a1_vdec_variant = {
	.dec_offset = A1_DEC_OFFSET,
	.dec_fmts = a1_vdec_fmts,
	.num_dec_fmts = ARRAY_SIZE(a1_vdec_fmts),
	.postproc_fmts = a1_vdec_postproc_fmts,
	.num_postproc_fmts = ARRAY_SIZE(a1_vdec_postproc_fmts),
	.postproc_ops = &hantro_vc8000d_postproc_ops,
	.codec = HANTRO_H264_DECODER | HANTRO_HEVC_DECODER,
	.codec_ops = a1_vdec_codec_ops,
	.job_begin = a1_vdec_job_begin,
	.job_end = a1_vdec_job_end,
	.irqs = a1_vdec_irqs,
	.num_irqs = ARRAY_SIZE(a1_vdec_irqs),
	.clk_names = a1_vdec_clk_names,
	.num_clocks = ARRAY_SIZE(a1_vdec_clk_names),
	.vc8000d = 1,
	.postproc_ref_pool = 1,
};
