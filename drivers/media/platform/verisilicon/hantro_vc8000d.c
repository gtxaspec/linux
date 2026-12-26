// SPDX-License-Identifier: GPL-2.0-only
/*
 * VC8000D decoder: interrupt, reset and post-processor
 */

#include <linux/iopoll.h>
#include <linux/pm_runtime.h>
#include <media/v4l2-mem2mem.h>

#include "hantro.h"
#include "hantro_hw.h"
#include "hantro_vc8000d_regs.h"

#define VC8000D_IDLE_TIMEOUT_US		100
#define VC8000D_ABORT_TIMEOUT_US	2000

static bool hantro_vc8000d_wait_idle(struct hantro_dev *vpu, unsigned int timeout_us)
{
	u32 status;

	return !readl_poll_timeout_atomic(vpu->dec_base + G2_REG_INTERRUPT, status,
					  !(status & VC8000D_REG_INTERRUPT_BUSY),
					  1, timeout_us);
}

/*
 * A new job or a stopped clock while the decoder is still on the bus leaves it
 * stuck until the SoC is reset. It can be there for a moment after the
 * interrupt of a broken stream, and stays there when the stream has ended too
 * soon.
 */
static void hantro_vc8000d_stop(struct hantro_dev *vpu)
{
	if (!hantro_vc8000d_wait_idle(vpu, VC8000D_IDLE_TIMEOUT_US)) {
		vdpu_write(vpu, G2_REG_INTERRUPT_DEC_ABORT_E | G2_REG_INTERRUPT_DEC_IRQ_DIS |
				G2_REG_INTERRUPT_DEC_E, G2_REG_INTERRUPT);
		if (!hantro_vc8000d_wait_idle(vpu, VC8000D_ABORT_TIMEOUT_US))
			dev_err_ratelimited(vpu->dev, "the decoder does not stop\n");
	}
	vdpu_write(vpu, 0, G2_REG_INTERRUPT);
}

irqreturn_t hantro_vc8000d_irq(int irq, void *dev_id)
{
	struct hantro_dev *vpu = dev_id;
	u32 status;

	/* the registers are not there with the clock off */
	if (pm_runtime_get_if_active(vpu->dev) <= 0)
		return IRQ_NONE;

	status = vdpu_read(vpu, G2_REG_INTERRUPT);
	if (status & G2_REG_INTERRUPT_DEC_IRQ) {
		hantro_vc8000d_stop(vpu);
		if (!(status & G2_REG_INTERRUPT_DEC_RDY_INT))
			vpu_debug(1, "decoding failed, status 0x%08x\n", status);
		hantro_irq_done(vpu, status & G2_REG_INTERRUPT_DEC_RDY_INT ?
				VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
	}
	pm_runtime_put_autosuspend(vpu->dev);

	return status & G2_REG_INTERRUPT_DEC_IRQ ? IRQ_HANDLED : IRQ_NONE;
}

void hantro_vc8000d_reset(struct hantro_ctx *ctx)
{
	hantro_vc8000d_stop(ctx->dev);
}

/*
 * What both codecs set alike. The registers have other fields for each codec,
 * so nothing may be left over from the job before.
 */
void hantro_vc8000d_prepare_run(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	unsigned int stride = ctx->ref_fmt.plane_fmt[0].bytesperline * TILE_MB_DIM;
	u32 reg;

	for (reg = VC8000D_REG_DEC_CTRL; reg <= VC8000D_REG_LAST_CTRL; reg += 4)
		vdpu_write_relaxed(vpu, 0, reg);

	hantro_reg_write(vpu, &vc8000d_clk_gate_e, 1);
	hantro_reg_write(vpu, &vc8000d_ref_compress_bypass, 1);
	hantro_reg_write(vpu, &vc8000d_burst_cross_4k_e, 0);
	hantro_reg_write(vpu, &vc8000d_ref_luma_stride, stride);
	hantro_reg_write(vpu, &vc8000d_ref_chroma_stride, stride);
	hantro_reg_write(vpu, &g2_buswidth, BUS_WIDTH_128);
	hantro_reg_write(vpu, &g2_max_burst, 16);
	vdpu_write_relaxed(vpu, VC8000D_TIMEOUT_E | VC8000D_TIMEOUT_CYCLES,
			   VC8000D_REG_BUS_TIMEOUT);
	vdpu_write_relaxed(vpu, VC8000D_TIMEOUT_E | VC8000D_TIMEOUT_CYCLES,
			   VC8000D_REG_CORE_TIMEOUT);
}

static void hantro_vc8000d_postproc_enable(struct hantro_ctx *ctx)
{
	const struct v4l2_pix_format_mplane *fmt = &ctx->dst_fmt;
	unsigned int stride = fmt->plane_fmt[0].bytesperline;
	struct hantro_dev *vpu = ctx->dev;
	dma_addr_t dma;

	dma = vb2_dma_contig_plane_dma_addr(&hantro_get_dst_buf(ctx)->vb2_buf, 0);

	vdpu_write_relaxed(vpu, VC8000D_PP_IN_FORMAT(VC8000D_PP_IN_YUV420) |
			   VC8000D_PP_OUT_FORMAT(VC8000D_PP_OUT_NV12), VC8000D_REG_PP_FORMAT);
	vdpu_write_relaxed(vpu, dma, VC8000D_REG_PP_OUT_LUMA);
	vdpu_write_relaxed(vpu, dma + stride * fmt->height, VC8000D_REG_PP_OUT_CHROMA);
	vdpu_write_relaxed(vpu, VC8000D_PP_PAIR(stride, stride), VC8000D_REG_PP_OUT_STRIDE);
	vdpu_write_relaxed(vpu, 0, VC8000D_REG_PP_CROP);
	vdpu_write_relaxed(vpu, VC8000D_PP_PAIR(fmt->width / 2, fmt->height / 2),
			   VC8000D_REG_PP_IN_SIZE);
	vdpu_write_relaxed(vpu, VC8000D_PP_PAIR(fmt->width, fmt->height),
			   VC8000D_REG_PP_OUT_SIZE);
	vdpu_write_relaxed(vpu, VC8000D_PP_DUP_NONE, VC8000D_REG_PP_DUP);
	vdpu_write_relaxed(vpu, 0, VC8000D_REG_PP1_CTRL);
	vdpu_write_relaxed(vpu, 1, VC8000D_REG_PP_CTRL);
}

static void hantro_vc8000d_postproc_disable(struct hantro_ctx *ctx)
{
	vdpu_write_relaxed(ctx->dev, 0, VC8000D_REG_PP_CTRL);
	vdpu_write_relaxed(ctx->dev, 0, VC8000D_REG_PP1_CTRL);
}

const struct hantro_postproc_ops hantro_vc8000d_postproc_ops = {
	.enable = hantro_vc8000d_postproc_enable,
	.disable = hantro_vc8000d_postproc_disable,
};
