// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU HEVC codec driver
 *
 * Copyright (C) 2020 Safran Passenger Innovations LLC
 */

#include <linux/types.h>
#include <media/v4l2-mem2mem.h>

#include "hantro.h"
#include "hantro_hw.h"

#define VERT_FILTER_RAM_SIZE 8 /* bytes per pixel row */
/*
 * BSD control data of current picture at tile border
 * 128 bits per 4x4 tile = 128/(8*4) bytes per row
 */
#define BSD_CTRL_RAM_SIZE 4 /* bytes per pixel row */
/* tile border coefficients of filter */
#define VERT_SAO_RAM_SIZE 48 /* bytes per pixel */

#define SCALING_LIST_SIZE (16 * 64)

#define MAX_TILE_COLS 20
#define MAX_TILE_ROWS 22

static bool hevc_use_compression = IS_ENABLED(CONFIG_VIDEO_HANTRO_HEVC_RFC);
module_param_named(hevc_use_compression, hevc_use_compression, bool, 0644);
MODULE_PARM_DESC(hevc_use_compression,
		 "Use reference frame compression for HEVC");

void hantro_hevc_ref_init(struct hantro_ctx *ctx)
{
	struct hantro_hevc_dec_hw_ctx *hevc_dec = &ctx->hevc_dec;

	hevc_dec->ref_bufs_used = 0;
}

dma_addr_t hantro_hevc_get_ref_buf(struct hantro_ctx *ctx,
				   s32 poc)
{
	struct hantro_hevc_dec_hw_ctx *hevc_dec = &ctx->hevc_dec;
	int i;

	/* Find the reference buffer in already known ones */
	for (i = 0;  i < NUM_REF_PICTURES; i++) {
		if (hevc_dec->ref_bufs_poc[i] == poc) {
			hevc_dec->ref_bufs_used |= 1 << i;
			return hevc_dec->ref_bufs[i].dma;
		}
	}

	return 0;
}

int hantro_hevc_add_ref_buf(struct hantro_ctx *ctx, int poc, dma_addr_t addr)
{
	struct hantro_hevc_dec_hw_ctx *hevc_dec = &ctx->hevc_dec;
	int i;

	/* Add a new reference buffer */
	for (i = 0; i < NUM_REF_PICTURES; i++) {
		if (!(hevc_dec->ref_bufs_used & 1 << i)) {
			hevc_dec->ref_bufs_used |= 1 << i;
			hevc_dec->ref_bufs_poc[i] = poc;
			hevc_dec->ref_bufs[i].dma = addr;
			return 0;
		}
	}

	return -EINVAL;
}

static int tile_buffer_get(struct hantro_dev *vpu, struct hantro_aux_buf *buf, size_t size)
{
	if (buf->cpu && buf->size >= size)
		return 0;

	if (buf->cpu)
		dma_free_coherent(vpu->dev, buf->size, buf->cpu, buf->dma);
	buf->size = size;
	buf->cpu = dma_alloc_coherent(vpu->dev, size, &buf->dma, GFP_KERNEL);

	return buf->cpu ? 0 : -ENOMEM;
}

static int tile_buffer_reallocate(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_hevc_dec_hw_ctx *hevc_dec = &ctx->hevc_dec;
	const struct v4l2_ctrl_hevc_pps *pps = hevc_dec->ctrls.pps;
	const struct v4l2_ctrl_hevc_sps *sps = hevc_dec->ctrls.sps;
	/* one row of each tile border */
	size_t rows = ALIGN(sps->pic_height_in_luma_samples, 64) * pps->num_tile_columns_minus1;
	int ret;

	if (!rows)
		return 0;

	ret = tile_buffer_get(vpu, &hevc_dec->tile_filter,
			      VERT_FILTER_RAM_SIZE * rows * ctx->bit_depth / 8);
	if (!ret)
		ret = tile_buffer_get(vpu, &hevc_dec->tile_sao,
				      VERT_SAO_RAM_SIZE * rows * ctx->bit_depth / 8);
	if (!ret)
		ret = tile_buffer_get(vpu, &hevc_dec->tile_bsd, BSD_CTRL_RAM_SIZE * rows);

	return ret;
}

static int hantro_hevc_validate_sps(struct hantro_ctx *ctx, const struct v4l2_ctrl_hevc_sps *sps)
{
	unsigned int log2_ctb_size = sps->log2_min_luma_coding_block_size_minus3 + 3 +
				     sps->log2_diff_max_min_luma_coding_block_size;

	/* The buffers are for the format's size, the hardware goes by the SPS */
	if (sps->pic_width_in_luma_samples > ctx->src_fmt.width ||
	    sps->pic_height_in_luma_samples > ctx->src_fmt.height ||
	    !sps->pic_width_in_luma_samples || !sps->pic_height_in_luma_samples)
		return -EINVAL;

	/* The motion data is for CTBs of 16x16 to 64x64 */
	if (sps->log2_min_luma_coding_block_size_minus3 > 3 ||
	    sps->log2_diff_max_min_luma_coding_block_size > 3 ||
	    log2_ctb_size < 4 || log2_ctb_size > 6 ||
	    (sps->pic_width_in_luma_samples | sps->pic_height_in_luma_samples) &
	    ((8 << sps->log2_min_luma_coding_block_size_minus3) - 1))
		return -EINVAL;

	/* The picture buffers are for one depth */
	if (sps->bit_depth_luma_minus8 + 8 != ctx->bit_depth ||
	    sps->bit_depth_chroma_minus8 != sps->bit_depth_luma_minus8)
		return -EINVAL;

	/*
	 * for tile pixel format check if the width and height match
	 * hardware constraints
	 */
	if (ctx->vpu_dst_fmt->fourcc == V4L2_PIX_FMT_NV12_4L4) {
		if (ctx->dst_fmt.width !=
		    ALIGN(sps->pic_width_in_luma_samples, ctx->vpu_dst_fmt->frmsize.step_width))
			return -EINVAL;

		if (ctx->dst_fmt.height !=
		    ALIGN(sps->pic_height_in_luma_samples, ctx->vpu_dst_fmt->frmsize.step_height))
			return -EINVAL;
	}

	return 0;
}

/* The hardware goes by the sizes of the tiles: they have to add up to the picture */
static int hantro_hevc_validate_tiles(const struct v4l2_ctrl_hevc_sps *sps,
				      const struct v4l2_ctrl_hevc_pps *pps)
{
	unsigned int ctb_size = 8 << (sps->log2_min_luma_coding_block_size_minus3 +
				      sps->log2_diff_max_min_luma_coding_block_size);
	unsigned int width = DIV_ROUND_UP(sps->pic_width_in_luma_samples, ctb_size);
	unsigned int height = DIV_ROUND_UP(sps->pic_height_in_luma_samples, ctb_size);
	unsigned int cols = pps->num_tile_columns_minus1;
	unsigned int rows = pps->num_tile_rows_minus1;
	unsigned int i;

	if (!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED))
		return 0;

	/* the last column and row have what is left */
	if (!(pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING)) {
		unsigned int w = 0, h = 0;

		for (i = 0; i < cols; i++)
			w += pps->column_width_minus1[i] + 1;
		for (i = 0; i < rows; i++)
			h += pps->row_height_minus1[i] + 1;
		cols = w;
		rows = h;
	}

	return cols < width && rows < height ? 0 : -EINVAL;
}

int hantro_hevc_dec_prepare_run(struct hantro_ctx *ctx)
{
	struct hantro_hevc_dec_hw_ctx *hevc_ctx = &ctx->hevc_dec;
	struct hantro_hevc_dec_ctrls *ctrls = &hevc_ctx->ctrls;
	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	int ret;

	hantro_start_prepare_run(ctx);

	ctrls->decode_params =
		hantro_get_ctrl(ctx, V4L2_CID_STATELESS_HEVC_DECODE_PARAMS);
	if (WARN_ON(!ctrls->decode_params))
		return -EINVAL;

	ctrls->scaling =
		hantro_get_ctrl(ctx, V4L2_CID_STATELESS_HEVC_SCALING_MATRIX);
	if (WARN_ON(!ctrls->scaling))
		return -EINVAL;

	/* Userspace can change the current values at any time: check and use a copy */
	sps = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_HEVC_SPS);
	if (WARN_ON(!sps))
		return -EINVAL;
	hevc_ctx->sps = *sps;
	ctrls->sps = &hevc_ctx->sps;

	ret = hantro_hevc_validate_sps(ctx, ctrls->sps);
	if (ret)
		return ret;

	pps = hantro_get_ctrl(ctx, V4L2_CID_STATELESS_HEVC_PPS);
	if (WARN_ON(!pps))
		return -EINVAL;
	hevc_ctx->pps = *pps;
	ctrls->pps = &hevc_ctx->pps;

	ret = hantro_hevc_validate_tiles(ctrls->sps, ctrls->pps);
	if (ret)
		return ret;

	ret = tile_buffer_reallocate(ctx);
	if (ret)
		return ret;

	return 0;
}

void hantro_hevc_dec_exit(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_hevc_dec_hw_ctx *hevc_dec = &ctx->hevc_dec;

	if (hevc_dec->tile_sizes.cpu)
		dma_free_coherent(vpu->dev, hevc_dec->tile_sizes.size,
				  hevc_dec->tile_sizes.cpu,
				  hevc_dec->tile_sizes.dma);
	hevc_dec->tile_sizes.cpu = NULL;

	if (hevc_dec->scaling_lists.cpu)
		dma_free_coherent(vpu->dev, hevc_dec->scaling_lists.size,
				  hevc_dec->scaling_lists.cpu,
				  hevc_dec->scaling_lists.dma);
	hevc_dec->scaling_lists.cpu = NULL;

	if (hevc_dec->tile_filter.cpu)
		dma_free_coherent(vpu->dev, hevc_dec->tile_filter.size,
				  hevc_dec->tile_filter.cpu,
				  hevc_dec->tile_filter.dma);
	hevc_dec->tile_filter.cpu = NULL;

	if (hevc_dec->tile_sao.cpu)
		dma_free_coherent(vpu->dev, hevc_dec->tile_sao.size,
				  hevc_dec->tile_sao.cpu,
				  hevc_dec->tile_sao.dma);
	hevc_dec->tile_sao.cpu = NULL;

	if (hevc_dec->tile_bsd.cpu)
		dma_free_coherent(vpu->dev, hevc_dec->tile_bsd.size,
				  hevc_dec->tile_bsd.cpu,
				  hevc_dec->tile_bsd.dma);
	hevc_dec->tile_bsd.cpu = NULL;
}

int hantro_hevc_dec_init(struct hantro_ctx *ctx)
{
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_hevc_dec_hw_ctx *hevc_dec = &ctx->hevc_dec;
	unsigned int size;

	memset(hevc_dec, 0, sizeof(*hevc_dec));

	/*
	 * Maximum number of tiles times width and height (2 bytes each),
	 * rounding up to next 16 bytes boundary + one extra 16 byte
	 * chunk (HW guys wanted to have this).
	 */
	size = round_up(MAX_TILE_COLS * MAX_TILE_ROWS * 4 * sizeof(u16) + 16, 16);
	hevc_dec->tile_sizes.cpu = dma_alloc_coherent(vpu->dev, size,
						      &hevc_dec->tile_sizes.dma,
						      GFP_KERNEL);
	if (!hevc_dec->tile_sizes.cpu)
		return -ENOMEM;

	hevc_dec->tile_sizes.size = size;

	hevc_dec->scaling_lists.cpu = dma_alloc_coherent(vpu->dev, SCALING_LIST_SIZE,
							 &hevc_dec->scaling_lists.dma,
							 GFP_KERNEL);
	if (!hevc_dec->scaling_lists.cpu)
		return -ENOMEM;

	hevc_dec->scaling_lists.size = SCALING_LIST_SIZE;

	hantro_hevc_ref_init(ctx);

	hevc_dec->use_compression =
		hevc_use_compression & hantro_needs_postproc(ctx, ctx->vpu_dst_fmt);

	return 0;
}
