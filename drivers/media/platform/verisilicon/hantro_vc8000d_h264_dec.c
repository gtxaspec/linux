// SPDX-License-Identifier: GPL-2.0-only
/*
 * VC8000D decoder: H.264
 *
 * The fields are those of the G1, with addresses and strides as in the G2.
 */

#include <media/v4l2-mem2mem.h>

#include "hantro.h"
#include "hantro_g1_regs.h"
#include "hantro_hw.h"
#include "hantro_vc8000d_regs.h"

#define VC8000D_H264_DEC_MODE		15
#define VC8000D_MB_LOG2			4
#define VC8000D_MIN_BLOCK_LOG2		3

static void set_params(struct hantro_ctx *ctx)
{
	const struct hantro_h264_dec_ctrls *ctrls = &ctx->h264_dec.ctrls;
	const struct v4l2_ctrl_h264_decode_params *dec_param = ctrls->decode;
	const struct v4l2_ctrl_h264_sps *sps = ctrls->sps;
	const struct v4l2_ctrl_h264_pps *pps = ctrls->pps;
	unsigned int width = ctx->src_fmt.width;
	unsigned int height = ctx->src_fmt.height;
	struct hantro_dev *vpu = ctx->dev;
	u32 reg;

	hantro_reg_write(vpu, &vc8000d_tab_swap, VC8000D_TAB_SWAP_H264);
	hantro_reg_write(vpu, &vc8000d_tiled_mode_lsb, 1);

	/* prepare_run() has set the bit for the compression here */
	reg = vdpu_read(vpu, G1_REG_DEC_CTRL0);
	if (sps->profile_idc > 66) {
		reg |= G1_REG_DEC_CTRL0_PICORD_COUNT_E;
		if (dec_param->nal_ref_idc)
			reg |= G1_REG_DEC_CTRL0_WRITE_MVS_E;
	}
	reg |= G1_REG_DEC_CTRL0_PIC_TOPFIELD_E;
	vdpu_write_relaxed(vpu, reg, G1_REG_DEC_CTRL0);
	hantro_reg_write(vpu, &g2_mode, VC8000D_H264_DEC_MODE);

	hantro_reg_write(vpu, &g2_pic_width_in_cbs, width >> VC8000D_MIN_BLOCK_LOG2);
	hantro_reg_write(vpu, &g2_pic_height_in_cbs, height >> VC8000D_MIN_BLOCK_LOG2);
	hantro_reg_write(vpu, &g2_num_ref_frames, sps->max_num_ref_frames);
	hantro_reg_write(vpu, &g2_min_cb_size, VC8000D_MIN_BLOCK_LOG2);
	hantro_reg_write(vpu, &g2_max_cb_size, VC8000D_MB_LOG2);
	hantro_reg_write(vpu, &g2_pic_width_4x4, width / 4);
	hantro_reg_write(vpu, &g2_pic_height_4x4, height / 4);

	reg = G1_REG_DEC_CTRL2_CH_QP_OFFSET(pps->chroma_qp_index_offset) |
	      G1_REG_DEC_CTRL2_CH_QP_OFFSET2(pps->second_chroma_qp_index_offset);
	if (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT)
		reg |= G1_REG_DEC_CTRL2_TYPE1_QUANT_E;
	vdpu_write_relaxed(vpu, reg, G1_REG_DEC_CTRL2);

	hantro_reg_write(vpu, &vc8000d_start_code_e, 1);
	hantro_reg_write(vpu, &vc8000d_init_qp, pps->pic_init_qp_minus26 + 26);

	reg = G1_REG_DEC_CTRL4_FRAMENUM_LEN(sps->log2_max_frame_num_minus4 + 4) |
	      G1_REG_DEC_CTRL4_FRAMENUM(dec_param->frame_num) |
	      G1_REG_DEC_CTRL4_WEIGHT_BIPR_IDC(pps->weighted_bipred_idc);
	if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)
		reg |= G1_REG_DEC_CTRL4_CABAC_E;
	if (sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE)
		reg |= G1_REG_DEC_CTRL4_DIR_8X8_INFER_E;
	if (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED)
		reg |= G1_REG_DEC_CTRL4_WEIGHT_PRED_E;
	vdpu_write_relaxed(vpu, reg, G1_REG_DEC_CTRL4);

	/* the bit depth is where the G1 has the IDR picture's id */
	hantro_reg_write(vpu, &vc8000d_h264_idr_pic_id, dec_param->idr_pic_id);
	reg = G1_REG_DEC_CTRL5_REFPIC_MK_LEN(dec_param->dec_ref_pic_marking_bit_size);
	if (pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED)
		reg |= G1_REG_DEC_CTRL5_CONST_INTRA_E;
	if (pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT)
		reg |= G1_REG_DEC_CTRL5_FILT_CTRL_PRES;
	if (pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT)
		reg |= G1_REG_DEC_CTRL5_RDPIC_CNT_PRES;
	if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
		reg |= G1_REG_DEC_CTRL5_8X8TRANS_FLAG_E;
	if (dec_param->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC)
		reg |= G1_REG_DEC_CTRL5_IDR_PIC_E;
	vdpu_write_relaxed(vpu, reg, G1_REG_DEC_CTRL5);

	reg = G1_REG_DEC_CTRL6_PPS_ID(pps->pic_parameter_set_id) |
	      G1_REG_DEC_CTRL6_REFIDX0_ACTIVE(pps->num_ref_idx_l0_default_active_minus1 + 1) |
	      G1_REG_DEC_CTRL6_REFIDX1_ACTIVE(pps->num_ref_idx_l1_default_active_minus1 + 1) |
	      G1_REG_DEC_CTRL6_POC_LENGTH(dec_param->pic_order_cnt_bit_size);
	vdpu_write_relaxed(vpu, reg, G1_REG_DEC_CTRL6);

	vdpu_write_relaxed(vpu,
			   G1_REG_PRED_FLT_PRED_BC_TAP_0_0(1) |
			   G1_REG_PRED_FLT_PRED_BC_TAP_0_1(-5 & 0x3ff) |
			   G1_REG_PRED_FLT_PRED_BC_TAP_0_2(20),
			   G1_REG_PRED_FLT);
	hantro_reg_write(vpu, &g2_apf_threshold, 8);
}

static void set_ref_lists(struct hantro_ctx *ctx)
{
	const struct v4l2_h264_reference *p = ctx->h264_dec.reflists.p;
	const struct v4l2_h264_reference *b0 = ctx->h264_dec.reflists.b0;
	const struct v4l2_h264_reference *b1 = ctx->h264_dec.reflists.b1;
	struct hantro_dev *vpu = ctx->dev;
	unsigned int i;
	u32 reg;

	vdpu_write_relaxed(vpu, ctx->h264_dec.dpb_valid, G1_REG_VALID_REF);
	vdpu_write_relaxed(vpu, ctx->h264_dec.dpb_longterm, G1_REG_LT_REF);

	for (i = 0; i < HANTRO_H264_DPB_SIZE; i += 2) {
		reg = G1_REG_REF_PIC_REFER0_NBR(hantro_h264_get_ref_nbr(ctx, i)) |
		      G1_REG_REF_PIC_REFER1_NBR(hantro_h264_get_ref_nbr(ctx, i + 1));
		vdpu_write_relaxed(vpu, reg, G1_REG_REF_PIC(i / 2));
	}

	/* where the G2 has the lists of an HEVC picture, the last entries alone */
	for (i = 0; i < 15; i += 3) {
		reg = G1_REG_BD_REF_PIC_BINIT_RLIST_F0(b0[i].index) |
		      G1_REG_BD_REF_PIC_BINIT_RLIST_F1(b0[i + 1].index) |
		      G1_REG_BD_REF_PIC_BINIT_RLIST_F2(b0[i + 2].index) |
		      G1_REG_BD_REF_PIC_BINIT_RLIST_B0(b1[i].index) |
		      G1_REG_BD_REF_PIC_BINIT_RLIST_B1(b1[i + 1].index) |
		      G1_REG_BD_REF_PIC_BINIT_RLIST_B2(b1[i + 2].index);
		vdpu_write_relaxed(vpu, reg, VC8000D_REG_H264_B_LIST(i / 3));
	}
	reg = G1_REG_BD_REF_PIC_BINIT_RLIST_F0(b0[15].index) |
	      G1_REG_BD_REF_PIC_BINIT_RLIST_B0(b1[15].index);
	vdpu_write_relaxed(vpu, reg, VC8000D_REG_H264_B_LIST(5));

	reg = G1_REG_BD_P_REF_PIC_PINIT_RLIST_F0(p[0].index) |
	      G1_REG_BD_P_REF_PIC_PINIT_RLIST_F1(p[1].index) |
	      G1_REG_BD_P_REF_PIC_PINIT_RLIST_F2(p[2].index) |
	      G1_REG_BD_P_REF_PIC_PINIT_RLIST_F3(p[3].index);
	vdpu_write_relaxed(vpu, reg, G1_REG_BD_P_REF_PIC);

	for (i = 4; i < HANTRO_H264_DPB_SIZE; i += 6) {
		reg = G1_REG_FWD_PIC_PINIT_RLIST_F0(p[i].index) |
		      G1_REG_FWD_PIC_PINIT_RLIST_F1(p[i + 1].index) |
		      G1_REG_FWD_PIC_PINIT_RLIST_F2(p[i + 2].index) |
		      G1_REG_FWD_PIC_PINIT_RLIST_F3(p[i + 3].index) |
		      G1_REG_FWD_PIC_PINIT_RLIST_F4(p[i + 4].index) |
		      G1_REG_FWD_PIC_PINIT_RLIST_F5(p[i + 5].index);
		vdpu_write_relaxed(vpu, reg, G1_REG_FWD_PIC((i - 4) / 6));
	}
}

static int set_buffers(struct hantro_ctx *ctx)
{
	unsigned int stride = ctx->ref_fmt.plane_fmt[0].bytesperline;
	size_t chroma_offset = stride * ctx->ref_fmt.height;
	size_t mv_offset = ALIGN(chroma_offset * 3 / 2, 16);
	struct vb2_v4l2_buffer *src_buf = hantro_get_src_buf(ctx);
	struct vb2_v4l2_buffer *dst_buf = hantro_get_dst_buf(ctx);
	struct hantro_dev *vpu = ctx->dev;
	dma_addr_t addr;
	unsigned int i;

	hantro_write_addr(vpu, G2_STREAM_ADDR,
			  vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0));
	hantro_reg_write(vpu, &g2_stream_len, vb2_get_plane_payload(&src_buf->vb2_buf, 0));
	hantro_reg_write(vpu, &g2_strm_buffer_len, vb2_plane_size(&src_buf->vb2_buf, 0));
	hantro_reg_write(vpu, &g2_strm_start_offset, 0);

	addr = hantro_get_dec_buf_addr(ctx, &dst_buf->vb2_buf);
	if (!addr)
		return -ENOMEM;

	hantro_write_addr(vpu, G2_OUT_LUMA_ADDR, addr);
	hantro_write_addr(vpu, G2_OUT_CHROMA_ADDR, addr + chroma_offset);
	hantro_write_addr(vpu, G2_OUT_MV_ADDR, addr + mv_offset);

	for (i = 0; i < HANTRO_H264_DPB_SIZE; i++) {
		addr = hantro_h264_get_ref_buf(ctx, i);
		hantro_write_addr(vpu, G2_REF_LUMA_ADDR(i), addr);
		/* the flags in the low bits are for the luma address only */
		addr = ALIGN_DOWN(addr, 4);
		hantro_write_addr(vpu, G2_REF_CHROMA_ADDR(i), addr + chroma_offset);
		hantro_write_addr(vpu, G2_REF_MV_ADDR(i), addr + mv_offset);
	}

	hantro_write_addr(vpu, VC8000D_REG_H264_TABLE, ctx->h264_dec.priv.dma);

	return 0;
}

static void keep_refs(struct hantro_ctx *ctx)
{
	const struct v4l2_h264_dpb_entry *dpb = ctx->h264_dec.dpb;
	DECLARE_BITMAP(refs, MAX_POSTPROC_BUFFERS) = {};
	unsigned int i;

	for (i = 0; i < HANTRO_H264_DPB_SIZE; i++)
		if (dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE)
			hantro_postproc_mark_ref(ctx, refs, dpb[i].reference_ts);
	hantro_postproc_keep_refs(ctx, refs);
}

int hantro_vc8000d_h264_dec_run(struct hantro_ctx *ctx)
{
	const struct hantro_h264_dec_ctrls *ctrls = &ctx->h264_dec.ctrls;
	struct hantro_dev *vpu = ctx->dev;
	int ret;

	ret = hantro_h264_dec_prepare_run(ctx);
	if (ret)
		return ret;

	/* Also when the SPS is still the control's default, or does not fit the picture */
	if (!(ctrls->sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ||
	    ctrls->sps->chroma_format_idc != 1 ||
	    ctrls->decode->flags & (V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC |
				    V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD))
		return -EINVAL;

	keep_refs(ctx);
	hantro_vc8000d_prepare_run(ctx);
	set_params(ctx);
	set_ref_lists(ctx);
	ret = set_buffers(ctx);
	if (ret)
		return ret;

	hantro_end_prepare_run(ctx);

	vdpu_write(vpu, G2_REG_INTERRUPT_DEC_E, G2_REG_INTERRUPT);

	return 0;
}
