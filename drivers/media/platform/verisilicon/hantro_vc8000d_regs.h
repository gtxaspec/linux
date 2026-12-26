/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * VC8000D decoder: the registers that are not where the G2 has them
 */

#ifndef HANTRO_VC8000D_REGS_H_
#define HANTRO_VC8000D_REGS_H_

#include "hantro_g2_regs.h"

/* reg 1: still running, or still on the bus */
#define VC8000D_REG_INTERRUPT_BUS_BUSY	BIT(3)
#define VC8000D_REG_INTERRUPT_BUSY	(G2_REG_INTERRUPT_DEC_E | VC8000D_REG_INTERRUPT_BUS_BUSY)

#define VC8000D_REG_DEC_CTRL	G2_SWREG(2)
#define VC8000D_REG_LAST_CTRL	G2_SWREG(63)

#define vc8000d_tab_swap		G2_DEC_REG(2, 12, 0xf)
#define VC8000D_TAB_SWAP_H264		0x3
#define vc8000d_clk_gate_e		G2_DEC_REG(2, 10, 0x1)
#define vc8000d_tiled_mode_lsb		G2_DEC_REG(2, 7, 0x1)
#define vc8000d_ref_compress_bypass	G2_DEC_REG(3, 8, 0x1)
#define vc8000d_num_tile_cols		G2_DEC_REG(10, 17, 0x7f)
#define vc8000d_num_tile_rows		G2_DEC_REG(10, 12, 0x1f)
#define vc8000d_h264_idr_pic_id		G2_DEC_REG(12, 16, 0xffff)
#define vc8000d_start_code_e		G2_DEC_REG(13, 31, 0x1)
#define vc8000d_init_qp			G2_DEC_REG(13, 24, 0x7f)
#define VC8000D_REG_H264_B_LIST(i)	G2_SWREG(14 + (i))
#define VC8000D_REG_H264_TABLE		G2_SWREG(175)
#define vc8000d_refer_lterm_e		G2_DEC_REG(38, 0, 0xffff)

/*
 * Set, a burst may cross a 4 KB border, which only the cache block in front of
 * the bus takes apart. Without that block the start of each page of the
 * reference pictures is damaged.
 */
#define vc8000d_burst_cross_4k_e	G2_DEC_REG(265, 31, 0x1)

/* bytes in a row of 4x4 tiles */
#define vc8000d_ref_luma_stride		G2_DEC_REG(314, 16, 0xffff)
#define vc8000d_ref_chroma_stride	G2_DEC_REG(314, 0, 0xffff)

/* cycles without progress, not for a whole picture */
#define VC8000D_REG_BUS_TIMEOUT		G2_SWREG(318)
#define VC8000D_REG_CORE_TIMEOUT	G2_SWREG(319)
#define VC8000D_TIMEOUT_E		BIT(31)
#define VC8000D_TIMEOUT_CYCLES		0x500000

/* post-processor, output 0 */
#define vc8000d_pp_out_e		G2_DEC_REG(320, 0, 0x1)
#define VC8000D_REG_PP_CTRL		G2_SWREG(320)
#define VC8000D_REG_PP_FORMAT		G2_SWREG(322)
#define VC8000D_PP_IN_FORMAT(x)		((x) << 27)
#define VC8000D_PP_OUT_FORMAT(x)	((x) << 18)
#define VC8000D_PP_IN_YUV420		1
#define VC8000D_PP_OUT_NV12		0
#define VC8000D_REG_PP_OUT_LUMA		G2_SWREG(326)
#define VC8000D_REG_PP_OUT_CHROMA	G2_SWREG(328)
#define VC8000D_REG_PP_OUT_STRIDE	G2_SWREG(329)
#define VC8000D_REG_PP_CROP		G2_SWREG(330)
#define VC8000D_REG_PP_IN_SIZE		G2_SWREG(331)
#define VC8000D_REG_PP_OUT_SIZE		G2_SWREG(332)
#define VC8000D_REG_PP1_CTRL		G2_SWREG(342)
#define VC8000D_REG_PP_DUP		G2_SWREG(394)
#define VC8000D_PP_DUP_NONE		0x01010101
#define VC8000D_PP_PAIR(hor, ver)	(((hor) << 16) | (ver))

#endif /* HANTRO_VC8000D_REGS_H_ */
