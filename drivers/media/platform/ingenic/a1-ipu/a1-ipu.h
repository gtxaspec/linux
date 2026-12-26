/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Ingenic A1 IPU: V4L2 memory-to-memory driver of the 2D engine.
 *
 * The block runs descriptors: a header of four words, then a list of
 * register writes ending with a kick. The driver builds one descriptor
 * per frame; user space never sees addresses.
 */
#ifndef A1_IPU_H
#define A1_IPU_H

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>

#define A1IPU_NAME		"a1-ipu"

/*
 * What the hardware takes, as far as it was measured. The scaler has eight
 * taps: a reduction beyond two aliases, and the kernel is cut at four pixels
 * on each side.
 */
#define A1IPU_MIN_WIDTH		16
#define A1IPU_MIN_HEIGHT	16
#define A1IPU_MAX_WIDTH		3840
#define A1IPU_MAX_HEIGHT	2160
#define A1IPU_MAX_SCALE		8	/* per axis, up and down */
#define A1IPU_STRIDE_ALIGN	4

/* registers of the front end */
#define IPU_CHAIN_GO		0x10
#define IPU_CHAIN_ADDR		0x14
#define IPU_STATUS		0x20
#define IPU_STATUS_CLR		0x24
#define IPU_STATUS_MASK		0x2c
#define IPU_RESET		0x40
#define IPU_STATUS_DONE	BIT(0)

/* registers of the 2D engine behind it, written by descriptors */
#define IIP_KICK		0x1010
#define IIP_STATUS		0x1014
#define IIP_STATUS_CLR		0x1018
#define IIP_MASK		0x101c
#define IIP_JOBRST		0x1020
#define IIP_RESET		0x1024
#define IIP_FG			0x1060	/* source plane */
#define IIP_OT			0x10a0	/* destination plane */
#define IIP_CSC			0x10d0
#define IIP_SCALER		0x1110

#define IIP_ERR_MASK		(BIT(1) | BIT(2) | BIT(3))

/* words of a plane block */
#define PLANE_SIZE		0
#define PLANE_ADDR		1
#define PLANE_ADDR_UV		2
#define PLANE_STRIDE		3
#define PLANE_INFO		4
#define PLANE_INFO2		5
#define PLANE_INFO3		6

#define PLANE_INFO_ENABLE	BIT(31)
#define PLANE_INFO_COPY		BIT(26)	/* destination: bytes are copied as they are */
#define PLANE_INFO_HMIRROR	BIT(28)	/* destination: each row written backwards */

/* pixel types of the plane blocks */
enum a1ipu_type {
	A1IPU_T_RGB888,
	A1IPU_T_RGB565,
	A1IPU_T_ARGB8888 = 4,
	A1IPU_T_NV12 = 8,
	A1IPU_T_NV21,
	A1IPU_T_NV16,
	A1IPU_T_NV61,
};

#define A1IPU_DESC_HDR_WORDS	4
#define A1IPU_DESC_MAX_WORDS	64
#define A1IPU_DESC_NEXT_NONE	0xffffffffu
#define A1IPU_DESC_SCALE	(BIT(4) | BIT(5))
#define A1IPU_CMD(reg, n)	(((n) << 16) | (reg))

/* the scaler takes 513 phases of 8 taps; a slot holds a table: y first, then x */
#define A1IPU_PHASES		513
#define A1IPU_TAPS		8
#define A1IPU_TABLE_SLOT	0x2040
#define A1IPU_NTAB		6

struct a1ipu_fmt {
	u32 fourcc;
	u8 type;
	u8 order;
	u8 depth;	/* bytes per pixel of the first plane */
	bool yuv;
	bool alpha;
};

struct a1ipu_frame {
	struct v4l2_pix_format pix;
	struct v4l2_rect crop;
	const struct a1ipu_fmt *fmt;
};

struct a1ipu_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	void __iomem *regs;
	struct clk *gate;
	int irq;

	struct mutex lock;	/* the video device and its queues */
	spinlock_t slock;	/* curr and the hardware */
	struct a1ipu_ctx *curr;
	struct delayed_work wd;
	unsigned int timeout_ms;	/* of the job that runs */
	unsigned long deadline;		/* when it is reset */
	bool failed;		/* the block reported an error before the end */
	bool gone;		/* unbound: no more access to the block */
	bool wedged;		/* the last reset did not work */

	u32 *desc;
	dma_addr_t desc_dma;
};

struct a1ipu_ctx {
	struct v4l2_fh fh;
	struct a1ipu_dev *ipu;
	struct a1ipu_frame in, out;
	struct v4l2_ctrl_handler hdl;
	bool hflip, vflip;
	u32 osequence, csequence;

	void *tab;		/* A1IPU_NTAB filter tables */
	dma_addr_t tab_dma;
	u32 key[A1IPU_NTAB][2];	/* source and destination size of each */
	int tx, ty;		/* the slots of the next job */
	int job_x, job_y;	/* and of the job that runs */
};

static inline struct a1ipu_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct a1ipu_ctx, fh);
}

const struct a1ipu_fmt *a1ipu_find_fmt(u32 fourcc, bool capture);
const struct a1ipu_fmt *a1ipu_enum_fmt(unsigned int index, bool capture);
bool a1ipu_scale_ok(const struct v4l2_rect *in, const struct v4l2_rect *out);

/* hardware: filter tables, descriptors, start and reset */
int a1ipu_prepare_tables(struct a1ipu_ctx *ctx, const struct v4l2_rect *in,
			 const struct v4l2_rect *out, int slot[2]);
int a1ipu_hw_reset(struct a1ipu_dev *ipu);
void a1ipu_hw_start(struct a1ipu_ctx *ctx, dma_addr_t src, dma_addr_t dst);
void a1ipu_csc_matrix(u32 ycbcr_enc, u32 quantization, u32 regs[6]);
u32 a1ipu_hw_irq(struct a1ipu_dev *ipu);

#define A1IPU_IRQ_SEEN		BIT(0)
#define A1IPU_IRQ_DONE		BIT(1)
#define A1IPU_IRQ_ERR		BIT(2)

#endif
