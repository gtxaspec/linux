/* SPDX-License-Identifier: GPL-2.0-only */
/* Ingenic A1 JPEG encoder */

#ifndef A1_JPEG_H
#define A1_JPEG_H

#include <linux/completion.h>
#include <linux/sizes.h>
#include <linux/types.h>

#include <media/v4l2-device.h>
#include <media/v4l2-jpeg.h>

struct clk;
struct regmap;

#define A1_JPEG_MCU		16
#define A1_JPEG_MIN_SIZE	16
#define A1_JPEG_MAX_SIZE	8192

/*
 * The engine has no limit on what it writes, so the most it can write has to
 * fit. An MCU is six blocks of at most 64 symbols, a symbol is at most 16 bits
 * of code and 11 of value, and each byte of that can be 0xff and get a 0x00
 * stuffed behind it: 6 * 64 * 27 / 8 * 2 = 2592.
 */
#define A1_JPEG_MCU_MAX		2600
/* the engine writes whole bursts, and starts a scan on a burst boundary */
#define A1_JPEG_ALIGN		128
/* a picture is encoded in stripes of MCU rows whose worst case fits this */
#define A1_JPEG_STRIPE_BYTES	SZ_2M

#define A1_JPEG_HUFF_WORDS	384
#define A1_JPEG_QMEM_WORDS	128
/* room for the headers, up to the scan */
#define A1_JPEG_HEADER_MAX	768

struct a1_jpeg {
	struct device *dev;
	void __iomem *regs;
	struct clk *clk;
	struct regmap *srbc;
	int irq;

	struct completion done;
	u32 status;		/* of the job that ended, set by the irq */
	bool broken;		/* the engine did not stop */

	u32 huff[A1_JPEG_HUFF_WORDS];

	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex lock;	/* ioctls and the queues */
	struct work_struct work;
};

/* one picture, as the engine and the headers see it */
struct a1_jpeg_job {
	dma_addr_t y, c;
	u32 y_stride, c_stride;
	u32 width, height;
	bool nv21;
	u8 qtab[2][V4L2_JPEG_PIXELS_IN_BLOCK];	/* zigzag order */
	u32 qmem[A1_JPEG_QMEM_WORDS];
	/* MCU rows a stripe, and 0 if the picture is one scan without restarts */
	u32 stripe_rows;
	u32 restart;
};

void a1_jpeg_hw_init_tables(struct a1_jpeg *jpeg);
int a1_jpeg_hw_init(struct a1_jpeg *jpeg);
void a1_jpeg_hw_set_quality(struct a1_jpeg_job *job, unsigned int quality);
size_t a1_jpeg_write_header(const struct a1_jpeg_job *job, u8 *buf);
u32 a1_jpeg_stripe_rows(u32 width, u32 height);
size_t a1_jpeg_stripe_max(u32 width, u32 rows);
int a1_jpeg_hw_encode(struct a1_jpeg *jpeg, const struct a1_jpeg_job *job,
		      u32 row, u32 rows, dma_addr_t out);
irqreturn_t a1_jpeg_irq(int irq, void *priv);

#endif
