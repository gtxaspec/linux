// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic A1 JPEG encoder: tables, headers and jobs
 *
 * A job is programmed into the registers, there are no descriptors in memory.
 */

#include <linux/align.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/soc/ingenic/a1-vpu.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "a1-jpeg.h"

/* scheduler */
#define SCH_GLBC		0x00000
#define  SCH_GLBC_RESERR_IE	BIT(29)
#define  SCH_GLBC_ACFGERR_IE	BIT(20)
#define  SCH_GLBC_BSERR_IE	BIT(17)
#define  SCH_GLBC_ENDF_IE	BIT(16)
#define  SCH_GLBC_HIGH_AXI	BIT(9)
#define SCH_STAT		0x00034
#define  SCH_STAT_ORESERR	BIT(10)
#define  SCH_STAT_BSERR		BIT(7)
#define  SCH_STAT_JPGEND	BIT(4)
#define  SCH_STAT_ACFGERR	BIT(2)
#define  SCH_STAT_ENDF		BIT(0)
#define  SCH_STAT_ERRORS	(SCH_STAT_ORESERR | SCH_STAT_BSERR | SCH_STAT_ACFGERR)

/* front end: fetches the source */
#define EFE_CTRL		0x40000
#define  EFE_CTRL_RUN		BIT(0)
#define  EFE_CTRL_JPEG		BIT(1)
#define  EFE_CTRL_NV12		(2 << 2)
#define  EFE_CTRL_NV21		(3 << 2)
#define  EFE_CTRL_EXT		BIT(14)
#define EFE_GEOM		0x40004		/* MCUs - 1, high and wide */
#define EFE_Y_ADDR		0x40010
#define EFE_C_ADDR		0x40014
#define EFE_RAW_SRAM		0x40030
#define EFE_ROI			0x40034
#define EFE_STRIDE		0x40038

/* JPEG core */
#define JPGC_TRIG		0xe0000
#define  JPGC_TRIG_ALL		0x7
#define JPGC_GLBI		0xe0004
#define  JPGC_GLBI_CLOCK	BIT(0)
#define  JPGC_GLBI_ENCODE	(0x000a0000 | (2 << 4) | BIT(8))
#define JPGC_STAT		0xe0008
#define  JPGC_STAT_LEN		GENMASK(23, 0)
#define JPGC_BSA		0xe000c		/* where the scan goes */
#define JPGC_SRAM		0xe0010
#define JPGC_NMCU		0xe0028		/* MCUs - 1 */
#define JPGC_NRSM		0xe002c
#define JPGC_COMP0		0xe0030		/* tables of the components */
#define JPGC_COMP1		0xe0034
#define JPGC_COMP2		0xe0038
#define JPGC_QMEM		0xe1400
#define JPGC_HUFF		0xe1800

#define TCSM_FLUSH		0xc0000

/* internal SRAM, at its offset from the engine's bus address */
#define A1_HELIX_SRAM		0x132f0000

/* CPM software reset and bus control: stop, wait, reset */
#define SRBC_HELIX_ACK		BIT(20)
#define SRBC_HELIX_STP		BIT(21)
#define SRBC_HELIX_SR		BIT(22)

#define A1_JPEG_TIMEOUT_MS	500

/*
 * The Huffman memory: entry is (code length - 1) << 8 | the low 8 bits of the
 * code, codes longer than that start with ones. AC symbols are indexed by
 * run and size, EOB and ZRL follow them, chroma follows luma, then DC.
 */
#define HUFF_AC_STRIDE		176
#define HUFF_EOB		160
#define HUFF_ZRL		161
#define HUFF_PAD		168
#define HUFF_DC			352

static void a1_jpeg_huff_table(u32 *mem, const u8 *bits_vals, unsigned int chroma,
			       bool dc)
{
	const u8 *val = bits_vals + 16;
	unsigned int len, i, idx;
	u32 code = 0;

	for (len = 1; len <= 16; len++, code <<= 1) {
		for (i = 0; i < bits_vals[len - 1]; i++, code++) {
			u8 sym = *val++;

			if (dc)
				idx = HUFF_DC + 16 * chroma + sym;
			else if (sym == 0x00)
				idx = HUFF_AC_STRIDE * chroma + HUFF_EOB;
			else if (sym == 0xf0)
				idx = HUFF_AC_STRIDE * chroma + HUFF_ZRL;
			else
				idx = HUFF_AC_STRIDE * chroma +
				      (sym >> 4) * 10 + (sym & 0xf) - 1;
			mem[idx] = (len - 1) << 8 | (code & 0xff);
		}
	}
}

void a1_jpeg_hw_init_tables(struct a1_jpeg *jpeg)
{
	unsigned int c, i;

	/*
	 * The entries no symbol has must not be zero: with zeroes there the
	 * engine stops in the middle of a scan and never ends the job.
	 */
	memset32(jpeg->huff, 0xfff, A1_JPEG_HUFF_WORDS);
	for (c = 0; c < 2; c++)
		for (i = 0; i < 8; i++)
			jpeg->huff[HUFF_AC_STRIDE * c + HUFF_PAD + i] = 0xfd0 + i;

	a1_jpeg_huff_table(jpeg->huff, v4l2_jpeg_ref_table_luma_dc_ht, 0, true);
	a1_jpeg_huff_table(jpeg->huff, v4l2_jpeg_ref_table_chroma_dc_ht, 1, true);
	a1_jpeg_huff_table(jpeg->huff, v4l2_jpeg_ref_table_luma_ac_ht, 0, false);
	a1_jpeg_huff_table(jpeg->huff, v4l2_jpeg_ref_table_chroma_ac_ht, 1, false);
}

/*
 * The quantizer multiplies: a word is k << 11 | m, for a factor of
 * m / 2^(11 + k). The largest k that leaves m in its 11 bits is the most exact.
 */
static u32 a1_jpeg_qword(unsigned int q)
{
	unsigned int k = 0;

	if (q <= 1)
		return 1;
	while (k < 7 && DIV_ROUND_CLOSEST(1U << (12 + k), q) < 2048)
		k++;

	return k << 11 | (DIV_ROUND_CLOSEST(1U << (11 + k), q) & 0x7ff);
}

void a1_jpeg_hw_set_quality(struct a1_jpeg_job *job, unsigned int quality)
{
	static const u8 * const ref[] = {
		v4l2_jpeg_ref_table_luma_qt, v4l2_jpeg_ref_table_chroma_qt,
	};
	/* the scaling of libjpeg, so that a quality means what it means there */
	unsigned int scale = quality < 50 ? 5000 / quality : 200 - 2 * quality;
	unsigned int t, i;

	for (t = 0; t < 2; t++) {
		for (i = 0; i < V4L2_JPEG_PIXELS_IN_BLOCK; i++) {
			unsigned int v = ref[t][v4l2_jpeg_zigzag_scan_index[i]];

			v = clamp((v * scale + 50) / 100, 1U, 255U);
			job->qtab[t][i] = v;
			job->qmem[t * V4L2_JPEG_PIXELS_IN_BLOCK + i] = a1_jpeg_qword(v);
		}
	}
}

static u8 *a1_jpeg_marker(u8 *p, u8 marker, u16 len)
{
	*p++ = 0xff;
	*p++ = marker;
	put_unaligned_be16(len, p);

	return p + 2;
}

static u8 *a1_jpeg_dht(u8 *p, u8 id, const u8 *bits_vals, size_t len)
{
	*p++ = id;
	memcpy(p, bits_vals, len);

	return p + len;
}

/* Returns the length, a multiple of A1_JPEG_ALIGN: the scan starts there */
size_t a1_jpeg_write_header(const struct a1_jpeg_job *job, u8 *buf)
{
	static const u8 jfif[] = { 'J', 'F', 'I', 'F', 0, 1, 2, 0, 0, 1, 0, 1, 0, 0 };
	static const u8 frame[] = {
		3, 1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1,
	};
	static const u8 scan[] = { 3, 1, 0x00, 2, 0x11, 3, 0x11, 0, 63, 0 };
	u8 *p = buf;
	size_t len, pad;
	unsigned int t;

	*p++ = 0xff;
	*p++ = 0xd8;

	p = a1_jpeg_marker(p, 0xe0, 2 + sizeof(jfif));
	memcpy(p, jfif, sizeof(jfif));
	p += sizeof(jfif);

	p = a1_jpeg_marker(p, 0xdb, 2 + 2 * 65);
	for (t = 0; t < 2; t++) {
		*p++ = t;
		memcpy(p, job->qtab[t], V4L2_JPEG_PIXELS_IN_BLOCK);
		p += V4L2_JPEG_PIXELS_IN_BLOCK;
	}

	p = a1_jpeg_marker(p, 0xc0, 2 + 5 + sizeof(frame));
	*p++ = 8;
	put_unaligned_be16(job->height, p);
	put_unaligned_be16(job->width, p + 2);
	p += 4;
	memcpy(p, frame, sizeof(frame));
	p += sizeof(frame);

	p = a1_jpeg_marker(p, 0xc4, 2 + 2 * (1 + V4L2_JPEG_REF_HT_DC_LEN) +
				    2 * (1 + V4L2_JPEG_REF_HT_AC_LEN));
	p = a1_jpeg_dht(p, 0x00, v4l2_jpeg_ref_table_luma_dc_ht,
			V4L2_JPEG_REF_HT_DC_LEN);
	p = a1_jpeg_dht(p, 0x10, v4l2_jpeg_ref_table_luma_ac_ht,
			V4L2_JPEG_REF_HT_AC_LEN);
	p = a1_jpeg_dht(p, 0x01, v4l2_jpeg_ref_table_chroma_dc_ht,
			V4L2_JPEG_REF_HT_DC_LEN);
	p = a1_jpeg_dht(p, 0x11, v4l2_jpeg_ref_table_chroma_ac_ht,
			V4L2_JPEG_REF_HT_AC_LEN);

	if (job->restart) {
		p = a1_jpeg_marker(p, 0xdd, 4);
		put_unaligned_be16(job->restart, p);
		p += 2;
	}

	/* fill bytes in front of the SOS marker bring the scan to its boundary */
	len = p - buf + 4 + sizeof(scan);
	pad = ALIGN(len, A1_JPEG_ALIGN) - len;
	memset(p, 0xff, pad);
	p += pad;

	p = a1_jpeg_marker(p, 0xda, 2 + sizeof(scan));
	memcpy(p, scan, sizeof(scan));
	p += sizeof(scan);

	return p - buf;
}

u32 a1_jpeg_stripe_rows(u32 width, u32 height)
{
	u32 mbw = DIV_ROUND_UP(width, A1_JPEG_MCU);
	u32 mbh = DIV_ROUND_UP(height, A1_JPEG_MCU);
	u32 rows = A1_JPEG_STRIPE_BYTES / (mbw * A1_JPEG_MCU_MAX);

	return clamp(rows, 1U, mbh);
}

size_t a1_jpeg_stripe_max(u32 width, u32 rows)
{
	return rows * DIV_ROUND_UP(width, A1_JPEG_MCU) * A1_JPEG_MCU_MAX +
	       A1_JPEG_ALIGN;
}

/* Stop the engine on the bus, then reset it. The decoder is not touched. */
static int a1_jpeg_hw_reset(struct a1_jpeg *jpeg)
{
	unsigned int val;
	int ret;

	regmap_update_bits(jpeg->srbc, 0, SRBC_HELIX_STP, SRBC_HELIX_STP);
	/* the answer takes microseconds, and this is done for every stripe */
	ret = regmap_read_poll_timeout_atomic(jpeg->srbc, 0, val,
					      val & SRBC_HELIX_ACK,
					      1, 10 * USEC_PER_MSEC);
	if (!ret) {
		regmap_update_bits(jpeg->srbc, 0, SRBC_HELIX_SR, SRBC_HELIX_SR);
		udelay(1);
		regmap_update_bits(jpeg->srbc, 0, SRBC_HELIX_SR, 0);
	}
	regmap_update_bits(jpeg->srbc, 0, SRBC_HELIX_STP, 0);

	return ret;
}

irqreturn_t a1_jpeg_irq(int irq, void *priv)
{
	struct a1_jpeg *jpeg = priv;
	irqreturn_t ret = IRQ_NONE;
	u32 status;

	/* the registers are not there with the clock off */
	if (pm_runtime_get_if_active(jpeg->dev) <= 0)
		return IRQ_NONE;

	status = readl(jpeg->regs + SCH_STAT);
	if (status & (SCH_STAT_ENDF | SCH_STAT_ERRORS)) {
		writel(SCH_GLBC_HIGH_AXI, jpeg->regs + SCH_GLBC);
		jpeg->status = status;
		complete(&jpeg->done);
		ret = IRQ_HANDLED;
	}
	pm_runtime_put_autosuspend(jpeg->dev);

	return ret;
}

static void a1_jpeg_hw_start(struct a1_jpeg *jpeg, const struct a1_jpeg_job *job,
			     u32 row, u32 rows, dma_addr_t out)
{
	u32 mbw = DIV_ROUND_UP(job->width, A1_JPEG_MCU);
	void __iomem *regs = jpeg->regs;
	unsigned int i;

	writel(SCH_GLBC_RESERR_IE | SCH_GLBC_ACFGERR_IE | SCH_GLBC_BSERR_IE |
	       SCH_GLBC_ENDF_IE | SCH_GLBC_HIGH_AXI, regs + SCH_GLBC);
	writel(0, regs + TCSM_FLUSH);

	writel(JPGC_GLBI_CLOCK, regs + JPGC_GLBI);
	for (i = 0; i < A1_JPEG_HUFF_WORDS; i++)
		writel(jpeg->huff[i], regs + JPGC_HUFF + 4 * i);
	for (i = 0; i < A1_JPEG_QMEM_WORDS; i++)
		writel(job->qmem[i], regs + JPGC_QMEM + 4 * i);

	writel(0, regs + JPGC_STAT);
	writel(out, regs + JPGC_BSA);
	writel(A1_HELIX_SRAM, regs + JPGC_SRAM);
	writel(mbw * rows - 1, regs + JPGC_NMCU);
	writel(0, regs + JPGC_NRSM);
	writel(0x30, regs + JPGC_COMP0);
	writel(0x07, regs + JPGC_COMP1);
	writel(0x07, regs + JPGC_COMP2);
	writel(JPGC_GLBI_ENCODE | JPGC_GLBI_CLOCK, regs + JPGC_GLBI);
	writel(JPGC_TRIG_ALL, regs + JPGC_TRIG);

	writel((rows - 1) << 16 | (mbw - 1), regs + EFE_GEOM);
	writel(job->y + row * A1_JPEG_MCU * job->y_stride, regs + EFE_Y_ADDR);
	writel(job->c + row * A1_JPEG_MCU / 2 * job->c_stride, regs + EFE_C_ADDR);
	writel(0, regs + EFE_ROI);
	writel(job->y_stride << 16 | job->c_stride, regs + EFE_STRIDE);
	writel(A1_HELIX_SRAM, regs + EFE_RAW_SRAM);
	/* this starts the job */
	writel(EFE_CTRL_EXT | (job->nv21 ? EFE_CTRL_NV21 : EFE_CTRL_NV12) |
	       EFE_CTRL_JPEG | EFE_CTRL_RUN, regs + EFE_CTRL);
}

/* A boot loader or another driver may have run the engine and left it so */
int a1_jpeg_hw_init(struct a1_jpeg *jpeg)
{
	int ret;

	ret = pm_runtime_resume_and_get(jpeg->dev);
	if (ret)
		return ret;

	ingenic_a1_vpu_lock();
	ret = a1_jpeg_hw_reset(jpeg);
	ingenic_a1_vpu_unlock();
	/* not left to the autosuspend: a probe can still fail */
	pm_runtime_put_sync_suspend(jpeg->dev);

	return ret;
}

/*
 * Encode @rows MCU rows from row @row on to @out, which holds at least
 * a1_jpeg_stripe_max() bytes. Returns the length of the scan.
 */
int a1_jpeg_hw_encode(struct a1_jpeg *jpeg, const struct a1_jpeg_job *job,
		      u32 row, u32 rows, dma_addr_t out)
{
	int ret;
	u32 len;

	if (jpeg->broken)
		return -EIO;

	/* every access to the engine, the reset included, is under the lock */
	ingenic_a1_vpu_lock();

	ret = a1_jpeg_hw_reset(jpeg);
	if (ret)
		goto err_reset;

	reinit_completion(&jpeg->done);
	a1_jpeg_hw_start(jpeg, job, row, rows, out);

	if (!wait_for_completion_timeout(&jpeg->done,
					 msecs_to_jiffies(A1_JPEG_TIMEOUT_MS))) {
		dev_err(jpeg->dev, "job did not end, status 0x%08x\n",
			readl(jpeg->regs + SCH_STAT));
		ret = a1_jpeg_hw_reset(jpeg);
		if (ret)
			goto err_reset;
		/* the reset has cleared the status: a late handler finds nothing */
		synchronize_irq(jpeg->irq);
		ret = -ETIMEDOUT;
		goto out_unlock;
	}

	len = readl(jpeg->regs + JPGC_STAT) & JPGC_STAT_LEN;
	if ((jpeg->status & SCH_STAT_ERRORS) || !(jpeg->status & SCH_STAT_ENDF) ||
	    !len || len > a1_jpeg_stripe_max(job->width, rows) - A1_JPEG_ALIGN) {
		dev_err(jpeg->dev, "job failed, status 0x%08x, length %u\n",
			jpeg->status, len);
		ret = a1_jpeg_hw_reset(jpeg);
		if (ret)
			goto err_reset;
		ret = -EIO;
		goto out_unlock;
	}
	/*
	 * Not only for the next job: an engine left as a job ends stops the
	 * decoder's jobs for as long as it is clocked.
	 */
	ret = a1_jpeg_hw_reset(jpeg);
	if (ret)
		goto err_reset;
	ret = len;

out_unlock:
	ingenic_a1_vpu_unlock();

	return ret;

err_reset:
	/* it may still be on the bus: nothing more is given to it */
	jpeg->broken = true;
	dev_err(jpeg->dev, "the engine does not stop\n");
	ingenic_a1_vpu_unlock();

	return -EIO;
}
