// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic T-series hash engine (SHA-1, SHA-224/256, SHA-384/512)
 *
 * The algorithms are synchronous so that AF_ALG, which refuses asynchronous
 * and driver-only implementations, can reach them.
 *
 * The engine DMAs whole blocks from memory and keeps the running state
 * between DMA runs. The state can be read back but not loaded, so the
 * kernel's library context is kept authoritative: after every run the engine
 * state is copied into it, and a request only continues on the engine when
 * the engine still holds exactly that state. Anything else is hashed by the
 * library code, so interleaved requests, export/import and hardware errors
 * stay correct.
 */

#include <crypto/internal/hash.h>
#include <crypto/scatterwalk.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/unaligned.h>

#include "ingenic-crypto.h"

#define HASH_HSCR		0x00
#define HASH_HSSR		0x04
#define HASH_HSINTM		0x08
#define HASH_HSSA		0x0c
#define HASH_HSTC		0x10
#define HASH_HSDO		0x18
#define HASH_HSCG		0x1c

#define HSCR_EN			BIT(0)
#define HSCR_MODE		GENMASK(3, 1)
#define HSCR_INIT		BIT(4)
#define HSCR_DMA_EN		BIT(5)
#define HSCR_DMA_START		BIT(6)
#define HSCR_SHA		BIT(7)
#define HSCR_PS_DEF		GENMASK(29, 28)

#define HSCG_EN			BIT(0)

#define HSSR_ORD		BIT(0)
#define HSSR_MRD		BIT(1)

#define HASH_MODE_SHA1		1
#define HASH_MODE_SHA224	2
#define HASH_MODE_SHA256	3
#define HASH_MODE_SHA384	4
#define HASH_MODE_SHA512	5

#define HASH_BOUNCE_SIZE	SZ_16K
#define HASH_DIRECT_MAX		SZ_64K
#define HASH_POLL_MAX		SZ_1K
#define HASH_TIMEOUT_MS		1000
#define HASH_POLL_US		20000

enum ing_family {
	FAM_SHA1,
	FAM_SHA256,
	FAM_SHA512,
};

union ing_ctx {
	struct sha1_ctx sha1;
	struct sha224_ctx sha224;
	struct sha256_ctx sha256;
	struct sha384_ctx sha384;
	struct sha512_ctx sha512;
};

struct ing_hash_def {
	struct shash_alg alg;
	enum ing_family family;
	u8 mode;
	u8 state_words;		/* 32-bit words read back from HSDO */
	u8 block_size;
	u8 digest_size;
};

struct ing_hash_dev {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct completion done;
	u8 *bounce;
	dma_addr_t bounce_dma;
	u32 hw_state[16];
	int hw_mode;		/* mode the state belongs to, -1 if unknown */
};

struct ing_hash_data {
	unsigned int nalgs;	/* algorithms the engine does reliably */
};

/*
 * The T31 engine hangs on SHA-256 and the smaller functions once a SHA-384 or
 * SHA-512 run has gone through it, until the SoC is power cycled, so there
 * only the first three are registered. MD5 is left out everywhere: the engine
 * runs it at 75 MB/s, slower than the library code (110 MB/s on a T31,
 * 147 MB/s on a T41).
 */
static const struct ing_hash_data ing_hash_sha256_max = { .nalgs = 3 };
static const struct ing_hash_data ing_hash_sha512_max = { .nalgs = 5 };

static struct ing_hash_dev *ing_dev;
static unsigned int ing_nalgs;

static unsigned int prio = 400;
module_param(prio, uint, 0444);
MODULE_PARM_DESC(prio, "crypto API priority of the engine algorithms (the library code is 300)");

static inline const struct ing_hash_def *ing_def(struct shash_desc *desc)
{
	return container_of(crypto_shash_alg(desc->tfm), struct ing_hash_def,
			    alg);
}

/* Accessors for the library context, which differ per family */
static u64 *ing_bytecount(const struct ing_hash_def *d, union ing_ctx *c)
{
	switch (d->family) {
	case FAM_SHA1:
		return &c->sha1.bytecount;
	case FAM_SHA256:
		return &c->sha256.ctx.bytecount;
	default:
		return &c->sha512.ctx.bytecount_lo;
	}
}

static u8 *ing_buf(const struct ing_hash_def *d, union ing_ctx *c)
{
	switch (d->family) {
	case FAM_SHA1:
		return c->sha1.buf;
	case FAM_SHA256:
		return c->sha256.ctx.buf;
	default:
		return c->sha512.ctx.buf;
	}
}

static void ing_get_state(const struct ing_hash_def *d, union ing_ctx *c,
			  u32 *w)
{
	int i;

	switch (d->family) {
	case FAM_SHA1:
		memcpy(w, c->sha1.state.h, sizeof(c->sha1.state.h));
		break;
	case FAM_SHA256:
		memcpy(w, c->sha256.ctx.state.h, sizeof(c->sha256.ctx.state.h));
		break;
	default:
		for (i = 0; i < 8; i++) {
			w[2 * i] = upper_32_bits(c->sha512.ctx.state.h[i]);
			w[2 * i + 1] = lower_32_bits(c->sha512.ctx.state.h[i]);
		}
	}
}

static void ing_set_state(const struct ing_hash_def *d, union ing_ctx *c,
			  const u32 *w)
{
	int i;

	switch (d->family) {
	case FAM_SHA1:
		memcpy(c->sha1.state.h, w, sizeof(c->sha1.state.h));
		break;
	case FAM_SHA256:
		memcpy(c->sha256.ctx.state.h, w, sizeof(c->sha256.ctx.state.h));
		break;
	default:
		for (i = 0; i < 8; i++)
			c->sha512.ctx.state.h[i] = (u64)w[2 * i] << 32 | w[2 * i + 1];
	}
}

static void ing_sw_init(const struct ing_hash_def *d, union ing_ctx *c)
{
	switch (d->mode) {
	case HASH_MODE_SHA1:
		sha1_init(&c->sha1);
		break;
	case HASH_MODE_SHA224:
		sha224_init(&c->sha224);
		break;
	case HASH_MODE_SHA256:
		sha256_init(&c->sha256);
		break;
	case HASH_MODE_SHA384:
		sha384_init(&c->sha384);
		break;
	default:
		sha512_init(&c->sha512);
	}
}

static void ing_sw_update(const struct ing_hash_def *d, union ing_ctx *c,
			  const u8 *data, size_t len)
{
	switch (d->family) {
	case FAM_SHA1:
		sha1_update(&c->sha1, data, len);
		break;
	case FAM_SHA256:
		__sha256_update(&c->sha256.ctx, data, len);
		break;
	default:
		__sha512_update(&c->sha512.ctx, data, len);
	}
}

static void ing_sw_final(const struct ing_hash_def *d, union ing_ctx *c, u8 *out)
{
	switch (d->mode) {
	case HASH_MODE_SHA1:
		sha1_final(&c->sha1, out);
		break;
	case HASH_MODE_SHA224:
		sha224_final(&c->sha224, out);
		break;
	case HASH_MODE_SHA256:
		sha256_final(&c->sha256, out);
		break;
	case HASH_MODE_SHA384:
		sha384_final(&c->sha384, out);
		break;
	default:
		sha512_final(&c->sha512, out);
	}
}

/* Digest bytes from a finished (padded) state */
static void ing_state_to_digest(const struct ing_hash_def *d, const u32 *w,
				u8 *out)
{
	u8 tmp[SHA512_DIGEST_SIZE];
	int i;

	for (i = 0; i < d->state_words; i++)
		put_unaligned_be32(w[i], tmp + 4 * i);
	memcpy(out, tmp, d->digest_size);
}

static irqreturn_t ing_hash_irq(int irq, void *data)
{
	struct ing_hash_dev *hd = data;
	u32 st = readl(hd->base + HASH_HSSR);

	if (!(st & (HSSR_MRD | HSSR_ORD)))
		return IRQ_NONE;

	writel(st & (HSSR_MRD | HSSR_ORD), hd->base + HASH_HSSR);
	if (st & HSSR_MRD)
		complete(&hd->done);

	return IRQ_HANDLED;
}

static void ing_hash_hw_reset(struct ing_hash_dev *hd)
{
	writel(HSCR_PS_DEF, hd->base + HASH_HSCR);
	writel(0, hd->base + HASH_HSINTM);
	writel(0, hd->base + HASH_HSTC);
	writel(0, hd->base + HASH_HSSA);
	writel(HSSR_MRD | HSSR_ORD, hd->base + HASH_HSSR);
	hd->hw_mode = -1;
}

/*
 * Run @len bytes (whole blocks, at @src: the bounce buffer or a mapped
 * request buffer) through the engine. @init starts a new hash, otherwise the
 * engine continues from the state it holds. On success the new state is in
 * hd->hw_state.
 */
static int ing_hash_hw_run(struct ing_hash_dev *hd,
			   const struct ing_hash_def *d, dma_addr_t src,
			   size_t len, bool init)
{
	u32 hscr = HSCR_PS_DEF | HSCR_EN | FIELD_PREP(HSCR_MODE, d->mode);
	bool poll = len <= HASH_POLL_MAX;
	u32 st;
	int i, ret;

	hscr |= HSCR_SHA;

	if (src == hd->bounce_dma)
		dma_sync_single_for_device(hd->dev, src, len, DMA_TO_DEVICE);

	if (init)
		ing_hash_hw_reset(hd);
	writel(HSSR_MRD | HSSR_ORD, hd->base + HASH_HSSR);
	writel(hscr | (init ? HSCR_INIT : 0), hd->base + HASH_HSCR);
	writel(poll ? 0 : HSSR_MRD, hd->base + HASH_HSINTM);
	reinit_completion(&hd->done);
	writel(hscr | HSCR_DMA_EN, hd->base + HASH_HSCR);
	writel(len / 64, hd->base + HASH_HSTC);
	writel(src, hd->base + HASH_HSSA);
	writel(hscr | HSCR_DMA_EN | HSCR_DMA_START, hd->base + HASH_HSCR);

	if (poll) {
		ret = readl_poll_timeout_atomic(hd->base + HASH_HSSR, st,
						st & HSSR_MRD, 0, HASH_POLL_US);
	} else {
		if (!wait_for_completion_timeout(&hd->done,
						 msecs_to_jiffies(HASH_TIMEOUT_MS)))
			ret = -ETIMEDOUT;
		else
			ret = 0;
	}
	writel(HSSR_MRD | HSSR_ORD, hd->base + HASH_HSSR);
	if (ret) {
		dev_warn(hd->dev, "hash run timed out\n");
		ing_hash_hw_reset(hd);
		return ret;
	}

	for (i = 0; i < d->state_words; i++)
		hd->hw_state[i] = readl(hd->base + HASH_HSDO);
	hd->hw_mode = d->mode;

	return 0;
}

/*
 * Try the engine for the @len whole-block bytes in the bounce buffer, which
 * continue the context. The engine can start from scratch or continue from
 * the state it holds; anything else is left to the library.
 */
static bool ing_hash_hw_blocks(struct ing_hash_dev *hd,
			       const struct ing_hash_def *d, union ing_ctx *c,
			       dma_addr_t src, size_t len)
{
	u64 *count = ing_bytecount(d, c);
	u32 w[16];
	bool init, cont;

	ing_get_state(d, c, w);
	init = *count == 0;
	cont = hd->hw_mode == d->mode &&
	       !memcmp(w, hd->hw_state, d->state_words * sizeof(u32));

	if (!(init || cont) || ing_hash_hw_run(hd, d, src, len, init))
		return false;

	ing_set_state(d, c, hd->hw_state);
	*count += len;

	return true;
}

static void ing_hash_blocks(struct ing_hash_dev *hd,
			    const struct ing_hash_def *d, union ing_ctx *c,
			    size_t len)
{
	if (!ing_hash_hw_blocks(hd, d, c, hd->bounce_dma, len))
		ing_sw_update(d, c, hd->bounce, len);
}

/*
 * Request data the engine can read in place: linear and cache line aligned.
 * Mapping a buffer that shares a cache line with other data writes back and
 * invalidates that line, which loses a concurrent update of its neighbour and
 * stopped a T31 at boot in about 40% of the runs of the self-tests.
 */
static bool ing_hash_direct_ok(const u8 *data)
{
	return IS_ALIGNED((unsigned long)data, ARCH_DMA_MINALIGN) && virt_addr_valid(data) &&
	       !is_vmalloc_addr(data);
}

/* Hash @len whole blocks at @data, mapped for the engine, or in software */
static void ing_hash_direct(struct ing_hash_dev *hd, const struct ing_hash_def *d,
			    union ing_ctx *c, const u8 *data, size_t len)
{
	dma_addr_t dma = dma_map_single(hd->dev, (void *)data, len, DMA_TO_DEVICE);

	if (dma_mapping_error(hd->dev, dma) ||
	    !ing_hash_hw_blocks(hd, d, c, dma, len))
		ing_sw_update(d, c, data, len);
	if (!dma_mapping_error(hd->dev, dma))
		dma_unmap_single(hd->dev, dma, len, DMA_TO_DEVICE);
}

/* Pad the tail held in the context into the bounce buffer, return its length */
static size_t ing_hash_pad(struct ing_hash_dev *hd, const struct ing_hash_def *d,
			   union ing_ctx *c)
{
	u64 bits = *ing_bytecount(d, c) << 3;
	unsigned int bs = d->block_size, lenlen = bs == 128 ? 16 : 8;
	size_t head = *ing_bytecount(d, c) & (bs - 1), total;
	u8 *p = hd->bounce;

	total = head + lenlen < bs ? bs : 2 * bs;
	memcpy(p, ing_buf(d, c), head);
	p[head] = 0x80;
	memset(p + head + 1, 0, total - head - 1);
	put_unaligned_be64(bits, p + total - 8);
	/* the 128-bit SHA-512 length keeps its upper half zero */

	return total;
}

static void ing_hash_final(struct ing_hash_dev *hd, const struct ing_hash_def *d,
			   union ing_ctx *c, u8 *out)
{
	u64 *count = ing_bytecount(d, c);
	size_t head = *count & (d->block_size - 1), total = ing_hash_pad(hd, d, c);

	/* The padded tail is hashed from the aligned count, like the blocks */
	*count -= head;
	if (ing_hash_hw_blocks(hd, d, c, hd->bounce_dma, total)) {
		ing_state_to_digest(d, hd->hw_state, out);
		return;
	}
	*count += head;
	ing_sw_final(d, c, out);
}

/*
 * Take the engine; a caller that cannot sleep, or finds it busy, gets false
 * and hashes in software.
 */
static bool ing_hash_get(struct ing_hash_dev *hd)
{
	if (!hd)
		return false;
	if (in_task() && !irqs_disabled()) {
		mutex_lock(&ingenic_crypto_lock);
		return true;
	}

	return mutex_trylock(&ingenic_crypto_lock);
}

/* Run data through the context, then finish when @out is given */
static void ing_hash_process(const struct ing_hash_def *d, union ing_ctx *c,
			     const u8 *data, size_t remain, u8 *out)
{
	struct ing_hash_dev *hd = ing_dev;
	unsigned int bs = d->block_size;
	u64 *count = ing_bytecount(d, c);
	u8 *buf = ing_buf(d, c);

	if (!ing_hash_get(hd)) {
		ing_sw_update(d, c, data, remain);
		if (out)
			ing_sw_final(d, c, out);
		return;
	}

	while (remain) {
		size_t head = *count & (bs - 1);
		size_t n;

		/* Whole blocks that start a block: DMA straight from the request */
		if (!head && remain >= bs && ing_hash_direct_ok(data)) {
			n = min(remain - remain % bs, (size_t)HASH_DIRECT_MAX);
			ing_hash_direct(hd, d, c, data, n);
			data += n;
			remain -= n;
			continue;
		}

		n = min(remain, HASH_BOUNCE_SIZE - head);
		size_t total = head + n, blocks = total - total % bs;

		memcpy(hd->bounce, buf, head);
		memcpy(hd->bounce + head, data, n);
		data += n;
		remain -= n;

		if (!blocks) {
			memcpy(buf + head, hd->bounce + head, n);
			*count += n;
			continue;
		}

		/* The blocks start with the buffered bytes, already counted */
		*count -= head;
		ing_hash_blocks(hd, d, c, blocks);
		memcpy(buf, hd->bounce + blocks, total - blocks);
		*count += total - blocks;
	}

	if (out)
		ing_hash_final(hd, d, c, out);
	mutex_unlock(&ingenic_crypto_lock);
}

static int ing_hash_init(struct shash_desc *desc)
{
	ing_sw_init(ing_def(desc), shash_desc_ctx(desc));

	return 0;
}

static int ing_hash_update(struct shash_desc *desc, const u8 *data,
			   unsigned int len)
{
	const struct ing_hash_def *d = ing_def(desc);
	union ing_ctx *c = shash_desc_ctx(desc);
	u64 *count = ing_bytecount(d, c);
	size_t head = *count & (d->block_size - 1);

	/* Not completing a block: nothing for the engine to do */
	if (head + len < d->block_size) {
		memcpy(ing_buf(d, c) + head, data, len);
		*count += len;
		return 0;
	}

	ing_hash_process(d, c, data, len, NULL);

	return 0;
}

static int ing_hash_finup(struct shash_desc *desc, const u8 *data,
			  unsigned int len, u8 *out)
{
	ing_hash_process(ing_def(desc), shash_desc_ctx(desc), data, len, out);

	return 0;
}

static int ing_hash_final_op(struct shash_desc *desc, u8 *out)
{
	return ing_hash_finup(desc, NULL, 0, out);
}

static int ing_hash_digest(struct shash_desc *desc, const u8 *data,
			   unsigned int len, u8 *out)
{
	ing_hash_init(desc);

	return ing_hash_finup(desc, data, len, out);
}

static int ing_hash_export(struct shash_desc *desc, void *out)
{
	memcpy(out, shash_desc_ctx(desc), sizeof(union ing_ctx));

	return 0;
}

static int ing_hash_import(struct shash_desc *desc, const void *in)
{
	memcpy(shash_desc_ctx(desc), in, sizeof(union ing_ctx));

	return 0;
}

#define ING_HASH(_name, _fam, _mode, _words, _bs, _ds)				\
{										\
	.alg = {								\
		.init = ing_hash_init,						\
		.update = ing_hash_update,					\
		.final = ing_hash_final_op,					\
		.finup = ing_hash_finup,					\
		.digest = ing_hash_digest,					\
		.export = ing_hash_export,					\
		.import = ing_hash_import,					\
		.descsize = sizeof(union ing_ctx),				\
		.statesize = sizeof(union ing_ctx),				\
		.digestsize = _ds,						\
		.base = {							\
			.cra_name = _name,					\
			.cra_driver_name = "ingenic-" _name,			\
			.cra_priority = 400,					\
			.cra_blocksize = _bs,					\
			.cra_module = THIS_MODULE,				\
		},								\
	},									\
	.family = _fam,								\
	.mode = _mode,								\
	.state_words = _words,							\
	.block_size = _bs,							\
	.digest_size = _ds,							\
}

static struct ing_hash_def ing_hash_algs[] = {
	ING_HASH("sha1", FAM_SHA1, HASH_MODE_SHA1, 5, SHA1_BLOCK_SIZE, SHA1_DIGEST_SIZE),
	ING_HASH("sha224", FAM_SHA256, HASH_MODE_SHA224, 8, SHA224_BLOCK_SIZE, SHA224_DIGEST_SIZE),
	ING_HASH("sha256", FAM_SHA256, HASH_MODE_SHA256, 8, SHA256_BLOCK_SIZE, SHA256_DIGEST_SIZE),
	ING_HASH("sha384", FAM_SHA512, HASH_MODE_SHA384, 16, SHA384_BLOCK_SIZE, SHA384_DIGEST_SIZE),
	ING_HASH("sha512", FAM_SHA512, HASH_MODE_SHA512, 16, SHA512_BLOCK_SIZE, SHA512_DIGEST_SIZE),
};

static void ing_hash_unregister(int n)
{
	while (n--)
		crypto_unregister_shash(&ing_hash_algs[n].alg);
}

static int ing_hash_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ing_hash_dev *hd;
	int i, irq, ret;

	/* nothing else may touch an engine while one of them runs a DMA */
	guard(mutex)(&ingenic_crypto_lock);

	hd = devm_kzalloc(dev, sizeof(*hd), GFP_KERNEL);
	if (!hd)
		return -ENOMEM;

	hd->dev = dev;
	init_completion(&hd->done);
	hd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(hd->base))
		return PTR_ERR(hd->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	hd->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(hd->clk))
		return dev_err_probe(dev, PTR_ERR(hd->clk), "no hash clock\n");

	hd->bounce = devm_kmalloc(dev, HASH_BOUNCE_SIZE, GFP_KERNEL | GFP_DMA);
	if (!hd->bounce)
		return -ENOMEM;

	hd->bounce_dma = dma_map_single(dev, hd->bounce, HASH_BOUNCE_SIZE,
					DMA_TO_DEVICE);
	if (dma_mapping_error(dev, hd->bounce_dma))
		return -ENOMEM;

	ret = devm_request_irq(dev, irq, ing_hash_irq, 0, dev_name(dev), hd);
	if (ret)
		goto err_unmap;

	writel(HSCG_EN, hd->base + HASH_HSCG);
	ing_hash_hw_reset(hd);

	ing_dev = hd;
	platform_set_drvdata(pdev, hd);

	ing_nalgs = ((const struct ing_hash_data *)of_device_get_match_data(dev))->nalgs;
	for (i = 0; i < ing_nalgs; i++) {
		ing_hash_algs[i].alg.base.cra_priority = prio;
		ret = crypto_register_shash(&ing_hash_algs[i].alg);
		if (ret) {
			dev_err(dev, "failed to register %s: %d\n",
				ing_hash_algs[i].alg.base.cra_name, ret);
			ing_hash_unregister(i);
			ing_dev = NULL;
			goto err_unmap;
		}
	}

	return 0;

err_unmap:
	dma_unmap_single(dev, hd->bounce_dma, HASH_BOUNCE_SIZE, DMA_TO_DEVICE);
	return ret;
}

static void ing_hash_remove(struct platform_device *pdev)
{
	struct ing_hash_dev *hd = platform_get_drvdata(pdev);

	ing_hash_unregister(ing_nalgs);
	dma_unmap_single(hd->dev, hd->bounce_dma, HASH_BOUNCE_SIZE, DMA_TO_DEVICE);
	ing_dev = NULL;
}

static const struct of_device_id ing_hash_of_match[] = {
	{ .compatible = "ingenic,t41-hash", .data = &ing_hash_sha512_max },
	{ .compatible = "ingenic,t31-hash", .data = &ing_hash_sha256_max },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ing_hash_of_match);

static struct platform_driver ing_hash_driver = {
	.probe = ing_hash_probe,
	.remove = ing_hash_remove,
	.driver = {
		.name = "ingenic-hash",
		.of_match_table = ing_hash_of_match,
	},
};
module_platform_driver(ing_hash_driver);

MODULE_DESCRIPTION("Ingenic T-series hash engine driver");
MODULE_LICENSE("GPL");
