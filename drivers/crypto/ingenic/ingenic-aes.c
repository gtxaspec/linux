// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic T-series AES engine (ecb(aes) and cbc(aes))
 *
 * The engine loads the key and the IV for every DMA run, so requests are
 * independent and the algorithms are synchronous: that keeps them reachable
 * from AF_ALG, which refuses asynchronous implementations. The engine sees
 * each 32-bit word of the data byte-swapped, so the words are swapped on the
 * way in and out of the bounce buffer; key and IV words are written as the
 * big-endian words of the bytes.
 *
 * The control bits that act once (INIT_IV, KEYS, DMAS) are written once per
 * run, read-modify-write: writing them again with later register updates
 * reloads the IV and the key and breaks CBC.
 */

#include <crypto/aes.h>
#include <crypto/internal/skcipher.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/swab.h>
#include <linux/unaligned.h>

#include "ingenic-crypto.h"

#define AES_ASCR		0x00
#define AES_ASSR		0x04
#define AES_ASINTM		0x08
#define AES_ASSA		0x0c
#define AES_ASDA		0x10
#define AES_ASTC		0x14
#define AES_ASKY		0x20
#define AES_ASIV		0x24

#define ASCR_EN			BIT(0)
#define ASCR_INIT_IV		BIT(1)
#define ASCR_KEYS		BIT(2)
#define ASCR_DECRYPT		BIT(4)
#define ASCR_CBC		BIT(5)
#define ASCR_KEYL		GENMASK(7, 6)
#define ASCR_DMAE		BIT(8)
#define ASCR_DMAS		BIT(9)
#define ASCR_CLR		BIT(10)
#define ASCR_PS_DEF		GENMASK(29, 28)

#define ASSR_KEYD		BIT(0)
#define ASSR_AESD		BIT(1)
#define ASSR_DMAD		BIT(2)

#define ASINTM_OFF		0

#define AES_BOUNCE_SIZE		SZ_16K
#define AES_POLL_MAX		SZ_1K
#define AES_TIMEOUT_MS		1000
#define AES_POLL_US		20000
/* below this the key load makes the engine slower than the library code */
#define AES_MIN_HW_LEN		64

struct ing_aes_soc {
	unsigned int prio;
};

struct ing_aes_dev {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct completion done;
	u8 *src;
	u8 *dst;
	dma_addr_t src_dma;
	dma_addr_t dst_dma;
};

struct ing_aes_ctx {
	struct crypto_sync_skcipher *fallback;
	u8 key[AES_MAX_KEY_SIZE];
	unsigned int keylen;
};

static struct ing_aes_dev *ing_aes;

static irqreturn_t ing_aes_irq(int irq, void *data)
{
	struct ing_aes_dev *ad = data;
	u32 st = readl(ad->base + AES_ASSR);

	if (!(st & ASSR_DMAD))
		return IRQ_NONE;

	writel(ASSR_DMAD, ad->base + AES_ASSR);
	complete(&ad->done);

	return IRQ_HANDLED;
}

/*
 * One DMA run over @len bytes in the bounce buffer; the IV is read from @iv.
 * The action bits (INIT_IV, KEYS, DMAS) are one-shot: they must be written
 * once, read-modify-write from what the register reads back, or the engine
 * reloads the IV and the key again with every later write and CBC results are
 * wrong in bursts.
 */
static int ing_aes_run(struct ing_aes_dev *ad, struct ing_aes_ctx *ctx,
		       size_t len, bool cbc, bool decrypt, const u8 *iv)
{
	u32 ascr = ASCR_PS_DEF | ASCR_EN | ASCR_DMAE |
		   FIELD_PREP(ASCR_KEYL, (ctx->keylen - 16) / 8);
	bool poll = len <= AES_POLL_MAX;
	u32 st;
	int i, ret;

	if (cbc)
		ascr |= ASCR_CBC;
	if (decrypt)
		ascr |= ASCR_DECRYPT;

	writel(readl(ad->base + AES_ASSR), ad->base + AES_ASSR);
	writel(0, ad->base + AES_ASINTM);
	writel(ASCR_PS_DEF | ASCR_CLR | ASCR_EN, ad->base + AES_ASCR);
	writel(ascr, ad->base + AES_ASCR);
	if (cbc) {
		for (i = 0; i < 4; i++)
			writel(get_unaligned_be32(iv + 4 * i), ad->base + AES_ASIV);
		writel(readl(ad->base + AES_ASCR) | ASCR_INIT_IV, ad->base + AES_ASCR);
	}
	writel(len / AES_BLOCK_SIZE, ad->base + AES_ASTC);
	for (i = 0; i < ctx->keylen / 4; i++)
		writel(get_unaligned_be32(ctx->key + 4 * i), ad->base + AES_ASKY);
	writel(readl(ad->base + AES_ASCR) | ASCR_KEYS, ad->base + AES_ASCR);

	ret = readl_poll_timeout_atomic(ad->base + AES_ASSR, st,
					st & ASSR_KEYD, 0, 1000);
	if (ret)
		goto err;

	writel(ad->src_dma, ad->base + AES_ASSA);
	writel(ad->dst_dma, ad->base + AES_ASDA);
	reinit_completion(&ad->done);
	writel(poll ? ASINTM_OFF : ASSR_DMAD, ad->base + AES_ASINTM);
	writel(readl(ad->base + AES_ASCR) | ASCR_DMAS, ad->base + AES_ASCR);

	if (poll) {
		ret = readl_poll_timeout_atomic(ad->base + AES_ASSR, st,
						st & ASSR_DMAD, 0, AES_POLL_US);
	} else {
		if (!wait_for_completion_timeout(&ad->done,
						 msecs_to_jiffies(AES_TIMEOUT_MS)))
			ret = -ETIMEDOUT;
		else
			ret = 0;
	}
	/* write back only the bits seen set: the register toggles what is written */
	writel(readl(ad->base + AES_ASSR), ad->base + AES_ASSR);
	if (ret)
		goto err;

	return 0;
err:
	dev_warn(ad->dev, "aes run failed: %d\n", ret);
	writel(ASCR_PS_DEF | ASCR_CLR | ASCR_EN, ad->base + AES_ASCR);
	return ret;
}

static void ing_aes_swab(void *dst, const void *src, size_t len)
{
	const u32 *s = src;
	u32 *d = dst;
	size_t i;

	for (i = 0; i < len / 4; i++)
		d[i] = swab32(s[i]);
}

static int ing_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			  unsigned int keylen)
{
	struct ing_aes_ctx *ctx = crypto_skcipher_ctx(tfm);

	if (keylen != AES_KEYSIZE_128 && keylen != AES_KEYSIZE_192 &&
	    keylen != AES_KEYSIZE_256)
		return -EINVAL;

	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;

	return crypto_sync_skcipher_setkey(ctx->fallback, key, keylen);
}

static int ing_aes_fallback(struct skcipher_request *req, bool decrypt)
{
	struct ing_aes_ctx *ctx = crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
	SYNC_SKCIPHER_REQUEST_ON_STACK(subreq, ctx->fallback);
	int ret;

	skcipher_request_set_sync_tfm(subreq, ctx->fallback);
	skcipher_request_set_callback(subreq, 0, NULL, NULL);
	skcipher_request_set_crypt(subreq, req->src, req->dst, req->cryptlen,
				   req->iv);
	ret = decrypt ? crypto_skcipher_decrypt(subreq) :
			crypto_skcipher_encrypt(subreq);
	skcipher_request_zero(subreq);

	return ret;
}

static int ing_aes_crypt(struct skcipher_request *req, bool cbc, bool decrypt)
{
	struct ing_aes_ctx *ctx = crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
	struct ing_aes_dev *ad = ing_aes;
	struct skcipher_walk walk;
	int err;

	if (!ad || req->cryptlen < AES_MIN_HW_LEN)
		return ing_aes_fallback(req, decrypt);

	if (in_task() && !irqs_disabled())
		mutex_lock(&ingenic_crypto_lock);
	else if (!mutex_trylock(&ingenic_crypto_lock))
		return ing_aes_fallback(req, decrypt);

	err = skcipher_walk_virt(&walk, req, false);
	while (walk.nbytes) {
		unsigned int total = walk.nbytes, left = total - total % AES_BLOCK_SIZE, off = 0;

		while (left && !err) {
			size_t n = min_t(size_t, left, AES_BOUNCE_SIZE);
			u8 last[AES_BLOCK_SIZE];

			ing_aes_swab(ad->src, walk.src.virt.addr + off, n);
			/* the next CBC IV: the last ciphertext block, before in-place use */
			if (cbc && decrypt)
				memcpy(last, walk.src.virt.addr + off + n - AES_BLOCK_SIZE,
				       AES_BLOCK_SIZE);

			err = ing_aes_run(ad, ctx, n, cbc, decrypt, walk.iv);
			if (err)
				break;

			ing_aes_swab(walk.dst.virt.addr + off, ad->dst, n);
			if (cbc) {
				if (decrypt)
					memcpy(walk.iv, last, AES_BLOCK_SIZE);
				else
					memcpy(walk.iv, walk.dst.virt.addr + off + n -
					       AES_BLOCK_SIZE, AES_BLOCK_SIZE);
			}
			off += n;
			left -= n;
		}
		if (err) {
			skcipher_walk_done(&walk, err);
			break;
		}
		err = skcipher_walk_done(&walk, total % AES_BLOCK_SIZE);
	}
	mutex_unlock(&ingenic_crypto_lock);

	return err;
}

static int ing_aes_ecb_encrypt(struct skcipher_request *req)
{
	return ing_aes_crypt(req, false, false);
}

static int ing_aes_ecb_decrypt(struct skcipher_request *req)
{
	return ing_aes_crypt(req, false, true);
}

static int ing_aes_cbc_encrypt(struct skcipher_request *req)
{
	return ing_aes_crypt(req, true, false);
}

static int ing_aes_cbc_decrypt(struct skcipher_request *req)
{
	return ing_aes_crypt(req, true, true);
}

static int ing_aes_init_tfm(struct crypto_skcipher *tfm)
{
	struct ing_aes_ctx *ctx = crypto_skcipher_ctx(tfm);
	const char *name = crypto_tfm_alg_name(&tfm->base);

	ctx->fallback = crypto_alloc_sync_skcipher(name, 0,
						   CRYPTO_ALG_NEED_FALLBACK);

	return PTR_ERR_OR_ZERO(ctx->fallback);
}

static void ing_aes_exit_tfm(struct crypto_skcipher *tfm)
{
	crypto_free_sync_skcipher(((struct ing_aes_ctx *)crypto_skcipher_ctx(tfm))->fallback);
}

static unsigned int prio;
module_param(prio, uint, 0444);
MODULE_PARM_DESC(prio, "crypto API priority of the engine algorithms (0: per SoC default)");

static struct skcipher_alg ing_aes_algs[] = {
	{
		.base = {
			.cra_name = "ecb(aes)",
			.cra_driver_name = "ingenic-ecb-aes",
			.cra_flags = CRYPTO_ALG_NEED_FALLBACK,
			.cra_blocksize = AES_BLOCK_SIZE,
			.cra_ctxsize = sizeof(struct ing_aes_ctx),
			.cra_module = THIS_MODULE,
		},
		.min_keysize = AES_MIN_KEY_SIZE,
		.max_keysize = AES_MAX_KEY_SIZE,
		.setkey = ing_aes_setkey,
		.encrypt = ing_aes_ecb_encrypt,
		.decrypt = ing_aes_ecb_decrypt,
		.init = ing_aes_init_tfm,
		.exit = ing_aes_exit_tfm,
	}, {
		.base = {
			.cra_name = "cbc(aes)",
			.cra_driver_name = "ingenic-cbc-aes",
			.cra_flags = CRYPTO_ALG_NEED_FALLBACK,
			.cra_blocksize = AES_BLOCK_SIZE,
			.cra_ctxsize = sizeof(struct ing_aes_ctx),
			.cra_module = THIS_MODULE,
		},
		.min_keysize = AES_MIN_KEY_SIZE,
		.max_keysize = AES_MAX_KEY_SIZE,
		.ivsize = AES_BLOCK_SIZE,
		.setkey = ing_aes_setkey,
		.encrypt = ing_aes_cbc_encrypt,
		.decrypt = ing_aes_cbc_decrypt,
		.init = ing_aes_init_tfm,
		.exit = ing_aes_exit_tfm,
	},
};

static int ing_aes_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct ing_aes_soc *soc = of_device_get_match_data(dev);
	struct ing_aes_dev *ad;
	int irq, ret, i;

	/* nothing else may touch an engine while one of them runs a DMA */
	guard(mutex)(&ingenic_crypto_lock);

	ad = devm_kzalloc(dev, sizeof(*ad), GFP_KERNEL);
	if (!ad)
		return -ENOMEM;

	ad->dev = dev;
	init_completion(&ad->done);
	ad->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ad->base))
		return PTR_ERR(ad->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ad->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(ad->clk))
		return dev_err_probe(dev, PTR_ERR(ad->clk), "no aes clock\n");

	/*
	 * Coherent buffers: with cached, synced bounce buffers the first two
	 * blocks of a run came back wrong on the T31.
	 */
	dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	ad->src = dmam_alloc_coherent(dev, AES_BOUNCE_SIZE, &ad->src_dma, GFP_KERNEL);
	ad->dst = dmam_alloc_coherent(dev, AES_BOUNCE_SIZE, &ad->dst_dma, GFP_KERNEL);
	if (!ad->src || !ad->dst)
		return -ENOMEM;

	ret = devm_request_irq(dev, irq, ing_aes_irq, 0, dev_name(dev), ad);
	if (ret)
		return ret;

	writel(ASCR_PS_DEF | ASCR_CLR | ASCR_EN, ad->base + AES_ASCR);
	ing_aes = ad;
	platform_set_drvdata(pdev, ad);

	for (i = 0; i < ARRAY_SIZE(ing_aes_algs); i++)
		ing_aes_algs[i].base.cra_priority = prio ?: soc->prio;
	ret = crypto_register_skciphers(ing_aes_algs, ARRAY_SIZE(ing_aes_algs));
	if (ret) {
		ing_aes = NULL;
		return ret;
	}

	return 0;

	return ret;
}

static void ing_aes_remove(struct platform_device *pdev)
{
	crypto_unregister_skciphers(ing_aes_algs, ARRAY_SIZE(ing_aes_algs));
	ing_aes = NULL;
}

/*
 * Where the engine does not beat the software code through this driver it
 * ranks below the software ecb(aes) and cbc(aes), which are at priority 110.
 * 16 KiB cbc(aes) requests through AF_ALG, MB/s, engine against software: T41
 * 13 against 20.5, T40 13.6 against 22.2, A1 14.3 against 26.0; T21 9.4 against
 * 8.3, T23 11.4 against 11.2, T32 8.6 against 8.9 (at 69% CPU instead of 99%)
 * and the T31 are kept ahead.
 */
static const struct ing_aes_soc ing_aes_hw = { .prio = 400 };
static const struct ing_aes_soc ing_aes_slow = { .prio = 50 };

static const struct of_device_id ing_aes_of_match[] = {
	{ .compatible = "ingenic,t40-aes", .data = &ing_aes_slow },
	{ .compatible = "ingenic,t41-aes", .data = &ing_aes_slow },
	{ .compatible = "ingenic,a1-aes", .data = &ing_aes_slow },
	{ .compatible = "ingenic,t31-aes", .data = &ing_aes_hw },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ing_aes_of_match);

static struct platform_driver ing_aes_driver = {
	.probe = ing_aes_probe,
	.remove = ing_aes_remove,
	.driver = {
		.name = "ingenic-aes",
		.of_match_table = ing_aes_of_match,
	},
};
module_platform_driver(ing_aes_driver);

MODULE_DESCRIPTION("Ingenic T-series AES engine driver");
MODULE_LICENSE("GPL");
