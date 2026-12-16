// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic T-series DES/3DES engine (ecb and cbc of des and des3_ede)
 *
 * The engine takes the data through a FIFO register pair, 32 words at a
 * time, with the key and IV in registers, so every run is independent and
 * the algorithms are synchronous (AF_ALG refuses asynchronous ones).
 */

#include <crypto/des.h>
#include <crypto/internal/des.h>
#include <crypto/internal/skcipher.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/string.h>
#include <linux/swab.h>
#include <linux/unaligned.h>

#include "ingenic-crypto.h"

#define DESCR1			0x00
#define DESCR2			0x04
#define DESSR			0x08
#define DESKEY(n)		(0x10 + 4 * (n))
#define DESIVL			0x28
#define DESIVR			0x2c
#define DESDIN			0x30
#define DESDOUT			0x34

#define CR1_WORK		BIT(0)

#define CR2_DMA			BIT(0)
#define CR2_TDES		BIT(1)
#define CR2_CBC			BIT(2)
#define CR2_DECRYPT		BIT(3)

#define SR_OUT_EMPTY		BIT(0)

#define DES_FIFO_BYTES		128

struct ing_des_soc {
	unsigned int prio_des;
};

struct ing_des_dev {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
};

struct ing_des_ctx {
	struct crypto_sync_skcipher *fallback;
	u8 key[DES3_EDE_KEY_SIZE];
	unsigned int keylen;
};

static struct ing_des_dev *ing_des;
/* Key and IV words are the little-endian words of the bytes; CR2_LITTLE stays clear */
/* One run of up to a FIFO of 8-byte blocks, the IV is read from @iv */
static int ing_des_run(struct ing_des_dev *dd, struct ing_des_ctx *ctx,
		       const u8 *src, u8 *dst, size_t len, bool cbc,
		       bool decrypt, const u8 *iv)
{
	u32 cr2 = 0;
	u32 st;
	size_t i;
	int ret;

	if (ctx->keylen == DES3_EDE_KEY_SIZE)
		cr2 |= CR2_TDES;
	if (cbc)
		cr2 |= CR2_CBC;
	if (decrypt)
		cr2 |= CR2_DECRYPT;

	writel(0, dd->base + DESCR1);
	writel(cr2, dd->base + DESCR2);
	for (i = 0; i < ctx->keylen / 4; i++)
		writel(get_unaligned_le32(ctx->key + 4 * i), dd->base + DESKEY(i));
	if (cbc) {
		writel(get_unaligned_le32(iv), dd->base + DESIVL);
		writel(get_unaligned_le32(iv + 4), dd->base + DESIVR);
	}
	writel(CR1_WORK, dd->base + DESCR1);

	for (i = 0; i < len; i += 4)
		writel(get_unaligned_le32(src + i), dd->base + DESDIN);
	for (i = 0; i < len; i += 4) {
		ret = readl_poll_timeout_atomic(dd->base + DESSR, st,
						!(st & SR_OUT_EMPTY), 0, 1000);
		if (ret) {
			writel(0, dd->base + DESCR1);
			return ret;
		}
		put_unaligned_le32(readl(dd->base + DESDOUT), dst + i);
	}
	writel(0, dd->base + DESCR1);

	return 0;
}

static int ing_des_setkey(struct crypto_skcipher *tfm, const u8 *key,
			  unsigned int keylen)
{
	struct ing_des_ctx *ctx = crypto_skcipher_ctx(tfm);
	int ret;

	if (keylen == DES_KEY_SIZE)
		ret = verify_skcipher_des_key(tfm, key);
	else
		ret = verify_skcipher_des3_key(tfm, key);
	if (ret)
		return ret;

	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;

	return crypto_sync_skcipher_setkey(ctx->fallback, key, keylen);
}

static int ing_des_fallback(struct skcipher_request *req, bool decrypt)
{
	struct ing_des_ctx *ctx = crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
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

static int ing_des_crypt(struct skcipher_request *req, bool cbc, bool decrypt)
{
	struct ing_des_ctx *ctx = crypto_skcipher_ctx(crypto_skcipher_reqtfm(req));
	struct ing_des_dev *dd = ing_des;
	struct skcipher_walk walk;
	int err;

	if (!dd)
		return ing_des_fallback(req, decrypt);

	if (in_task() && !irqs_disabled())
		mutex_lock(&ingenic_crypto_lock);
	else if (!mutex_trylock(&ingenic_crypto_lock))
		return ing_des_fallback(req, decrypt);

	err = skcipher_walk_virt(&walk, req, false);
	while (walk.nbytes && !err) {
		unsigned int total = walk.nbytes, left = total - total % DES_BLOCK_SIZE, off = 0;

		while (left && !err) {
			size_t n = min_t(size_t, left, DES_FIFO_BYTES);
			u8 last[DES_BLOCK_SIZE];

			/* the next CBC IV: the last ciphertext block, before in-place use */
			if (cbc && decrypt)
				memcpy(last, walk.src.virt.addr + off + n - DES_BLOCK_SIZE,
				       DES_BLOCK_SIZE);

			err = ing_des_run(dd, ctx, walk.src.virt.addr + off,
					  walk.dst.virt.addr + off, n, cbc,
					  decrypt, walk.iv);
			if (err)
				break;
			if (cbc) {
				if (decrypt)
					memcpy(walk.iv, last, DES_BLOCK_SIZE);
				else
					memcpy(walk.iv, walk.dst.virt.addr + off + n -
					       DES_BLOCK_SIZE, DES_BLOCK_SIZE);
			}
			off += n;
			left -= n;
		}
		err = skcipher_walk_done(&walk, err ? err : total % DES_BLOCK_SIZE);
	}
	mutex_unlock(&ingenic_crypto_lock);

	return err;
}

static int ing_des_ecb_encrypt(struct skcipher_request *req)
{
	return ing_des_crypt(req, false, false);
}

static int ing_des_ecb_decrypt(struct skcipher_request *req)
{
	return ing_des_crypt(req, false, true);
}

static int ing_des_cbc_encrypt(struct skcipher_request *req)
{
	return ing_des_crypt(req, true, false);
}

static int ing_des_cbc_decrypt(struct skcipher_request *req)
{
	return ing_des_crypt(req, true, true);
}

static int ing_des_init_tfm(struct crypto_skcipher *tfm)
{
	struct ing_des_ctx *ctx = crypto_skcipher_ctx(tfm);

	ctx->fallback = crypto_alloc_sync_skcipher(crypto_tfm_alg_name(&tfm->base),
						   0, CRYPTO_ALG_NEED_FALLBACK);

	return PTR_ERR_OR_ZERO(ctx->fallback);
}

static void ing_des_exit_tfm(struct crypto_skcipher *tfm)
{
	struct ing_des_ctx *ctx = crypto_skcipher_ctx(tfm);

	crypto_free_sync_skcipher(ctx->fallback);
}

static unsigned int prio;
module_param(prio, uint, 0444);
MODULE_PARM_DESC(prio, "crypto API priority of the engine algorithms (0: per SoC default)");

#define ING_DES(_name, _drv, _min, _max, _iv)					\
{										\
	.base = {								\
		.cra_name = _name,						\
		.cra_driver_name = _drv,					\
		.cra_flags = CRYPTO_ALG_NEED_FALLBACK,				\
		.cra_blocksize = DES_BLOCK_SIZE,				\
		.cra_ctxsize = sizeof(struct ing_des_ctx),			\
		.cra_module = THIS_MODULE,					\
	},									\
	.min_keysize = _min,							\
	.max_keysize = _max,							\
	.ivsize = _iv,								\
	.setkey = ing_des_setkey,						\
	.encrypt = _iv ? ing_des_cbc_encrypt : ing_des_ecb_encrypt,		\
	.decrypt = _iv ? ing_des_cbc_decrypt : ing_des_ecb_decrypt,		\
	.init = ing_des_init_tfm,						\
	.exit = ing_des_exit_tfm,						\
}

static struct skcipher_alg ing_des_algs[] = {
	ING_DES("ecb(des)", "ingenic-ecb-des", DES_KEY_SIZE, DES_KEY_SIZE, 0),
	ING_DES("cbc(des)", "ingenic-cbc-des", DES_KEY_SIZE, DES_KEY_SIZE, DES_BLOCK_SIZE),
	ING_DES("ecb(des3_ede)", "ingenic-ecb-des3", DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, 0),
	ING_DES("cbc(des3_ede)", "ingenic-cbc-des3", DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE,
		DES_BLOCK_SIZE),
};

static int ing_des_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct ing_des_soc *soc = of_device_get_match_data(dev);
	struct ing_des_dev *dd;
	int ret, i;

	/* nothing else may touch an engine while one of them runs a DMA */
	guard(mutex)(&ingenic_crypto_lock);

	dd = devm_kzalloc(dev, sizeof(*dd), GFP_KERNEL);
	if (!dd)
		return -ENOMEM;

	dd->dev = dev;
	dd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dd->base))
		return PTR_ERR(dd->base);

	dd->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(dd->clk))
		return dev_err_probe(dev, PTR_ERR(dd->clk), "no des clock\n");

	ing_des = dd;
	platform_set_drvdata(pdev, dd);

	for (i = 0; i < ARRAY_SIZE(ing_des_algs); i++) {
		struct skcipher_alg *alg = &ing_des_algs[i];

		/* 3DES is well ahead of the software code on every SoC */
		alg->base.cra_priority = prio ?: strstr(alg->base.cra_name, "des3") ?
					 400 : soc->prio_des;
	}
	ret = crypto_register_skciphers(ing_des_algs, ARRAY_SIZE(ing_des_algs));
	if (ret)
		ing_des = NULL;

	return ret;
}

static void ing_des_remove(struct platform_device *pdev)
{
	crypto_unregister_skciphers(ing_des_algs, ARRAY_SIZE(ing_des_algs));
	ing_des = NULL;
}

/*
 * Single DES through AF_ALG with 16 KiB requests, MB/s, engine against software
 * (ecb(des) at priority 100): T21 7.7 against 6.2, T23 9.0 against 8.4, T32
 * 7.5 against 6.7, T31 9.0 against 7.2, but T40 11.5 against 15.6, T41 10.9
 * against 15.4 and A1 15.5 against 17.1, where the engine ranks below the
 * software code.
 */
static const struct ing_des_soc ing_des_hw = { .prio_des = 400 };
static const struct ing_des_soc ing_des_slow = { .prio_des = 50 };

static const struct of_device_id ing_des_of_match[] = {
	{ .compatible = "ingenic,t31-des", .data = &ing_des_hw },
	{ .compatible = "ingenic,t10-des", .data = &ing_des_hw },
	{ .compatible = "ingenic,t20-des", .data = &ing_des_hw },
	{ .compatible = "ingenic,t21-des", .data = &ing_des_hw },
	{ .compatible = "ingenic,t30-des", .data = &ing_des_hw },
	{ .compatible = "ingenic,t23-des", .data = &ing_des_hw },
	{ .compatible = "ingenic,t32-des", .data = &ing_des_hw },
	{ .compatible = "ingenic,t33-des", .data = &ing_des_hw },
	{ .compatible = "ingenic,t40-des", .data = &ing_des_slow },
	{ .compatible = "ingenic,t41-des", .data = &ing_des_slow },
	{ .compatible = "ingenic,a1-des", .data = &ing_des_slow },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ing_des_of_match);

static struct platform_driver ing_des_driver = {
	.probe = ing_des_probe,
	.remove = ing_des_remove,
	.driver = {
		.name = "ingenic-des",
		.of_match_table = ing_des_of_match,
	},
};
module_platform_driver(ing_des_driver);

MODULE_DESCRIPTION("Ingenic T-series DES/3DES engine driver");
MODULE_LICENSE("GPL");
