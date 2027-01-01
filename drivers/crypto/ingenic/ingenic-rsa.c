// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic T-series RSA engine
 *
 * The engine computes x^y mod n for 1024 or 2048-bit operands, fed word by
 * word through the RSAE, RSAN and RSAM ports. It always runs the full operand
 * width: a run takes 5.1 ms at 1024 bits and 20.5 ms at 2048 bits at 400 MHz
 * whatever the exponent, against 0.8 and 2.6 ms for a public operation in
 * software but 20.7 and 137 ms for a private one. So only private-key
 * operations (decryption, signing) go to the engine; public-key operations
 * and every key the engine cannot take (other sizes, an even modulus) use the
 * generic implementation. The algorithm is synchronous, like the others here.
 */

#include <crypto/internal/akcipher.h>
#include <crypto/internal/rsa.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "ingenic-crypto.h"

#define RSA_RSAC		0x00
#define RSA_RSAE		0x04
#define RSA_RSAN		0x08
#define RSA_RSAM		0x0c
#define RSA_RSAP		0x10

#define RSAC_PS_DEF		GENMASK(17, 16)
#define RSAC_RST		BIT(0)
#define RSAC_PRE_START		BIT(1)
#define RSAC_PRE_DONE		BIT(2)
#define RSAC_MAIN_START		BIT(4)
#define RSAC_MAIN_DONE		BIT(5)
#define RSAC_2048		BIT(7)
#define RSAC_OUT_BUSY		BIT(9)

#define RSA_MAX_WORDS		64
#define RSA_MAX_BYTES		(RSA_MAX_WORDS * 4)
#define RSA_TIMEOUT_US		20000

struct ing_rsa_dev {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
};

struct ing_rsa_ctx {
	struct crypto_akcipher *fallback;
	u8 n[RSA_MAX_BYTES];
	u8 d[RSA_MAX_BYTES];	/* the engine does the private operation only */
	unsigned int n_sz;
	unsigned int d_sz;	/* zero when only the public key is set */
	bool hw;
};

static struct ing_rsa_dev *ing_rsa;

/* Write @len big-endian bytes as @words 32-bit words, most significant first */
static void ing_rsa_put(struct ing_rsa_dev *rd, unsigned int reg, const u8 *v,
			unsigned int len, unsigned int words)
{
	unsigned int pad = words * 4 - len, i;
	u8 buf[RSA_MAX_BYTES] = {};

	memcpy(buf + pad, v, len);
	for (i = 0; i < words; i++)
		writel(get_unaligned_be32(buf + 4 * i), rd->base + reg);
}

static int ing_rsa_run(struct ing_rsa_dev *rd, const struct ing_rsa_ctx *ctx,
		       const u8 *in, unsigned int in_len, u8 *out)
{
	unsigned int words = ctx->n_sz > 128 ? 64 : 32;
	u32 st, rsac;
	int i, ret;

	writel(RSAC_PS_DEF, rd->base + RSA_RSAC);
	writel(RSAC_PS_DEF | RSAC_RST, rd->base + RSA_RSAC);
	rsac = RSAC_PS_DEF | RSAC_RST | (words == 64 ? RSAC_2048 : 0);
	writel(rsac, rd->base + RSA_RSAC);

	ing_rsa_put(rd, RSA_RSAE, ctx->d, ctx->d_sz, words);
	ing_rsa_put(rd, RSA_RSAN, ctx->n, ctx->n_sz, words);
	ing_rsa_put(rd, RSA_RSAM, in, in_len, words);

	writel(rsac | RSAC_PRE_START, rd->base + RSA_RSAC);
	ret = readl_poll_timeout_atomic(rd->base + RSA_RSAC, st,
					st & RSAC_PRE_DONE, 0, RSA_TIMEOUT_US);
	if (ret)
		goto out;
	writel(rsac | RSAC_MAIN_START, rd->base + RSA_RSAC);
	ret = readl_poll_timeout_atomic(rd->base + RSA_RSAC, st,
					st & RSAC_MAIN_DONE, 0, RSA_TIMEOUT_US);
	if (ret)
		goto out;

	/* the result comes out least significant word first */
	for (i = words - 1; i >= 0; i--) {
		ret = readl_poll_timeout_atomic(rd->base + RSA_RSAC, st,
						!(st & RSAC_OUT_BUSY), 0,
						RSA_TIMEOUT_US);
		if (ret)
			goto out;
		put_unaligned_be32(readl(rd->base + RSA_RSAP), out + 4 * i);
	}
out:
	/* clear the done flags and the operand ports for the next run */
	writel(RSAC_PRE_DONE | BIT(3) | RSAC_MAIN_DONE | BIT(6), rd->base + RSA_RSAC);
	writel(RSAC_PS_DEF, rd->base + RSA_RSAC);

	return ret;
}

static int ing_rsa_fallback(struct akcipher_request *req, bool dec)
{
	struct ing_rsa_ctx *ctx = akcipher_tfm_ctx(crypto_akcipher_reqtfm(req));
	struct akcipher_request *sub = akcipher_request_ctx(req);
	int ret;

	akcipher_request_set_tfm(sub, ctx->fallback);
	akcipher_request_set_callback(sub, 0, NULL, NULL);
	akcipher_request_set_crypt(sub, req->src, req->dst, req->src_len,
				   req->dst_len);

	ret = dec ? crypto_akcipher_decrypt(sub) : crypto_akcipher_encrypt(sub);
	req->dst_len = sub->dst_len;

	return ret;
}

/* 1 < c < n - 1, as the library demands; @c is no longer than the odd @n */
static bool ing_rsa_in_range(const struct ing_rsa_ctx *ctx, const u8 *c,
			     unsigned int len)
{
	unsigned int last = ctx->n_sz - 1;
	u8 v[RSA_MAX_BYTES] = {};
	int cmp;

	memcpy(v + ctx->n_sz - len, c, len);
	if (!memchr_inv(v, 0, last) && v[last] <= 1)
		return false;
	cmp = memcmp(v, ctx->n, last);

	return cmp < 0 || (!cmp && v[last] < ctx->n[last] - 1);
}

static int ing_rsa_crypt(struct akcipher_request *req, bool dec)
{
	struct ing_rsa_ctx *ctx = akcipher_tfm_ctx(crypto_akcipher_reqtfm(req));
	struct ing_rsa_dev *rd = ing_rsa;
	u8 in[RSA_MAX_BYTES] = {}, out[RSA_MAX_BYTES];
	int ret;

	/* the engine takes the same time for any exponent: only the private one pays */
	if (!rd || !ctx->hw || !dec || !ctx->d_sz || req->src_len > ctx->n_sz)
		return ing_rsa_fallback(req, dec);
	if (req->dst_len < ctx->n_sz) {
		req->dst_len = ctx->n_sz;
		return -EOVERFLOW;
	}

	if (in_task() && !irqs_disabled())
		mutex_lock(&ingenic_crypto_lock);
	else if (!mutex_trylock(&ingenic_crypto_lock))
		return ing_rsa_fallback(req, dec);

	sg_copy_to_buffer(req->src, sg_nents_for_len(req->src, req->src_len),
			  in, req->src_len);
	if (!ing_rsa_in_range(ctx, in, req->src_len)) {
		mutex_unlock(&ingenic_crypto_lock);
		return -EINVAL;
	}
	ret = ing_rsa_run(rd, ctx, in, req->src_len, out);
	mutex_unlock(&ingenic_crypto_lock);
	if (ret)
		return ing_rsa_fallback(req, dec);

	sg_copy_from_buffer(req->dst, sg_nents_for_len(req->dst, ctx->n_sz),
			    out + (ctx->n_sz > 128 ? 256 : 128) - ctx->n_sz,
			    ctx->n_sz);
	req->dst_len = ctx->n_sz;

	return 0;
}

static int ing_rsa_encrypt(struct akcipher_request *req)
{
	return ing_rsa_crypt(req, false);
}

static int ing_rsa_decrypt(struct akcipher_request *req)
{
	return ing_rsa_crypt(req, true);
}

static void ing_rsa_strip(const u8 **v, size_t *len)
{
	while (*len && !**v) {
		(*v)++;
		(*len)--;
	}
}

static void ing_rsa_set_hw(struct ing_rsa_ctx *ctx, const struct rsa_key *k)
{
	const u8 *n = k->n, *d = k->d;
	size_t n_sz = k->n_sz, d_sz = k->d_sz;

	ing_rsa_strip(&n, &n_sz);
	ing_rsa_strip(&d, &d_sz);

	/* the pre-processing of a smaller modulus never completes */
	ctx->hw = (n_sz == 128 || n_sz == 256) && d_sz && d_sz <= n_sz &&
		  (n[n_sz - 1] & 1);
	if (!ctx->hw)
		return;

	memcpy(ctx->n, n, n_sz);
	memcpy(ctx->d, d, d_sz);
	ctx->n_sz = n_sz;
	ctx->d_sz = d_sz;
}

static int ing_rsa_set_pub_key(struct crypto_akcipher *tfm, const void *key,
			       unsigned int keylen)
{
	struct ing_rsa_ctx *ctx = akcipher_tfm_ctx(tfm);

	/* the engine is slower than the library for the public operation */
	ctx->hw = false;

	return crypto_akcipher_set_pub_key(ctx->fallback, key, keylen);
}

static int ing_rsa_set_priv_key(struct crypto_akcipher *tfm, const void *key,
				unsigned int keylen)
{
	struct ing_rsa_ctx *ctx = akcipher_tfm_ctx(tfm);
	struct rsa_key raw;
	int ret;

	ctx->hw = false;
	ret = rsa_parse_priv_key(&raw, key, keylen);
	if (ret)
		return ret;
	ing_rsa_set_hw(ctx, &raw);

	return crypto_akcipher_set_priv_key(ctx->fallback, key, keylen);
}

static unsigned int ing_rsa_max_size(struct crypto_akcipher *tfm)
{
	struct ing_rsa_ctx *ctx = akcipher_tfm_ctx(tfm);

	return ctx->hw ? ctx->n_sz : crypto_akcipher_maxsize(ctx->fallback);
}

static int ing_rsa_init_tfm(struct crypto_akcipher *tfm)
{
	struct ing_rsa_ctx *ctx = akcipher_tfm_ctx(tfm);

	ctx->fallback = crypto_alloc_akcipher("rsa", 0, CRYPTO_ALG_NEED_FALLBACK);
	if (IS_ERR(ctx->fallback))
		return PTR_ERR(ctx->fallback);

	akcipher_set_reqsize(tfm, sizeof(struct akcipher_request) +
				  crypto_akcipher_reqsize(ctx->fallback));

	return 0;
}

static void ing_rsa_exit_tfm(struct crypto_akcipher *tfm)
{
	struct ing_rsa_ctx *ctx = akcipher_tfm_ctx(tfm);

	crypto_free_akcipher(ctx->fallback);
}

static unsigned int prio = 400;
module_param(prio, uint, 0444);
MODULE_PARM_DESC(prio, "crypto API priority of the engine algorithm");

static struct akcipher_alg ing_rsa_alg = {
	.encrypt = ing_rsa_encrypt,
	.decrypt = ing_rsa_decrypt,
	.set_pub_key = ing_rsa_set_pub_key,
	.set_priv_key = ing_rsa_set_priv_key,
	.max_size = ing_rsa_max_size,
	.init = ing_rsa_init_tfm,
	.exit = ing_rsa_exit_tfm,
	.base = {
		.cra_name = "rsa",
		.cra_driver_name = "ingenic-rsa",
		.cra_flags = CRYPTO_ALG_NEED_FALLBACK,
		.cra_ctxsize = sizeof(struct ing_rsa_ctx),
		.cra_module = THIS_MODULE,
	},
};

static int ing_rsa_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ing_rsa_dev *rd;
	int ret;

	/* nothing else may touch an engine while one of them runs a DMA */
	guard(mutex)(&ingenic_crypto_lock);

	rd = devm_kzalloc(dev, sizeof(*rd), GFP_KERNEL);
	if (!rd)
		return -ENOMEM;

	rd->dev = dev;
	rd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(rd->base))
		return PTR_ERR(rd->base);

	rd->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(rd->clk))
		return dev_err_probe(dev, PTR_ERR(rd->clk), "no rsa clock\n");

	ing_rsa = rd;
	ing_rsa_alg.base.cra_priority = prio;
	ret = crypto_register_akcipher(&ing_rsa_alg);
	if (ret)
		ing_rsa = NULL;

	return ret;
}

static void ing_rsa_remove(struct platform_device *pdev)
{
	crypto_unregister_akcipher(&ing_rsa_alg);
	ing_rsa = NULL;
}

static const struct of_device_id ing_rsa_of_match[] = {
	{ .compatible = "ingenic,t31-rsa" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ing_rsa_of_match);

static struct platform_driver ing_rsa_driver = {
	.probe = ing_rsa_probe,
	.remove = ing_rsa_remove,
	.driver = {
		.name = "ingenic-rsa",
		.of_match_table = ing_rsa_of_match,
	},
};
module_platform_driver(ing_rsa_driver);

MODULE_DESCRIPTION("Ingenic T-series RSA engine driver");
MODULE_LICENSE("GPL");
