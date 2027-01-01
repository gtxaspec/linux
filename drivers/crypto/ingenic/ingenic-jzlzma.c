// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic T41 JZLZMA decompression engine
 *
 * JZLZMA has the literals, matches and distance model of LZMA but is packed
 * as plain bit fields, not range coded: no LZMA decoder reads it and this
 * engine does not read LZMA. The blob is two little-endian words, dictionary
 * size and unpacked size, then the stream.
 *
 * The engine takes physical addresses and nothing limits what it writes. It
 * stops when a token ends exactly at the unpacked size of the header; a match
 * that reaches over that size is copied, and the engine carries on through
 * whatever follows. A match may as well start before the output, which copies
 * out other memory with no error. So every stream is walked by the CPU before
 * the engine sees it.
 *
 * The engine runs from ISPA, and fails with that at 1104 MHz; the vendor boot
 * loader gives it 600 MHz. It also needs the IVDC's clock (without it a run
 * succeeds and writes all ones), and it is a mode of a BScaler, which must
 * not be in use meanwhile.
 */

#include <crypto/internal/acompress.h>
#include <linux/bitrev.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/scatterlist.h>
#include <linux/soc/ingenic/jzlzma.h>
#include <linux/unaligned.h>

/* a large stream takes the CPU long enough to matter to others */
#define ing_lzma_relax() cond_resched()
#include "ingenic-jzlzma-stream.h"

#define LZMA_CTRL		0x00
#define LZMA_SRC		0x04
#define LZMA_SRC_LEN		0x08
#define LZMA_DST		0x0c
#define LZMA_TIMEOUT		0x10
#define LZMA_OUT_LEN		0x14
#define CTRL_START		BIT(0)
#define CTRL_RESET		BIT(1)
#define CTRL_ENABLE		BIT(31)	/* writing 1 toggles it */
#define CTRL_STATUS		GENMASK(15, 0)
#define CTRL_DONE		0x4008

#define LZMA_HDR		8
/* the bytes at both ends of the output that show it was written */
#define LZMA_MARK		sizeof(u64)
#define LZMA_RESET_US		10000
/* the longest run of a stream that is all right, and then some */
#define LZMA_TIMEOUT_US(n)	(200000 + (n) / 4)
#define LZMA_MAX_OUT		SZ_64M
#define LZMA_MAX_HZ		600000000
/* acomp copies into physically contiguous pages */
#define LZMA_MAX_BOUNCE		(PAGE_SIZE << MAX_PAGE_ORDER)

struct ing_lzma {
	struct device *dev;
	void __iomem *base;
	/* one run at a time */
	struct mutex lock;
	/* ISPA: shared, so checked and held for each run */
	struct clk *clk;
};

static struct ing_lzma *ing_lzma;

static int ing_lzma_enable(struct ing_lzma *lz, bool on)
{
	u32 ctrl = readl(lz->base + LZMA_CTRL);

	/* a toggle: never written without looking */
	if (!!(ctrl & CTRL_ENABLE) == on)
		return 0;
	writel(CTRL_ENABLE, lz->base + LZMA_CTRL);

	return readl_poll_timeout(lz->base + LZMA_CTRL, ctrl,
				  !!(ctrl & CTRL_ENABLE) == on, 1, 100);
}

static int ing_lzma_reset(struct ing_lzma *lz)
{
	u32 ctrl;

	writel(CTRL_RESET, lz->base + LZMA_CTRL);

	return readl_poll_timeout(lz->base + LZMA_CTRL, ctrl,
				  !(ctrl & CTRL_RESET), 1, LZMA_RESET_US);
}

/* one run, the lock held and the clocks right */
static int ing_lzma_start(struct ing_lzma *lz, dma_addr_t dst, dma_addr_t src,
			  size_t src_len, size_t size)
{
	u32 ctrl;
	int ret;

	ret = ing_lzma_enable(lz, true);
	if (ret)
		return ret;
	ret = ing_lzma_reset(lz);
	if (ret)
		goto off;
	writel(src, lz->base + LZMA_SRC);
	writel(src_len, lz->base + LZMA_SRC_LEN);
	writel(dst, lz->base + LZMA_DST);
	writel(CTRL_START, lz->base + LZMA_CTRL);

	ret = readl_poll_timeout(lz->base + LZMA_CTRL, ctrl,
				 !(ctrl & CTRL_START), 50,
				 LZMA_TIMEOUT_US(size));
	if (!ret) {
		ctrl = readl(lz->base + LZMA_CTRL);
		if ((ctrl & CTRL_STATUS) != CTRL_DONE ||
		    readl(lz->base + LZMA_OUT_LEN) != size)
			ret = -EIO;
	}
	/* stop a stalled engine before its buffers go away */
	if (ret)
		ing_lzma_reset(lz);
off:
	ing_lzma_enable(lz, false);

	return ret;
}

/* the unpacked size, or why this blob is not one for the engine */
static int ing_lzma_check_header(const u8 *hdr, size_t src_len, size_t *size)
{
	u32 len = get_unaligned_le32(hdr + 4);

	if (src_len <= LZMA_HDR || len < LZMA_MARK || len > LZMA_MAX_OUT)
		return -EINVAL;
	*size = len;

	return 0;
}

static int ing_lzma_run(struct ing_lzma *lz, dma_addr_t dst, dma_addr_t src,
			size_t src_len, size_t size)
{
	unsigned long rate;
	int ret;

	ret = clk_rate_exclusive_get(lz->clk);
	if (ret)
		return ret;
	rate = clk_get_rate(lz->clk);
	/* faster than this unpacks wrong data or stalls */
	if (rate > LZMA_MAX_HZ) {
		dev_err_ratelimited(lz->dev,
				    "not unpacking with ISPA at %lu Hz\n", rate);
		ret = -EBUSY;
	} else {
		scoped_guard(mutex, &lz->lock)
			ret = ing_lzma_start(lz, dst, src, src_len, size);
	}
	clk_rate_exclusive_put(lz->clk);

	return ret;
}

static bool ing_lzma_ram(phys_addr_t addr, size_t len)
{
	unsigned long pfn = PHYS_PFN(addr), last = PHYS_PFN(addr + len - 1);

	return len && addr + len > addr && pfn_valid(pfn) && pfn_valid(last) &&
	       !PageHighMem(pfn_to_page(last));
}

int ingenic_jzlzma_decompress(phys_addr_t dst, size_t dst_size,
			      phys_addr_t src, size_t src_len,
			      size_t *out_len)
{
	struct ing_lzma *lz = READ_ONCE(ing_lzma);
	dma_addr_t dsrc, ddst;
	size_t size, span;
	u64 mark[2];
	u8 *out;
	int ret;

	if (!lz)
		return -ENODEV;
	/* from most other addresses the engine stalls */
	if (!IS_ALIGNED(dst | src, INGENIC_JZLZMA_ALIGN) || src_len <= LZMA_HDR ||
	    !ing_lzma_ram(src, src_len) || !ing_lzma_ram(dst, dst_size) ||
	    (src < dst + dst_size && dst < src + src_len))
		return -EINVAL;

	ret = ing_lzma_check_header(phys_to_virt(src), src_len, &size);
	if (ret)
		return ret;
	span = ALIGN(size, INGENIC_JZLZMA_ALIGN);
	if (span > dst_size)
		return -EOVERFLOW;
	if (!ing_lzma_stream_ok(phys_to_virt(src) + LZMA_HDR,
				src_len - LZMA_HDR, size, 0))
		return -EBADMSG;

	/*
	 * A run that reports success and has written nothing has been seen, on
	 * a wrong clock. The caller must not take old memory for the result:
	 * put something there and see it go.
	 */
	out = phys_to_virt(dst);
	get_random_bytes(mark, sizeof(mark));
	memcpy(out, &mark[0], LZMA_MARK);
	memcpy(out + size - LZMA_MARK, &mark[1], LZMA_MARK);

	dsrc = dma_map_single(lz->dev, phys_to_virt(src), src_len,
			      DMA_TO_DEVICE);
	if (dma_mapping_error(lz->dev, dsrc))
		return -EIO;
	/* both ways: the marks have to reach memory */
	ddst = dma_map_single(lz->dev, out, span, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(lz->dev, ddst)) {
		ret = -EIO;
		goto unmap_src;
	}

	ret = ing_lzma_run(lz, ddst, dsrc, src_len, size);

	dma_unmap_single(lz->dev, ddst, span, DMA_BIDIRECTIONAL);
unmap_src:
	dma_unmap_single(lz->dev, dsrc, src_len, DMA_TO_DEVICE);
	if (!ret && (!memcmp(out, &mark[0], LZMA_MARK) ||
		     !memcmp(out + size - LZMA_MARK, &mark[1], LZMA_MARK)))
		ret = -EIO;
	if (!ret && out_len)
		*out_len = size;

	return ret;
}
EXPORT_SYMBOL_GPL(ingenic_jzlzma_decompress);

static int ing_lzma_acomp_compress(struct acomp_req *req)
{
	return -EOPNOTSUPP;
}

/*
 * The request's buffers are copied into ones the engine can take: the header
 * checked is then the one the engine sees.
 */
static int ing_lzma_acomp_decompress(struct acomp_req *req)
{
	struct ing_lzma *lz = READ_ONCE(ing_lzma);
	void *src, *dst = NULL;
	size_t size, span;
	int ret;

	might_sleep();
	if (!lz)
		return -ENODEV;
	if (!req->src || !req->dst || req->slen <= LZMA_HDR ||
	    req->slen > LZMA_MAX_BOUNCE)
		return -EINVAL;

	src = alloc_pages_exact(req->slen, GFP_KERNEL);
	if (!src)
		return -ENOMEM;
	if (sg_copy_to_buffer(req->src, sg_nents_for_len(req->src, req->slen),
			      src, req->slen) != req->slen) {
		ret = -EINVAL;
		goto free_src;
	}

	ret = ing_lzma_check_header(src, req->slen, &size);
	if (ret)
		goto free_src;
	if (size > req->dlen) {
		ret = -ENOSPC;
		goto free_src;
	}
	span = ALIGN(size, INGENIC_JZLZMA_ALIGN);
	if (span > LZMA_MAX_BOUNCE) {
		ret = -EINVAL;
		goto free_src;
	}
	dst = alloc_pages_exact(span, GFP_KERNEL);
	if (!dst) {
		ret = -ENOMEM;
		goto free_src;
	}

	ret = ingenic_jzlzma_decompress(virt_to_phys(dst), span,
					virt_to_phys(src), req->slen, NULL);
	if (!ret) {
		if (sg_copy_from_buffer(req->dst,
					sg_nents_for_len(req->dst, size),
					dst, size) != size)
			ret = -EINVAL;
		else
			req->dlen = size;
	}
	free_pages_exact(dst, span);
free_src:
	free_pages_exact(src, req->slen);

	return ret;
}

static struct acomp_alg ing_lzma_alg = {
	.compress = ing_lzma_acomp_compress,
	.decompress = ing_lzma_acomp_decompress,
	.base = {
		/* not "lzma": that is another format */
		.cra_name = "jzlzma",
		.cra_driver_name = "ingenic-jzlzma",
		.cra_priority = 300,
		/*
		 * It sleeps, but CRYPTO_ALG_ASYNC would make acomp ask for a
		 * synchronous "jzlzma" to fall back to, and there is none.
		 */
		.cra_module = THIS_MODULE,
	},
};

static int ing_lzma_clocks(struct ing_lzma *lz)
{
	static const char * const gates[] = { "lzma", "ivdc" };
	struct device *dev = lz->dev;
	struct clk *clk;
	int ret, i;

	for (i = 0; i < ARRAY_SIZE(gates); i++) {
		clk = devm_clk_get_enabled(dev, gates[i]);
		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk),
					     "no %s clock\n", gates[i]);
	}

	lz->clk = devm_clk_get_enabled(dev, "ispa");
	if (IS_ERR(lz->clk))
		return dev_err_probe(dev, PTR_ERR(lz->clk), "no ispa clock\n");

	/*
	 * Only while the kernel boots, when no module can be running on the
	 * clock: later a run with it wrong is refused.
	 */
	if (system_state >= SYSTEM_RUNNING)
		return 0;
	ret = clk_set_rate(lz->clk,
			   min(clk_get_rate(lz->clk), LZMA_MAX_HZ));
	if (ret)
		dev_warn(dev, "cannot set the ispa clock: %d\n", ret);

	return 0;
}

static int ing_lzma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ing_lzma *lz;
	int ret;

	lz = devm_kzalloc(dev, sizeof(*lz), GFP_KERNEL);
	if (!lz)
		return -ENOMEM;
	lz->dev = dev;
	mutex_init(&lz->lock);

	lz->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(lz->base))
		return PTR_ERR(lz->base);

	ret = ing_lzma_clocks(lz);
	if (ret)
		return ret;

	/* the boot loader may have left it on */
	ret = ing_lzma_enable(lz, false);
	if (ret)
		return dev_err_probe(dev, ret, "the engine does not answer\n");

	platform_set_drvdata(pdev, lz);
	WRITE_ONCE(ing_lzma, lz);
	ret = crypto_register_acomp(&ing_lzma_alg);
	if (ret)
		WRITE_ONCE(ing_lzma, NULL);

	return ret;
}

static void ing_lzma_remove(struct platform_device *pdev)
{
	crypto_unregister_acomp(&ing_lzma_alg);
	WRITE_ONCE(ing_lzma, NULL);
}

/* the next kernel must not find the engine on */
static void ing_lzma_shutdown(struct platform_device *pdev)
{
	struct ing_lzma *lz = platform_get_drvdata(pdev);

	guard(mutex)(&lz->lock);
	ing_lzma_enable(lz, false);
}

static const struct of_device_id ing_lzma_of_match[] = {
	{ .compatible = "ingenic,t41-lzma" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ing_lzma_of_match);

static struct platform_driver ing_lzma_driver = {
	.probe = ing_lzma_probe,
	.remove = ing_lzma_remove,
	.shutdown = ing_lzma_shutdown,
	.driver = {
		.name = "ingenic-jzlzma",
		.of_match_table = ing_lzma_of_match,
		/* in-kernel users hold no reference */
		.suppress_bind_attrs = true,
	},
};

/* early enough for a user that unpacks a root file system */
static int __init ing_lzma_init(void)
{
	return platform_driver_register(&ing_lzma_driver);
}
subsys_initcall(ing_lzma_init);

static void __exit ing_lzma_exit(void)
{
	platform_driver_unregister(&ing_lzma_driver);
}
module_exit(ing_lzma_exit);

MODULE_DESCRIPTION("Ingenic T-series JZLZMA decompression engine driver");
MODULE_LICENSE("GPL");
