// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic A1 RISC-V coprocessor remoteproc driver
 *
 * The coprocessor runs from system memory. Its control unit has the reset
 * entry address, a mailbox register in each direction and the memory
 * attributes of the ranges the core may use. The reset line is a bit in the
 * XBurst2 core control unit.
 */

#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/dev_printk.h>
#include <linux/device.h>
#include <linux/elf.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>

#include "remoteproc_internal.h"

#define CCSR			0x00
#define CCSR_IE			BIT(0)
#define CCSR_BUS_MASK		BIT(1)
/* set by the vendor driver as well, not documented */
#define CCSR_BIT6		BIT(6)
#define CCSR_BUS_IDLE		BIT(2)
#define CCSR_SLEEP		BIT(3)
#define CRER			0x04
#define FROM_HOST		0x08
#define TO_HOST			0x0c
#define TIME_L			0x10
#define TIME_H			0x14
#define TIME_CMP_L		0x18
#define TIME_CMP_H		0x1c
#define INTC_MASK_L		0x20
#define INTC_MASK_H		0x24
#define PMA_ADR(n)		(0x40 + (n) * 4)
#define PMA_CFG(n)		(0x60 + (n) * 4)
#define NUM_PMA			4
#define MAX_VQS			4

/* In the XBurst2 core control unit; the core runs with the bit clear */
#define CCU_CFCR		0xfe0
#define CCU_CFCR_STOP		BIT(31)

/* The firmware keeps its vector table at the load address, reset code at +0x80 */
#define RESET_VECTOR_OFFSET	0x80

/*
 * The attribute ranges the vendor firmware runs with: the first two cover the
 * 0x04000000-0x05ffffff window, the third everything up to 512 MiB. The
 * hardware reset value of CFG1 differs from the one set here in bit 8.
 */
static const u32 pma_adr[NUM_PMA] = { 0x04000000, 0x05ffffff, 0x1fffffff, 0 };
static const u32 pma_cfg[NUM_PMA] = { 0x1f01, 0x2f03, 0x1f01, 0x1e01 };

struct a1_riscv {
	struct rproc *rproc;
	struct device *dev;
	void __iomem *base;
	struct regmap *ccu;
	struct rproc_mem_entry *fw_mem;
	int irq;
	u32 to_host;
	unsigned long irqs;
};

static void a1_riscv_hold(struct a1_riscv *ar)
{
	regmap_set_bits(ar->ccu, CCU_CFCR, CCU_CFCR_STOP);
}

static int a1_riscv_mem_release(struct rproc *rproc,
				struct rproc_mem_entry *mem)
{
	iounmap(mem->va);
	return 0;
}

static int a1_riscv_prepare(struct rproc *rproc)
{
	struct a1_riscv *ar = rproc->priv;
	struct device *dev = ar->dev;
	struct device_node *np = dev->of_node;
	struct of_phandle_iterator it;
	struct rproc_mem_entry *mem;
	struct reserved_mem *rmem;
	void __iomem *va;
	int first = 1, idx = 0;

	of_phandle_iterator_init(&it, np, "memory-region", NULL, 0);
	while (of_phandle_iterator_next(&it) == 0) {
		rmem = of_reserved_mem_lookup(it.node);
		if (!rmem) {
			of_node_put(it.node);
			dev_err(dev, "unable to acquire memory-region\n");
			return -EINVAL;
		}

		va = ioremap(rmem->base, rmem->size);
		if (!va) {
			of_node_put(it.node);
			return -ENOMEM;
		}

		/* The core sees system memory at its physical address */
		mem = rproc_mem_entry_init(dev, va, (dma_addr_t)rmem->base,
					   rmem->size, rmem->base, NULL,
					   a1_riscv_mem_release, "%s",
					   it.node->name);
		if (!mem) {
			iounmap(va);
			of_node_put(it.node);
			return -ENOMEM;
		}
		mem->is_iomem = true;
		mem->of_resm_idx = idx++;

		rproc_add_carveout(rproc, mem);
		if (first) {
			ar->fw_mem = mem;
			first = 0;
		}
	}

	return 0;
}

static int a1_riscv_unprepare(struct rproc *rproc)
{
	struct a1_riscv *ar = rproc->priv;

	ar->fw_mem = NULL;
	return 0;
}

static bool a1_riscv_is_elf(const struct firmware *fw)
{
	return fw->size >= SELFMAG && !memcmp(fw->data, ELFMAG, SELFMAG);
}

static int a1_riscv_sanity_check(struct rproc *rproc, const struct firmware *fw)
{
	if (!a1_riscv_is_elf(fw))
		return 0;

	return rproc_elf_sanity_check(rproc, fw);
}

static int a1_riscv_parse_fw(struct rproc *rproc, const struct firmware *fw)
{
	if (!a1_riscv_is_elf(fw))
		return 0;

	return rproc_elf_load_rsc_table(rproc, fw);
}

static struct resource_table *
a1_riscv_find_loaded_rsc_table(struct rproc *rproc, const struct firmware *fw)
{
	if (!a1_riscv_is_elf(fw))
		return NULL;

	return rproc_elf_find_loaded_rsc_table(rproc, fw);
}

static int a1_riscv_load(struct rproc *rproc, const struct firmware *fw)
{
	struct a1_riscv *ar = rproc->priv;
	struct rproc_mem_entry *mem = ar->fw_mem;

	if (!mem) {
		dev_err(ar->dev, "no firmware memory\n");
		return -EINVAL;
	}

	if (a1_riscv_is_elf(fw)) {
		memset_io(mem->va, 0, mem->len);
		return rproc_elf_load_segments(rproc, fw);
	}

	if (fw->size > mem->len) {
		dev_err(ar->dev, "firmware of %zu bytes does not fit\n", fw->size);
		return -EINVAL;
	}

	memset_io(mem->va, 0, mem->len);
	memcpy_toio(mem->va, fw->data, fw->size);

	return 0;
}

static u64 a1_riscv_get_boot_addr(struct rproc *rproc,
				  const struct firmware *fw)
{
	struct a1_riscv *ar = rproc->priv;

	if (a1_riscv_is_elf(fw))
		return rproc_elf_get_boot_addr(rproc, fw);

	return ar->fw_mem->da + RESET_VECTOR_OFFSET;
}

static int a1_riscv_start(struct rproc *rproc)
{
	struct a1_riscv *ar = rproc->priv;
	int i;

	a1_riscv_hold(ar);

	writel(CCSR_IE | CCSR_BUS_MASK | CCSR_BIT6, ar->base + CCSR);
	writel(rproc->bootaddr, ar->base + CRER);
	writel(0, ar->base + FROM_HOST);
	writel(0, ar->base + TO_HOST);
	writel(0, ar->base + INTC_MASK_L);
	writel(0, ar->base + INTC_MASK_H);
	writel(0, ar->base + TIME_L);
	writel(0, ar->base + TIME_H);
	writel(~0, ar->base + TIME_CMP_L);
	writel(~0, ar->base + TIME_CMP_H);
	for (i = 0; i < NUM_PMA; i++) {
		writel(pma_cfg[i], ar->base + PMA_CFG(i));
		writel(pma_adr[i], ar->base + PMA_ADR(i));
	}

	regmap_clear_bits(ar->ccu, CCU_CFCR, CCU_CFCR_STOP);

	/* what the last run left in the mailboxes, before the irq is armed */
	writel(0, ar->base + FROM_HOST);
	writel(0, ar->base + TO_HOST);
	enable_irq(ar->irq);

	return 0;
}

static int a1_riscv_stop(struct rproc *rproc)
{
	struct a1_riscv *ar = rproc->priv;
	u32 val;
	int ret;

	/*
	 * A to-host write still pending when the core is held leaves its level
	 * interrupt asserted: keep it masked until the next start clears it.
	 */
	disable_irq(ar->irq);

	/*
	 * Holding the core while it is busy on the bus, in a cache write-back
	 * for one, has locked up the whole SoC: let it go to sleep first.
	 */
	ret = readl_poll_timeout(ar->base + CCSR, val,
				 (val & (CCSR_BUS_IDLE | CCSR_SLEEP)) ==
				 (CCSR_BUS_IDLE | CCSR_SLEEP), 100, 100000);
	if (ret)
		dev_warn(ar->dev, "core still busy, holding it anyway\n");

	a1_riscv_hold(ar);

	return 0;
}

static void a1_riscv_kick(struct rproc *rproc, int vqid)
{
	struct a1_riscv *ar = rproc->priv;

	writel(vqid, ar->base + FROM_HOST);
}

static irqreturn_t a1_riscv_irq(int irq, void *data)
{
	struct a1_riscv *ar = data;
	u32 val = readl(ar->base + TO_HOST);

	writel(0, ar->base + TO_HOST);
	ar->to_host = val;
	ar->irqs++;

	/* Without a resource table the value belongs to the firmware alone */
	return ar->rproc->table_ptr ? IRQ_WAKE_THREAD : IRQ_HANDLED;
}

/*
 * The virtqueue callbacks may sleep (the rpmsg name service registers
 * devices from them), so they run in the thread. One register carries every
 * notification and a second write before the clear is lost: look at all the
 * virtqueues.
 */
static irqreturn_t a1_riscv_irq_thread(int irq, void *data)
{
	struct a1_riscv *ar = data;
	int id;

	for (id = 0; id < MAX_VQS; id++)
		rproc_vq_interrupt(ar->rproc, id);

	return IRQ_HANDLED;
}

static const struct rproc_ops a1_riscv_ops = {
	.prepare	= a1_riscv_prepare,
	.unprepare	= a1_riscv_unprepare,
	.start		= a1_riscv_start,
	.stop		= a1_riscv_stop,
	.kick		= a1_riscv_kick,
	.sanity_check	= a1_riscv_sanity_check,
	.parse_fw	= a1_riscv_parse_fw,
	.find_loaded_rsc_table = a1_riscv_find_loaded_rsc_table,
	.load		= a1_riscv_load,
	.get_boot_addr	= a1_riscv_get_boot_addr,
};

static int a1_riscv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a1_riscv *ar;
	struct rproc *rproc;
	const char *fw_name = NULL;
	int irq, ret;

	of_property_read_string(dev->of_node, "firmware-name", &fw_name);

	rproc = devm_rproc_alloc(dev, dev_name(dev), &a1_riscv_ops, fw_name,
				 sizeof(*ar));
	if (!rproc)
		return -ENOMEM;

	rproc->auto_boot = false;
	ar = rproc->priv;
	ar->rproc = rproc;
	ar->dev = dev;
	platform_set_drvdata(pdev, rproc);

	ar->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ar->base))
		return PTR_ERR(ar->base);

	ar->ccu = syscon_regmap_lookup_by_phandle(dev->of_node, "ingenic,ccu");
	if (IS_ERR(ar->ccu))
		return dev_err_probe(dev, PTR_ERR(ar->ccu), "no core control unit\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ar->irq = irq;
	irq_set_status_flags(irq, IRQ_NOAUTOEN);

	/* The core must not run before the host has loaded a firmware */
	a1_riscv_hold(ar);

	ret = devm_request_threaded_irq(dev, irq, a1_riscv_irq,
					a1_riscv_irq_thread, 0, dev_name(dev), ar);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the mailbox irq\n");

	ret = devm_rproc_add(dev, rproc);
	if (ret)
		return ret;

	debugfs_create_x32("to_host", 0444, rproc->dbg_dir, &ar->to_host);
	debugfs_create_ulong("irqs", 0444, rproc->dbg_dir, &ar->irqs);

	return 0;
}

static const struct of_device_id a1_riscv_of_match[] = {
	{ .compatible = "ingenic,a1-riscv" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, a1_riscv_of_match);

static struct platform_driver a1_riscv_driver = {
	.probe = a1_riscv_probe,
	.driver = {
		.name = "ingenic-a1-riscv",
		.of_match_table = a1_riscv_of_match,
	},
};
module_platform_driver(a1_riscv_driver);

MODULE_DESCRIPTION("Ingenic A1 RISC-V coprocessor remoteproc driver");
MODULE_LICENSE("GPL");
