// SPDX-License-Identifier: GPL-2.0-only
/*
 * Ingenic RISC-V coprocessor remoteproc driver
 *
 * The camera SoCs of the T and A series have a small RISC-V core beside the
 * XBurst cores. There are three designs. The A1, T40 and T41 core is an
 * RV32IM with a data cache: it runs from system memory, starts at the entry
 * register and is held in reset by a bit of the XBurst2 core control unit.
 * The Victory0 core of the T23, T32 and T33 also runs from system memory
 * (the T32 and T33 from SRAM as well), starts at the vector base in the
 * entry register plus 0x80 and is held by a bit of its own control unit. The
 * T31's core is smaller and has a control page of its own.
 *
 * The control units have a mailbox register in each direction, a timer and,
 * but for the T31's, the memory attributes of the ranges the core may use.
 * A boot loader may have started the core already: the driver then attaches
 * to it.
 *
 * The T31 core needs more care. It traps on every fence, its byte and half
 * word stores clear the rest of the word, and the SoC hangs if the core runs
 * from DDR or spins, or if the CPU waits in its idle loop while the core
 * touches memory: the firmware must sit in the core's 16 KiB of SRAM and
 * sleep in wfi, and the driver keeps the CPU out of the idle loop while the
 * core runs (a workaround: the register difference behind it is not found).
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/dev_printk.h>
#include <linux/device.h>
#include <linux/elf.h>
#include <linux/err.h>
#include <linux/firmware.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/workqueue.h>

#include "remoteproc_internal.h"

#define CCSR			0x00
#define CCSR_BUS_MASK		BIT(1)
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
#define CCSR_RUNNING		BIT(4)
#define PMA_ADR(n)		(0x40 + (n) * 4)
#define PMA_CFG(n)		(0x60 + (n) * 4)
#define MAX_VQS			4

/*
 * The T31's core is another design with its own control page: its registers
 * hold the enable, the reset (1 holds the core), where the core boots, and
 * a mailbox the host sets and either side clears.
 */
#define T31_ENABLE		0x04
#define T31_RESET		0x08
#define T31_BOOT		0x0c
#define T31_MBOX		0x10
#define T31_MBOX_CLR		0x14

/* CPM operating parameter register (T31) */
#define OPCR_IDLE		BIT(31)

/* The core runs with the bit clear: in the XBurst2 CCU on the A1 ... */
#define CCU_CFCR		0xfe0
/* ... in the control unit itself on the T32 */
#define T32_HOLD		0xf0
#define HOLD_STOP		BIT(31)

/* The firmware keeps its vector table at the load address, reset code at +0x80 */
#define RESET_VECTOR_OFFSET	0x80

/*
 * The attribute ranges the vendor firmware runs with. A1: the first two
 * cover the 0x04000000-0x05ffffff window, the third everything up to 512 MiB;
 * the hardware reset value of CFG1 differs from the one set here in bit 8.
 * T32: the boot loader's own table.
 */
static const u32 a1_pma_adr[] = { 0x04000000, 0x05ffffff, 0x1fffffff, 0 };
static const u32 a1_pma_cfg[] = { 0x1f01, 0x2f03, 0x1f01, 0x1e01 };
static const u32 t32_pma_adr[] = { 0, 0, 0, 0, 0x00ff307f, 0x003fffff,
				   0x05ffffff, 0x0fffffff };
static const u32 t32_pma_cfg[] = { 7, 7, 7, 7, 0x1f, 0x1b, 0x1f, 0x3f };

struct ingenic_riscv_data {
	bool hold_in_ccu;
	bool zero_riscy;
	/* the core resets to its vector base + 0x80 and CRER holds the base */
	bool reset_at_80;
	u32 ccsr_init;
	unsigned int num_pma;
	const u32 *pma_adr;
	const u32 *pma_cfg;
};

static const struct ingenic_riscv_data a1_data = {
	.hold_in_ccu = true,
	.ccsr_init = 0x43,
	.num_pma = ARRAY_SIZE(a1_pma_adr),
	.pma_adr = a1_pma_adr,
	.pma_cfg = a1_pma_cfg,
};

static const struct ingenic_riscv_data t31_data = {
	.zero_riscy = true,
	.reset_at_80 = true,
};

/* The T23 and T33 cores are the T32's: the same block and start sequence */
static const struct ingenic_riscv_data t23_data = {
	.reset_at_80 = true,
	.ccsr_init = 0x23,
};

/* The T40's and T41's core is the A1's, and the T41's runs from power-on */
static const u32 t41_pma_cfg[] = { 0x1e01, 0x2f03, 0x1f01, 0x1e01 };

static const struct ingenic_riscv_data t41_data = {
	.hold_in_ccu = true,
	.ccsr_init = 0x43,
	.num_pma = ARRAY_SIZE(a1_pma_adr),
	.pma_adr = a1_pma_adr,
	.pma_cfg = t41_pma_cfg,
};

static const struct ingenic_riscv_data t32_data = {
	.reset_at_80 = true,
	.ccsr_init = 0x23,
	.num_pma = ARRAY_SIZE(t32_pma_adr),
	.pma_adr = t32_pma_adr,
	.pma_cfg = t32_pma_cfg,
};

struct ingenic_riscv {
	const struct ingenic_riscv_data *data;
	struct rproc *rproc;
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct regmap *ccu;
	struct regmap *opcr;
	struct rproc_mem_entry *fw_mem;
	struct rproc_mem_entry *rsc_mem;
	int irq;
	u32 to_host;
	unsigned long irqs;
	ktime_t busy_until;
	struct hrtimer poll_timer;
	struct work_struct poll_work;
};

static void ingenic_riscv_set_hold(struct ingenic_riscv *ar, bool hold)
{
	if (ar->data->zero_riscy)
		writel(hold, ar->base + T31_RESET);
	else if (ar->data->hold_in_ccu)
		/* the T41 reads the bit back as clear while it holds: always write */
		regmap_update_bits_base(ar->ccu, CCU_CFCR, HOLD_STOP,
					hold ? HOLD_STOP : 0, NULL, false, true);
	else
		writel((readl(ar->base + T32_HOLD) & ~HOLD_STOP) |
		       (hold ? HOLD_STOP : 0), ar->base + T32_HOLD);
}

static bool ingenic_riscv_is_held(struct ingenic_riscv *ar)
{
	unsigned int val;

	if (ar->data->zero_riscy)
		return readl(ar->base + T31_RESET) & 1;

	if (ar->data->hold_in_ccu)
		regmap_read(ar->ccu, CCU_CFCR, &val);
	else
		val = readl(ar->base + T32_HOLD);

	return val & HOLD_STOP;
}

/*
 * The firmware's to-host word reaches the host as an interrupt, or, where
 * the devicetree gives none, by polling it. A core that is quiet is looked
 * at every poll_idle_us; for BUSY_NS after a kick or a message from the
 * core, every POLL_FAST_NS, which is the latency of a round trip.
 */
#define POLL_FAST_NS		(200 * NSEC_PER_USEC)
#define BUSY_NS			(10 * NSEC_PER_MSEC)

static unsigned int poll_idle_us = 4000;
module_param(poll_idle_us, uint, 0644);
MODULE_PARM_DESC(poll_idle_us, "Period of the mailbox poll of an idle core, in microseconds");

static void ingenic_riscv_vq_all(struct ingenic_riscv *ar)
{
	int id;

	for (id = 0; id < MAX_VQS; id++)
		if (rproc_vq_interrupt(ar->rproc, id) == IRQ_HANDLED)
			ar->busy_until = ktime_add_ns(ktime_get(), BUSY_NS);
}

static enum hrtimer_restart ingenic_riscv_poll(struct hrtimer *timer)
{
	struct ingenic_riscv *ar = container_of(timer, struct ingenic_riscv,
						poll_timer);
	u32 val = 1;

	/* the T31's core has no to-host word: look at the virtqueues */
	if (!ar->data->zero_riscy) {
		val = readl(ar->base + TO_HOST);
		if (val)
			writel(0, ar->base + TO_HOST);
	}

	if (val) {
		ar->to_host = val;
		ar->irqs++;
		if (ar->rproc->table_ptr)
			schedule_work(&ar->poll_work);
	}

	hrtimer_forward_now(timer, ktime_get() < ar->busy_until ?
			    ns_to_ktime(POLL_FAST_NS) :
			    ns_to_ktime((u64)poll_idle_us * NSEC_PER_USEC));
	return HRTIMER_RESTART;
}

static void ingenic_riscv_poll_work(struct work_struct *work)
{
	struct ingenic_riscv *ar = container_of(work, struct ingenic_riscv,
						poll_work);

	ingenic_riscv_vq_all(ar);
}

/*
 * The T31 SoC corrupts the data the core and the host share and then hangs
 * when the CPU executes WAIT in its idle loop while the core runs, unless
 * bit 31 of the CPM's OPCR (OPCR_IDLE in the vendor kernel) is set. The vendor
 * boot loader sets it before it releases the core and the core's stop code
 * clears it, so do the same. What the bit changes in the SoC is not
 * documented.
 */
static void ingenic_riscv_cpu_idle(struct ingenic_riscv *ar, bool run)
{
	if (ar->opcr)
		regmap_update_bits(ar->opcr, 0, OPCR_IDLE, run ? OPCR_IDLE : 0);
}

static void ingenic_riscv_notify_on(struct ingenic_riscv *ar)
{
	if (ar->irq > 0)
		enable_irq(ar->irq);
	else
		hrtimer_start(&ar->poll_timer, ns_to_ktime(POLL_FAST_NS),
			      HRTIMER_MODE_REL);
}

static void ingenic_riscv_notify_off(struct ingenic_riscv *ar)
{
	if (ar->irq > 0) {
		disable_irq(ar->irq);
	} else {
		hrtimer_cancel(&ar->poll_timer);
		cancel_work_sync(&ar->poll_work);
	}
}

static int ingenic_riscv_mem_release(struct rproc *rproc,
				struct rproc_mem_entry *mem)
{
	iounmap(mem->va);
	return 0;
}

static int ingenic_riscv_prepare(struct rproc *rproc)
{
	struct ingenic_riscv *ar = rproc->priv;
	struct device *dev = ar->dev;
	struct device_node *np = dev->of_node;
	struct of_phandle_iterator it;
	struct rproc_mem_entry *mem;
	struct reserved_mem *rmem;
	const char *rname;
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
					   ingenic_riscv_mem_release, "%s",
					   it.node->name);
		if (!mem) {
			iounmap(va);
			of_node_put(it.node);
			return -ENOMEM;
		}
		mem->is_iomem = true;
		mem->of_resm_idx = idx++;

		rproc_add_carveout(rproc, mem);

		/* the table of a core that runs already has its own region */
		if (!of_property_read_string_index(np, "memory-region-names",
						   idx - 1, &rname) &&
		    !strcmp(rname, "rsc-table")) {
			ar->rsc_mem = mem;
		} else if (first) {
			ar->fw_mem = mem;
			first = 0;
		}
	}

	return 0;
}

static int ingenic_riscv_unprepare(struct rproc *rproc)
{
	struct ingenic_riscv *ar = rproc->priv;

	ar->fw_mem = NULL;
	ar->rsc_mem = NULL;
	return 0;
}

static bool ingenic_riscv_is_elf(const struct firmware *fw)
{
	return fw->size >= SELFMAG && !memcmp(fw->data, ELFMAG, SELFMAG);
}

static int ingenic_riscv_sanity_check(struct rproc *rproc, const struct firmware *fw)
{
	if (!ingenic_riscv_is_elf(fw))
		return 0;

	return rproc_elf_sanity_check(rproc, fw);
}

static int ingenic_riscv_parse_fw(struct rproc *rproc, const struct firmware *fw)
{
	if (!ingenic_riscv_is_elf(fw))
		return 0;

	return rproc_elf_load_rsc_table(rproc, fw);
}

static struct resource_table *
ingenic_riscv_find_loaded_rsc_table(struct rproc *rproc, const struct firmware *fw)
{
	if (!ingenic_riscv_is_elf(fw))
		return NULL;

	return rproc_elf_find_loaded_rsc_table(rproc, fw);
}

static int ingenic_riscv_load(struct rproc *rproc, const struct firmware *fw)
{
	struct ingenic_riscv *ar = rproc->priv;
	struct rproc_mem_entry *mem = ar->fw_mem;

	if (!mem) {
		dev_err(ar->dev, "no firmware memory\n");
		return -EINVAL;
	}

	if (ingenic_riscv_is_elf(fw)) {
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

static u64 ingenic_riscv_get_boot_addr(struct rproc *rproc,
				  const struct firmware *fw)
{
	struct ingenic_riscv *ar = rproc->priv;

	if (ingenic_riscv_is_elf(fw))
		return rproc_elf_get_boot_addr(rproc, fw);

	return ar->fw_mem->da + RESET_VECTOR_OFFSET;
}

/*
 * What goes in the entry register: most cores reset to where it says, the
 * T23, T31, T32 and T33 ones to its vector base (it is only read down to
 * 256 bytes) plus 0x80, as on zero-riscy, so the firmware's entry point
 * is the base + 0x80.
 */
static u32 ingenic_riscv_boot_reg(struct ingenic_riscv *ar, u64 entry)
{
	if (!ar->data->reset_at_80)
		return entry;

	if ((entry & 0xff) != RESET_VECTOR_OFFSET)
		dev_warn(ar->dev,
			 "entry 0x%llx is not at its vector base + 0x80: the core starts at 0x%llx\n",
			 entry, (entry & ~0xffULL) + RESET_VECTOR_OFFSET);

	return entry - RESET_VECTOR_OFFSET;
}

static int ingenic_riscv_start_t31(struct ingenic_riscv *ar, u64 bootaddr)
{
	ingenic_riscv_set_hold(ar, true);

	writel(1, ar->base + T31_ENABLE);
	writel(ingenic_riscv_boot_reg(ar, bootaddr), ar->base + T31_BOOT);
	writel(0, ar->base + T31_MBOX);
	writel(1, ar->base + T31_MBOX_CLR);

	ingenic_riscv_cpu_idle(ar, true);
	ingenic_riscv_set_hold(ar, false);
	ingenic_riscv_notify_on(ar);

	return 0;
}

static int ingenic_riscv_start(struct rproc *rproc)
{
	struct ingenic_riscv *ar = rproc->priv;
	int i;

	if (ar->data->zero_riscy)
		return ingenic_riscv_start_t31(ar, rproc->bootaddr);

	ingenic_riscv_set_hold(ar, true);

	writel(ar->data->ccsr_init, ar->base + CCSR);
	writel(ingenic_riscv_boot_reg(ar, rproc->bootaddr), ar->base + CRER);
	writel(0, ar->base + FROM_HOST);
	writel(0, ar->base + TO_HOST);
	writel(0, ar->base + INTC_MASK_L);
	writel(0, ar->base + INTC_MASK_H);
	writel(0, ar->base + TIME_L);
	writel(0, ar->base + TIME_H);
	writel(~0, ar->base + TIME_CMP_L);
	writel(~0, ar->base + TIME_CMP_H);
	for (i = 0; i < ar->data->num_pma; i++) {
		writel(ar->data->pma_cfg[i], ar->base + PMA_CFG(i));
		writel(ar->data->pma_adr[i], ar->base + PMA_ADR(i));
	}

	ingenic_riscv_set_hold(ar, false);

	/* what the last run left in the mailboxes, before the irq is armed */
	writel(0, ar->base + FROM_HOST);
	writel(0, ar->base + TO_HOST);
	ingenic_riscv_notify_on(ar);

	return 0;
}

/*
 * Holding the core while it is busy on the bus, in a cache write-back for
 * one, has locked up the whole SoC: let it go to sleep first.
 */
static void ingenic_riscv_halt(struct ingenic_riscv *ar)
{
	u32 val;
	int ret;

	if (!ar->data->zero_riscy) {
		/* cut the core off the bus first, as the vendor boot loaders do */
		if (ar->data->hold_in_ccu)
			writel(readl(ar->base + CCSR) & ~CCSR_BUS_MASK,
			       ar->base + CCSR);

		ret = readl_poll_timeout(ar->base + CCSR, val,
					 (val & (CCSR_BUS_IDLE | CCSR_SLEEP)) ==
					 (CCSR_BUS_IDLE | CCSR_SLEEP), 100,
					 100000);
		if (ret)
			dev_warn(ar->dev,
				 "core still busy, holding it anyway\n");
	}

	ingenic_riscv_set_hold(ar, true);
}

static int ingenic_riscv_stop(struct rproc *rproc)
{
	struct ingenic_riscv *ar = rproc->priv;

	/*
	 * A to-host write still pending when the core is held leaves its level
	 * interrupt asserted: keep it masked until the next start clears it.
	 */
	ingenic_riscv_notify_off(ar);
	ingenic_riscv_halt(ar);
	ingenic_riscv_cpu_idle(ar, false);

	return 0;
}

static int ingenic_riscv_attach(struct rproc *rproc)
{
	struct ingenic_riscv *ar = rproc->priv;

	/* the boot loader's firmware may have left a to-host word behind */
	if (!ar->data->zero_riscy)
		writel(0, ar->base + TO_HOST);
	ingenic_riscv_cpu_idle(ar, true);
	ingenic_riscv_notify_on(ar);

	return 0;
}

static int ingenic_riscv_detach(struct rproc *rproc)
{
	struct ingenic_riscv *ar = rproc->priv;

	ingenic_riscv_notify_off(ar);
	ingenic_riscv_cpu_idle(ar, false);

	return 0;
}

static struct resource_table *ingenic_riscv_get_loaded_rsc_table(struct rproc *rproc,
							    size_t *size)
{
	struct ingenic_riscv *ar = rproc->priv;

	if (!ar->rsc_mem)
		return NULL;

	*size = ar->rsc_mem->len;
	return ar->rsc_mem->va;
}

static void ingenic_riscv_kick(struct rproc *rproc, int vqid)
{
	struct ingenic_riscv *ar = rproc->priv;

	if (ar->data->zero_riscy)
		writel(1, ar->base + T31_MBOX);
	else
		writel(vqid, ar->base + FROM_HOST);

	/* the answer comes soon: look for it often, from now */
	if (ar->irq <= 0) {
		ar->busy_until = ktime_add_ns(ktime_get(), BUSY_NS);
		hrtimer_start(&ar->poll_timer, ns_to_ktime(POLL_FAST_NS),
			      HRTIMER_MODE_REL);
	}
}

static irqreturn_t ingenic_riscv_irq(int irq, void *data)
{
	struct ingenic_riscv *ar = data;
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
static irqreturn_t ingenic_riscv_irq_thread(int irq, void *data)
{
	struct ingenic_riscv *ar = data;

	ingenic_riscv_vq_all(ar);

	return IRQ_HANDLED;
}

static const struct rproc_ops ingenic_riscv_ops = {
	.prepare	= ingenic_riscv_prepare,
	.unprepare	= ingenic_riscv_unprepare,
	.start		= ingenic_riscv_start,
	.stop		= ingenic_riscv_stop,
	.kick		= ingenic_riscv_kick,
	.attach		= ingenic_riscv_attach,
	.detach		= ingenic_riscv_detach,
	.get_loaded_rsc_table = ingenic_riscv_get_loaded_rsc_table,
	.sanity_check	= ingenic_riscv_sanity_check,
	.parse_fw	= ingenic_riscv_parse_fw,
	.find_loaded_rsc_table = ingenic_riscv_find_loaded_rsc_table,
	.load		= ingenic_riscv_load,
	.get_boot_addr	= ingenic_riscv_get_boot_addr,
};

static int ingenic_riscv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ingenic_riscv *ar;
	struct rproc *rproc;
	const char *fw_name = NULL;
	int irq, ret;

	of_property_read_string(dev->of_node, "firmware-name", &fw_name);

	rproc = devm_rproc_alloc(dev, dev_name(dev), &ingenic_riscv_ops, fw_name,
				 sizeof(*ar));
	if (!rproc)
		return -ENOMEM;

	rproc->auto_boot = false;
	ar = rproc->priv;
	ar->data = of_device_get_match_data(dev);
	ar->rproc = rproc;
	ar->dev = dev;
	platform_set_drvdata(pdev, rproc);

	ar->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ar->base))
		return PTR_ERR(ar->base);

	if (ar->data->hold_in_ccu) {
		ar->ccu = syscon_regmap_lookup_by_phandle(dev->of_node,
							  "ingenic,ccu");
		if (IS_ERR(ar->ccu))
			return dev_err_probe(dev, PTR_ERR(ar->ccu),
					     "no core control unit\n");
	}

	if (ar->data->zero_riscy) {
		ar->opcr = syscon_regmap_lookup_by_phandle(dev->of_node,
							   "ingenic,opcr");
		if (IS_ERR(ar->opcr))
			return dev_err_probe(dev, PTR_ERR(ar->opcr),
					     "no CPM operating parameter register\n");
	}

	ar->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(ar->clk))
		return dev_err_probe(dev, PTR_ERR(ar->clk), "no core clock\n");

	hrtimer_setup(&ar->poll_timer, ingenic_riscv_poll, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_WORK(&ar->poll_work, ingenic_riscv_poll_work);

	irq = platform_get_irq_optional(pdev, 0);
	if (irq == -EPROBE_DEFER)
		return irq;
	if (irq > 0)
		irq_set_status_flags(irq, IRQ_NOAUTOEN);
	ar->irq = irq;

	/*
	 * A core the boot loader has released runs its own firmware, which the
	 * devicetree says by naming the memory of its resource table: attach
	 * to it. Any other core must not run before the host has loaded some.
	 */
	if (!ingenic_riscv_is_held(ar) &&
	    of_property_match_string(dev->of_node, "memory-region-names",
				     "rsc-table") >= 0)
		rproc->state = RPROC_DETACHED;
	else if (ingenic_riscv_is_held(ar))
		ingenic_riscv_set_hold(ar, true);
	else
		ingenic_riscv_halt(ar);

	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, ingenic_riscv_irq,
						ingenic_riscv_irq_thread, 0,
						dev_name(dev), ar);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot request the mailbox irq\n");
	}

	ret = devm_rproc_add(dev, rproc);
	if (ret)
		return ret;

	debugfs_create_x32("to_host", 0444, rproc->dbg_dir, &ar->to_host);
	debugfs_create_ulong("irqs", 0444, rproc->dbg_dir, &ar->irqs);

	return 0;
}

static const struct of_device_id ingenic_riscv_of_match[] = {
	{ .compatible = "ingenic,a1-riscv", .data = &a1_data },
	{ .compatible = "ingenic,t23-riscv", .data = &t23_data },
	{ .compatible = "ingenic,t31-riscv", .data = &t31_data },
	{ .compatible = "ingenic,t32-riscv", .data = &t32_data },
	{ .compatible = "ingenic,t40-riscv", .data = &t41_data },
	{ .compatible = "ingenic,t41-riscv", .data = &t41_data },
	{ .compatible = "ingenic,t33-riscv", .data = &t32_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ingenic_riscv_of_match);

static struct platform_driver ingenic_riscv_driver = {
	.probe = ingenic_riscv_probe,
	.driver = {
		.name = "ingenic-riscv",
		.of_match_table = ingenic_riscv_of_match,
	},
};
module_platform_driver(ingenic_riscv_driver);

MODULE_DESCRIPTION("Ingenic RISC-V coprocessor remoteproc driver");
MODULE_LICENSE("GPL");
