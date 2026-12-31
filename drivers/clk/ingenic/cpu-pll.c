// SPDX-License-Identifier: GPL-2.0
/*
 * Changing the rate of the PLL the CPU runs from
 *
 * A notifier on that PLL parks the CPU on another one before the change, never
 * faster than it was, and puts it back afterwards. The CPU divider's set_rate
 * then applies the new rate.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/notifier.h>
#include <linux/printk.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#include "cgu.h"

static struct clk_hw *cpu_pll_hw(struct ingenic_cgu *cgu, unsigned int idx)
{
	return __clk_get_hw(cgu->clocks.clks[idx]);
}

/*
 * Settings for PLLs that give EXCLK * M / (N * OD) from a 24 MHz EXCLK, in
 * rising order: a request takes the highest rate not above it.
 */
static const struct {
	u16 mhz, m;
	u8 n, od;
} cpu_pll_rates[] = {
	{  600,  75, 1, 3 }, {  750, 125, 1, 4 }, {  864,  72, 1, 2 },
	{  900,  75, 1, 2 }, {  912,  76, 1, 2 }, {  936, 234, 3, 2 },
	{  950, 475, 3, 4 }, { 1000, 125, 1, 3 }, { 1008,  84, 1, 2 },
	{ 1104,  92, 1, 2 }, { 1188, 297, 3, 2 }, { 1200, 100, 1, 2 },
	{ 1392, 116, 1, 2 }, { 1400, 350, 3, 2 }, { 1404, 117, 1, 2 },
	{ 1500, 125, 1, 2 }, { 1512, 126, 1, 2 },
};

void ingenic_cgu_cpu_pll_calc_m_n_od(const struct ingenic_cgu_pll_info *pll_info,
				     unsigned long rate,
				     unsigned long parent_rate,
				     unsigned int *m, unsigned int *n,
				     unsigned int *od)
{
	unsigned int i;

	for (i = ARRAY_SIZE(cpu_pll_rates) - 1; i; i--)
		if (cpu_pll_rates[i].mhz * HZ_PER_MHZ <= rate)
			break;

	*m = cpu_pll_rates[i].m;
	*n = cpu_pll_rates[i].n;
	*od = cpu_pll_rates[i].od;
}

unsigned long ingenic_cgu_cpu_pll_park_rate(struct ingenic_cgu *cgu)
{
	return clk_hw_get_rate(cpu_pll_hw(cgu, cgu->cpu_pll->park));
}

/* the clock the mux of clock @idx selects according to the hardware */
static int cpu_pll_mux_parent(struct ingenic_cgu *cgu, unsigned int idx)
{
	const struct ingenic_cgu_clk_info *info = &cgu->clock_info[idx];
	u32 reg = readl(cgu->base + info->mux.reg);

	return info->parents[(reg >> info->mux.shift) &
			     GENMASK(info->mux.bits - 1, 0)];
}

static int cpu_pll_set_mux(struct ingenic_cgu *cgu, int parent)
{
	const struct ingenic_cgu_clk_info *info;
	u32 reg, mask;
	unsigned int i;

	info = &cgu->clock_info[cgu->cpu_pll->mux];
	for (i = 0; info->parents[i] != parent; i++)
		;

	mask = GENMASK(info->mux.bits - 1, 0) << info->mux.shift;
	reg = readl(cgu->base + info->mux.reg) & ~mask;
	writel(reg | i << info->mux.shift, cgu->base + info->mux.reg);

	if (!cgu->cpu_pll->mux_stable)
		return 0;

	/* the PLL just left must not be touched before the switch is done */
	return readl_poll_timeout_atomic(cgu->base + cgu->cpu_pll->status_reg,
					 reg, (reg & cgu->cpu_pll->mux_stable) ==
						cgu->cpu_pll->mux_stable,
					 0, 100);
}

static bool cpu_pll_in_use(struct ingenic_cgu *cgu)
{
	return cpu_pll_mux_parent(cgu, cgu->cpu_pll->mux) == cgu->cpu_pll->sclk &&
	       cpu_pll_mux_parent(cgu, cgu->cpu_pll->sclk) == cgu->cpu_pll->pll;
}

static unsigned int cpu_pll_cur_div(struct ingenic_cgu *cgu)
{
	const struct ingenic_cgu_clk_info *info;

	info = &cgu->clock_info[cgu->cpu_pll->cpu];

	return ((readl(cgu->base + info->div.reg) >> info->div.shift) &
		GENMASK(info->div.bits - 1, 0)) + 1;
}

/*
 * Run the CPU from @parent at @div, which gives @rate. Divider and mux are
 * separate writes, ordered so that the CPU never runs faster than at the old or
 * the new setting: a larger divider goes in before the mux, a smaller one after
 * it. The caller holds cgu->lock.
 */
static int cpu_pll_move(struct ingenic_cgu *cgu, int parent, unsigned int div,
			unsigned long rate)
{
	const struct ingenic_cgu_clk_info *info;
	unsigned int cur = cpu_pll_cur_div(cgu);
	int fdiv, ret = 0;

	info = &cgu->clock_info[cgu->cpu_pll->cpu];
	fdiv = ingenic_clk_follower_div(info, div, rate);
	if (fdiv < 0)
		return fdiv;

	if (div <= cur)
		ret = cpu_pll_set_mux(cgu, parent);

	if (!ret)
		ret = ingenic_clk_write_div(cgu, info, div - 1, fdiv);

	if (div > cur && !ret)
		ret = cpu_pll_set_mux(cgu, parent);

	return ret;
}

static unsigned int cpu_pll_max_div(struct ingenic_cgu *cgu)
{
	const struct ingenic_cgu_clk_info *info;
	unsigned int div = 1;

	info = &cgu->clock_info[cgu->cpu_pll->cpu];
	while (div < 1U << info->div.bits &&
	       ingenic_clk_follower_div(info, div + 1, 0) >= 0)
		div++;

	return div;
}

/* move the CPU off its PLL, which is about to run at @new_pll_rate */
static int cpu_pll_park(struct ingenic_cgu *cgu, unsigned long new_pll_rate)
{
	unsigned long flags, park_rate, rate;
	unsigned int div, max;
	int ret;

	if (!cpu_pll_in_use(cgu))
		return 0;

	park_rate = ingenic_cgu_cpu_pll_park_rate(cgu);
	rate = clk_hw_get_rate(cpu_pll_hw(cgu, cgu->cpu_pll->cpu));
	if (!rate)
		return -EINVAL;

	max = cpu_pll_max_div(cgu);
	div = DIV_ROUND_UP(park_rate, rate);
	if (div > max || DIV_ROUND_UP(new_pll_rate, rate) > max)
		return -EINVAL;

	spin_lock_irqsave(&cgu->lock, flags);
	cgu->parked_div = cpu_pll_cur_div(cgu);
	cgu->parked_rate = rate;
	cgu->cpu_parked = true;
	ret = cpu_pll_move(cgu, cgu->cpu_pll->park, div,
			   DIV_ROUND_UP(park_rate, div));
	spin_unlock_irqrestore(&cgu->lock, flags);

	return ret;
}

/*
 * Put a parked CPU back on its PLL as it was: the change did not happen. The
 * caller holds cgu->lock.
 */
void ingenic_cgu_cpu_pll_restore(struct ingenic_cgu *cgu)
{
	if (!cgu->cpu_parked)
		return;

	if (cpu_pll_move(cgu, cgu->cpu_pll->sclk, cgu->parked_div,
			 cgu->parked_rate))
		pr_err("ingenic-cgu: cannot restore the CPU clock\n");
	else
		cgu->cpu_parked = false;
}

/*
 * Put a parked CPU back on its PLL, now running at @pll_rate, no faster than it
 * was before.
 */
static void cpu_pll_unpark(struct ingenic_cgu *cgu, unsigned long pll_rate)
{
	unsigned long flags;
	unsigned int div;

	spin_lock_irqsave(&cgu->lock, flags);
	if (cgu->cpu_parked) {
		div = DIV_ROUND_UP(pll_rate, cgu->parked_rate);
		if (cpu_pll_move(cgu, cgu->cpu_pll->sclk, div,
				 DIV_ROUND_UP(pll_rate, div)))
			pr_err("ingenic-cgu: cannot set the CPU clock\n");
		else
			cgu->cpu_parked = false;
	}
	spin_unlock_irqrestore(&cgu->lock, flags);
}

static unsigned int cpu_pll_exact_div(unsigned long parent_rate,
				      unsigned long rate, unsigned int max)
{
	unsigned int div = DIV_ROUND_UP(parent_rate, rate);

	if (!div || div > max || DIV_ROUND_UP(parent_rate, div) != rate)
		return 0;

	return div;
}

/*
 * Whether @parent is fed by the CPU PLL while that is away from the boot rate.
 * A clock put on it then would keep it there.
 */
bool ingenic_cgu_cpu_pll_moved(struct ingenic_cgu *cgu, int parent)
{
	const struct ingenic_cgu_cpu_pll *desc = cgu->cpu_pll;

	return desc && (parent == desc->sclk || parent == desc->pll) &&
	       clk_hw_get_rate(cpu_pll_hw(cgu, desc->pll)) != cgu->pll_boot_rate;
}

/*
 * The first clock other than the CPU's that runs from the CPU PLL, or NULL;
 * with @prepared_only, of those in use.
 */
static const char *cpu_pll_shared(struct ingenic_cgu *cgu, bool prepared_only)
{
	const struct ingenic_cgu_cpu_pll *desc = cgu->cpu_pll;
	unsigned int i;

	for (i = 0; i < cgu->clocks.clk_num; i++) {
		int parent;

		if (!(cgu->clock_info[i].type & CGU_CLK_MUX) ||
		    i == desc->mux || i == desc->sclk)
			continue;

		parent = cpu_pll_mux_parent(cgu, i);
		if ((parent == desc->sclk || parent == desc->pll) &&
		    (!prepared_only || clk_hw_is_prepared(cpu_pll_hw(cgu, i))))
			return cgu->clock_info[i].name;
	}

	return NULL;
}

/*
 * The CPU divider asks its PLL for another rate only if it has to: not while
 * the current or the boot PLL rate divides to the requested one, and never
 * while another clock in use runs from it. Returns false if the divider is to
 * treat the request as usual.
 */
bool ingenic_cgu_cpu_pll_determine_rate(struct ingenic_cgu *cgu,
					struct clk_rate_request *req)
{
	unsigned long parent_rate = req->best_parent_rate;
	unsigned int div, max;

	/* left on the parking PLL: no rate change can be made any more */
	if (cgu->cpu_parked) {
		req->rate = clk_hw_get_rate(cpu_pll_hw(cgu, cgu->cpu_pll->cpu));
		return true;
	}

	if (!req->rate || !cpu_pll_in_use(cgu))
		return false;

	max = cpu_pll_max_div(cgu);
	div = cpu_pll_exact_div(parent_rate, req->rate, max);
	if (!div) {
		if (cpu_pll_shared(cgu, true))
			return false;

		div = cpu_pll_exact_div(cgu->pll_boot_rate, req->rate, max);
		if (div) {
			parent_rate = cgu->pll_boot_rate;
		} else if (clk_hw_round_rate(cpu_pll_hw(cgu, cgu->cpu_pll->pll),
					     req->rate) == req->rate) {
			parent_rate = req->rate;
			div = 1;
		}
	}

	if (!div)
		return false;

	req->best_parent_rate = parent_rate;
	req->rate = DIV_ROUND_UP(parent_rate, div);

	return true;
}

/*
 * May the CPU divider be written for @rate with its parent at @parent_rate?
 * clk_change_rate() calls set_rate even when the PLL did not reach the rate the
 * CPU rate was chosen for. The divider then has to stay as restored.
 */
bool ingenic_cgu_cpu_pll_can_divide(struct ingenic_cgu *cgu,
				    unsigned long parent_rate,
				    unsigned long rate)
{
	if (cgu->cpu_parked)
		return false;

	return cpu_pll_exact_div(parent_rate, rate, cpu_pll_max_div(cgu));
}

static int cpu_pll_notify(struct notifier_block *nb, unsigned long action,
			  void *data)
{
	struct ingenic_cgu *cgu = container_of(nb, struct ingenic_cgu,
					       cpu_pll_nb);
	struct clk_notifier_data *ndata = data;
	unsigned long flags;
	const char *name;
	int ret = 0;

	switch (action) {
	case PRE_RATE_CHANGE:
		/*
		 * A clock that is off counts too: it would find the PLL at
		 * another rate once enabled, and keep it there.
		 */
		name = cpu_pll_shared(cgu, false);
		if (name) {
			pr_warn_once("ingenic-cgu: '%s' runs from the CPU PLL, not changing it\n",
				     name);
			ret = -EBUSY;
		} else {
			ret = cpu_pll_park(cgu, ndata->new_rate);
		}
		break;
	case POST_RATE_CHANGE:
		cpu_pll_unpark(cgu, ndata->new_rate);
		break;
	case ABORT_RATE_CHANGE:
		spin_lock_irqsave(&cgu->lock, flags);
		ingenic_cgu_cpu_pll_restore(cgu);
		spin_unlock_irqrestore(&cgu->lock, flags);
		break;
	}

	return notifier_from_errno(ret);
}

/**
 * ingenic_cgu_register_cpu_pll() - let the CPU clock change its PLL
 * @cgu: the CGU, with its clocks registered
 * @desc: the CPU clock path
 *
 * Does nothing if the boot loader does not run the CPU from @desc->pll: the CPU
 * rate is then changed with its divider only. The CPU clock has to have
 * CLK_SET_RATE_PARENT set.
 */
void __init ingenic_cgu_register_cpu_pll(struct ingenic_cgu *cgu,
					 const struct ingenic_cgu_cpu_pll *desc)
{
	const struct ingenic_cgu_pll_info *info;
	int err;

	cgu->cpu_pll = desc;
	if (!cpu_pll_in_use(cgu))
		goto disable;

	cgu->pll_boot_rate = clk_get_rate(cgu->clocks.clks[desc->pll]);

	info = &cgu->clock_info[desc->pll].pll;
	cgu->pll_boot_ctl = readl(cgu->base + info->reg);
	if (info->frac_bits)
		cgu->pll_boot_frac = readl(cgu->base + info->frac_reg);

	/* a CPU that left the boot rate has to be able to get back to it */
	if (clk_round_rate(cgu->clocks.clks[desc->pll], cgu->pll_boot_rate) !=
	    cgu->pll_boot_rate)
		goto disable;

	err = clk_prepare_enable(cgu->clocks.clks[desc->park]);
	if (err)
		goto fail;

	cgu->cpu_pll_nb.notifier_call = cpu_pll_notify;
	err = clk_notifier_register(cgu->clocks.clks[desc->pll],
				    &cgu->cpu_pll_nb);
	if (!err)
		return;

	clk_disable_unprepare(cgu->clocks.clks[desc->park]);
fail:
	pr_err("ingenic-cgu: cannot let the CPU change its PLL: %d\n", err);
disable:
	cgu->cpu_pll = NULL;
}
