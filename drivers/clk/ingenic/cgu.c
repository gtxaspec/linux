// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Ingenic SoC CGU driver
 *
 * Copyright (c) 2013-2015 Imagination Technologies
 * Author: Paul Burton <paul.burton@mips.com>
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/clkdev.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/rational.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/time.h>

#include "cgu.h"

#define MHZ (1000 * 1000)

static inline const struct ingenic_cgu_clk_info *
to_clk_info(struct ingenic_clk *clk)
{
	return &clk->cgu->clock_info[clk->idx];
}

/**
 * ingenic_cgu_gate_get() - get the value of clock gate register bit
 * @cgu: reference to the CGU whose registers should be read
 * @info: info struct describing the gate bit
 *
 * Retrieves the state of the clock gate bit described by info. The
 * caller must hold cgu->lock.
 *
 * Return: true if the gate bit is set, else false.
 */
static inline bool
ingenic_cgu_gate_get(struct ingenic_cgu *cgu,
		     const struct ingenic_cgu_gate_info *info)
{
	return !!(readl(cgu->base + info->reg) & BIT(info->bit))
		^ info->clear_to_gate;
}

/**
 * ingenic_cgu_gate_set() - set the value of clock gate register bit
 * @cgu: reference to the CGU whose registers should be modified
 * @info: info struct describing the gate bit
 * @val: non-zero to gate a clock, otherwise zero
 *
 * Sets the given gate bit in order to gate or ungate a clock.
 *
 * The caller must hold cgu->lock.
 */
static inline void
ingenic_cgu_gate_set(struct ingenic_cgu *cgu,
		     const struct ingenic_cgu_gate_info *info, bool val)
{
	u32 clkgr = readl(cgu->base + info->reg);

	if (val ^ info->clear_to_gate)
		clkgr |= BIT(info->bit);
	else
		clkgr &= ~BIT(info->bit);

	writel(clkgr, cgu->base + info->reg);
}

/*
 * PLL operations
 */

static unsigned long
ingenic_pll_recalc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	const struct ingenic_cgu_pll_info *pll_info;
	unsigned m, n, od, od_enc = 0;
	bool bypass;
	u32 ctl, ctl_od1;

	BUG_ON(clk_info->type != CGU_CLK_PLL);
	pll_info = &clk_info->pll;

	ctl = readl(cgu->base + pll_info->reg);
	ctl_od1 = ctl;

	m = (ctl >> pll_info->m_shift) & GENMASK(pll_info->m_bits - 1, 0);
	m += pll_info->m_offset;
	n = (ctl >> pll_info->n_shift) & GENMASK(pll_info->n_bits - 1, 0);
	n += pll_info->n_offset;

	if (pll_info->od_bits > 0) {
		od_enc = ctl >> pll_info->od_shift;
		od_enc &= GENMASK(pll_info->od_bits - 1, 0);
	}

	if (pll_info->bypass_bit >= 0) {
		ctl = readl(cgu->base + pll_info->bypass_reg);

		bypass = !!(ctl & BIT(pll_info->bypass_bit));

		if (bypass)
			return parent_rate;
	}

	for (od = 0; od < pll_info->od_max; od++)
		if (pll_info->od_encoding[od] == od_enc)
			break;

	/* if od_max = 0, od_bits should be 0 and od is fixed to 1. */
	if (pll_info->od_max == 0)
		BUG_ON(pll_info->od_bits != 0);
	else if (od == pll_info->od_max)
		return 0; /* no valid divider set: no clock */
	od++;

	if (pll_info->od1_bits) {
		unsigned int od1 = (ctl_od1 >> pll_info->od1_shift) &
			       GENMASK(pll_info->od1_bits - 1, 0);

		od1 += !pll_info->od1_direct;
		if (!od1)
			return 0;
		od *= od1;
	}

	/* a PLL the boot loader left unconfigured has no divider set */
	if (!n)
		return 0;

	if (pll_info->frac_bits) {
		u64 frac_m = (u64)m << pll_info->frac_bits;

		frac_m |= readl(cgu->base + pll_info->frac_reg) &
			  GENMASK(pll_info->frac_bits - 1, 0);

		/*
		 * Round up: the boot loader truncates the fraction, which
		 * leaves its rate short of a whole number of hertz.
		 */
		return (div_u64((u64)parent_rate * frac_m *
				pll_info->rate_multiplier, n * od) +
			GENMASK(pll_info->frac_bits - 1, 0)) >>
		       pll_info->frac_bits;
	}

	return div_u64((u64)parent_rate * m * pll_info->rate_multiplier,
		n * od);
}

/*
 * The boot rate of a fractional PLL the CPU may change: not reachable with the
 * dividers alone, so the boot loader's setting is written back for it.
 */
static bool ingenic_pll_is_boot_rate(struct ingenic_clk *ingenic_clk,
				     unsigned long rate)
{
	struct ingenic_cgu *cgu = ingenic_clk->cgu;

	return to_clk_info(ingenic_clk)->pll.frac_bits && cgu->cpu_pll &&
	       cgu->cpu_pll->pll == ingenic_clk->idx &&
	       rate == cgu->pll_boot_rate;
}

static void
ingenic_pll_calc_m_n_od(const struct ingenic_cgu_pll_info *pll_info,
			unsigned long rate, unsigned long parent_rate,
			unsigned int *pm, unsigned int *pn, unsigned int *pod)
{
	unsigned int m, n, od = 1;

	/*
	 * The frequency after the input divider must be between 10 and 50 MHz.
	 * The highest divider yields the best resolution.
	 */
	n = parent_rate / (10 * MHZ);
	n = min_t(unsigned int, n, 1 << pll_info->n_bits);
	n = max_t(unsigned int, n, pll_info->n_offset);

	m = (rate / MHZ) * od * n / (parent_rate / MHZ);
	m = min_t(unsigned int, m, 1 << pll_info->m_bits);
	m = max_t(unsigned int, m, pll_info->m_offset);

	*pm = m;
	*pn = n;
	*pod = od;
}

static unsigned long
ingenic_pll_calc(const struct ingenic_cgu_clk_info *clk_info,
		 unsigned long rate, unsigned long parent_rate,
		 unsigned int *pm, unsigned int *pn, unsigned int *pod)
{
	const struct ingenic_cgu_pll_info *pll_info = &clk_info->pll;
	unsigned int m, n, od;

	if (pll_info->calc_m_n_od)
		(*pll_info->calc_m_n_od)(pll_info, rate, parent_rate, &m, &n, &od);
	else
		ingenic_pll_calc_m_n_od(pll_info, rate, parent_rate, &m, &n, &od);

	if (pm)
		*pm = m;
	if (pn)
		*pn = n;
	if (pod)
		*pod = od;

	return div_u64((u64)parent_rate * m * pll_info->rate_multiplier,
		n * od);
}

static int ingenic_pll_determine_rate(struct clk_hw *hw,
				      struct clk_rate_request *req)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);

	/* a PLL with a second divider is only programmed when it says how */
	if (clk_info->pll.od1_bits && !clk_info->pll.calc_m_n_od) {
		req->rate = clk_hw_get_rate(hw);
		return 0;
	}

	if (ingenic_pll_is_boot_rate(ingenic_clk, req->rate))
		return 0;

	req->rate = ingenic_pll_calc(clk_info, req->rate, req->best_parent_rate,
				     NULL, NULL, NULL);

	return 0;
}

static inline int ingenic_pll_check_stable(struct ingenic_cgu *cgu,
					   const struct ingenic_cgu_pll_info *pll_info)
{
	u32 ctl;

	if (pll_info->stable_bit < 0)
		return 0;

	return readl_poll_timeout(cgu->base + pll_info->reg, ctl,
				  ctl & BIT(pll_info->stable_bit),
				  0, 100 * USEC_PER_MSEC);
}

static int
ingenic_pll_set_rate(struct clk_hw *hw, unsigned long req_rate,
		     unsigned long parent_rate)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	const struct ingenic_cgu_pll_info *pll_info = &clk_info->pll;
	unsigned long rate, flags;
	unsigned int m, n, od;
	int ret = 0;
	u32 ctl, old, old_frac = 0;
	bool parked, boot;

	boot = ingenic_pll_is_boot_rate(ingenic_clk, req_rate);
	rate = ingenic_pll_calc(clk_info, req_rate, parent_rate,
			       &m, &n, &od);
	if (rate != req_rate && !boot)
		pr_info("ingenic-cgu: request '%s' rate %luHz, actual %luHz\n",
			clk_info->name, req_rate, rate);

	spin_lock_irqsave(&cgu->lock, flags);
	parked = cgu->cpu_parked && cgu->cpu_pll->pll == ingenic_clk->idx;
	ctl = readl(cgu->base + pll_info->reg);
	old = ctl;
	if (pll_info->frac_bits)
		old_frac = readl(cgu->base + pll_info->frac_reg);

	/*
	 * A PLL the kernel programs is written the way the vendor kernel does:
	 * switched off, then a word holding only the dividers and the enable
	 * bit. The boot loader leaves other bits set that the vendor value
	 * clears.
	 */
	if (pll_info->calc_m_n_od) {
		writel(0, cgu->base + pll_info->reg);
		ctl = pll_info->enable_bit >= 0 ? BIT(pll_info->enable_bit) : 0;
	}

	ctl &= ~(GENMASK(pll_info->m_bits - 1, 0) << pll_info->m_shift);
	ctl |= (m - pll_info->m_offset) << pll_info->m_shift;

	ctl &= ~(GENMASK(pll_info->n_bits - 1, 0) << pll_info->n_shift);
	ctl |= (n - pll_info->n_offset) << pll_info->n_shift;

	if (pll_info->od_bits > 0) {
		ctl &= ~(GENMASK(pll_info->od_bits - 1, 0) << pll_info->od_shift);
		ctl |= pll_info->od_encoding[od - 1] << pll_info->od_shift;
	}

	/* the calculation leaves the second divider at 1 */
	if (pll_info->od1_bits && pll_info->calc_m_n_od) {
		ctl &= ~(GENMASK(pll_info->od1_bits - 1, 0) << pll_info->od1_shift);
		ctl |= (pll_info->od1_direct ? 1 : 0) << pll_info->od1_shift;
	}

	if (pll_info->set_bits)
		ctl = pll_info->set_bits(rate, parent_rate, n, ctl);

	if (boot)
		ctl = cgu->pll_boot_ctl;
	if (pll_info->frac_bits)
		writel(boot ? cgu->pll_boot_frac : 0,
		       cgu->base + pll_info->frac_reg);

	writel(ctl, cgu->base + pll_info->reg);

	if (pll_info->set_rate_hook)
		pll_info->set_rate_hook(pll_info, rate, parent_rate);

	/*
	 * If the PLL is enabled, verify that it's stable. With the CPU parked
	 * on another PLL nothing else writes this one (the clock framework
	 * holds its prepare lock), so wait with interrupts enabled.
	 */
	if (parked)
		spin_unlock_irqrestore(&cgu->lock, flags);

	if (pll_info->enable_bit >= 0 && (ctl & BIT(pll_info->enable_bit)))
		ret = ingenic_pll_check_stable(cgu, pll_info);

	if (parked)
		spin_lock_irqsave(&cgu->lock, flags);

	/*
	 * Without a lock the rate does not change, so no notifier follows: put
	 * the old setting and the parked CPU back here.
	 */
	if (ret && parked) {
		writel(0, cgu->base + pll_info->reg);
		if (pll_info->frac_bits)
			writel(old_frac, cgu->base + pll_info->frac_reg);
		writel(old, cgu->base + pll_info->reg);
		if (ingenic_pll_check_stable(cgu, pll_info)) {
			pr_err_ratelimited("ingenic-cgu: '%s' does not lock, CPU left on another PLL\n",
					   clk_info->name);
		} else {
			pr_err_ratelimited("ingenic-cgu: '%s' did not lock, restored\n",
					   clk_info->name);
			ingenic_cgu_cpu_pll_restore(cgu);
		}
	}

	spin_unlock_irqrestore(&cgu->lock, flags);

	return ret;
}

static int ingenic_pll_enable(struct clk_hw *hw)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	const struct ingenic_cgu_pll_info *pll_info = &clk_info->pll;
	unsigned long flags;
	int ret;
	u32 ctl;

	if (pll_info->enable_bit < 0)
		return 0;

	spin_lock_irqsave(&cgu->lock, flags);
	if (pll_info->bypass_bit >= 0) {
		ctl = readl(cgu->base + pll_info->bypass_reg);

		ctl &= ~BIT(pll_info->bypass_bit);

		writel(ctl, cgu->base + pll_info->bypass_reg);
	}

	ctl = readl(cgu->base + pll_info->reg);

	ctl |= BIT(pll_info->enable_bit);

	writel(ctl, cgu->base + pll_info->reg);

	ret = ingenic_pll_check_stable(cgu, pll_info);
	spin_unlock_irqrestore(&cgu->lock, flags);

	return ret;
}

static void ingenic_pll_disable(struct clk_hw *hw)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	const struct ingenic_cgu_pll_info *pll_info = &clk_info->pll;
	unsigned long flags;
	u32 ctl;

	if (pll_info->enable_bit < 0)
		return;

	spin_lock_irqsave(&cgu->lock, flags);
	ctl = readl(cgu->base + pll_info->reg);

	ctl &= ~BIT(pll_info->enable_bit);

	writel(ctl, cgu->base + pll_info->reg);
	spin_unlock_irqrestore(&cgu->lock, flags);
}

static int ingenic_pll_is_enabled(struct clk_hw *hw)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	const struct ingenic_cgu_pll_info *pll_info = &clk_info->pll;
	u32 ctl;

	if (pll_info->enable_bit < 0)
		return true;

	ctl = readl(cgu->base + pll_info->reg);

	return !!(ctl & BIT(pll_info->enable_bit));
}

static const struct clk_ops ingenic_pll_ops = {
	.recalc_rate = ingenic_pll_recalc_rate,
	.determine_rate = ingenic_pll_determine_rate,
	.set_rate = ingenic_pll_set_rate,

	.enable = ingenic_pll_enable,
	.disable = ingenic_pll_disable,
	.is_enabled = ingenic_pll_is_enabled,
};

/*
 * Operations for all non-PLL clocks
 */

static u8 ingenic_clk_get_parent(struct clk_hw *hw)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	u32 reg;
	u8 i, hw_idx, idx = 0;

	if (clk_info->type & CGU_CLK_MUX) {
		reg = readl(cgu->base + clk_info->mux.reg);
		hw_idx = (reg >> clk_info->mux.shift) &
			 GENMASK(clk_info->mux.bits - 1, 0);

		/*
		 * Convert the hardware index to the parent index by skipping
		 * over any -1's in the parents array.
		 */
		for (i = 0; i < hw_idx; i++) {
			if (clk_info->parents[i] != -1)
				idx++;
		}
	}

	return idx;
}

static int ingenic_clk_set_parent(struct clk_hw *hw, u8 idx)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	unsigned long flags;
	u8 curr_idx, hw_idx, num_poss;
	u32 reg, mask;

	if (clk_info->type & CGU_CLK_MUX) {
		/*
		 * Convert the parent index to the hardware index by adding
		 * 1 for any -1 in the parents array preceding the given
		 * index. That is, we want the index of idx'th entry in
		 * clk_info->parents which does not equal -1.
		 */
		hw_idx = curr_idx = 0;
		num_poss = 1 << clk_info->mux.bits;
		for (; hw_idx < num_poss; hw_idx++) {
			if (clk_info->parents[hw_idx] == -1)
				continue;
			if (curr_idx == idx)
				break;
			curr_idx++;
		}

		/* idx should always be a valid parent */
		BUG_ON(curr_idx != idx);

		mask = GENMASK(clk_info->mux.bits - 1, 0);
		mask <<= clk_info->mux.shift;

		spin_lock_irqsave(&cgu->lock, flags);

		/* write the register */
		reg = readl(cgu->base + clk_info->mux.reg);
		reg &= ~mask;
		reg |= hw_idx << clk_info->mux.shift;
		writel(reg, cgu->base + clk_info->mux.reg);

		spin_unlock_irqrestore(&cgu->lock, flags);
		return 0;
	}

	return idx ? -EINVAL : 0;
}

static unsigned long
ingenic_clk_recalc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	unsigned long rate = parent_rate;
	u32 div_reg, div;
	u8 parent;

	if (clk_info->type & CGU_CLK_DIV) {
		parent = ingenic_clk_get_parent(hw);

		if (!(clk_info->div.bypass_mask & BIT(parent))) {
			div_reg = readl(cgu->base + clk_info->div.reg);
			div = (div_reg >> clk_info->div.shift) &
			      GENMASK(clk_info->div.bits - 1, 0);

			if (clk_info->div.div_table)
				div = clk_info->div.div_table[div];
			else
				div = (div + 1) * clk_info->div.div;

			/* a CPU left parked is not on its parent */
			if (cgu->cpu_parked &&
			    ingenic_clk->idx == cgu->cpu_pll->cpu)
				rate = ingenic_cgu_cpu_pll_park_rate(cgu);

			rate /= div;
		}
	} else if (clk_info->type & CGU_CLK_FIXDIV) {
		rate /= clk_info->fixdiv.div;
	} else if (clk_info->type & CGU_CLK_FRAC) {
		const struct ingenic_cgu_frac_info *frac = &clk_info->frac;
		u32 m, n;

		div_reg = readl(cgu->base + frac->reg);
		m = (div_reg >> frac->m_shift) & GENMASK(frac->m_bits - 1, 0);
		n = (div_reg >> frac->n_shift) & GENMASK(frac->n_bits - 1, 0);
		if (!n)
			return 0;

		rate = div_u64((u64)parent_rate * m, n);
	}

	return rate;
}

static void ingenic_clk_calc_frac(const struct ingenic_cgu_frac_info *frac,
				  unsigned long parent_rate, unsigned long rate,
				  unsigned long *m, unsigned long *n)
{
	if (!rate || rate >= parent_rate) {
		*m = 1;
		*n = 1;
		return;
	}

	rational_best_approximation(rate, parent_rate,
				    GENMASK(frac->m_bits - 1, 0),
				    GENMASK(frac->n_bits - 1, 0), m, n);

	/* below the smallest ratio the fields can hold */
	if (!*m) {
		*m = 1;
		*n = GENMASK(frac->n_bits - 1, 0);
	}
}

static unsigned int
ingenic_clk_calc_hw_div(const struct ingenic_cgu_clk_info *clk_info,
			unsigned int div)
{
	unsigned int i, best_i = 0, best = (unsigned int)-1;

	for (i = 0; i < (1 << clk_info->div.bits)
				&& clk_info->div.div_table[i]; i++) {
		if (clk_info->div.div_table[i] >= div &&
		    clk_info->div.div_table[i] < best) {
			best = clk_info->div.div_table[i];
			best_i = i;

			if (div == best)
				break;
		}
	}

	return best_i;
}

static unsigned
ingenic_clk_calc_div(struct clk_hw *hw,
		     const struct ingenic_cgu_clk_info *clk_info,
		     unsigned long parent_rate, unsigned long req_rate)
{
	unsigned int div, hw_div;
	u8 parent;

	parent = ingenic_clk_get_parent(hw);
	if (clk_info->div.bypass_mask & BIT(parent))
		return 1;

	/* calculate the divide */
	div = DIV_ROUND_UP(parent_rate, req_rate);

	if (clk_info->div.div_table) {
		hw_div = ingenic_clk_calc_hw_div(clk_info, div);

		return clk_info->div.div_table[hw_div];
	}

	/* Impose hardware constraints */
	div = clamp_t(unsigned int, div, clk_info->div.div,
		      clk_info->div.div << clk_info->div.bits);

	/*
	 * If the divider value itself must be divided before being written to
	 * the divider register, we must ensure we don't have any bits set that
	 * would be lost as a result of doing so.
	 */
	div = DIV_ROUND_UP(div, clk_info->div.div);
	div *= clk_info->div.div;

	return div;
}

/*
 * Take the parent, of those in mux.choose, that divides closest to the
 * requested rate without exceeding it; see mux.low_wins for a tie.
 */
static void ingenic_clk_choose_parent(struct clk_hw *hw,
				      struct clk_rate_request *req)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	unsigned long parent_rate, rate, best = 0;
	unsigned int i, idx = 0;
	struct clk_hw *parent;

	/* CLK_SET_PARENT_GATE: the parent of a running clock stays */
	if (clk_hw_is_prepared(hw))
		return;

	for (i = 0; i < 1U << clk_info->mux.bits; i++) {
		if (clk_info->parents[i] == -1)
			continue;

		parent = clk_hw_get_parent_by_index(hw, idx++);
		if (!parent || !(clk_info->mux.choose & BIT(i)) ||
		    ingenic_cgu_cpu_pll_moved(ingenic_clk->cgu,
					      clk_info->parents[i]))
			continue;

		parent_rate = clk_hw_get_rate(parent);
		rate = DIV_ROUND_UP(parent_rate,
				    ingenic_clk_calc_div(hw, clk_info,
							 parent_rate,
							 req->rate));
		if (rate > req->rate || rate < best ||
		    (rate == best && clk_info->mux.low_wins))
			continue;

		best = rate;
		req->best_parent_hw = parent;
		req->best_parent_rate = parent_rate;
	}
}

static int ingenic_clk_determine_rate(struct clk_hw *hw,
				      struct clk_rate_request *req)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	unsigned int div = 1;

	if (clk_info->type & CGU_CLK_FRAC) {
		unsigned long m, n;

		ingenic_clk_calc_frac(&clk_info->frac, req->best_parent_rate,
				      req->rate, &m, &n);
		req->rate = div_u64((u64)req->best_parent_rate * m, n);
		return 0;
	}

	if (clk_info->type & CGU_CLK_DIV && clk_info->div.follows) {
		req->rate = clk_hw_get_rate(hw);
		return 0;
	}

	if (ingenic_clk->cgu->cpu_pll &&
	    ingenic_clk->idx == ingenic_clk->cgu->cpu_pll->cpu &&
	    ingenic_cgu_cpu_pll_determine_rate(ingenic_clk->cgu, req))
		return 0;

	if (clk_info->mux.choose)
		ingenic_clk_choose_parent(hw, req);

	if (clk_info->type & CGU_CLK_DIV)
		div = ingenic_clk_calc_div(hw, clk_info, req->best_parent_rate,
					   req->rate);
	else if (clk_info->type & CGU_CLK_FIXDIV)
		div = clk_info->fixdiv.div;
	else if (clk_hw_can_set_rate_parent(hw))
		req->best_parent_rate = req->rate;

	req->rate = DIV_ROUND_UP(req->best_parent_rate, div);
	return 0;
}

static inline int ingenic_clk_check_stable(struct ingenic_cgu *cgu,
					   const struct ingenic_cgu_clk_info *clk_info)
{
	unsigned int off = clk_info->div.busy_reg ?: clk_info->div.reg;
	u32 reg;

	return readl_poll_timeout(cgu->base + off, reg,
				  !(reg & BIT(clk_info->div.busy_bit)),
				  0, 100 * USEC_PER_MSEC);
}

int ingenic_clk_follower_div(const struct ingenic_cgu_clk_info *clk_info,
			     unsigned int div, unsigned long rate)
{
	const struct ingenic_cgu_div_ratio *r = clk_info->div.follower_ratios;

	while (r->above && rate <= r->above)
		r++;

	div *= r->ratio;
	if (div > (1U << clk_info->div.bits))
		return -EINVAL;

	return div - 1;
}

/*
 * Write a divider, and its follower if it has one (else @fdiv is ignored), and
 * wait for the change to take effect. The caller holds cgu->lock.
 */
int ingenic_clk_write_div(struct ingenic_cgu *cgu,
			  const struct ingenic_cgu_clk_info *clk_info,
			  unsigned int hw_div, unsigned int fdiv)
{
	u32 reg, mask = GENMASK(clk_info->div.bits - 1, 0);
	int ret = 0;

	reg = readl(cgu->base + clk_info->div.reg);

	/* update the divide */
	reg &= ~(mask << clk_info->div.shift);
	reg |= hw_div << clk_info->div.shift;

	if (clk_info->div.follower_ratios) {
		reg &= ~(mask << clk_info->div.follower_shift);
		reg |= fdiv << clk_info->div.follower_shift;
	}

	/* clear the stop bit */
	if (clk_info->div.stop_bit != -1)
		reg &= ~BIT(clk_info->div.stop_bit);

	/* set the change enable bit */
	if (clk_info->div.ce_bit != -1)
		reg |= BIT(clk_info->div.ce_bit);

	/* update the hardware */
	writel(reg, cgu->base + clk_info->div.reg);

	/* wait for the change to take effect */
	if (clk_info->div.busy_bit != -1)
		ret = ingenic_clk_check_stable(cgu, clk_info);

	if (cgu->clear_ce && clk_info->div.ce_bit != -1)
		writel(reg & ~BIT(clk_info->div.ce_bit),
		       cgu->base + clk_info->div.reg);

	return ret;
}

static int
ingenic_clk_set_rate(struct clk_hw *hw, unsigned long req_rate,
		     unsigned long parent_rate)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	unsigned long rate, flags;
	unsigned int hw_div, div;
	u32 reg, mask;
	int ret = 0, fdiv;

	if (clk_info->type & CGU_CLK_DIV) {
		if (clk_info->div.follows)
			return 0;

		if (cgu->cpu_pll && ingenic_clk->idx == cgu->cpu_pll->cpu &&
		    !ingenic_cgu_cpu_pll_can_divide(cgu, parent_rate, req_rate))
			return 0;

		div = ingenic_clk_calc_div(hw, clk_info, parent_rate, req_rate);
		rate = DIV_ROUND_UP(parent_rate, div);

		if (rate != req_rate)
			return -EINVAL;

		if (clk_info->div.div_table)
			hw_div = ingenic_clk_calc_hw_div(clk_info, div);
		else
			hw_div = ((div / clk_info->div.div) - 1);

		fdiv = 0;
		if (clk_info->div.follower_ratios) {
			fdiv = ingenic_clk_follower_div(clk_info, hw_div + 1,
							rate);
			if (fdiv < 0)
				return fdiv;
		}

		spin_lock_irqsave(&cgu->lock, flags);
		ret = ingenic_clk_write_div(cgu, clk_info, hw_div, fdiv);
		spin_unlock_irqrestore(&cgu->lock, flags);
		return ret;
	}

	if (clk_info->type & CGU_CLK_FRAC) {
		const struct ingenic_cgu_frac_info *frac = &clk_info->frac;
		unsigned long m, n;

		ingenic_clk_calc_frac(frac, parent_rate, req_rate, &m, &n);

		mask = GENMASK(frac->m_bits - 1, 0) << frac->m_shift |
		       GENMASK(frac->n_bits - 1, 0) << frac->n_shift;

		spin_lock_irqsave(&cgu->lock, flags);
		reg = readl(cgu->base + frac->reg) & ~mask;
		reg |= m << frac->m_shift | n << frac->n_shift;
		writel(reg, cgu->base + frac->reg);

		if (frac->ce_mask) {
			writel(reg | frac->ce_mask, cgu->base + frac->reg);
			if (frac->busy_mask)
				ret = readl_poll_timeout_atomic(cgu->base + frac->reg, reg,
								!(reg & frac->busy_mask),
								0, 100 * USEC_PER_MSEC);
		}
		spin_unlock_irqrestore(&cgu->lock, flags);
		return ret;
	}

	return -EINVAL;
}

static int ingenic_clk_enable(struct clk_hw *hw)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	unsigned long flags;
	u32 reg;
	int ret;

	/*
	 * A divider can come out of reset or the boot loader stopped. Its stop
	 * bit is otherwise only cleared by a rate change, which the clock
	 * framework skips when the rate already matches.
	 */
	if ((clk_info->type & CGU_CLK_DIV) && clk_info->div.stop_bit != -1) {
		spin_lock_irqsave(&cgu->lock, flags);
		reg = readl(cgu->base + clk_info->div.reg);
		if (reg & BIT(clk_info->div.stop_bit)) {
			reg &= ~BIT(clk_info->div.stop_bit);
			if (clk_info->div.ce_bit != -1)
				reg |= BIT(clk_info->div.ce_bit);
			writel(reg, cgu->base + clk_info->div.reg);

			ret = 0;
			if (clk_info->div.busy_bit != -1)
				ret = ingenic_clk_check_stable(cgu, clk_info);

			if (cgu->clear_ce && clk_info->div.ce_bit != -1)
				writel(reg & ~BIT(clk_info->div.ce_bit),
				       cgu->base + clk_info->div.reg);
			if (ret) {
				spin_unlock_irqrestore(&cgu->lock, flags);
				return ret;
			}
		}
		spin_unlock_irqrestore(&cgu->lock, flags);
	}

	if (clk_info->type & CGU_CLK_GATE) {
		/* ungate the clock */
		spin_lock_irqsave(&cgu->lock, flags);
		ingenic_cgu_gate_set(cgu, &clk_info->gate, false);
		spin_unlock_irqrestore(&cgu->lock, flags);

		if (clk_info->gate.delay_us)
			udelay(clk_info->gate.delay_us);
	}

	return 0;
}

static void ingenic_clk_disable(struct clk_hw *hw)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	unsigned long flags;

	if (clk_info->type & CGU_CLK_GATE) {
		/* gate the clock */
		spin_lock_irqsave(&cgu->lock, flags);
		ingenic_cgu_gate_set(cgu, &clk_info->gate, true);
		spin_unlock_irqrestore(&cgu->lock, flags);
	}
}

static int ingenic_clk_is_enabled(struct clk_hw *hw)
{
	struct ingenic_clk *ingenic_clk = to_ingenic_clk(hw);
	const struct ingenic_cgu_clk_info *clk_info = to_clk_info(ingenic_clk);
	struct ingenic_cgu *cgu = ingenic_clk->cgu;
	int enabled = 1;

	if (clk_info->type & CGU_CLK_GATE)
		enabled = !ingenic_cgu_gate_get(cgu, &clk_info->gate);

	return enabled;
}

static const struct clk_ops ingenic_clk_ops = {
	.get_parent = ingenic_clk_get_parent,
	.set_parent = ingenic_clk_set_parent,

	.recalc_rate = ingenic_clk_recalc_rate,
	.determine_rate = ingenic_clk_determine_rate,
	.set_rate = ingenic_clk_set_rate,

	.enable = ingenic_clk_enable,
	.disable = ingenic_clk_disable,
	.is_enabled = ingenic_clk_is_enabled,
};

/*
 * Setup functions.
 */

/*
 * A parent later in the table is not registered yet; name it from the table
 * and let the clock core adopt the orphan once it is. External clocks come
 * first in every table and keep their device tree names.
 */
static const char *ingenic_cgu_parent_name(struct ingenic_cgu *cgu,
					   unsigned int idx)
{
	if (cgu->clocks.clks[idx])
		return __clk_get_name(cgu->clocks.clks[idx]);

	if (cgu->late_names[idx])
		return cgu->late_names[idx];

	return cgu->clock_info[idx].name;
}

static int ingenic_register_clock(struct ingenic_cgu *cgu, unsigned idx)
{
	const struct ingenic_cgu_clk_info *clk_info = &cgu->clock_info[idx];
	struct ingenic_clk *ingenic_clk = NULL;
	struct clk_init_data clk_init = {};
	struct clk *clk;
	const char *parent_names[4];
	unsigned caps, i, num_possible;
	int err = -EINVAL;

	BUILD_BUG_ON(ARRAY_SIZE(clk_info->parents) > ARRAY_SIZE(parent_names));

	/* An unnamed, typeless entry is a clock ID this SoC lacks */
	if (!clk_info->type && !clk_info->name)
		return 0;

	/*
	 * A clock that a driver probed later provides: only its name is needed
	 * here, the clock framework adopts the orphans once it appears. A DT
	 * that does not wire it leaves it out, and the clocks that need it.
	 */
	if (clk_info->type == CGU_CLK_EXT_LATE)
		return 0;

	for (i = 0; i < ARRAY_SIZE(clk_info->parents); i++) {
		int parent = clk_info->parents[i];

		if (parent >= 0 && cgu->clock_info[parent].type == CGU_CLK_EXT_LATE &&
		    !cgu->late_names[parent])
			return 0;
	}

	if (clk_info->type == CGU_CLK_EXT) {
		clk = of_clk_get_by_name(cgu->np, clk_info->name);
		if (IS_ERR(clk)) {
			pr_err("%s: no external clock '%s' provided\n",
			       __func__, clk_info->name);
			err = -ENODEV;
			goto out;
		}
		err = clk_register_clkdev(clk, clk_info->name, NULL);
		if (err) {
			clk_put(clk);
			goto out;
		}
		cgu->clocks.clks[idx] = clk;
		return 0;
	}

	if (!clk_info->type) {
		pr_err("%s: no clock type specified for '%s'\n", __func__,
		       clk_info->name);
		goto out;
	}

	ingenic_clk = kzalloc_obj(*ingenic_clk);
	if (!ingenic_clk) {
		err = -ENOMEM;
		goto out;
	}

	ingenic_clk->hw.init = &clk_init;
	ingenic_clk->cgu = cgu;
	ingenic_clk->idx = idx;

	clk_init.name = clk_info->name;
	clk_init.flags = clk_info->flags;
	clk_init.parent_names = parent_names;

	caps = clk_info->type;

	if (caps & (CGU_CLK_DIV | CGU_CLK_FRAC)) {
		caps &= ~(CGU_CLK_DIV | CGU_CLK_FRAC);
	} else if (!(caps & CGU_CLK_CUSTOM)) {
		/* pass rate changes to the parent clock */
		clk_init.flags |= CLK_SET_RATE_PARENT;
	}

	if (caps & (CGU_CLK_MUX | CGU_CLK_CUSTOM)) {
		clk_init.num_parents = 0;

		if (caps & CGU_CLK_MUX)
			num_possible = 1 << clk_info->mux.bits;
		else
			num_possible = ARRAY_SIZE(clk_info->parents);

		for (i = 0; i < num_possible; i++) {
			if (clk_info->parents[i] == -1)
				continue;

			parent_names[clk_init.num_parents] =
				ingenic_cgu_parent_name(cgu, clk_info->parents[i]);
			clk_init.num_parents++;
		}

		BUG_ON(!clk_init.num_parents);
		BUG_ON(clk_init.num_parents > ARRAY_SIZE(parent_names));
	} else {
		BUG_ON(clk_info->parents[0] == -1);
		clk_init.num_parents = 1;
		parent_names[0] = ingenic_cgu_parent_name(cgu, clk_info->parents[0]);
	}

	if (caps & CGU_CLK_CUSTOM) {
		clk_init.ops = clk_info->custom.clk_ops;

		caps &= ~CGU_CLK_CUSTOM;

		if (caps) {
			pr_err("%s: custom clock may not be combined with type 0x%x\n",
			       __func__, caps);
			goto out;
		}
	} else if (caps & CGU_CLK_PLL) {
		clk_init.ops = &ingenic_pll_ops;

		caps &= ~CGU_CLK_PLL;

		if (caps) {
			pr_err("%s: PLL may not be combined with type 0x%x\n",
			       __func__, caps);
			goto out;
		}
	} else {
		clk_init.ops = &ingenic_clk_ops;
	}

	/* nothing to do for gates or fixed dividers */
	caps &= ~(CGU_CLK_GATE | CGU_CLK_FIXDIV);

	if (caps & CGU_CLK_MUX) {
		if (!(caps & CGU_CLK_MUX_GLITCHFREE))
			clk_init.flags |= CLK_SET_PARENT_GATE;

		caps &= ~(CGU_CLK_MUX | CGU_CLK_MUX_GLITCHFREE);
	}

	if (caps) {
		pr_err("%s: unknown clock type 0x%x\n", __func__, caps);
		goto out;
	}

	clk = clk_register(NULL, &ingenic_clk->hw);
	if (IS_ERR(clk)) {
		pr_err("%s: failed to register clock '%s'\n", __func__,
		       clk_info->name);
		err = PTR_ERR(clk);
		goto out;
	}

	err = clk_register_clkdev(clk, clk_info->name, NULL);
	if (err)
		goto out;

	cgu->clocks.clks[idx] = clk;
out:
	if (err)
		kfree(ingenic_clk);
	return err;
}

struct ingenic_cgu *
ingenic_cgu_new(const struct ingenic_cgu_clk_info *clock_info,
		unsigned num_clocks, struct device_node *np)
{
	struct ingenic_cgu *cgu;

	cgu = kzalloc_obj(*cgu);
	if (!cgu)
		goto err_out;

	cgu->base = of_iomap(np, 0);
	if (!cgu->base) {
		pr_err("%s: failed to map CGU registers\n", __func__);
		goto err_out_free;
	}

	cgu->np = np;
	cgu->clock_info = clock_info;
	cgu->clocks.clk_num = num_clocks;

	spin_lock_init(&cgu->lock);

	return cgu;

err_out_free:
	kfree(cgu);
err_out:
	return NULL;
}

/* An ID the SoC lacks has no clock; do not hand out a NULL (dummy) one for it */
static struct clk *ingenic_cgu_of_clk_get(struct of_phandle_args *clkspec,
					  void *data)
{
	struct clk *clk = of_clk_src_onecell_get(clkspec, data);

	return clk ?: ERR_PTR(-ENOENT);
}

int ingenic_cgu_register_clocks(struct ingenic_cgu *cgu)
{
	unsigned i;
	int err;

	cgu->clocks.clks = kzalloc_objs(struct clk *, cgu->clocks.clk_num);
	if (!cgu->clocks.clks) {
		err = -ENOMEM;
		goto err_out;
	}

	cgu->late_names = kzalloc_objs(*cgu->late_names, cgu->clocks.clk_num);
	if (!cgu->late_names) {
		err = -ENOMEM;
		goto err_out_clks;
	}

	for (i = 0; i < cgu->clocks.clk_num; i++) {
		const struct ingenic_cgu_clk_info *info = &cgu->clock_info[i];
		int pos;

		if (info->type != CGU_CLK_EXT_LATE)
			continue;

		pos = of_property_match_string(cgu->np, "clock-names", info->name);
		if (pos >= 0)
			cgu->late_names[i] = of_clk_get_parent_name(cgu->np, pos);
	}

	for (i = 0; i < cgu->clocks.clk_num; i++) {
		err = ingenic_register_clock(cgu, i);
		if (err)
			goto err_out_unregister;
	}

	err = of_clk_add_provider(cgu->np, ingenic_cgu_of_clk_get,
				  &cgu->clocks);
	if (err)
		goto err_out_unregister;

	return 0;

err_out_unregister:
	for (i = 0; i < cgu->clocks.clk_num; i++) {
		if (!cgu->clocks.clks[i])
			continue;
		if (cgu->clock_info[i].type & CGU_CLK_EXT)
			clk_put(cgu->clocks.clks[i]);
		else
			clk_unregister(cgu->clocks.clks[i]);
	}
	kfree(cgu->late_names);
err_out_clks:
	kfree(cgu->clocks.clks);
err_out:
	return err;
}
