/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Ingenic SoC CGU driver
 *
 * Copyright (c) 2013-2015 Imagination Technologies
 * Author: Paul Burton <paul.burton@mips.com>
 */

#ifndef __DRIVERS_CLK_INGENIC_CGU_H__
#define __DRIVERS_CLK_INGENIC_CGU_H__

#include <linux/bitops.h>
#include <linux/clk-provider.h>
#include <linux/init.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/spinlock.h>

/**
 * struct ingenic_cgu_pll_info - information about a PLL
 * @reg: the offset of the PLL's control register within the CGU
 * @rate_multiplier: the multiplier needed by pll rate calculation
 * @m_shift: the number of bits to shift the multiplier value by (ie. the
 *           index of the lowest bit of the multiplier value in the PLL's
 *           control register)
 * @m_bits: the size of the multiplier field in bits
 * @m_offset: the multiplier value which encodes to 0 in the PLL's control
 *            register
 * @n_shift: the number of bits to shift the divider value by (ie. the
 *           index of the lowest bit of the divider value in the PLL's
 *           control register)
 * @n_bits: the size of the divider field in bits
 * @n_offset: the divider value which encodes to 0 in the PLL's control
 *            register
 * @od_shift: the number of bits to shift the post-VCO divider value by (ie.
 *            the index of the lowest bit of the post-VCO divider value in
 *            the PLL's control register)
 * @od_bits: the size of the post-VCO divider field in bits, or 0 if no
 *	     OD field exists (then the OD is fixed to 1)
 * @od_max: the maximum post-VCO divider value
 * @od_encoding: a pointer to an array mapping post-VCO divider values to
 *               their encoded values in the PLL control register, or -1 for
 *               unsupported values
 * @od1_shift: the index of the lowest bit of a second, linear post-VCO divider
 *             (the value in the field plus one divides, see @od1_direct) in
 *             the PLL's control register
 * @od1_bits: the size of that field in bits, or 0 if the PLL has none; the
 *            rate of such a PLL is read only, as it is set up by the boot
 *            loader, unless @calc_m_n_od is set: the second divider is then
 *            programmed as 1
 * @od1_direct: true if the second divider is the value in its field itself,
 *              not the value plus one
 * @bypass_reg: the offset of the bypass control register within the CGU
 * @bypass_bit: the index of the bypass bit in the PLL control register, or
 *              -1 if there is no bypass bit
 * @enable_bit: the index of the enable bit in the PLL control register, or
 *		-1 if there is no enable bit (ie, the PLL is always on)
 * @stable_bit: the index of the stable bit in the PLL control register, or
 *		-1 if there is no stable bit
 * @set_rate_hook: hook called immediately after updating the CGU register,
 *		   before releasing the spinlock
 * @set_bits: fills in the fields of the control register that @calc_m_n_od has
 *	      no way to pass on, such as a loop filter range, for the rate and
 *	      input divider about to be set; NULL otherwise
 * @frac_reg: offset of the register holding the fraction of M, if @frac_bits
 * @frac_bits: the size of that fraction, or 0 if the PLL has none
 */
struct ingenic_cgu_pll_info {
	unsigned reg;
	unsigned rate_multiplier;
	const s8 *od_encoding;
	u8 m_shift, m_bits, m_offset;
	u8 n_shift, n_bits, n_offset;
	u8 od_shift, od_bits, od_max;
	u8 od1_shift, od1_bits;
	bool od1_direct;
	unsigned bypass_reg;
	s8 bypass_bit;
	s8 enable_bit;
	s8 stable_bit;
	void (*calc_m_n_od)(const struct ingenic_cgu_pll_info *pll_info,
			    unsigned long rate, unsigned long parent_rate,
			    unsigned int *m, unsigned int *n, unsigned int *od);
	void (*set_rate_hook)(const struct ingenic_cgu_pll_info *pll_info,
			      unsigned long rate, unsigned long parent_rate);
	u32 (*set_bits)(unsigned long rate, unsigned long parent_rate,
			unsigned int n, u32 ctl);
	unsigned int frac_reg;
	u8 frac_bits;
};

/**
 * struct ingenic_cgu_mux_info - information about a clock mux
 * @reg: offset of the mux control register within the CGU
 * @shift: number of bits to shift the mux value by (ie. the index of
 *         the lowest bit of the mux value within its control register)
 * @bits: the size of the mux value in bits
 * @choose: for a mux with a divider, a mask of the mux values a rate request
 *          may choose between; 0 keeps the current parent
 * @low_wins: of chosen parents giving the same rate, take the lowest mux value
 *            instead of the highest
 */
struct ingenic_cgu_mux_info {
	unsigned reg;
	u8 shift;
	u8 bits;
	u8 choose;
	bool low_wins;
};

/**
 * struct ingenic_cgu_div_ratio - a step of a divider ratio table
 * @above: the ratio applies to rates above this one, in Hz; 0 ends the table
 * @ratio: the ratio
 */
struct ingenic_cgu_div_ratio {
	unsigned long above;
	u8 ratio;
};

/**
 * struct ingenic_cgu_div_info - information about a divider
 * @reg: offset of the divider control register within the CGU
 * @shift: number of bits to left shift the divide value by (ie. the index of
 *         the lowest bit of the divide value within its control register)
 * @div: number to divide the divider value by (i.e. if the
 *	 effective divider value is the value written to the register
 *	 multiplied by some constant)
 * @bits: the size of the divide value in bits
 * @ce_bit: the index of the change enable bit within reg, or -1 if there
 *          isn't one
 * @busy_bit: the index of the busy bit within @busy_reg, or -1 if there isn't
 *            one
 * @stop_bit: the index of the stop bit within reg, or -1 if there isn't one
 * @bypass_mask: mask of parent clocks for which the divider does not apply
 * @div_table: optional table to map the value read from the register to the
 *             actual divider value
 * @busy_reg: offset of the register holding the busy bit, or 0 if the busy bit
 *            is within reg
 * @follower_shift: the index of the lowest bit of a second divider within reg
 *                  that is written with this one, in the same change, as
 *                  this divider's value times @follower_ratios[].ratio; the
 *                  entry is the first whose @above is below the new rate.
 *                  The field has as many bits as this divider.
 * @follower_ratios: the ratio table, or NULL if there is no second divider
 * @follows: this divider is the follower of another one and is never written
 *           on its own
 */
struct ingenic_cgu_div_info {
	unsigned reg;
	u8 shift;
	u8 div;
	u8 bits;
	s8 ce_bit;
	s8 busy_bit;
	s8 stop_bit;
	u8 bypass_mask;
	const u8 *div_table;
	unsigned int busy_reg;
	u8 follower_shift;
	const struct ingenic_cgu_div_ratio *follower_ratios;
	bool follows;
};

/**
 * struct ingenic_cgu_frac_info - information about a fractional divider
 * @reg: offset of the divider control register within the CGU
 * @m_shift: index of the lowest bit of the numerator M within reg
 * @m_bits: size of the numerator field in bits
 * @n_shift: index of the lowest bit of the denominator N within reg
 * @n_bits: size of the denominator field in bits
 * @ce_mask: change-enable bit of reg, set after M and N are written; 0 if none
 * @busy_mask: bit of reg that stays set until the change has taken effect; 0 if none
 *
 * The output is parent_rate * M / N.
 */
struct ingenic_cgu_frac_info {
	unsigned int reg;
	u8 m_shift;
	u8 m_bits;
	u8 n_shift;
	u8 n_bits;
	u32 ce_mask;
	u32 busy_mask;
};

/**
 * struct ingenic_cgu_fixdiv_info - information about a fixed divider
 * @div: the divider applied to the parent clock
 */
struct ingenic_cgu_fixdiv_info {
	unsigned div;
};

/**
 * struct ingenic_cgu_gate_info - information about a clock gate
 * @reg: offset of the gate control register within the CGU
 * @bit: offset of the bit in the register that controls the gate
 * @clear_to_gate: if set, the clock is gated when the bit is cleared
 * @delay_us: delay in microseconds after which the clock is considered stable
 */
struct ingenic_cgu_gate_info {
	unsigned reg;
	u8 bit;
	bool clear_to_gate;
	u16 delay_us;
};

/**
 * struct ingenic_cgu_custom_info - information about a custom (SoC) clock
 * @clk_ops: custom clock operation callbacks
 */
struct ingenic_cgu_custom_info {
	const struct clk_ops *clk_ops;
};

/**
 * struct ingenic_cgu_clk_info - information about a clock
 * @name: name of the clock
 * @type: a bitmask formed from CGU_CLK_* values
 * @flags: common clock flags to set on this clock
 * @parents: an array of the indices of potential parents of this clock
 *           within the clock_info array of the CGU, or -1 in entries
 *           which correspond to no valid parent
 * @pll: information valid if type includes CGU_CLK_PLL
 * @gate: information valid if type includes CGU_CLK_GATE
 * @mux: information valid if type includes CGU_CLK_MUX
 * @div: information valid if type includes CGU_CLK_DIV
 * @fixdiv: information valid if type includes CGU_CLK_FIXDIV
 * @frac: information valid if type includes CGU_CLK_FRAC
 * @custom: information valid if type includes CGU_CLK_CUSTOM
 */
struct ingenic_cgu_clk_info {
	const char *name;

	enum {
		CGU_CLK_NONE		= 0,
		CGU_CLK_EXT		= BIT(0),
		CGU_CLK_PLL		= BIT(1),
		CGU_CLK_GATE		= BIT(2),
		CGU_CLK_MUX		= BIT(3),
		CGU_CLK_MUX_GLITCHFREE	= BIT(4),
		CGU_CLK_DIV		= BIT(5),
		CGU_CLK_FIXDIV		= BIT(6),
		CGU_CLK_CUSTOM		= BIT(7),
		CGU_CLK_FRAC		= BIT(8),
		CGU_CLK_EXT_LATE	= BIT(9),
	} type;

	unsigned long flags;

	int parents[4];

	union {
		struct ingenic_cgu_pll_info pll;

		struct {
			struct ingenic_cgu_gate_info gate;
			struct ingenic_cgu_mux_info mux;
			struct ingenic_cgu_div_info div;
			struct ingenic_cgu_fixdiv_info fixdiv;
			struct ingenic_cgu_frac_info frac;
		};

		struct ingenic_cgu_custom_info custom;
	};
};

/**
 * struct ingenic_cgu_cpu_pll - the CPU clock path of a CPU that may change its PLL
 * @pll: the PLL the CPU runs from
 * @sclk: the mux selecting @pll
 * @mux: the CPU mux, selecting @sclk or @park
 * @cpu: the CPU divider
 * @park: the PLL the CPU runs from while @pll is reprogrammed
 * @status_reg: offset of the clock status register
 * @mux_stable: bits of it which are all set once @mux has switched, or 0 if
 *		the switch is not to be waited for
 *
 * @pll to @park are indices into the clock table.
 */
struct ingenic_cgu_cpu_pll {
	unsigned int pll, sclk, mux, cpu, park;
	unsigned int status_reg;
	u32 mux_stable;
};

/**
 * struct ingenic_cgu - data about the CGU
 * @np: the device tree node that caused the CGU to be probed
 * @base: the ioremap'ed base address of the CGU registers
 * @clock_info: an array containing information about implemented clocks
 * @clocks: used to provide clocks to DT, allows lookup of struct clk*
 * @late_names: names of the clocks that another driver provides later, by
 *              clock ID; NULL where the DT does not wire one
 * @lock: lock to be held whilst manipulating CGU registers
 * @clear_ce: clear a divider's change enable bit once the change is done
 * @cpu_pll: the CPU clock path, if the CPU clock may change its PLL
 * @cpu_pll_nb: parks the CPU while that PLL changes
 * @pll_boot_rate: the rate the boot loader set that PLL to
 * @pll_boot_ctl: its control register as the boot loader left it
 * @pll_boot_frac: its fraction register, likewise
 * @cpu_parked: the CPU runs from the other PLL while its own is changed
 * @parked_div: the CPU divider before it was parked
 * @parked_rate: the CPU rate before it was parked
 */
struct ingenic_cgu {
	struct device_node *np;
	void __iomem *base;

	const struct ingenic_cgu_clk_info *clock_info;
	struct clk_onecell_data clocks;
	const char **late_names;

	spinlock_t lock;
	bool clear_ce;

	const struct ingenic_cgu_cpu_pll *cpu_pll;
	struct notifier_block cpu_pll_nb;
	unsigned long pll_boot_rate;
	u32 pll_boot_ctl, pll_boot_frac;
	bool cpu_parked;
	unsigned int parked_div;
	unsigned long parked_rate;
};

/**
 * struct ingenic_clk - private data for a clock
 * @hw: see Documentation/driver-api/clk.rst
 * @cgu: a pointer to the CGU data
 * @idx: the index of this clock in cgu->clock_info
 */
struct ingenic_clk {
	struct clk_hw hw;
	struct ingenic_cgu *cgu;
	unsigned idx;
};

#define to_ingenic_clk(_hw) container_of(_hw, struct ingenic_clk, hw)

/**
 * ingenic_cgu_new() - create a new CGU instance
 * @clock_info: an array of clock information structures describing the clocks
 *              which are implemented by the CGU
 * @num_clocks: the number of entries in clock_info
 * @np: the device tree node which causes this CGU to be probed
 *
 * Return: a pointer to the CGU instance if initialisation is successful,
 *         otherwise NULL.
 */
struct ingenic_cgu *
ingenic_cgu_new(const struct ingenic_cgu_clk_info *clock_info,
		unsigned num_clocks, struct device_node *np);

int ingenic_clk_follower_div(const struct ingenic_cgu_clk_info *clk_info,
			     unsigned int div, unsigned long rate);
int ingenic_clk_write_div(struct ingenic_cgu *cgu,
			  const struct ingenic_cgu_clk_info *clk_info,
			  unsigned int hw_div, unsigned int fdiv);

void ingenic_cgu_cpu_pll_calc_m_n_od(const struct ingenic_cgu_pll_info *pll_info,
				     unsigned long rate,
				     unsigned long parent_rate,
				     unsigned int *m, unsigned int *n,
				     unsigned int *od);
void __init ingenic_cgu_register_cpu_pll(struct ingenic_cgu *cgu,
					 const struct ingenic_cgu_cpu_pll *desc);
unsigned long ingenic_cgu_cpu_pll_park_rate(struct ingenic_cgu *cgu);
void ingenic_cgu_cpu_pll_restore(struct ingenic_cgu *cgu);
bool ingenic_cgu_cpu_pll_can_divide(struct ingenic_cgu *cgu,
				    unsigned long parent_rate,
				    unsigned long rate);
bool ingenic_cgu_cpu_pll_moved(struct ingenic_cgu *cgu, int parent);
bool ingenic_cgu_cpu_pll_determine_rate(struct ingenic_cgu *cgu,
					struct clk_rate_request *req);

/**
 * ingenic_cgu_register_clocks() - Registers the clocks
 * @cgu: pointer to cgu data
 *
 * Register the clocks described by the CGU with the common clock framework.
 *
 * Return: 0 on success or -errno if unsuccessful.
 */
int ingenic_cgu_register_clocks(struct ingenic_cgu *cgu);

#endif /* __DRIVERS_CLK_INGENIC_CGU_H__ */
