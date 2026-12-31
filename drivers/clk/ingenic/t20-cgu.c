// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic T20 and T10 SoC CGU driver
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 */

#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/string.h>

#include <dt-bindings/clock/ingenic,t20-cgu.h>

#include "cgu.h"
#include "pm.h"

/* CGU register offsets */
#define CGU_REG_CPCCR		0x00
#define CGU_REG_APLL		0x10
#define CGU_REG_MPLL		0x14
#define CGU_REG_APLLFRAC	0x18
#define CGU_REG_CLKGR0		0x20
#define CGU_REG_OPCR		0x24
#define CGU_REG_CLKGR1		0x28
#define CGU_REG_DDRCDR		0x2c
#define CGU_REG_VPUCDR		0x30
#define CGU_REG_USBPCR		0x3c
#define CGU_REG_MACCDR		0x54
#define CGU_REG_I2SCDR		0x60
#define CGU_REG_LPCDR		0x64
#define CGU_REG_MSC0CDR		0x68
#define CGU_REG_SSICDR		0x74
#define CGU_REG_CIMCDR		0x7c
#define CGU_REG_ISPCDR		0x80
#define CGU_REG_MSC1CDR		0xa4
#define CGU_REG_CPCSR		0xd4
#define CGU_REG_VPLL		0xe0

/* I2SCDR: parent select, enable, and M/N */
#define I2SCDR_PCS_SHIFT	30
#define I2SCDR_CE_BIT		29
#define I2SCDR_M_SHIFT		13
#define I2SCDR_M_BITS		9
#define I2SCDR_N_BITS		13

/* bits within the OPCR register */
#define OPCR_SPENDN0		BIT(7)

/* bits within the USBPCR register */
#define USBPCR_SIDDQ		BIT(21)
#define USBPCR_OTG_DISABLE	BIT(20)

static struct ingenic_cgu *cgu;

/*
 * The OTG PHY clock is the PHY's suspend control: SPENDN0 in OPCR takes the
 * PHY out of suspend, SIDDQ and OTG_DISABLE in USBPCR power it.
 */
static int t20_usb_phy_enable(struct clk_hw *hw)
{
	void __iomem *reg_opcr = cgu->base + CGU_REG_OPCR;
	void __iomem *reg_usbpcr = cgu->base + CGU_REG_USBPCR;
	unsigned long flags;

	spin_lock_irqsave(&cgu->lock, flags);
	writel(readl(reg_opcr) | OPCR_SPENDN0, reg_opcr);
	writel(readl(reg_usbpcr) & ~(USBPCR_OTG_DISABLE | USBPCR_SIDDQ),
	       reg_usbpcr);
	spin_unlock_irqrestore(&cgu->lock, flags);

	return 0;
}

static void t20_usb_phy_disable(struct clk_hw *hw)
{
	void __iomem *reg_opcr = cgu->base + CGU_REG_OPCR;
	void __iomem *reg_usbpcr = cgu->base + CGU_REG_USBPCR;
	unsigned long flags;

	spin_lock_irqsave(&cgu->lock, flags);
	writel(readl(reg_opcr) & ~OPCR_SPENDN0, reg_opcr);
	writel(readl(reg_usbpcr) | USBPCR_OTG_DISABLE | USBPCR_SIDDQ,
	       reg_usbpcr);
	spin_unlock_irqrestore(&cgu->lock, flags);
}

static int t20_usb_phy_is_enabled(struct clk_hw *hw)
{
	u32 opcr = readl(cgu->base + CGU_REG_OPCR);
	u32 usbpcr = readl(cgu->base + CGU_REG_USBPCR);

	return (opcr & OPCR_SPENDN0) &&
	       !(usbpcr & (USBPCR_SIDDQ | USBPCR_OTG_DISABLE));
}

static const struct clk_ops t20_otg_phy_ops = {
	.enable		= t20_usb_phy_enable,
	.disable	= t20_usb_phy_disable,
	.is_enabled	= t20_usb_phy_is_enabled,
};

/*
 * The PLLs have two output dividers, OD1 and OD0, whose fields hold the
 * divisor itself (zero is invalid), and the APLL adds a fraction of M in
 * units of 2^-24 from its own register.
 */
static const s8 t20_pll_od_encoding[] = { 1, 2, 3, 4, 5, 6, 7 };

#define T20_PLL_VCO_MIN		600000000UL
#define T20_PLL_VCO_MAX		1200000000UL

/*
 * Multiples of the reference with both output dividers at one, so the output
 * is the VCO.
 */
static void t20_pll_calc_m_n_od(const struct ingenic_cgu_pll_info *pll_info,
				unsigned long rate, unsigned long parent_rate,
				unsigned int *m, unsigned int *n,
				unsigned int *od)
{
	*m = clamp(rate, T20_PLL_VCO_MIN, T20_PLL_VCO_MAX) / parent_rate;
	*n = 1;
	*od = 1;
}

#define T20_PLL(_reg, ...)						\
	{								\
		.reg = _reg,						\
		.rate_multiplier = 1,					\
		.m_shift = 20,						\
		.m_bits = 12,						\
		.m_offset = 0,						\
		.n_shift = 14,						\
		.n_bits = 6,						\
		.n_offset = 0,						\
		.od_shift = 8,						\
		.od_bits = 3,						\
		.od_max = ARRAY_SIZE(t20_pll_od_encoding),		\
		.od_encoding = t20_pll_od_encoding,			\
		.od1_shift = 11,					\
		.od1_bits = 3,						\
		.od1_direct = true,					\
		.bypass_bit = -1,					\
		__VA_ARGS__						\
	}

/*
 * The boot loader runs the L2 cache at half the CPU rate. The vendor kernel
 * goes from a quarter above 800 MHz to a half below 200 MHz; never go below
 * its smallest ratio, and keep the L2 cache from running faster than it
 * does at boot.
 */
static const struct ingenic_cgu_div_ratio t20_l2_ratios[] = {
	{ 0, 2 },
};

static const struct ingenic_cgu_clk_info t20_cgu_clocks[] = {

	/* External clocks */

	[T20_CLK_EXCLK] = { "ext", CGU_CLK_EXT },
	[T20_CLK_RTCLK] = { "rtc", CGU_CLK_EXT },

	/* PLLs */

	[T20_CLK_APLL] = {
		"apll", CGU_CLK_PLL,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.pll = T20_PLL(CGU_REG_APLL,
			       .enable_bit = 0,
			       .stable_bit = 3,
			       .frac_reg = CGU_REG_APLLFRAC,
			       .frac_bits = 24,
			       .calc_m_n_od = t20_pll_calc_m_n_od),
	},

	[T20_CLK_MPLL] = {
		"mpll", CGU_CLK_PLL,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.pll = T20_PLL(CGU_REG_MPLL,
			       .enable_bit = -1,
			       .stable_bit = -1),
	},

	[T20_CLK_VPLL] = {
		"vpll", CGU_CLK_PLL,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.pll = T20_PLL(CGU_REG_VPLL,
			       .enable_bit = -1,
			       .stable_bit = -1),
	},

	/* Muxes & dividers */

	[T20_CLK_SCLKA] = {
		"sclk_a", CGU_CLK_MUX,
		.parents = { -1, T20_CLK_EXCLK, T20_CLK_APLL, -1 },
		.mux = { CGU_REG_CPCCR, 30, 2 },
	},

	[T20_CLK_CPUMUX] = {
		"cpu_mux", CGU_CLK_MUX,
		.parents = { -1, T20_CLK_SCLKA, T20_CLK_MPLL, -1 },
		.mux = { CGU_REG_CPCCR, 28, 2 },
	},

	[T20_CLK_CPU] = {
		"cpu", CGU_CLK_DIV | CGU_CLK_GATE,
		.flags = CLK_IS_CRITICAL | CLK_SET_RATE_PARENT,
		.parents = { T20_CLK_CPUMUX, -1, -1, -1 },
		.div = { CGU_REG_CPCCR, 0, 1, 4, 22, 0, -1,
			 .busy_reg = CGU_REG_CPCSR,
			 .follower_shift = 4,
			 .follower_ratios = t20_l2_ratios },
		.gate = { CGU_REG_CLKGR1, 15 },
	},

	[T20_CLK_L2CACHE] = {
		"l2cache", CGU_CLK_DIV,
		.flags = CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE,
		.parents = { T20_CLK_CPUMUX, -1, -1, -1 },
		/* a PLL change would otherwise write the old ratio back */
		.div = { CGU_REG_CPCCR, 4, 1, 4, 22, 0, -1,
			 .busy_reg = CGU_REG_CPCSR, .follows = true },
	},

	[T20_CLK_AHB0] = {
		"ahb0", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.flags = CLK_IS_CRITICAL,
		.parents = { -1, T20_CLK_SCLKA, T20_CLK_MPLL, -1 },
		.mux = { CGU_REG_CPCCR, 26, 2 },
		.div = { CGU_REG_CPCCR, 8, 1, 4, 21, 1, -1,
			 .busy_reg = CGU_REG_CPCSR },
		.gate = { CGU_REG_CLKGR1, 10 },
	},

	/* The source of both AHB2 and PCLK */
	[T20_CLK_AHB2_MUX] = {
		"ahb2_mux", CGU_CLK_MUX,
		.parents = { -1, T20_CLK_SCLKA, T20_CLK_MPLL, -1 },
		.mux = { CGU_REG_CPCCR, 24, 2 },
	},

	[T20_CLK_AHB2] = {
		"ahb2", CGU_CLK_DIV,
		.parents = { T20_CLK_AHB2_MUX, -1, -1, -1 },
		.div = { CGU_REG_CPCCR, 12, 1, 4, 20, 2, -1,
			 .busy_reg = CGU_REG_CPCSR },
	},

	/* PDIV divides the AHB2 source, not AHB2 */
	[T20_CLK_PCLK] = {
		"pclk", CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { T20_CLK_AHB2_MUX, -1, -1, -1 },
		.div = { CGU_REG_CPCCR, 16, 1, 4, 20, 2, -1,
			 .busy_reg = CGU_REG_CPCSR },
		.gate = { CGU_REG_CLKGR1, 14 },
	},

	[T20_CLK_DDR] = {
		"ddr", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.flags = CLK_IS_CRITICAL,
		.parents = { -1, T20_CLK_SCLKA, T20_CLK_MPLL, -1 },
		.mux = { CGU_REG_DDRCDR, 30, 2 },
		.div = { CGU_REG_DDRCDR, 0, 1, 4, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 31 },
	},

	[T20_CLK_VPU] = {
		"vpu", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { T20_CLK_SCLKA, T20_CLK_MPLL,
			     T20_CLK_VPLL, T20_CLK_VPLL },
		.mux = { CGU_REG_VPUCDR, 30, 2 },
		.div = { CGU_REG_VPUCDR, 0, 1, 4, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR1, 0 },
	},

	[T20_CLK_MAC] = {
		"mac", CGU_CLK_MUX | CGU_CLK_DIV,
		.parents = { T20_CLK_SCLKA, T20_CLK_MPLL,
			     T20_CLK_VPLL, T20_CLK_VPLL },
		.mux = { CGU_REG_MACCDR, 30, 2 },
		.div = { CGU_REG_MACCDR, 0, 1, 8, 29, 28, 27 },
	},

	[T20_CLK_LCD] = {
		"lcd", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { T20_CLK_SCLKA, T20_CLK_MPLL,
			     T20_CLK_VPLL, T20_CLK_VPLL },
		.mux = { CGU_REG_LPCDR, 30, 2 },
		.div = { CGU_REG_LPCDR, 0, 1, 8, 28, 27, 26 },
		.gate = { CGU_REG_CLKGR0, 24 },
	},

	/* The MSC and SSI sources have one select bit: SCLK_A or MPLL */
	[T20_CLK_MSCMUX] = {
		"msc_mux", CGU_CLK_MUX,
		.parents = { T20_CLK_SCLKA, T20_CLK_MPLL, -1, -1 },
		.mux = { CGU_REG_MSC0CDR, 31, 1 },
	},

	[T20_CLK_MSC0] = {
		"msc0", CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { T20_CLK_MSCMUX, -1, -1, -1 },
		.div = { CGU_REG_MSC0CDR, 0, 2, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 4 },
	},

	[T20_CLK_MSC1] = {
		"msc1", CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { T20_CLK_MSCMUX, -1, -1, -1 },
		.div = { CGU_REG_MSC1CDR, 0, 2, 8, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 5 },
	},

	[T20_CLK_SSIPLL] = {
		"ssi_pll", CGU_CLK_MUX | CGU_CLK_DIV,
		.parents = { T20_CLK_SCLKA, T20_CLK_MPLL, -1, -1 },
		.mux = { CGU_REG_SSICDR, 31, 1 },
		.div = { CGU_REG_SSICDR, 0, 1, 8, 29, 28, 27 },
	},

	/* The SSI input is EXCLK, or the SSI divider output halved */
	[T20_CLK_SSIPLL_DIV2] = {
		"ssi_pll_div2", CGU_CLK_FIXDIV,
		.parents = { T20_CLK_SSIPLL, -1, -1, -1 },
		.fixdiv = { 2 },
	},

	[T20_CLK_SSI_SEL] = {
		"ssi_sel", CGU_CLK_MUX,
		.parents = { T20_CLK_EXCLK, T20_CLK_SSIPLL_DIV2, -1, -1 },
		.mux = { CGU_REG_SSICDR, 30, 1 },
	},

	[T20_CLK_ISP] = {
		"isp", CGU_CLK_MUX | CGU_CLK_DIV | CGU_CLK_GATE,
		.parents = { T20_CLK_SCLKA, T20_CLK_MPLL,
			     T20_CLK_VPLL, T20_CLK_VPLL },
		.mux = { CGU_REG_ISPCDR, 30, 2 },
		/* bit 29 = CE, bit 28 = BUSY, bit 27 = STOP */
		.div = { CGU_REG_ISPCDR, 0, 1, 4, 29, 28, 27 },
		.gate = { CGU_REG_CLKGR0, 23 },
	},

	[T20_CLK_CIM] = {
		"cim", CGU_CLK_MUX | CGU_CLK_DIV,
		.parents = { T20_CLK_SCLKA, T20_CLK_MPLL,
			     T20_CLK_VPLL, T20_CLK_VPLL },
		.mux = { CGU_REG_CIMCDR, 30, 2 },
		/*
		 * The STOP bit keeps the MCLK off until the framework clears
		 * it, and CE must be set to apply a new divider.
		 */
		.div = { CGU_REG_CIMCDR, 0, 1, 8, 29, 28, 27 },
	},

	/* Gate-only clocks */

	/*
	 * NEMC and EFUSE are not in the vendor clock tree; their bits follow
	 * the CLKGR0 order every XBurst1 SoC shares.
	 */
	[T20_CLK_NEMC] = {
		"nemc", CGU_CLK_GATE,
		.parents = { T20_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 0 },
	},

	[T20_CLK_EFUSE] = {
		"efuse", CGU_CLK_GATE,
		.parents = { T20_CLK_AHB2, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 1 },
	},

	[T20_CLK_OTG] = {
		"otg", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 3 },
	},

	[T20_CLK_SSI0] = {
		"ssi0", CGU_CLK_GATE,
		.parents = { T20_CLK_SSI_SEL, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 6 },
	},

	[T20_CLK_SMB0] = {
		"smb0", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 7 },
	},

	[T20_CLK_SMB1] = {
		"smb1", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 8 },
	},

	[T20_CLK_AIC] = {
		"aic", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 11 },
	},

	[T20_CLK_DMIC] = {
		"dmic", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 12 },
	},

	[T20_CLK_SADC] = {
		"sadc", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 13 },
	},

	[T20_CLK_UART0] = {
		"uart0", CGU_CLK_GATE,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 14 },
	},

	[T20_CLK_UART1] = {
		"uart1", CGU_CLK_GATE,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 15 },
	},

	/* Not in the vendor clock tree; the bit is the next after UART1 */
	[T20_CLK_UART2] = {
		"uart2", CGU_CLK_GATE,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 16 },
	},

	/* The SFC driver reads its rate from this gate: ssi_pll sets it */
	[T20_CLK_SFC] = {
		"sfc", CGU_CLK_GATE,
		.parents = { T20_CLK_SSIPLL, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 20 },
	},

	[T20_CLK_PDMA] = {
		"pdma", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 21 },
	},

	[T20_CLK_CSI] = {
		"csi", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 25 },
	},

	[T20_CLK_DES] = {
		"des", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 28 },
	},

	[T20_CLK_TCU] = {
		"tcu_gate", CGU_CLK_GATE,
		.flags = CLK_IS_CRITICAL,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR0, 30 },
	},

	[T20_CLK_IPU] = {
		"ipu", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 2 },
	},

	[T20_CLK_GMAC] = {
		"gmac", CGU_CLK_GATE,
		.parents = { T20_CLK_MAC, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 4 },
	},

	[T20_CLK_AES] = {
		"aes", CGU_CLK_GATE,
		.parents = { T20_CLK_PCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 5 },
	},

	[T20_CLK_OST] = {
		"ost_gate", CGU_CLK_GATE,
		.flags = CLK_IS_CRITICAL,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.gate = { CGU_REG_CLKGR1, 11 },
	},

	[T20_CLK_EXCLK_DIV512] = {
		"exclk_div512", CGU_CLK_FIXDIV,
		.parents = { T20_CLK_EXCLK },
		.fixdiv = { 512 },
	},

	[T20_CLK_RTC] = {
		"rtc_ercs", CGU_CLK_MUX | CGU_CLK_GATE,
		.parents = { T20_CLK_EXCLK_DIV512, T20_CLK_RTCLK, -1, -1 },
		.mux = { CGU_REG_OPCR, 2, 1 },
		.gate = { CGU_REG_CLKGR0, 29 },
	},

	[T20_CLK_OTGPHY] = {
		"otg_phy", CGU_CLK_CUSTOM,
		.parents = { T20_CLK_EXCLK, -1, -1, -1 },
		.custom = { &t20_otg_phy_ops },
	},

	/* I2S fractional divider, M/N from SCLK_A, MPLL or VPLL */

	[T20_CLK_DIV_I2S] = {
		"div_i2s", CGU_CLK_MUX | CGU_CLK_FRAC,
		.parents = { T20_CLK_SCLKA, T20_CLK_MPLL,
			     T20_CLK_VPLL, T20_CLK_VPLL },
		.mux = { CGU_REG_I2SCDR, I2SCDR_PCS_SHIFT, 2 },
		.frac = { CGU_REG_I2SCDR, I2SCDR_M_SHIFT, I2SCDR_M_BITS,
			  0, I2SCDR_N_BITS },
	},

	/* CE (clock enable) gate inside I2SCDR, set to enable */

	[T20_CLK_CE_I2S] = {
		"ce_i2s", CGU_CLK_GATE,
		.parents = { T20_CLK_DIV_I2S, -1, -1, -1 },
		.gate = { CGU_REG_I2SCDR, I2SCDR_CE_BIT, .clear_to_gate = true },
	},
};

/*
 * The T10 is the T20 without the VPLL, the LCD gate, the CSI gate and
 * UART2, and its VPU, MAC, CIM, ISP and I2S sources are SCLK_A or MPLL
 * (bit 31), like the MSC and SSI ones. It keeps the T20 clock IDs.
 */
static struct ingenic_cgu_clk_info t10_cgu_clocks[ARRAY_SIZE(t20_cgu_clocks)];

static void __init t10_cgu_clocks_init(void)
{
	static const unsigned int one_bit_mux[] = {
		T20_CLK_VPU, T20_CLK_MAC, T20_CLK_ISP, T20_CLK_CIM,
		T20_CLK_DIV_I2S,
	};
	struct ingenic_cgu_clk_info *info;
	unsigned int i;

	memcpy(t10_cgu_clocks, t20_cgu_clocks, sizeof(t10_cgu_clocks));

	memset(&t10_cgu_clocks[T20_CLK_VPLL], 0, sizeof(*info));
	memset(&t10_cgu_clocks[T20_CLK_LCD], 0, sizeof(*info));
	memset(&t10_cgu_clocks[T20_CLK_CSI], 0, sizeof(*info));
	memset(&t10_cgu_clocks[T20_CLK_UART2], 0, sizeof(*info));

	for (i = 0; i < ARRAY_SIZE(one_bit_mux); i++) {
		info = &t10_cgu_clocks[one_bit_mux[i]];
		info->parents[2] = -1;
		info->parents[3] = -1;
		if (info->type & CGU_CLK_MUX) {
			info->mux.shift = 31;
			info->mux.bits = 1;
		}
	}
}

/* the T10 has the same clock IDs */
static const struct ingenic_cgu_cpu_pll t20_cpu_pll = {
	.pll = T20_CLK_APLL,
	.sclk = T20_CLK_SCLKA,
	.mux = T20_CLK_CPUMUX,
	.cpu = T20_CLK_CPU,
	.park = T20_CLK_MPLL,
	.status_reg = CGU_REG_CPCSR,
	/* the source, CPU, AHB0, AHB2 and DDR mux bits */
	.mux_stable = GENMASK(31, 27),
};

static void __init t20_cgu_register(struct device_node *np,
				    const struct ingenic_cgu_clk_info *clocks,
				    unsigned int num)
{
	int retval;

	cgu = ingenic_cgu_new(clocks, num, np);
	if (!cgu) {
		pr_err("%s: failed to initialise CGU\n", __func__);
		return;
	}

	/* Divider outputs (CIM MCLK at least) stay off while CE is set */
	cgu->clear_ce = true;

	retval = ingenic_cgu_register_clocks(cgu);
	if (retval) {
		pr_err("%s: failed to register CGU clocks\n", __func__);
		return;
	}

	ingenic_cgu_register_syscore(cgu);
	ingenic_cgu_register_cpu_pll(cgu, &t20_cpu_pll);
}

static void __init t20_cgu_init(struct device_node *np)
{
	t20_cgu_register(np, t20_cgu_clocks, ARRAY_SIZE(t20_cgu_clocks));
}

static void __init t10_cgu_init(struct device_node *np)
{
	t10_cgu_clocks_init();
	t20_cgu_register(np, t10_cgu_clocks, ARRAY_SIZE(t10_cgu_clocks));
}

/*
 * CGU has some children devices, this is useful for probing children devices
 * in the case where the device node is compatible with "simple-mfd".
 */
CLK_OF_DECLARE_DRIVER(t20_cgu, "ingenic,t20-cgu", t20_cgu_init);
CLK_OF_DECLARE_DRIVER(t10_cgu, "ingenic,t10-cgu", t10_cgu_init);
