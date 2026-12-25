// SPDX-License-Identifier: GPL-2.0
/*
 * Ingenic A1 HDMI PHY
 *
 * The PHY is of the Innosilicon kind that Rockchip's RK3328 has, with the
 * same register numbering and field layout (see phy-rockchip-inno-hdmi.c),
 * but its own power sequence and no tuning table. Its pre-PLL makes the pixel
 * clock for the display timing generator, which this driver provides as a
 * clock, and connects to the generator once the PHY is on.
 *
 * Copyright (C) 2026 Alfonso Gamboa <gtxent@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-hdmi.h>
#include <linux/regmap.h>

/* REG: 0x02 */
#define A1_PHY_PDATA_EN			BIT(0)
/* REG: 0xa0 */
#define A1_PHY_PCLK_VCO_DIV_5		BIT(1)
#define A1_PHY_PRE_PLL_POWER_DOWN	BIT(0)
/* REG: 0xa1 */
#define A1_PHY_PRE_PLL_PRE_DIV(x)	FIELD_PREP(GENMASK(5, 0), x)
/* REG: 0xa2 */
#define A1_PHY_SPREAD_SPECTRUM_DOWN	BIT(7)
#define A1_PHY_SPREAD_SPECTRUM_OFF	BIT(6)
#define A1_PHY_PRE_PLL_FRAC_DIV_OFF	GENMASK(5, 4)
#define A1_PHY_PRE_PLL_FB_DIV_11_8(x)	FIELD_PREP(GENMASK(3, 0), (x) >> 8)
/* REG: 0xa5 */
#define A1_PHY_PRE_PLL_PCLK_DIV_B(x)	FIELD_PREP(GENMASK(6, 5), x)
#define A1_PHY_PRE_PLL_PCLK_DIV_A(x)	FIELD_PREP(GENMASK(4, 0), x)
/* REG: 0xa6 */
#define A1_PHY_PRE_PLL_PCLK_DIV_C(x)	FIELD_PREP(GENMASK(6, 5), x)
#define A1_PHY_PRE_PLL_PCLK_DIV_D(x)	FIELD_PREP(GENMASK(4, 0), x)
/* REG: 0xa9 */
#define A1_PHY_PRE_PLL_LOCK_STATUS	BIT(0)
/* REG: 0xaa */
#define A1_PHY_POST_PLL_POST_DIV_ENABLE	GENMASK(3, 2)
#define A1_PHY_POST_PLL_REFCLK_SEL_TMDS	BIT(1)
#define A1_PHY_POST_PLL_POWER_DOWN	BIT(0)
/* REG: 0xaf */
#define A1_PHY_POST_PLL_LOCK_STATUS	BIT(0)
/* REG: 0xb0 */
#define A1_PHY_BANDGAP_ENABLE		BIT(2)
/* REG: 0xb2 */
#define A1_PHY_TMDS_DRIVER_ENABLE	GENMASK(3, 0)

#define A1_PHY_REG_02			0x02
#define A1_PHY_REG_PRE_PLL_CTRL		0xa0
#define A1_PHY_REG_PRE_PLL_PRE_DIV	0xa1
#define A1_PHY_REG_PRE_PLL_FB_11_8	0xa2
#define A1_PHY_REG_PRE_PLL_FB_7_0	0xa3
#define A1_PHY_REG_PRE_PLL_TMDS_DIV	0xa4
#define A1_PHY_REG_PRE_PLL_PCLK_AB	0xa5
#define A1_PHY_REG_PRE_PLL_PCLK_CD	0xa6
#define A1_PHY_REG_PRE_PLL_LOCK		0xa9
#define A1_PHY_REG_POST_PLL_CTRL	0xaa
#define A1_PHY_REG_POST_PLL_PRE_DIV	0xab
#define A1_PHY_REG_POST_PLL_FB_DIV	0xac
#define A1_PHY_REG_POST_PLL_POST_DIV	0xad
#define A1_PHY_REG_POST_PLL_LOCK	0xaf
#define A1_PHY_REG_BANDGAP		0xb0
#define A1_PHY_REG_TMDS_DRIVER		0xb2
#define A1_PHY_REG_FRAC_23_16		0xd1
#define A1_PHY_REG_FRAC_15_8		0xd2
#define A1_PHY_REG_FRAC_7_0		0xd3
/* no name in the databook: the values are the ones the PHY works with */
#define A1_PHY_REG_B4			0xb4
#define A1_PHY_REG_BE			0xbe
#define A1_PHY_REG_CC			0xcc

#define A1_PHY_MAX_REG			0xdf

#define A1_PHY_REF_RATE			24000000
/* The VCO of the pre-PLL runs between these rates */
#define A1_PHY_VCO_MIN			800000000
#define A1_PHY_VCO_MAX			2400000000ULL
#define A1_PHY_MIN_RATE			25000000
#define A1_PHY_MAX_RATE			297000000

/* The pre-PLL's settings: the pixel clock is the VCO over a divider of 8, 16 or 32 */
struct a1_hdmi_phy_pll {
	u16 fbdiv;
	u32 frac;
	u8 tmds_div;		/* REG 0xa4 */
	u8 pclk_div_b;
	u8 pclk_div_c;
	u8 pclk_div_d;
	u8 post_prediv;		/* REG 0xab */
	u8 post_fbdiv;		/* REG 0xac */
	u8 post_div;		/* REG 0xad */
};

struct a1_hdmi_phy {
	struct device *dev;
	struct regmap *regmap;
	struct clk *pixel;
	struct clk *vdev;
	struct clk *phyclk;
	struct clk_hw hw;
	unsigned long rate;
	unsigned long tmds_rate;
};

static inline struct a1_hdmi_phy *to_a1_hdmi_phy(struct clk_hw *hw)
{
	return container_of(hw, struct a1_hdmi_phy, hw);
}

/* The databook numbers the registers one by one, they are 32 bits apart */
static void a1_phy_write(struct a1_hdmi_phy *phy, u32 reg, u8 val)
{
	regmap_write(phy->regmap, reg * 4, val);
}

static void a1_phy_update_bits(struct a1_hdmi_phy *phy, u32 reg, u8 mask,
			       u8 val)
{
	regmap_update_bits(phy->regmap, reg * 4, mask, val);
}

/*
 * The pixel clock, from the 24 MHz reference: VCO = reference * (fbdiv +
 * frac / 2^24), pixel clock = VCO / divider, with a VCO of at least 800 MHz;
 * 74.25 and 148.5 MHz (and their 1/1.001 siblings) keep a VCO of 2376 MHz,
 * as the boot loader does. The post PLL makes five times the TMDS clock
 * from it.
 */
static int a1_hdmi_phy_calc(unsigned long long rate, struct a1_hdmi_phy_pll *pll)
{
	unsigned int div;
	u64 vco, fb;

	if (rate < A1_PHY_MIN_RATE || rate > A1_PHY_MAX_RATE)
		return -EINVAL;

	if (abs((long long)rate - 74250000) < 200000)
		div = 32;
	else if (abs((long long)rate - 148500000) < 400000)
		div = 16;
	else
		for (div = 8; div < 32 && rate * div < A1_PHY_VCO_MIN; div *= 2)
			;

	vco = rate * div;
	if (vco < A1_PHY_VCO_MIN || vco > A1_PHY_VCO_MAX)
		return -EINVAL;

	fb = div_u64_rem(vco, A1_PHY_REF_RATE, &pll->frac);
	pll->fbdiv = fb;
	pll->frac = DIV_ROUND_CLOSEST_ULL((u64)pll->frac << 24, A1_PHY_REF_RATE);

	switch (div) {
	case 32:
		pll->tmds_div = 0x1a;
		pll->pclk_div_b = 2;
		pll->pclk_div_c = 3;
		pll->pclk_div_d = 4;
		break;
	case 16:
		pll->tmds_div = 0x15;
		pll->pclk_div_b = 0;
		pll->pclk_div_c = 3;
		pll->pclk_div_d = 4;
		break;
	default:
		pll->tmds_div = 0x10;
		pll->pclk_div_b = 0;
		pll->pclk_div_c = 2;
		pll->pclk_div_d = 2;
		break;
	}

	/* the post PLL: 5 * rate = rate * fbdiv / prediv / divider */
	pll->post_prediv = 1;
	if (rate < 35000000) {
		pll->post_fbdiv = 40;
		pll->post_div = 0x0b;
	} else if (rate <= 75000000) {
		pll->post_fbdiv = 20;
		pll->post_div = 0x09;
	} else if (rate <= 200000000) {
		pll->post_fbdiv = 10;
		pll->post_div = 0x08;
	} else {
		pll->post_prediv = 2;
		pll->post_fbdiv = 20;
		pll->post_div = 0x08;
	}

	return 0;
}

static int a1_hdmi_phy_clk_determine_rate(struct clk_hw *hw,
					  struct clk_rate_request *req)
{
	struct a1_hdmi_phy_pll pll;

	if (a1_hdmi_phy_calc(req->rate, &pll))
		return -EINVAL;

	return 0;
}

static int a1_hdmi_phy_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				    unsigned long parent_rate)
{
	to_a1_hdmi_phy(hw)->rate = rate;

	return 0;
}

static unsigned long a1_hdmi_phy_clk_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	return to_a1_hdmi_phy(hw)->rate;
}

/* The PLL itself is set up when the PHY is powered on */
static const struct clk_ops a1_hdmi_phy_clk_ops = {
	.determine_rate	= a1_hdmi_phy_clk_determine_rate,
	.set_rate	= a1_hdmi_phy_clk_set_rate,
	.recalc_rate	= a1_hdmi_phy_clk_recalc_rate,
};

static int a1_hdmi_phy_validate(struct phy *phy, enum phy_mode mode,
				int submode, union phy_configure_opts *opts)
{
	struct a1_hdmi_phy_pll pll;

	if (mode != PHY_MODE_HDMI || submode != PHY_HDMI_MODE_TMDS || !opts)
		return -EINVAL;

	return a1_hdmi_phy_calc(opts->hdmi.tmds_char_rate, &pll);
}

static int a1_hdmi_phy_configure(struct phy *phy, union phy_configure_opts *opts)
{
	struct a1_hdmi_phy *a1 = phy_get_drvdata(phy);
	int ret;

	ret = a1_hdmi_phy_validate(phy, PHY_MODE_HDMI, PHY_HDMI_MODE_TMDS, opts);
	if (ret)
		return ret;

	a1->tmds_rate = opts->hdmi.tmds_char_rate;

	return 0;
}

static int a1_hdmi_phy_power_on(struct phy *phy)
{
	struct a1_hdmi_phy *a1 = phy_get_drvdata(phy);
	struct a1_hdmi_phy_pll pll;
	unsigned int val;
	int ret;

	ret = a1_hdmi_phy_calc(a1->tmds_rate, &pll);
	if (ret)
		return ret;

	/* the bandgap first: the PLLs and the receiver sense work from it */
	a1_phy_update_bits(a1, A1_PHY_REG_BANDGAP, A1_PHY_BANDGAP_ENABLE,
			   A1_PHY_BANDGAP_ENABLE);
	a1_phy_write(a1, A1_PHY_REG_CC, 0x0f);

	a1_phy_update_bits(a1, A1_PHY_REG_PRE_PLL_CTRL,
			   A1_PHY_PRE_PLL_POWER_DOWN, 0);
	a1_phy_update_bits(a1, A1_PHY_REG_POST_PLL_CTRL,
			   A1_PHY_POST_PLL_POWER_DOWN, 0);

	a1_phy_write(a1, A1_PHY_REG_PRE_PLL_PRE_DIV, A1_PHY_PRE_PLL_PRE_DIV(1));
	a1_phy_write(a1, A1_PHY_REG_PRE_PLL_FB_11_8,
		     A1_PHY_SPREAD_SPECTRUM_DOWN | A1_PHY_SPREAD_SPECTRUM_OFF |
		     (pll.frac ? 0 : A1_PHY_PRE_PLL_FRAC_DIV_OFF) |
		     A1_PHY_PRE_PLL_FB_DIV_11_8(pll.fbdiv));
	a1_phy_write(a1, A1_PHY_REG_PRE_PLL_FB_7_0, pll.fbdiv & 0xff);
	a1_phy_write(a1, A1_PHY_REG_PRE_PLL_TMDS_DIV, pll.tmds_div);
	a1_phy_write(a1, A1_PHY_REG_PRE_PLL_PCLK_AB,
		     A1_PHY_PRE_PLL_PCLK_DIV_B(pll.pclk_div_b) |
		     A1_PHY_PRE_PLL_PCLK_DIV_A(1));
	a1_phy_write(a1, A1_PHY_REG_PRE_PLL_PCLK_CD,
		     A1_PHY_PRE_PLL_PCLK_DIV_C(pll.pclk_div_c) |
		     A1_PHY_PRE_PLL_PCLK_DIV_D(pll.pclk_div_d));
	a1_phy_update_bits(a1, A1_PHY_REG_PRE_PLL_CTRL, A1_PHY_PCLK_VCO_DIV_5, 0);
	a1_phy_write(a1, A1_PHY_REG_FRAC_23_16, pll.frac >> 16);
	a1_phy_write(a1, A1_PHY_REG_FRAC_15_8, pll.frac >> 8);
	a1_phy_write(a1, A1_PHY_REG_FRAC_7_0, pll.frac);

	a1_phy_update_bits(a1, A1_PHY_REG_POST_PLL_CTRL,
			   A1_PHY_POST_PLL_POST_DIV_ENABLE,
			   A1_PHY_POST_PLL_POST_DIV_ENABLE);
	a1_phy_write(a1, A1_PHY_REG_POST_PLL_PRE_DIV, pll.post_prediv);
	a1_phy_write(a1, A1_PHY_REG_POST_PLL_FB_DIV, pll.post_fbdiv);
	a1_phy_write(a1, A1_PHY_REG_POST_PLL_POST_DIV, pll.post_div);

	ret = regmap_read_poll_timeout(a1->regmap, A1_PHY_REG_PRE_PLL_LOCK * 4,
				       val, val & A1_PHY_PRE_PLL_LOCK_STATUS,
				       1000, 30000);
	if (ret) {
		dev_err(a1->dev, "Pre-PLL locking failed\n");
		goto err_off;
	}

	ret = regmap_read_poll_timeout(a1->regmap, A1_PHY_REG_POST_PLL_LOCK * 4,
				       val, val & A1_PHY_POST_PLL_LOCK_STATUS,
				       1000, 30000);
	if (ret) {
		dev_err(a1->dev, "Post-PLL locking failed\n");
		goto err_off;
	}

	a1_phy_write(a1, A1_PHY_REG_B4, 0x07);
	a1_phy_write(a1, A1_PHY_REG_BE, 0x70);
	a1_phy_write(a1, A1_PHY_REG_TMDS_DRIVER, A1_PHY_TMDS_DRIVER_ENABLE);

	a1_phy_update_bits(a1, A1_PHY_REG_02, A1_PHY_PDATA_EN, 0);
	usleep_range(1000, 2000);
	a1_phy_update_bits(a1, A1_PHY_REG_02, A1_PHY_PDATA_EN, A1_PHY_PDATA_EN);

	ret = clk_set_rate(a1->phyclk, a1->tmds_rate);
	if (ret)
		goto err_off;

	ret = clk_set_parent(a1->pixel, a1->phyclk);
	if (ret) {
		dev_err(a1->dev, "Cannot switch the pixel clock: %d\n", ret);
		goto err_off;
	}

	return 0;

err_off:
	a1_phy_write(a1, A1_PHY_REG_TMDS_DRIVER, 0);
	a1_phy_update_bits(a1, A1_PHY_REG_PRE_PLL_CTRL,
			   A1_PHY_PRE_PLL_POWER_DOWN, A1_PHY_PRE_PLL_POWER_DOWN);
	a1_phy_update_bits(a1, A1_PHY_REG_POST_PLL_CTRL,
			   A1_PHY_POST_PLL_POWER_DOWN, A1_PHY_POST_PLL_POWER_DOWN);

	return ret;
}

static int a1_hdmi_phy_power_off(struct phy *phy)
{
	struct a1_hdmi_phy *a1 = phy_get_drvdata(phy);

	/* the timing generator must not lose its clock: give it the divider's */
	clk_set_rate(a1->vdev, a1->tmds_rate);
	clk_set_parent(a1->pixel, a1->vdev);

	a1_phy_write(a1, A1_PHY_REG_TMDS_DRIVER, 0);
	a1_phy_write(a1, A1_PHY_REG_BE, 0);
	a1_phy_write(a1, A1_PHY_REG_B4, 0);
	a1_phy_update_bits(a1, A1_PHY_REG_PRE_PLL_CTRL,
			   A1_PHY_PRE_PLL_POWER_DOWN, A1_PHY_PRE_PLL_POWER_DOWN);
	a1_phy_update_bits(a1, A1_PHY_REG_POST_PLL_CTRL,
			   A1_PHY_POST_PLL_POWER_DOWN, A1_PHY_POST_PLL_POWER_DOWN);
	a1_phy_write(a1, A1_PHY_REG_CC, 0);
	a1_phy_update_bits(a1, A1_PHY_REG_BANDGAP, A1_PHY_BANDGAP_ENABLE, 0);

	return 0;
}

static const struct phy_ops a1_hdmi_phy_ops = {
	.validate	= a1_hdmi_phy_validate,
	.configure	= a1_hdmi_phy_configure,
	.power_on	= a1_hdmi_phy_power_on,
	.power_off	= a1_hdmi_phy_power_off,
	.owner		= THIS_MODULE,
};

static const struct regmap_config a1_hdmi_phy_regmap_config = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= A1_PHY_MAX_REG * 4,
};

static int a1_hdmi_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {};
	struct a1_hdmi_phy *a1;
	struct phy_provider *provider;
	struct phy *phy;
	void __iomem *regs;
	struct clk *clk;
	int ret;

	a1 = devm_kzalloc(dev, sizeof(*a1), GFP_KERNEL);
	if (!a1)
		return -ENOMEM;

	a1->dev = dev;

	regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	/* the reference, and the gates of the blocks that the registers sit behind */
	clk = devm_clk_get_enabled(dev, "ref");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no reference clock\n");

	clk = devm_clk_get_enabled(dev, "hdmi");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no transmitter gate\n");

	clk = devm_clk_get_enabled(dev, "vde");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no display gate\n");

	a1->regmap = devm_regmap_init_mmio(dev, regs, &a1_hdmi_phy_regmap_config);
	if (IS_ERR(a1->regmap))
		return PTR_ERR(a1->regmap);

	a1->pixel = devm_clk_get(dev, "pixel");
	if (IS_ERR(a1->pixel))
		return dev_err_probe(dev, PTR_ERR(a1->pixel), "no pixel clock\n");

	a1->vdev = devm_clk_get(dev, "vdev");
	if (IS_ERR(a1->vdev))
		return dev_err_probe(dev, PTR_ERR(a1->vdev), "no divider clock\n");

	/* The clock controller refers to this clock by the name in the DT */
	init.name = "hdmiphy";
	of_property_read_string(dev->of_node, "clock-output-names", &init.name);
	init.ops = &a1_hdmi_phy_clk_ops;
	a1->hw.init = &init;

	ret = devm_clk_hw_register(dev, &a1->hw);
	if (ret)
		return ret;

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &a1->hw);
	if (ret)
		return ret;

	a1->phyclk = devm_clk_hw_get_clk(dev, &a1->hw, NULL);
	if (IS_ERR(a1->phyclk))
		return PTR_ERR(a1->phyclk);

	phy = devm_phy_create(dev, NULL, &a1_hdmi_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "cannot create the PHY\n");

	phy_set_drvdata(phy, a1);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id a1_hdmi_phy_of_match[] = {
	{ .compatible = "ingenic,a1-hdmi-phy" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, a1_hdmi_phy_of_match);

static struct platform_driver a1_hdmi_phy_driver = {
	.probe	= a1_hdmi_phy_probe,
	.driver	= {
		.name			= "ingenic-a1-hdmi-phy",
		.of_match_table		= a1_hdmi_phy_of_match,
		/* the transmitter holds the PHY, and the clock gates stay open */
		.suppress_bind_attrs	= true,
	},
};
module_platform_driver(a1_hdmi_phy_driver);

MODULE_DESCRIPTION("Ingenic A1 HDMI PHY driver");
MODULE_LICENSE("GPL");
