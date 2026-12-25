// SPDX-License-Identifier: GPL-2.0
/* Copyright (C) 2011-2013 Freescale Semiconductor, Inc.
 * Copyright (C) 2019, 2020 Paul Boddie <paul@boddie.org.uk>
 *
 * Derived from dw_hdmi-imx.c with i.MX portions removed.
 */

#include <linux/clk.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-hdmi.h>
#include <linux/platform_device.h>

#include <drm/bridge/dw_hdmi.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>

static const struct dw_hdmi_mpll_config ingenic_mpll_cfg[] = {
	{ 45250000,  { { 0x01e0, 0x0000 }, { 0x21e1, 0x0000 }, { 0x41e2, 0x0000 } } },
	{ 92500000,  { { 0x0140, 0x0005 }, { 0x2141, 0x0005 }, { 0x4142, 0x0005 } } },
	{ 148500000, { { 0x00a0, 0x000a }, { 0x20a1, 0x000a }, { 0x40a2, 0x000a } } },
	{ 216000000, { { 0x00a0, 0x000a }, { 0x2001, 0x000f }, { 0x4002, 0x000f } } },
	{ ~0UL,      { { 0x0000, 0x0000 }, { 0x0000, 0x0000 }, { 0x0000, 0x0000 } } }
};

static const struct dw_hdmi_curr_ctrl ingenic_cur_ctr[] = {
	/*pixelclk     bpp8    bpp10   bpp12 */
	{ 54000000,  { 0x091c, 0x091c, 0x06dc } },
	{ 58400000,  { 0x091c, 0x06dc, 0x06dc } },
	{ 72000000,  { 0x06dc, 0x06dc, 0x091c } },
	{ 74250000,  { 0x06dc, 0x0b5c, 0x091c } },
	{ 118800000, { 0x091c, 0x091c, 0x06dc } },
	{ 216000000, { 0x06dc, 0x0b5c, 0x091c } },
	{ ~0UL,      { 0x0000, 0x0000, 0x0000 } },
};

/*
 * Resistance term 133Ohm Cfg
 * PREEMP config 0.00
 * TX/CK level 10
 */
static const struct dw_hdmi_phy_config ingenic_phy_config[] = {
	/*pixelclk   symbol   term   vlev */
	{ 216000000, 0x800d, 0x0005, 0x01ad},
	{ ~0UL,      0x0000, 0x0000, 0x0000}
};

static enum drm_mode_status
ingenic_dw_hdmi_mode_valid(struct dw_hdmi *hdmi, void *data,
			   const struct drm_display_info *info,
			   const struct drm_display_mode *mode)
{
	if (mode->clock < 13500)
		return MODE_CLOCK_LOW;
	/* FIXME: Hardware is capable of 270MHz, but setup data is missing. */
	if (mode->clock > 216000)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

/*
 * The A1's HDMI PHY is not a Synopsys one: a PHY driver sets it up from the
 * TMDS rate. The pixel clock is the TMDS rate at 8 bits per colour.
 */
#define INGENIC_A1_DW_HDMI_MAX_CLOCK	297000

struct ingenic_dw_hdmi_a1 {
	struct dw_hdmi_plat_data plat_data;
	struct phy *phy;
};

static int ingenic_a1_hdmi_phy_configure(struct phy *phy,
					 const struct drm_display_mode *mode)
{
	union phy_configure_opts opts = {
		.hdmi.tmds_char_rate = mode->clock * 1000ULL,
		.hdmi.bpc = 8,
	};

	return phy_configure(phy, &opts);
}

static int ingenic_a1_hdmi_phy_init(struct dw_hdmi *hdmi, void *data,
				    const struct drm_display_info *display,
				    const struct drm_display_mode *mode)
{
	struct ingenic_dw_hdmi_a1 *a1 = data;
	int ret;

	dw_hdmi_phy_gen1_reset(hdmi);

	ret = phy_set_mode_ext(a1->phy, PHY_MODE_HDMI, PHY_HDMI_MODE_TMDS);
	if (ret)
		return ret;

	ret = ingenic_a1_hdmi_phy_configure(a1->phy, mode);
	if (ret)
		return ret;

	return phy_power_on(a1->phy);
}

static void ingenic_a1_hdmi_phy_disable(struct dw_hdmi *hdmi, void *data)
{
	struct ingenic_dw_hdmi_a1 *a1 = data;

	phy_power_off(a1->phy);
}

static void ingenic_a1_hdmi_phy_setup_hpd(struct dw_hdmi *hdmi, void *data)
{
	/* the PHY answers once it is out of reset */
	dw_hdmi_phy_gen1_reset(hdmi);

	dw_hdmi_phy_setup_hpd(hdmi, data);
}

/*
 * The transmitter reads no receiver sense out of the PHY while it runs, and
 * powers the PHY down on the first interrupt that says there is none: leave
 * only the hot plug detection to it.
 */
static void ingenic_a1_hdmi_phy_update_hpd(struct dw_hdmi *hdmi, void *data,
					   bool force, bool disabled,
					   bool rxsense)
{
	dw_hdmi_phy_update_hpd(hdmi, data, force, disabled, false);
}

static const struct dw_hdmi_phy_ops ingenic_a1_hdmi_phy_ops = {
	.init		= ingenic_a1_hdmi_phy_init,
	.disable	= ingenic_a1_hdmi_phy_disable,
	.read_hpd	= dw_hdmi_phy_read_hpd,
	.update_hpd	= ingenic_a1_hdmi_phy_update_hpd,
	.setup_hpd	= ingenic_a1_hdmi_phy_setup_hpd,
};

static enum drm_mode_status
ingenic_a1_dw_hdmi_mode_valid(struct dw_hdmi *hdmi, void *data,
			      const struct drm_display_info *info,
			      const struct drm_display_mode *mode)
{
	struct ingenic_dw_hdmi_a1 *a1 = data;
	union phy_configure_opts opts = {
		.hdmi.tmds_char_rate = mode->clock * 1000ULL,
		.hdmi.bpc = 8,
	};

	if (mode->clock > INGENIC_A1_DW_HDMI_MAX_CLOCK)
		return MODE_CLOCK_HIGH;

	if (phy_validate(a1->phy, PHY_MODE_HDMI, PHY_HDMI_MODE_TMDS, &opts))
		return MODE_NOCLOCK;

	return MODE_OK;
}

static struct dw_hdmi_plat_data ingenic_dw_hdmi_plat_data = {
	.mpll_cfg   = ingenic_mpll_cfg,
	.cur_ctr    = ingenic_cur_ctr,
	.phy_config = ingenic_phy_config,
	.mode_valid = ingenic_dw_hdmi_mode_valid,
	.output_port	= 1,
};

static const struct of_device_id ingenic_dw_hdmi_dt_ids[] = {
	{ .compatible = "ingenic,jz4780-dw-hdmi" },
	{ .compatible = "ingenic,a1-dw-hdmi", .data = &ingenic_a1_hdmi_phy_ops },
	{ /* Sentinel */ },
};
MODULE_DEVICE_TABLE(of, ingenic_dw_hdmi_dt_ids);

static void ingenic_dw_hdmi_cleanup(void *data)
{
	struct dw_hdmi *hdmi = (struct dw_hdmi *)data;

	dw_hdmi_remove(hdmi);
}

static int ingenic_dw_hdmi_probe(struct platform_device *pdev)
{
	const struct dw_hdmi_plat_data *plat_data = &ingenic_dw_hdmi_plat_data;
	struct dw_hdmi *hdmi;

	if (of_device_get_match_data(&pdev->dev)) {
		struct ingenic_dw_hdmi_a1 *a1;
		struct clk *vde;

		a1 = devm_kzalloc(&pdev->dev, sizeof(*a1), GFP_KERNEL);
		if (!a1)
			return -ENOMEM;

		/* The transmitter sits behind the display block's gate */
		vde = devm_clk_get_enabled(&pdev->dev, "vde");
		if (IS_ERR(vde))
			return dev_err_probe(&pdev->dev, PTR_ERR(vde),
					     "Cannot get the display clock\n");

		a1->phy = devm_phy_get(&pdev->dev, "hdmi");
		if (IS_ERR(a1->phy))
			return dev_err_probe(&pdev->dev, PTR_ERR(a1->phy),
					     "Cannot get the PHY\n");

		a1->plat_data.phy_ops = &ingenic_a1_hdmi_phy_ops;
		a1->plat_data.phy_name = "Ingenic A1 HDMI PHY";
		a1->plat_data.phy_data = a1;
		a1->plat_data.priv_data = a1;
		a1->plat_data.mode_valid = ingenic_a1_dw_hdmi_mode_valid;
		a1->plat_data.output_port = 1;
		plat_data = &a1->plat_data;
	}

	hdmi = dw_hdmi_probe(pdev, plat_data);
	if (IS_ERR(hdmi))
		return PTR_ERR(hdmi);

	return devm_add_action_or_reset(&pdev->dev, ingenic_dw_hdmi_cleanup, hdmi);
}

static struct platform_driver ingenic_dw_hdmi_driver = {
	.probe  = ingenic_dw_hdmi_probe,
	.driver = {
		.name = "dw-hdmi-ingenic",
		.of_match_table = ingenic_dw_hdmi_dt_ids,
		/* the PHY and the display gate stay open under the transmitter */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(ingenic_dw_hdmi_driver);

MODULE_DESCRIPTION("JZ4780 and A1 Specific DW-HDMI Driver Extension");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:dw-hdmi-ingenic");
