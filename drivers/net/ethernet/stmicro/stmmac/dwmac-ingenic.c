// SPDX-License-Identifier: GPL-2.0
/*
 * dwmac-ingenic.c - Ingenic SoCs DWMAC specific glue layer
 *
 * Copyright (c) 2021 周琰杰 (Zhou Yanjie) <zhouyanjie@wanyeetech.com>
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_net.h>
#include <linux/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/stmmac.h>

#include "stmmac_platform.h"

#define MACPHYC_TXCLK_SEL_MASK		GENMASK(31, 31)
#define MACPHYC_TXCLK_SEL_OUTPUT	0x1
#define MACPHYC_TXCLK_SEL_INPUT		0x0
#define MACPHYC_MODE_SEL_MASK		GENMASK(31, 31)
#define MACPHYC_MODE_SEL_RMII		0x0
#define MACPHYC_TX_SEL_MASK			GENMASK(19, 19)
#define MACPHYC_TX_SEL_ORIGIN		0x0
#define MACPHYC_TX_SEL_DELAY		0x1
#define MACPHYC_TX_DELAY_MASK		GENMASK(18, 12)
#define MACPHYC_RX_SEL_MASK			GENMASK(11, 11)
#define MACPHYC_RX_SEL_ORIGIN		0x0
#define MACPHYC_RX_SEL_DELAY		0x1
#define MACPHYC_RX_DELAY_MASK		GENMASK(10, 4)
#define MACPHYC_SOFT_RST_MASK		GENMASK(3, 3)
#define MACPHYC_PHY_INFT_MASK		GENMASK(2, 0)

/* T21 MACPHYC bits for its internal PHY */
#define MACPHYC_T21_PHY_INTERNAL	BIT(23)
#define MACPHYC_T21_PHY_ENABLE		BIT(22)
#define MACPHYC_T21_CLK_MII		BIT(21)

/*
 * The internal PHY reports the identifier written to MACPHYP; this is the
 * one the Ingenic boot loader and BSP use
 */
#define T21_EPHY_ID			0xc8007016

#define T21_EPHY_CLK_SETTLE_MS		50
#define T21_EPHY_RESET_US		1000

/* A1 MACPHYC: the interface and, by link speed, what the TX clock is */
#define MACPHYC_A1_INTF_MASK		GENMASK(1, 0)
#define MACPHYC_A1_INTF_RGMII		1
#define MACPHYC_A1_INTF_RMII		2
#define MACPHYC_A1_TXCLK_MASK		GENMASK(31, 29)
#define MACPHYC_A1_TXCLK_1000		0x3
#define MACPHYC_A1_TXCLK_100		0x4
#define MACPHYC_A1_TXCLK_10		0x7

#define A1_RMII_PHY_RATE		50000000
#define A1_RGMII_PHY_RATE		25000000

#define MACPHYC_TX_DELAY_PS_MAX		2496
#define MACPHYC_TX_DELAY_PS_MIN		20

#define MACPHYC_RX_DELAY_PS_MAX		2496
#define MACPHYC_RX_DELAY_PS_MIN		20

#define INGENIC_MAC_RING_SIZE		128
#define INGENIC_MAC_TX_COAL_US		1000

enum ingenic_mac_version {
	ID_JZ4775,
	ID_X1000,
	ID_X1600,
	ID_X1830,
	ID_X2000,
	ID_A1,
};

struct ingenic_mac {
	const struct ingenic_soc_info *soc_info;
	struct plat_stmmacenet_data *plat_dat;
	struct device *dev;
	struct regmap *regmap;
	struct regmap *id_regmap;

	int rx_delay;
	int tx_delay;

	struct clk *phy_clk;
	struct clk *tx_clk;
};

struct ingenic_soc_info {
	enum ingenic_mac_version version;
	u32 mask;

	int (*set_mode)(struct ingenic_mac *mac, u8 phy_intf_sel);
	int (*init)(struct ingenic_mac *mac);
	void (*exit)(struct ingenic_mac *mac);

	u8 valid_phy_intf_sel;
};

static int jz4775_mac_set_mode(struct ingenic_mac *mac, u8 phy_intf_sel)
{
	unsigned int val;

	val = FIELD_PREP(MACPHYC_PHY_INFT_MASK, phy_intf_sel) |
	      FIELD_PREP(MACPHYC_TXCLK_SEL_MASK, MACPHYC_TXCLK_SEL_INPUT);

	/* Update MAC PHY control register */
	return regmap_update_bits(mac->regmap, 0, mac->soc_info->mask, val);
}

static int x1000_mac_set_mode(struct ingenic_mac *mac, u8 phy_intf_sel)
{
	/* Update MAC PHY control register */
	return regmap_update_bits(mac->regmap, 0, mac->soc_info->mask, 0);
}

static int x1600_mac_set_mode(struct ingenic_mac *mac, u8 phy_intf_sel)
{
	unsigned int val;

	val = FIELD_PREP(MACPHYC_PHY_INFT_MASK, phy_intf_sel);

	/* Update MAC PHY control register */
	return regmap_update_bits(mac->regmap, 0, mac->soc_info->mask, val);
}

static int x1830_mac_set_mode(struct ingenic_mac *mac, u8 phy_intf_sel)
{
	unsigned int val;

	val = FIELD_PREP(MACPHYC_MODE_SEL_MASK, MACPHYC_MODE_SEL_RMII) |
	      FIELD_PREP(MACPHYC_PHY_INFT_MASK, phy_intf_sel);

	/* Update MAC PHY control register */
	return regmap_update_bits(mac->regmap, 0, mac->soc_info->mask, val);
}

static int x2000_mac_set_mode(struct ingenic_mac *mac, u8 phy_intf_sel)
{
	unsigned int val;

	val = FIELD_PREP(MACPHYC_PHY_INFT_MASK, phy_intf_sel);

	if (phy_intf_sel == PHY_INTF_SEL_RMII) {
		val |= FIELD_PREP(MACPHYC_TX_SEL_MASK, MACPHYC_TX_SEL_ORIGIN) |
		       FIELD_PREP(MACPHYC_RX_SEL_MASK, MACPHYC_RX_SEL_ORIGIN);
	} else if (phy_intf_sel == PHY_INTF_SEL_RGMII) {
		if (mac->tx_delay == 0)
			val |= FIELD_PREP(MACPHYC_TX_SEL_MASK, MACPHYC_TX_SEL_ORIGIN);
		else
			val |= FIELD_PREP(MACPHYC_TX_SEL_MASK, MACPHYC_TX_SEL_DELAY) |
			       FIELD_PREP(MACPHYC_TX_DELAY_MASK, (mac->tx_delay + 9750) / 19500 - 1);

		if (mac->rx_delay == 0)
			val |= FIELD_PREP(MACPHYC_RX_SEL_MASK, MACPHYC_RX_SEL_ORIGIN);
		else
			val |= FIELD_PREP(MACPHYC_RX_SEL_MASK, MACPHYC_RX_SEL_DELAY) |
				   FIELD_PREP(MACPHYC_RX_DELAY_MASK, (mac->rx_delay + 9750) / 19500 - 1);
	}

	/* Update MAC PHY control register */
	return regmap_update_bits(mac->regmap, 0, mac->soc_info->mask, val);
}

static int a1_mac_set_mode(struct ingenic_mac *mac, u8 phy_intf_sel)
{
	unsigned int val;

	if (phy_intf_sel == PHY_INTF_SEL_RGMII)
		val = FIELD_PREP(MACPHYC_A1_INTF_MASK, MACPHYC_A1_INTF_RGMII);
	else
		val = FIELD_PREP(MACPHYC_A1_INTF_MASK, MACPHYC_A1_INTF_RMII);

	return regmap_update_bits(mac->regmap, 0, MACPHYC_A1_INTF_MASK, val);
}

static void a1_mac_fix_speed(void *bsp_priv, phy_interface_t interface,
			     int speed, unsigned int mode)
{
	struct ingenic_mac *mac = bsp_priv;
	unsigned long tx_rate;
	unsigned int txclk;
	int ret;

	switch (speed) {
	case SPEED_1000:
		tx_rate = 125000000;
		txclk = MACPHYC_A1_TXCLK_1000;
		break;
	case SPEED_100:
		tx_rate = 25000000;
		txclk = MACPHYC_A1_TXCLK_100;
		break;
	case SPEED_10:
		tx_rate = 2500000;
		txclk = MACPHYC_A1_TXCLK_10;
		break;
	default:
		return;
	}

	ret = clk_set_rate(mac->tx_clk, tx_rate);
	if (ret)
		dev_warn(mac->dev, "cannot set the TX clock to %lu Hz: %d\n",
			 tx_rate, ret);

	regmap_update_bits(mac->regmap, 0, MACPHYC_A1_TXCLK_MASK,
			   FIELD_PREP(MACPHYC_A1_TXCLK_MASK, txclk));
}

static int t21_mac_init(struct ingenic_mac *mac)
{
	int ret;

	ret = regmap_set_bits(mac->regmap, 0, MACPHYC_T21_CLK_MII);
	if (ret)
		return ret;

	msleep(T21_EPHY_CLK_SETTLE_MS);

	ret = regmap_write(mac->id_regmap, 0, T21_EPHY_ID);
	if (ret)
		return ret;

	ret = regmap_set_bits(mac->regmap, 0, MACPHYC_T21_PHY_INTERNAL |
			      MACPHYC_T21_PHY_ENABLE);
	if (ret)
		return ret;

	ret = regmap_set_bits(mac->regmap, 0, MACPHYC_SOFT_RST_MASK);
	if (ret)
		return ret;

	fsleep(T21_EPHY_RESET_US);

	return regmap_clear_bits(mac->regmap, 0, MACPHYC_SOFT_RST_MASK);
}

static void t21_mac_exit(struct ingenic_mac *mac)
{
	regmap_clear_bits(mac->regmap, 0, MACPHYC_T21_PHY_INTERNAL |
			  MACPHYC_T21_PHY_ENABLE);
}

static int ingenic_mac_init(struct device *dev, void *bsp_priv)
{
	struct ingenic_mac *mac = bsp_priv;

	return mac->soc_info->init(mac);
}

static void ingenic_mac_exit(struct device *dev, void *bsp_priv)
{
	struct ingenic_mac *mac = bsp_priv;

	mac->soc_info->exit(mac);
}

static int ingenic_set_phy_intf_sel(void *bsp_priv, u8 phy_intf_sel)
{
	struct ingenic_mac *mac = bsp_priv;

	if (!mac->soc_info->set_mode)
		return 0;

	if (phy_intf_sel >= BITS_PER_BYTE ||
	    ~mac->soc_info->valid_phy_intf_sel & BIT(phy_intf_sel))
		return -EINVAL;

	dev_dbg(mac->dev, "MAC PHY control register: interface %s\n",
		phy_modes(mac->plat_dat->phy_interface));

	return mac->soc_info->set_mode(mac, phy_intf_sel);
}

static int ingenic_mac_probe(struct platform_device *pdev)
{
	struct plat_stmmacenet_data *plat_dat;
	struct stmmac_resources stmmac_res;
	struct ingenic_mac *mac;
	const struct ingenic_soc_info *data;
	u32 tx_delay_ps, rx_delay_ps;
	int ret;

	ret = stmmac_get_platform_resources(pdev, &stmmac_res);
	if (ret)
		return ret;

	plat_dat = devm_stmmac_probe_config_dt(pdev, stmmac_res.mac);
	if (IS_ERR(plat_dat))
		return PTR_ERR(plat_dat);

	mac = devm_kzalloc_obj(&pdev->dev, *mac);
	if (!mac)
		return -ENOMEM;

	data = of_device_get_match_data(&pdev->dev);
	if (!data) {
		dev_err(&pdev->dev, "No of match data provided\n");
		return -EINVAL;
	}

	/* Get MAC PHY control register */
	mac->regmap = syscon_regmap_lookup_by_phandle(pdev->dev.of_node, "mode-reg");
	if (IS_ERR(mac->regmap)) {
		dev_err(&pdev->dev, "%s: Failed to get syscon regmap\n", __func__);
		return PTR_ERR(mac->regmap);
	}

	if (!of_property_read_u32(pdev->dev.of_node, "tx-clk-delay-ps", &tx_delay_ps)) {
		if (tx_delay_ps >= MACPHYC_TX_DELAY_PS_MIN &&
			tx_delay_ps <= MACPHYC_TX_DELAY_PS_MAX) {
			mac->tx_delay = tx_delay_ps * 1000;
		} else {
			dev_err(&pdev->dev, "Invalid TX clock delay: %dps\n", tx_delay_ps);
			return -EINVAL;
		}
	}

	if (!of_property_read_u32(pdev->dev.of_node, "rx-clk-delay-ps", &rx_delay_ps)) {
		if (rx_delay_ps >= MACPHYC_RX_DELAY_PS_MIN &&
			rx_delay_ps <= MACPHYC_RX_DELAY_PS_MAX) {
			mac->rx_delay = rx_delay_ps * 1000;
		} else {
			dev_err(&pdev->dev, "Invalid RX clock delay: %dps\n", rx_delay_ps);
			return -EINVAL;
		}
	}

	mac->soc_info = data;
	mac->dev = &pdev->dev;
	mac->plat_dat = plat_dat;

	if (data->version == ID_A1) {
		unsigned long phy_rate = plat_dat->phy_interface == PHY_INTERFACE_MODE_RGMII ?
					 A1_RGMII_PHY_RATE : A1_RMII_PHY_RATE;

		mac->phy_clk = devm_clk_get_enabled(&pdev->dev, "phy");
		if (IS_ERR(mac->phy_clk))
			return dev_err_probe(&pdev->dev, PTR_ERR(mac->phy_clk),
					     "Failed to get the PHY clock\n");

		mac->tx_clk = devm_clk_get_enabled(&pdev->dev, "tx");
		if (IS_ERR(mac->tx_clk))
			return dev_err_probe(&pdev->dev, PTR_ERR(mac->tx_clk),
					     "Failed to get the TX clock\n");

		ret = clk_set_rate(mac->phy_clk, phy_rate);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "Failed to set the PHY clock\n");

		/* The link speed sets the rate before the first frame */
		ret = clk_set_rate(mac->tx_clk, 25000000);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "Failed to set the TX clock\n");

		plat_dat->fix_mac_speed = a1_mac_fix_speed;
	}

	/* 512 entries need order 2 descriptor blocks and 2 MiB of RX pages,
	 * which fails on small cameras with fragmented memory. 128 cover about
	 * 15 ms of full size frames at 100 Mbit/s.
	 */
	plat_dat->dma_rx_size = INGENIC_MAC_RING_SIZE;
	plat_dat->dma_tx_size = INGENIC_MAC_RING_SIZE;

	/* Let the timer alone complete transmits: 1 ms is 8 full size frames at
	 * 100 Mbit/s. At 1 Gbit/s the ring could fill up in that time.
	 */
	if (plat_dat->phy_interface == PHY_INTERFACE_MODE_MII ||
	    plat_dat->phy_interface == PHY_INTERFACE_MODE_RMII)
		plat_dat->tx_coal_usecs = INGENIC_MAC_TX_COAL_US;

	plat_dat->bsp_priv = mac;
	plat_dat->set_phy_intf_sel = ingenic_set_phy_intf_sel;

	if (data->init) {
		/* Holds the identifier the SoC's internal PHY reports */
		mac->id_regmap = syscon_regmap_lookup_by_phandle(pdev->dev.of_node,
								 "ingenic,phy-id-reg");
		if (IS_ERR(mac->id_regmap))
			return dev_err_probe(&pdev->dev, PTR_ERR(mac->id_regmap),
					     "Failed to get PHY ID register\n");

		plat_dat->init = ingenic_mac_init;
		plat_dat->exit = ingenic_mac_exit;
	}

	return devm_stmmac_pltfr_probe(pdev, plat_dat, &stmmac_res);
}

static struct ingenic_soc_info jz4775_soc_info = {
	.version = ID_JZ4775,
	.mask = MACPHYC_TXCLK_SEL_MASK | MACPHYC_SOFT_RST_MASK | MACPHYC_PHY_INFT_MASK,

	.set_mode = jz4775_mac_set_mode,
	.valid_phy_intf_sel = BIT(PHY_INTF_SEL_GMII_MII) |
			      BIT(PHY_INTF_SEL_RGMII) |
			      BIT(PHY_INTF_SEL_RMII),
};

static struct ingenic_soc_info x1000_soc_info = {
	.version = ID_X1000,
	.mask = MACPHYC_SOFT_RST_MASK,

	.set_mode = x1000_mac_set_mode,
	.valid_phy_intf_sel = BIT(PHY_INTF_SEL_RMII),
};

static struct ingenic_soc_info x1600_soc_info = {
	.version = ID_X1600,
	.mask = MACPHYC_SOFT_RST_MASK | MACPHYC_PHY_INFT_MASK,

	.set_mode = x1600_mac_set_mode,
	.valid_phy_intf_sel = BIT(PHY_INTF_SEL_RMII),
};

static struct ingenic_soc_info x1830_soc_info = {
	.version = ID_X1830,
	.mask = MACPHYC_MODE_SEL_MASK | MACPHYC_SOFT_RST_MASK | MACPHYC_PHY_INFT_MASK,

	.set_mode = x1830_mac_set_mode,
	.valid_phy_intf_sel = BIT(PHY_INTF_SEL_RMII),
};

static struct ingenic_soc_info t21_soc_info = {
	.version = ID_X1830,
	.mask = MACPHYC_MODE_SEL_MASK | MACPHYC_SOFT_RST_MASK | MACPHYC_PHY_INFT_MASK,

	.set_mode = x1830_mac_set_mode,
	.init = t21_mac_init,
	.exit = t21_mac_exit,
	.valid_phy_intf_sel = BIT(PHY_INTF_SEL_GMII_MII),
};

static struct ingenic_soc_info x2000_soc_info = {
	.version = ID_X2000,
	.mask = MACPHYC_TX_SEL_MASK | MACPHYC_TX_DELAY_MASK | MACPHYC_RX_SEL_MASK |
			MACPHYC_RX_DELAY_MASK | MACPHYC_SOFT_RST_MASK | MACPHYC_PHY_INFT_MASK,

	.set_mode = x2000_mac_set_mode,
	.valid_phy_intf_sel = BIT(PHY_INTF_SEL_RGMII) |
			      BIT(PHY_INTF_SEL_RMII),
};

static struct ingenic_soc_info a1_soc_info = {
	.version = ID_A1,
	.mask = MACPHYC_A1_INTF_MASK | MACPHYC_A1_TXCLK_MASK,

	.set_mode = a1_mac_set_mode,
	.valid_phy_intf_sel = BIT(PHY_INTF_SEL_RGMII) |
			      BIT(PHY_INTF_SEL_RMII),
};

static const struct of_device_id ingenic_mac_of_matches[] = {
	{ .compatible = "ingenic,jz4775-mac", .data = &jz4775_soc_info },
	{ .compatible = "ingenic,x1000-mac", .data = &x1000_soc_info },
	{ .compatible = "ingenic,x1600-mac", .data = &x1600_soc_info },
	{ .compatible = "ingenic,x1830-mac", .data = &x1830_soc_info },
	{ .compatible = "ingenic,t10-mac", .data = &jz4775_soc_info },
	{ .compatible = "ingenic,t20-mac", .data = &jz4775_soc_info },
	{ .compatible = "ingenic,t21-mac", .data = &t21_soc_info },
	{ .compatible = "ingenic,t23-mac", .data = &x1830_soc_info },
	{ .compatible = "ingenic,t30-mac", .data = &x1830_soc_info },
	{ .compatible = "ingenic,t31-mac", .data = &x1830_soc_info },
	{ .compatible = "ingenic,t32-mac", .data = &x1830_soc_info },
	{ .compatible = "ingenic,t40-mac", .data = &x1830_soc_info },
	{ .compatible = "ingenic,t41-mac", .data = &x1830_soc_info },
	{ .compatible = "ingenic,x2000-mac", .data = &x2000_soc_info },
	{ .compatible = "ingenic,a1-mac", .data = &a1_soc_info },
	{ }
};
MODULE_DEVICE_TABLE(of, ingenic_mac_of_matches);

static struct platform_driver ingenic_mac_driver = {
	.probe		= ingenic_mac_probe,
	.driver		= {
		.name	= "ingenic-mac",
		.pm		= &stmmac_pltfr_pm_ops,
		.of_match_table = ingenic_mac_of_matches,
	},
};
module_platform_driver(ingenic_mac_driver);

MODULE_AUTHOR("周琰杰 (Zhou Yanjie) <zhouyanjie@wanyeetech.com>");
MODULE_DESCRIPTION("Ingenic SoCs DWMAC specific glue layer");
MODULE_LICENSE("GPL v2");
