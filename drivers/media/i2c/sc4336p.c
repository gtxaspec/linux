// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC4336P 2560x1440 RAW10 MIPI CSI-2 image sensor
 *
 * The register sequence and the analogue gain steps are those of the
 * sensor vendor's driver. Analogue gain is exposed in linear Q10 units
 * (1024 = 1.0x) and the driver rounds a request down to the nearest step
 * the sensor has, so a consumer reads back the gain the sensor really has.
 *
 * Copyright 2026 gtxaspec
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/math64.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define SC4336P_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC4336P_REG_STREAM		CCI_REG8(0x0100)
#define SC4336P_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC4336P_CHIP_ID			0x9c42
#define SC4336P_REG_VTS			CCI_REG16(0x320e)
#define SC4336P_REG_FLIP			CCI_REG8(0x3221)
#define SC4336P_FLIP_MIRROR		GENMASK(2, 1)
#define SC4336P_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC4336P_REG_EXPOSURE		CCI_REG24(0x3e00)
/* Low exposure times want a different value here (the vendor driver's 0x3812 gating) */
#define SC4336P_REG_GATE			CCI_REG8(0x3812)
#define SC4336P_REG_LOW_EXPO		CCI_REG8(0x338f)
#define SC4336P_LOW_EXPO_SHORT_US	5000
#define SC4336P_LOW_EXPO_LONG_US	10000
#define SC4336P_REG_GAIN_COARSE		CCI_REG8(0x3e09)
#define SC4336P_REG_GAIN_FINE		CCI_REG8(0x3e07)

#define SC4336P_WIDTH			2560
#define SC4336P_HEIGHT			1440
#define SC4336P_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC4336P_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 630 Mbit/s carry 126 Mpixel/s of RAW10 */
#define SC4336P_LINK_FREQ		315000000
#define SC4336P_PIXEL_RATE		(126 * HZ_PER_MHZ)
#define SC4336P_HTS			2800
/* 1500 lines of 2800 pixel clocks make 30 fps, the fastest the sensor mode runs */
#define SC4336P_VTS_MIN			1500
#define SC4336P_VTS_DEF			1500
#define SC4336P_VTS_MAX			0xffff
#define SC4336P_EXPOSURE_MIN		2
#define SC4336P_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * The gain is a coarse factor (reg 0x3e09) times a fine factor in 1/128
 * steps of 4, 0x80..0xfc (reg 0x3e07): 160 steps up to 31.5x, and 32x as the
 * last step, which only exists with the fine factor at 0x80.
 */
#define SC4336P_GAIN_UNITY		1024
#define SC4336P_GAIN_FINE_MIN		0x80
#define SC4336P_GAIN_FINE_MAX		0xfc
#define SC4336P_GAIN_FINE_STEP		4
#define SC4336P_GAIN_MAX			32768

struct sc4336p_coarse {
	u8 reg;
	u8 factor;
};

static const struct sc4336p_coarse sc4336p_coarse[] = {
	{ 0x00, 1 }, { 0x08, 2 }, { 0x09, 4 }, { 0x0b, 8 }, { 0x0f, 16 },
	{ 0x1f, 32 },
};

/* 2 lanes, 24 MHz xclk, 630 Mbit/s per lane, 126 MHz pixel clock, 30 fps */
static const struct cci_reg_sequence sc4336p_2560x1440_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x301f), 0x05 },
	{ CCI_REG8(0x3021), 0x07 },
	{ CCI_REG8(0x5f00), 0x40 },
	{ CCI_REG8(0x30b8), 0x44 },
	{ CCI_REG8(0x320c), 0x0a },
	{ CCI_REG8(0x320d), 0xf0 },
	{ CCI_REG8(0x320e), 0x05 },
	{ CCI_REG8(0x320f), 0xdc },
	{ CCI_REG8(0x3253), 0x10 },
	{ CCI_REG8(0x3301), 0x0a },
	{ CCI_REG8(0x3302), 0xff },
	{ CCI_REG8(0x3305), 0x00 },
	{ CCI_REG8(0x3306), 0x90 },
	{ CCI_REG8(0x3308), 0x08 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0xb0 },
	{ CCI_REG8(0x330d), 0xf0 },
	{ CCI_REG8(0x3314), 0x14 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3334), 0x40 },
	{ CCI_REG8(0x335e), 0x06 },
	{ CCI_REG8(0x335f), 0x0a },
	{ CCI_REG8(0x3364), 0x5e },
	{ CCI_REG8(0x337d), 0x0e },
	{ CCI_REG8(0x338f), 0x20 },
	{ CCI_REG8(0x3390), 0x08 },
	{ CCI_REG8(0x3391), 0x09 },
	{ CCI_REG8(0x3392), 0x0f },
	{ CCI_REG8(0x3393), 0x18 },
	{ CCI_REG8(0x3394), 0x60 },
	{ CCI_REG8(0x3395), 0xff },
	{ CCI_REG8(0x3396), 0x08 },
	{ CCI_REG8(0x3397), 0x09 },
	{ CCI_REG8(0x3398), 0x0f },
	{ CCI_REG8(0x3399), 0x0a },
	{ CCI_REG8(0x339a), 0x18 },
	{ CCI_REG8(0x339b), 0x60 },
	{ CCI_REG8(0x339c), 0xff },
	{ CCI_REG8(0x33a2), 0x04 },
	{ CCI_REG8(0x33ad), 0x0c },
	{ CCI_REG8(0x33b2), 0x40 },
	{ CCI_REG8(0x33b3), 0x30 },
	{ CCI_REG8(0x33f8), 0x00 },
	{ CCI_REG8(0x33f9), 0xb0 },
	{ CCI_REG8(0x33fa), 0x00 },
	{ CCI_REG8(0x33fb), 0xf8 },
	{ CCI_REG8(0x33fc), 0x09 },
	{ CCI_REG8(0x33fd), 0x1f },
	{ CCI_REG8(0x349f), 0x03 },
	{ CCI_REG8(0x34a6), 0x09 },
	{ CCI_REG8(0x34a7), 0x1f },
	{ CCI_REG8(0x34a8), 0x28 },
	{ CCI_REG8(0x34a9), 0x28 },
	{ CCI_REG8(0x34aa), 0x01 },
	{ CCI_REG8(0x34ab), 0xe0 },
	{ CCI_REG8(0x34ac), 0x02 },
	{ CCI_REG8(0x34ad), 0x28 },
	{ CCI_REG8(0x34f8), 0x1f },
	{ CCI_REG8(0x34f9), 0x20 },
	{ CCI_REG8(0x3630), 0xc0 },
	{ CCI_REG8(0x3631), 0x84 },
	{ CCI_REG8(0x3632), 0x54 },
	{ CCI_REG8(0x3633), 0x44 },
	{ CCI_REG8(0x3637), 0x49 },
	{ CCI_REG8(0x363f), 0xc0 },
	{ CCI_REG8(0x3641), 0x28 },
	{ CCI_REG8(0x3670), 0x56 },
	{ CCI_REG8(0x3674), 0xb0 },
	{ CCI_REG8(0x3675), 0xa0 },
	{ CCI_REG8(0x3676), 0xa0 },
	{ CCI_REG8(0x3677), 0x84 },
	{ CCI_REG8(0x3678), 0x88 },
	{ CCI_REG8(0x3679), 0x8d },
	{ CCI_REG8(0x367c), 0x09 },
	{ CCI_REG8(0x367d), 0x0b },
	{ CCI_REG8(0x367e), 0x08 },
	{ CCI_REG8(0x367f), 0x0f },
	{ CCI_REG8(0x3696), 0x24 },
	{ CCI_REG8(0x3697), 0x34 },
	{ CCI_REG8(0x3698), 0x34 },
	{ CCI_REG8(0x36a0), 0x0f },
	{ CCI_REG8(0x36a1), 0x1f },
	{ CCI_REG8(0x36b0), 0x81 },
	{ CCI_REG8(0x36b1), 0x83 },
	{ CCI_REG8(0x36b2), 0x85 },
	{ CCI_REG8(0x36b3), 0x8b },
	{ CCI_REG8(0x36b4), 0x09 },
	{ CCI_REG8(0x36b5), 0x0b },
	{ CCI_REG8(0x36b6), 0x0f },
	{ CCI_REG8(0x370f), 0x01 },
	{ CCI_REG8(0x3722), 0x09 },
	{ CCI_REG8(0x3724), 0x21 },
	{ CCI_REG8(0x3771), 0x09 },
	{ CCI_REG8(0x3772), 0x05 },
	{ CCI_REG8(0x3773), 0x05 },
	{ CCI_REG8(0x377a), 0x0f },
	{ CCI_REG8(0x377b), 0x1f },
	{ CCI_REG8(0x3905), 0x8c },
	{ CCI_REG8(0x391d), 0x02 },
	{ CCI_REG8(0x391f), 0x49 },
	{ CCI_REG8(0x3926), 0x21 },
	{ CCI_REG8(0x3933), 0x80 },
	{ CCI_REG8(0x3934), 0x03 },
	{ CCI_REG8(0x3937), 0x7b },
	{ CCI_REG8(0x3939), 0x00 },
	{ CCI_REG8(0x393a), 0x00 },
	{ CCI_REG8(0x39dc), 0x02 },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0x5d },
	{ CCI_REG8(0x3e02), 0x40 },
	{ CCI_REG8(0x440d), 0x10 },
	{ CCI_REG8(0x440e), 0x01 },
	{ CCI_REG8(0x4509), 0x28 },
	{ CCI_REG8(0x450d), 0x32 },
	{ CCI_REG8(0x5000), 0x06 },
	{ CCI_REG8(0x5780), 0x76 },
	{ CCI_REG8(0x5784), 0x10 },
	{ CCI_REG8(0x5785), 0x04 },
	{ CCI_REG8(0x5787), 0x0a },
	{ CCI_REG8(0x5788), 0x0a },
	{ CCI_REG8(0x5789), 0x08 },
	{ CCI_REG8(0x578a), 0x0a },
	{ CCI_REG8(0x578b), 0x0a },
	{ CCI_REG8(0x578c), 0x08 },
	{ CCI_REG8(0x578d), 0x40 },
	{ CCI_REG8(0x5790), 0x08 },
	{ CCI_REG8(0x5791), 0x04 },
	{ CCI_REG8(0x5792), 0x04 },
	{ CCI_REG8(0x5793), 0x08 },
	{ CCI_REG8(0x5794), 0x04 },
	{ CCI_REG8(0x5795), 0x04 },
	{ CCI_REG8(0x5799), 0x46 },
	{ CCI_REG8(0x579a), 0x77 },
	{ CCI_REG8(0x57a1), 0x04 },
	{ CCI_REG8(0x57a8), 0xd2 },
	{ CCI_REG8(0x57aa), 0x2a },
	{ CCI_REG8(0x57ab), 0x7f },
	{ CCI_REG8(0x57ac), 0x00 },
	{ CCI_REG8(0x57ad), 0x00 },
	{ CCI_REG8(0x57d9), 0x46 },
	{ CCI_REG8(0x57da), 0x77 },
	{ CCI_REG8(0x59e2), 0x08 },
	{ CCI_REG8(0x59e3), 0x03 },
	{ CCI_REG8(0x59e4), 0x00 },
	{ CCI_REG8(0x59e5), 0x10 },
	{ CCI_REG8(0x59e6), 0x06 },
	{ CCI_REG8(0x59e7), 0x00 },
	{ CCI_REG8(0x59e8), 0x08 },
	{ CCI_REG8(0x59e9), 0x02 },
	{ CCI_REG8(0x59ea), 0x00 },
	{ CCI_REG8(0x59eb), 0x10 },
	{ CCI_REG8(0x59ec), 0x04 },
	{ CCI_REG8(0x59ed), 0x00 },
	{ CCI_REG8(0x5ae0), 0xfe },
	{ CCI_REG8(0x5ae1), 0x40 },
	{ CCI_REG8(0x5ae2), 0x38 },
	{ CCI_REG8(0x5ae3), 0x30 },
	{ CCI_REG8(0x5ae4), 0x28 },
	{ CCI_REG8(0x5ae5), 0x38 },
	{ CCI_REG8(0x5ae6), 0x30 },
	{ CCI_REG8(0x5ae7), 0x28 },
	{ CCI_REG8(0x5ae8), 0x3f },
	{ CCI_REG8(0x5ae9), 0x34 },
	{ CCI_REG8(0x5aea), 0x2c },
	{ CCI_REG8(0x5aeb), 0x3f },
	{ CCI_REG8(0x5aec), 0x34 },
	{ CCI_REG8(0x5aed), 0x2c },
	{ CCI_REG8(0x36e9), 0x53 },
	{ CCI_REG8(0x37f9), 0x53 },
};

static const s64 sc4336p_link_freqs[] = { SC4336P_LINK_FREQ };

static const char * const sc4336p_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc4336p {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc4336p_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	u8 low_expo;
};

static inline struct sc4336p *to_sc4336p(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc4336p, sd);
}

/*
 * The largest gain the sensor has that is not above @gain: the register
 * pair for it, and the Q10 gain it makes.
 */
static u32 sc4336p_gain_floor(u32 gain, u8 *coarse_reg, u8 *fine_reg)
{
	unsigned int c, fine;

	gain = clamp(gain, SC4336P_GAIN_UNITY, SC4336P_GAIN_MAX);

	for (c = ARRAY_SIZE(sc4336p_coarse) - 1; c > 0; c--)
		if (sc4336p_coarse[c].factor * SC4336P_GAIN_UNITY <= gain)
			break;

	fine = gain / (sc4336p_coarse[c].factor * 8);
	fine = clamp(fine, SC4336P_GAIN_FINE_MIN, SC4336P_GAIN_FINE_MAX);
	fine = round_down(fine, SC4336P_GAIN_FINE_STEP);
	/* The 32x step has no fine factor above 1.0 */
	if (c == ARRAY_SIZE(sc4336p_coarse) - 1)
		fine = SC4336P_GAIN_FINE_MIN;

	*coarse_reg = sc4336p_coarse[c].reg;
	*fine_reg = fine;

	return sc4336p_coarse[c].factor * fine * 8;
}

static int sc4336p_set_gain(struct sc4336p *sc4336p, u32 gain)
{
	u8 coarse, fine;
	int ret = 0;

	sc4336p_gain_floor(gain, &coarse, &fine);

	cci_write(sc4336p->regmap, SC4336P_REG_GAIN_COARSE, coarse, &ret);
	cci_write(sc4336p->regmap, SC4336P_REG_GAIN_FINE, fine, &ret);

	return ret;
}

/*
 * Below 5 ms of exposure the vendor driver sets 0x338f to 0xa0, from 10 ms up
 * to 0x20, and keeps what it has in between.
 */
static void sc4336p_set_low_expo(struct sc4336p *sc4336p, u32 lines, int *ret)
{
	u32 us = div_u64((u64)lines * SC4336P_HTS * USEC_PER_SEC,
			 SC4336P_PIXEL_RATE);
	u8 val = sc4336p->low_expo;

	if (us < SC4336P_LOW_EXPO_SHORT_US)
		val = 0xa0;
	else if (us >= SC4336P_LOW_EXPO_LONG_US)
		val = 0x20;
	if (val == sc4336p->low_expo)
		return;

	cci_write(sc4336p->regmap, SC4336P_REG_GATE, 0x00, ret);
	cci_write(sc4336p->regmap, SC4336P_REG_LOW_EXPO, val, ret);
	cci_write(sc4336p->regmap, SC4336P_REG_GATE, 0x30, ret);
	if (!*ret)
		sc4336p->low_expo = val;
}

static int sc4336p_try_ctrl(struct v4l2_ctrl *ctrl)
{
	u8 coarse, fine;

	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc4336p_gain_floor(ctrl->val, &coarse, &fine);

	return 0;
}

static int sc4336p_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc4336p *sc4336p = container_of(ctrl->handler, struct sc4336p, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC4336P_HEIGHT + ctrl->val - SC4336P_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc4336p->exposure,
					       sc4336p->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc4336p->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc4336p->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		sc4336p_set_low_expo(sc4336p, ctrl->val, &ret);
		cci_write(sc4336p->regmap, SC4336P_REG_EXPOSURE,
			  ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc4336p_set_gain(sc4336p, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc4336p->regmap, SC4336P_REG_VTS,
			  SC4336P_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc4336p->regmap, SC4336P_REG_FLIP,
				SC4336P_FLIP_MIRROR | SC4336P_FLIP_VFLIP,
				(sc4336p->hflip->val ? SC4336P_FLIP_MIRROR : 0) |
				(sc4336p->vflip->val ? SC4336P_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc4336p->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc4336p_ctrl_ops = {
	.try_ctrl = sc4336p_try_ctrl,
	.s_ctrl = sc4336p_set_ctrl,
};

static int sc4336p_init_controls(struct sc4336p *sc4336p)
{
	struct v4l2_ctrl_handler *hdl = &sc4336p->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc4336p_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC4336P_PIXEL_RATE,
			  SC4336P_PIXEL_RATE, 1, SC4336P_PIXEL_RATE);

	sc4336p->hblank = v4l2_ctrl_new_std(hdl, &sc4336p_ctrl_ops,
					    V4L2_CID_HBLANK,
					    SC4336P_HTS - SC4336P_WIDTH,
					    SC4336P_HTS - SC4336P_WIDTH, 1,
					    SC4336P_HTS - SC4336P_WIDTH);
	if (sc4336p->hblank)
		sc4336p->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc4336p->vblank = v4l2_ctrl_new_std(hdl, &sc4336p_ctrl_ops,
					    V4L2_CID_VBLANK,
					    SC4336P_VTS_MIN - SC4336P_HEIGHT,
					    SC4336P_VTS_MAX - SC4336P_HEIGHT, 1,
					    SC4336P_VTS_DEF - SC4336P_HEIGHT);

	sc4336p->exposure = v4l2_ctrl_new_std(hdl, &sc4336p_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      SC4336P_EXPOSURE_MIN,
					      SC4336P_VTS_DEF -
					      SC4336P_EXPOSURE_MARGIN, 1,
					      SC4336P_VTS_DEF -
					      SC4336P_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc4336p_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC4336P_GAIN_UNITY, SC4336P_GAIN_MAX, 1,
			  SC4336P_GAIN_UNITY);

	sc4336p->hflip = v4l2_ctrl_new_std(hdl, &sc4336p_ctrl_ops, V4L2_CID_HFLIP,
					   0, 1, 1, 0);
	sc4336p->vflip = v4l2_ctrl_new_std(hdl, &sc4336p_ctrl_ops, V4L2_CID_VFLIP,
					   0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc4336p->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc4336p->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc4336p_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc4336p->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc4336p_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc4336p *sc4336p = to_sc4336p(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc4336p->supplies),
				    sc4336p->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc4336p->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc4336p->supplies),
				       sc4336p->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc4336p->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc4336p->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc4336p->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc4336p->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc4336p_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc4336p *sc4336p = to_sc4336p(sd);

	gpiod_set_value_cansleep(sc4336p->reset_gpio, 1);
	gpiod_set_value_cansleep(sc4336p->pwdn_gpio, 1);
	clk_disable_unprepare(sc4336p->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc4336p->supplies), sc4336p->supplies);

	return 0;
}

static int sc4336p_identify(struct sc4336p *sc4336p)
{
	u64 id;
	int ret, try;

	/* The first read after the reset can be NACKed */
	for (try = 0; try < 5; try++) {
		ret = cci_read(sc4336p->regmap, SC4336P_REG_CHIP_ID, &id, NULL);
		if (!ret)
			break;
		fsleep(2000);
	}
	if (ret)
		return dev_err_probe(sc4336p->dev, ret, "failed to read chip id\n");

	if (id != SC4336P_CHIP_ID)
		return dev_err_probe(sc4336p->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc4336p_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc4336p *sc4336p = to_sc4336p(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc4336p->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc4336p->regmap, SC4336P_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	/* The table's own value of 0x338f */
	sc4336p->low_expo = 0x20;

	ret = cci_multi_reg_write(sc4336p->regmap, sc4336p_2560x1440_regs,
				  ARRAY_SIZE(sc4336p_2560x1440_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc4336p->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc4336p->regmap, SC4336P_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc4336p->dev);

	return ret;
}

static int sc4336p_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct sc4336p *sc4336p = to_sc4336p(sd);
	int ret;

	ret = cci_write(sc4336p->regmap, SC4336P_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc4336p->dev);

	return ret;
}

static void sc4336p_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC4336P_WIDTH;
	fmt->height = SC4336P_HEIGHT;
	fmt->code = SC4336P_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc4336p_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc4336p_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC4336P_WIDTH;
	crop->height = SC4336P_HEIGHT;

	return 0;
}

static int sc4336p_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc4336p_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc4336p_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC4336P_MBUS_CODE;

	return 0;
}

static int sc4336p_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC4336P_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC4336P_WIDTH;
	fse->max_width = SC4336P_WIDTH;
	fse->min_height = SC4336P_HEIGHT;
	fse->max_height = SC4336P_HEIGHT;

	return 0;
}

static int sc4336p_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = SC4336P_WIDTH;
		sel->r.height = SC4336P_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc4336p_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc4336p_pad_ops = {
	.enum_mbus_code = sc4336p_enum_mbus_code,
	.enum_frame_size = sc4336p_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc4336p_set_fmt,
	.get_selection = sc4336p_get_selection,
	.enable_streams = sc4336p_enable_streams,
	.disable_streams = sc4336p_disable_streams,
};

static const struct v4l2_subdev_ops sc4336p_subdev_ops = {
	.video = &sc4336p_video_ops,
	.pad = &sc4336p_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc4336p_internal_ops = {
	.init_state = sc4336p_init_state,
};

static int sc4336p_check_endpoint(struct sc4336p *sc4336p)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc4336p->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc4336p->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc4336p->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc4336p->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC4336P_LINK_FREQ)
		ret = dev_err_probe(sc4336p->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC4336P_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc4336p_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc4336p *sc4336p;
	unsigned int i;
	int ret;

	sc4336p = devm_kzalloc(dev, sizeof(*sc4336p), GFP_KERNEL);
	if (!sc4336p)
		return -ENOMEM;

	sc4336p->dev = dev;

	ret = sc4336p_check_endpoint(sc4336p);
	if (ret)
		return ret;

	sc4336p->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc4336p->regmap))
		return dev_err_probe(dev, PTR_ERR(sc4336p->regmap),
				     "failed to init CCI\n");

	sc4336p->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
							SC4336P_XCLK_FREQ);
	if (IS_ERR(sc4336p->xclk))
		return dev_err_probe(dev, PTR_ERR(sc4336p->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc4336p_supply_names); i++)
		sc4336p->supplies[i].supply = sc4336p_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc4336p->supplies),
				      sc4336p->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc4336p->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc4336p->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc4336p->reset_gpio),
				     "failed to get reset gpio\n");

	sc4336p->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(sc4336p->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc4336p->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc4336p->sd, client, &sc4336p_subdev_ops);
	sc4336p->sd.internal_ops = &sc4336p_internal_ops;
	sc4336p->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc4336p->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc4336p->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc4336p->sd.entity, 1, &sc4336p->pad);
	if (ret)
		return ret;

	ret = sc4336p_init_controls(sc4336p);
	if (ret)
		goto err_entity;

	sc4336p->sd.state_lock = sc4336p->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc4336p->sd);
	if (ret)
		goto err_ctrls;

	ret = sc4336p_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc4336p_identify(sc4336p);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc4336p->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc4336p_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc4336p->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc4336p->ctrls);
err_entity:
	media_entity_cleanup(&sc4336p->sd.entity);

	return ret;
}

static void sc4336p_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc4336p *sc4336p = to_sc4336p(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc4336p->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc4336p_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc4336p_pm_ops, sc4336p_power_off,
				 sc4336p_power_on, NULL);

static const struct of_device_id sc4336p_of_match[] = {
	{ .compatible = "smartsens,sc4336p" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc4336p_of_match);

static struct i2c_driver sc4336p_driver = {
	.driver = {
		.name = "sc4336p",
		.of_match_table = sc4336p_of_match,
		.pm = pm_ptr(&sc4336p_pm_ops),
	},
	.probe = sc4336p_probe,
	.remove = sc4336p_remove,
};
module_i2c_driver(sc4336p_driver);

MODULE_DESCRIPTION("SmartSens SC4336P image sensor driver");
MODULE_LICENSE("GPL");
