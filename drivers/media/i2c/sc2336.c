// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC2336 1920x1080 RAW10 MIPI CSI-2 image sensor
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
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define SC2336_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC2336_REG_STREAM		CCI_REG8(0x0100)
#define SC2336_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC2336_CHIP_ID			0xcb3a
#define SC2336_REG_VTS			CCI_REG16(0x320e)
#define SC2336_REG_FLIP			CCI_REG8(0x3221)
#define SC2336_FLIP_MIRROR		GENMASK(2, 1)
#define SC2336_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC2336_REG_EXPOSURE		CCI_REG24(0x3e00)
#define SC2336_REG_GAIN_COARSE		CCI_REG8(0x3e09)
#define SC2336_REG_GAIN_FINE		CCI_REG8(0x3e07)

#define SC2336_WIDTH			1920
#define SC2336_HEIGHT			1080
#define SC2336_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC2336_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 405 Mbit/s carry 81 Mpixel/s of RAW10 */
#define SC2336_LINK_FREQ		202500000
#define SC2336_PIXEL_RATE		(81 * HZ_PER_MHZ)
#define SC2336_HTS			2250
/* The vendor sequence leaves the frame at 1440 lines (25 fps); 1200 is 30 fps */
#define SC2336_VTS_MIN			1200
#define SC2336_VTS_DEF			1440
#define SC2336_VTS_MAX			0xffff
#define SC2336_EXPOSURE_MIN		2
#define SC2336_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * The gain is a coarse factor (reg 0x3e09) times a fine factor in 1/128
 * steps of 4, 0x80..0xfc (reg 0x3e07): 160 steps up to 31.5x, and 32x as the
 * last step, which only exists with the fine factor at 0x80.
 */
#define SC2336_GAIN_UNITY		1024
#define SC2336_GAIN_FINE_MIN		0x80
#define SC2336_GAIN_FINE_MAX		0xfc
#define SC2336_GAIN_FINE_STEP		4
#define SC2336_GAIN_MAX			32768

struct sc2336_coarse {
	u8 reg;
	u8 factor;
};

static const struct sc2336_coarse sc2336_coarse[] = {
	{ 0x00, 1 }, { 0x08, 2 }, { 0x09, 4 }, { 0x0b, 8 }, { 0x0f, 16 },
	{ 0x1f, 32 },
};

/* 2 lanes, 24 MHz xclk, 405 Mbit/s per lane, 81 MHz pixel clock */
static const struct cci_reg_sequence sc2336_1920x1080_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x301f), 0x02 },
	{ CCI_REG8(0x3106), 0x05 },
	{ CCI_REG8(0x320c), 0x08 },
	{ CCI_REG8(0x320d), 0xca },
	{ CCI_REG8(0x320e), 0x05 },
	{ CCI_REG8(0x320f), 0xa0 },
	{ CCI_REG8(0x3248), 0x04 },
	{ CCI_REG8(0x3249), 0x0b },
	{ CCI_REG8(0x3253), 0x08 },
	{ CCI_REG8(0x3301), 0x09 },
	{ CCI_REG8(0x3302), 0xff },
	{ CCI_REG8(0x3303), 0x10 },
	{ CCI_REG8(0x3306), 0x60 },
	{ CCI_REG8(0x3307), 0x02 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0x10 },
	{ CCI_REG8(0x330c), 0x16 },
	{ CCI_REG8(0x330d), 0x90 },
	{ CCI_REG8(0x3318), 0x02 },
	{ CCI_REG8(0x3321), 0x0a },
	{ CCI_REG8(0x3327), 0x0e },
	{ CCI_REG8(0x332b), 0x12 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3334), 0x40 },
	{ CCI_REG8(0x335e), 0x06 },
	{ CCI_REG8(0x335f), 0x0a },
	{ CCI_REG8(0x3364), 0x1f },
	{ CCI_REG8(0x337c), 0x02 },
	{ CCI_REG8(0x337d), 0x0e },
	{ CCI_REG8(0x3390), 0x09 },
	{ CCI_REG8(0x3391), 0x0f },
	{ CCI_REG8(0x3392), 0x1f },
	{ CCI_REG8(0x3393), 0x20 },
	{ CCI_REG8(0x3394), 0x20 },
	{ CCI_REG8(0x3395), 0xff },
	{ CCI_REG8(0x33a2), 0x04 },
	{ CCI_REG8(0x33b1), 0x80 },
	{ CCI_REG8(0x33b2), 0x68 },
	{ CCI_REG8(0x33b3), 0x42 },
	{ CCI_REG8(0x33f9), 0x70 },
	{ CCI_REG8(0x33fb), 0xd0 },
	{ CCI_REG8(0x33fc), 0x0f },
	{ CCI_REG8(0x33fd), 0x1f },
	{ CCI_REG8(0x349f), 0x03 },
	{ CCI_REG8(0x34a6), 0x0f },
	{ CCI_REG8(0x34a7), 0x1f },
	{ CCI_REG8(0x34a8), 0x42 },
	{ CCI_REG8(0x34a9), 0x06 },
	{ CCI_REG8(0x34aa), 0x01 },
	{ CCI_REG8(0x34ab), 0x23 },
	{ CCI_REG8(0x34ac), 0x01 },
	{ CCI_REG8(0x34ad), 0x84 },
	{ CCI_REG8(0x3630), 0xf4 },
	{ CCI_REG8(0x3633), 0x22 },
	{ CCI_REG8(0x3639), 0xf4 },
	{ CCI_REG8(0x363c), 0x47 },
	{ CCI_REG8(0x3670), 0x09 },
	{ CCI_REG8(0x3674), 0xf8 },
	{ CCI_REG8(0x3675), 0xfb },
	{ CCI_REG8(0x3676), 0xed },
	{ CCI_REG8(0x367c), 0x09 },
	{ CCI_REG8(0x367d), 0x0f },
	{ CCI_REG8(0x3690), 0x22 },
	{ CCI_REG8(0x3691), 0x32 },
	{ CCI_REG8(0x3692), 0x33 },
	{ CCI_REG8(0x3698), 0x89 },
	{ CCI_REG8(0x3699), 0x95 },
	{ CCI_REG8(0x369a), 0xbb },
	{ CCI_REG8(0x369b), 0xbb },
	{ CCI_REG8(0x369c), 0x09 },
	{ CCI_REG8(0x369d), 0x0f },
	{ CCI_REG8(0x36a2), 0x09 },
	{ CCI_REG8(0x36a3), 0x0f },
	{ CCI_REG8(0x36a4), 0x1f },
	{ CCI_REG8(0x36d0), 0x01 },
	{ CCI_REG8(0x36ea), 0x09 },
	{ CCI_REG8(0x36eb), 0x0c },
	{ CCI_REG8(0x36ec), 0x1c },
	{ CCI_REG8(0x36ed), 0x28 },
	{ CCI_REG8(0x3722), 0xe1 },
	{ CCI_REG8(0x3724), 0x41 },
	{ CCI_REG8(0x3725), 0xc1 },
	{ CCI_REG8(0x3728), 0x20 },
	{ CCI_REG8(0x37fa), 0x09 },
	{ CCI_REG8(0x37fb), 0x32 },
	{ CCI_REG8(0x37fc), 0x11 },
	{ CCI_REG8(0x37fd), 0x37 },
	{ CCI_REG8(0x3900), 0x0d },
	{ CCI_REG8(0x3905), 0x98 },
	{ CCI_REG8(0x391b), 0x81 },
	{ CCI_REG8(0x391c), 0x10 },
	{ CCI_REG8(0x3933), 0x81 },
	{ CCI_REG8(0x3934), 0xc9 },
	{ CCI_REG8(0x3940), 0x6d },
	{ CCI_REG8(0x3942), 0x01 },
	{ CCI_REG8(0x3943), 0xcb },
	{ CCI_REG8(0x3952), 0x02 },
	{ CCI_REG8(0x3953), 0x0f },
	{ CCI_REG8(0x3e01), 0x4a },
	{ CCI_REG8(0x3e02), 0xb0 },
	{ CCI_REG8(0x3e08), 0x1f },
	{ CCI_REG8(0x3e1b), 0x14 },
	{ CCI_REG8(0x440e), 0x02 },
	{ CCI_REG8(0x4509), 0x38 },
	{ CCI_REG8(0x4819), 0x06 },
	{ CCI_REG8(0x481b), 0x03 },
	{ CCI_REG8(0x481d), 0x0b },
	{ CCI_REG8(0x481f), 0x03 },
	{ CCI_REG8(0x4821), 0x08 },
	{ CCI_REG8(0x4823), 0x03 },
	{ CCI_REG8(0x4825), 0x03 },
	{ CCI_REG8(0x4827), 0x03 },
	{ CCI_REG8(0x4829), 0x05 },
	{ CCI_REG8(0x5799), 0x06 },
	{ CCI_REG8(0x5ae0), 0xfe },
	{ CCI_REG8(0x5ae1), 0x40 },
	{ CCI_REG8(0x5ae2), 0x30 },
	{ CCI_REG8(0x5ae3), 0x28 },
	{ CCI_REG8(0x5ae4), 0x20 },
	{ CCI_REG8(0x5ae5), 0x30 },
	{ CCI_REG8(0x5ae6), 0x28 },
	{ CCI_REG8(0x5ae7), 0x20 },
	{ CCI_REG8(0x5ae8), 0x3c },
	{ CCI_REG8(0x5ae9), 0x30 },
	{ CCI_REG8(0x5aea), 0x28 },
	{ CCI_REG8(0x5aeb), 0x3c },
	{ CCI_REG8(0x5aec), 0x30 },
	{ CCI_REG8(0x5aed), 0x28 },
	{ CCI_REG8(0x5aee), 0xfe },
	{ CCI_REG8(0x5aef), 0x40 },
	{ CCI_REG8(0x5af4), 0x30 },
	{ CCI_REG8(0x5af5), 0x28 },
	{ CCI_REG8(0x5af6), 0x20 },
	{ CCI_REG8(0x5af7), 0x30 },
	{ CCI_REG8(0x5af8), 0x28 },
	{ CCI_REG8(0x5af9), 0x20 },
	{ CCI_REG8(0x5afa), 0x3c },
	{ CCI_REG8(0x5afb), 0x30 },
	{ CCI_REG8(0x5afc), 0x28 },
	{ CCI_REG8(0x5afd), 0x3c },
	{ CCI_REG8(0x5afe), 0x30 },
	{ CCI_REG8(0x5aff), 0x28 },
	{ CCI_REG8(0x36e9), 0x53 },
	{ CCI_REG8(0x37f9), 0x53 },
};

static const s64 sc2336_link_freqs[] = { SC2336_LINK_FREQ };

static const char * const sc2336_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc2336 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc2336_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc2336 *to_sc2336(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc2336, sd);
}

/*
 * The largest gain the sensor has that is not above @gain: the register
 * pair for it, and the Q10 gain it makes.
 */
static u32 sc2336_gain_floor(u32 gain, u8 *coarse_reg, u8 *fine_reg)
{
	unsigned int c, fine;

	gain = clamp(gain, SC2336_GAIN_UNITY, SC2336_GAIN_MAX);

	for (c = ARRAY_SIZE(sc2336_coarse) - 1; c > 0; c--)
		if (sc2336_coarse[c].factor * SC2336_GAIN_UNITY <= gain)
			break;

	fine = gain / (sc2336_coarse[c].factor * 8);
	fine = clamp(fine, SC2336_GAIN_FINE_MIN, SC2336_GAIN_FINE_MAX);
	fine = round_down(fine, SC2336_GAIN_FINE_STEP);
	/* The 32x step has no fine factor above 1.0 */
	if (c == ARRAY_SIZE(sc2336_coarse) - 1)
		fine = SC2336_GAIN_FINE_MIN;

	*coarse_reg = sc2336_coarse[c].reg;
	*fine_reg = fine;

	return sc2336_coarse[c].factor * fine * 8;
}

static int sc2336_set_gain(struct sc2336 *sc2336, u32 gain)
{
	u8 coarse, fine;
	int ret = 0;

	sc2336_gain_floor(gain, &coarse, &fine);

	cci_write(sc2336->regmap, SC2336_REG_GAIN_COARSE, coarse, &ret);
	cci_write(sc2336->regmap, SC2336_REG_GAIN_FINE, fine, &ret);

	return ret;
}

static int sc2336_try_ctrl(struct v4l2_ctrl *ctrl)
{
	u8 coarse, fine;

	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc2336_gain_floor(ctrl->val, &coarse, &fine);

	return 0;
}

static int sc2336_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc2336 *sc2336 = container_of(ctrl->handler, struct sc2336, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC2336_HEIGHT + ctrl->val - SC2336_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc2336->exposure,
					       sc2336->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc2336->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc2336->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc2336->regmap, SC2336_REG_EXPOSURE,
			  ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc2336_set_gain(sc2336, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc2336->regmap, SC2336_REG_VTS,
			  SC2336_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc2336->regmap, SC2336_REG_FLIP,
				SC2336_FLIP_MIRROR | SC2336_FLIP_VFLIP,
				(sc2336->hflip->val ? SC2336_FLIP_MIRROR : 0) |
				(sc2336->vflip->val ? SC2336_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc2336->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc2336_ctrl_ops = {
	.try_ctrl = sc2336_try_ctrl,
	.s_ctrl = sc2336_set_ctrl,
};

static int sc2336_init_controls(struct sc2336 *sc2336)
{
	struct v4l2_ctrl_handler *hdl = &sc2336->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc2336_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC2336_PIXEL_RATE,
			  SC2336_PIXEL_RATE, 1, SC2336_PIXEL_RATE);

	sc2336->hblank = v4l2_ctrl_new_std(hdl, &sc2336_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC2336_HTS - SC2336_WIDTH,
					   SC2336_HTS - SC2336_WIDTH, 1,
					   SC2336_HTS - SC2336_WIDTH);
	if (sc2336->hblank)
		sc2336->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc2336->vblank = v4l2_ctrl_new_std(hdl, &sc2336_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC2336_VTS_MIN - SC2336_HEIGHT,
					   SC2336_VTS_MAX - SC2336_HEIGHT, 1,
					   SC2336_VTS_DEF - SC2336_HEIGHT);

	sc2336->exposure = v4l2_ctrl_new_std(hdl, &sc2336_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC2336_EXPOSURE_MIN,
					     SC2336_VTS_DEF -
					     SC2336_EXPOSURE_MARGIN, 1,
					     SC2336_VTS_DEF -
					     SC2336_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc2336_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC2336_GAIN_UNITY, SC2336_GAIN_MAX, 1,
			  SC2336_GAIN_UNITY);

	sc2336->hflip = v4l2_ctrl_new_std(hdl, &sc2336_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc2336->vflip = v4l2_ctrl_new_std(hdl, &sc2336_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc2336->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc2336->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc2336_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc2336->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc2336_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2336 *sc2336 = to_sc2336(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc2336->supplies),
				    sc2336->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc2336->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc2336->supplies),
				       sc2336->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc2336->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc2336->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc2336->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc2336->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc2336_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2336 *sc2336 = to_sc2336(sd);

	gpiod_set_value_cansleep(sc2336->reset_gpio, 1);
	gpiod_set_value_cansleep(sc2336->pwdn_gpio, 1);
	clk_disable_unprepare(sc2336->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc2336->supplies), sc2336->supplies);

	return 0;
}

static int sc2336_identify(struct sc2336 *sc2336)
{
	u64 id;
	int ret;

	ret = cci_read(sc2336->regmap, SC2336_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc2336->dev, ret, "failed to read chip id\n");

	if (id != SC2336_CHIP_ID)
		return dev_err_probe(sc2336->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc2336_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc2336 *sc2336 = to_sc2336(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc2336->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc2336->regmap, SC2336_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc2336->regmap, sc2336_1920x1080_regs,
				  ARRAY_SIZE(sc2336_1920x1080_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc2336->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc2336->regmap, SC2336_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc2336->dev);

	return ret;
}

static int sc2336_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc2336 *sc2336 = to_sc2336(sd);
	int ret;

	ret = cci_write(sc2336->regmap, SC2336_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc2336->dev);

	return ret;
}

static void sc2336_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC2336_WIDTH;
	fmt->height = SC2336_HEIGHT;
	fmt->code = SC2336_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc2336_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc2336_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC2336_WIDTH;
	crop->height = SC2336_HEIGHT;

	return 0;
}

static int sc2336_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc2336_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc2336_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC2336_MBUS_CODE;

	return 0;
}

static int sc2336_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC2336_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC2336_WIDTH;
	fse->max_width = SC2336_WIDTH;
	fse->min_height = SC2336_HEIGHT;
	fse->max_height = SC2336_HEIGHT;

	return 0;
}

static int sc2336_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC2336_WIDTH;
		sel->r.height = SC2336_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc2336_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc2336_pad_ops = {
	.enum_mbus_code = sc2336_enum_mbus_code,
	.enum_frame_size = sc2336_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc2336_set_fmt,
	.get_selection = sc2336_get_selection,
	.enable_streams = sc2336_enable_streams,
	.disable_streams = sc2336_disable_streams,
};

static const struct v4l2_subdev_ops sc2336_subdev_ops = {
	.video = &sc2336_video_ops,
	.pad = &sc2336_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc2336_internal_ops = {
	.init_state = sc2336_init_state,
};

static int sc2336_check_endpoint(struct sc2336 *sc2336)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc2336->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc2336->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc2336->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc2336->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC2336_LINK_FREQ)
		ret = dev_err_probe(sc2336->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC2336_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc2336_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc2336 *sc2336;
	unsigned int i;
	int ret;

	sc2336 = devm_kzalloc(dev, sizeof(*sc2336), GFP_KERNEL);
	if (!sc2336)
		return -ENOMEM;

	sc2336->dev = dev;

	ret = sc2336_check_endpoint(sc2336);
	if (ret)
		return ret;

	sc2336->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc2336->regmap))
		return dev_err_probe(dev, PTR_ERR(sc2336->regmap),
				     "failed to init CCI\n");

	sc2336->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC2336_XCLK_FREQ);
	if (IS_ERR(sc2336->xclk))
		return dev_err_probe(dev, PTR_ERR(sc2336->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc2336_supply_names); i++)
		sc2336->supplies[i].supply = sc2336_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc2336->supplies),
				      sc2336->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc2336->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc2336->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2336->reset_gpio),
				     "failed to get reset gpio\n");

	sc2336->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc2336->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2336->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc2336->sd, client, &sc2336_subdev_ops);
	sc2336->sd.internal_ops = &sc2336_internal_ops;
	sc2336->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc2336->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc2336->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc2336->sd.entity, 1, &sc2336->pad);
	if (ret)
		return ret;

	ret = sc2336_init_controls(sc2336);
	if (ret)
		goto err_entity;

	sc2336->sd.state_lock = sc2336->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc2336->sd);
	if (ret)
		goto err_ctrls;

	ret = sc2336_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc2336_identify(sc2336);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc2336->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc2336_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc2336->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc2336->ctrls);
err_entity:
	media_entity_cleanup(&sc2336->sd.entity);

	return ret;
}

static void sc2336_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc2336 *sc2336 = to_sc2336(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc2336->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc2336_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc2336_pm_ops, sc2336_power_off,
				 sc2336_power_on, NULL);

static const struct of_device_id sc2336_of_match[] = {
	{ .compatible = "smartsens,sc2336" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc2336_of_match);

static struct i2c_driver sc2336_driver = {
	.driver = {
		.name = "sc2336",
		.of_match_table = sc2336_of_match,
		.pm = pm_ptr(&sc2336_pm_ops),
	},
	.probe = sc2336_probe,
	.remove = sc2336_remove,
};
module_i2c_driver(sc2336_driver);

MODULE_DESCRIPTION("SmartSens SC2336 image sensor driver");
MODULE_LICENSE("GPL");
