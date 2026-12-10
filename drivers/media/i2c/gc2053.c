// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC2053 1920x1080 RAW10 MIPI CSI-2 image sensor
 *
 * The register sequence and the analogue gain steps are those of the
 * sensor vendor's driver. Analogue gain is exposed in linear Q10 units
 * (1024 = 1.0x) and the driver rounds a request down to the nearest step
 * the sensor has, so a consumer reads back the gain the sensor really has.
 * The idea of rounding in try_ctrl comes from Cees Bos' (ceesb) T31 GC2053
 * driver, which uses a log2 unit.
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

#define GC2053_REG_PAGE			CCI_REG8(0xfe)
#define GC2053_REG_EXPOSURE		CCI_REG16(0x03)
#define GC2053_REG_HTS			CCI_REG16(0x05)
#define GC2053_REG_FLIP			CCI_REG8(0x17)
#define GC2053_FLIP_HFLIP		BIT(0)
#define GC2053_FLIP_VFLIP		BIT(1)
#define GC2053_REG_VTS			CCI_REG16(0x41)
#define GC2053_REG_AGAIN_B4		CCI_REG8(0xb4)
#define GC2053_REG_AGAIN_B3		CCI_REG8(0xb3)
#define GC2053_REG_DPC			CCI_REG8(0xb8)
#define GC2053_REG_BLC			CCI_REG8(0xb9)
#define GC2053_REG_MIPI			CCI_REG8(0x3e)
#define GC2053_MIPI_ON			0x91
#define GC2053_MIPI_OFF			0x00
#define GC2053_REG_CHIP_ID		CCI_REG16(0xf0)
#define GC2053_CHIP_ID			0x2053

#define GC2053_WIDTH			1920
#define GC2053_HEIGHT			1080
#define GC2053_MBUS_CODE		MEDIA_BUS_FMT_SRGGB10_1X10
#define GC2053_XCLK_FREQ		(24 * HZ_PER_MHZ)
#define GC2053_LINK_FREQ		(312 * HZ_PER_MHZ)
#define GC2053_PIXEL_RATE		(78 * HZ_PER_MHZ)
#define GC2053_HTS			2200
#define GC2053_VTS_DEF			1181
#define GC2053_VTS_MAX			0x3fff
#define GC2053_EXPOSURE_MIN		4
#define GC2053_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The last three columns are the DPC and black level compensation values the
 * sensor wants with each step.
 */
#define GC2053_GAIN_UNITY		1024

struct gc2053_gain {
	u32 gain;
	u8 b4;
	u8 b3;
	u8 dpc;
	u8 blc;
};

static const struct gc2053_gain gc2053_gains[] = {
	{ 1024, 0x00, 0x00, 0x01, 0x00 },
	{ 1184, 0x00, 0x10, 0x01, 0x0c },
	{ 1424, 0x00, 0x20, 0x01, 0x1b },
	{ 1632, 0x00, 0x30, 0x01, 0x2c },
	{ 2032, 0x00, 0x40, 0x01, 0x3f },
	{ 2352, 0x00, 0x50, 0x02, 0x16 },
	{ 2832, 0x00, 0x60, 0x02, 0x35 },
	{ 3248, 0x00, 0x70, 0x03, 0x16 },
	{ 4160, 0x00, 0x80, 0x04, 0x02 },
	{ 4800, 0x00, 0x90, 0x04, 0x31 },
	{ 5776, 0x00, 0xa0, 0x05, 0x32 },
	{ 6640, 0x00, 0xb0, 0x06, 0x35 },
	{ 8064, 0x00, 0xc0, 0x08, 0x04 },
	{ 9296, 0x00, 0x5a, 0x09, 0x19 },
	{ 11552, 0x00, 0x83, 0x0b, 0x0f },
	{ 13312, 0x00, 0x93, 0x0d, 0x12 },
	{ 16432, 0x00, 0x84, 0x10, 0x00 },
	{ 18912, 0x00, 0x94, 0x12, 0x3a },
	{ 22528, 0x01, 0x2c, 0x1a, 0x02 },
	{ 25936, 0x01, 0x3c, 0x1b, 0x20 },
	{ 31840, 0x00, 0x8c, 0x20, 0x0f },
	{ 36656, 0x00, 0x9c, 0x26, 0x07 },
	{ 45600, 0x02, 0x64, 0x36, 0x21 },
	{ 52512, 0x02, 0x74, 0x37, 0x3a },
	{ 64768, 0x00, 0xc6, 0x3d, 0x02 },
	{ 82880, 0x00, 0xdc, 0x3f, 0x3f },
	{ 88000, 0x02, 0x85, 0x3f, 0x3f },
	{ 107904, 0x02, 0x95, 0x3f, 0x3f },
	{ 113168, 0x00, 0xce, 0x3f, 0x3f },
};

/* 1080p, 24 MHz xclk, 624 Mbit/s per lane, 78 MHz pixel clock, 30 fps */
static const struct cci_reg_sequence gc2053_1080p_regs[] = {
	/* SYS */
	{ CCI_REG8(0xfe), 0x80 },
	{ CCI_REG8(0xfe), 0x80 },
	{ CCI_REG8(0xfe), 0x80 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0xf2), 0x00 },
	{ CCI_REG8(0xf3), 0x00 },
	{ CCI_REG8(0xf4), 0x36 },
	{ CCI_REG8(0xf5), 0xc0 },
	{ CCI_REG8(0xf6), 0x44 },
	{ CCI_REG8(0xf7), 0x01 },
	{ CCI_REG8(0xf8), 0x68 },
	{ CCI_REG8(0xf9), 0x40 },
	{ CCI_REG8(0xfc), 0x8e },
	/* ANALOG & CISCTL */
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x87), 0x18 },
	{ CCI_REG8(0xee), 0x30 },
	{ CCI_REG8(0xd0), 0xb7 },
	{ CCI_REG8(0x03), 0x04 },
	{ CCI_REG8(0x04), 0x60 },
	{ CCI_REG8(0x05), 0x04 },
	{ CCI_REG8(0x06), 0x4c },
	{ CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x11 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x02 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x02 },
	{ CCI_REG8(0x0d), 0x04 },
	{ CCI_REG8(0x0e), 0x40 },
	{ CCI_REG8(0x12), 0xe2 },
	{ CCI_REG8(0x13), 0x16 },
	{ CCI_REG8(0x19), 0x0a },
	{ CCI_REG8(0x21), 0x1c },
	{ CCI_REG8(0x28), 0x0a },
	{ CCI_REG8(0x29), 0x24 },
	{ CCI_REG8(0x2b), 0x04 },
	{ CCI_REG8(0x32), 0xf8 },
	{ CCI_REG8(0x37), 0x03 },
	{ CCI_REG8(0x39), 0x15 },
	{ CCI_REG8(0x43), 0x07 },
	{ CCI_REG8(0x44), 0x40 },
	{ CCI_REG8(0x46), 0x0b },
	{ CCI_REG8(0x4b), 0x20 },
	{ CCI_REG8(0x4e), 0x08 },
	{ CCI_REG8(0x55), 0x20 },
	{ CCI_REG8(0x66), 0x05 },
	{ CCI_REG8(0x67), 0x05 },
	{ CCI_REG8(0x77), 0x01 },
	{ CCI_REG8(0x78), 0x00 },
	{ CCI_REG8(0x7c), 0x93 },
	{ CCI_REG8(0x8c), 0x12 },
	{ CCI_REG8(0x8d), 0x92 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x41), 0x04 },
	{ CCI_REG8(0x42), 0x9d },
	{ CCI_REG8(0x9d), 0x10 },
	{ CCI_REG8(0xce), 0x7c },
	{ CCI_REG8(0xd2), 0x41 },
	{ CCI_REG8(0xd3), 0xdc },
	{ CCI_REG8(0xe6), 0x50 },
	/* GAIN */
	{ CCI_REG8(0xb6), 0xc0 },
	{ CCI_REG8(0xb0), 0x70 },
	{ CCI_REG8(0xb1), 0x01 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb3), 0x00 },
	{ CCI_REG8(0xb4), 0x00 },
	{ CCI_REG8(0xb8), 0x01 },
	{ CCI_REG8(0xb9), 0x00 },
	/* BLK */
	{ CCI_REG8(0x26), 0x30 },
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x40), 0x23 },
	{ CCI_REG8(0x55), 0x07 },
	{ CCI_REG8(0x60), 0x40 },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0x14), 0x78 },
	{ CCI_REG8(0x15), 0x78 },
	{ CCI_REG8(0x16), 0x78 },
	{ CCI_REG8(0x17), 0x78 },
	/* WINDOW */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x92), 0x00 },
	{ CCI_REG8(0x94), 0x03 },
	{ CCI_REG8(0x95), 0x04 },
	{ CCI_REG8(0x96), 0x38 },
	{ CCI_REG8(0x97), 0x07 },
	{ CCI_REG8(0x98), 0x80 },
	/* ISP */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x01), 0x05 },
	{ CCI_REG8(0x02), 0x89 },
	{ CCI_REG8(0x04), 0x01 },
	{ CCI_REG8(0x07), 0xa6 },
	{ CCI_REG8(0x08), 0xa9 },
	{ CCI_REG8(0x09), 0xa8 },
	{ CCI_REG8(0x0a), 0xa7 },
	{ CCI_REG8(0x0b), 0xff },
	{ CCI_REG8(0x0c), 0xff },
	{ CCI_REG8(0x0f), 0x00 },
	{ CCI_REG8(0x50), 0x1c },
	{ CCI_REG8(0x89), 0x03 },
	{ CCI_REG8(0xfe), 0x04 },
	{ CCI_REG8(0x28), 0x86 },
	{ CCI_REG8(0x29), 0x86 },
	{ CCI_REG8(0x2a), 0x86 },
	{ CCI_REG8(0x2b), 0x68 },
	{ CCI_REG8(0x2c), 0x68 },
	{ CCI_REG8(0x2d), 0x68 },
	{ CCI_REG8(0x2e), 0x68 },
	{ CCI_REG8(0x2f), 0x68 },
	{ CCI_REG8(0x30), 0x4f },
	{ CCI_REG8(0x31), 0x68 },
	{ CCI_REG8(0x32), 0x67 },
	{ CCI_REG8(0x33), 0x66 },
	{ CCI_REG8(0x34), 0x66 },
	{ CCI_REG8(0x35), 0x66 },
	{ CCI_REG8(0x36), 0x66 },
	{ CCI_REG8(0x37), 0x66 },
	{ CCI_REG8(0x38), 0x62 },
	{ CCI_REG8(0x39), 0x62 },
	{ CCI_REG8(0x3a), 0x62 },
	{ CCI_REG8(0x3b), 0x62 },
	{ CCI_REG8(0x3c), 0x62 },
	{ CCI_REG8(0x3d), 0x62 },
	{ CCI_REG8(0x3e), 0x62 },
	{ CCI_REG8(0x3f), 0x62 },
	/* DVP & MIPI */
	{ CCI_REG8(0xfe), 0x01 },
	{ CCI_REG8(0x9a), 0x06 },
	{ CCI_REG8(0xfe), 0x00 },
	{ CCI_REG8(0x7b), 0x2a },
	{ CCI_REG8(0x23), 0x2d },
	{ CCI_REG8(0xfe), 0x03 },
	{ CCI_REG8(0x01), 0x27 },
	{ CCI_REG8(0x02), 0x56 },
	{ CCI_REG8(0x03), 0x8e },
	{ CCI_REG8(0x12), 0x80 },
	{ CCI_REG8(0x13), 0x07 },
	{ CCI_REG8(0x15), 0x12 },
	{ CCI_REG8(0xfe), 0x00 },
};

static const s64 gc2053_link_freqs[] = { GC2053_LINK_FREQ };

static const char * const gc2053_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct gc2053 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc2053_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct gc2053 *to_gc2053(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc2053, sd);
}

static const struct gc2053_gain *gc2053_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(gc2053_gains) - 1; i > 0; i--)
		if (gc2053_gains[i].gain <= gain)
			break;

	return &gc2053_gains[i];
}

static int gc2053_set_gain(struct gc2053 *gc2053, u32 gain)
{
	const struct gc2053_gain *g = gc2053_gain_floor(gain);
	int ret = 0;

	cci_write(gc2053->regmap, GC2053_REG_PAGE, 0, &ret);
	cci_write(gc2053->regmap, GC2053_REG_AGAIN_B4, g->b4, &ret);
	cci_write(gc2053->regmap, GC2053_REG_AGAIN_B3, g->b3, &ret);
	cci_write(gc2053->regmap, GC2053_REG_DPC, g->dpc, &ret);
	cci_write(gc2053->regmap, GC2053_REG_BLC, g->blc, &ret);

	return ret;
}

static int gc2053_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = gc2053_gain_floor(ctrl->val)->gain;

	return 0;
}

static int gc2053_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc2053 *gc2053 = container_of(ctrl->handler, struct gc2053, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC2053_HEIGHT + ctrl->val - GC2053_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc2053->exposure,
					       gc2053->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, gc2053->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc2053->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc2053->regmap, GC2053_REG_PAGE, 0, &ret);
		cci_write(gc2053->regmap, GC2053_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc2053_set_gain(gc2053, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc2053->regmap, GC2053_REG_PAGE, 0, &ret);
		cci_write(gc2053->regmap, GC2053_REG_VTS,
			  GC2053_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(gc2053->regmap, GC2053_REG_PAGE, 0, &ret);
		cci_update_bits(gc2053->regmap, GC2053_REG_FLIP,
				GC2053_FLIP_HFLIP | GC2053_FLIP_VFLIP,
				(gc2053->hflip->val ? GC2053_FLIP_HFLIP : 0) |
				(gc2053->vflip->val ? GC2053_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(gc2053->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc2053_ctrl_ops = {
	.try_ctrl = gc2053_try_ctrl,
	.s_ctrl = gc2053_set_ctrl,
};

static int gc2053_init_controls(struct gc2053 *gc2053)
{
	struct v4l2_ctrl_handler *hdl = &gc2053->ctrls;
	const struct gc2053_gain *last = &gc2053_gains[ARRAY_SIZE(gc2053_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   gc2053_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC2053_PIXEL_RATE,
			  GC2053_PIXEL_RATE, 1, GC2053_PIXEL_RATE);

	gc2053->hblank = v4l2_ctrl_new_std(hdl, &gc2053_ctrl_ops,
					   V4L2_CID_HBLANK,
					   GC2053_HTS - GC2053_WIDTH,
					   GC2053_HTS - GC2053_WIDTH, 1,
					   GC2053_HTS - GC2053_WIDTH);
	if (gc2053->hblank)
		gc2053->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc2053->vblank = v4l2_ctrl_new_std(hdl, &gc2053_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC2053_VTS_DEF - GC2053_HEIGHT,
					   GC2053_VTS_MAX - GC2053_HEIGHT, 1,
					   GC2053_VTS_DEF - GC2053_HEIGHT);

	gc2053->exposure = v4l2_ctrl_new_std(hdl, &gc2053_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC2053_EXPOSURE_MIN,
					     GC2053_VTS_DEF -
					     GC2053_EXPOSURE_MARGIN, 1,
					     GC2053_VTS_DEF -
					     GC2053_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc2053_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC2053_GAIN_UNITY, last->gain, 1, GC2053_GAIN_UNITY);

	gc2053->hflip = v4l2_ctrl_new_std(hdl, &gc2053_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	gc2053->vflip = v4l2_ctrl_new_std(hdl, &gc2053_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &gc2053->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(gc2053->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc2053_ctrl_ops, &props);
	if (ret)
		goto err_free;

	gc2053->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int gc2053_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc2053 *gc2053 = to_gc2053(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(gc2053->supplies),
				    gc2053->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc2053->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc2053->supplies),
				       gc2053->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(gc2053->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(gc2053->reset_gpio, 0);
	fsleep(20000);
	gpiod_set_value_cansleep(gc2053->reset_gpio, 1);
	fsleep(20000);
	gpiod_set_value_cansleep(gc2053->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int gc2053_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc2053 *gc2053 = to_gc2053(sd);

	gpiod_set_value_cansleep(gc2053->reset_gpio, 1);
	gpiod_set_value_cansleep(gc2053->pwdn_gpio, 1);
	clk_disable_unprepare(gc2053->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc2053->supplies), gc2053->supplies);

	return 0;
}

static int gc2053_identify(struct gc2053 *gc2053)
{
	u64 id;
	int ret;

	ret = cci_read(gc2053->regmap, GC2053_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(gc2053->dev, ret, "failed to read chip id\n");

	if (id != GC2053_CHIP_ID)
		return dev_err_probe(gc2053->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int gc2053_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc2053 *gc2053 = to_gc2053(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc2053->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc2053->regmap, gc2053_1080p_regs,
				  ARRAY_SIZE(gc2053_1080p_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&gc2053->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(gc2053->regmap, GC2053_REG_MIPI, GC2053_MIPI_ON, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(gc2053->dev);

	return ret;
}

static int gc2053_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc2053 *gc2053 = to_gc2053(sd);
	int ret;

	ret = cci_write(gc2053->regmap, GC2053_REG_MIPI, GC2053_MIPI_OFF, NULL);
	pm_runtime_put_autosuspend(gc2053->dev);

	return ret;
}

static void gc2053_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC2053_WIDTH;
	fmt->height = GC2053_HEIGHT;
	fmt->code = GC2053_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc2053_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	gc2053_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = GC2053_WIDTH;
	crop->height = GC2053_HEIGHT;

	return 0;
}

static int gc2053_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	gc2053_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int gc2053_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC2053_MBUS_CODE;

	return 0;
}

static int gc2053_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC2053_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC2053_WIDTH;
	fse->max_width = GC2053_WIDTH;
	fse->min_height = GC2053_HEIGHT;
	fse->max_height = GC2053_HEIGHT;

	return 0;
}

static int gc2053_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC2053_WIDTH;
		sel->r.height = GC2053_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops gc2053_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc2053_pad_ops = {
	.enum_mbus_code = gc2053_enum_mbus_code,
	.enum_frame_size = gc2053_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc2053_set_fmt,
	.get_selection = gc2053_get_selection,
	.enable_streams = gc2053_enable_streams,
	.disable_streams = gc2053_disable_streams,
};

static const struct v4l2_subdev_ops gc2053_subdev_ops = {
	.video = &gc2053_video_ops,
	.pad = &gc2053_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc2053_internal_ops = {
	.init_state = gc2053_init_state,
};

static int gc2053_check_endpoint(struct gc2053 *gc2053)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(gc2053->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(gc2053->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(gc2053->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(gc2053->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != GC2053_LINK_FREQ)
		ret = dev_err_probe(gc2053->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    GC2053_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int gc2053_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc2053 *gc2053;
	unsigned int i;
	int ret;

	gc2053 = devm_kzalloc(dev, sizeof(*gc2053), GFP_KERNEL);
	if (!gc2053)
		return -ENOMEM;

	gc2053->dev = dev;

	ret = gc2053_check_endpoint(gc2053);
	if (ret)
		return ret;

	gc2053->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(gc2053->regmap))
		return dev_err_probe(dev, PTR_ERR(gc2053->regmap),
				     "failed to init CCI\n");

	gc2053->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC2053_XCLK_FREQ);
	if (IS_ERR(gc2053->xclk))
		return dev_err_probe(dev, PTR_ERR(gc2053->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(gc2053_supply_names); i++)
		gc2053->supplies[i].supply = gc2053_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc2053->supplies),
				      gc2053->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	gc2053->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc2053->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc2053->reset_gpio),
				     "failed to get reset gpio\n");

	gc2053->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(gc2053->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(gc2053->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&gc2053->sd, client, &gc2053_subdev_ops);
	gc2053->sd.internal_ops = &gc2053_internal_ops;
	gc2053->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc2053->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc2053->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc2053->sd.entity, 1, &gc2053->pad);
	if (ret)
		return ret;

	ret = gc2053_init_controls(gc2053);
	if (ret)
		goto err_entity;

	gc2053->sd.state_lock = gc2053->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc2053->sd);
	if (ret)
		goto err_ctrls;

	ret = gc2053_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = gc2053_identify(gc2053);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc2053->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	gc2053_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&gc2053->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&gc2053->ctrls);
err_entity:
	media_entity_cleanup(&gc2053->sd.entity);

	return ret;
}

static void gc2053_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc2053 *gc2053 = to_gc2053(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc2053->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc2053_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc2053_pm_ops, gc2053_power_off,
				 gc2053_power_on, NULL);

static const struct of_device_id gc2053_of_match[] = {
	{ .compatible = "galaxycore,gc2053" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc2053_of_match);

static struct i2c_driver gc2053_driver = {
	.driver = {
		.name = "gc2053",
		.of_match_table = gc2053_of_match,
		.pm = pm_ptr(&gc2053_pm_ops),
	},
	.probe = gc2053_probe,
	.remove = gc2053_remove,
};
module_i2c_driver(gc2053_driver);

MODULE_DESCRIPTION("GalaxyCore GC2053 image sensor driver");
MODULE_LICENSE("GPL");
