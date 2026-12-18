// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC5603 2880x1620 RAW10 MIPI CSI-2 image sensor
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

#define GC5603_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC5603_CHIP_ID			0x5603
#define GC5603_REG_STREAM		CCI_REG8(0x0100)
#define GC5603_STREAM_ON		0x09
#define GC5603_STREAM_OFF		0x08
#define GC5603_REG_EXPOSURE		CCI_REG16(0x0202)
#define GC5603_REG_VTS			CCI_REG16(0x0340)

#define GC5603_WIDTH			2880
#define GC5603_HEIGHT			1620
#define GC5603_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10
#define GC5603_XCLK_FREQ		(27 * HZ_PER_MHZ)
#define GC5603_LINK_FREQ		423000000UL
/*
 * The sensor emits two pixels per clock: a line of 2384 clocks of 125.16
 * MHz lasts 19.05 us, which V4L2 counts as 2900 pixels (the shortest
 * line that holds the 2880 active ones) at 152.25 MHz. 1750 lines make
 * 30 fps.
 */
#define GC5603_PIXEL_RATE		152250000
#define GC5603_HTS			2900
#define GC5603_VTS_MIN			1750
#define GC5603_VTS_DEF			1750
#define GC5603_VTS_MAX			0x3fff
#define GC5603_EXPOSURE_MIN		2
#define GC5603_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The other columns are the register values the sensor wants with each step.
 */
#define GC5603_GAIN_UNITY		1024

struct gc5603_gain {
	u32 gain;
	u8 val[7];
};

static const u32 gc5603_gain_regs[] = {
	CCI_REG8(0x0614),
	CCI_REG8(0x0615),
	CCI_REG8(0x0225),
	CCI_REG8(0x1467),
	CCI_REG8(0x1468),
	CCI_REG8(0x00b8),
	CCI_REG8(0x00b9),
};

static const struct gc5603_gain gc5603_gains[] = {
	{ 1024, { 0x00, 0x00, 0x04, 0x19, 0x19, 0x01, 0x00 } },
	{ 1184, { 0x90, 0x02, 0x04, 0x1b, 0x1b, 0x01, 0x0a } },
	{ 1312, { 0x00, 0x00, 0x00, 0x19, 0x19, 0x01, 0x12 } },
	{ 1536, { 0x90, 0x02, 0x00, 0x1b, 0x1b, 0x01, 0x20 } },
	{ 1792, { 0x01, 0x00, 0x00, 0x19, 0x19, 0x01, 0x30 } },
	{ 2128, { 0x91, 0x02, 0x00, 0x1b, 0x1b, 0x02, 0x05 } },
	{ 2448, { 0x02, 0x00, 0x00, 0x1a, 0x1a, 0x02, 0x19 } },
	{ 3056, { 0x92, 0x02, 0x00, 0x1c, 0x1c, 0x02, 0x3f } },
	{ 3584, { 0x03, 0x00, 0x00, 0x1a, 0x1a, 0x03, 0x20 } },
	{ 4256, { 0x93, 0x02, 0x00, 0x1d, 0x1d, 0x04, 0x0a } },
	{ 5152, { 0x00, 0x00, 0x01, 0x1d, 0x1d, 0x05, 0x02 } },
	{ 6032, { 0x90, 0x02, 0x01, 0x20, 0x20, 0x05, 0x39 } },
	{ 7104, { 0x01, 0x00, 0x01, 0x1e, 0x1e, 0x06, 0x3c } },
	{ 8400, { 0x91, 0x02, 0x01, 0x20, 0x20, 0x08, 0x0d } },
	{ 9744, { 0x02, 0x00, 0x01, 0x20, 0x20, 0x09, 0x21 } },
	{ 11504, { 0x92, 0x02, 0x01, 0x22, 0x22, 0x0b, 0x0f } },
	{ 13680, { 0x03, 0x00, 0x01, 0x21, 0x21, 0x0d, 0x17 } },
	{ 16176, { 0x93, 0x02, 0x01, 0x23, 0x23, 0x0f, 0x33 } },
	{ 19200, { 0x04, 0x00, 0x01, 0x23, 0x23, 0x12, 0x30 } },
	{ 22784, { 0x94, 0x02, 0x01, 0x25, 0x25, 0x16, 0x10 } },
	{ 27024, { 0x05, 0x00, 0x01, 0x24, 0x24, 0x1a, 0x19 } },
	{ 32048, { 0x95, 0x02, 0x01, 0x26, 0x26, 0x1f, 0x13 } },
	{ 38016, { 0x06, 0x00, 0x01, 0x26, 0x26, 0x25, 0x08 } },
	{ 45104, { 0x96, 0x02, 0x01, 0x28, 0x28, 0x2c, 0x03 } },
	{ 53488, { 0xb6, 0x04, 0x01, 0x28, 0x28, 0x34, 0x0f } },
	{ 63440, { 0x86, 0x06, 0x01, 0x2a, 0x2a, 0x3d, 0x3d } },
};

/* 2880x1620, 27 MHz xclk, 846 Mbit/s per lane, 152.2 MHz pixel clock */
static const struct cci_reg_sequence gc5603_2880x1620_regs[] = {
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x0a38), 0x02 },
	{ CCI_REG8(0x0a38), 0x03 },
	{ CCI_REG8(0x0a20), 0x07 },
	{ CCI_REG8(0x06ab), 0x03 },
	{ CCI_REG8(0x061c), 0x50 },
	{ CCI_REG8(0x061d), 0x05 },
	{ CCI_REG8(0x061e), 0x70 },
	{ CCI_REG8(0x061f), 0x03 },
	{ CCI_REG8(0x0a21), 0x08 },
	{ CCI_REG8(0x0a34), 0x40 },
	{ CCI_REG8(0x0a35), 0x11 },
	{ CCI_REG8(0x0a36), 0x5e },
	{ CCI_REG8(0x0a37), 0x03 },
	{ CCI_REG8(0x0314), 0x50 },
	{ CCI_REG8(0x0315), 0x32 },
	{ CCI_REG8(0x031c), 0xce },
	{ CCI_REG8(0x0219), 0x47 },
	{ CCI_REG8(0x0342), 0x04 },
	{ CCI_REG8(0x0343), 0xa8 },
	{ CCI_REG8(0x0340), 0x06 },
	{ CCI_REG8(0x0341), 0xd6 },
	{ CCI_REG8(0x0202), 0x06 },
	{ CCI_REG8(0x0203), 0xc6 },
	{ CCI_REG8(0x0345), 0x02 },
	{ CCI_REG8(0x0347), 0x02 },
	{ CCI_REG8(0x0348), 0x0b },
	{ CCI_REG8(0x0349), 0x98 },
	{ CCI_REG8(0x034a), 0x06 },
	{ CCI_REG8(0x034b), 0x8a },
	{ CCI_REG8(0x0094), 0x0b },
	{ CCI_REG8(0x0095), 0x40 },
	{ CCI_REG8(0x0096), 0x06 },
	{ CCI_REG8(0x0097), 0x54 },
	{ CCI_REG8(0x0099), 0x17 },
	{ CCI_REG8(0x009b), 0x28 },
	{ CCI_REG8(0x060c), 0x01 },
	{ CCI_REG8(0x060e), 0xd2 },
	{ CCI_REG8(0x060f), 0x05 },
	{ CCI_REG8(0x070c), 0x01 },
	{ CCI_REG8(0x070e), 0xd2 },
	{ CCI_REG8(0x070f), 0x05 },
	{ CCI_REG8(0x0909), 0x07 },
	{ CCI_REG8(0x0902), 0x04 },
	{ CCI_REG8(0x0904), 0x0b },
	{ CCI_REG8(0x0907), 0x54 },
	{ CCI_REG8(0x0908), 0x06 },
	{ CCI_REG8(0x0903), 0x9d },
	{ CCI_REG8(0x072a), 0x1c },
	{ CCI_REG8(0x072b), 0x1c },
	{ CCI_REG8(0x0724), 0x2b },
	{ CCI_REG8(0x0727), 0x2b },
	{ CCI_REG8(0x1466), 0x18 },
	{ CCI_REG8(0x1467), 0x08 },
	{ CCI_REG8(0x1468), 0x10 },
	{ CCI_REG8(0x1469), 0x80 },
	{ CCI_REG8(0x146a), 0xe8 },
	{ CCI_REG8(0x0707), 0x07 },
	{ CCI_REG8(0x0737), 0x0f },
	{ CCI_REG8(0x0704), 0x01 },
	{ CCI_REG8(0x0706), 0x03 },
	{ CCI_REG8(0x0716), 0x03 },
	{ CCI_REG8(0x0708), 0xc8 },
	{ CCI_REG8(0x0718), 0xc8 },
	{ CCI_REG8(0x061a), 0x02 },
	{ CCI_REG8(0x1430), 0x80 },
	{ CCI_REG8(0x1407), 0x10 },
	{ CCI_REG8(0x1408), 0x16 },
	{ CCI_REG8(0x1409), 0x03 },
	{ CCI_REG8(0x1438), 0x01 },
	{ CCI_REG8(0x02ce), 0x03 },
	{ CCI_REG8(0x0245), 0xc9 },
	{ CCI_REG8(0x023a), 0x08 },
	{ CCI_REG8(0x02cd), 0x88 },
	{ CCI_REG8(0x0612), 0x02 },
	{ CCI_REG8(0x0613), 0xc7 },
	{ CCI_REG8(0x0243), 0x03 },
	{ CCI_REG8(0x0089), 0x03 },
	{ CCI_REG8(0x0002), 0xab },
	{ CCI_REG8(0x0040), 0xa3 },
	{ CCI_REG8(0x0075), 0x64 },
	{ CCI_REG8(0x0004), 0x0f },
	{ CCI_REG8(0x0053), 0x0a },
	{ CCI_REG8(0x0205), 0x0c },
	{ CCI_REG8(0x0052), 0x02 },
	{ CCI_REG8(0x0076), 0x01 },
	{ CCI_REG8(0x021a), 0x10 },
	{ CCI_REG8(0x0049), 0x0f },
	{ CCI_REG8(0x004a), 0x3c },
	{ CCI_REG8(0x004b), 0x00 },
	{ CCI_REG8(0x0430), 0x25 },
	{ CCI_REG8(0x0431), 0x25 },
	{ CCI_REG8(0x0432), 0x25 },
	{ CCI_REG8(0x0433), 0x25 },
	{ CCI_REG8(0x0434), 0x59 },
	{ CCI_REG8(0x0435), 0x59 },
	{ CCI_REG8(0x0436), 0x59 },
	{ CCI_REG8(0x0437), 0x59 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a54), 0x0e },
	{ CCI_REG8(0x0a65), 0x10 },
	{ CCI_REG8(0x0a98), 0x04 },
	{ CCI_REG8(0x05be), 0x00 },
	{ CCI_REG8(0x05a9), 0x01 },
	{ CCI_REG8(0x0023), 0x00 },
	{ CCI_REG8(0x0022), 0x00 },
	{ CCI_REG8(0x0025), 0x00 },
	{ CCI_REG8(0x0024), 0x00 },
	{ CCI_REG8(0x0028), 0x0b },
	{ CCI_REG8(0x0029), 0x98 },
	{ CCI_REG8(0x002a), 0x06 },
	{ CCI_REG8(0x002b), 0x86 },
	{ CCI_REG8(0x0a83), 0xe0 },
	{ CCI_REG8(0x0a72), 0x02 },
	{ CCI_REG8(0x0a73), 0x60 },
	{ CCI_REG8(0x0a75), 0x41 },
	{ CCI_REG8(0x0a70), 0x03 },
	{ CCI_REG8(0x0a5a), 0x80 },
	{ CCI_REG8(0x0181), 0x30 },
	{ CCI_REG8(0x0182), 0x05 },
	{ CCI_REG8(0x0185), 0x01 },
	{ CCI_REG8(0x0180), 0x46 },
	{ CCI_REG8(0x0100), 0x08 },
	{ CCI_REG8(0x010d), 0x10 },
	{ CCI_REG8(0x010e), 0x0e },
	{ CCI_REG8(0x0113), 0x02 },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0115), 0x10 },
};

static const s64 gc5603_link_freqs[] = { GC5603_LINK_FREQ };

static const char * const gc5603_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct gc5603 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc5603_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct gc5603 *to_gc5603(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc5603, sd);
}

static const struct gc5603_gain *gc5603_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(gc5603_gains) - 1; i > 0; i--)
		if (gc5603_gains[i].gain <= gain)
			break;

	return &gc5603_gains[i];
}

static int gc5603_set_gain(struct gc5603 *gc5603, u32 gain)
{
	const struct gc5603_gain *g = gc5603_gain_floor(gain);
	int ret = 0;

	cci_write(gc5603->regmap, CCI_REG8(0x031d), 0x2d, &ret);
	cci_write(gc5603->regmap, gc5603_gain_regs[0], g->val[0], &ret);
	cci_write(gc5603->regmap, gc5603_gain_regs[1], g->val[1], &ret);
	cci_write(gc5603->regmap, gc5603_gain_regs[2], g->val[2], &ret);
	cci_write(gc5603->regmap, CCI_REG8(0x031d), 0x28, &ret);
	cci_write(gc5603->regmap, gc5603_gain_regs[3], g->val[3], &ret);
	cci_write(gc5603->regmap, gc5603_gain_regs[4], g->val[4], &ret);
	cci_write(gc5603->regmap, gc5603_gain_regs[5], g->val[5], &ret);
	cci_write(gc5603->regmap, gc5603_gain_regs[6], g->val[6], &ret);

	return ret;
}

static int gc5603_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = gc5603_gain_floor(ctrl->val)->gain;

	return 0;
}

static int gc5603_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc5603 *gc5603 = container_of(ctrl->handler, struct gc5603, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC5603_HEIGHT + ctrl->val - GC5603_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc5603->exposure,
					       gc5603->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, gc5603->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc5603->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc5603->regmap, GC5603_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc5603_set_gain(gc5603, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc5603->regmap, GC5603_REG_VTS,
			  GC5603_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(gc5603->regmap, CCI_REG8(0x022c), 0x03,
				(gc5603->hflip->val ? 0x01 : 0) |
				(gc5603->vflip->val ? 0x02 : 0), &ret);
		cci_update_bits(gc5603->regmap, CCI_REG8(0x0063), 0x33,
				(gc5603->hflip->val ? 0x11 : 0) |
				(gc5603->vflip->val ? 0x22 : 0), &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(gc5603->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc5603_ctrl_ops = {
	.try_ctrl = gc5603_try_ctrl,
	.s_ctrl = gc5603_set_ctrl,
};

static int gc5603_init_controls(struct gc5603 *gc5603)
{
	struct v4l2_ctrl_handler *hdl = &gc5603->ctrls;
	const struct gc5603_gain *last = &gc5603_gains[ARRAY_SIZE(gc5603_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   gc5603_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC5603_PIXEL_RATE,
			  GC5603_PIXEL_RATE, 1, GC5603_PIXEL_RATE);

	gc5603->hblank = v4l2_ctrl_new_std(hdl, &gc5603_ctrl_ops,
					   V4L2_CID_HBLANK,
					   GC5603_HTS - GC5603_WIDTH,
					   GC5603_HTS - GC5603_WIDTH, 1,
					   GC5603_HTS - GC5603_WIDTH);
	if (gc5603->hblank)
		gc5603->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc5603->vblank = v4l2_ctrl_new_std(hdl, &gc5603_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC5603_VTS_MIN - GC5603_HEIGHT,
					   GC5603_VTS_MAX - GC5603_HEIGHT, 1,
					   GC5603_VTS_DEF - GC5603_HEIGHT);

	gc5603->exposure = v4l2_ctrl_new_std(hdl, &gc5603_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC5603_EXPOSURE_MIN,
					     GC5603_VTS_DEF -
					     GC5603_EXPOSURE_MARGIN, 1,
					     GC5603_VTS_DEF -
					     GC5603_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc5603_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC5603_GAIN_UNITY, last->gain, 1, GC5603_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	gc5603->hflip = v4l2_ctrl_new_std(hdl, &gc5603_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	gc5603->vflip = v4l2_ctrl_new_std(hdl, &gc5603_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &gc5603->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(gc5603->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc5603_ctrl_ops, &props);
	if (ret)
		goto err_free;

	gc5603->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int gc5603_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc5603 *gc5603 = to_gc5603(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(gc5603->supplies),
				    gc5603->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc5603->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc5603->supplies),
				       gc5603->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(gc5603->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(gc5603->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(gc5603->reset_gpio, 1);
	fsleep(20000);
	gpiod_set_value_cansleep(gc5603->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int gc5603_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc5603 *gc5603 = to_gc5603(sd);

	gpiod_set_value_cansleep(gc5603->reset_gpio, 1);
	gpiod_set_value_cansleep(gc5603->pwdn_gpio, 1);
	clk_disable_unprepare(gc5603->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc5603->supplies), gc5603->supplies);

	return 0;
}

static int gc5603_identify(struct gc5603 *gc5603)
{
	u64 id;
	int ret;

	ret = cci_read(gc5603->regmap, GC5603_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(gc5603->dev, ret, "failed to read chip id\n");

	if (id != GC5603_CHIP_ID)
		return dev_err_probe(gc5603->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int gc5603_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc5603 *gc5603 = to_gc5603(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc5603->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc5603->regmap, gc5603_2880x1620_regs,
				  ARRAY_SIZE(gc5603_2880x1620_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&gc5603->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(gc5603->regmap, GC5603_REG_STREAM, GC5603_STREAM_ON, NULL);
	if (ret)
		goto err_put;

	/* The vendor sequence waits for the frame structure to take effect */
	fsleep(32000);

	return 0;

err_put:
	pm_runtime_put_autosuspend(gc5603->dev);

	return ret;
}

static int gc5603_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc5603 *gc5603 = to_gc5603(sd);
	int ret;

	ret = cci_write(gc5603->regmap, GC5603_REG_STREAM, GC5603_STREAM_OFF, NULL);
	pm_runtime_put_autosuspend(gc5603->dev);

	return ret;
}

static void gc5603_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC5603_WIDTH;
	fmt->height = GC5603_HEIGHT;
	fmt->code = GC5603_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc5603_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	gc5603_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = GC5603_WIDTH;
	crop->height = GC5603_HEIGHT;

	return 0;
}

static int gc5603_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	gc5603_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int gc5603_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC5603_MBUS_CODE;

	return 0;
}

static int gc5603_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC5603_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC5603_WIDTH;
	fse->max_width = GC5603_WIDTH;
	fse->min_height = GC5603_HEIGHT;
	fse->max_height = GC5603_HEIGHT;

	return 0;
}

static int gc5603_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC5603_WIDTH;
		sel->r.height = GC5603_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops gc5603_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc5603_pad_ops = {
	.enum_mbus_code = gc5603_enum_mbus_code,
	.enum_frame_size = gc5603_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc5603_set_fmt,
	.get_selection = gc5603_get_selection,
	.enable_streams = gc5603_enable_streams,
	.disable_streams = gc5603_disable_streams,
};

static const struct v4l2_subdev_ops gc5603_subdev_ops = {
	.video = &gc5603_video_ops,
	.pad = &gc5603_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc5603_internal_ops = {
	.init_state = gc5603_init_state,
};

static int gc5603_check_endpoint(struct gc5603 *gc5603)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(gc5603->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(gc5603->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(gc5603->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(gc5603->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != GC5603_LINK_FREQ)
		ret = dev_err_probe(gc5603->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    GC5603_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int gc5603_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc5603 *gc5603;
	unsigned int i;
	int ret;

	gc5603 = devm_kzalloc(dev, sizeof(*gc5603), GFP_KERNEL);
	if (!gc5603)
		return -ENOMEM;

	gc5603->dev = dev;

	ret = gc5603_check_endpoint(gc5603);
	if (ret)
		return ret;

	gc5603->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gc5603->regmap))
		return dev_err_probe(dev, PTR_ERR(gc5603->regmap),
				     "failed to init CCI\n");

	gc5603->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC5603_XCLK_FREQ);
	if (IS_ERR(gc5603->xclk))
		return dev_err_probe(dev, PTR_ERR(gc5603->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(gc5603_supply_names); i++)
		gc5603->supplies[i].supply = gc5603_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc5603->supplies),
				      gc5603->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	gc5603->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc5603->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5603->reset_gpio),
				     "failed to get reset gpio\n");

	gc5603->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(gc5603->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5603->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&gc5603->sd, client, &gc5603_subdev_ops);
	gc5603->sd.internal_ops = &gc5603_internal_ops;
	gc5603->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc5603->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc5603->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc5603->sd.entity, 1, &gc5603->pad);
	if (ret)
		return ret;

	ret = gc5603_init_controls(gc5603);
	if (ret)
		goto err_entity;

	gc5603->sd.state_lock = gc5603->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc5603->sd);
	if (ret)
		goto err_ctrls;

	ret = gc5603_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = gc5603_identify(gc5603);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc5603->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	gc5603_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&gc5603->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&gc5603->ctrls);
err_entity:
	media_entity_cleanup(&gc5603->sd.entity);

	return ret;
}

static void gc5603_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc5603 *gc5603 = to_gc5603(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc5603->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc5603_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc5603_pm_ops, gc5603_power_off,
				 gc5603_power_on, NULL);

static const struct of_device_id gc5603_of_match[] = {
	{ .compatible = "galaxycore,gc5603" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc5603_of_match);

static struct i2c_driver gc5603_driver = {
	.driver = {
		.name = "gc5603",
		.of_match_table = gc5603_of_match,
		.pm = pm_ptr(&gc5603_pm_ops),
	},
	.probe = gc5603_probe,
	.remove = gc5603_remove,
};
module_i2c_driver(gc5603_driver);

MODULE_DESCRIPTION("GalaxyCore GC5603 image sensor driver");
MODULE_LICENSE("GPL");
