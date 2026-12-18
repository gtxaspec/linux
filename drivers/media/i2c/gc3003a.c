// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC3003A 2304x1296 RAW10 MIPI CSI-2 image sensor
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

#define GC3003A_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC3003A_CHIP_ID			0x3003
#define GC3003A_REG_STREAM		CCI_REG8(0x023e)
#define GC3003A_STREAM_ON		0x99
#define GC3003A_STREAM_OFF		0x00
#define GC3003A_REG_EXPOSURE		CCI_REG16(0x0d03)
#define GC3003A_REG_VTS			CCI_REG16(0x0d41)

#define GC3003A_WIDTH			2304
#define GC3003A_HEIGHT			1296
#define GC3003A_MBUS_CODE		MEDIA_BUS_FMT_SRGGB10_1X10
#define GC3003A_XCLK_FREQ		(27 * HZ_PER_MHZ)
#define GC3003A_LINK_FREQ		250000000UL
/* Line length 2688 pixel clocks and 1340 lines make 30 fps */
#define GC3003A_PIXEL_RATE		108057600
#define GC3003A_HTS			2688
#define GC3003A_VTS_MIN			1340
#define GC3003A_VTS_DEF			1340
#define GC3003A_VTS_MAX			0x3fff
#define GC3003A_EXPOSURE_MIN		2
#define GC3003A_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The other columns are the register values the sensor wants with each step.
 */
#define GC3003A_GAIN_UNITY		1024

struct gc3003a_gain {
	u32 gain;
	u8 val[6];
};

static const u32 gc3003a_gain_regs[] = {
	CCI_REG8(0x00d1),
	CCI_REG8(0x00d0),
	CCI_REG8(0x0080),
	CCI_REG8(0x0155),
	CCI_REG8(0x00b8),
	CCI_REG8(0x00b9),
};

static const struct gc3003a_gain gc3003a_gains[] = {
	{ 1024, { 0x00, 0x00, 0x05, 0x01, 0x01, 0x00 } },
	{ 1216, { 0x0a, 0x00, 0x06, 0x01, 0x01, 0x0c } },
	{ 1440, { 0x00, 0x01, 0x06, 0x01, 0x01, 0x1a } },
	{ 1696, { 0x0a, 0x01, 0x08, 0x01, 0x01, 0x2a } },
	{ 2048, { 0x20, 0x00, 0x0a, 0x02, 0x02, 0x00 } },
	{ 2432, { 0x25, 0x00, 0x0a, 0x03, 0x02, 0x18 } },
	{ 2864, { 0x20, 0x01, 0x0a, 0x04, 0x02, 0x33 } },
	{ 3392, { 0x25, 0x01, 0x0b, 0x05, 0x03, 0x14 } },
	{ 4096, { 0x30, 0x00, 0x0b, 0x06, 0x04, 0x00 } },
	{ 4848, { 0x32, 0x80, 0x0c, 0x09, 0x04, 0x2f } },
	{ 5728, { 0x30, 0x01, 0x0c, 0x0c, 0x05, 0x26 } },
	{ 6800, { 0x32, 0x81, 0x0d, 0x0e, 0x06, 0x29 } },
	{ 8192, { 0x38, 0x00, 0x0e, 0x10, 0x08, 0x00 } },
	{ 9712, { 0x39, 0x40, 0x10, 0x12, 0x09, 0x1f } },
	{ 11456, { 0x38, 0x01, 0x12, 0x12, 0x0b, 0x0d } },
	{ 13568, { 0x39, 0x41, 0x14, 0x14, 0x0d, 0x12 } },
	{ 16384, { 0x30, 0x08, 0x15, 0x16, 0x10, 0x00 } },
	{ 19424, { 0x32, 0x88, 0x18, 0x1a, 0x12, 0x3e } },
	{ 22944, { 0x30, 0x09, 0x1a, 0x1d, 0x16, 0x1a } },
	{ 27184, { 0x32, 0x89, 0x1c, 0x22, 0x1a, 0x23 } },
	{ 32768, { 0x38, 0x08, 0x1e, 0x26, 0x20, 0x00 } },
	{ 38831, { 0x39, 0x48, 0x20, 0x2d, 0x25, 0x3b } },
	{ 45839, { 0x38, 0x09, 0x22, 0x32, 0x2c, 0x33 } },
	{ 54287, { 0x39, 0x49, 0x24, 0x3a, 0x35, 0x06 } },
	{ 65536, { 0x38, 0x0a, 0x26, 0x42, 0x3f, 0x3f } },
};

/* 2304x1296, 27 MHz xclk, 500 Mbit/s per lane, 108.1 MHz pixel clock */
static const struct cci_reg_sequence gc3003a_2304x1296_regs[] = {
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03f3), 0x00 },
	{ CCI_REG8(0x03f5), 0xc0 },
	{ CCI_REG8(0x03f6), 0x06 },
	{ CCI_REG8(0x03f7), 0x01 },
	{ CCI_REG8(0x03f8), 0x46 },
	{ CCI_REG8(0x03f9), 0x13 },
	{ CCI_REG8(0x03fa), 0x00 },
	{ CCI_REG8(0x03e0), 0x16 },
	{ CCI_REG8(0x03e1), 0x0d },
	{ CCI_REG8(0x03e2), 0x30 },
	{ CCI_REG8(0x03e4), 0x08 },
	{ CCI_REG8(0x03fc), 0xce },
	{ CCI_REG8(0x0d05), 0x05 },
	{ CCI_REG8(0x0d06), 0x40 },
	{ CCI_REG8(0x0d76), 0x00 },
	{ CCI_REG8(0x0d41), 0x05 },
	{ CCI_REG8(0x0d42), 0x3c },
	{ CCI_REG8(0x0d0a), 0x02 },
	{ CCI_REG8(0x000c), 0x02 },
	{ CCI_REG8(0x0d0d), 0x05 },
	{ CCI_REG8(0x0d0e), 0x18 },
	{ CCI_REG8(0x000f), 0x09 },
	{ CCI_REG8(0x0010), 0x08 },
	{ CCI_REG8(0x0017), 0x0c },
	{ CCI_REG8(0x0d53), 0x12 },
	{ CCI_REG8(0x0051), 0x03 },
	{ CCI_REG8(0x0082), 0x01 },
	{ CCI_REG8(0x008c), 0x05 },
	{ CCI_REG8(0x008d), 0xd0 },
	{ CCI_REG8(0x0db7), 0x01 },
	{ CCI_REG8(0x0db0), 0xad },
	{ CCI_REG8(0x0db1), 0x00 },
	{ CCI_REG8(0x0db2), 0x8c },
	{ CCI_REG8(0x0db3), 0xf4 },
	{ CCI_REG8(0x0db4), 0x00 },
	{ CCI_REG8(0x0db5), 0x97 },
	{ CCI_REG8(0x0db6), 0x08 },
	{ CCI_REG8(0x0d25), 0xcb },
	{ CCI_REG8(0x0d4a), 0x04 },
	{ CCI_REG8(0x00d2), 0x70 },
	{ CCI_REG8(0x00d7), 0x19 },
	{ CCI_REG8(0x00d9), 0x1c },
	{ CCI_REG8(0x00da), 0xc1 },
	{ CCI_REG8(0x0d55), 0x1b },
	{ CCI_REG8(0x0d92), 0x17 },
	{ CCI_REG8(0x0dc2), 0x30 },
	{ CCI_REG8(0x0d2a), 0x30 },
	{ CCI_REG8(0x0d19), 0x51 },
	{ CCI_REG8(0x0d29), 0x30 },
	{ CCI_REG8(0x0d20), 0x30 },
	{ CCI_REG8(0x0d72), 0x12 },
	{ CCI_REG8(0x0d4e), 0x12 },
	{ CCI_REG8(0x0d43), 0x20 },
	{ CCI_REG8(0x0050), 0x0c },
	{ CCI_REG8(0x006e), 0x03 },
	{ CCI_REG8(0x0153), 0x50 },
	{ CCI_REG8(0x0192), 0x04 },
	{ CCI_REG8(0x0194), 0x02 },
	{ CCI_REG8(0x0195), 0x05 },
	{ CCI_REG8(0x0196), 0x10 },
	{ CCI_REG8(0x0197), 0x09 },
	{ CCI_REG8(0x0198), 0x00 },
	{ CCI_REG8(0x0077), 0x01 },
	{ CCI_REG8(0x0078), 0x04 },
	{ CCI_REG8(0x0079), 0x65 },
	{ CCI_REG8(0x0067), 0xc0 },
	{ CCI_REG8(0x0054), 0xff },
	{ CCI_REG8(0x0055), 0x02 },
	{ CCI_REG8(0x0056), 0x00 },
	{ CCI_REG8(0x0057), 0x04 },
	{ CCI_REG8(0x005a), 0xff },
	{ CCI_REG8(0x005b), 0x07 },
	{ CCI_REG8(0x00d5), 0x03 },
	{ CCI_REG8(0x0102), 0x10 },
	{ CCI_REG8(0x0d4a), 0x04 },
	{ CCI_REG8(0x04e0), 0xff },
	{ CCI_REG8(0x031e), 0x3e },
	{ CCI_REG8(0x0159), 0x01 },
	{ CCI_REG8(0x014f), 0x28 },
	{ CCI_REG8(0x0150), 0x40 },
	{ CCI_REG8(0x0026), 0x00 },
	{ CCI_REG8(0x0d26), 0xa0 },
	{ CCI_REG8(0x0414), 0x76 },
	{ CCI_REG8(0x0415), 0x75 },
	{ CCI_REG8(0x0416), 0x75 },
	{ CCI_REG8(0x0417), 0x76 },
	{ CCI_REG8(0x0155), 0x01 },
	{ CCI_REG8(0x0170), 0x3f },
	{ CCI_REG8(0x0171), 0x3f },
	{ CCI_REG8(0x0172), 0x3f },
	{ CCI_REG8(0x0173), 0x3f },
	{ CCI_REG8(0x0428), 0x0b },
	{ CCI_REG8(0x0429), 0x0b },
	{ CCI_REG8(0x042a), 0x0b },
	{ CCI_REG8(0x042b), 0x0b },
	{ CCI_REG8(0x042c), 0x0b },
	{ CCI_REG8(0x042d), 0x0b },
	{ CCI_REG8(0x042e), 0x0b },
	{ CCI_REG8(0x042f), 0x0b },
	{ CCI_REG8(0x0430), 0x05 },
	{ CCI_REG8(0x0431), 0x05 },
	{ CCI_REG8(0x0432), 0x05 },
	{ CCI_REG8(0x0433), 0x05 },
	{ CCI_REG8(0x0434), 0x04 },
	{ CCI_REG8(0x0435), 0x04 },
	{ CCI_REG8(0x0436), 0x04 },
	{ CCI_REG8(0x0437), 0x04 },
	{ CCI_REG8(0x0438), 0x18 },
	{ CCI_REG8(0x0439), 0x18 },
	{ CCI_REG8(0x043a), 0x18 },
	{ CCI_REG8(0x043b), 0x18 },
	{ CCI_REG8(0x043c), 0x1d },
	{ CCI_REG8(0x043d), 0x20 },
	{ CCI_REG8(0x043e), 0x22 },
	{ CCI_REG8(0x043f), 0x24 },
	{ CCI_REG8(0x0468), 0x04 },
	{ CCI_REG8(0x0469), 0x04 },
	{ CCI_REG8(0x046a), 0x04 },
	{ CCI_REG8(0x046b), 0x04 },
	{ CCI_REG8(0x046c), 0x04 },
	{ CCI_REG8(0x046d), 0x04 },
	{ CCI_REG8(0x046e), 0x04 },
	{ CCI_REG8(0x046f), 0x04 },
	{ CCI_REG8(0x0108), 0xf0 },
	{ CCI_REG8(0x0109), 0x80 },
	{ CCI_REG8(0x0d03), 0x05 },
	{ CCI_REG8(0x0d04), 0x00 },
	{ CCI_REG8(0x007a), 0x60 },
	{ CCI_REG8(0x00d0), 0x00 },
	{ CCI_REG8(0x0080), 0x05 },
	{ CCI_REG8(0x0291), 0x0f },
	{ CCI_REG8(0x0292), 0xff },
	{ CCI_REG8(0x0201), 0x27 },
	{ CCI_REG8(0x0202), 0x53 },
	{ CCI_REG8(0x0203), 0x4e },
	{ CCI_REG8(0x0206), 0x03 },
	{ CCI_REG8(0x0212), 0x0b },
	{ CCI_REG8(0x0213), 0x40 },
	{ CCI_REG8(0x0215), 0x12 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x0183), 0x09 },
	{ CCI_REG8(0x0187), 0x51 },
	{ CCI_REG8(0x0d22), 0x04 },
	{ CCI_REG8(0x0d21), 0x3c },
	{ CCI_REG8(0x0d03), 0x01 },
	{ CCI_REG8(0x0d04), 0x28 },
	{ CCI_REG8(0x0d23), 0x0e },
	{ CCI_REG8(0x03fe), 0x00 },
};

static const s64 gc3003a_link_freqs[] = { GC3003A_LINK_FREQ };

static const char * const gc3003a_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct gc3003a {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc3003a_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct gc3003a *to_gc3003a(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc3003a, sd);
}

static const struct gc3003a_gain *gc3003a_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(gc3003a_gains) - 1; i > 0; i--)
		if (gc3003a_gains[i].gain <= gain)
			break;

	return &gc3003a_gains[i];
}

static int gc3003a_set_gain(struct gc3003a *gc3003a, u32 gain)
{
	const struct gc3003a_gain *g = gc3003a_gain_floor(gain);
	int ret = 0;

	cci_write(gc3003a->regmap, gc3003a_gain_regs[0], g->val[0], &ret);
	cci_write(gc3003a->regmap, gc3003a_gain_regs[1], g->val[1], &ret);
	cci_write(gc3003a->regmap, gc3003a_gain_regs[2], g->val[2], &ret);
	cci_write(gc3003a->regmap, gc3003a_gain_regs[3], g->val[3], &ret);
	cci_write(gc3003a->regmap, gc3003a_gain_regs[4], g->val[4], &ret);
	cci_write(gc3003a->regmap, gc3003a_gain_regs[5], g->val[5], &ret);

	return ret;
}

static int gc3003a_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = gc3003a_gain_floor(ctrl->val)->gain;

	return 0;
}

static int gc3003a_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc3003a *gc3003a = container_of(ctrl->handler, struct gc3003a, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC3003A_HEIGHT + ctrl->val - GC3003A_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc3003a->exposure,
					       gc3003a->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, gc3003a->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc3003a->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc3003a->regmap, GC3003A_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc3003a_set_gain(gc3003a, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc3003a->regmap, GC3003A_REG_VTS,
			  GC3003A_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(gc3003a->regmap, CCI_REG8(0x0d15), 0x03,
				(gc3003a->hflip->val ? 0x01 : 0) |
				(gc3003a->vflip->val ? 0x02 : 0), &ret);
		cci_update_bits(gc3003a->regmap, CCI_REG8(0x0015), 0x03,
				(gc3003a->hflip->val ? 0x01 : 0) |
				(gc3003a->vflip->val ? 0x02 : 0), &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(gc3003a->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc3003a_ctrl_ops = {
	.try_ctrl = gc3003a_try_ctrl,
	.s_ctrl = gc3003a_set_ctrl,
};

static int gc3003a_init_controls(struct gc3003a *gc3003a)
{
	struct v4l2_ctrl_handler *hdl = &gc3003a->ctrls;
	const struct gc3003a_gain *last = &gc3003a_gains[ARRAY_SIZE(gc3003a_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   gc3003a_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC3003A_PIXEL_RATE,
			  GC3003A_PIXEL_RATE, 1, GC3003A_PIXEL_RATE);

	gc3003a->hblank = v4l2_ctrl_new_std(hdl, &gc3003a_ctrl_ops,
					    V4L2_CID_HBLANK,
					   GC3003A_HTS - GC3003A_WIDTH,
					   GC3003A_HTS - GC3003A_WIDTH, 1,
					   GC3003A_HTS - GC3003A_WIDTH);
	if (gc3003a->hblank)
		gc3003a->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc3003a->vblank = v4l2_ctrl_new_std(hdl, &gc3003a_ctrl_ops,
					    V4L2_CID_VBLANK,
					   GC3003A_VTS_MIN - GC3003A_HEIGHT,
					   GC3003A_VTS_MAX - GC3003A_HEIGHT, 1,
					   GC3003A_VTS_DEF - GC3003A_HEIGHT);

	gc3003a->exposure = v4l2_ctrl_new_std(hdl, &gc3003a_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					     GC3003A_EXPOSURE_MIN,
					     GC3003A_VTS_DEF -
					     GC3003A_EXPOSURE_MARGIN, 1,
					     GC3003A_VTS_DEF -
					     GC3003A_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc3003a_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC3003A_GAIN_UNITY, last->gain, 1, GC3003A_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	gc3003a->hflip = v4l2_ctrl_new_std(hdl, &gc3003a_ctrl_ops, V4L2_CID_HFLIP,
					   0, 1, 1, 0);
	gc3003a->vflip = v4l2_ctrl_new_std(hdl, &gc3003a_ctrl_ops, V4L2_CID_VFLIP,
					   0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &gc3003a->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(gc3003a->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc3003a_ctrl_ops, &props);
	if (ret)
		goto err_free;

	gc3003a->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int gc3003a_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc3003a *gc3003a = to_gc3003a(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(gc3003a->supplies),
				    gc3003a->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc3003a->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc3003a->supplies),
				       gc3003a->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(gc3003a->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(gc3003a->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(gc3003a->reset_gpio, 1);
	fsleep(20000);
	gpiod_set_value_cansleep(gc3003a->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int gc3003a_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc3003a *gc3003a = to_gc3003a(sd);

	gpiod_set_value_cansleep(gc3003a->reset_gpio, 1);
	gpiod_set_value_cansleep(gc3003a->pwdn_gpio, 1);
	clk_disable_unprepare(gc3003a->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc3003a->supplies), gc3003a->supplies);

	return 0;
}

static int gc3003a_identify(struct gc3003a *gc3003a)
{
	u64 id;
	int ret;

	ret = cci_read(gc3003a->regmap, GC3003A_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(gc3003a->dev, ret, "failed to read chip id\n");

	if (id != GC3003A_CHIP_ID)
		return dev_err_probe(gc3003a->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int gc3003a_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc3003a *gc3003a = to_gc3003a(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc3003a->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc3003a->regmap, gc3003a_2304x1296_regs,
				  ARRAY_SIZE(gc3003a_2304x1296_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&gc3003a->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(gc3003a->regmap, GC3003A_REG_STREAM, GC3003A_STREAM_ON, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(gc3003a->dev);

	return ret;
}

static int gc3003a_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc3003a *gc3003a = to_gc3003a(sd);
	int ret;

	ret = cci_write(gc3003a->regmap, GC3003A_REG_STREAM, GC3003A_STREAM_OFF, NULL);
	pm_runtime_put_autosuspend(gc3003a->dev);

	return ret;
}

static void gc3003a_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC3003A_WIDTH;
	fmt->height = GC3003A_HEIGHT;
	fmt->code = GC3003A_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc3003a_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	gc3003a_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = GC3003A_WIDTH;
	crop->height = GC3003A_HEIGHT;

	return 0;
}

static int gc3003a_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	gc3003a_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int gc3003a_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC3003A_MBUS_CODE;

	return 0;
}

static int gc3003a_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC3003A_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC3003A_WIDTH;
	fse->max_width = GC3003A_WIDTH;
	fse->min_height = GC3003A_HEIGHT;
	fse->max_height = GC3003A_HEIGHT;

	return 0;
}

static int gc3003a_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC3003A_WIDTH;
		sel->r.height = GC3003A_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops gc3003a_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc3003a_pad_ops = {
	.enum_mbus_code = gc3003a_enum_mbus_code,
	.enum_frame_size = gc3003a_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc3003a_set_fmt,
	.get_selection = gc3003a_get_selection,
	.enable_streams = gc3003a_enable_streams,
	.disable_streams = gc3003a_disable_streams,
};

static const struct v4l2_subdev_ops gc3003a_subdev_ops = {
	.video = &gc3003a_video_ops,
	.pad = &gc3003a_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc3003a_internal_ops = {
	.init_state = gc3003a_init_state,
};

static int gc3003a_check_endpoint(struct gc3003a *gc3003a)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(gc3003a->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(gc3003a->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(gc3003a->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(gc3003a->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != GC3003A_LINK_FREQ)
		ret = dev_err_probe(gc3003a->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    GC3003A_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int gc3003a_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc3003a *gc3003a;
	unsigned int i;
	int ret;

	gc3003a = devm_kzalloc(dev, sizeof(*gc3003a), GFP_KERNEL);
	if (!gc3003a)
		return -ENOMEM;

	gc3003a->dev = dev;

	ret = gc3003a_check_endpoint(gc3003a);
	if (ret)
		return ret;

	gc3003a->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gc3003a->regmap))
		return dev_err_probe(dev, PTR_ERR(gc3003a->regmap),
				     "failed to init CCI\n");

	gc3003a->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
							GC3003A_XCLK_FREQ);
	if (IS_ERR(gc3003a->xclk))
		return dev_err_probe(dev, PTR_ERR(gc3003a->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(gc3003a_supply_names); i++)
		gc3003a->supplies[i].supply = gc3003a_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc3003a->supplies),
				      gc3003a->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	gc3003a->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc3003a->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc3003a->reset_gpio),
				     "failed to get reset gpio\n");

	gc3003a->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(gc3003a->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(gc3003a->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&gc3003a->sd, client, &gc3003a_subdev_ops);
	gc3003a->sd.internal_ops = &gc3003a_internal_ops;
	gc3003a->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc3003a->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc3003a->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc3003a->sd.entity, 1, &gc3003a->pad);
	if (ret)
		return ret;

	ret = gc3003a_init_controls(gc3003a);
	if (ret)
		goto err_entity;

	gc3003a->sd.state_lock = gc3003a->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc3003a->sd);
	if (ret)
		goto err_ctrls;

	ret = gc3003a_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = gc3003a_identify(gc3003a);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc3003a->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	gc3003a_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&gc3003a->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&gc3003a->ctrls);
err_entity:
	media_entity_cleanup(&gc3003a->sd.entity);

	return ret;
}

static void gc3003a_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc3003a *gc3003a = to_gc3003a(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc3003a->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc3003a_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc3003a_pm_ops, gc3003a_power_off,
				 gc3003a_power_on, NULL);

static const struct of_device_id gc3003a_of_match[] = {
	{ .compatible = "galaxycore,gc3003a" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc3003a_of_match);

static struct i2c_driver gc3003a_driver = {
	.driver = {
		.name = "gc3003a",
		.of_match_table = gc3003a_of_match,
		.pm = pm_ptr(&gc3003a_pm_ops),
	},
	.probe = gc3003a_probe,
	.remove = gc3003a_remove,
};
module_i2c_driver(gc3003a_driver);

MODULE_DESCRIPTION("GalaxyCore GC3003A image sensor driver");
MODULE_LICENSE("GPL");
