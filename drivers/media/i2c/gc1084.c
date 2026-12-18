// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC1084 1280x720 RAW10 MIPI CSI-2 image sensor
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

#define GC1084_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC1084_CHIP_ID			0x1084
#define GC1084_REG_STREAM		CCI_REG8(0x023e)
#define GC1084_STREAM_ON		0x98
#define GC1084_STREAM_OFF		0x00
#define GC1084_REG_EXPOSURE		CCI_REG16(0x0d03)
#define GC1084_REG_FLIP			CCI_REG8(0x0d15)
#define GC1084_FLIP_HFLIP		BIT(0)
#define GC1084_FLIP_VFLIP		BIT(1)
#define GC1084_REG_VTS			CCI_REG16(0x0d41)

#define GC1084_WIDTH			1280
#define GC1084_HEIGHT			720
#define GC1084_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10
#define GC1084_XCLK_FREQ		(27 * HZ_PER_MHZ)
#define GC1084_LINK_FREQ		198000000UL
/* Line length 2200 pixel clocks and 750 lines make 30 fps */
#define GC1084_PIXEL_RATE		49500000
#define GC1084_HTS			2200
#define GC1084_VTS_MIN			750
#define GC1084_VTS_DEF			750
#define GC1084_VTS_MAX			0x3fff
#define GC1084_EXPOSURE_MIN		2
#define GC1084_EXPOSURE_MARGIN		16

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The other columns are the register values the sensor wants with each step.
 */
#define GC1084_GAIN_UNITY		1024

struct gc1084_gain {
	u32 gain;
	u8 val[6];
};

static const u32 gc1084_gain_regs[] = {
	CCI_REG8(0x00d1),
	CCI_REG8(0x00d0),
	CCI_REG8(0x0dc1),
	CCI_REG8(0x00b8),
	CCI_REG8(0x00b9),
	CCI_REG8(0x0155),
};

static const struct gc1084_gain gc1084_gains[] = {
	{ 1024, { 0x00, 0x00, 0x00, 0x01, 0x00, 0x00 } },
	{ 1215, { 0x0a, 0x00, 0x00, 0x01, 0x0c, 0x00 } },
	{ 1440, { 0x00, 0x01, 0x00, 0x01, 0x1a, 0x00 } },
	{ 1696, { 0x0a, 0x01, 0x00, 0x01, 0x2a, 0x00 } },
	{ 2048, { 0x00, 0x02, 0x00, 0x02, 0x00, 0x00 } },
	{ 2432, { 0x0a, 0x02, 0x00, 0x02, 0x18, 0x00 } },
	{ 2863, { 0x00, 0x03, 0x00, 0x02, 0x33, 0x00 } },
	{ 3391, { 0x0a, 0x03, 0x00, 0x03, 0x14, 0x00 } },
	{ 4096, { 0x00, 0x04, 0x00, 0x04, 0x00, 0x02 } },
	{ 4848, { 0x0a, 0x04, 0x00, 0x04, 0x2f, 0x02 } },
	{ 5727, { 0x00, 0x05, 0x00, 0x05, 0x26, 0x02 } },
	{ 6799, { 0x0a, 0x05, 0x00, 0x06, 0x29, 0x02 } },
	{ 8192, { 0x00, 0x06, 0x00, 0x08, 0x00, 0x02 } },
	{ 9712, { 0x0a, 0x06, 0x00, 0x09, 0x1f, 0x04 } },
	{ 11455, { 0x12, 0x46, 0x00, 0x0b, 0x0d, 0x04 } },
	{ 13568, { 0x19, 0x66, 0x00, 0x0d, 0x12, 0x06 } },
	{ 16384, { 0x00, 0x04, 0x01, 0x10, 0x00, 0x06 } },
	{ 19423, { 0x0a, 0x04, 0x01, 0x12, 0x3e, 0x08 } },
	{ 22944, { 0x00, 0x05, 0x01, 0x16, 0x1a, 0x0a } },
	{ 27183, { 0x0a, 0x05, 0x01, 0x1a, 0x23, 0x0c } },
	{ 32768, { 0x00, 0x06, 0x01, 0x20, 0x00, 0x0c } },
	{ 38831, { 0x0a, 0x06, 0x01, 0x25, 0x3b, 0x0f } },
	{ 45839, { 0x12, 0x46, 0x01, 0x2c, 0x33, 0x12 } },
	{ 54287, { 0x19, 0x66, 0x01, 0x35, 0x06, 0x14 } },
	{ 65536, { 0x20, 0x06, 0x01, 0x3f, 0x3f, 0x15 } },
	{ 143913, { 0x0a, 0x04, 0x01, 0x4c, 0x38, 0x17 } },
	{ 347726, { 0x00, 0x04, 0x01, 0x59, 0x26, 0x18 } },
	{ 924128, { 0x0a, 0x05, 0x01, 0x69, 0x0c, 0x1a } },
	{ 2692765, { 0x00, 0x05, 0x01, 0x80, 0x00, 0x1b } },
};

/* 1280x720, 27 MHz xclk, 396 Mbit/s per lane, 49.5 MHz pixel clock */
static const struct cci_reg_sequence gc1084_1280x720_regs[] = {
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03f2), 0x00 },
	{ CCI_REG8(0x03f3), 0x00 },
	{ CCI_REG8(0x03f4), 0x36 },
	{ CCI_REG8(0x03f5), 0xc0 },
	{ CCI_REG8(0x03f6), 0x13 },
	{ CCI_REG8(0x03f7), 0x01 },
	{ CCI_REG8(0x03f8), 0x2c },
	{ CCI_REG8(0x03f9), 0x21 },
	{ CCI_REG8(0x03fc), 0xae },
	{ CCI_REG8(0x0d05), 0x08 },
	{ CCI_REG8(0x0d06), 0x98 },
	{ CCI_REG8(0x0d08), 0x10 },
	{ CCI_REG8(0x0d0a), 0x02 },
	{ CCI_REG8(0x000c), 0x03 },
	{ CCI_REG8(0x0d0d), 0x02 },
	{ CCI_REG8(0x0d0e), 0xd4 },
	{ CCI_REG8(0x000f), 0x05 },
	{ CCI_REG8(0x0010), 0x08 },
	{ CCI_REG8(0x0017), 0x08 },
	{ CCI_REG8(0x0d73), 0x92 },
	{ CCI_REG8(0x0076), 0x00 },
	{ CCI_REG8(0x0d76), 0x00 },
	{ CCI_REG8(0x0d41), 0x02 },
	{ CCI_REG8(0x0d42), 0xee },
	{ CCI_REG8(0x0d7a), 0x0a },
	{ CCI_REG8(0x006b), 0x18 },
	{ CCI_REG8(0x0db0), 0x9d },
	{ CCI_REG8(0x0db1), 0x00 },
	{ CCI_REG8(0x0db2), 0xac },
	{ CCI_REG8(0x0db3), 0xd5 },
	{ CCI_REG8(0x0db4), 0x00 },
	{ CCI_REG8(0x0db5), 0x97 },
	{ CCI_REG8(0x0db6), 0x09 },
	{ CCI_REG8(0x00d2), 0xfc },
	{ CCI_REG8(0x0d19), 0x31 },
	{ CCI_REG8(0x0d20), 0x40 },
	{ CCI_REG8(0x0d25), 0xcb },
	{ CCI_REG8(0x0d27), 0x03 },
	{ CCI_REG8(0x0d29), 0x40 },
	{ CCI_REG8(0x0d43), 0x20 },
	{ CCI_REG8(0x0058), 0x60 },
	{ CCI_REG8(0x00d6), 0x66 },
	{ CCI_REG8(0x00d7), 0x19 },
	{ CCI_REG8(0x0093), 0x02 },
	{ CCI_REG8(0x00d9), 0x14 },
	{ CCI_REG8(0x00da), 0xc1 },
	{ CCI_REG8(0x0d2a), 0x00 },
	{ CCI_REG8(0x0d28), 0x04 },
	{ CCI_REG8(0x0dc2), 0x84 },
	{ CCI_REG8(0x0050), 0x30 },
	{ CCI_REG8(0x0080), 0x07 },
	{ CCI_REG8(0x008c), 0x05 },
	{ CCI_REG8(0x008d), 0xa8 },
	{ CCI_REG8(0x0077), 0x01 },
	{ CCI_REG8(0x0078), 0xee },
	{ CCI_REG8(0x0079), 0x02 },
	{ CCI_REG8(0x0067), 0xc0 },
	{ CCI_REG8(0x0054), 0xff },
	{ CCI_REG8(0x0055), 0x02 },
	{ CCI_REG8(0x0056), 0x00 },
	{ CCI_REG8(0x0057), 0x04 },
	{ CCI_REG8(0x005a), 0xff },
	{ CCI_REG8(0x005b), 0x07 },
	{ CCI_REG8(0x00d5), 0x03 },
	{ CCI_REG8(0x0102), 0xa9 },
	{ CCI_REG8(0x0d03), 0x02 },
	{ CCI_REG8(0x0d04), 0xd0 },
	{ CCI_REG8(0x007a), 0x60 },
	{ CCI_REG8(0x04e0), 0xff },
	{ CCI_REG8(0x0414), 0x75 },
	{ CCI_REG8(0x0415), 0x75 },
	{ CCI_REG8(0x0416), 0x75 },
	{ CCI_REG8(0x0417), 0x75 },
	{ CCI_REG8(0x0122), 0x00 },
	{ CCI_REG8(0x0121), 0x80 },
	{ CCI_REG8(0x0428), 0x10 },
	{ CCI_REG8(0x0429), 0x10 },
	{ CCI_REG8(0x042a), 0x10 },
	{ CCI_REG8(0x042b), 0x10 },
	{ CCI_REG8(0x042c), 0x14 },
	{ CCI_REG8(0x042d), 0x14 },
	{ CCI_REG8(0x042e), 0x18 },
	{ CCI_REG8(0x042f), 0x18 },
	{ CCI_REG8(0x0430), 0x05 },
	{ CCI_REG8(0x0431), 0x05 },
	{ CCI_REG8(0x0432), 0x05 },
	{ CCI_REG8(0x0433), 0x05 },
	{ CCI_REG8(0x0434), 0x05 },
	{ CCI_REG8(0x0435), 0x05 },
	{ CCI_REG8(0x0436), 0x05 },
	{ CCI_REG8(0x0437), 0x05 },
	{ CCI_REG8(0x0153), 0x00 },
	{ CCI_REG8(0x0190), 0x01 },
	{ CCI_REG8(0x0192), 0x02 },
	{ CCI_REG8(0x0194), 0x04 },
	{ CCI_REG8(0x0195), 0x02 },
	{ CCI_REG8(0x0196), 0xd0 },
	{ CCI_REG8(0x0197), 0x05 },
	{ CCI_REG8(0x0198), 0x00 },
	{ CCI_REG8(0x0201), 0x23 },
	{ CCI_REG8(0x0202), 0x53 },
	{ CCI_REG8(0x0203), 0xce },
	{ CCI_REG8(0x0208), 0x39 },
	{ CCI_REG8(0x0212), 0x06 },
	{ CCI_REG8(0x0213), 0x40 },
	{ CCI_REG8(0x0215), 0x12 },
	{ CCI_REG8(0x0229), 0x05 },
	{ CCI_REG8(0x031e), 0x3e },
};

static const s64 gc1084_link_freqs[] = { GC1084_LINK_FREQ };

static const char * const gc1084_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct gc1084 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc1084_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct gc1084 *to_gc1084(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc1084, sd);
}

static const struct gc1084_gain *gc1084_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(gc1084_gains) - 1; i > 0; i--)
		if (gc1084_gains[i].gain <= gain)
			break;

	return &gc1084_gains[i];
}

static int gc1084_set_gain(struct gc1084 *gc1084, u32 gain)
{
	const struct gc1084_gain *g = gc1084_gain_floor(gain);
	int ret = 0;

	cci_write(gc1084->regmap, gc1084_gain_regs[0], g->val[0], &ret);
	cci_write(gc1084->regmap, gc1084_gain_regs[1], g->val[1], &ret);
	cci_write(gc1084->regmap, CCI_REG8(0x031d), 0x2d, &ret);
	cci_write(gc1084->regmap, gc1084_gain_regs[2], g->val[2], &ret);
	cci_write(gc1084->regmap, CCI_REG8(0x031d), 0x28, &ret);
	cci_write(gc1084->regmap, gc1084_gain_regs[3], g->val[3], &ret);
	cci_write(gc1084->regmap, gc1084_gain_regs[4], g->val[4], &ret);
	cci_write(gc1084->regmap, gc1084_gain_regs[5], g->val[5], &ret);

	return ret;
}

static int gc1084_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = gc1084_gain_floor(ctrl->val)->gain;

	return 0;
}

static int gc1084_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc1084 *gc1084 = container_of(ctrl->handler, struct gc1084, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC1084_HEIGHT + ctrl->val - GC1084_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc1084->exposure,
					       gc1084->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, gc1084->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc1084->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc1084->regmap, GC1084_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc1084_set_gain(gc1084, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc1084->regmap, GC1084_REG_VTS,
			  GC1084_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(gc1084->regmap, GC1084_REG_FLIP,
				GC1084_FLIP_HFLIP | GC1084_FLIP_VFLIP,
				(gc1084->hflip->val ? GC1084_FLIP_HFLIP : 0) |
				(gc1084->vflip->val ? GC1084_FLIP_VFLIP : 0),
				&ret);
		/* The vertical flip moves the first column by one, keeping the Bayer order */
		cci_write(gc1084->regmap, CCI_REG8(0x0192),
			  gc1084->vflip->val ? 1 : 2, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(gc1084->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc1084_ctrl_ops = {
	.try_ctrl = gc1084_try_ctrl,
	.s_ctrl = gc1084_set_ctrl,
};

static int gc1084_init_controls(struct gc1084 *gc1084)
{
	struct v4l2_ctrl_handler *hdl = &gc1084->ctrls;
	const struct gc1084_gain *last = &gc1084_gains[ARRAY_SIZE(gc1084_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   gc1084_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC1084_PIXEL_RATE,
			  GC1084_PIXEL_RATE, 1, GC1084_PIXEL_RATE);

	gc1084->hblank = v4l2_ctrl_new_std(hdl, &gc1084_ctrl_ops,
					   V4L2_CID_HBLANK,
					   GC1084_HTS - GC1084_WIDTH,
					   GC1084_HTS - GC1084_WIDTH, 1,
					   GC1084_HTS - GC1084_WIDTH);
	if (gc1084->hblank)
		gc1084->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc1084->vblank = v4l2_ctrl_new_std(hdl, &gc1084_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC1084_VTS_MIN - GC1084_HEIGHT,
					   GC1084_VTS_MAX - GC1084_HEIGHT, 1,
					   GC1084_VTS_DEF - GC1084_HEIGHT);

	gc1084->exposure = v4l2_ctrl_new_std(hdl, &gc1084_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC1084_EXPOSURE_MIN,
					     GC1084_VTS_DEF -
					     GC1084_EXPOSURE_MARGIN, 1,
					     GC1084_VTS_DEF -
					     GC1084_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc1084_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC1084_GAIN_UNITY, last->gain, 1, GC1084_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	gc1084->hflip = v4l2_ctrl_new_std(hdl, &gc1084_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	gc1084->vflip = v4l2_ctrl_new_std(hdl, &gc1084_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &gc1084->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(gc1084->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc1084_ctrl_ops, &props);
	if (ret)
		goto err_free;

	gc1084->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int gc1084_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc1084 *gc1084 = to_gc1084(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(gc1084->supplies),
				    gc1084->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc1084->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc1084->supplies),
				       gc1084->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(gc1084->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(gc1084->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(gc1084->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(gc1084->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int gc1084_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc1084 *gc1084 = to_gc1084(sd);

	gpiod_set_value_cansleep(gc1084->reset_gpio, 1);
	gpiod_set_value_cansleep(gc1084->pwdn_gpio, 1);
	clk_disable_unprepare(gc1084->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc1084->supplies), gc1084->supplies);

	return 0;
}

static int gc1084_identify(struct gc1084 *gc1084)
{
	u64 id;
	int ret;

	ret = cci_read(gc1084->regmap, GC1084_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(gc1084->dev, ret, "failed to read chip id\n");

	if (id != GC1084_CHIP_ID)
		return dev_err_probe(gc1084->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int gc1084_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc1084 *gc1084 = to_gc1084(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc1084->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc1084->regmap, gc1084_1280x720_regs,
				  ARRAY_SIZE(gc1084_1280x720_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&gc1084->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(gc1084->regmap, GC1084_REG_STREAM, GC1084_STREAM_ON, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(gc1084->dev);

	return ret;
}

static int gc1084_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc1084 *gc1084 = to_gc1084(sd);
	int ret;

	ret = cci_write(gc1084->regmap, GC1084_REG_STREAM, GC1084_STREAM_OFF, NULL);
	pm_runtime_put_autosuspend(gc1084->dev);

	return ret;
}

static void gc1084_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC1084_WIDTH;
	fmt->height = GC1084_HEIGHT;
	fmt->code = GC1084_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc1084_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	gc1084_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = GC1084_WIDTH;
	crop->height = GC1084_HEIGHT;

	return 0;
}

static int gc1084_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	gc1084_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int gc1084_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC1084_MBUS_CODE;

	return 0;
}

static int gc1084_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC1084_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC1084_WIDTH;
	fse->max_width = GC1084_WIDTH;
	fse->min_height = GC1084_HEIGHT;
	fse->max_height = GC1084_HEIGHT;

	return 0;
}

static int gc1084_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC1084_WIDTH;
		sel->r.height = GC1084_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops gc1084_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc1084_pad_ops = {
	.enum_mbus_code = gc1084_enum_mbus_code,
	.enum_frame_size = gc1084_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc1084_set_fmt,
	.get_selection = gc1084_get_selection,
	.enable_streams = gc1084_enable_streams,
	.disable_streams = gc1084_disable_streams,
};

static const struct v4l2_subdev_ops gc1084_subdev_ops = {
	.video = &gc1084_video_ops,
	.pad = &gc1084_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc1084_internal_ops = {
	.init_state = gc1084_init_state,
};

static int gc1084_check_endpoint(struct gc1084 *gc1084)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(gc1084->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(gc1084->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(gc1084->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 1)
		ret = dev_err_probe(gc1084->dev, -EINVAL,
				    "only 1 data lane is supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != GC1084_LINK_FREQ)
		ret = dev_err_probe(gc1084->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    GC1084_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int gc1084_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc1084 *gc1084;
	unsigned int i;
	int ret;

	gc1084 = devm_kzalloc(dev, sizeof(*gc1084), GFP_KERNEL);
	if (!gc1084)
		return -ENOMEM;

	gc1084->dev = dev;

	ret = gc1084_check_endpoint(gc1084);
	if (ret)
		return ret;

	gc1084->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gc1084->regmap))
		return dev_err_probe(dev, PTR_ERR(gc1084->regmap),
				     "failed to init CCI\n");

	gc1084->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC1084_XCLK_FREQ);
	if (IS_ERR(gc1084->xclk))
		return dev_err_probe(dev, PTR_ERR(gc1084->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(gc1084_supply_names); i++)
		gc1084->supplies[i].supply = gc1084_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc1084->supplies),
				      gc1084->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	gc1084->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc1084->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc1084->reset_gpio),
				     "failed to get reset gpio\n");

	gc1084->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(gc1084->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(gc1084->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&gc1084->sd, client, &gc1084_subdev_ops);
	gc1084->sd.internal_ops = &gc1084_internal_ops;
	gc1084->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc1084->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc1084->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc1084->sd.entity, 1, &gc1084->pad);
	if (ret)
		return ret;

	ret = gc1084_init_controls(gc1084);
	if (ret)
		goto err_entity;

	gc1084->sd.state_lock = gc1084->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc1084->sd);
	if (ret)
		goto err_ctrls;

	ret = gc1084_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = gc1084_identify(gc1084);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc1084->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	gc1084_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&gc1084->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&gc1084->ctrls);
err_entity:
	media_entity_cleanup(&gc1084->sd.entity);

	return ret;
}

static void gc1084_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc1084 *gc1084 = to_gc1084(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc1084->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc1084_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc1084_pm_ops, gc1084_power_off,
				 gc1084_power_on, NULL);

static const struct of_device_id gc1084_of_match[] = {
	{ .compatible = "galaxycore,gc1084" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc1084_of_match);

static struct i2c_driver gc1084_driver = {
	.driver = {
		.name = "gc1084",
		.of_match_table = gc1084_of_match,
		.pm = pm_ptr(&gc1084_pm_ops),
	},
	.probe = gc1084_probe,
	.remove = gc1084_remove,
};
module_i2c_driver(gc1084_driver);

MODULE_DESCRIPTION("GalaxyCore GC1084 image sensor driver");
MODULE_LICENSE("GPL");
