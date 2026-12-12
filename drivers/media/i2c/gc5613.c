// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC5613 2880x1620 RAW10 MIPI CSI-2 image sensor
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

#define GC5613_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC5613_CHIP_ID			0x5603
#define GC5613_REG_STREAM		CCI_REG8(0x0100)
#define GC5613_STREAM_OFF		0x08
#define GC5613_REG_EXPOSURE		CCI_REG16(0x0202)
#define GC5613_REG_VTS			CCI_REG16(0x0340)
#define GC5613_REG_VTS_SHADOW		CCI_REG16(0x0259)
#define GC5613_REG_LATCH		CCI_REG8(0x031d)
#define GC5613_LATCH_OPEN		0x2d
#define GC5613_LATCH_CLOSE		0x28
#define GC5613_REG_GAIN_614		CCI_REG8(0x0614)
#define GC5613_REG_GAIN_615		CCI_REG8(0x0615)
#define GC5613_REG_GAIN_225		CCI_REG8(0x0225)
#define GC5613_REG_GAIN_1467		CCI_REG8(0x1467)
#define GC5613_REG_GAIN_1468		CCI_REG8(0x1468)
#define GC5613_REG_GAIN_B8		CCI_REG8(0x00b8)
#define GC5613_REG_GAIN_B9		CCI_REG8(0x00b9)
#define GC5613_REG_MIRROR_FLIP_A	CCI_REG8(0x022c)
#define GC5613_REG_MIRROR_FLIP_B	CCI_REG8(0x0063)
#define GC5613_REG_MIRROR_FLIP_C	CCI_REG8(0x0a73)
#define GC5613_FLIP_HFLIP		BIT(0)
#define GC5613_FLIP_VFLIP		BIT(1)

#define GC5613_WIDTH			2880
#define GC5613_HEIGHT			1620
#define GC5613_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define GC5613_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 848 Mbit/s carry 169.6 Mpixel/s of RAW10 */
#define GC5613_LINK_FREQ		(424 * HZ_PER_MHZ)
#define GC5613_PIXEL_RATE		169600000
/* A line takes 19.0476 us, 3231 pixel clocks; 1750 lines make 30 fps */
#define GC5613_HTS			3231
#define GC5613_VTS_DEF			1750
#define GC5613_VTS_MAX			0x3fff
#define GC5613_EXPOSURE_MIN		2
#define GC5613_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The other columns are the register values the sensor wants with each step.
 */
#define GC5613_GAIN_UNITY		1024

struct gc5613_gain {
	u32 gain;
	u8 r614;
	u8 r615;
	u8 r225;
	u8 r146x;
	u8 b8;
	u8 b9;
};

static const struct gc5613_gain gc5613_gains[] = {
	{  1024, 0x00, 0x00, 0x04, 0x15, 0x01, 0x00 },
	{  1184, 0x90, 0x02, 0x04, 0x15, 0x01, 0x0a },
	{  1312, 0x00, 0x00, 0x00, 0x15, 0x01, 0x12 },
	{  1536, 0x90, 0x02, 0x00, 0x15, 0x01, 0x20 },
	{  1792, 0x01, 0x00, 0x00, 0x15, 0x01, 0x30 },
	{  2128, 0x91, 0x02, 0x00, 0x15, 0x02, 0x05 },
	{  2448, 0x02, 0x00, 0x00, 0x15, 0x02, 0x19 },
	{  3056, 0x92, 0x02, 0x00, 0x16, 0x02, 0x3f },
	{  3584, 0x03, 0x00, 0x00, 0x16, 0x03, 0x20 },
	{  4256, 0x93, 0x02, 0x00, 0x17, 0x04, 0x0a },
	{  5152, 0x00, 0x00, 0x01, 0x18, 0x05, 0x02 },
	{  6032, 0x90, 0x02, 0x01, 0x19, 0x05, 0x39 },
	{  7104, 0x01, 0x00, 0x01, 0x19, 0x06, 0x3c },
	{  8400, 0x91, 0x02, 0x01, 0x19, 0x08, 0x0d },
	{  9744, 0x02, 0x00, 0x01, 0x1a, 0x09, 0x21 },
	{ 11504, 0x92, 0x02, 0x01, 0x1a, 0x0b, 0x0f },
	{ 13680, 0x03, 0x00, 0x01, 0x1c, 0x0d, 0x17 },
	{ 16176, 0x93, 0x02, 0x01, 0x1c, 0x0f, 0x33 },
	{ 19200, 0x04, 0x00, 0x01, 0x1d, 0x12, 0x30 },
	{ 22784, 0x94, 0x02, 0x01, 0x1d, 0x16, 0x10 },
	{ 27024, 0x05, 0x00, 0x01, 0x1e, 0x1a, 0x19 },
	{ 32048, 0x95, 0x02, 0x01, 0x1e, 0x1f, 0x13 },
	{ 38016, 0x06, 0x00, 0x01, 0x20, 0x25, 0x08 },
	{ 45104, 0x96, 0x02, 0x01, 0x20, 0x2c, 0x03 },
	{ 53488, 0xb6, 0x04, 0x01, 0x20, 0x34, 0x0f },
	{ 63440, 0x86, 0x06, 0x01, 0x20, 0x3d, 0x3d },
};

/* 2880x1620, 24 MHz xclk, 848 Mbit/s per lane, 30 fps (the sequence ends by starting the stream) */
static const struct cci_reg_sequence gc5613_2880x1620_regs_a[] = {
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x0a38), 0x02 },
	{ CCI_REG8(0x0a38), 0x03 },
	{ CCI_REG8(0x0a20), 0x07 },
	{ CCI_REG8(0x061b), 0x03 },
	{ CCI_REG8(0x061c), 0x50 },
	{ CCI_REG8(0x061d), 0x05 },
	{ CCI_REG8(0x061e), 0x7e },
	{ CCI_REG8(0x061f), 0x03 },
	{ CCI_REG8(0x0a21), 0x08 },
	{ CCI_REG8(0x0a34), 0x40 },
	{ CCI_REG8(0x0a35), 0x11 },
	{ CCI_REG8(0x0a36), 0x6a },
	{ CCI_REG8(0x0a37), 0x03 },
	{ CCI_REG8(0x0314), 0x50 },
	{ CCI_REG8(0x0315), 0x32 },
	{ CCI_REG8(0x031c), 0xce },
	{ CCI_REG8(0x0219), 0x47 },
	{ CCI_REG8(0x0342), 0x04 },
	{ CCI_REG8(0x0343), 0xb0 },
	{ CCI_REG8(0x0340), 0x06 },
	{ CCI_REG8(0x0341), 0xd6 },
	{ CCI_REG8(0x0345), 0x02 },
	{ CCI_REG8(0x0347), 0x18 },
	{ CCI_REG8(0x0348), 0x0b },
	{ CCI_REG8(0x0349), 0x98 },
	{ CCI_REG8(0x034a), 0x06 },
	{ CCI_REG8(0x034b), 0x5c },
	{ CCI_REG8(0x0094), 0x0b },
	{ CCI_REG8(0x0095), 0x40 },
	{ CCI_REG8(0x0096), 0x06 },
	{ CCI_REG8(0x0097), 0x54 },
	{ CCI_REG8(0x0099), 0x04 },
	{ CCI_REG8(0x009b), 0x28 },
	{ CCI_REG8(0x060c), 0x01 },
	{ CCI_REG8(0x060e), 0xd2 },
	{ CCI_REG8(0x060f), 0x05 },
	{ CCI_REG8(0x070c), 0x01 },
	{ CCI_REG8(0x070e), 0xd2 },
	{ CCI_REG8(0x070f), 0x05 },
	{ CCI_REG8(0x0709), 0x40 },
	{ CCI_REG8(0x0719), 0x40 },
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
	{ CCI_REG8(0x1467), 0x15 },
	{ CCI_REG8(0x1468), 0x15 },
	{ CCI_REG8(0x1469), 0x70 },
	{ CCI_REG8(0x146a), 0xe8 },
	{ CCI_REG8(0x0707), 0x07 },
	{ CCI_REG8(0x0737), 0x0f },
	{ CCI_REG8(0x0704), 0x01 },
	{ CCI_REG8(0x0706), 0x02 },
	{ CCI_REG8(0x0716), 0x02 },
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

static const struct cci_reg_sequence gc5613_2880x1620_regs_b[] = {
	{ CCI_REG8(0x05be), 0x01 },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x0080), 0x02 },
	{ CCI_REG8(0x0a67), 0x00 },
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
	{ CCI_REG8(0x0100), 0x09 },
};

/*
 * The flip registers want a second sequence to follow them, to settle the
 * dummy pixel calibration (the vendor driver's order).
 */
static const struct cci_reg_sequence gc5613_flip_regs[] = {
	{ CCI_REG8(0x031f), 0x01 },
	{ CCI_REG8(0x031f), 0x00 },
	{ CCI_REG8(0x0317), 0x1c },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a50), 0x80 },
	{ CCI_REG8(0x0a53), 0x00 },
	{ CCI_REG8(0x0a51), 0x80 },
	{ CCI_REG8(0x0a54), 0xa0 },
	{ CCI_REG8(0x0a63), 0x20 },
	{ CCI_REG8(0x0a65), 0x20 },
	{ CCI_REG8(0x0a68), 0x21 },
	{ CCI_REG8(0x05be), 0x00 },
	{ CCI_REG8(0x05a9), 0x01 },
	{ CCI_REG8(0x0024), 0x00 },
	{ CCI_REG8(0x0025), 0x00 },
};

static const s64 gc5613_link_freqs[] = { GC5613_LINK_FREQ };

static const char * const gc5613_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct gc5613 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc5613_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct gc5613 *to_gc5613(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc5613, sd);
}

static const struct gc5613_gain *gc5613_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(gc5613_gains) - 1; i > 0; i--)
		if (gc5613_gains[i].gain <= gain)
			break;

	return &gc5613_gains[i];
}

static int gc5613_set_gain(struct gc5613 *gc5613, u32 gain)
{
	const struct gc5613_gain *g = gc5613_gain_floor(gain);
	int ret = 0;

	cci_write(gc5613->regmap, GC5613_REG_LATCH, GC5613_LATCH_OPEN, &ret);
	cci_write(gc5613->regmap, GC5613_REG_GAIN_614, g->r614, &ret);
	cci_write(gc5613->regmap, GC5613_REG_GAIN_615, g->r615, &ret);
	cci_write(gc5613->regmap, GC5613_REG_GAIN_225, g->r225, &ret);
	cci_write(gc5613->regmap, GC5613_REG_LATCH, GC5613_LATCH_CLOSE, &ret);
	cci_write(gc5613->regmap, GC5613_REG_GAIN_1467, g->r146x, &ret);
	cci_write(gc5613->regmap, GC5613_REG_GAIN_1468, g->r146x, &ret);
	cci_write(gc5613->regmap, GC5613_REG_GAIN_B8, g->b8, &ret);
	cci_write(gc5613->regmap, GC5613_REG_GAIN_B9, g->b9, &ret);

	return ret;
}

/* The vendor driver's order for a change of mirror or flip */
static int gc5613_set_flip(struct gc5613 *gc5613)
{
	u8 val = (gc5613->hflip->val ? GC5613_FLIP_HFLIP : 0) |
		 (gc5613->vflip->val ? GC5613_FLIP_VFLIP : 0);
	u64 win[4];
	int ret = 0;

	cci_read(gc5613->regmap, CCI_REG8(0x0348), &win[0], &ret);
	cci_read(gc5613->regmap, CCI_REG8(0x0349), &win[1], &ret);
	cci_read(gc5613->regmap, CCI_REG8(0x034a), &win[2], &ret);
	cci_read(gc5613->regmap, CCI_REG8(0x034b), &win[3], &ret);
	if (ret)
		return ret;

	cci_write(gc5613->regmap, GC5613_REG_MIRROR_FLIP_A, val, &ret);
	cci_write(gc5613->regmap, GC5613_REG_MIRROR_FLIP_B, val, &ret);
	cci_write(gc5613->regmap, GC5613_REG_MIRROR_FLIP_C, 0x60 | val, &ret);
	cci_multi_reg_write(gc5613->regmap, gc5613_flip_regs,
			    ARRAY_SIZE(gc5613_flip_regs), &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0028), win[0], &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0029), win[1], &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x002a), win[2], &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x002b), win[3], &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a82), 0x00, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a83), 0xe0, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a72), 0x02, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a73), 0x00, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a80), 0x01, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a70), 0x03, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a75), 0x41, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a5a), 0x80, &ret);
	if (ret)
		return ret;

	fsleep(20000);
	cci_write(gc5613->regmap, CCI_REG8(0x05be), 0x01, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a70), 0x00, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0080), 0x02, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0021), 0x40, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0a67), 0x00, &ret);
	cci_write(gc5613->regmap, CCI_REG8(0x0100), 0x09, &ret);

	return ret;
}

static int gc5613_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = gc5613_gain_floor(ctrl->val)->gain;

	return 0;
}

static int gc5613_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc5613 *gc5613 = container_of(ctrl->handler, struct gc5613, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC5613_HEIGHT + ctrl->val - GC5613_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc5613->exposure,
					       gc5613->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, gc5613->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc5613->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc5613->regmap, GC5613_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc5613_set_gain(gc5613, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc5613->regmap, GC5613_REG_VTS,
			  GC5613_HEIGHT + ctrl->val, &ret);
		cci_write(gc5613->regmap, GC5613_REG_VTS_SHADOW,
			  GC5613_HEIGHT + ctrl->val - 32, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = gc5613_set_flip(gc5613);
		break;
	default:
		break;
	}

	pm_runtime_put(gc5613->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc5613_ctrl_ops = {
	.try_ctrl = gc5613_try_ctrl,
	.s_ctrl = gc5613_set_ctrl,
};

static int gc5613_init_controls(struct gc5613 *gc5613)
{
	struct v4l2_ctrl_handler *hdl = &gc5613->ctrls;
	const struct gc5613_gain *last = &gc5613_gains[ARRAY_SIZE(gc5613_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   gc5613_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC5613_PIXEL_RATE,
			  GC5613_PIXEL_RATE, 1, GC5613_PIXEL_RATE);

	gc5613->hblank = v4l2_ctrl_new_std(hdl, &gc5613_ctrl_ops,
					   V4L2_CID_HBLANK,
					   GC5613_HTS - GC5613_WIDTH,
					   GC5613_HTS - GC5613_WIDTH, 1,
					   GC5613_HTS - GC5613_WIDTH);
	if (gc5613->hblank)
		gc5613->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc5613->vblank = v4l2_ctrl_new_std(hdl, &gc5613_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC5613_VTS_DEF - GC5613_HEIGHT,
					   GC5613_VTS_MAX - GC5613_HEIGHT, 1,
					   GC5613_VTS_DEF - GC5613_HEIGHT);

	gc5613->exposure = v4l2_ctrl_new_std(hdl, &gc5613_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC5613_EXPOSURE_MIN,
					     GC5613_VTS_DEF -
					     GC5613_EXPOSURE_MARGIN, 1,
					     GC5613_VTS_DEF -
					     GC5613_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc5613_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC5613_GAIN_UNITY, last->gain, 1, GC5613_GAIN_UNITY);

	gc5613->hflip = v4l2_ctrl_new_std(hdl, &gc5613_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	gc5613->vflip = v4l2_ctrl_new_std(hdl, &gc5613_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &gc5613->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(gc5613->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc5613_ctrl_ops, &props);
	if (ret)
		goto err_free;

	gc5613->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int gc5613_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc5613 *gc5613 = to_gc5613(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(gc5613->supplies),
				    gc5613->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc5613->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc5613->supplies),
				       gc5613->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(gc5613->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(gc5613->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(gc5613->reset_gpio, 1);
	fsleep(20000);
	gpiod_set_value_cansleep(gc5613->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int gc5613_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc5613 *gc5613 = to_gc5613(sd);

	gpiod_set_value_cansleep(gc5613->reset_gpio, 1);
	gpiod_set_value_cansleep(gc5613->pwdn_gpio, 1);
	clk_disable_unprepare(gc5613->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc5613->supplies), gc5613->supplies);

	return 0;
}

static int gc5613_identify(struct gc5613 *gc5613)
{
	u64 id;
	int ret;

	ret = cci_read(gc5613->regmap, GC5613_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(gc5613->dev, ret, "failed to read chip id\n");

	if (id != GC5613_CHIP_ID)
		return dev_err_probe(gc5613->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

/*
 * The register sequence starts the MIPI output; the vendor driver has no
 * stream-off sequence either, so the sensor keeps streaming until it is
 * powered down.
 */
static int gc5613_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc5613 *gc5613 = to_gc5613(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc5613->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc5613->regmap, gc5613_2880x1620_regs_a,
				  ARRAY_SIZE(gc5613_2880x1620_regs_a), NULL);
	if (ret)
		goto err_put;
	/* The sequence waits here for the sensor's internal calibration */
	fsleep(32000);
	ret = cci_multi_reg_write(gc5613->regmap, gc5613_2880x1620_regs_b,
				  ARRAY_SIZE(gc5613_2880x1620_regs_b), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&gc5613->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(gc5613->dev);

	return ret;
}

static int gc5613_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc5613 *gc5613 = to_gc5613(sd);
	int ret;

	ret = cci_write(gc5613->regmap, GC5613_REG_STREAM, GC5613_STREAM_OFF, NULL);
	pm_runtime_put_autosuspend(gc5613->dev);

	return ret;
}

static void gc5613_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC5613_WIDTH;
	fmt->height = GC5613_HEIGHT;
	fmt->code = GC5613_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc5613_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	gc5613_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = GC5613_WIDTH;
	crop->height = GC5613_HEIGHT;

	return 0;
}

static int gc5613_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	gc5613_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int gc5613_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC5613_MBUS_CODE;

	return 0;
}

static int gc5613_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC5613_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC5613_WIDTH;
	fse->max_width = GC5613_WIDTH;
	fse->min_height = GC5613_HEIGHT;
	fse->max_height = GC5613_HEIGHT;

	return 0;
}

static int gc5613_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC5613_WIDTH;
		sel->r.height = GC5613_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops gc5613_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc5613_pad_ops = {
	.enum_mbus_code = gc5613_enum_mbus_code,
	.enum_frame_size = gc5613_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc5613_set_fmt,
	.get_selection = gc5613_get_selection,
	.enable_streams = gc5613_enable_streams,
	.disable_streams = gc5613_disable_streams,
};

static const struct v4l2_subdev_ops gc5613_subdev_ops = {
	.video = &gc5613_video_ops,
	.pad = &gc5613_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc5613_internal_ops = {
	.init_state = gc5613_init_state,
};

static int gc5613_check_endpoint(struct gc5613 *gc5613)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(gc5613->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(gc5613->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(gc5613->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(gc5613->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != GC5613_LINK_FREQ)
		ret = dev_err_probe(gc5613->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    GC5613_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int gc5613_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc5613 *gc5613;
	unsigned int i;
	int ret;

	gc5613 = devm_kzalloc(dev, sizeof(*gc5613), GFP_KERNEL);
	if (!gc5613)
		return -ENOMEM;

	gc5613->dev = dev;

	ret = gc5613_check_endpoint(gc5613);
	if (ret)
		return ret;

	gc5613->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gc5613->regmap))
		return dev_err_probe(dev, PTR_ERR(gc5613->regmap),
				     "failed to init CCI\n");

	gc5613->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC5613_XCLK_FREQ);
	if (IS_ERR(gc5613->xclk))
		return dev_err_probe(dev, PTR_ERR(gc5613->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(gc5613_supply_names); i++)
		gc5613->supplies[i].supply = gc5613_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc5613->supplies),
				      gc5613->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	gc5613->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc5613->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5613->reset_gpio),
				     "failed to get reset gpio\n");

	gc5613->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(gc5613->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5613->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&gc5613->sd, client, &gc5613_subdev_ops);
	gc5613->sd.internal_ops = &gc5613_internal_ops;
	gc5613->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc5613->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc5613->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc5613->sd.entity, 1, &gc5613->pad);
	if (ret)
		return ret;

	ret = gc5613_init_controls(gc5613);
	if (ret)
		goto err_entity;

	gc5613->sd.state_lock = gc5613->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc5613->sd);
	if (ret)
		goto err_ctrls;

	ret = gc5613_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = gc5613_identify(gc5613);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc5613->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	gc5613_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&gc5613->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&gc5613->ctrls);
err_entity:
	media_entity_cleanup(&gc5613->sd.entity);

	return ret;
}

static void gc5613_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc5613 *gc5613 = to_gc5613(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc5613->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc5613_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc5613_pm_ops, gc5613_power_off,
				 gc5613_power_on, NULL);

static const struct of_device_id gc5613_of_match[] = {
	{ .compatible = "galaxycore,gc5613" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc5613_of_match);

static struct i2c_driver gc5613_driver = {
	.driver = {
		.name = "gc5613",
		.of_match_table = gc5613_of_match,
		.pm = pm_ptr(&gc5613_pm_ops),
	},
	.probe = gc5613_probe,
	.remove = gc5613_remove,
};
module_i2c_driver(gc5613_driver);

MODULE_DESCRIPTION("GalaxyCore GC5613 image sensor driver");
MODULE_LICENSE("GPL");
