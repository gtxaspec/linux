// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC4023 2560x1440 RAW10 MIPI CSI-2 image sensor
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

#define GC4023_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC4023_CHIP_ID			0x4023
#define GC4023_REG_STREAM		CCI_REG8(0x0100)
#define GC4023_STREAM_OFF		0x08
#define GC4023_REG_EXPOSURE		CCI_REG16(0x0202)
#define GC4023_REG_FLIP			CCI_REG8(0x022c)
#define GC4023_FLIP_HFLIP		BIT(0)
#define GC4023_FLIP_VFLIP		BIT(1)
#define GC4023_REG_VTS			CCI_REG16(0x0340)
#define GC4023_REG_GAIN_614		CCI_REG8(0x0614)
#define GC4023_REG_GAIN_615		CCI_REG8(0x0615)
#define GC4023_REG_GAIN_218		CCI_REG8(0x0218)
#define GC4023_REG_GAIN_1467		CCI_REG8(0x1467)
#define GC4023_REG_GAIN_1468		CCI_REG8(0x1468)
#define GC4023_REG_GAIN_B8		CCI_REG8(0x00b8)
#define GC4023_REG_GAIN_B9		CCI_REG8(0x00b9)

#define GC4023_WIDTH			2560
#define GC4023_HEIGHT			1440
#define GC4023_MBUS_CODE		MEDIA_BUS_FMT_SRGGB10_1X10
#define GC4023_XCLK_FREQ		(27 * HZ_PER_MHZ)
#define GC4023_LINK_FREQ		(351 * HZ_PER_MHZ)
/*
 * A line takes 26.67 us: 2400 clocks of 90 MHz, which is how the sensor
 * counts them (register 0x0342 holds half). The sensor emits two pixels per
 * clock, so in V4L2's pixel units the line is 4800 pixels at 180 MHz. The
 * vendor driver's smallest frame is 1500 lines: 40 ms, 25 fps.
 */
#define GC4023_PIXEL_RATE		(180 * HZ_PER_MHZ)
#define GC4023_HTS			4800
#define GC4023_VTS_DEF			1500
#define GC4023_VTS_MAX			0x3fff
#define GC4023_EXPOSURE_MIN		2
#define GC4023_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The steps are the vendor driver's, converted from its log2 gains; the
 * other columns are the register values the sensor wants with each step.
 */
#define GC4023_GAIN_UNITY		1024

struct gc4023_gain {
	u32 gain;
	u8 r614;
	u8 r615;
	u8 r218;
	u8 r1467;
	u8 r1468;
	u8 rb8;
	u8 rb9;
};

static const struct gc4023_gain gc4023_gains[] = {
	{  1024, 0x00, 0x00, 0x00, 0x18, 0x18, 0x01, 0x00 },
	{  1215, 0x80, 0x02, 0x00, 0x19, 0x19, 0x01, 0x0b },
	{  1440, 0x01, 0x00, 0x00, 0x19, 0x19, 0x01, 0x19 },
	{  1696, 0x81, 0x02, 0x00, 0x1a, 0x1a, 0x01, 0x2a },
	{  2048, 0x02, 0x00, 0x00, 0x1b, 0x1b, 0x02, 0x00 },
	{  2432, 0x82, 0x02, 0x00, 0x1c, 0x1c, 0x02, 0x17 },
	{  2863, 0x03, 0x00, 0x00, 0x1d, 0x1d, 0x02, 0x33 },
	{  3391, 0x83, 0x02, 0x00, 0x1e, 0x1e, 0x03, 0x14 },
	{  4096, 0x04, 0x00, 0x00, 0x20, 0x20, 0x04, 0x00 },
	{  4848, 0x80, 0x02, 0x20, 0x22, 0x22, 0x04, 0x2f },
	{  5727, 0x01, 0x00, 0x20, 0x23, 0x23, 0x05, 0x26 },
	{  6799, 0x81, 0x02, 0x20, 0x25, 0x25, 0x06, 0x28 },
	{  8192, 0x02, 0x00, 0x20, 0x25, 0x25, 0x08, 0x00 },
	{  9712, 0x82, 0x02, 0x20, 0x26, 0x26, 0x09, 0x1e },
	{ 11472, 0x03, 0x00, 0x20, 0x26, 0x26, 0x0b, 0x0c },
	{ 13583, 0x83, 0x02, 0x20, 0x26, 0x26, 0x0d, 0x11 },
	{ 16384, 0x04, 0x00, 0x20, 0x27, 0x27, 0x10, 0x00 },
	{ 19408, 0x84, 0x02, 0x20, 0x27, 0x27, 0x12, 0x3d },
	{ 22944, 0x05, 0x00, 0x20, 0x28, 0x28, 0x16, 0x19 },
	{ 27183, 0x85, 0x02, 0x20, 0x28, 0x28, 0x1a, 0x22 },
	{ 32768, 0xb5, 0x04, 0x20, 0x29, 0x29, 0x20, 0x00 },
	{ 38831, 0x85, 0x05, 0x20, 0x2a, 0x2a, 0x25, 0x3a },
	{ 45871, 0x05, 0x08, 0x20, 0x2b, 0x2b, 0x2c, 0x33 },
	{ 54367, 0x45, 0x09, 0x20, 0x2d, 0x2d, 0x35, 0x05 },
	{ 65536, 0x55, 0x0a, 0x20, 0x2e, 0x2e, 0x40, 0x00 },
};

/*
 * 2560x1440, 27 MHz xclk, 702 Mbit/s per lane. The vendor table is split
 * where it waits 20 ms for the sensor to load its OTP settings.
 */
static const struct cci_reg_sequence gc4023_2560x1440_regs_1[] = {
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x0a38), 0x00 },
	{ CCI_REG8(0x0a38), 0x01 },
	{ CCI_REG8(0x0a20), 0x17 },
	{ CCI_REG8(0x061c), 0x50 },
	{ CCI_REG8(0x061d), 0x21 },
	{ CCI_REG8(0x061e), 0x50 },
	{ CCI_REG8(0x061f), 0x06 },
	{ CCI_REG8(0x0a21), 0x10 },
	{ CCI_REG8(0x0a34), 0x40 },
	{ CCI_REG8(0x0a35), 0x01 },
	{ CCI_REG8(0x0a36), 0x42 },
	{ CCI_REG8(0x0a37), 0x06 },
	{ CCI_REG8(0x0314), 0x50 },
	{ CCI_REG8(0x0315), 0x00 },
	{ CCI_REG8(0x031c), 0xce },
	{ CCI_REG8(0x0219), 0x47 },
	{ CCI_REG8(0x0342), 0x04 },
	{ CCI_REG8(0x0343), 0xb0 },
	{ CCI_REG8(0x0259), 0x05 },
	{ CCI_REG8(0x025a), 0xa0 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0x53 },
	{ CCI_REG8(0x0347), 0x02 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x08 },
	{ CCI_REG8(0x034a), 0x05 },
	{ CCI_REG8(0x034b), 0xa8 },
	{ CCI_REG8(0x0094), 0x0a },
	{ CCI_REG8(0x0095), 0x00 },
	{ CCI_REG8(0x0096), 0x05 },
	{ CCI_REG8(0x0097), 0xa0 },
	{ CCI_REG8(0x0099), 0x04 },
	{ CCI_REG8(0x009b), 0x04 },
	{ CCI_REG8(0x0709), 0x40 },
	{ CCI_REG8(0x0719), 0x40 },
	{ CCI_REG8(0x060c), 0x01 },
	{ CCI_REG8(0x060e), 0x08 },
	{ CCI_REG8(0x060f), 0x05 },
	{ CCI_REG8(0x070c), 0x01 },
	{ CCI_REG8(0x070e), 0x08 },
	{ CCI_REG8(0x070f), 0x05 },
	{ CCI_REG8(0x0909), 0x03 },
	{ CCI_REG8(0x0902), 0x04 },
	{ CCI_REG8(0x0904), 0x0b },
	{ CCI_REG8(0x0907), 0x54 },
	{ CCI_REG8(0x0908), 0x06 },
	{ CCI_REG8(0x0903), 0x9d },
	{ CCI_REG8(0x072a), 0x18 },
	{ CCI_REG8(0x0724), 0x0a },
	{ CCI_REG8(0x0727), 0x0a },
	{ CCI_REG8(0x072a), 0x1c },
	{ CCI_REG8(0x072b), 0x0a },
	{ CCI_REG8(0x1466), 0x10 },
	{ CCI_REG8(0x1468), 0x18 },
	{ CCI_REG8(0x1467), 0x18 },
	{ CCI_REG8(0x1469), 0x80 },
	{ CCI_REG8(0x146a), 0xe8 },
	{ CCI_REG8(0x0707), 0x07 },
	{ CCI_REG8(0x0737), 0x0f },
	{ CCI_REG8(0x0704), 0x01 },
	{ CCI_REG8(0x0706), 0x02 },
	{ CCI_REG8(0x0716), 0x02 },
	{ CCI_REG8(0x0708), 0xc8 },
	{ CCI_REG8(0x0718), 0xc8 },
	{ CCI_REG8(0x061a), 0x00 },
	{ CCI_REG8(0x1430), 0x80 },
	{ CCI_REG8(0x1407), 0x10 },
	{ CCI_REG8(0x1408), 0x16 },
	{ CCI_REG8(0x1409), 0x03 },
	{ CCI_REG8(0x146d), 0x0e },
	{ CCI_REG8(0x146e), 0x42 },
	{ CCI_REG8(0x146f), 0x43 },
	{ CCI_REG8(0x1470), 0x3c },
	{ CCI_REG8(0x1471), 0x3d },
	{ CCI_REG8(0x1472), 0x3a },
	{ CCI_REG8(0x1473), 0x3a },
	{ CCI_REG8(0x1474), 0x40 },
	{ CCI_REG8(0x1475), 0x46 },
	{ CCI_REG8(0x1420), 0x14 },
	{ CCI_REG8(0x1464), 0x15 },
	{ CCI_REG8(0x146c), 0x40 },
	{ CCI_REG8(0x146d), 0x40 },
	{ CCI_REG8(0x1423), 0x08 },
	{ CCI_REG8(0x1428), 0x10 },
	{ CCI_REG8(0x1462), 0x18 },
	{ CCI_REG8(0x02ce), 0x04 },
	{ CCI_REG8(0x143a), 0x0f },
	{ CCI_REG8(0x142b), 0x88 },
	{ CCI_REG8(0x0245), 0xc9 },
	{ CCI_REG8(0x023a), 0x08 },
	{ CCI_REG8(0x02cd), 0x92 },
	{ CCI_REG8(0x0612), 0x02 },
	{ CCI_REG8(0x0613), 0xc7 },
	{ CCI_REG8(0x0243), 0x03 },
	{ CCI_REG8(0x021b), 0x09 },
	{ CCI_REG8(0x0089), 0x03 },
	{ CCI_REG8(0x0040), 0xa3 },
	{ CCI_REG8(0x0075), 0x64 },
	{ CCI_REG8(0x0004), 0x0f },
	{ CCI_REG8(0x0002), 0xab },
	{ CCI_REG8(0x0053), 0x0a },
	{ CCI_REG8(0x0205), 0x0c },
	{ CCI_REG8(0x0202), 0x06 },
	{ CCI_REG8(0x0203), 0x27 },
	{ CCI_REG8(0x0614), 0x00 },
	{ CCI_REG8(0x0615), 0x00 },
	{ CCI_REG8(0x0181), 0x0c },
	{ CCI_REG8(0x0182), 0x05 },
	{ CCI_REG8(0x0185), 0x01 },
	{ CCI_REG8(0x0180), 0x46 },
	{ CCI_REG8(0x0100), 0x08 },
	{ CCI_REG8(0x0106), 0x38 },
	{ CCI_REG8(0x010d), 0x80 },
	{ CCI_REG8(0x010e), 0x0c },
	{ CCI_REG8(0x0113), 0x02 },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0115), 0x10 },
	{ CCI_REG8(0x0052), 0x02 },
	{ CCI_REG8(0x0076), 0x01 },
	{ CCI_REG8(0x021a), 0x10 },
	{ CCI_REG8(0x0434), 0x75 },
	{ CCI_REG8(0x0435), 0x75 },
	{ CCI_REG8(0x0436), 0x75 },
	{ CCI_REG8(0x0437), 0x75 },
	{ CCI_REG8(0x0430), 0x0a },
	{ CCI_REG8(0x0431), 0x0a },
	{ CCI_REG8(0x0432), 0x0a },
	{ CCI_REG8(0x0433), 0x0a },
	{ CCI_REG8(0x0458), 0x00 },
	{ CCI_REG8(0x0459), 0x00 },
	{ CCI_REG8(0x045a), 0x00 },
	{ CCI_REG8(0x045b), 0x00 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a54), 0x0e },
	{ CCI_REG8(0x0a65), 0x10 },
	{ CCI_REG8(0x0a98), 0x10 },
	{ CCI_REG8(0x05be), 0x00 },
	{ CCI_REG8(0x05a9), 0x01 },
	{ CCI_REG8(0x0029), 0x08 },
	{ CCI_REG8(0x002b), 0xa8 },
	{ CCI_REG8(0x0a83), 0xe0 },
	{ CCI_REG8(0x0a72), 0x02 },
	{ CCI_REG8(0x0a73), 0x60 },
	{ CCI_REG8(0x0a75), 0x41 },
	{ CCI_REG8(0x0a70), 0x03 },
	{ CCI_REG8(0x0a5a), 0x80 },
};

static const struct cci_reg_sequence gc4023_2560x1440_regs_2[] = {
	{ CCI_REG8(0x05be), 0x01 },
	{ CCI_REG8(0x0a70), 0x00 },
	{ CCI_REG8(0x0080), 0x02 },
	{ CCI_REG8(0x0a67), 0x00 },
	{ CCI_REG8(0x0100), 0x09 },
};

static const s64 gc4023_link_freqs[] = { GC4023_LINK_FREQ };

static const char * const gc4023_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct gc4023 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc4023_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct gc4023 *to_gc4023(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc4023, sd);
}

static const struct gc4023_gain *gc4023_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(gc4023_gains) - 1; i > 0; i--)
		if (gc4023_gains[i].gain <= gain)
			break;

	return &gc4023_gains[i];
}

static int gc4023_set_gain(struct gc4023 *gc4023, u32 gain)
{
	const struct gc4023_gain *g = gc4023_gain_floor(gain);
	int ret = 0;

	cci_write(gc4023->regmap, GC4023_REG_GAIN_614, g->r614, &ret);
	cci_write(gc4023->regmap, GC4023_REG_GAIN_615, g->r615, &ret);
	cci_write(gc4023->regmap, GC4023_REG_GAIN_218, g->r218, &ret);
	cci_write(gc4023->regmap, GC4023_REG_GAIN_1467, g->r1467, &ret);
	cci_write(gc4023->regmap, GC4023_REG_GAIN_1468, g->r1468, &ret);
	cci_write(gc4023->regmap, GC4023_REG_GAIN_B8, g->rb8, &ret);
	cci_write(gc4023->regmap, GC4023_REG_GAIN_B9, g->rb9, &ret);

	return ret;
}

/*
 * The flip bits change what the OTP settings mean for the pixel array, so
 * the vendor driver has the sensor load them again after a change.
 */
static int gc4023_set_flip(struct gc4023 *gc4023)
{
	u64 val;
	int ret = 0;

	cci_read(gc4023->regmap, GC4023_REG_FLIP, &val, &ret);
	if (ret)
		return ret;

	val &= ~(GC4023_FLIP_HFLIP | GC4023_FLIP_VFLIP);
	cci_write(gc4023->regmap, GC4023_REG_FLIP,
		  val | (gc4023->hflip->val ? GC4023_FLIP_HFLIP : 0) |
		  (gc4023->vflip->val ? GC4023_FLIP_VFLIP : 0), &ret);

	cci_write(gc4023->regmap, CCI_REG8(0x0a67), 0x80, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a54), 0x0e, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a65), 0x10, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a98), 0x10, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x05be), 0x00, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x05a9), 0x01, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0029), 0x08, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x002b), 0xa8, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a83), 0xe0, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a72), 0x02, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a73), 0x60 | val, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a75), 0x41, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a70), 0x03, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a5a), 0x80, &ret);
	fsleep(20000);
	cci_write(gc4023->regmap, CCI_REG8(0x05be), 0x01, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a70), 0x00, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0080), 0x02, &ret);
	cci_write(gc4023->regmap, CCI_REG8(0x0a67), 0x00, &ret);

	return ret;
}

static int gc4023_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = gc4023_gain_floor(ctrl->val)->gain;

	return 0;
}

static int gc4023_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc4023 *gc4023 = container_of(ctrl->handler, struct gc4023, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC4023_HEIGHT + ctrl->val - GC4023_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc4023->exposure,
					       gc4023->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, gc4023->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc4023->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc4023->regmap, GC4023_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc4023_set_gain(gc4023, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc4023->regmap, GC4023_REG_VTS,
			  GC4023_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = gc4023_set_flip(gc4023);
		break;
	default:
		break;
	}

	pm_runtime_put(gc4023->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc4023_ctrl_ops = {
	.try_ctrl = gc4023_try_ctrl,
	.s_ctrl = gc4023_set_ctrl,
};

static int gc4023_init_controls(struct gc4023 *gc4023)
{
	struct v4l2_ctrl_handler *hdl = &gc4023->ctrls;
	const struct gc4023_gain *last = &gc4023_gains[ARRAY_SIZE(gc4023_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   gc4023_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC4023_PIXEL_RATE,
			  GC4023_PIXEL_RATE, 1, GC4023_PIXEL_RATE);

	gc4023->hblank = v4l2_ctrl_new_std(hdl, &gc4023_ctrl_ops,
					   V4L2_CID_HBLANK,
					   GC4023_HTS - GC4023_WIDTH,
					   GC4023_HTS - GC4023_WIDTH, 1,
					   GC4023_HTS - GC4023_WIDTH);
	if (gc4023->hblank)
		gc4023->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc4023->vblank = v4l2_ctrl_new_std(hdl, &gc4023_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC4023_VTS_DEF - GC4023_HEIGHT,
					   GC4023_VTS_MAX - GC4023_HEIGHT, 1,
					   GC4023_VTS_DEF - GC4023_HEIGHT);

	gc4023->exposure = v4l2_ctrl_new_std(hdl, &gc4023_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC4023_EXPOSURE_MIN,
					     GC4023_VTS_DEF -
					     GC4023_EXPOSURE_MARGIN, 1,
					     GC4023_VTS_DEF -
					     GC4023_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc4023_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC4023_GAIN_UNITY, last->gain, 1, GC4023_GAIN_UNITY);

	gc4023->hflip = v4l2_ctrl_new_std(hdl, &gc4023_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	gc4023->vflip = v4l2_ctrl_new_std(hdl, &gc4023_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &gc4023->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(gc4023->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc4023_ctrl_ops, &props);
	if (ret)
		goto err_free;

	gc4023->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int gc4023_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc4023 *gc4023 = to_gc4023(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(gc4023->supplies),
				    gc4023->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc4023->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc4023->supplies),
				       gc4023->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(gc4023->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(gc4023->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(gc4023->reset_gpio, 1);
	fsleep(20000);
	gpiod_set_value_cansleep(gc4023->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int gc4023_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc4023 *gc4023 = to_gc4023(sd);

	gpiod_set_value_cansleep(gc4023->reset_gpio, 1);
	gpiod_set_value_cansleep(gc4023->pwdn_gpio, 1);
	clk_disable_unprepare(gc4023->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc4023->supplies), gc4023->supplies);

	return 0;
}

static int gc4023_identify(struct gc4023 *gc4023)
{
	u64 id;
	int ret;

	ret = cci_read(gc4023->regmap, GC4023_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(gc4023->dev, ret, "failed to read chip id\n");

	if (id != GC4023_CHIP_ID)
		return dev_err_probe(gc4023->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

/*
 * The register sequence starts the MIPI output; the vendor driver has no
 * stream-off sequence either, so the sensor keeps streaming until it is
 * powered down.
 */
static int gc4023_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc4023 *gc4023 = to_gc4023(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc4023->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc4023->regmap, gc4023_2560x1440_regs_1,
				  ARRAY_SIZE(gc4023_2560x1440_regs_1), NULL);
	if (ret)
		goto err_put;

	fsleep(20000);

	ret = cci_multi_reg_write(gc4023->regmap, gc4023_2560x1440_regs_2,
				  ARRAY_SIZE(gc4023_2560x1440_regs_2), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&gc4023->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(gc4023->dev);

	return ret;
}

static int gc4023_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc4023 *gc4023 = to_gc4023(sd);
	int ret;

	ret = cci_write(gc4023->regmap, GC4023_REG_STREAM, GC4023_STREAM_OFF, NULL);
	pm_runtime_put_autosuspend(gc4023->dev);

	return ret;
}

static void gc4023_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC4023_WIDTH;
	fmt->height = GC4023_HEIGHT;
	fmt->code = GC4023_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc4023_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	gc4023_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = GC4023_WIDTH;
	crop->height = GC4023_HEIGHT;

	return 0;
}

static int gc4023_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	gc4023_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int gc4023_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC4023_MBUS_CODE;

	return 0;
}

static int gc4023_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC4023_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC4023_WIDTH;
	fse->max_width = GC4023_WIDTH;
	fse->min_height = GC4023_HEIGHT;
	fse->max_height = GC4023_HEIGHT;

	return 0;
}

static int gc4023_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC4023_WIDTH;
		sel->r.height = GC4023_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops gc4023_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc4023_pad_ops = {
	.enum_mbus_code = gc4023_enum_mbus_code,
	.enum_frame_size = gc4023_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc4023_set_fmt,
	.get_selection = gc4023_get_selection,
	.enable_streams = gc4023_enable_streams,
	.disable_streams = gc4023_disable_streams,
};

static const struct v4l2_subdev_ops gc4023_subdev_ops = {
	.video = &gc4023_video_ops,
	.pad = &gc4023_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc4023_internal_ops = {
	.init_state = gc4023_init_state,
};

static int gc4023_check_endpoint(struct gc4023 *gc4023)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(gc4023->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(gc4023->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(gc4023->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(gc4023->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != GC4023_LINK_FREQ)
		ret = dev_err_probe(gc4023->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    GC4023_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int gc4023_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc4023 *gc4023;
	unsigned int i;
	int ret;

	gc4023 = devm_kzalloc(dev, sizeof(*gc4023), GFP_KERNEL);
	if (!gc4023)
		return -ENOMEM;

	gc4023->dev = dev;

	ret = gc4023_check_endpoint(gc4023);
	if (ret)
		return ret;

	gc4023->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gc4023->regmap))
		return dev_err_probe(dev, PTR_ERR(gc4023->regmap),
				     "failed to init CCI\n");

	gc4023->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC4023_XCLK_FREQ);
	if (IS_ERR(gc4023->xclk))
		return dev_err_probe(dev, PTR_ERR(gc4023->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(gc4023_supply_names); i++)
		gc4023->supplies[i].supply = gc4023_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc4023->supplies),
				      gc4023->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	gc4023->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc4023->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc4023->reset_gpio),
				     "failed to get reset gpio\n");

	gc4023->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(gc4023->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(gc4023->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&gc4023->sd, client, &gc4023_subdev_ops);
	gc4023->sd.internal_ops = &gc4023_internal_ops;
	gc4023->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc4023->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc4023->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc4023->sd.entity, 1, &gc4023->pad);
	if (ret)
		return ret;

	ret = gc4023_init_controls(gc4023);
	if (ret)
		goto err_entity;

	gc4023->sd.state_lock = gc4023->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc4023->sd);
	if (ret)
		goto err_ctrls;

	ret = gc4023_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = gc4023_identify(gc4023);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc4023->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	gc4023_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&gc4023->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&gc4023->ctrls);
err_entity:
	media_entity_cleanup(&gc4023->sd.entity);

	return ret;
}

static void gc4023_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc4023 *gc4023 = to_gc4023(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc4023->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc4023_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc4023_pm_ops, gc4023_power_off,
				 gc4023_power_on, NULL);

static const struct of_device_id gc4023_of_match[] = {
	{ .compatible = "galaxycore,gc4023" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc4023_of_match);

static struct i2c_driver gc4023_driver = {
	.driver = {
		.name = "gc4023",
		.of_match_table = gc4023_of_match,
		.pm = pm_ptr(&gc4023_pm_ops),
	},
	.probe = gc4023_probe,
	.remove = gc4023_remove,
};
module_i2c_driver(gc4023_driver);

MODULE_DESCRIPTION("GalaxyCore GC4023 image sensor driver");
MODULE_LICENSE("GPL");
