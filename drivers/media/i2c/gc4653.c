// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC4653 2560x1440 RAW10 MIPI CSI-2 image sensor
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

#define GC4653_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC4653_CHIP_ID			0x4653
#define GC4653_REG_STREAM		CCI_REG8(0x0100)
#define GC4653_STREAM_OFF		0x08
#define GC4653_REG_EXPOSURE		CCI_REG16(0x0202)
#define GC4653_REG_FLIP			CCI_REG8(0x0101)
#define GC4653_FLIP_HFLIP		BIT(0)
#define GC4653_FLIP_VFLIP		BIT(1)
#define GC4653_REG_FLIP_LATCH		CCI_REG8(0x031d)
#define GC4653_FLIP_LATCH_OPEN		0x2d
#define GC4653_FLIP_LATCH_CLOSE		0x28
#define GC4653_REG_VTS			CCI_REG16(0x0340)
#define GC4653_REG_GAIN_B3		CCI_REG8(0x02b3)
#define GC4653_REG_GAIN_B4		CCI_REG8(0x02b4)
#define GC4653_REG_GAIN_B8		CCI_REG8(0x02b8)
#define GC4653_REG_GAIN_B9		CCI_REG8(0x02b9)
#define GC4653_REG_GAIN_515		CCI_REG8(0x0515)
#define GC4653_REG_GAIN_519		CCI_REG8(0x0519)
#define GC4653_REG_GAIN_2D9		CCI_REG8(0x02d9)

#define GC4653_WIDTH			2560
#define GC4653_HEIGHT			1440
#define GC4653_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10
#define GC4653_XCLK_FREQ		(27 * HZ_PER_MHZ)
#define GC4653_LINK_FREQ		(324 * HZ_PER_MHZ)
/* Line length 3000 pixel clocks and 1600 lines make 30 fps */
#define GC4653_PIXEL_RATE		(144 * HZ_PER_MHZ)
#define GC4653_HTS			3000
#define GC4653_VTS_DEF			1600
#define GC4653_VTS_MAX			0x3fff
#define GC4653_EXPOSURE_MIN		4
#define GC4653_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The other columns are the register values the sensor wants with each step.
 */
#define GC4653_GAIN_UNITY		1024

struct gc4653_gain {
	u32 gain;
	u8 b3;
	u8 b4;
	u8 b8;
	u8 b9;
	u8 r515;
	u8 r519;
	u8 r2d9;
};

static const struct gc4653_gain gc4653_gains[] = {
	{  1024, 0x00, 0x00, 0x01, 0x00, 0x30, 0x1e, 0x5c },
	{  1200, 0x20, 0x00, 0x01, 0x0b, 0x30, 0x1e, 0x5c },
	{  1424, 0x01, 0x00, 0x01, 0x19, 0x30, 0x1d, 0x5b },
	{  1696, 0x21, 0x00, 0x01, 0x2a, 0x30, 0x1e, 0x5c },
	{  2048, 0x02, 0x00, 0x02, 0x00, 0x30, 0x1e, 0x5c },
	{  2416, 0x22, 0x00, 0x02, 0x17, 0x30, 0x1d, 0x5b },
	{  2864, 0x03, 0x00, 0x02, 0x33, 0x20, 0x16, 0x54 },
	{  3392, 0x23, 0x00, 0x03, 0x14, 0x20, 0x17, 0x55 },
	{  4096, 0x04, 0x00, 0x04, 0x00, 0x20, 0x17, 0x55 },
	{  4848, 0x24, 0x00, 0x04, 0x2f, 0x20, 0x19, 0x57 },
	{  5728, 0x05, 0x00, 0x05, 0x26, 0x20, 0x19, 0x57 },
	{  6784, 0x25, 0x00, 0x06, 0x28, 0x20, 0x1b, 0x59 },
	{  8192, 0x0c, 0x00, 0x08, 0x00, 0x20, 0x1d, 0x5b },
	{  9696, 0x2c, 0x00, 0x09, 0x1e, 0x20, 0x1f, 0x5d },
	{ 11456, 0x0d, 0x00, 0x0b, 0x0c, 0x20, 0x21, 0x5f },
	{ 13584, 0x2d, 0x00, 0x0d, 0x11, 0x20, 0x24, 0x62 },
	{ 16384, 0x1c, 0x00, 0x10, 0x00, 0x20, 0x26, 0x64 },
	{ 19408, 0x3c, 0x00, 0x12, 0x3d, 0x18, 0x2a, 0x68 },
	{ 22928, 0x5c, 0x00, 0x16, 0x19, 0x18, 0x2c, 0x6a },
	{ 27168, 0x7c, 0x00, 0x1a, 0x22, 0x18, 0x2e, 0x6c },
	{ 32768, 0x9c, 0x00, 0x20, 0x00, 0x18, 0x32, 0x70 },
	{ 38816, 0xbc, 0x00, 0x25, 0x3a, 0x18, 0x35, 0x73 },
	{ 45872, 0xdc, 0x00, 0x2c, 0x33, 0x10, 0x36, 0x74 },
	{ 54352, 0xfc, 0x00, 0x35, 0x05, 0x10, 0x38, 0x76 },
	{ 65536, 0x1c, 0x01, 0x40, 0x00, 0x10, 0x3c, 0x7a },
	{ 77648, 0x3c, 0x01, 0x4b, 0x35, 0x10, 0x42, 0x80 },
};

/* 2560x1440, 27 MHz xclk, 648 Mbit/s per lane, 144 MHz pixel clock, 30 fps */
static const struct cci_reg_sequence gc4653_2560x1440_regs[] = {
	/* SYS */
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x0317), 0x00 },
	{ CCI_REG8(0x0320), 0x77 },
	{ CCI_REG8(0x0324), 0xc8 },
	{ CCI_REG8(0x0325), 0x06 },
	{ CCI_REG8(0x0326), 0x60 },
	{ CCI_REG8(0x0327), 0x03 },
	{ CCI_REG8(0x0334), 0x40 },
	{ CCI_REG8(0x0336), 0x60 },
	{ CCI_REG8(0x0337), 0x82 },
	{ CCI_REG8(0x0315), 0x25 },
	{ CCI_REG8(0x031c), 0xc6 },
	{ CCI_REG8(0x0287), 0x18 },
	{ CCI_REG8(0x0084), 0x00 },
	{ CCI_REG8(0x0087), 0x50 },
	{ CCI_REG8(0x029d), 0x08 },
	{ CCI_REG8(0x0290), 0x00 },
	{ CCI_REG8(0x0340), 0x06 },
	{ CCI_REG8(0x0341), 0x40 },
	{ CCI_REG8(0x0345), 0x06 },
	{ CCI_REG8(0x034b), 0xb0 },
	{ CCI_REG8(0x0352), 0x08 },
	{ CCI_REG8(0x0354), 0x08 },
	{ CCI_REG8(0x02d1), 0xe0 },
	{ CCI_REG8(0x0223), 0xf2 },
	{ CCI_REG8(0x0238), 0xa4 },
	{ CCI_REG8(0x02ce), 0x7f },
	{ CCI_REG8(0x0232), 0xc4 },
	{ CCI_REG8(0x02d3), 0x05 },
	{ CCI_REG8(0x0243), 0x06 },
	{ CCI_REG8(0x02ee), 0x30 },
	{ CCI_REG8(0x026f), 0x70 },
	{ CCI_REG8(0x0257), 0x09 },
	{ CCI_REG8(0x0211), 0x02 },
	{ CCI_REG8(0x0219), 0x09 },
	{ CCI_REG8(0x023f), 0x2d },
	{ CCI_REG8(0x0518), 0x00 },
	{ CCI_REG8(0x0519), 0x01 },
	{ CCI_REG8(0x0515), 0x08 },
	{ CCI_REG8(0x02d9), 0x3f },
	{ CCI_REG8(0x02da), 0x02 },
	{ CCI_REG8(0x02db), 0xe8 },
	{ CCI_REG8(0x02e6), 0x20 },
	{ CCI_REG8(0x021b), 0x10 },
	{ CCI_REG8(0x0252), 0x22 },
	{ CCI_REG8(0x024e), 0x22 },
	{ CCI_REG8(0x02c4), 0x01 },
	{ CCI_REG8(0x021d), 0x17 },
	{ CCI_REG8(0x024a), 0x01 },
	{ CCI_REG8(0x02ca), 0x02 },
	{ CCI_REG8(0x0262), 0x10 },
	{ CCI_REG8(0x029a), 0x20 },
	{ CCI_REG8(0x021c), 0x0e },
	{ CCI_REG8(0x0298), 0x03 },
	{ CCI_REG8(0x029c), 0x00 },
	{ CCI_REG8(0x027e), 0x14 },
	{ CCI_REG8(0x02c2), 0x10 },
	{ CCI_REG8(0x0540), 0x20 },
	{ CCI_REG8(0x0546), 0x01 },
	{ CCI_REG8(0x0548), 0x01 },
	{ CCI_REG8(0x0544), 0x01 },
	{ CCI_REG8(0x0242), 0x1b },
	{ CCI_REG8(0x02c0), 0x1b },
	{ CCI_REG8(0x02c3), 0x40 },
	{ CCI_REG8(0x02e4), 0x10 },
	{ CCI_REG8(0x022e), 0x00 },
	{ CCI_REG8(0x027b), 0x3f },
	{ CCI_REG8(0x0269), 0x0f },
	{ CCI_REG8(0x02d2), 0x40 },
	{ CCI_REG8(0x027c), 0x08 },
	{ CCI_REG8(0x023a), 0x2e },
	{ CCI_REG8(0x0245), 0xce },
	{ CCI_REG8(0x0530), 0x20 },
	{ CCI_REG8(0x0531), 0x02 },
	{ CCI_REG8(0x0228), 0x50 },
	{ CCI_REG8(0x02ab), 0x00 },
	{ CCI_REG8(0x0250), 0x00 },
	{ CCI_REG8(0x0221), 0x50 },
	{ CCI_REG8(0x02ac), 0x00 },
	{ CCI_REG8(0x02a5), 0x02 },
	{ CCI_REG8(0x0260), 0x0b },
	{ CCI_REG8(0x0216), 0x04 },
	{ CCI_REG8(0x0299), 0x1c },
	{ CCI_REG8(0x02bb), 0x0d },
	{ CCI_REG8(0x02a3), 0x02 },
	{ CCI_REG8(0x02a4), 0x02 },
	{ CCI_REG8(0x021e), 0x02 },
	{ CCI_REG8(0x024f), 0x08 },
	{ CCI_REG8(0x028c), 0x08 },
	{ CCI_REG8(0x0532), 0x3f },
	{ CCI_REG8(0x0533), 0x02 },
	{ CCI_REG8(0x0277), 0xc0 },
	{ CCI_REG8(0x0276), 0xc0 },
	{ CCI_REG8(0x0239), 0xc0 },
	{ CCI_REG8(0x0202), 0x05 },
	{ CCI_REG8(0x0203), 0xd0 },
	{ CCI_REG8(0x0205), 0xc0 },
	{ CCI_REG8(0x02b0), 0x68 },
	{ CCI_REG8(0x0002), 0xa9 },
	{ CCI_REG8(0x0004), 0x01 },
	{ CCI_REG8(0x021a), 0x98 },
	{ CCI_REG8(0x0266), 0xa0 },
	{ CCI_REG8(0x0020), 0x01 },
	{ CCI_REG8(0x0021), 0x03 },
	{ CCI_REG8(0x0022), 0x00 },
	{ CCI_REG8(0x0023), 0x04 },
	{ CCI_REG8(0x0342), 0x05 },
	{ CCI_REG8(0x0343), 0xdc },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x0106), 0x78 },
	{ CCI_REG8(0x0108), 0x0c },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0115), 0x12 },
	{ CCI_REG8(0x0180), 0x46 },
	{ CCI_REG8(0x0181), 0x30 },
	{ CCI_REG8(0x0182), 0x05 },
	{ CCI_REG8(0x0185), 0x01 },
	{ CCI_REG8(0x03fe), 0x10 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x0100), 0x09 },
	{ CCI_REG8(0x000f), 0x00 },
	/* OTP */
	{ CCI_REG8(0x0080), 0x02 },
	{ CCI_REG8(0x0097), 0x0a },
	{ CCI_REG8(0x0098), 0x10 },
	{ CCI_REG8(0x0099), 0x05 },
	{ CCI_REG8(0x009a), 0xb0 },
	{ CCI_REG8(0x0317), 0x08 },
	{ CCI_REG8(0x0a67), 0x80 },
	{ CCI_REG8(0x0a70), 0x03 },
	{ CCI_REG8(0x0a82), 0x00 },
	{ CCI_REG8(0x0a83), 0x10 },
	{ CCI_REG8(0x0a80), 0x2b },
	{ CCI_REG8(0x05be), 0x00 },
	{ CCI_REG8(0x05a9), 0x01 },
	{ CCI_REG8(0x0313), 0x80 },
	{ CCI_REG8(0x05be), 0x01 },
	{ CCI_REG8(0x0317), 0x00 },
	{ CCI_REG8(0x0a67), 0x00 },
};

/*
 * Only the XBurst2 vendor tables carry these; the XBurst1 ones leave the
 * registers at their reset values, and a covered-lens frame on a T31 is
 * brighter and no quieter with them.
 */
static const struct cci_reg_sequence gc4653_fpn_regs[] = {
	{ CCI_REG8(0x0277), 0x38 },
	{ CCI_REG8(0x0276), 0xc0 },
	{ CCI_REG8(0x0059), 0x00 },
};

static const s64 gc4653_link_freqs[] = { GC4653_LINK_FREQ };

static const char * const gc4653_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct gc4653 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	bool fpn_reduction;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc4653_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct gc4653 *to_gc4653(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc4653, sd);
}

static const struct gc4653_gain *gc4653_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(gc4653_gains) - 1; i > 0; i--)
		if (gc4653_gains[i].gain <= gain)
			break;

	return &gc4653_gains[i];
}

static int gc4653_set_gain(struct gc4653 *gc4653, u32 gain)
{
	const struct gc4653_gain *g = gc4653_gain_floor(gain);
	int ret = 0;

	cci_write(gc4653->regmap, GC4653_REG_GAIN_B3, g->b3, &ret);
	cci_write(gc4653->regmap, GC4653_REG_GAIN_B4, g->b4, &ret);
	cci_write(gc4653->regmap, GC4653_REG_GAIN_B8, g->b8, &ret);
	cci_write(gc4653->regmap, GC4653_REG_GAIN_B9, g->b9, &ret);
	cci_write(gc4653->regmap, GC4653_REG_GAIN_515, g->r515, &ret);
	cci_write(gc4653->regmap, GC4653_REG_GAIN_519, g->r519, &ret);
	cci_write(gc4653->regmap, GC4653_REG_GAIN_2D9, g->r2d9, &ret);

	return ret;
}

static int gc4653_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = gc4653_gain_floor(ctrl->val)->gain;

	return 0;
}

static int gc4653_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc4653 *gc4653 = container_of(ctrl->handler, struct gc4653, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC4653_HEIGHT + ctrl->val - GC4653_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc4653->exposure,
					       gc4653->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, gc4653->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc4653->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc4653->regmap, GC4653_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc4653_set_gain(gc4653, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc4653->regmap, GC4653_REG_VTS,
			  GC4653_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_write(gc4653->regmap, GC4653_REG_FLIP_LATCH,
			  GC4653_FLIP_LATCH_OPEN, &ret);
		cci_update_bits(gc4653->regmap, GC4653_REG_FLIP,
				GC4653_FLIP_HFLIP | GC4653_FLIP_VFLIP,
				(gc4653->hflip->val ? GC4653_FLIP_HFLIP : 0) |
				(gc4653->vflip->val ? GC4653_FLIP_VFLIP : 0),
				&ret);
		cci_write(gc4653->regmap, GC4653_REG_FLIP_LATCH,
			  GC4653_FLIP_LATCH_CLOSE, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(gc4653->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc4653_ctrl_ops = {
	.try_ctrl = gc4653_try_ctrl,
	.s_ctrl = gc4653_set_ctrl,
};

static int gc4653_init_controls(struct gc4653 *gc4653)
{
	struct v4l2_ctrl_handler *hdl = &gc4653->ctrls;
	const struct gc4653_gain *last = &gc4653_gains[ARRAY_SIZE(gc4653_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   gc4653_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC4653_PIXEL_RATE,
			  GC4653_PIXEL_RATE, 1, GC4653_PIXEL_RATE);

	gc4653->hblank = v4l2_ctrl_new_std(hdl, &gc4653_ctrl_ops,
					   V4L2_CID_HBLANK,
					   GC4653_HTS - GC4653_WIDTH,
					   GC4653_HTS - GC4653_WIDTH, 1,
					   GC4653_HTS - GC4653_WIDTH);
	if (gc4653->hblank)
		gc4653->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc4653->vblank = v4l2_ctrl_new_std(hdl, &gc4653_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC4653_VTS_DEF - GC4653_HEIGHT,
					   GC4653_VTS_MAX - GC4653_HEIGHT, 1,
					   GC4653_VTS_DEF - GC4653_HEIGHT);

	gc4653->exposure = v4l2_ctrl_new_std(hdl, &gc4653_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC4653_EXPOSURE_MIN,
					     GC4653_VTS_DEF -
					     GC4653_EXPOSURE_MARGIN, 1,
					     GC4653_VTS_DEF -
					     GC4653_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc4653_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC4653_GAIN_UNITY, last->gain, 1, GC4653_GAIN_UNITY);

	gc4653->hflip = v4l2_ctrl_new_std(hdl, &gc4653_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	gc4653->vflip = v4l2_ctrl_new_std(hdl, &gc4653_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &gc4653->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(gc4653->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc4653_ctrl_ops, &props);
	if (ret)
		goto err_free;

	gc4653->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int gc4653_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc4653 *gc4653 = to_gc4653(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(gc4653->supplies),
				    gc4653->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc4653->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc4653->supplies),
				       gc4653->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(gc4653->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(gc4653->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(gc4653->reset_gpio, 1);
	fsleep(20000);
	gpiod_set_value_cansleep(gc4653->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int gc4653_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc4653 *gc4653 = to_gc4653(sd);

	gpiod_set_value_cansleep(gc4653->reset_gpio, 1);
	gpiod_set_value_cansleep(gc4653->pwdn_gpio, 1);
	clk_disable_unprepare(gc4653->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc4653->supplies), gc4653->supplies);

	return 0;
}

static int gc4653_identify(struct gc4653 *gc4653)
{
	u64 id;
	int ret;

	ret = cci_read(gc4653->regmap, GC4653_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(gc4653->dev, ret, "failed to read chip id\n");

	if (id != GC4653_CHIP_ID)
		return dev_err_probe(gc4653->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

/*
 * The register sequence starts the MIPI output; the vendor driver has no
 * stream-off sequence either, so the sensor keeps streaming until it is
 * powered down.
 */
static int gc4653_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc4653 *gc4653 = to_gc4653(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc4653->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc4653->regmap, gc4653_2560x1440_regs,
				  ARRAY_SIZE(gc4653_2560x1440_regs), NULL);
	if (ret)
		goto err_put;

	if (gc4653->fpn_reduction) {
		ret = cci_multi_reg_write(gc4653->regmap, gc4653_fpn_regs,
					  ARRAY_SIZE(gc4653_fpn_regs), NULL);
		if (ret)
			goto err_put;
	}

	ret = __v4l2_ctrl_handler_setup(&gc4653->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(gc4653->dev);

	return ret;
}

static int gc4653_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc4653 *gc4653 = to_gc4653(sd);
	int ret;

	ret = cci_write(gc4653->regmap, GC4653_REG_STREAM, GC4653_STREAM_OFF, NULL);
	pm_runtime_put_autosuspend(gc4653->dev);

	return ret;
}

static void gc4653_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC4653_WIDTH;
	fmt->height = GC4653_HEIGHT;
	fmt->code = GC4653_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc4653_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	gc4653_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = GC4653_WIDTH;
	crop->height = GC4653_HEIGHT;

	return 0;
}

static int gc4653_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	gc4653_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int gc4653_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC4653_MBUS_CODE;

	return 0;
}

static int gc4653_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC4653_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC4653_WIDTH;
	fse->max_width = GC4653_WIDTH;
	fse->min_height = GC4653_HEIGHT;
	fse->max_height = GC4653_HEIGHT;

	return 0;
}

static int gc4653_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC4653_WIDTH;
		sel->r.height = GC4653_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops gc4653_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc4653_pad_ops = {
	.enum_mbus_code = gc4653_enum_mbus_code,
	.enum_frame_size = gc4653_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc4653_set_fmt,
	.get_selection = gc4653_get_selection,
	.enable_streams = gc4653_enable_streams,
	.disable_streams = gc4653_disable_streams,
};

static const struct v4l2_subdev_ops gc4653_subdev_ops = {
	.video = &gc4653_video_ops,
	.pad = &gc4653_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc4653_internal_ops = {
	.init_state = gc4653_init_state,
};

static int gc4653_check_endpoint(struct gc4653 *gc4653)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(gc4653->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(gc4653->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(gc4653->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(gc4653->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != GC4653_LINK_FREQ)
		ret = dev_err_probe(gc4653->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    GC4653_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int gc4653_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc4653 *gc4653;
	unsigned int i;
	int ret;

	gc4653 = devm_kzalloc(dev, sizeof(*gc4653), GFP_KERNEL);
	if (!gc4653)
		return -ENOMEM;

	gc4653->dev = dev;
	gc4653->fpn_reduction = device_property_read_bool(dev, "galaxycore,fpn-reduction");

	ret = gc4653_check_endpoint(gc4653);
	if (ret)
		return ret;

	gc4653->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gc4653->regmap))
		return dev_err_probe(dev, PTR_ERR(gc4653->regmap),
				     "failed to init CCI\n");

	gc4653->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC4653_XCLK_FREQ);
	if (IS_ERR(gc4653->xclk))
		return dev_err_probe(dev, PTR_ERR(gc4653->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(gc4653_supply_names); i++)
		gc4653->supplies[i].supply = gc4653_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc4653->supplies),
				      gc4653->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	gc4653->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc4653->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc4653->reset_gpio),
				     "failed to get reset gpio\n");

	gc4653->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(gc4653->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(gc4653->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&gc4653->sd, client, &gc4653_subdev_ops);
	gc4653->sd.internal_ops = &gc4653_internal_ops;
	gc4653->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc4653->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc4653->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc4653->sd.entity, 1, &gc4653->pad);
	if (ret)
		return ret;

	ret = gc4653_init_controls(gc4653);
	if (ret)
		goto err_entity;

	gc4653->sd.state_lock = gc4653->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc4653->sd);
	if (ret)
		goto err_ctrls;

	ret = gc4653_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = gc4653_identify(gc4653);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc4653->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	gc4653_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&gc4653->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&gc4653->ctrls);
err_entity:
	media_entity_cleanup(&gc4653->sd.entity);

	return ret;
}

static void gc4653_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc4653 *gc4653 = to_gc4653(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc4653->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc4653_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc4653_pm_ops, gc4653_power_off,
				 gc4653_power_on, NULL);

static const struct of_device_id gc4653_of_match[] = {
	{ .compatible = "galaxycore,gc4653" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc4653_of_match);

static struct i2c_driver gc4653_driver = {
	.driver = {
		.name = "gc4653",
		.of_match_table = gc4653_of_match,
		.pm = pm_ptr(&gc4653_pm_ops),
	},
	.probe = gc4653_probe,
	.remove = gc4653_remove,
};
module_i2c_driver(gc4653_driver);

MODULE_DESCRIPTION("GalaxyCore GC4653 image sensor driver");
MODULE_LICENSE("GPL");
