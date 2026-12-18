// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the GalaxyCore GC2083 1920x1080 RAW10 MIPI CSI-2 image sensor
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

#define GC2083_REG_CHIP_ID		CCI_REG16(0x03f0)
#define GC2083_CHIP_ID			0x2083
#define GC2083_REG_STREAM		CCI_REG8(0x023e)
#define GC2083_STREAM_ON		0x99
#define GC2083_STREAM_OFF		0x00
#define GC2083_REG_EXPOSURE		CCI_REG16(0x0d03)
#define GC2083_REG_FLIP			CCI_REG8(0x0d15)
#define GC2083_FLIP_HFLIP		BIT(0)
#define GC2083_FLIP_VFLIP		BIT(1)
#define GC2083_REG_VTS			CCI_REG16(0x0d41)

#define GC2083_WIDTH			1920
#define GC2083_HEIGHT			1080
#define GC2083_MBUS_CODE		MEDIA_BUS_FMT_SRGGB10_1X10
#define GC2083_XCLK_FREQ		(27 * HZ_PER_MHZ)
#define GC2083_LINK_FREQ		247500000UL
/* Line length 2932 pixel clocks and 1125 lines make 30 fps */
#define GC2083_PIXEL_RATE		99000000
#define GC2083_HTS			2932
#define GC2083_VTS_MIN			1125
#define GC2083_VTS_DEF			1350
#define GC2083_VTS_MAX			0x3fff
#define GC2083_EXPOSURE_MIN		2
#define GC2083_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The other columns are the register values the sensor wants with each step.
 */
#define GC2083_GAIN_UNITY		1024

struct gc2083_gain {
	u32 gain;
	u8 val[13];
};

static const u32 gc2083_gain_regs[] = {
	CCI_REG8(0x00d0),
	CCI_REG8(0x0dc1),
	CCI_REG8(0x00b8),
	CCI_REG8(0x00b9),
	CCI_REG8(0x0155),
	CCI_REG8(0x0410),
	CCI_REG8(0x0411),
	CCI_REG8(0x0412),
	CCI_REG8(0x0413),
	CCI_REG8(0x0414),
	CCI_REG8(0x0415),
	CCI_REG8(0x0416),
	CCI_REG8(0x0417),
};

static const struct gc2083_gain gc2083_gains[] = {
	{ 1024, { 0x00, 0x00, 0x01, 0x00, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 1216, { 0x10, 0x00, 0x01, 0x0c, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 1440, { 0x01, 0x00, 0x01, 0x1a, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 1712, { 0x11, 0x00, 0x01, 0x2b, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 2048, { 0x02, 0x00, 0x02, 0x00, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 2432, { 0x12, 0x00, 0x02, 0x18, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 2864, { 0x03, 0x00, 0x02, 0x33, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 3408, { 0x13, 0x00, 0x03, 0x15, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 4096, { 0x04, 0x00, 0x04, 0x00, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 4880, { 0x14, 0x00, 0x04, 0xe0, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 5728, { 0x05, 0x00, 0x05, 0x26, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 6832, { 0x15, 0x00, 0x06, 0x2b, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 8192, { 0x44, 0x00, 0x08, 0x00, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 9760, { 0x54, 0x00, 0x09, 0x22, 0x03, 0x11, 0x11, 0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 11472, {
		0x45, 0x00, 0x0b, 0x0d, 0x03, 0x11, 0x11,
		0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 13664, {
		0x55, 0x00, 0x0d, 0x16, 0x03, 0x11, 0x11,
		0x11, 0x11, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 16384, {
		0x04, 0x01, 0x10, 0x00, 0x19, 0x16, 0x16,
		0x16, 0x16, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 19520, {
		0x14, 0x01, 0x13, 0x04, 0x19, 0x16, 0x16,
		0x16, 0x16, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 22944, {
		0x24, 0x01, 0x16, 0x1a, 0x19, 0x16, 0x16,
		0x16, 0x16, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 27311, {
		0x34, 0x01, 0x1a, 0x2b, 0x19, 0x16, 0x16,
		0x16, 0x16, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 32768, {
		0x44, 0x01, 0x20, 0x00, 0x36, 0x18, 0x18,
		0x18, 0x18, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 39024, {
		0x54, 0x01, 0x26, 0x07, 0x36, 0x18, 0x18,
		0x18, 0x18, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 45871, {
		0x64, 0x01, 0x2c, 0x33, 0x36, 0x18, 0x18,
		0x18, 0x18, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 54639, {
		0x74, 0x01, 0x35, 0x17, 0x36, 0x18, 0x18,
		0x18, 0x18, 0x6f, 0x6f, 0x6f, 0x6f } },
	{ 65536, {
		0x84, 0x01, 0x35, 0x17, 0x64, 0x16, 0x16,
		0x16, 0x16, 0x72, 0x72, 0x72, 0x72 } },
	{ 78047, {
		0x94, 0x01, 0x35, 0x17, 0x64, 0x16, 0x16,
		0x16, 0x16, 0x72, 0x72, 0x72, 0x72 } },
	{ 91743, {
		0x85, 0x01, 0x35, 0x17, 0x64, 0x16, 0x16,
		0x16, 0x16, 0x72, 0x72, 0x72, 0x72 } },
	{ 109278, {
		0x95, 0x01, 0x35, 0x17, 0x64, 0x16, 0x16,
		0x16, 0x16, 0x72, 0x72, 0x72, 0x72 } },
	{ 128447, {
		0xa5, 0x01, 0x35, 0x17, 0x64, 0x16, 0x16,
		0x16, 0x16, 0x72, 0x72, 0x72, 0x72 } },
};

/* 1920x1080, 27 MHz xclk, 495 Mbit/s per lane, 99.0 MHz pixel clock */
static const struct cci_reg_sequence gc2083_1920x1080_regs[] = {
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0xf0 },
	{ CCI_REG8(0x03fe), 0x00 },
	{ CCI_REG8(0x03f2), 0x00 },
	{ CCI_REG8(0x03f3), 0x00 },
	{ CCI_REG8(0x03f4), 0x36 },
	{ CCI_REG8(0x03f5), 0xc0 },
	{ CCI_REG8(0x03f6), 0x24 },
	{ CCI_REG8(0x03f7), 0x01 },
	{ CCI_REG8(0x03f8), 0x2c },
	{ CCI_REG8(0x03f9), 0x43 },
	{ CCI_REG8(0x03fc), 0x8e },
	{ CCI_REG8(0x0381), 0x07 },
	{ CCI_REG8(0x00d7), 0x29 },
	{ CCI_REG8(0x0d6d), 0x18 },
	{ CCI_REG8(0x00d5), 0x03 },
	{ CCI_REG8(0x0082), 0x01 },
	{ CCI_REG8(0x0db3), 0xd4 },
	{ CCI_REG8(0x0db0), 0x0d },
	{ CCI_REG8(0x0db5), 0x96 },
	{ CCI_REG8(0x0d03), 0x02 },
	{ CCI_REG8(0x0d04), 0x02 },
	{ CCI_REG8(0x0d05), 0x05 },
	{ CCI_REG8(0x0d06), 0xba },
	{ CCI_REG8(0x0d07), 0x00 },
	{ CCI_REG8(0x0d08), 0x11 },
	{ CCI_REG8(0x0d09), 0x00 },
	{ CCI_REG8(0x0d0a), 0x02 },
	{ CCI_REG8(0x000b), 0x00 },
	{ CCI_REG8(0x000c), 0x02 },
	{ CCI_REG8(0x0d0d), 0x04 },
	{ CCI_REG8(0x0d0e), 0x40 },
	{ CCI_REG8(0x000f), 0x07 },
	{ CCI_REG8(0x0010), 0x90 },
	{ CCI_REG8(0x0017), 0x0c },
	{ CCI_REG8(0x0d73), 0x92 },
	{ CCI_REG8(0x0076), 0x00 },
	{ CCI_REG8(0x0d76), 0x00 },
	{ CCI_REG8(0x0d41), 0x05 },
	{ CCI_REG8(0x0d42), 0x46 },
	{ CCI_REG8(0x0d7a), 0x10 },
	{ CCI_REG8(0x0d19), 0x31 },
	{ CCI_REG8(0x0d25), 0x0b },
	{ CCI_REG8(0x0d20), 0x60 },
	{ CCI_REG8(0x0d27), 0x03 },
	{ CCI_REG8(0x0d29), 0x60 },
	{ CCI_REG8(0x0d43), 0x10 },
	{ CCI_REG8(0x0d49), 0x10 },
	{ CCI_REG8(0x0d55), 0x18 },
	{ CCI_REG8(0x0dc2), 0x44 },
	{ CCI_REG8(0x0058), 0x3c },
	{ CCI_REG8(0x00d8), 0x68 },
	{ CCI_REG8(0x00d9), 0x14 },
	{ CCI_REG8(0x00da), 0xc1 },
	{ CCI_REG8(0x0050), 0x18 },
	{ CCI_REG8(0x0db6), 0x3d },
	{ CCI_REG8(0x00d2), 0xbc },
	{ CCI_REG8(0x0d66), 0x42 },
	{ CCI_REG8(0x008c), 0x07 },
	{ CCI_REG8(0x008d), 0xff },
	{ CCI_REG8(0x007a), 0x50 },
	{ CCI_REG8(0x00d0), 0x00 },
	{ CCI_REG8(0x0dc1), 0x00 },
	{ CCI_REG8(0x0102), 0xa9 },
	{ CCI_REG8(0x0158), 0x00 },
	{ CCI_REG8(0x0107), 0xa6 },
	{ CCI_REG8(0x0108), 0xa9 },
	{ CCI_REG8(0x0109), 0xa8 },
	{ CCI_REG8(0x010a), 0xa7 },
	{ CCI_REG8(0x010b), 0xff },
	{ CCI_REG8(0x010c), 0xff },
	{ CCI_REG8(0x0428), 0x86 },
	{ CCI_REG8(0x0429), 0x86 },
	{ CCI_REG8(0x042a), 0x86 },
	{ CCI_REG8(0x042b), 0x68 },
	{ CCI_REG8(0x042c), 0x68 },
	{ CCI_REG8(0x042d), 0x68 },
	{ CCI_REG8(0x042e), 0x68 },
	{ CCI_REG8(0x042f), 0x68 },
	{ CCI_REG8(0x0430), 0x4f },
	{ CCI_REG8(0x0431), 0x68 },
	{ CCI_REG8(0x0432), 0x67 },
	{ CCI_REG8(0x0433), 0x66 },
	{ CCI_REG8(0x0434), 0x66 },
	{ CCI_REG8(0x0435), 0x66 },
	{ CCI_REG8(0x0436), 0x66 },
	{ CCI_REG8(0x0437), 0x66 },
	{ CCI_REG8(0x0438), 0x62 },
	{ CCI_REG8(0x0439), 0x62 },
	{ CCI_REG8(0x043a), 0x62 },
	{ CCI_REG8(0x043b), 0x62 },
	{ CCI_REG8(0x043c), 0x62 },
	{ CCI_REG8(0x043d), 0x62 },
	{ CCI_REG8(0x043e), 0x62 },
	{ CCI_REG8(0x043f), 0x62 },
	{ CCI_REG8(0x0077), 0x01 },
	{ CCI_REG8(0x0078), 0x65 },
	{ CCI_REG8(0x0079), 0x04 },
	{ CCI_REG8(0x0067), 0xa0 },
	{ CCI_REG8(0x0054), 0xff },
	{ CCI_REG8(0x0055), 0x02 },
	{ CCI_REG8(0x0056), 0x00 },
	{ CCI_REG8(0x0057), 0x04 },
	{ CCI_REG8(0x005a), 0xff },
	{ CCI_REG8(0x005b), 0x07 },
	{ CCI_REG8(0x0026), 0x01 },
	{ CCI_REG8(0x0152), 0x02 },
	{ CCI_REG8(0x0153), 0x50 },
	{ CCI_REG8(0x0155), 0x03 },
	{ CCI_REG8(0x0410), 0x11 },
	{ CCI_REG8(0x0411), 0x11 },
	{ CCI_REG8(0x0412), 0x11 },
	{ CCI_REG8(0x0413), 0x11 },
	{ CCI_REG8(0x0414), 0x6f },
	{ CCI_REG8(0x0415), 0x6f },
	{ CCI_REG8(0x0416), 0x6f },
	{ CCI_REG8(0x0417), 0x6f },
	{ CCI_REG8(0x04e0), 0x18 },
	{ CCI_REG8(0x0192), 0x04 },
	{ CCI_REG8(0x0194), 0x04 },
	{ CCI_REG8(0x0195), 0x04 },
	{ CCI_REG8(0x0196), 0x38 },
	{ CCI_REG8(0x0197), 0x07 },
	{ CCI_REG8(0x0198), 0x80 },
	{ CCI_REG8(0x0201), 0x27 },
	{ CCI_REG8(0x0202), 0x53 },
	{ CCI_REG8(0x0203), 0xce },
	{ CCI_REG8(0x0204), 0x40 },
	{ CCI_REG8(0x0212), 0x07 },
	{ CCI_REG8(0x0213), 0x80 },
	{ CCI_REG8(0x0215), 0x12 },
	{ CCI_REG8(0x0229), 0x05 },
	{ CCI_REG8(0x0237), 0x03 },
};

static const s64 gc2083_link_freqs[] = { GC2083_LINK_FREQ };

static const char * const gc2083_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct gc2083 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc2083_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct gc2083 *to_gc2083(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc2083, sd);
}

static const struct gc2083_gain *gc2083_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(gc2083_gains) - 1; i > 0; i--)
		if (gc2083_gains[i].gain <= gain)
			break;

	return &gc2083_gains[i];
}

static int gc2083_set_gain(struct gc2083 *gc2083, u32 gain)
{
	const struct gc2083_gain *g = gc2083_gain_floor(gain);
	int ret = 0;

	cci_write(gc2083->regmap, gc2083_gain_regs[0], g->val[0], &ret);
	cci_write(gc2083->regmap, CCI_REG8(0x031d), 0x2e, &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[1], g->val[1], &ret);
	cci_write(gc2083->regmap, CCI_REG8(0x031d), 0x28, &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[2], g->val[2], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[3], g->val[3], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[4], g->val[4], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[5], g->val[5], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[6], g->val[6], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[7], g->val[7], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[8], g->val[8], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[9], g->val[9], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[10], g->val[10], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[11], g->val[11], &ret);
	cci_write(gc2083->regmap, gc2083_gain_regs[12], g->val[12], &ret);

	return ret;
}

static int gc2083_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = gc2083_gain_floor(ctrl->val)->gain;

	return 0;
}

static int gc2083_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc2083 *gc2083 = container_of(ctrl->handler, struct gc2083, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = GC2083_HEIGHT + ctrl->val - GC2083_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(gc2083->exposure,
					       gc2083->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, gc2083->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(gc2083->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc2083->regmap, GC2083_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc2083_set_gain(gc2083, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc2083->regmap, GC2083_REG_VTS,
			  GC2083_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(gc2083->regmap, GC2083_REG_FLIP,
				GC2083_FLIP_HFLIP | GC2083_FLIP_VFLIP,
				(gc2083->hflip->val ? GC2083_FLIP_HFLIP : 0) |
				(gc2083->vflip->val ? GC2083_FLIP_VFLIP : 0),
				&ret);
		/* The vertical flip moves the first column by one, keeping the Bayer order */
		cci_write(gc2083->regmap, CCI_REG8(0x0192),
			  gc2083->vflip->val ? 1 : 4, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(gc2083->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc2083_ctrl_ops = {
	.try_ctrl = gc2083_try_ctrl,
	.s_ctrl = gc2083_set_ctrl,
};

static int gc2083_init_controls(struct gc2083 *gc2083)
{
	struct v4l2_ctrl_handler *hdl = &gc2083->ctrls;
	const struct gc2083_gain *last = &gc2083_gains[ARRAY_SIZE(gc2083_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   gc2083_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, GC2083_PIXEL_RATE,
			  GC2083_PIXEL_RATE, 1, GC2083_PIXEL_RATE);

	gc2083->hblank = v4l2_ctrl_new_std(hdl, &gc2083_ctrl_ops,
					   V4L2_CID_HBLANK,
					   GC2083_HTS - GC2083_WIDTH,
					   GC2083_HTS - GC2083_WIDTH, 1,
					   GC2083_HTS - GC2083_WIDTH);
	if (gc2083->hblank)
		gc2083->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc2083->vblank = v4l2_ctrl_new_std(hdl, &gc2083_ctrl_ops,
					   V4L2_CID_VBLANK,
					   GC2083_VTS_MIN - GC2083_HEIGHT,
					   GC2083_VTS_MAX - GC2083_HEIGHT, 1,
					   GC2083_VTS_DEF - GC2083_HEIGHT);

	gc2083->exposure = v4l2_ctrl_new_std(hdl, &gc2083_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC2083_EXPOSURE_MIN,
					     GC2083_VTS_DEF -
					     GC2083_EXPOSURE_MARGIN, 1,
					     GC2083_VTS_DEF -
					     GC2083_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &gc2083_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC2083_GAIN_UNITY, last->gain, 1, GC2083_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	gc2083->hflip = v4l2_ctrl_new_std(hdl, &gc2083_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	gc2083->vflip = v4l2_ctrl_new_std(hdl, &gc2083_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &gc2083->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(gc2083->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc2083_ctrl_ops, &props);
	if (ret)
		goto err_free;

	gc2083->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int gc2083_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc2083 *gc2083 = to_gc2083(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(gc2083->supplies),
				    gc2083->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(gc2083->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(gc2083->supplies),
				       gc2083->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(gc2083->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(gc2083->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(gc2083->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(gc2083->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int gc2083_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc2083 *gc2083 = to_gc2083(sd);

	gpiod_set_value_cansleep(gc2083->reset_gpio, 1);
	gpiod_set_value_cansleep(gc2083->pwdn_gpio, 1);
	clk_disable_unprepare(gc2083->xclk);
	regulator_bulk_disable(ARRAY_SIZE(gc2083->supplies), gc2083->supplies);

	return 0;
}

static int gc2083_identify(struct gc2083 *gc2083)
{
	u64 id;
	int ret;

	ret = cci_read(gc2083->regmap, GC2083_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(gc2083->dev, ret, "failed to read chip id\n");

	if (id != GC2083_CHIP_ID)
		return dev_err_probe(gc2083->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int gc2083_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct gc2083 *gc2083 = to_gc2083(sd);
	int ret;

	ret = pm_runtime_resume_and_get(gc2083->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(gc2083->regmap, gc2083_1920x1080_regs,
				  ARRAY_SIZE(gc2083_1920x1080_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&gc2083->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(gc2083->regmap, GC2083_REG_STREAM, GC2083_STREAM_ON, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(gc2083->dev);

	return ret;
}

static int gc2083_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct gc2083 *gc2083 = to_gc2083(sd);
	int ret;

	ret = cci_write(gc2083->regmap, GC2083_REG_STREAM, GC2083_STREAM_OFF, NULL);
	pm_runtime_put_autosuspend(gc2083->dev);

	return ret;
}

static void gc2083_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = GC2083_WIDTH;
	fmt->height = GC2083_HEIGHT;
	fmt->code = GC2083_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc2083_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	gc2083_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = GC2083_WIDTH;
	crop->height = GC2083_HEIGHT;

	return 0;
}

static int gc2083_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	gc2083_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int gc2083_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC2083_MBUS_CODE;

	return 0;
}

static int gc2083_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != GC2083_MBUS_CODE)
		return -EINVAL;

	fse->min_width = GC2083_WIDTH;
	fse->max_width = GC2083_WIDTH;
	fse->min_height = GC2083_HEIGHT;
	fse->max_height = GC2083_HEIGHT;

	return 0;
}

static int gc2083_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = GC2083_WIDTH;
		sel->r.height = GC2083_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops gc2083_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc2083_pad_ops = {
	.enum_mbus_code = gc2083_enum_mbus_code,
	.enum_frame_size = gc2083_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc2083_set_fmt,
	.get_selection = gc2083_get_selection,
	.enable_streams = gc2083_enable_streams,
	.disable_streams = gc2083_disable_streams,
};

static const struct v4l2_subdev_ops gc2083_subdev_ops = {
	.video = &gc2083_video_ops,
	.pad = &gc2083_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc2083_internal_ops = {
	.init_state = gc2083_init_state,
};

static int gc2083_check_endpoint(struct gc2083 *gc2083)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(gc2083->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(gc2083->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(gc2083->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(gc2083->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != GC2083_LINK_FREQ)
		ret = dev_err_probe(gc2083->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    GC2083_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int gc2083_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc2083 *gc2083;
	unsigned int i;
	int ret;

	gc2083 = devm_kzalloc(dev, sizeof(*gc2083), GFP_KERNEL);
	if (!gc2083)
		return -ENOMEM;

	gc2083->dev = dev;

	ret = gc2083_check_endpoint(gc2083);
	if (ret)
		return ret;

	gc2083->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(gc2083->regmap))
		return dev_err_probe(dev, PTR_ERR(gc2083->regmap),
				     "failed to init CCI\n");

	gc2083->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC2083_XCLK_FREQ);
	if (IS_ERR(gc2083->xclk))
		return dev_err_probe(dev, PTR_ERR(gc2083->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(gc2083_supply_names); i++)
		gc2083->supplies[i].supply = gc2083_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(gc2083->supplies),
				      gc2083->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	gc2083->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc2083->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc2083->reset_gpio),
				     "failed to get reset gpio\n");

	gc2083->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(gc2083->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(gc2083->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&gc2083->sd, client, &gc2083_subdev_ops);
	gc2083->sd.internal_ops = &gc2083_internal_ops;
	gc2083->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc2083->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	gc2083->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&gc2083->sd.entity, 1, &gc2083->pad);
	if (ret)
		return ret;

	ret = gc2083_init_controls(gc2083);
	if (ret)
		goto err_entity;

	gc2083->sd.state_lock = gc2083->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&gc2083->sd);
	if (ret)
		goto err_ctrls;

	ret = gc2083_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = gc2083_identify(gc2083);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&gc2083->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	gc2083_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&gc2083->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&gc2083->ctrls);
err_entity:
	media_entity_cleanup(&gc2083->sd.entity);

	return ret;
}

static void gc2083_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc2083 *gc2083 = to_gc2083(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&gc2083->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc2083_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc2083_pm_ops, gc2083_power_off,
				 gc2083_power_on, NULL);

static const struct of_device_id gc2083_of_match[] = {
	{ .compatible = "galaxycore,gc2083" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gc2083_of_match);

static struct i2c_driver gc2083_driver = {
	.driver = {
		.name = "gc2083",
		.of_match_table = gc2083_of_match,
		.pm = pm_ptr(&gc2083_pm_ops),
	},
	.probe = gc2083_probe,
	.remove = gc2083_remove,
};
module_i2c_driver(gc2083_driver);

MODULE_DESCRIPTION("GalaxyCore GC2083 image sensor driver");
MODULE_LICENSE("GPL");
