// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC2235 1920x1080 RAW10 parallel (DVP) image sensor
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

#define SC2235_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC2235_REG_STREAM		CCI_REG8(0x0100)
#define SC2235_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC2235_CHIP_ID			0x2235
#define SC2235_REG_VTS			CCI_REG16(0x320e)
#define SC2235_REG_FLIP			CCI_REG8(0x3221)
#define SC2235_FLIP_MIRROR		GENMASK(2, 1)
#define SC2235_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC2235_REG_GROUP_HOLD		CCI_REG8(0x3812)
#define SC2235_REG_NOISE			CCI_REG8(0x3314)
#define SC2235_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC2235_WIDTH			1920
#define SC2235_HEIGHT			1080
#define SC2235_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC2235_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* The pixel clock of the parallel bus */
#define SC2235_PIXEL_RATE		81000000
#define SC2235_HTS			2250
/* The vendor sequence leaves 1440 lines of 2250 pixel clocks (25 fps); 1200 is 30 fps */
#define SC2235_VTS_MIN			1200
#define SC2235_VTS_DEF			1440
#define SC2235_VTS_MAX			0xffff
#define SC2235_EXPOSURE_MIN		2
#define SC2235_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x3e08, 0x3e09, 0x3301, 0x3631, 0x366f, 0x5781, 0x5785).
 */
#define SC2235_GAIN_UNITY		1024
#define SC2235_GAIN_MAX			15360

struct sc2235_gain {
	u32 gain;
	u8 val[7];
};

static const u32 sc2235_gain_regs[] = {
	CCI_REG8(0x3e08),
	CCI_REG8(0x3e09),
	CCI_REG8(0x3301),
	CCI_REG8(0x3631),
	CCI_REG8(0x366f),
	CCI_REG8(0x5781),
	CCI_REG8(0x5785),
};

static const struct sc2235_gain sc2235_gains[] = {
	{ 1024, { 0x03, 0x10, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1088, { 0x03, 0x11, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1152, { 0x03, 0x12, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1216, { 0x03, 0x13, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1280, { 0x03, 0x14, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1344, { 0x03, 0x15, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1408, { 0x03, 0x16, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1472, { 0x03, 0x17, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1536, { 0x03, 0x18, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1600, { 0x03, 0x19, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1664, { 0x03, 0x1a, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1728, { 0x03, 0x1b, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1792, { 0x03, 0x1c, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1856, { 0x03, 0x1d, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1920, { 0x03, 0x1e, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 1984, { 0x03, 0x1f, 0x0b, 0x84, 0x2f, 0x04, 0x18 } },
	{ 2048, { 0x07, 0x10, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 2176, { 0x07, 0x11, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 2304, { 0x07, 0x12, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 2432, { 0x07, 0x13, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 2560, { 0x07, 0x14, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 2688, { 0x07, 0x15, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 2816, { 0x07, 0x16, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 2944, { 0x07, 0x17, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 3072, { 0x07, 0x18, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 3200, { 0x07, 0x19, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 3328, { 0x07, 0x1a, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 3456, { 0x07, 0x1b, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 3584, { 0x07, 0x1c, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 3712, { 0x07, 0x1d, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 3840, { 0x07, 0x1e, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 3968, { 0x07, 0x1f, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 4096, { 0x0f, 0x10, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 4352, { 0x0f, 0x11, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 4608, { 0x0f, 0x12, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 4864, { 0x0f, 0x13, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 5120, { 0x0f, 0x14, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 5376, { 0x0f, 0x15, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 5632, { 0x0f, 0x16, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 5888, { 0x0f, 0x17, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 6144, { 0x0f, 0x18, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 6400, { 0x0f, 0x19, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 6656, { 0x0f, 0x1a, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 6912, { 0x0f, 0x1b, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 7168, { 0x0f, 0x1c, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 7424, { 0x0f, 0x1d, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 7680, { 0x0f, 0x1e, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 7936, { 0x0f, 0x1f, 0x14, 0x88, 0x2f, 0x04, 0x18 } },
	{ 8192, { 0x1f, 0x10, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 8704, { 0x1f, 0x11, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 9216, { 0x1f, 0x12, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 9728, { 0x1f, 0x13, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 10240, { 0x1f, 0x14, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 10752, { 0x1f, 0x15, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 11264, { 0x1f, 0x16, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 11776, { 0x1f, 0x17, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 12288, { 0x1f, 0x18, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 12800, { 0x1f, 0x19, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 13312, { 0x1f, 0x1a, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 13824, { 0x1f, 0x1b, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 14336, { 0x1f, 0x1c, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 14848, { 0x1f, 0x1d, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
	{ 15360, { 0x1f, 0x1e, 0x1c, 0x88, 0x2f, 0x02, 0x18 } },
};

/* 1080p, 24 MHz xclk, 81 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence sc2235_1920x1080_regs[] = {
	{ CCI_REG8(0x3621), 0x28 },
	{ CCI_REG8(0x3309), 0x60 },
	{ CCI_REG8(0x331f), 0x4d },
	{ CCI_REG8(0x3321), 0x4f },
	{ CCI_REG8(0x33b5), 0x10 },
	{ CCI_REG8(0x3303), 0x20 },
	{ CCI_REG8(0x331e), 0x0d },
	{ CCI_REG8(0x3320), 0x0f },
	{ CCI_REG8(0x3622), 0x02 },
	{ CCI_REG8(0x3633), 0x42 },
	{ CCI_REG8(0x3634), 0x42 },
	{ CCI_REG8(0x3306), 0x66 },
	{ CCI_REG8(0x330b), 0xd1 },
	{ CCI_REG8(0x3301), 0x0e },
	{ CCI_REG8(0x320c), 0x08 },
	{ CCI_REG8(0x320d), 0x98 },
	{ CCI_REG8(0x3364), 0x05 },
	{ CCI_REG8(0x363c), 0x28 },
	{ CCI_REG8(0x363b), 0x0a },
	{ CCI_REG8(0x3635), 0xa0 },
	{ CCI_REG8(0x4500), 0x59 },
	{ CCI_REG8(0x3d08), 0x01 },
	{ CCI_REG8(0x3908), 0x11 },
	{ CCI_REG8(0x363c), 0x08 },
	{ CCI_REG8(0x3e03), 0x03 },
	{ CCI_REG8(0x3e01), 0x46 },
	{ CCI_REG8(0x3381), 0x0a },
	{ CCI_REG8(0x3348), 0x09 },
	{ CCI_REG8(0x3349), 0x50 },
	{ CCI_REG8(0x334a), 0x02 },
	{ CCI_REG8(0x334b), 0x60 },
	{ CCI_REG8(0x3380), 0x04 },
	{ CCI_REG8(0x3340), 0x06 },
	{ CCI_REG8(0x3341), 0x50 },
	{ CCI_REG8(0x3342), 0x02 },
	{ CCI_REG8(0x3343), 0x60 },
	{ CCI_REG8(0x3632), 0x88 },
	{ CCI_REG8(0x3309), 0xa0 },
	{ CCI_REG8(0x331f), 0x8d },
	{ CCI_REG8(0x3321), 0x8f },
	{ CCI_REG8(0x335e), 0x01 },
	{ CCI_REG8(0x335f), 0x03 },
	{ CCI_REG8(0x337c), 0x04 },
	{ CCI_REG8(0x337d), 0x06 },
	{ CCI_REG8(0x33a0), 0x05 },
	{ CCI_REG8(0x3301), 0x05 },
	{ CCI_REG8(0x3670), 0x08 },
	{ CCI_REG8(0x367e), 0x07 },
	{ CCI_REG8(0x367f), 0x0f },
	{ CCI_REG8(0x3677), 0x2f },
	{ CCI_REG8(0x3678), 0x22 },
	{ CCI_REG8(0x3679), 0x43 },
	{ CCI_REG8(0x337f), 0x03 },
	{ CCI_REG8(0x3369), 0x00 },
	{ CCI_REG8(0x336a), 0x00 },
	{ CCI_REG8(0x336b), 0x00 },
	{ CCI_REG8(0x3367), 0x08 },
	{ CCI_REG8(0x330e), 0x30 },
	{ CCI_REG8(0x3366), 0x7c },
	{ CCI_REG8(0x3635), 0xc1 },
	{ CCI_REG8(0x363b), 0x09 },
	{ CCI_REG8(0x363c), 0x07 },
	{ CCI_REG8(0x391e), 0x00 },
	{ CCI_REG8(0x3637), 0x14 },
	{ CCI_REG8(0x3306), 0x54 },
	{ CCI_REG8(0x330b), 0xd8 },
	{ CCI_REG8(0x366e), 0x08 },
	{ CCI_REG8(0x366f), 0x2f },
	{ CCI_REG8(0x3630), 0x48 },
	{ CCI_REG8(0x3622), 0x06 },
	{ CCI_REG8(0x3638), 0x1f },
	{ CCI_REG8(0x3625), 0x02 },
	{ CCI_REG8(0x3636), 0x24 },
	{ CCI_REG8(0x3348), 0x08 },
	{ CCI_REG8(0x3e03), 0x0b },
	{ CCI_REG8(0x3342), 0x03 },
	{ CCI_REG8(0x3343), 0xa0 },
	{ CCI_REG8(0x334a), 0x03 },
	{ CCI_REG8(0x334b), 0xa0 },
	{ CCI_REG8(0x3343), 0xb0 },
	{ CCI_REG8(0x334b), 0xb0 },
	{ CCI_REG8(0x3802), 0x01 },
	{ CCI_REG8(0x3235), 0x04 },
	{ CCI_REG8(0x3236), 0x63 },
	{ CCI_REG8(0x3343), 0xd0 },
	{ CCI_REG8(0x334b), 0xd0 },
	{ CCI_REG8(0x3348), 0x07 },
	{ CCI_REG8(0x3349), 0x80 },
	{ CCI_REG8(0x391b), 0x4d },
	{ CCI_REG8(0x3342), 0x04 },
	{ CCI_REG8(0x3343), 0x20 },
	{ CCI_REG8(0x334a), 0x04 },
	{ CCI_REG8(0x334b), 0x20 },
	{ CCI_REG8(0x3222), 0x29 },
	{ CCI_REG8(0x3901), 0x02 },
	{ CCI_REG8(0x3f00), 0x07 },
	{ CCI_REG8(0x3f04), 0x08 },
	{ CCI_REG8(0x3f05), 0x74 },
	{ CCI_REG8(0x330b), 0xc8 },
	{ CCI_REG8(0x3306), 0x4a },
	{ CCI_REG8(0x330b), 0xca },
	{ CCI_REG8(0x3639), 0x09 },
	{ CCI_REG8(0x5780), 0xff },
	{ CCI_REG8(0x5781), 0x04 },
	{ CCI_REG8(0x5785), 0x18 },
	{ CCI_REG8(0x3039), 0x35 },
	{ CCI_REG8(0x303a), 0x2e },
	{ CCI_REG8(0x3034), 0x05 },
	{ CCI_REG8(0x3035), 0x2a },
	{ CCI_REG8(0x320c), 0x08 },
	{ CCI_REG8(0x320d), 0xca },
	{ CCI_REG8(0x320e), 0x05 },
	{ CCI_REG8(0x320f), 0xa0 },
	{ CCI_REG8(0x3f04), 0x08 },
	{ CCI_REG8(0x3f05), 0xa6 },
	{ CCI_REG8(0x3235), 0x04 },
	{ CCI_REG8(0x3236), 0xae },
	{ CCI_REG8(0x3313), 0x05 },
	{ CCI_REG8(0x3678), 0x42 },
	{ CCI_REG8(0x3670), 0x00 },
	{ CCI_REG8(0x3633), 0x42 },
	{ CCI_REG8(0x3802), 0x00 },
};

static const char * const sc2235_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc2235 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc2235_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc2235 *to_sc2235(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc2235, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc2235_gain *sc2235_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc2235_gains) - 1;

	gain = clamp(gain, SC2235_GAIN_UNITY, SC2235_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc2235_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc2235_gains[lo];
}

static int sc2235_set_gain(struct sc2235 *sc2235, u32 gain)
{
	const struct sc2235_gain *g = sc2235_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < 2; i++)
		cci_write(sc2235->regmap, sc2235_gain_regs[i], g->val[i], &ret);

	/* The vendor driver holds the register group while it retunes */
	cci_write(sc2235->regmap, SC2235_REG_GROUP_HOLD, 0x00, &ret);
	for (; i < ARRAY_SIZE(sc2235_gain_regs); i++)
		cci_write(sc2235->regmap, sc2235_gain_regs[i], g->val[i], &ret);
	cci_write(sc2235->regmap, SC2235_REG_GROUP_HOLD, 0x30, &ret);

	return ret;
}

static int sc2235_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc2235_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc2235_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc2235 *sc2235 = container_of(ctrl->handler, struct sc2235, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC2235_HEIGHT + ctrl->val - SC2235_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc2235->exposure,
					       sc2235->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc2235->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc2235->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc2235->regmap, SC2235_REG_EXPOSURE, ctrl->val << 4, &ret);
		/* The vendor driver switches 0x3314 with the exposure and keeps it in between */
		if (ctrl->val < 0x50)
			cci_write(sc2235->regmap, SC2235_REG_NOISE, 0x12, &ret);
		else if (ctrl->val > 0xa0)
			cci_write(sc2235->regmap, SC2235_REG_NOISE, 0x02, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc2235_set_gain(sc2235, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc2235->regmap, SC2235_REG_VTS,
			  SC2235_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc2235->regmap, SC2235_REG_FLIP,
				SC2235_FLIP_MIRROR | SC2235_FLIP_VFLIP,
				(sc2235->hflip->val ? SC2235_FLIP_MIRROR : 0) |
				(sc2235->vflip->val ? SC2235_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc2235->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc2235_ctrl_ops = {
	.try_ctrl = sc2235_try_ctrl,
	.s_ctrl = sc2235_set_ctrl,
};

static int sc2235_init_controls(struct sc2235 *sc2235)
{
	struct v4l2_ctrl_handler *hdl = &sc2235->ctrls;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC2235_PIXEL_RATE,
			  SC2235_PIXEL_RATE, 1, SC2235_PIXEL_RATE);

	sc2235->hblank = v4l2_ctrl_new_std(hdl, &sc2235_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC2235_HTS - SC2235_WIDTH,
					   SC2235_HTS - SC2235_WIDTH, 1,
					   SC2235_HTS - SC2235_WIDTH);
	if (sc2235->hblank)
		sc2235->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc2235->vblank = v4l2_ctrl_new_std(hdl, &sc2235_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC2235_VTS_MIN - SC2235_HEIGHT,
					   SC2235_VTS_MAX - SC2235_HEIGHT, 1,
					   SC2235_VTS_DEF - SC2235_HEIGHT);

	sc2235->exposure = v4l2_ctrl_new_std(hdl, &sc2235_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC2235_EXPOSURE_MIN,
					     SC2235_VTS_DEF -
					     SC2235_EXPOSURE_MARGIN, 1,
					     SC2235_VTS_DEF -
					     SC2235_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc2235_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC2235_GAIN_UNITY, SC2235_GAIN_MAX, 1,
			  SC2235_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc2235->hflip = v4l2_ctrl_new_std(hdl, &sc2235_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc2235->vflip = v4l2_ctrl_new_std(hdl, &sc2235_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc2235->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc2235->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc2235_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc2235->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc2235_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2235 *sc2235 = to_sc2235(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc2235->supplies),
				    sc2235->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc2235->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc2235->supplies),
				       sc2235->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc2235->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc2235->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc2235->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc2235->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc2235_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2235 *sc2235 = to_sc2235(sd);

	gpiod_set_value_cansleep(sc2235->reset_gpio, 1);
	gpiod_set_value_cansleep(sc2235->pwdn_gpio, 1);
	clk_disable_unprepare(sc2235->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc2235->supplies), sc2235->supplies);

	return 0;
}

static int sc2235_identify(struct sc2235 *sc2235)
{
	u64 id;
	int ret;

	ret = cci_read(sc2235->regmap, SC2235_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc2235->dev, ret, "failed to read chip id\n");

	if (id != SC2235_CHIP_ID)
		return dev_err_probe(sc2235->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc2235_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc2235 *sc2235 = to_sc2235(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc2235->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc2235->regmap, SC2235_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc2235->regmap, sc2235_1920x1080_regs,
				  ARRAY_SIZE(sc2235_1920x1080_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc2235->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc2235->regmap, SC2235_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc2235->dev);

	return ret;
}

static int sc2235_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc2235 *sc2235 = to_sc2235(sd);
	int ret;

	ret = cci_write(sc2235->regmap, SC2235_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc2235->dev);

	return ret;
}

static void sc2235_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC2235_WIDTH;
	fmt->height = SC2235_HEIGHT;
	fmt->code = SC2235_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc2235_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc2235_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC2235_WIDTH;
	crop->height = SC2235_HEIGHT;

	return 0;
}

static int sc2235_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc2235_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc2235_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC2235_MBUS_CODE;

	return 0;
}

static int sc2235_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC2235_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC2235_WIDTH;
	fse->max_width = SC2235_WIDTH;
	fse->min_height = SC2235_HEIGHT;
	fse->max_height = SC2235_HEIGHT;

	return 0;
}

static int sc2235_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC2235_WIDTH;
		sel->r.height = SC2235_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc2235_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc2235_pad_ops = {
	.enum_mbus_code = sc2235_enum_mbus_code,
	.enum_frame_size = sc2235_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc2235_set_fmt,
	.get_selection = sc2235_get_selection,
	.enable_streams = sc2235_enable_streams,
	.disable_streams = sc2235_disable_streams,
};

static const struct v4l2_subdev_ops sc2235_subdev_ops = {
	.video = &sc2235_video_ops,
	.pad = &sc2235_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc2235_internal_ops = {
	.init_state = sc2235_init_state,
};

static int sc2235_check_endpoint(struct sc2235 *sc2235)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc2235->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc2235->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc2235->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(sc2235->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int sc2235_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc2235 *sc2235;
	unsigned int i;
	int ret;

	sc2235 = devm_kzalloc(dev, sizeof(*sc2235), GFP_KERNEL);
	if (!sc2235)
		return -ENOMEM;

	sc2235->dev = dev;

	ret = sc2235_check_endpoint(sc2235);
	if (ret)
		return ret;

	sc2235->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc2235->regmap))
		return dev_err_probe(dev, PTR_ERR(sc2235->regmap),
				     "failed to init CCI\n");

	sc2235->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC2235_XCLK_FREQ);
	if (IS_ERR(sc2235->xclk))
		return dev_err_probe(dev, PTR_ERR(sc2235->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc2235_supply_names); i++)
		sc2235->supplies[i].supply = sc2235_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc2235->supplies),
				      sc2235->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc2235->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc2235->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2235->reset_gpio),
				     "failed to get reset gpio\n");

	sc2235->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc2235->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2235->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc2235->sd, client, &sc2235_subdev_ops);
	sc2235->sd.internal_ops = &sc2235_internal_ops;
	sc2235->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc2235->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc2235->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc2235->sd.entity, 1, &sc2235->pad);
	if (ret)
		return ret;

	ret = sc2235_init_controls(sc2235);
	if (ret)
		goto err_entity;

	sc2235->sd.state_lock = sc2235->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc2235->sd);
	if (ret)
		goto err_ctrls;

	ret = sc2235_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc2235_identify(sc2235);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc2235->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc2235_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc2235->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc2235->ctrls);
err_entity:
	media_entity_cleanup(&sc2235->sd.entity);

	return ret;
}

static void sc2235_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc2235 *sc2235 = to_sc2235(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc2235->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc2235_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc2235_pm_ops, sc2235_power_off,
				 sc2235_power_on, NULL);

static const struct of_device_id sc2235_of_match[] = {
	{ .compatible = "smartsens,sc2235" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc2235_of_match);

static struct i2c_driver sc2235_driver = {
	.driver = {
		.name = "sc2235",
		.of_match_table = sc2235_of_match,
		.pm = pm_ptr(&sc2235_pm_ops),
	},
	.probe = sc2235_probe,
	.remove = sc2235_remove,
};
module_i2c_driver(sc2235_driver);

MODULE_DESCRIPTION("SmartSens SC2235 image sensor driver");
MODULE_LICENSE("GPL");
