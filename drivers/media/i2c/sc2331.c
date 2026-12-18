// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC2331 1920x1080 RAW10 MIPI CSI-2 image sensor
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

#define SC2331_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC2331_REG_STREAM		CCI_REG8(0x0100)
#define SC2331_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC2331_CHIP_ID			0xcb5c
#define SC2331_REG_VTS			CCI_REG16(0x320e)
#define SC2331_REG_FLIP			CCI_REG8(0x3221)
#define SC2331_FLIP_MIRROR		GENMASK(2, 1)
#define SC2331_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in half lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC2331_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC2331_WIDTH			1920
#define SC2331_HEIGHT			1080
#define SC2331_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC2331_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 360 Mbit/s carry 72.0 Mpixel/s of RAW10 */
#define SC2331_LINK_FREQ		180000000
#define SC2331_PIXEL_RATE		72000000
#define SC2331_HTS			2124
/* 1130 lines of 2124 pixel clocks make 30 fps, the fastest the sensor mode runs */
#define SC2331_VTS_MIN			1130
#define SC2331_VTS_DEF			1130
#define SC2331_VTS_MAX			0xffff
#define SC2331_EXPOSURE_MIN		2
#define SC2331_EXPOSURE_MARGIN		7
/* The exposure is written shifted left by 5 into a 20 bit register */
#define SC2331_EXPOSURE_MAX		0x7fff

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the gain
 * registers (0x3e08, 0x3e07).
 */
#define SC2331_GAIN_UNITY		1024
#define SC2331_GAIN_MAX			32260

struct sc2331_gain {
	u32 gain;
	u8 val[2];
};

static const u32 sc2331_gain_regs[] = { CCI_REG8(0x3e08), CCI_REG8(0x3e07) };

static const struct sc2331_gain sc2331_gains[] = {
	{ 1024, { 0x00, 0x80 } },
	{ 1056, { 0x00, 0x84 } },
	{ 1089, { 0x00, 0x88 } },
	{ 1120, { 0x00, 0x8c } },
	{ 1152, { 0x00, 0x90 } },
	{ 1184, { 0x00, 0x94 } },
	{ 1216, { 0x00, 0x98 } },
	{ 1248, { 0x00, 0x9c } },
	{ 1280, { 0x00, 0xa0 } },
	{ 1312, { 0x00, 0xa4 } },
	{ 1344, { 0x00, 0xa8 } },
	{ 1376, { 0x00, 0xac } },
	{ 1408, { 0x00, 0xb0 } },
	{ 1440, { 0x00, 0xb4 } },
	{ 1473, { 0x00, 0xb8 } },
	{ 1504, { 0x00, 0xbc } },
	{ 1536, { 0x00, 0xc0 } },
	{ 1568, { 0x00, 0xc4 } },
	{ 1601, { 0x00, 0xc8 } },
	{ 1632, { 0x00, 0xcc } },
	{ 1664, { 0x00, 0xd0 } },
	{ 1696, { 0x00, 0xd4 } },
	{ 1729, { 0x00, 0xd8 } },
	{ 1760, { 0x00, 0xdc } },
	{ 1792, { 0x00, 0xe0 } },
	{ 1824, { 0x00, 0xe4 } },
	{ 1856, { 0x00, 0xe8 } },
	{ 1888, { 0x00, 0xec } },
	{ 1920, { 0x00, 0xf0 } },
	{ 1952, { 0x00, 0xf4 } },
	{ 1984, { 0x00, 0xf8 } },
	{ 2016, { 0x00, 0xfc } },
	{ 2048, { 0x08, 0x80 } },
	{ 2111, { 0x08, 0x84 } },
	{ 2177, { 0x08, 0x88 } },
	{ 2241, { 0x08, 0x8c } },
	{ 2304, { 0x08, 0x90 } },
	{ 2367, { 0x08, 0x94 } },
	{ 2433, { 0x08, 0x98 } },
	{ 2496, { 0x08, 0x9c } },
	{ 2560, { 0x08, 0xa0 } },
	{ 2623, { 0x08, 0xa4 } },
	{ 2689, { 0x08, 0xa8 } },
	{ 2753, { 0x08, 0xac } },
	{ 2816, { 0x08, 0xb0 } },
	{ 2879, { 0x08, 0xb4 } },
	{ 2945, { 0x08, 0xb8 } },
	{ 3008, { 0x08, 0xbc } },
	{ 3072, { 0x08, 0xc0 } },
	{ 3135, { 0x08, 0xc4 } },
	{ 3201, { 0x08, 0xc8 } },
	{ 3264, { 0x08, 0xcc } },
	{ 3328, { 0x08, 0xd0 } },
	{ 3391, { 0x08, 0xd4 } },
	{ 3457, { 0x08, 0xd8 } },
	{ 3520, { 0x08, 0xdc } },
	{ 3584, { 0x08, 0xe0 } },
	{ 3647, { 0x08, 0xe4 } },
	{ 3713, { 0x08, 0xe8 } },
	{ 3776, { 0x08, 0xec } },
	{ 3840, { 0x08, 0xf0 } },
	{ 3903, { 0x08, 0xf4 } },
	{ 3969, { 0x08, 0xf8 } },
	{ 4033, { 0x08, 0xfc } },
	{ 4096, { 0x09, 0x80 } },
	{ 4223, { 0x09, 0x84 } },
	{ 4354, { 0x09, 0x88 } },
	{ 4481, { 0x09, 0x8c } },
	{ 4608, { 0x09, 0x90 } },
	{ 4735, { 0x09, 0x94 } },
	{ 4866, { 0x09, 0x98 } },
	{ 4993, { 0x09, 0x9c } },
	{ 5120, { 0x09, 0xa0 } },
	{ 5247, { 0x09, 0xa4 } },
	{ 5378, { 0x09, 0xa8 } },
	{ 5505, { 0x09, 0xac } },
	{ 5632, { 0x09, 0xb0 } },
	{ 5759, { 0x09, 0xb4 } },
	{ 5890, { 0x09, 0xb8 } },
	{ 6017, { 0x09, 0xbc } },
	{ 6144, { 0x09, 0xc0 } },
	{ 6271, { 0x09, 0xc4 } },
	{ 6402, { 0x09, 0xc8 } },
	{ 6529, { 0x09, 0xcc } },
	{ 6656, { 0x09, 0xd0 } },
	{ 6783, { 0x09, 0xd4 } },
	{ 6914, { 0x09, 0xd8 } },
	{ 7041, { 0x09, 0xdc } },
	{ 7168, { 0x09, 0xe0 } },
	{ 7295, { 0x09, 0xe4 } },
	{ 7426, { 0x09, 0xe8 } },
	{ 7553, { 0x09, 0xec } },
	{ 7680, { 0x09, 0xf0 } },
	{ 7807, { 0x09, 0xf4 } },
	{ 7938, { 0x09, 0xf8 } },
	{ 8065, { 0x09, 0xfc } },
	{ 8192, { 0x0b, 0x80 } },
	{ 8446, { 0x0b, 0x84 } },
	{ 8708, { 0x0b, 0x88 } },
	{ 8962, { 0x0b, 0x8c } },
	{ 9216, { 0x0b, 0x90 } },
	{ 9470, { 0x0b, 0x94 } },
	{ 9732, { 0x0b, 0x98 } },
	{ 9986, { 0x0b, 0x9c } },
	{ 10240, { 0x0b, 0xa0 } },
	{ 10494, { 0x0b, 0xa4 } },
	{ 10756, { 0x0b, 0xa8 } },
	{ 11010, { 0x0b, 0xac } },
	{ 11264, { 0x0b, 0xb0 } },
	{ 11518, { 0x0b, 0xb4 } },
	{ 11780, { 0x0b, 0xb8 } },
	{ 12034, { 0x0b, 0xbc } },
	{ 12288, { 0x0b, 0xc0 } },
	{ 12542, { 0x0b, 0xc4 } },
	{ 12804, { 0x0b, 0xc8 } },
	{ 13058, { 0x0b, 0xcc } },
	{ 13312, { 0x0b, 0xd0 } },
	{ 13566, { 0x0b, 0xd4 } },
	{ 13828, { 0x0b, 0xd8 } },
	{ 14082, { 0x0b, 0xdc } },
	{ 14336, { 0x0b, 0xe0 } },
	{ 14590, { 0x0b, 0xe4 } },
	{ 14852, { 0x0b, 0xe8 } },
	{ 15106, { 0x0b, 0xec } },
	{ 15360, { 0x0b, 0xf0 } },
	{ 15614, { 0x0b, 0xf4 } },
	{ 15876, { 0x0b, 0xf8 } },
	{ 16130, { 0x0b, 0xfc } },
	{ 16384, { 0x0f, 0x80 } },
	{ 16892, { 0x0f, 0x84 } },
	{ 17416, { 0x0f, 0x88 } },
	{ 17924, { 0x0f, 0x8c } },
	{ 18432, { 0x0f, 0x90 } },
	{ 18940, { 0x0f, 0x94 } },
	{ 19464, { 0x0f, 0x98 } },
	{ 19972, { 0x0f, 0x9c } },
	{ 20480, { 0x0f, 0xa0 } },
	{ 20988, { 0x0f, 0xa4 } },
	{ 21512, { 0x0f, 0xa8 } },
	{ 22020, { 0x0f, 0xac } },
	{ 22528, { 0x0f, 0xb0 } },
	{ 23036, { 0x0f, 0xb4 } },
	{ 23560, { 0x0f, 0xb8 } },
	{ 24068, { 0x0f, 0xbc } },
	{ 24576, { 0x0f, 0xc0 } },
	{ 25084, { 0x0f, 0xc4 } },
	{ 25608, { 0x0f, 0xc8 } },
	{ 26116, { 0x0f, 0xcc } },
	{ 26624, { 0x0f, 0xd0 } },
	{ 27132, { 0x0f, 0xd4 } },
	{ 27656, { 0x0f, 0xd8 } },
	{ 28164, { 0x0f, 0xdc } },
	{ 28672, { 0x0f, 0xe0 } },
	{ 29180, { 0x0f, 0xe4 } },
	{ 29704, { 0x0f, 0xe8 } },
	{ 30212, { 0x0f, 0xec } },
	{ 30720, { 0x0f, 0xf0 } },
	{ 31228, { 0x0f, 0xf4 } },
	{ 31752, { 0x0f, 0xf8 } },
	{ 32260, { 0x0f, 0xfc } },
};

/* 2 lanes, 24 MHz xclk, 360 Mbit/s per lane, 72.0 MHz pixel clock */
static const struct cci_reg_sequence sc2331_1920x1080_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x301f), 0x08 },
	{ CCI_REG8(0x320c), 0x08 },
	{ CCI_REG8(0x320d), 0x4c },
	{ CCI_REG8(0x320e), 0x04 },
	{ CCI_REG8(0x320f), 0x6a },
	{ CCI_REG8(0x3258), 0x0e },
	{ CCI_REG8(0x3301), 0x06 },
	{ CCI_REG8(0x3302), 0x10 },
	{ CCI_REG8(0x3304), 0x68 },
	{ CCI_REG8(0x3306), 0x90 },
	{ CCI_REG8(0x3308), 0x18 },
	{ CCI_REG8(0x3309), 0x80 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0x48 },
	{ CCI_REG8(0x330d), 0x18 },
	{ CCI_REG8(0x331c), 0x02 },
	{ CCI_REG8(0x331e), 0x59 },
	{ CCI_REG8(0x331f), 0x71 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3334), 0x40 },
	{ CCI_REG8(0x3364), 0x56 },
	{ CCI_REG8(0x3390), 0x08 },
	{ CCI_REG8(0x3391), 0x09 },
	{ CCI_REG8(0x3392), 0x0b },
	{ CCI_REG8(0x3393), 0x0a },
	{ CCI_REG8(0x3394), 0x10 },
	{ CCI_REG8(0x3395), 0x18 },
	{ CCI_REG8(0x3396), 0x48 },
	{ CCI_REG8(0x3397), 0x49 },
	{ CCI_REG8(0x3398), 0x4b },
	{ CCI_REG8(0x3399), 0x06 },
	{ CCI_REG8(0x339a), 0x0a },
	{ CCI_REG8(0x339b), 0x10 },
	{ CCI_REG8(0x339c), 0x18 },
	{ CCI_REG8(0x33ad), 0x2c },
	{ CCI_REG8(0x33ae), 0x38 },
	{ CCI_REG8(0x33b3), 0x40 },
	{ CCI_REG8(0x349f), 0x02 },
	{ CCI_REG8(0x34a6), 0x09 },
	{ CCI_REG8(0x34a7), 0x0f },
	{ CCI_REG8(0x34a8), 0x30 },
	{ CCI_REG8(0x34a9), 0x28 },
	{ CCI_REG8(0x34f8), 0x5f },
	{ CCI_REG8(0x34f9), 0x28 },
	{ CCI_REG8(0x3630), 0xc6 },
	{ CCI_REG8(0x3633), 0x33 },
	{ CCI_REG8(0x3637), 0x6b },
	{ CCI_REG8(0x363c), 0xc1 },
	{ CCI_REG8(0x363e), 0xc2 },
	{ CCI_REG8(0x3670), 0x2e },
	{ CCI_REG8(0x3674), 0xc5 },
	{ CCI_REG8(0x3675), 0xc7 },
	{ CCI_REG8(0x3676), 0xcb },
	{ CCI_REG8(0x3677), 0x44 },
	{ CCI_REG8(0x3678), 0x48 },
	{ CCI_REG8(0x3679), 0x48 },
	{ CCI_REG8(0x367c), 0x08 },
	{ CCI_REG8(0x367d), 0x0b },
	{ CCI_REG8(0x367e), 0x0b },
	{ CCI_REG8(0x367f), 0x0f },
	{ CCI_REG8(0x3690), 0x33 },
	{ CCI_REG8(0x3691), 0x33 },
	{ CCI_REG8(0x3692), 0x33 },
	{ CCI_REG8(0x3693), 0x84 },
	{ CCI_REG8(0x3694), 0x85 },
	{ CCI_REG8(0x3695), 0x8d },
	{ CCI_REG8(0x3696), 0x9c },
	{ CCI_REG8(0x369c), 0x0b },
	{ CCI_REG8(0x369d), 0x0f },
	{ CCI_REG8(0x369e), 0x09 },
	{ CCI_REG8(0x369f), 0x0b },
	{ CCI_REG8(0x36a0), 0x0f },
	{ CCI_REG8(0x36ea), 0x0c },
	{ CCI_REG8(0x36eb), 0x0c },
	{ CCI_REG8(0x36ec), 0x1c },
	{ CCI_REG8(0x36ed), 0x28 },
	{ CCI_REG8(0x370f), 0x01 },
	{ CCI_REG8(0x3722), 0x05 },
	{ CCI_REG8(0x3724), 0x20 },
	{ CCI_REG8(0x3725), 0x91 },
	{ CCI_REG8(0x3771), 0x05 },
	{ CCI_REG8(0x3772), 0x05 },
	{ CCI_REG8(0x3773), 0x05 },
	{ CCI_REG8(0x377a), 0x0b },
	{ CCI_REG8(0x377b), 0x0f },
	{ CCI_REG8(0x37fa), 0x0c },
	{ CCI_REG8(0x37fb), 0x32 },
	{ CCI_REG8(0x37fc), 0x11 },
	{ CCI_REG8(0x37fd), 0x07 },
	{ CCI_REG8(0x3900), 0x19 },
	{ CCI_REG8(0x3905), 0xb8 },
	{ CCI_REG8(0x391b), 0x80 },
	{ CCI_REG8(0x391c), 0x04 },
	{ CCI_REG8(0x391d), 0x81 },
	{ CCI_REG8(0x3933), 0xc0 },
	{ CCI_REG8(0x3934), 0x08 },
	{ CCI_REG8(0x3940), 0x72 },
	{ CCI_REG8(0x3941), 0x00 },
	{ CCI_REG8(0x3942), 0x00 },
	{ CCI_REG8(0x3943), 0x09 },
	{ CCI_REG8(0x3946), 0x10 },
	{ CCI_REG8(0x3957), 0x86 },
	{ CCI_REG8(0x3e01), 0x8c },
	{ CCI_REG8(0x3e02), 0x70 },
	{ CCI_REG8(0x3e08), 0x00 },
	{ CCI_REG8(0x440e), 0x02 },
	{ CCI_REG8(0x4509), 0x28 },
	{ CCI_REG8(0x450d), 0x10 },
	{ CCI_REG8(0x4819), 0x05 },
	{ CCI_REG8(0x481b), 0x03 },
	{ CCI_REG8(0x481d), 0x0a },
	{ CCI_REG8(0x481f), 0x02 },
	{ CCI_REG8(0x4821), 0x08 },
	{ CCI_REG8(0x4823), 0x03 },
	{ CCI_REG8(0x4825), 0x02 },
	{ CCI_REG8(0x4827), 0x03 },
	{ CCI_REG8(0x4829), 0x04 },
	{ CCI_REG8(0x5780), 0x66 },
	{ CCI_REG8(0x578d), 0x40 },
	{ CCI_REG8(0x5799), 0x06 },
	{ CCI_REG8(0x36e9), 0x20 },
	{ CCI_REG8(0x37f9), 0x27 },
};

static const s64 sc2331_link_freqs[] = { SC2331_LINK_FREQ };

static const char * const sc2331_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc2331 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc2331_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc2331 *to_sc2331(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc2331, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc2331_gain *sc2331_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc2331_gains) - 1;

	gain = clamp(gain, SC2331_GAIN_UNITY, SC2331_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc2331_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc2331_gains[lo];
}

static int sc2331_set_gain(struct sc2331 *sc2331, u32 gain)
{
	const struct sc2331_gain *g = sc2331_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc2331_gain_regs); i++)
		cci_write(sc2331->regmap, sc2331_gain_regs[i], g->val[i], &ret);

	return ret;
}

static int sc2331_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc2331_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc2331_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc2331 *sc2331 = container_of(ctrl->handler, struct sc2331, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = min_t(s64, SC2331_EXPOSURE_MAX,
				    SC2331_HEIGHT + ctrl->val -
				    SC2331_EXPOSURE_MARGIN);

		ret = __v4l2_ctrl_modify_range(sc2331->exposure,
					       sc2331->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc2331->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc2331->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc2331->regmap, SC2331_REG_EXPOSURE,
			  ctrl->val << 5, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc2331_set_gain(sc2331, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc2331->regmap, SC2331_REG_VTS,
			  SC2331_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc2331->regmap, SC2331_REG_FLIP,
				SC2331_FLIP_MIRROR | SC2331_FLIP_VFLIP,
				(sc2331->hflip->val ? SC2331_FLIP_MIRROR : 0) |
				(sc2331->vflip->val ? SC2331_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc2331->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc2331_ctrl_ops = {
	.try_ctrl = sc2331_try_ctrl,
	.s_ctrl = sc2331_set_ctrl,
};

static int sc2331_init_controls(struct sc2331 *sc2331)
{
	struct v4l2_ctrl_handler *hdl = &sc2331->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc2331_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC2331_PIXEL_RATE,
			  SC2331_PIXEL_RATE, 1, SC2331_PIXEL_RATE);

	sc2331->hblank = v4l2_ctrl_new_std(hdl, &sc2331_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC2331_HTS - SC2331_WIDTH,
					   SC2331_HTS - SC2331_WIDTH, 1,
					   SC2331_HTS - SC2331_WIDTH);
	if (sc2331->hblank)
		sc2331->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc2331->vblank = v4l2_ctrl_new_std(hdl, &sc2331_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC2331_VTS_MIN - SC2331_HEIGHT,
					   SC2331_VTS_MAX - SC2331_HEIGHT, 1,
					   SC2331_VTS_DEF - SC2331_HEIGHT);

	sc2331->exposure = v4l2_ctrl_new_std(hdl, &sc2331_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC2331_EXPOSURE_MIN,
					     SC2331_VTS_DEF -
					     SC2331_EXPOSURE_MARGIN, 1,
					     SC2331_VTS_DEF -
					     SC2331_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc2331_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC2331_GAIN_UNITY, SC2331_GAIN_MAX, 1,
			  SC2331_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc2331->hflip = v4l2_ctrl_new_std(hdl, &sc2331_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc2331->vflip = v4l2_ctrl_new_std(hdl, &sc2331_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc2331->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc2331->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc2331_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc2331->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc2331_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2331 *sc2331 = to_sc2331(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc2331->supplies),
				    sc2331->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc2331->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc2331->supplies),
				       sc2331->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc2331->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc2331->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc2331->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc2331->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc2331_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2331 *sc2331 = to_sc2331(sd);

	gpiod_set_value_cansleep(sc2331->reset_gpio, 1);
	gpiod_set_value_cansleep(sc2331->pwdn_gpio, 1);
	clk_disable_unprepare(sc2331->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc2331->supplies), sc2331->supplies);

	return 0;
}

static int sc2331_identify(struct sc2331 *sc2331)
{
	u64 id;
	int ret;

	ret = cci_read(sc2331->regmap, SC2331_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc2331->dev, ret, "failed to read chip id\n");

	if (id != SC2331_CHIP_ID)
		return dev_err_probe(sc2331->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc2331_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc2331 *sc2331 = to_sc2331(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc2331->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc2331->regmap, SC2331_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc2331->regmap, sc2331_1920x1080_regs,
				  ARRAY_SIZE(sc2331_1920x1080_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc2331->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc2331->regmap, SC2331_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc2331->dev);

	return ret;
}

static int sc2331_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc2331 *sc2331 = to_sc2331(sd);
	int ret;

	ret = cci_write(sc2331->regmap, SC2331_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc2331->dev);

	return ret;
}

static void sc2331_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC2331_WIDTH;
	fmt->height = SC2331_HEIGHT;
	fmt->code = SC2331_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc2331_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc2331_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC2331_WIDTH;
	crop->height = SC2331_HEIGHT;

	return 0;
}

static int sc2331_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc2331_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc2331_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC2331_MBUS_CODE;

	return 0;
}

static int sc2331_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC2331_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC2331_WIDTH;
	fse->max_width = SC2331_WIDTH;
	fse->min_height = SC2331_HEIGHT;
	fse->max_height = SC2331_HEIGHT;

	return 0;
}

static int sc2331_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC2331_WIDTH;
		sel->r.height = SC2331_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc2331_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc2331_pad_ops = {
	.enum_mbus_code = sc2331_enum_mbus_code,
	.enum_frame_size = sc2331_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc2331_set_fmt,
	.get_selection = sc2331_get_selection,
	.enable_streams = sc2331_enable_streams,
	.disable_streams = sc2331_disable_streams,
};

static const struct v4l2_subdev_ops sc2331_subdev_ops = {
	.video = &sc2331_video_ops,
	.pad = &sc2331_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc2331_internal_ops = {
	.init_state = sc2331_init_state,
};

static int sc2331_check_endpoint(struct sc2331 *sc2331)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc2331->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc2331->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc2331->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc2331->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC2331_LINK_FREQ)
		ret = dev_err_probe(sc2331->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC2331_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc2331_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc2331 *sc2331;
	unsigned int i;
	int ret;

	sc2331 = devm_kzalloc(dev, sizeof(*sc2331), GFP_KERNEL);
	if (!sc2331)
		return -ENOMEM;

	sc2331->dev = dev;

	ret = sc2331_check_endpoint(sc2331);
	if (ret)
		return ret;

	sc2331->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc2331->regmap))
		return dev_err_probe(dev, PTR_ERR(sc2331->regmap),
				     "failed to init CCI\n");

	sc2331->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC2331_XCLK_FREQ);
	if (IS_ERR(sc2331->xclk))
		return dev_err_probe(dev, PTR_ERR(sc2331->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc2331_supply_names); i++)
		sc2331->supplies[i].supply = sc2331_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc2331->supplies),
				      sc2331->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc2331->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc2331->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2331->reset_gpio),
				     "failed to get reset gpio\n");

	sc2331->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc2331->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2331->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc2331->sd, client, &sc2331_subdev_ops);
	sc2331->sd.internal_ops = &sc2331_internal_ops;
	sc2331->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc2331->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc2331->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc2331->sd.entity, 1, &sc2331->pad);
	if (ret)
		return ret;

	ret = sc2331_init_controls(sc2331);
	if (ret)
		goto err_entity;

	sc2331->sd.state_lock = sc2331->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc2331->sd);
	if (ret)
		goto err_ctrls;

	ret = sc2331_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc2331_identify(sc2331);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc2331->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc2331_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc2331->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc2331->ctrls);
err_entity:
	media_entity_cleanup(&sc2331->sd.entity);

	return ret;
}

static void sc2331_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc2331 *sc2331 = to_sc2331(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc2331->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc2331_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc2331_pm_ops, sc2331_power_off,
				 sc2331_power_on, NULL);

static const struct of_device_id sc2331_of_match[] = {
	{ .compatible = "smartsens,sc2331" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc2331_of_match);

static struct i2c_driver sc2331_driver = {
	.driver = {
		.name = "sc2331",
		.of_match_table = sc2331_of_match,
		.pm = pm_ptr(&sc2331_pm_ops),
	},
	.probe = sc2331_probe,
	.remove = sc2331_remove,
};
module_i2c_driver(sc2331_driver);

MODULE_DESCRIPTION("SmartSens SC2331 image sensor driver");
MODULE_LICENSE("GPL");
