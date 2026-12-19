// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC301IOT 2048x1536 RAW10 MIPI CSI-2 image sensor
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

#define SC301IOT_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC301IOT_REG_STREAM		CCI_REG8(0x0100)
#define SC301IOT_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC301IOT_CHIP_ID			0xcc40
#define SC301IOT_REG_VTS			CCI_REG16(0x320e)
#define SC301IOT_REG_FLIP			CCI_REG8(0x3221)
#define SC301IOT_FLIP_MIRROR		GENMASK(2, 1)
#define SC301IOT_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC301IOT_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC301IOT_WIDTH			2048
#define SC301IOT_HEIGHT			1536
#define SC301IOT_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC301IOT_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 540 Mbit/s carry 108.0 Mpixel/s of RAW10 */
#define SC301IOT_LINK_FREQ		270000000
#define SC301IOT_PIXEL_RATE		108000000
#define SC301IOT_HTS			2250
/* The vendor sequence leaves 1920 lines of 2250 pixel clocks (25 fps); 1600 is 30 fps */
#define SC301IOT_VTS_MIN			1600
#define SC301IOT_VTS_DEF			1920
#define SC301IOT_VTS_MAX			0xffff
#define SC301IOT_EXPOSURE_MIN		2
#define SC301IOT_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers (0x3e09, 0x3e07).
 */
#define SC301IOT_GAIN_UNITY		1024
#define SC301IOT_GAIN_MAX			50616

struct sc301iot_gain {
	u32 gain;
	u8 val[2];
};

static const u32 sc301iot_gain_regs[] = { CCI_REG8(0x3e09), CCI_REG8(0x3e07) };

static const struct sc301iot_gain sc301iot_gains[] = {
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
	{ 1607, { 0x40, 0x80 } },
	{ 1657, { 0x40, 0x84 } },
	{ 1708, { 0x40, 0x88 } },
	{ 1757, { 0x40, 0x8c } },
	{ 1807, { 0x40, 0x90 } },
	{ 1858, { 0x40, 0x94 } },
	{ 1909, { 0x40, 0x98 } },
	{ 1959, { 0x40, 0x9c } },
	{ 2008, { 0x40, 0xa0 } },
	{ 2058, { 0x40, 0xa4 } },
	{ 2109, { 0x40, 0xa8 } },
	{ 2159, { 0x40, 0xac } },
	{ 2209, { 0x40, 0xb0 } },
	{ 2259, { 0x40, 0xb4 } },
	{ 2310, { 0x40, 0xb8 } },
	{ 2359, { 0x40, 0xbc } },
	{ 2409, { 0x40, 0xc0 } },
	{ 2460, { 0x40, 0xc4 } },
	{ 2511, { 0x40, 0xc8 } },
	{ 2560, { 0x40, 0xcc } },
	{ 2610, { 0x40, 0xd0 } },
	{ 2660, { 0x40, 0xd4 } },
	{ 2712, { 0x40, 0xd8 } },
	{ 2762, { 0x40, 0xdc } },
	{ 2811, { 0x40, 0xe0 } },
	{ 2861, { 0x40, 0xe4 } },
	{ 2912, { 0x40, 0xe8 } },
	{ 2962, { 0x40, 0xec } },
	{ 3012, { 0x40, 0xf0 } },
	{ 3062, { 0x40, 0xf4 } },
	{ 3113, { 0x40, 0xf8 } },
	{ 3163, { 0x40, 0xfc } },
	{ 3213, { 0x48, 0x80 } },
	{ 3313, { 0x48, 0x84 } },
	{ 3416, { 0x48, 0x88 } },
	{ 3515, { 0x48, 0x8c } },
	{ 3615, { 0x48, 0x90 } },
	{ 3715, { 0x48, 0x94 } },
	{ 3817, { 0x48, 0x98 } },
	{ 3917, { 0x48, 0x9c } },
	{ 4017, { 0x48, 0xa0 } },
	{ 4116, { 0x48, 0xa4 } },
	{ 4219, { 0x48, 0xa8 } },
	{ 4318, { 0x48, 0xac } },
	{ 4419, { 0x48, 0xb0 } },
	{ 4518, { 0x48, 0xb4 } },
	{ 4620, { 0x48, 0xb8 } },
	{ 4721, { 0x48, 0xbc } },
	{ 4820, { 0x48, 0xc0 } },
	{ 4919, { 0x48, 0xc4 } },
	{ 5023, { 0x48, 0xc8 } },
	{ 5122, { 0x48, 0xcc } },
	{ 5221, { 0x48, 0xd0 } },
	{ 5322, { 0x48, 0xd4 } },
	{ 5424, { 0x48, 0xd8 } },
	{ 5523, { 0x48, 0xdc } },
	{ 5623, { 0x48, 0xe0 } },
	{ 5723, { 0x48, 0xe4 } },
	{ 5825, { 0x48, 0xe8 } },
	{ 5925, { 0x48, 0xec } },
	{ 6025, { 0x48, 0xf0 } },
	{ 6125, { 0x48, 0xf4 } },
	{ 6227, { 0x48, 0xf8 } },
	{ 6327, { 0x48, 0xfc } },
	{ 6427, { 0x49, 0x80 } },
	{ 6626, { 0x49, 0x84 } },
	{ 6831, { 0x49, 0x88 } },
	{ 7031, { 0x49, 0x8c } },
	{ 7230, { 0x49, 0x90 } },
	{ 7429, { 0x49, 0x94 } },
	{ 7635, { 0x49, 0x98 } },
	{ 7834, { 0x49, 0x9c } },
	{ 8033, { 0x49, 0xa0 } },
	{ 8233, { 0x49, 0xa4 } },
	{ 8438, { 0x49, 0xa8 } },
	{ 8637, { 0x49, 0xac } },
	{ 8837, { 0x49, 0xb0 } },
	{ 9036, { 0x49, 0xb4 } },
	{ 9242, { 0x49, 0xb8 } },
	{ 9440, { 0x49, 0xbc } },
	{ 9640, { 0x49, 0xc0 } },
	{ 9840, { 0x49, 0xc4 } },
	{ 10044, { 0x49, 0xc8 } },
	{ 10244, { 0x49, 0xcc } },
	{ 10443, { 0x49, 0xd0 } },
	{ 10642, { 0x49, 0xd4 } },
	{ 10848, { 0x49, 0xd8 } },
	{ 11047, { 0x49, 0xdc } },
	{ 11247, { 0x49, 0xe0 } },
	{ 11446, { 0x49, 0xe4 } },
	{ 11651, { 0x49, 0xe8 } },
	{ 11851, { 0x49, 0xec } },
	{ 12049, { 0x49, 0xf0 } },
	{ 12249, { 0x49, 0xf4 } },
	{ 12455, { 0x49, 0xf8 } },
	{ 12653, { 0x49, 0xfc } },
	{ 12853, { 0x4b, 0x80 } },
	{ 13251, { 0x4b, 0x84 } },
	{ 13663, { 0x4b, 0x88 } },
	{ 14062, { 0x4b, 0x8c } },
	{ 14460, { 0x4b, 0x90 } },
	{ 14858, { 0x4b, 0x94 } },
	{ 15270, { 0x4b, 0x98 } },
	{ 15668, { 0x4b, 0x9c } },
	{ 16067, { 0x4b, 0xa0 } },
	{ 16465, { 0x4b, 0xa4 } },
	{ 16876, { 0x4b, 0xa8 } },
	{ 17275, { 0x4b, 0xac } },
	{ 17673, { 0x4b, 0xb0 } },
	{ 18071, { 0x4b, 0xb4 } },
	{ 18483, { 0x4b, 0xb8 } },
	{ 18881, { 0x4b, 0xbc } },
	{ 19280, { 0x4b, 0xc0 } },
	{ 19678, { 0x4b, 0xc4 } },
	{ 20090, { 0x4b, 0xc8 } },
	{ 20488, { 0x4b, 0xcc } },
	{ 20886, { 0x4b, 0xd0 } },
	{ 21285, { 0x4b, 0xd4 } },
	{ 21696, { 0x4b, 0xd8 } },
	{ 22095, { 0x4b, 0xdc } },
	{ 22493, { 0x4b, 0xe0 } },
	{ 22891, { 0x4b, 0xe4 } },
	{ 23303, { 0x4b, 0xe8 } },
	{ 23701, { 0x4b, 0xec } },
	{ 24100, { 0x4b, 0xf0 } },
	{ 24498, { 0x4b, 0xf4 } },
	{ 24910, { 0x4b, 0xf8 } },
	{ 25308, { 0x4b, 0xfc } },
	{ 25706, { 0x4f, 0x80 } },
	{ 26503, { 0x4f, 0x84 } },
	{ 27326, { 0x4f, 0x88 } },
	{ 28123, { 0x4f, 0x8c } },
	{ 28920, { 0x4f, 0x90 } },
	{ 29716, { 0x4f, 0x94 } },
	{ 30540, { 0x4f, 0x98 } },
	{ 31336, { 0x4f, 0x9c } },
	{ 32133, { 0x4f, 0xa0 } },
	{ 32930, { 0x4f, 0xa4 } },
	{ 33753, { 0x4f, 0xa8 } },
	{ 34550, { 0x4f, 0xac } },
	{ 35346, { 0x4f, 0xb0 } },
	{ 36143, { 0x4f, 0xb4 } },
	{ 36966, { 0x4f, 0xb8 } },
	{ 37763, { 0x4f, 0xbc } },
	{ 38560, { 0x4f, 0xc0 } },
	{ 39356, { 0x4f, 0xc4 } },
	{ 40180, { 0x4f, 0xc8 } },
	{ 40976, { 0x4f, 0xcc } },
	{ 41773, { 0x4f, 0xd0 } },
	{ 42570, { 0x4f, 0xd4 } },
	{ 43393, { 0x4f, 0xd8 } },
	{ 44189, { 0x4f, 0xdc } },
	{ 44986, { 0x4f, 0xe0 } },
	{ 45783, { 0x4f, 0xe4 } },
	{ 46606, { 0x4f, 0xe8 } },
	{ 47403, { 0x4f, 0xec } },
	{ 48200, { 0x4f, 0xf0 } },
	{ 48996, { 0x4f, 0xf4 } },
	{ 49819, { 0x4f, 0xf8 } },
	{ 50616, { 0x4f, 0xfc } },
};

/* 2 lanes, 24 MHz xclk, 540 Mbit/s per lane, 108.0 MHz pixel clock */
static const struct cci_reg_sequence sc301iot_2048x1536_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x301c), 0x78 },
	{ CCI_REG8(0x301f), 0x05 },
	{ CCI_REG8(0x30b8), 0x44 },
	{ CCI_REG8(0x3208), 0x08 },
	{ CCI_REG8(0x3209), 0x00 },
	{ CCI_REG8(0x320a), 0x06 },
	{ CCI_REG8(0x320b), 0x00 },
	{ CCI_REG8(0x320c), 0x04 },
	{ CCI_REG8(0x320d), 0x65 },
	{ CCI_REG8(0x320e), 0x07 },
	{ CCI_REG8(0x320f), 0x80 },
	{ CCI_REG8(0x3214), 0x11 },
	{ CCI_REG8(0x3215), 0x11 },
	{ CCI_REG8(0x3223), 0xc0 },
	{ CCI_REG8(0x3253), 0x0c },
	{ CCI_REG8(0x3274), 0x09 },
	{ CCI_REG8(0x3301), 0x08 },
	{ CCI_REG8(0x3306), 0x58 },
	{ CCI_REG8(0x3308), 0x08 },
	{ CCI_REG8(0x330a), 0x00 },
	{ CCI_REG8(0x330b), 0xe0 },
	{ CCI_REG8(0x330e), 0x10 },
	{ CCI_REG8(0x3314), 0x14 },
	{ CCI_REG8(0x331e), 0x55 },
	{ CCI_REG8(0x331f), 0x7d },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3334), 0x40 },
	{ CCI_REG8(0x335e), 0x06 },
	{ CCI_REG8(0x335f), 0x08 },
	{ CCI_REG8(0x3364), 0x5e },
	{ CCI_REG8(0x337c), 0x02 },
	{ CCI_REG8(0x337d), 0x0a },
	{ CCI_REG8(0x3390), 0x01 },
	{ CCI_REG8(0x3391), 0x03 },
	{ CCI_REG8(0x3392), 0x07 },
	{ CCI_REG8(0x3393), 0x08 },
	{ CCI_REG8(0x3394), 0x08 },
	{ CCI_REG8(0x3395), 0x08 },
	{ CCI_REG8(0x3396), 0x08 },
	{ CCI_REG8(0x3397), 0x09 },
	{ CCI_REG8(0x3398), 0x1f },
	{ CCI_REG8(0x3399), 0x08 },
	{ CCI_REG8(0x339a), 0x0a },
	{ CCI_REG8(0x339b), 0x40 },
	{ CCI_REG8(0x339c), 0x88 },
	{ CCI_REG8(0x33a2), 0x04 },
	{ CCI_REG8(0x33ad), 0x0c },
	{ CCI_REG8(0x33b1), 0x80 },
	{ CCI_REG8(0x33b3), 0x30 },
	{ CCI_REG8(0x33f9), 0x68 },
	{ CCI_REG8(0x33fb), 0x80 },
	{ CCI_REG8(0x33fc), 0x48 },
	{ CCI_REG8(0x33fd), 0x5f },
	{ CCI_REG8(0x349f), 0x03 },
	{ CCI_REG8(0x34a6), 0x48 },
	{ CCI_REG8(0x34a7), 0x5f },
	{ CCI_REG8(0x34a8), 0x30 },
	{ CCI_REG8(0x34a9), 0x30 },
	{ CCI_REG8(0x34aa), 0x00 },
	{ CCI_REG8(0x34ab), 0xf0 },
	{ CCI_REG8(0x34ac), 0x01 },
	{ CCI_REG8(0x34ad), 0x08 },
	{ CCI_REG8(0x34f8), 0x5f },
	{ CCI_REG8(0x34f9), 0x10 },
	{ CCI_REG8(0x3630), 0xf0 },
	{ CCI_REG8(0x3631), 0x85 },
	{ CCI_REG8(0x3632), 0x74 },
	{ CCI_REG8(0x3633), 0x22 },
	{ CCI_REG8(0x3637), 0x4d },
	{ CCI_REG8(0x3638), 0xcb },
	{ CCI_REG8(0x363a), 0x8b },
	{ CCI_REG8(0x363c), 0x08 },
	{ CCI_REG8(0x3640), 0x00 },
	{ CCI_REG8(0x3641), 0x38 },
	{ CCI_REG8(0x3670), 0x4e },
	{ CCI_REG8(0x3674), 0xc0 },
	{ CCI_REG8(0x3675), 0xb0 },
	{ CCI_REG8(0x3676), 0xa0 },
	{ CCI_REG8(0x3677), 0x83 },
	{ CCI_REG8(0x3678), 0x87 },
	{ CCI_REG8(0x3679), 0x8a },
	{ CCI_REG8(0x367c), 0x49 },
	{ CCI_REG8(0x367d), 0x4f },
	{ CCI_REG8(0x367e), 0x48 },
	{ CCI_REG8(0x367f), 0x4b },
	{ CCI_REG8(0x3690), 0x33 },
	{ CCI_REG8(0x3691), 0x33 },
	{ CCI_REG8(0x3692), 0x44 },
	{ CCI_REG8(0x3699), 0x8a },
	{ CCI_REG8(0x369a), 0xa1 },
	{ CCI_REG8(0x369b), 0xc2 },
	{ CCI_REG8(0x369c), 0x48 },
	{ CCI_REG8(0x369d), 0x4f },
	{ CCI_REG8(0x36a2), 0x4b },
	{ CCI_REG8(0x36a3), 0x4f },
	{ CCI_REG8(0x36ea), 0x09 },
	{ CCI_REG8(0x36eb), 0x0d },
	{ CCI_REG8(0x36ec), 0x1c },
	{ CCI_REG8(0x36ed), 0x25 },
	{ CCI_REG8(0x370f), 0x01 },
	{ CCI_REG8(0x3714), 0x80 },
	{ CCI_REG8(0x3722), 0x09 },
	{ CCI_REG8(0x3724), 0x41 },
	{ CCI_REG8(0x3725), 0xc1 },
	{ CCI_REG8(0x3728), 0x00 },
	{ CCI_REG8(0x3771), 0x09 },
	{ CCI_REG8(0x3772), 0x05 },
	{ CCI_REG8(0x3773), 0x05 },
	{ CCI_REG8(0x377a), 0x48 },
	{ CCI_REG8(0x377b), 0x49 },
	{ CCI_REG8(0x37fa), 0x06 },
	{ CCI_REG8(0x37fb), 0x33 },
	{ CCI_REG8(0x37fc), 0x11 },
	{ CCI_REG8(0x37fd), 0x38 },
	{ CCI_REG8(0x3905), 0x8d },
	{ CCI_REG8(0x391d), 0x08 },
	{ CCI_REG8(0x3922), 0x1a },
	{ CCI_REG8(0x3926), 0x21 },
	{ CCI_REG8(0x3933), 0x80 },
	{ CCI_REG8(0x3934), 0x0d },
	{ CCI_REG8(0x3937), 0x6a },
	{ CCI_REG8(0x3939), 0x00 },
	{ CCI_REG8(0x393a), 0x0e },
	{ CCI_REG8(0x39dc), 0x02 },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0x77 },
	{ CCI_REG8(0x3e02), 0x80 },
	{ CCI_REG8(0x3e03), 0x0b },
	{ CCI_REG8(0x3e1b), 0x2a },
	{ CCI_REG8(0x4407), 0x34 },
	{ CCI_REG8(0x440e), 0x02 },
	{ CCI_REG8(0x5001), 0x40 },
	{ CCI_REG8(0x5007), 0x80 },
	{ CCI_REG8(0x36e9), 0x24 },
	{ CCI_REG8(0x37f9), 0x24 },
};

static const s64 sc301iot_link_freqs[] = { SC301IOT_LINK_FREQ };

static const char * const sc301iot_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc301iot {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc301iot_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc301iot *to_sc301iot(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc301iot, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc301iot_gain *sc301iot_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc301iot_gains) - 1;

	gain = clamp(gain, SC301IOT_GAIN_UNITY, SC301IOT_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc301iot_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc301iot_gains[lo];
}

static int sc301iot_set_gain(struct sc301iot *sc301iot, u32 gain)
{
	const struct sc301iot_gain *g = sc301iot_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc301iot_gain_regs); i++)
		cci_write(sc301iot->regmap, sc301iot_gain_regs[i], g->val[i], &ret);

	return ret;
}

static int sc301iot_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc301iot_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc301iot_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc301iot *sc301iot = container_of(ctrl->handler, struct sc301iot, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC301IOT_HEIGHT + ctrl->val - SC301IOT_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc301iot->exposure,
					       sc301iot->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc301iot->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc301iot->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc301iot->regmap, SC301IOT_REG_EXPOSURE,
			  ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc301iot_set_gain(sc301iot, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc301iot->regmap, SC301IOT_REG_VTS,
			  SC301IOT_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc301iot->regmap, SC301IOT_REG_FLIP,
				SC301IOT_FLIP_MIRROR | SC301IOT_FLIP_VFLIP,
				(sc301iot->hflip->val ? SC301IOT_FLIP_MIRROR : 0) |
				(sc301iot->vflip->val ? SC301IOT_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc301iot->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc301iot_ctrl_ops = {
	.try_ctrl = sc301iot_try_ctrl,
	.s_ctrl = sc301iot_set_ctrl,
};

static int sc301iot_init_controls(struct sc301iot *sc301iot)
{
	struct v4l2_ctrl_handler *hdl = &sc301iot->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc301iot_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC301IOT_PIXEL_RATE,
			  SC301IOT_PIXEL_RATE, 1, SC301IOT_PIXEL_RATE);

	sc301iot->hblank = v4l2_ctrl_new_std(hdl, &sc301iot_ctrl_ops,
					     V4L2_CID_HBLANK,
					   SC301IOT_HTS - SC301IOT_WIDTH,
					   SC301IOT_HTS - SC301IOT_WIDTH, 1,
					   SC301IOT_HTS - SC301IOT_WIDTH);
	if (sc301iot->hblank)
		sc301iot->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc301iot->vblank = v4l2_ctrl_new_std(hdl, &sc301iot_ctrl_ops,
					     V4L2_CID_VBLANK,
					   SC301IOT_VTS_MIN - SC301IOT_HEIGHT,
					   SC301IOT_VTS_MAX - SC301IOT_HEIGHT, 1,
					   SC301IOT_VTS_DEF - SC301IOT_HEIGHT);

	sc301iot->exposure = v4l2_ctrl_new_std(hdl, &sc301iot_ctrl_ops,
					       V4L2_CID_EXPOSURE,
					     SC301IOT_EXPOSURE_MIN,
					     SC301IOT_VTS_DEF -
					     SC301IOT_EXPOSURE_MARGIN, 1,
					     SC301IOT_VTS_DEF -
					     SC301IOT_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc301iot_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC301IOT_GAIN_UNITY, SC301IOT_GAIN_MAX, 1,
			  SC301IOT_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc301iot->hflip = v4l2_ctrl_new_std(hdl, &sc301iot_ctrl_ops, V4L2_CID_HFLIP,
					    0, 1, 1, 0);
	sc301iot->vflip = v4l2_ctrl_new_std(hdl, &sc301iot_ctrl_ops, V4L2_CID_VFLIP,
					    0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc301iot->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc301iot->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc301iot_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc301iot->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc301iot_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc301iot *sc301iot = to_sc301iot(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc301iot->supplies),
				    sc301iot->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc301iot->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc301iot->supplies),
				       sc301iot->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc301iot->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc301iot->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc301iot->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc301iot->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc301iot_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc301iot *sc301iot = to_sc301iot(sd);

	gpiod_set_value_cansleep(sc301iot->reset_gpio, 1);
	gpiod_set_value_cansleep(sc301iot->pwdn_gpio, 1);
	clk_disable_unprepare(sc301iot->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc301iot->supplies), sc301iot->supplies);

	return 0;
}

static int sc301iot_identify(struct sc301iot *sc301iot)
{
	u64 id;
	int ret;

	ret = cci_read(sc301iot->regmap, SC301IOT_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc301iot->dev, ret, "failed to read chip id\n");

	if (id != SC301IOT_CHIP_ID)
		return dev_err_probe(sc301iot->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc301iot_enable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc301iot *sc301iot = to_sc301iot(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc301iot->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc301iot->regmap, SC301IOT_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc301iot->regmap, sc301iot_2048x1536_regs,
				  ARRAY_SIZE(sc301iot_2048x1536_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc301iot->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc301iot->regmap, SC301IOT_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc301iot->dev);

	return ret;
}

static int sc301iot_disable_streams(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc301iot *sc301iot = to_sc301iot(sd);
	int ret;

	ret = cci_write(sc301iot->regmap, SC301IOT_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc301iot->dev);

	return ret;
}

static void sc301iot_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC301IOT_WIDTH;
	fmt->height = SC301IOT_HEIGHT;
	fmt->code = SC301IOT_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc301iot_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc301iot_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC301IOT_WIDTH;
	crop->height = SC301IOT_HEIGHT;

	return 0;
}

static int sc301iot_set_fmt(struct v4l2_subdev *sd,
			    const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc301iot_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc301iot_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC301IOT_MBUS_CODE;

	return 0;
}

static int sc301iot_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC301IOT_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC301IOT_WIDTH;
	fse->max_width = SC301IOT_WIDTH;
	fse->min_height = SC301IOT_HEIGHT;
	fse->max_height = SC301IOT_HEIGHT;

	return 0;
}

static int sc301iot_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC301IOT_WIDTH;
		sel->r.height = SC301IOT_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc301iot_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc301iot_pad_ops = {
	.enum_mbus_code = sc301iot_enum_mbus_code,
	.enum_frame_size = sc301iot_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc301iot_set_fmt,
	.get_selection = sc301iot_get_selection,
	.enable_streams = sc301iot_enable_streams,
	.disable_streams = sc301iot_disable_streams,
};

static const struct v4l2_subdev_ops sc301iot_subdev_ops = {
	.video = &sc301iot_video_ops,
	.pad = &sc301iot_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc301iot_internal_ops = {
	.init_state = sc301iot_init_state,
};

static int sc301iot_check_endpoint(struct sc301iot *sc301iot)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc301iot->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc301iot->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc301iot->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc301iot->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC301IOT_LINK_FREQ)
		ret = dev_err_probe(sc301iot->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC301IOT_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc301iot_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc301iot *sc301iot;
	unsigned int i;
	int ret;

	sc301iot = devm_kzalloc(dev, sizeof(*sc301iot), GFP_KERNEL);
	if (!sc301iot)
		return -ENOMEM;

	sc301iot->dev = dev;

	ret = sc301iot_check_endpoint(sc301iot);
	if (ret)
		return ret;

	sc301iot->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc301iot->regmap))
		return dev_err_probe(dev, PTR_ERR(sc301iot->regmap),
				     "failed to init CCI\n");

	sc301iot->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
							 SC301IOT_XCLK_FREQ);
	if (IS_ERR(sc301iot->xclk))
		return dev_err_probe(dev, PTR_ERR(sc301iot->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc301iot_supply_names); i++)
		sc301iot->supplies[i].supply = sc301iot_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc301iot->supplies),
				      sc301iot->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc301iot->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc301iot->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc301iot->reset_gpio),
				     "failed to get reset gpio\n");

	sc301iot->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(sc301iot->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc301iot->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc301iot->sd, client, &sc301iot_subdev_ops);
	sc301iot->sd.internal_ops = &sc301iot_internal_ops;
	sc301iot->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc301iot->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc301iot->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc301iot->sd.entity, 1, &sc301iot->pad);
	if (ret)
		return ret;

	ret = sc301iot_init_controls(sc301iot);
	if (ret)
		goto err_entity;

	sc301iot->sd.state_lock = sc301iot->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc301iot->sd);
	if (ret)
		goto err_ctrls;

	ret = sc301iot_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc301iot_identify(sc301iot);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc301iot->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc301iot_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc301iot->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc301iot->ctrls);
err_entity:
	media_entity_cleanup(&sc301iot->sd.entity);

	return ret;
}

static void sc301iot_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc301iot *sc301iot = to_sc301iot(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc301iot->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc301iot_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc301iot_pm_ops, sc301iot_power_off,
				 sc301iot_power_on, NULL);

static const struct of_device_id sc301iot_of_match[] = {
	{ .compatible = "smartsens,sc301iot" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc301iot_of_match);

static struct i2c_driver sc301iot_driver = {
	.driver = {
		.name = "sc301iot",
		.of_match_table = sc301iot_of_match,
		.pm = pm_ptr(&sc301iot_pm_ops),
	},
	.probe = sc301iot_probe,
	.remove = sc301iot_remove,
};
module_i2c_driver(sc301iot_driver);

MODULE_DESCRIPTION("SmartSens SC301IOT image sensor driver");
MODULE_LICENSE("GPL");
