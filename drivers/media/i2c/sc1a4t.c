// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC1A4T 1280x720 RAW10 MIPI CSI-2 image sensor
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

#define SC1A4T_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC1A4T_REG_STREAM		CCI_REG8(0x0100)
#define SC1A4T_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC1A4T_CHIP_ID			0xda4d
#define SC1A4T_REG_VTS			CCI_REG16(0x320e)
#define SC1A4T_REG_FLIP			CCI_REG8(0x3221)
#define SC1A4T_FLIP_MIRROR		GENMASK(2, 1)
#define SC1A4T_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC1A4T_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC1A4T_WIDTH			1280
#define SC1A4T_HEIGHT			720
#define SC1A4T_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC1A4T_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* One lane at 720 Mbit/s carries 72.0 Mpixel/s of RAW10 */
#define SC1A4T_LINK_FREQ		360000000
#define SC1A4T_PIXEL_RATE		72000000
#define SC1A4T_HTS			1600
/* 1500 lines of 1600 pixel clocks make 30 fps; the vendor sequence leaves 3000 lines (15 fps) */
#define SC1A4T_VTS_MIN			1500
#define SC1A4T_VTS_DEF			1500
#define SC1A4T_VTS_MAX			0xffff
#define SC1A4T_EXPOSURE_MIN		2
#define SC1A4T_EXPOSURE_MARGIN		6

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the gain
 * registers (0x3e09, 0x3e07).
 */
#define SC1A4T_GAIN_UNITY		1024
#define SC1A4T_GAIN_MAX			64516

struct sc1a4t_gain {
	u32 gain;
	u8 val[2];
};

static const u32 sc1a4t_gain_regs[] = { CCI_REG8(0x3e09), CCI_REG8(0x3e07) };

static const struct sc1a4t_gain sc1a4t_gains[] = {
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
	{ 1472, { 0x00, 0xb8 } },
	{ 1504, { 0x00, 0xbc } },
	{ 1536, { 0x00, 0xc0 } },
	{ 1568, { 0x00, 0xc4 } },
	{ 1600, { 0x00, 0xc8 } },
	{ 1632, { 0x00, 0xcc } },
	{ 1664, { 0x00, 0xd0 } },
	{ 1696, { 0x00, 0xd4 } },
	{ 1728, { 0x00, 0xd8 } },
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
	{ 2240, { 0x08, 0x8c } },
	{ 2304, { 0x08, 0x90 } },
	{ 2367, { 0x08, 0x94 } },
	{ 2433, { 0x08, 0x98 } },
	{ 2496, { 0x08, 0x9c } },
	{ 2560, { 0x08, 0xa0 } },
	{ 2623, { 0x08, 0xa4 } },
	{ 2689, { 0x08, 0xa8 } },
	{ 2752, { 0x08, 0xac } },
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
	{ 4032, { 0x08, 0xfc } },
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
	{ 10493, { 0x0b, 0xa4 } },
	{ 10756, { 0x0b, 0xa8 } },
	{ 11010, { 0x0b, 0xac } },
	{ 11263, { 0x0b, 0xb0 } },
	{ 11517, { 0x0b, 0xb4 } },
	{ 11780, { 0x0b, 0xb8 } },
	{ 12034, { 0x0b, 0xbc } },
	{ 12287, { 0x0b, 0xc0 } },
	{ 12541, { 0x0b, 0xc4 } },
	{ 12804, { 0x0b, 0xc8 } },
	{ 13058, { 0x0b, 0xcc } },
	{ 13311, { 0x0b, 0xd0 } },
	{ 13565, { 0x0b, 0xd4 } },
	{ 13827, { 0x0b, 0xd8 } },
	{ 14081, { 0x0b, 0xdc } },
	{ 14335, { 0x0b, 0xe0 } },
	{ 14589, { 0x0b, 0xe4 } },
	{ 14851, { 0x0b, 0xe8 } },
	{ 15105, { 0x0b, 0xec } },
	{ 15359, { 0x0b, 0xf0 } },
	{ 15613, { 0x0b, 0xf4 } },
	{ 15875, { 0x0b, 0xf8 } },
	{ 16129, { 0x0b, 0xfc } },
	{ 16383, { 0x0f, 0x80 } },
	{ 16891, { 0x0f, 0x84 } },
	{ 17923, { 0x0f, 0x8c } },
	{ 18431, { 0x0f, 0x90 } },
	{ 18939, { 0x0f, 0x94 } },
	{ 19463, { 0x0f, 0x98 } },
	{ 19971, { 0x0f, 0x9c } },
	{ 20479, { 0x0f, 0xa0 } },
	{ 20987, { 0x0f, 0xa4 } },
	{ 21511, { 0x0f, 0xa8 } },
	{ 22019, { 0x0f, 0xac } },
	{ 22527, { 0x0f, 0xb0 } },
	{ 23035, { 0x0f, 0xb4 } },
	{ 23559, { 0x0f, 0xb8 } },
	{ 24067, { 0x0f, 0xbc } },
	{ 24575, { 0x0f, 0xc0 } },
	{ 25083, { 0x0f, 0xc4 } },
	{ 25607, { 0x0f, 0xc8 } },
	{ 26115, { 0x0f, 0xcc } },
	{ 26623, { 0x0f, 0xd0 } },
	{ 27130, { 0x0f, 0xd4 } },
	{ 27655, { 0x0f, 0xd8 } },
	{ 28163, { 0x0f, 0xdc } },
	{ 28671, { 0x0f, 0xe0 } },
	{ 29178, { 0x0f, 0xe4 } },
	{ 29702, { 0x0f, 0xe8 } },
	{ 30210, { 0x0f, 0xec } },
	{ 30718, { 0x0f, 0xf0 } },
	{ 31226, { 0x0f, 0xf4 } },
	{ 31750, { 0x0f, 0xf8 } },
	{ 32258, { 0x0f, 0xfc } },
	{ 32766, { 0x1f, 0x80 } },
	{ 33782, { 0x1f, 0x84 } },
	{ 34830, { 0x1f, 0x88 } },
	{ 35846, { 0x1f, 0x8c } },
	{ 36862, { 0x1f, 0x90 } },
	{ 37878, { 0x1f, 0x94 } },
	{ 38926, { 0x1f, 0x98 } },
	{ 39942, { 0x1f, 0x9c } },
	{ 40957, { 0x1f, 0xa0 } },
	{ 41973, { 0x1f, 0xa4 } },
	{ 43022, { 0x1f, 0xa8 } },
	{ 44037, { 0x1f, 0xac } },
	{ 45053, { 0x1f, 0xb0 } },
	{ 46069, { 0x1f, 0xb4 } },
	{ 47117, { 0x1f, 0xb8 } },
	{ 48133, { 0x1f, 0xbc } },
	{ 49149, { 0x1f, 0xc0 } },
	{ 50165, { 0x1f, 0xc4 } },
	{ 51213, { 0x1f, 0xc8 } },
	{ 52229, { 0x1f, 0xcc } },
	{ 53245, { 0x1f, 0xd0 } },
	{ 54260, { 0x1f, 0xd4 } },
	{ 55309, { 0x1f, 0xd8 } },
	{ 56325, { 0x1f, 0xdc } },
	{ 57340, { 0x1f, 0xe0 } },
	{ 58356, { 0x1f, 0xe4 } },
	{ 59404, { 0x1f, 0xe8 } },
	{ 60420, { 0x1f, 0xec } },
	{ 61436, { 0x1f, 0xf0 } },
	{ 62452, { 0x1f, 0xf4 } },
	{ 63500, { 0x1f, 0xf8 } },
	{ 64516, { 0x1f, 0xfc } },
};

/* 1 lane, 24 MHz xclk, 720 Mbit/s per lane, 72.0 MHz pixel clock */
static const struct cci_reg_sequence sc1a4t_1280x720_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x300a), 0x24 },
	{ CCI_REG8(0x301f), 0x32 },
	{ CCI_REG8(0x3032), 0xa0 },
	{ CCI_REG8(0x3106), 0x05 },
	{ CCI_REG8(0x320c), 0x06 },
	{ CCI_REG8(0x320d), 0x40 },
	{ CCI_REG8(0x320e), 0x0b },
	{ CCI_REG8(0x320f), 0xb8 },
	{ CCI_REG8(0x322e), 0x0b },
	{ CCI_REG8(0x322f), 0xb4 },
	{ CCI_REG8(0x3301), 0x0b },
	{ CCI_REG8(0x3303), 0x10 },
	{ CCI_REG8(0x3306), 0x50 },
	{ CCI_REG8(0x3308), 0x0a },
	{ CCI_REG8(0x330a), 0x00 },
	{ CCI_REG8(0x330b), 0xda },
	{ CCI_REG8(0x330e), 0x0a },
	{ CCI_REG8(0x331e), 0x61 },
	{ CCI_REG8(0x331f), 0xa1 },
	{ CCI_REG8(0x3320), 0x04 },
	{ CCI_REG8(0x3327), 0x08 },
	{ CCI_REG8(0x3329), 0x09 },
	{ CCI_REG8(0x3364), 0x1f },
	{ CCI_REG8(0x3390), 0x09 },
	{ CCI_REG8(0x3391), 0x0f },
	{ CCI_REG8(0x3392), 0x1f },
	{ CCI_REG8(0x3393), 0x30 },
	{ CCI_REG8(0x3394), 0xff },
	{ CCI_REG8(0x3395), 0xff },
	{ CCI_REG8(0x33ad), 0x10 },
	{ CCI_REG8(0x33b3), 0x40 },
	{ CCI_REG8(0x33f9), 0x50 },
	{ CCI_REG8(0x33fb), 0x80 },
	{ CCI_REG8(0x33fc), 0x09 },
	{ CCI_REG8(0x33fd), 0x0f },
	{ CCI_REG8(0x349f), 0x03 },
	{ CCI_REG8(0x34a6), 0x09 },
	{ CCI_REG8(0x34a7), 0x0f },
	{ CCI_REG8(0x34a8), 0x40 },
	{ CCI_REG8(0x34a9), 0x30 },
	{ CCI_REG8(0x34aa), 0x00 },
	{ CCI_REG8(0x34ab), 0xe8 },
	{ CCI_REG8(0x34ac), 0x01 },
	{ CCI_REG8(0x34ad), 0x0c },
	{ CCI_REG8(0x3630), 0xe2 },
	{ CCI_REG8(0x3632), 0x76 },
	{ CCI_REG8(0x3633), 0x33 },
	{ CCI_REG8(0x3639), 0xf4 },
	{ CCI_REG8(0x3641), 0x28 },
	{ CCI_REG8(0x3670), 0x09 },
	{ CCI_REG8(0x3674), 0xe2 },
	{ CCI_REG8(0x3675), 0xea },
	{ CCI_REG8(0x3676), 0xea },
	{ CCI_REG8(0x367c), 0x09 },
	{ CCI_REG8(0x367d), 0x0f },
	{ CCI_REG8(0x3690), 0x22 },
	{ CCI_REG8(0x3691), 0x22 },
	{ CCI_REG8(0x3692), 0x32 },
	{ CCI_REG8(0x3698), 0x88 },
	{ CCI_REG8(0x3699), 0x8f },
	{ CCI_REG8(0x369a), 0xa0 },
	{ CCI_REG8(0x369b), 0xd1 },
	{ CCI_REG8(0x369c), 0x09 },
	{ CCI_REG8(0x369d), 0x0f },
	{ CCI_REG8(0x36a2), 0x09 },
	{ CCI_REG8(0x36a3), 0x0b },
	{ CCI_REG8(0x36a4), 0x0f },
	{ CCI_REG8(0x36d0), 0x01 },
	{ CCI_REG8(0x36ea), 0x06 },
	{ CCI_REG8(0x36eb), 0x05 },
	{ CCI_REG8(0x36ec), 0x05 },
	{ CCI_REG8(0x36ed), 0x28 },
	{ CCI_REG8(0x370f), 0x01 },
	{ CCI_REG8(0x3722), 0x41 },
	{ CCI_REG8(0x3724), 0x41 },
	{ CCI_REG8(0x3725), 0xc1 },
	{ CCI_REG8(0x3727), 0x14 },
	{ CCI_REG8(0x3728), 0x00 },
	{ CCI_REG8(0x37b0), 0x21 },
	{ CCI_REG8(0x37b1), 0x21 },
	{ CCI_REG8(0x37b2), 0x37 },
	{ CCI_REG8(0x37b3), 0x09 },
	{ CCI_REG8(0x37b4), 0x0f },
	{ CCI_REG8(0x37fa), 0x0c },
	{ CCI_REG8(0x37fb), 0x31 },
	{ CCI_REG8(0x37fc), 0x01 },
	{ CCI_REG8(0x37fd), 0x17 },
	{ CCI_REG8(0x3903), 0x40 },
	{ CCI_REG8(0x3904), 0x04 },
	{ CCI_REG8(0x3905), 0x8d },
	{ CCI_REG8(0x3907), 0x00 },
	{ CCI_REG8(0x3908), 0x41 },
	{ CCI_REG8(0x391f), 0x41 },
	{ CCI_REG8(0x3933), 0x80 },
	{ CCI_REG8(0x3934), 0x0a },
	{ CCI_REG8(0x3935), 0x01 },
	{ CCI_REG8(0x3936), 0x55 },
	{ CCI_REG8(0x3937), 0x71 },
	{ CCI_REG8(0x3938), 0x72 },
	{ CCI_REG8(0x3939), 0x0f },
	{ CCI_REG8(0x393a), 0xef },
	{ CCI_REG8(0x393b), 0x0f },
	{ CCI_REG8(0x393c), 0xcd },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0xbb },
	{ CCI_REG8(0x3e02), 0x20 },
	{ CCI_REG8(0x440e), 0x02 },
	{ CCI_REG8(0x4509), 0x25 },
	{ CCI_REG8(0x450d), 0x28 },
	{ CCI_REG8(0x4819), 0x09 },
	{ CCI_REG8(0x481b), 0x05 },
	{ CCI_REG8(0x481d), 0x13 },
	{ CCI_REG8(0x481f), 0x04 },
	{ CCI_REG8(0x4821), 0x0a },
	{ CCI_REG8(0x4823), 0x05 },
	{ CCI_REG8(0x4825), 0x04 },
	{ CCI_REG8(0x4827), 0x05 },
	{ CCI_REG8(0x4829), 0x08 },
	{ CCI_REG8(0x5780), 0x66 },
	{ CCI_REG8(0x578d), 0x40 },
	{ CCI_REG8(0x36e9), 0x24 },
	{ CCI_REG8(0x37f9), 0x20 },
};

static const s64 sc1a4t_link_freqs[] = { SC1A4T_LINK_FREQ };

static const char * const sc1a4t_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc1a4t {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc1a4t_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc1a4t *to_sc1a4t(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc1a4t, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc1a4t_gain *sc1a4t_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc1a4t_gains) - 1;

	gain = clamp(gain, SC1A4T_GAIN_UNITY, SC1A4T_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc1a4t_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc1a4t_gains[lo];
}

static int sc1a4t_set_gain(struct sc1a4t *sc1a4t, u32 gain)
{
	const struct sc1a4t_gain *g = sc1a4t_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc1a4t_gain_regs); i++)
		cci_write(sc1a4t->regmap, sc1a4t_gain_regs[i], g->val[i], &ret);

	return ret;
}

static int sc1a4t_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc1a4t_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc1a4t_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc1a4t *sc1a4t = container_of(ctrl->handler, struct sc1a4t, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC1A4T_HEIGHT + ctrl->val - SC1A4T_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc1a4t->exposure,
					       sc1a4t->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc1a4t->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc1a4t->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc1a4t->regmap, SC1A4T_REG_EXPOSURE,
			  ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc1a4t_set_gain(sc1a4t, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc1a4t->regmap, SC1A4T_REG_VTS,
			  SC1A4T_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc1a4t->regmap, SC1A4T_REG_FLIP,
				SC1A4T_FLIP_MIRROR | SC1A4T_FLIP_VFLIP,
				(sc1a4t->hflip->val ? SC1A4T_FLIP_MIRROR : 0) |
				(sc1a4t->vflip->val ? SC1A4T_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc1a4t->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc1a4t_ctrl_ops = {
	.try_ctrl = sc1a4t_try_ctrl,
	.s_ctrl = sc1a4t_set_ctrl,
};

static int sc1a4t_init_controls(struct sc1a4t *sc1a4t)
{
	struct v4l2_ctrl_handler *hdl = &sc1a4t->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc1a4t_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC1A4T_PIXEL_RATE,
			  SC1A4T_PIXEL_RATE, 1, SC1A4T_PIXEL_RATE);

	sc1a4t->hblank = v4l2_ctrl_new_std(hdl, &sc1a4t_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC1A4T_HTS - SC1A4T_WIDTH,
					   SC1A4T_HTS - SC1A4T_WIDTH, 1,
					   SC1A4T_HTS - SC1A4T_WIDTH);
	if (sc1a4t->hblank)
		sc1a4t->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc1a4t->vblank = v4l2_ctrl_new_std(hdl, &sc1a4t_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC1A4T_VTS_MIN - SC1A4T_HEIGHT,
					   SC1A4T_VTS_MAX - SC1A4T_HEIGHT, 1,
					   SC1A4T_VTS_DEF - SC1A4T_HEIGHT);

	sc1a4t->exposure = v4l2_ctrl_new_std(hdl, &sc1a4t_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC1A4T_EXPOSURE_MIN,
					     SC1A4T_VTS_DEF -
					     SC1A4T_EXPOSURE_MARGIN, 1,
					     SC1A4T_VTS_DEF -
					     SC1A4T_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc1a4t_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC1A4T_GAIN_UNITY, SC1A4T_GAIN_MAX, 1,
			  SC1A4T_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc1a4t->hflip = v4l2_ctrl_new_std(hdl, &sc1a4t_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc1a4t->vflip = v4l2_ctrl_new_std(hdl, &sc1a4t_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc1a4t->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc1a4t->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc1a4t_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc1a4t->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc1a4t_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc1a4t *sc1a4t = to_sc1a4t(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc1a4t->supplies),
				    sc1a4t->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc1a4t->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc1a4t->supplies),
				       sc1a4t->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc1a4t->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc1a4t->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc1a4t->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc1a4t->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc1a4t_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc1a4t *sc1a4t = to_sc1a4t(sd);

	gpiod_set_value_cansleep(sc1a4t->reset_gpio, 1);
	gpiod_set_value_cansleep(sc1a4t->pwdn_gpio, 1);
	clk_disable_unprepare(sc1a4t->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc1a4t->supplies), sc1a4t->supplies);

	return 0;
}

static int sc1a4t_identify(struct sc1a4t *sc1a4t)
{
	u64 id;
	int ret;

	ret = cci_read(sc1a4t->regmap, SC1A4T_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc1a4t->dev, ret, "failed to read chip id\n");

	if (id != SC1A4T_CHIP_ID)
		return dev_err_probe(sc1a4t->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc1a4t_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc1a4t *sc1a4t = to_sc1a4t(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc1a4t->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc1a4t->regmap, SC1A4T_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc1a4t->regmap, sc1a4t_1280x720_regs,
				  ARRAY_SIZE(sc1a4t_1280x720_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc1a4t->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc1a4t->regmap, SC1A4T_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc1a4t->dev);

	return ret;
}

static int sc1a4t_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc1a4t *sc1a4t = to_sc1a4t(sd);
	int ret;

	ret = cci_write(sc1a4t->regmap, SC1A4T_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc1a4t->dev);

	return ret;
}

static void sc1a4t_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC1A4T_WIDTH;
	fmt->height = SC1A4T_HEIGHT;
	fmt->code = SC1A4T_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc1a4t_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc1a4t_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC1A4T_WIDTH;
	crop->height = SC1A4T_HEIGHT;

	return 0;
}

static int sc1a4t_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc1a4t_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc1a4t_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC1A4T_MBUS_CODE;

	return 0;
}

static int sc1a4t_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC1A4T_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC1A4T_WIDTH;
	fse->max_width = SC1A4T_WIDTH;
	fse->min_height = SC1A4T_HEIGHT;
	fse->max_height = SC1A4T_HEIGHT;

	return 0;
}

static int sc1a4t_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC1A4T_WIDTH;
		sel->r.height = SC1A4T_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc1a4t_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc1a4t_pad_ops = {
	.enum_mbus_code = sc1a4t_enum_mbus_code,
	.enum_frame_size = sc1a4t_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc1a4t_set_fmt,
	.get_selection = sc1a4t_get_selection,
	.enable_streams = sc1a4t_enable_streams,
	.disable_streams = sc1a4t_disable_streams,
};

static const struct v4l2_subdev_ops sc1a4t_subdev_ops = {
	.video = &sc1a4t_video_ops,
	.pad = &sc1a4t_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc1a4t_internal_ops = {
	.init_state = sc1a4t_init_state,
};

static int sc1a4t_check_endpoint(struct sc1a4t *sc1a4t)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc1a4t->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc1a4t->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc1a4t->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 1)
		ret = dev_err_probe(sc1a4t->dev, -EINVAL,
				    "only 1 data lane is supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC1A4T_LINK_FREQ)
		ret = dev_err_probe(sc1a4t->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC1A4T_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc1a4t_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc1a4t *sc1a4t;
	unsigned int i;
	int ret;

	sc1a4t = devm_kzalloc(dev, sizeof(*sc1a4t), GFP_KERNEL);
	if (!sc1a4t)
		return -ENOMEM;

	sc1a4t->dev = dev;

	ret = sc1a4t_check_endpoint(sc1a4t);
	if (ret)
		return ret;

	sc1a4t->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc1a4t->regmap))
		return dev_err_probe(dev, PTR_ERR(sc1a4t->regmap),
				     "failed to init CCI\n");

	sc1a4t->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC1A4T_XCLK_FREQ);
	if (IS_ERR(sc1a4t->xclk))
		return dev_err_probe(dev, PTR_ERR(sc1a4t->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc1a4t_supply_names); i++)
		sc1a4t->supplies[i].supply = sc1a4t_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc1a4t->supplies),
				      sc1a4t->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc1a4t->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc1a4t->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc1a4t->reset_gpio),
				     "failed to get reset gpio\n");

	sc1a4t->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc1a4t->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc1a4t->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc1a4t->sd, client, &sc1a4t_subdev_ops);
	sc1a4t->sd.internal_ops = &sc1a4t_internal_ops;
	sc1a4t->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc1a4t->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc1a4t->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc1a4t->sd.entity, 1, &sc1a4t->pad);
	if (ret)
		return ret;

	ret = sc1a4t_init_controls(sc1a4t);
	if (ret)
		goto err_entity;

	sc1a4t->sd.state_lock = sc1a4t->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc1a4t->sd);
	if (ret)
		goto err_ctrls;

	ret = sc1a4t_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc1a4t_identify(sc1a4t);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc1a4t->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc1a4t_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc1a4t->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc1a4t->ctrls);
err_entity:
	media_entity_cleanup(&sc1a4t->sd.entity);

	return ret;
}

static void sc1a4t_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc1a4t *sc1a4t = to_sc1a4t(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc1a4t->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc1a4t_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc1a4t_pm_ops, sc1a4t_power_off,
				 sc1a4t_power_on, NULL);

static const struct of_device_id sc1a4t_of_match[] = {
	{ .compatible = "smartsens,sc1a4t" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc1a4t_of_match);

static struct i2c_driver sc1a4t_driver = {
	.driver = {
		.name = "sc1a4t",
		.of_match_table = sc1a4t_of_match,
		.pm = pm_ptr(&sc1a4t_pm_ops),
	},
	.probe = sc1a4t_probe,
	.remove = sc1a4t_remove,
};
module_i2c_driver(sc1a4t_driver);

MODULE_DESCRIPTION("SmartSens SC1A4T image sensor driver");
MODULE_LICENSE("GPL");
