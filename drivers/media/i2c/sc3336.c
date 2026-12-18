// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC3336 2304x1296 RAW10 MIPI CSI-2 image sensor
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

#define SC3336_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC3336_REG_STREAM		CCI_REG8(0x0100)
#define SC3336_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC3336_CHIP_ID			0xcc41
#define SC3336_REG_VTS			CCI_REG16(0x320e)
#define SC3336_REG_FLIP			CCI_REG8(0x3221)
#define SC3336_FLIP_MIRROR		GENMASK(2, 1)
#define SC3336_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC3336_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC3336_WIDTH			2304
#define SC3336_HEIGHT			1296
#define SC3336_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC3336_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 510 Mbit/s carry 102.0 Mpixel/s of RAW10 */
#define SC3336_LINK_FREQ		255000000
#define SC3336_PIXEL_RATE		102000000
#define SC3336_HTS			2500
/*
 * 1360 lines of 2500 pixel clocks make 30 fps, the fastest the sensor mode
 * runs; the vendor sequence leaves 1632 (25 fps)
 */
#define SC3336_VTS_MIN			1360
#define SC3336_VTS_DEF			1632
#define SC3336_VTS_MAX			0xffff
#define SC3336_EXPOSURE_MIN		2
#define SC3336_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the gain
 * registers (0x3e09, 0x3e06, 0x3e07).
 */
#define SC3336_GAIN_UNITY		1024
#define SC3336_GAIN_MAX			99615

struct sc3336_gain {
	u32 gain;
	u8 val[3];
};

static const u32 sc3336_gain_regs[] = { CCI_REG8(0x3e09), CCI_REG8(0x3e06), CCI_REG8(0x3e07) };

static const struct sc3336_gain sc3336_gains[] = {
	{ 1024, { 0x00, 0x00, 0x80 } },
	{ 1056, { 0x00, 0x00, 0x84 } },
	{ 1088, { 0x00, 0x00, 0x88 } },
	{ 1120, { 0x00, 0x00, 0x8c } },
	{ 1152, { 0x00, 0x00, 0x90 } },
	{ 1184, { 0x00, 0x00, 0x94 } },
	{ 1216, { 0x00, 0x00, 0x98 } },
	{ 1248, { 0x00, 0x00, 0x9c } },
	{ 1280, { 0x00, 0x00, 0xa0 } },
	{ 1312, { 0x00, 0x00, 0xa4 } },
	{ 1344, { 0x00, 0x00, 0xa8 } },
	{ 1376, { 0x00, 0x00, 0xac } },
	{ 1408, { 0x00, 0x00, 0xb0 } },
	{ 1440, { 0x00, 0x00, 0xb4 } },
	{ 1472, { 0x00, 0x00, 0xb8 } },
	{ 1504, { 0x00, 0x00, 0xbc } },
	{ 1536, { 0x00, 0x00, 0xc0 } },
	{ 1556, { 0x40, 0x00, 0x80 } },
	{ 1605, { 0x40, 0x00, 0x84 } },
	{ 1654, { 0x40, 0x00, 0x88 } },
	{ 1702, { 0x40, 0x00, 0x8c } },
	{ 1751, { 0x40, 0x00, 0x90 } },
	{ 1800, { 0x40, 0x00, 0x94 } },
	{ 1848, { 0x40, 0x00, 0x98 } },
	{ 1897, { 0x40, 0x00, 0x9c } },
	{ 1946, { 0x40, 0x00, 0xa0 } },
	{ 1994, { 0x40, 0x00, 0xa4 } },
	{ 2043, { 0x40, 0x00, 0xa8 } },
	{ 2092, { 0x40, 0x00, 0xac } },
	{ 2140, { 0x40, 0x00, 0xb0 } },
	{ 2189, { 0x40, 0x00, 0xb4 } },
	{ 2237, { 0x40, 0x00, 0xb8 } },
	{ 2286, { 0x40, 0x00, 0xbc } },
	{ 2335, { 0x40, 0x00, 0xc0 } },
	{ 2383, { 0x40, 0x00, 0xc4 } },
	{ 2432, { 0x40, 0x00, 0xc8 } },
	{ 2481, { 0x40, 0x00, 0xcc } },
	{ 2529, { 0x40, 0x00, 0xd0 } },
	{ 2578, { 0x40, 0x00, 0xd4 } },
	{ 2627, { 0x40, 0x00, 0xd8 } },
	{ 2675, { 0x40, 0x00, 0xdc } },
	{ 2724, { 0x40, 0x00, 0xe0 } },
	{ 2772, { 0x40, 0x00, 0xe4 } },
	{ 2821, { 0x40, 0x00, 0xe8 } },
	{ 2870, { 0x40, 0x00, 0xec } },
	{ 2918, { 0x40, 0x00, 0xf0 } },
	{ 2967, { 0x40, 0x00, 0xf4 } },
	{ 3016, { 0x40, 0x00, 0xf8 } },
	{ 3064, { 0x40, 0x00, 0xfc } },
	{ 3113, { 0x48, 0x00, 0x80 } },
	{ 3210, { 0x48, 0x00, 0x84 } },
	{ 3308, { 0x48, 0x00, 0x88 } },
	{ 3405, { 0x48, 0x00, 0x8c } },
	{ 3502, { 0x48, 0x00, 0x90 } },
	{ 3599, { 0x48, 0x00, 0x94 } },
	{ 3697, { 0x48, 0x00, 0x98 } },
	{ 3794, { 0x48, 0x00, 0x9c } },
	{ 3891, { 0x48, 0x00, 0xa0 } },
	{ 3988, { 0x48, 0x00, 0xa4 } },
	{ 4086, { 0x48, 0x00, 0xa8 } },
	{ 4183, { 0x48, 0x00, 0xac } },
	{ 4280, { 0x48, 0x00, 0xb0 } },
	{ 4378, { 0x48, 0x00, 0xb4 } },
	{ 4475, { 0x48, 0x00, 0xb8 } },
	{ 4572, { 0x48, 0x00, 0xbc } },
	{ 4669, { 0x48, 0x00, 0xc0 } },
	{ 4767, { 0x48, 0x00, 0xc4 } },
	{ 4864, { 0x48, 0x00, 0xc8 } },
	{ 4961, { 0x48, 0x00, 0xcc } },
	{ 5059, { 0x48, 0x00, 0xd0 } },
	{ 5156, { 0x48, 0x00, 0xd4 } },
	{ 5253, { 0x48, 0x00, 0xd8 } },
	{ 5350, { 0x48, 0x00, 0xdc } },
	{ 5448, { 0x48, 0x00, 0xe0 } },
	{ 5545, { 0x48, 0x00, 0xe4 } },
	{ 5642, { 0x48, 0x00, 0xe8 } },
	{ 5740, { 0x48, 0x00, 0xec } },
	{ 5837, { 0x48, 0x00, 0xf0 } },
	{ 5934, { 0x48, 0x00, 0xf4 } },
	{ 6031, { 0x48, 0x00, 0xf8 } },
	{ 6129, { 0x48, 0x00, 0xfc } },
	{ 6226, { 0x49, 0x00, 0x80 } },
	{ 6420, { 0x49, 0x00, 0x84 } },
	{ 6615, { 0x49, 0x00, 0x88 } },
	{ 6810, { 0x49, 0x00, 0x8c } },
	{ 7004, { 0x49, 0x00, 0x90 } },
	{ 7199, { 0x49, 0x00, 0x94 } },
	{ 7393, { 0x49, 0x00, 0x98 } },
	{ 7588, { 0x49, 0x00, 0x9c } },
	{ 7782, { 0x49, 0x00, 0xa0 } },
	{ 7977, { 0x49, 0x00, 0xa4 } },
	{ 8172, { 0x49, 0x00, 0xa8 } },
	{ 8366, { 0x49, 0x00, 0xac } },
	{ 8561, { 0x49, 0x00, 0xb0 } },
	{ 8755, { 0x49, 0x00, 0xb4 } },
	{ 8950, { 0x49, 0x00, 0xb8 } },
	{ 9144, { 0x49, 0x00, 0xbc } },
	{ 9339, { 0x49, 0x00, 0xc0 } },
	{ 9533, { 0x49, 0x00, 0xc4 } },
	{ 9728, { 0x49, 0x00, 0xc8 } },
	{ 9923, { 0x49, 0x00, 0xcc } },
	{ 10117, { 0x49, 0x00, 0xd0 } },
	{ 10312, { 0x49, 0x00, 0xd4 } },
	{ 10506, { 0x49, 0x00, 0xd8 } },
	{ 10701, { 0x49, 0x00, 0xdc } },
	{ 10895, { 0x49, 0x00, 0xe0 } },
	{ 11090, { 0x49, 0x00, 0xe4 } },
	{ 11284, { 0x49, 0x00, 0xe8 } },
	{ 11479, { 0x49, 0x00, 0xec } },
	{ 11674, { 0x49, 0x00, 0xf0 } },
	{ 11868, { 0x49, 0x00, 0xf4 } },
	{ 12063, { 0x49, 0x00, 0xf8 } },
	{ 12257, { 0x49, 0x00, 0xfc } },
	{ 12452, { 0x4b, 0x00, 0x80 } },
	{ 12841, { 0x4b, 0x00, 0x84 } },
	{ 13230, { 0x4b, 0x00, 0x88 } },
	{ 13619, { 0x4b, 0x00, 0x8c } },
	{ 14008, { 0x4b, 0x00, 0x90 } },
	{ 14397, { 0x4b, 0x00, 0x94 } },
	{ 14787, { 0x4b, 0x00, 0x98 } },
	{ 15176, { 0x4b, 0x00, 0x9c } },
	{ 15565, { 0x4b, 0x00, 0xa0 } },
	{ 15954, { 0x4b, 0x00, 0xa4 } },
	{ 16343, { 0x4b, 0x00, 0xa8 } },
	{ 16732, { 0x4b, 0x00, 0xac } },
	{ 17121, { 0x4b, 0x00, 0xb0 } },
	{ 17510, { 0x4b, 0x00, 0xb4 } },
	{ 17900, { 0x4b, 0x00, 0xb8 } },
	{ 18289, { 0x4b, 0x00, 0xbc } },
	{ 18678, { 0x4b, 0x00, 0xc0 } },
	{ 19067, { 0x4b, 0x00, 0xc4 } },
	{ 19456, { 0x4b, 0x00, 0xc8 } },
	{ 19845, { 0x4b, 0x00, 0xcc } },
	{ 20234, { 0x4b, 0x00, 0xd0 } },
	{ 20623, { 0x4b, 0x00, 0xd4 } },
	{ 21012, { 0x4b, 0x00, 0xd8 } },
	{ 21402, { 0x4b, 0x00, 0xdc } },
	{ 21791, { 0x4b, 0x00, 0xe0 } },
	{ 22180, { 0x4b, 0x00, 0xe4 } },
	{ 22569, { 0x4b, 0x00, 0xe8 } },
	{ 22958, { 0x4b, 0x00, 0xec } },
	{ 23347, { 0x4b, 0x00, 0xf0 } },
	{ 23736, { 0x4b, 0x00, 0xf4 } },
	{ 24125, { 0x4b, 0x00, 0xf8 } },
	{ 24515, { 0x4b, 0x00, 0xfc } },
	{ 24904, { 0x4f, 0x00, 0x80 } },
	{ 25682, { 0x4f, 0x00, 0x84 } },
	{ 26460, { 0x4f, 0x00, 0x88 } },
	{ 27238, { 0x4f, 0x00, 0x8c } },
	{ 28017, { 0x4f, 0x00, 0x90 } },
	{ 28795, { 0x4f, 0x00, 0x94 } },
	{ 29573, { 0x4f, 0x00, 0x98 } },
	{ 30351, { 0x4f, 0x00, 0x9c } },
	{ 31130, { 0x4f, 0x00, 0xa0 } },
	{ 31908, { 0x4f, 0x00, 0xa4 } },
	{ 32686, { 0x4f, 0x00, 0xa8 } },
	{ 33464, { 0x4f, 0x00, 0xac } },
	{ 34243, { 0x4f, 0x00, 0xb0 } },
	{ 35021, { 0x4f, 0x00, 0xb4 } },
	{ 35799, { 0x4f, 0x00, 0xb8 } },
	{ 36577, { 0x4f, 0x00, 0xbc } },
	{ 37356, { 0x4f, 0x00, 0xc0 } },
	{ 38134, { 0x4f, 0x00, 0xc4 } },
	{ 38912, { 0x4f, 0x00, 0xc8 } },
	{ 39690, { 0x4f, 0x00, 0xcc } },
	{ 40468, { 0x4f, 0x00, 0xd0 } },
	{ 41247, { 0x4f, 0x00, 0xd4 } },
	{ 42025, { 0x4f, 0x00, 0xd8 } },
	{ 42803, { 0x4f, 0x00, 0xdc } },
	{ 43581, { 0x4f, 0x00, 0xe0 } },
	{ 44360, { 0x4f, 0x00, 0xe4 } },
	{ 45138, { 0x4f, 0x00, 0xe8 } },
	{ 45916, { 0x4f, 0x00, 0xec } },
	{ 46694, { 0x4f, 0x00, 0xf0 } },
	{ 47473, { 0x4f, 0x00, 0xf4 } },
	{ 48251, { 0x4f, 0x00, 0xf8 } },
	{ 49029, { 0x4f, 0x00, 0xfc } },
	{ 49807, { 0x5f, 0x00, 0x80 } },
	{ 51364, { 0x5f, 0x00, 0x84 } },
	{ 52920, { 0x5f, 0x00, 0x88 } },
	{ 54477, { 0x5f, 0x00, 0x8c } },
	{ 56033, { 0x5f, 0x00, 0x90 } },
	{ 57590, { 0x5f, 0x00, 0x94 } },
	{ 59146, { 0x5f, 0x00, 0x98 } },
	{ 60703, { 0x5f, 0x00, 0x9c } },
	{ 62259, { 0x5f, 0x00, 0xa0 } },
	{ 63816, { 0x5f, 0x00, 0xa4 } },
	{ 65372, { 0x5f, 0x00, 0xa8 } },
	{ 66929, { 0x5f, 0x00, 0xac } },
	{ 68485, { 0x5f, 0x00, 0xb0 } },
	{ 70042, { 0x5f, 0x00, 0xb4 } },
	{ 71598, { 0x5f, 0x00, 0xb8 } },
	{ 73155, { 0x5f, 0x00, 0xbc } },
	{ 74711, { 0x5f, 0x00, 0xc0 } },
	{ 76268, { 0x5f, 0x00, 0xc4 } },
	{ 77824, { 0x5f, 0x00, 0xc8 } },
	{ 79380, { 0x5f, 0x00, 0xcc } },
	{ 80937, { 0x5f, 0x00, 0xd0 } },
	{ 82493, { 0x5f, 0x00, 0xd4 } },
	{ 84050, { 0x5f, 0x00, 0xd8 } },
	{ 85606, { 0x5f, 0x00, 0xdc } },
	{ 87163, { 0x5f, 0x00, 0xe0 } },
	{ 88719, { 0x5f, 0x00, 0xe4 } },
	{ 90276, { 0x5f, 0x00, 0xe8 } },
	{ 91832, { 0x5f, 0x00, 0xec } },
	{ 93389, { 0x5f, 0x00, 0xf0 } },
	{ 94945, { 0x5f, 0x00, 0xf4 } },
	{ 96502, { 0x5f, 0x00, 0xf8 } },
	{ 98058, { 0x5f, 0x00, 0xfc } },
	{ 99615, { 0x5f, 0x01, 0x80 } },
};

/* 2 lanes, 24 MHz xclk, 510 Mbit/s per lane, 102.0 MHz pixel clock */
static const struct cci_reg_sequence sc3336_2304x1296_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x301f), 0x02 },
	{ CCI_REG8(0x30b8), 0x33 },
	{ CCI_REG8(0x320e), 0x06 },
	{ CCI_REG8(0x320f), 0x60 },
	{ CCI_REG8(0x3253), 0x10 },
	{ CCI_REG8(0x325f), 0x20 },
	{ CCI_REG8(0x3301), 0x04 },
	{ CCI_REG8(0x3306), 0x50 },
	{ CCI_REG8(0x330a), 0x00 },
	{ CCI_REG8(0x330b), 0xd8 },
	{ CCI_REG8(0x3314), 0x13 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3334), 0x40 },
	{ CCI_REG8(0x335e), 0x06 },
	{ CCI_REG8(0x335f), 0x0a },
	{ CCI_REG8(0x3364), 0x5e },
	{ CCI_REG8(0x337c), 0x02 },
	{ CCI_REG8(0x337d), 0x0e },
	{ CCI_REG8(0x3390), 0x01 },
	{ CCI_REG8(0x3391), 0x03 },
	{ CCI_REG8(0x3392), 0x07 },
	{ CCI_REG8(0x3393), 0x04 },
	{ CCI_REG8(0x3394), 0x04 },
	{ CCI_REG8(0x3395), 0x04 },
	{ CCI_REG8(0x3396), 0x08 },
	{ CCI_REG8(0x3397), 0x0b },
	{ CCI_REG8(0x3398), 0x1f },
	{ CCI_REG8(0x3399), 0x04 },
	{ CCI_REG8(0x339a), 0x0a },
	{ CCI_REG8(0x339b), 0x3a },
	{ CCI_REG8(0x339c), 0xc4 },
	{ CCI_REG8(0x33a2), 0x04 },
	{ CCI_REG8(0x33ac), 0x08 },
	{ CCI_REG8(0x33ad), 0x1c },
	{ CCI_REG8(0x33ae), 0x10 },
	{ CCI_REG8(0x33af), 0x30 },
	{ CCI_REG8(0x33b1), 0x80 },
	{ CCI_REG8(0x33b3), 0x48 },
	{ CCI_REG8(0x33f9), 0x60 },
	{ CCI_REG8(0x33fb), 0x74 },
	{ CCI_REG8(0x33fc), 0x4b },
	{ CCI_REG8(0x33fd), 0x5f },
	{ CCI_REG8(0x349f), 0x03 },
	{ CCI_REG8(0x34a6), 0x4b },
	{ CCI_REG8(0x34a7), 0x5f },
	{ CCI_REG8(0x34a8), 0x20 },
	{ CCI_REG8(0x34a9), 0x18 },
	{ CCI_REG8(0x34ab), 0xe8 },
	{ CCI_REG8(0x34ac), 0x01 },
	{ CCI_REG8(0x34ad), 0x00 },
	{ CCI_REG8(0x34f8), 0x5f },
	{ CCI_REG8(0x34f9), 0x18 },
	{ CCI_REG8(0x3630), 0xc0 },
	{ CCI_REG8(0x3631), 0x84 },
	{ CCI_REG8(0x3632), 0x64 },
	{ CCI_REG8(0x3633), 0x32 },
	{ CCI_REG8(0x363b), 0x03 },
	{ CCI_REG8(0x363c), 0x08 },
	{ CCI_REG8(0x3641), 0x38 },
	{ CCI_REG8(0x3670), 0x4e },
	{ CCI_REG8(0x3674), 0xc0 },
	{ CCI_REG8(0x3675), 0xc0 },
	{ CCI_REG8(0x3676), 0xc0 },
	{ CCI_REG8(0x3677), 0x84 },
	{ CCI_REG8(0x3678), 0x8a },
	{ CCI_REG8(0x3679), 0x8c },
	{ CCI_REG8(0x367c), 0x48 },
	{ CCI_REG8(0x367d), 0x49 },
	{ CCI_REG8(0x367e), 0x4b },
	{ CCI_REG8(0x367f), 0x5f },
	{ CCI_REG8(0x3690), 0x33 },
	{ CCI_REG8(0x3691), 0x33 },
	{ CCI_REG8(0x3692), 0x44 },
	{ CCI_REG8(0x369c), 0x4b },
	{ CCI_REG8(0x369d), 0x5f },
	{ CCI_REG8(0x36b0), 0x87 },
	{ CCI_REG8(0x36b1), 0x90 },
	{ CCI_REG8(0x36b2), 0xa1 },
	{ CCI_REG8(0x36b3), 0xd8 },
	{ CCI_REG8(0x36b4), 0x49 },
	{ CCI_REG8(0x36b5), 0x4b },
	{ CCI_REG8(0x36b6), 0x4f },
	{ CCI_REG8(0x36ea), 0x11 },
	{ CCI_REG8(0x36eb), 0x0d },
	{ CCI_REG8(0x36ec), 0x1c },
	{ CCI_REG8(0x36ed), 0x26 },
	{ CCI_REG8(0x370f), 0x01 },
	{ CCI_REG8(0x3722), 0x09 },
	{ CCI_REG8(0x3724), 0x41 },
	{ CCI_REG8(0x3725), 0xc1 },
	{ CCI_REG8(0x3771), 0x09 },
	{ CCI_REG8(0x3772), 0x09 },
	{ CCI_REG8(0x3773), 0x05 },
	{ CCI_REG8(0x377a), 0x48 },
	{ CCI_REG8(0x377b), 0x5f },
	{ CCI_REG8(0x37fa), 0x11 },
	{ CCI_REG8(0x37fb), 0x33 },
	{ CCI_REG8(0x37fc), 0x11 },
	{ CCI_REG8(0x37fd), 0x08 },
	{ CCI_REG8(0x3904), 0x04 },
	{ CCI_REG8(0x3905), 0x8c },
	{ CCI_REG8(0x391d), 0x04 },
	{ CCI_REG8(0x3921), 0x20 },
	{ CCI_REG8(0x3926), 0x21 },
	{ CCI_REG8(0x3933), 0x80 },
	{ CCI_REG8(0x3934), 0x0a },
	{ CCI_REG8(0x3935), 0x00 },
	{ CCI_REG8(0x3936), 0x2a },
	{ CCI_REG8(0x3937), 0x6a },
	{ CCI_REG8(0x3938), 0x6a },
	{ CCI_REG8(0x39dc), 0x02 },
	{ CCI_REG8(0x3e01), 0x54 },
	{ CCI_REG8(0x3e02), 0x80 },
	{ CCI_REG8(0x3e09), 0x00 },
	{ CCI_REG8(0x440e), 0x02 },
	{ CCI_REG8(0x4509), 0x20 },
	{ CCI_REG8(0x5ae0), 0xfe },
	{ CCI_REG8(0x5ae1), 0x40 },
	{ CCI_REG8(0x5ae2), 0x38 },
	{ CCI_REG8(0x5ae3), 0x30 },
	{ CCI_REG8(0x5ae4), 0x28 },
	{ CCI_REG8(0x5ae5), 0x38 },
	{ CCI_REG8(0x5ae6), 0x30 },
	{ CCI_REG8(0x5ae7), 0x28 },
	{ CCI_REG8(0x5ae8), 0x3f },
	{ CCI_REG8(0x5ae9), 0x34 },
	{ CCI_REG8(0x5aea), 0x2c },
	{ CCI_REG8(0x5aeb), 0x3f },
	{ CCI_REG8(0x5aec), 0x34 },
	{ CCI_REG8(0x5aed), 0x2c },
	{ CCI_REG8(0x36e9), 0x54 },
	{ CCI_REG8(0x37f9), 0x47 },
};

static const s64 sc3336_link_freqs[] = { SC3336_LINK_FREQ };

static const char * const sc3336_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc3336 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc3336_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc3336 *to_sc3336(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc3336, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc3336_gain *sc3336_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc3336_gains) - 1;

	gain = clamp(gain, SC3336_GAIN_UNITY, SC3336_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc3336_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc3336_gains[lo];
}

static int sc3336_set_gain(struct sc3336 *sc3336, u32 gain)
{
	const struct sc3336_gain *g = sc3336_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc3336_gain_regs); i++)
		cci_write(sc3336->regmap, sc3336_gain_regs[i], g->val[i], &ret);

	return ret;
}

static int sc3336_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc3336_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc3336_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc3336 *sc3336 = container_of(ctrl->handler, struct sc3336, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC3336_HEIGHT + ctrl->val - SC3336_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc3336->exposure,
					       sc3336->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc3336->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc3336->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc3336->regmap, SC3336_REG_EXPOSURE,
			  ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc3336_set_gain(sc3336, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc3336->regmap, SC3336_REG_VTS,
			  SC3336_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc3336->regmap, SC3336_REG_FLIP,
				SC3336_FLIP_MIRROR | SC3336_FLIP_VFLIP,
				(sc3336->hflip->val ? SC3336_FLIP_MIRROR : 0) |
				(sc3336->vflip->val ? SC3336_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc3336->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc3336_ctrl_ops = {
	.try_ctrl = sc3336_try_ctrl,
	.s_ctrl = sc3336_set_ctrl,
};

static int sc3336_init_controls(struct sc3336 *sc3336)
{
	struct v4l2_ctrl_handler *hdl = &sc3336->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc3336_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC3336_PIXEL_RATE,
			  SC3336_PIXEL_RATE, 1, SC3336_PIXEL_RATE);

	sc3336->hblank = v4l2_ctrl_new_std(hdl, &sc3336_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC3336_HTS - SC3336_WIDTH,
					   SC3336_HTS - SC3336_WIDTH, 1,
					   SC3336_HTS - SC3336_WIDTH);
	if (sc3336->hblank)
		sc3336->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc3336->vblank = v4l2_ctrl_new_std(hdl, &sc3336_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC3336_VTS_MIN - SC3336_HEIGHT,
					   SC3336_VTS_MAX - SC3336_HEIGHT, 1,
					   SC3336_VTS_DEF - SC3336_HEIGHT);

	sc3336->exposure = v4l2_ctrl_new_std(hdl, &sc3336_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC3336_EXPOSURE_MIN,
					     SC3336_VTS_DEF -
					     SC3336_EXPOSURE_MARGIN, 1,
					     SC3336_VTS_DEF -
					     SC3336_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc3336_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC3336_GAIN_UNITY, SC3336_GAIN_MAX, 1,
			  SC3336_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc3336->hflip = v4l2_ctrl_new_std(hdl, &sc3336_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc3336->vflip = v4l2_ctrl_new_std(hdl, &sc3336_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc3336->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc3336->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc3336_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc3336->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc3336_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc3336 *sc3336 = to_sc3336(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc3336->supplies),
				    sc3336->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc3336->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc3336->supplies),
				       sc3336->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc3336->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc3336->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc3336->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc3336->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc3336_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc3336 *sc3336 = to_sc3336(sd);

	gpiod_set_value_cansleep(sc3336->reset_gpio, 1);
	gpiod_set_value_cansleep(sc3336->pwdn_gpio, 1);
	clk_disable_unprepare(sc3336->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc3336->supplies), sc3336->supplies);

	return 0;
}

static int sc3336_identify(struct sc3336 *sc3336)
{
	u64 id;
	int ret;

	ret = cci_read(sc3336->regmap, SC3336_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc3336->dev, ret, "failed to read chip id\n");

	if (id != SC3336_CHIP_ID)
		return dev_err_probe(sc3336->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc3336_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc3336 *sc3336 = to_sc3336(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc3336->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc3336->regmap, SC3336_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc3336->regmap, sc3336_2304x1296_regs,
				  ARRAY_SIZE(sc3336_2304x1296_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc3336->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc3336->regmap, SC3336_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc3336->dev);

	return ret;
}

static int sc3336_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc3336 *sc3336 = to_sc3336(sd);
	int ret;

	ret = cci_write(sc3336->regmap, SC3336_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc3336->dev);

	return ret;
}

static void sc3336_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC3336_WIDTH;
	fmt->height = SC3336_HEIGHT;
	fmt->code = SC3336_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc3336_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc3336_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC3336_WIDTH;
	crop->height = SC3336_HEIGHT;

	return 0;
}

static int sc3336_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc3336_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc3336_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC3336_MBUS_CODE;

	return 0;
}

static int sc3336_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC3336_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC3336_WIDTH;
	fse->max_width = SC3336_WIDTH;
	fse->min_height = SC3336_HEIGHT;
	fse->max_height = SC3336_HEIGHT;

	return 0;
}

static int sc3336_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC3336_WIDTH;
		sel->r.height = SC3336_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc3336_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc3336_pad_ops = {
	.enum_mbus_code = sc3336_enum_mbus_code,
	.enum_frame_size = sc3336_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc3336_set_fmt,
	.get_selection = sc3336_get_selection,
	.enable_streams = sc3336_enable_streams,
	.disable_streams = sc3336_disable_streams,
};

static const struct v4l2_subdev_ops sc3336_subdev_ops = {
	.video = &sc3336_video_ops,
	.pad = &sc3336_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc3336_internal_ops = {
	.init_state = sc3336_init_state,
};

static int sc3336_check_endpoint(struct sc3336 *sc3336)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc3336->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc3336->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc3336->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc3336->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC3336_LINK_FREQ)
		ret = dev_err_probe(sc3336->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC3336_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc3336_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc3336 *sc3336;
	unsigned int i;
	int ret;

	sc3336 = devm_kzalloc(dev, sizeof(*sc3336), GFP_KERNEL);
	if (!sc3336)
		return -ENOMEM;

	sc3336->dev = dev;

	ret = sc3336_check_endpoint(sc3336);
	if (ret)
		return ret;

	sc3336->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc3336->regmap))
		return dev_err_probe(dev, PTR_ERR(sc3336->regmap),
				     "failed to init CCI\n");

	sc3336->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC3336_XCLK_FREQ);
	if (IS_ERR(sc3336->xclk))
		return dev_err_probe(dev, PTR_ERR(sc3336->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc3336_supply_names); i++)
		sc3336->supplies[i].supply = sc3336_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc3336->supplies),
				      sc3336->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc3336->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc3336->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc3336->reset_gpio),
				     "failed to get reset gpio\n");

	sc3336->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc3336->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc3336->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc3336->sd, client, &sc3336_subdev_ops);
	sc3336->sd.internal_ops = &sc3336_internal_ops;
	sc3336->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc3336->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc3336->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc3336->sd.entity, 1, &sc3336->pad);
	if (ret)
		return ret;

	ret = sc3336_init_controls(sc3336);
	if (ret)
		goto err_entity;

	sc3336->sd.state_lock = sc3336->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc3336->sd);
	if (ret)
		goto err_ctrls;

	ret = sc3336_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc3336_identify(sc3336);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc3336->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc3336_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc3336->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc3336->ctrls);
err_entity:
	media_entity_cleanup(&sc3336->sd.entity);

	return ret;
}

static void sc3336_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc3336 *sc3336 = to_sc3336(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc3336->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc3336_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc3336_pm_ops, sc3336_power_off,
				 sc3336_power_on, NULL);

static const struct of_device_id sc3336_of_match[] = {
	{ .compatible = "smartsens,sc3336" },
	{ .compatible = "smartsens,sc3338" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc3336_of_match);

static struct i2c_driver sc3336_driver = {
	.driver = {
		.name = "sc3336",
		.of_match_table = sc3336_of_match,
		.pm = pm_ptr(&sc3336_pm_ops),
	},
	.probe = sc3336_probe,
	.remove = sc3336_remove,
};
module_i2c_driver(sc3336_driver);

MODULE_DESCRIPTION("SmartSens SC3336 and SC3338 image sensor driver");
MODULE_LICENSE("GPL");
