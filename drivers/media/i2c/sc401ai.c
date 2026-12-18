// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC401AI 2560x1440 RAW10 MIPI CSI-2 image sensor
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

#define SC401AI_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC401AI_REG_STREAM		CCI_REG8(0x0100)
#define SC401AI_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC401AI_CHIP_ID			0xcd2e
#define SC401AI_REG_VTS			CCI_REG16(0x320e)
#define SC401AI_REG_FLIP			CCI_REG8(0x3221)
#define SC401AI_FLIP_MIRROR		GENMASK(2, 1)
#define SC401AI_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in half lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC401AI_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC401AI_WIDTH			2560
#define SC401AI_HEIGHT			1440
#define SC401AI_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC401AI_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 630 Mbit/s carry 126.0 Mpixel/s of RAW10 */
#define SC401AI_LINK_FREQ		315000000
#define SC401AI_PIXEL_RATE		126000000
#define SC401AI_HTS			2800
/* The vendor sequence leaves 1800 lines of 2800 pixel clocks (25 fps); 1500 is 30 fps */
#define SC401AI_VTS_MIN			1500
#define SC401AI_VTS_DEF			1800
#define SC401AI_VTS_MAX			0xffff
#define SC401AI_EXPOSURE_MIN		2
#define SC401AI_EXPOSURE_MARGIN		4
/* The exposure is written shifted left by 5 into a 20 bit register */
#define SC401AI_EXPOSURE_MAX		0x7fff

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x3e08, 0x3e09, 0x363a).
 */
#define SC401AI_GAIN_UNITY		1024
#define SC401AI_GAIN_MAX			23879

struct sc401ai_gain {
	u32 gain;
	u8 val[3];
};

static const u32 sc401ai_gain_regs[] = { CCI_REG8(0x3e08), CCI_REG8(0x3e09), CCI_REG8(0x363a) };

static const struct sc401ai_gain sc401ai_gains[] = {
	{ 1024, { 0x03, 0x40, 0x0b } },
	{ 1040, { 0x03, 0x41, 0x0b } },
	{ 1056, { 0x03, 0x42, 0x0b } },
	{ 1072, { 0x03, 0x43, 0x0b } },
	{ 1089, { 0x03, 0x44, 0x0b } },
	{ 1104, { 0x03, 0x45, 0x0b } },
	{ 1120, { 0x03, 0x46, 0x0b } },
	{ 1136, { 0x03, 0x47, 0x0b } },
	{ 1152, { 0x03, 0x48, 0x0b } },
	{ 1168, { 0x03, 0x49, 0x0b } },
	{ 1184, { 0x03, 0x4a, 0x0b } },
	{ 1200, { 0x03, 0x4b, 0x0b } },
	{ 1216, { 0x03, 0x4c, 0x0b } },
	{ 1232, { 0x03, 0x4d, 0x0b } },
	{ 1248, { 0x03, 0x4e, 0x0b } },
	{ 1264, { 0x03, 0x4f, 0x0b } },
	{ 1280, { 0x03, 0x50, 0x0b } },
	{ 1296, { 0x03, 0x51, 0x0b } },
	{ 1312, { 0x03, 0x52, 0x0b } },
	{ 1328, { 0x03, 0x53, 0x0b } },
	{ 1344, { 0x03, 0x54, 0x0b } },
	{ 1360, { 0x03, 0x55, 0x0b } },
	{ 1376, { 0x03, 0x56, 0x0b } },
	{ 1392, { 0x03, 0x57, 0x0b } },
	{ 1408, { 0x03, 0x58, 0x0b } },
	{ 1424, { 0x03, 0x59, 0x0b } },
	{ 1440, { 0x03, 0x5a, 0x0b } },
	{ 1456, { 0x03, 0x5b, 0x0b } },
	{ 1472, { 0x03, 0x5c, 0x0b } },
	{ 1488, { 0x03, 0x5d, 0x0b } },
	{ 1504, { 0x23, 0x40, 0x0b } },
	{ 1528, { 0x23, 0x41, 0x0b } },
	{ 1551, { 0x23, 0x42, 0x0b } },
	{ 1575, { 0x23, 0x43, 0x0b } },
	{ 1598, { 0x23, 0x44, 0x0b } },
	{ 1622, { 0x23, 0x45, 0x0b } },
	{ 1646, { 0x23, 0x46, 0x0b } },
	{ 1669, { 0x23, 0x47, 0x0b } },
	{ 1693, { 0x23, 0x48, 0x0b } },
	{ 1716, { 0x23, 0x49, 0x0b } },
	{ 1740, { 0x23, 0x4a, 0x0b } },
	{ 1762, { 0x23, 0x4b, 0x0b } },
	{ 1786, { 0x23, 0x4c, 0x0b } },
	{ 1809, { 0x23, 0x4d, 0x0b } },
	{ 1833, { 0x23, 0x4e, 0x0b } },
	{ 1856, { 0x23, 0x4f, 0x0b } },
	{ 1880, { 0x23, 0x50, 0x0b } },
	{ 1904, { 0x23, 0x51, 0x0b } },
	{ 1927, { 0x23, 0x52, 0x0b } },
	{ 1951, { 0x23, 0x53, 0x0b } },
	{ 1974, { 0x23, 0x54, 0x0b } },
	{ 1998, { 0x23, 0x55, 0x0b } },
	{ 2021, { 0x23, 0x56, 0x0b } },
	{ 2045, { 0x23, 0x57, 0x0b } },
	{ 2068, { 0x23, 0x58, 0x0b } },
	{ 2092, { 0x23, 0x59, 0x0b } },
	{ 2116, { 0x23, 0x5a, 0x0b } },
	{ 2139, { 0x23, 0x5b, 0x0b } },
	{ 2163, { 0x23, 0x5c, 0x0b } },
	{ 2186, { 0x23, 0x5d, 0x0b } },
	{ 2210, { 0x23, 0x5e, 0x0b } },
	{ 2233, { 0x23, 0x5f, 0x0b } },
	{ 2257, { 0x23, 0x60, 0x0b } },
	{ 2279, { 0x23, 0x61, 0x0b } },
	{ 2303, { 0x23, 0x62, 0x0b } },
	{ 2326, { 0x23, 0x63, 0x0b } },
	{ 2350, { 0x23, 0x64, 0x0b } },
	{ 2374, { 0x23, 0x65, 0x0b } },
	{ 2397, { 0x23, 0x66, 0x0b } },
	{ 2421, { 0x23, 0x67, 0x0b } },
	{ 2444, { 0x23, 0x68, 0x0b } },
	{ 2468, { 0x23, 0x69, 0x0b } },
	{ 2491, { 0x23, 0x6a, 0x0b } },
	{ 2515, { 0x23, 0x6b, 0x0b } },
	{ 2538, { 0x23, 0x6c, 0x0b } },
	{ 2562, { 0x23, 0x6d, 0x0b } },
	{ 2586, { 0x23, 0x6e, 0x0b } },
	{ 2609, { 0x23, 0x6f, 0x0b } },
	{ 2633, { 0x23, 0x70, 0x0b } },
	{ 2656, { 0x23, 0x71, 0x0b } },
	{ 2680, { 0x23, 0x72, 0x0b } },
	{ 2703, { 0x23, 0x73, 0x0b } },
	{ 2727, { 0x23, 0x74, 0x0b } },
	{ 2750, { 0x23, 0x75, 0x0b } },
	{ 2773, { 0x23, 0x76, 0x0b } },
	{ 2796, { 0x23, 0x77, 0x0b } },
	{ 2820, { 0x23, 0x78, 0x0b } },
	{ 2844, { 0x23, 0x79, 0x0b } },
	{ 2867, { 0x23, 0x7a, 0x0b } },
	{ 2891, { 0x23, 0x7b, 0x0b } },
	{ 2914, { 0x23, 0x7c, 0x0b } },
	{ 2938, { 0x23, 0x7d, 0x0b } },
	{ 2961, { 0x23, 0x7e, 0x0b } },
	{ 2985, { 0x23, 0x7f, 0x0b } },
	{ 3008, { 0x27, 0x40, 0x17 } },
	{ 3056, { 0x27, 0x41, 0x17 } },
	{ 3103, { 0x27, 0x42, 0x17 } },
	{ 3150, { 0x27, 0x43, 0x17 } },
	{ 3197, { 0x27, 0x44, 0x17 } },
	{ 3244, { 0x27, 0x45, 0x17 } },
	{ 3290, { 0x27, 0x46, 0x17 } },
	{ 3337, { 0x27, 0x47, 0x17 } },
	{ 3384, { 0x27, 0x48, 0x17 } },
	{ 3431, { 0x27, 0x49, 0x17 } },
	{ 3478, { 0x27, 0x4a, 0x17 } },
	{ 3526, { 0x27, 0x4b, 0x17 } },
	{ 3573, { 0x27, 0x4c, 0x17 } },
	{ 3620, { 0x27, 0x4d, 0x17 } },
	{ 3667, { 0x27, 0x4e, 0x17 } },
	{ 3714, { 0x27, 0x4f, 0x17 } },
	{ 3761, { 0x27, 0x50, 0x17 } },
	{ 3807, { 0x27, 0x51, 0x17 } },
	{ 3854, { 0x27, 0x52, 0x17 } },
	{ 3901, { 0x27, 0x53, 0x17 } },
	{ 3948, { 0x27, 0x54, 0x17 } },
	{ 3996, { 0x27, 0x55, 0x17 } },
	{ 4043, { 0x27, 0x56, 0x17 } },
	{ 4090, { 0x27, 0x57, 0x17 } },
	{ 4137, { 0x27, 0x58, 0x17 } },
	{ 4184, { 0x27, 0x59, 0x17 } },
	{ 4231, { 0x27, 0x5a, 0x17 } },
	{ 4277, { 0x27, 0x5b, 0x17 } },
	{ 4324, { 0x27, 0x5c, 0x17 } },
	{ 4371, { 0x27, 0x5d, 0x17 } },
	{ 4418, { 0x27, 0x5e, 0x17 } },
	{ 4466, { 0x27, 0x5f, 0x17 } },
	{ 4513, { 0x27, 0x60, 0x17 } },
	{ 4560, { 0x27, 0x61, 0x17 } },
	{ 4607, { 0x27, 0x62, 0x17 } },
	{ 4654, { 0x27, 0x63, 0x17 } },
	{ 4701, { 0x27, 0x64, 0x17 } },
	{ 4748, { 0x27, 0x65, 0x17 } },
	{ 4794, { 0x27, 0x66, 0x17 } },
	{ 4841, { 0x27, 0x67, 0x17 } },
	{ 4888, { 0x27, 0x68, 0x17 } },
	{ 4936, { 0x27, 0x69, 0x17 } },
	{ 4983, { 0x27, 0x6a, 0x17 } },
	{ 5030, { 0x27, 0x6b, 0x17 } },
	{ 5077, { 0x27, 0x6c, 0x17 } },
	{ 5124, { 0x27, 0x6d, 0x17 } },
	{ 5171, { 0x27, 0x6e, 0x17 } },
	{ 5218, { 0x27, 0x6f, 0x17 } },
	{ 5265, { 0x27, 0x70, 0x17 } },
	{ 5311, { 0x27, 0x71, 0x17 } },
	{ 5358, { 0x27, 0x72, 0x17 } },
	{ 5406, { 0x27, 0x73, 0x17 } },
	{ 5453, { 0x27, 0x74, 0x17 } },
	{ 5500, { 0x27, 0x75, 0x17 } },
	{ 5547, { 0x27, 0x76, 0x17 } },
	{ 5594, { 0x27, 0x77, 0x17 } },
	{ 5641, { 0x27, 0x78, 0x17 } },
	{ 5688, { 0x27, 0x79, 0x17 } },
	{ 5735, { 0x27, 0x7a, 0x17 } },
	{ 5781, { 0x27, 0x7b, 0x17 } },
	{ 5828, { 0x27, 0x7c, 0x17 } },
	{ 5876, { 0x27, 0x7d, 0x17 } },
	{ 5923, { 0x27, 0x7e, 0x17 } },
	{ 5970, { 0x27, 0x7f, 0x17 } },
	{ 6017, { 0x2f, 0x40, 0x17 } },
	{ 6111, { 0x2f, 0x41, 0x17 } },
	{ 6205, { 0x2f, 0x42, 0x17 } },
	{ 6298, { 0x2f, 0x43, 0x17 } },
	{ 6393, { 0x2f, 0x44, 0x17 } },
	{ 6487, { 0x2f, 0x45, 0x17 } },
	{ 6581, { 0x2f, 0x46, 0x17 } },
	{ 6675, { 0x2f, 0x47, 0x17 } },
	{ 6769, { 0x2f, 0x48, 0x17 } },
	{ 6863, { 0x2f, 0x49, 0x17 } },
	{ 6957, { 0x2f, 0x4a, 0x17 } },
	{ 7051, { 0x2f, 0x4b, 0x17 } },
	{ 7145, { 0x2f, 0x4c, 0x17 } },
	{ 7239, { 0x2f, 0x4d, 0x17 } },
	{ 7333, { 0x2f, 0x4e, 0x17 } },
	{ 7427, { 0x2f, 0x4f, 0x17 } },
	{ 7521, { 0x2f, 0x50, 0x17 } },
	{ 7615, { 0x2f, 0x51, 0x17 } },
	{ 7709, { 0x2f, 0x52, 0x17 } },
	{ 7803, { 0x2f, 0x53, 0x17 } },
	{ 7897, { 0x2f, 0x54, 0x17 } },
	{ 7991, { 0x2f, 0x55, 0x17 } },
	{ 8085, { 0x2f, 0x56, 0x17 } },
	{ 8179, { 0x2f, 0x57, 0x17 } },
	{ 8274, { 0x2f, 0x58, 0x17 } },
	{ 8367, { 0x2f, 0x59, 0x17 } },
	{ 8461, { 0x2f, 0x5a, 0x17 } },
	{ 8555, { 0x2f, 0x5b, 0x17 } },
	{ 8649, { 0x2f, 0x5c, 0x17 } },
	{ 8744, { 0x2f, 0x5d, 0x17 } },
	{ 8837, { 0x2f, 0x5e, 0x17 } },
	{ 8931, { 0x2f, 0x5f, 0x17 } },
	{ 9025, { 0x2f, 0x60, 0x17 } },
	{ 9119, { 0x2f, 0x61, 0x17 } },
	{ 9214, { 0x2f, 0x62, 0x17 } },
	{ 9307, { 0x2f, 0x63, 0x17 } },
	{ 9401, { 0x2f, 0x64, 0x17 } },
	{ 9495, { 0x2f, 0x65, 0x17 } },
	{ 9589, { 0x2f, 0x66, 0x17 } },
	{ 9684, { 0x2f, 0x67, 0x17 } },
	{ 9778, { 0x2f, 0x68, 0x17 } },
	{ 9871, { 0x2f, 0x69, 0x17 } },
	{ 9965, { 0x2f, 0x6a, 0x17 } },
	{ 10059, { 0x2f, 0x6b, 0x17 } },
	{ 10154, { 0x2f, 0x6c, 0x17 } },
	{ 10248, { 0x2f, 0x6d, 0x17 } },
	{ 10341, { 0x2f, 0x6e, 0x17 } },
	{ 10435, { 0x2f, 0x6f, 0x17 } },
	{ 10529, { 0x2f, 0x70, 0x17 } },
	{ 10624, { 0x2f, 0x71, 0x17 } },
	{ 10718, { 0x2f, 0x72, 0x17 } },
	{ 10811, { 0x2f, 0x73, 0x17 } },
	{ 10905, { 0x2f, 0x74, 0x17 } },
	{ 10999, { 0x2f, 0x75, 0x17 } },
	{ 11094, { 0x2f, 0x76, 0x17 } },
	{ 11188, { 0x2f, 0x77, 0x17 } },
	{ 11282, { 0x2f, 0x78, 0x17 } },
	{ 11375, { 0x2f, 0x79, 0x17 } },
	{ 11469, { 0x2f, 0x7a, 0x17 } },
	{ 11564, { 0x2f, 0x7b, 0x17 } },
	{ 11658, { 0x2f, 0x7c, 0x17 } },
	{ 11752, { 0x2f, 0x7d, 0x17 } },
	{ 11845, { 0x2f, 0x7e, 0x17 } },
	{ 11939, { 0x2f, 0x7f, 0x17 } },
	{ 12034, { 0x3f, 0x40, 0x17 } },
	{ 12222, { 0x3f, 0x41, 0x17 } },
	{ 12409, { 0x3f, 0x42, 0x17 } },
	{ 12598, { 0x3f, 0x43, 0x17 } },
	{ 12786, { 0x3f, 0x44, 0x17 } },
	{ 12974, { 0x3f, 0x45, 0x17 } },
	{ 13162, { 0x3f, 0x46, 0x17 } },
	{ 13349, { 0x3f, 0x47, 0x17 } },
	{ 13538, { 0x3f, 0x48, 0x17 } },
	{ 13726, { 0x3f, 0x49, 0x17 } },
	{ 13913, { 0x3f, 0x4a, 0x17 } },
	{ 14102, { 0x3f, 0x4b, 0x17 } },
	{ 14290, { 0x3f, 0x4c, 0x17 } },
	{ 14478, { 0x3f, 0x4d, 0x17 } },
	{ 14666, { 0x3f, 0x4e, 0x17 } },
	{ 14853, { 0x3f, 0x4f, 0x17 } },
	{ 15042, { 0x3f, 0x50, 0x17 } },
	{ 15230, { 0x3f, 0x51, 0x17 } },
	{ 15418, { 0x3f, 0x52, 0x17 } },
	{ 15606, { 0x3f, 0x53, 0x17 } },
	{ 15794, { 0x3f, 0x54, 0x17 } },
	{ 15982, { 0x3f, 0x55, 0x17 } },
	{ 16170, { 0x3f, 0x56, 0x17 } },
	{ 16358, { 0x3f, 0x57, 0x17 } },
	{ 16546, { 0x3f, 0x58, 0x17 } },
	{ 16734, { 0x3f, 0x59, 0x17 } },
	{ 16922, { 0x3f, 0x5a, 0x17 } },
	{ 17110, { 0x3f, 0x5b, 0x17 } },
	{ 17299, { 0x3f, 0x5c, 0x17 } },
	{ 17486, { 0x3f, 0x5d, 0x17 } },
	{ 17674, { 0x3f, 0x5e, 0x17 } },
	{ 17862, { 0x3f, 0x5f, 0x17 } },
	{ 18050, { 0x3f, 0x60, 0x17 } },
	{ 18239, { 0x3f, 0x61, 0x17 } },
	{ 18426, { 0x3f, 0x62, 0x17 } },
	{ 18614, { 0x3f, 0x63, 0x17 } },
	{ 18803, { 0x3f, 0x64, 0x17 } },
	{ 18990, { 0x3f, 0x65, 0x17 } },
	{ 19179, { 0x3f, 0x66, 0x17 } },
	{ 19366, { 0x3f, 0x67, 0x17 } },
	{ 19554, { 0x3f, 0x68, 0x17 } },
	{ 19743, { 0x3f, 0x69, 0x17 } },
	{ 19930, { 0x3f, 0x6a, 0x17 } },
	{ 20118, { 0x3f, 0x6b, 0x17 } },
	{ 20307, { 0x3f, 0x6c, 0x17 } },
	{ 20494, { 0x3f, 0x6d, 0x17 } },
	{ 20683, { 0x3f, 0x6e, 0x17 } },
	{ 20870, { 0x3f, 0x6f, 0x17 } },
	{ 21059, { 0x3f, 0x70, 0x17 } },
	{ 21247, { 0x3f, 0x71, 0x17 } },
	{ 21434, { 0x3f, 0x72, 0x17 } },
	{ 21623, { 0x3f, 0x73, 0x17 } },
	{ 21811, { 0x3f, 0x74, 0x17 } },
	{ 21998, { 0x3f, 0x75, 0x17 } },
	{ 22187, { 0x3f, 0x76, 0x17 } },
	{ 22374, { 0x3f, 0x77, 0x17 } },
	{ 22563, { 0x3f, 0x78, 0x17 } },
	{ 22751, { 0x3f, 0x79, 0x17 } },
	{ 22938, { 0x3f, 0x7a, 0x17 } },
	{ 23127, { 0x3f, 0x7b, 0x17 } },
	{ 23315, { 0x3f, 0x7c, 0x17 } },
	{ 23503, { 0x3f, 0x7d, 0x17 } },
	{ 23691, { 0x3f, 0x7e, 0x17 } },
	{ 23879, { 0x3f, 0x7f, 0x17 } },
};

/* 2 lanes, 24 MHz xclk, 630 Mbit/s per lane, 126.0 MHz pixel clock */
static const struct cci_reg_sequence sc401ai_2560x1440_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x36f9), 0x80 },
	{ CCI_REG8(0x3018), 0x3a },
	{ CCI_REG8(0x3019), 0x0c },
	{ CCI_REG8(0x301c), 0x78 },
	{ CCI_REG8(0x301f), 0x08 },
	{ CCI_REG8(0x3208), 0x0a },
	{ CCI_REG8(0x3209), 0x00 },
	{ CCI_REG8(0x320a), 0x05 },
	{ CCI_REG8(0x320b), 0xa0 },
	{ CCI_REG8(0x320e), 0x07 },
	{ CCI_REG8(0x320f), 0x08 },
	{ CCI_REG8(0x3214), 0x11 },
	{ CCI_REG8(0x3215), 0x11 },
	{ CCI_REG8(0x3223), 0x80 },
	{ CCI_REG8(0x3250), 0x00 },
	{ CCI_REG8(0x3253), 0x08 },
	{ CCI_REG8(0x3274), 0x01 },
	{ CCI_REG8(0x3301), 0x20 },
	{ CCI_REG8(0x3302), 0x18 },
	{ CCI_REG8(0x3303), 0x10 },
	{ CCI_REG8(0x3304), 0x50 },
	{ CCI_REG8(0x3306), 0x38 },
	{ CCI_REG8(0x3308), 0x18 },
	{ CCI_REG8(0x3309), 0x60 },
	{ CCI_REG8(0x330b), 0xc0 },
	{ CCI_REG8(0x330d), 0x10 },
	{ CCI_REG8(0x330e), 0x18 },
	{ CCI_REG8(0x330f), 0x04 },
	{ CCI_REG8(0x3310), 0x02 },
	{ CCI_REG8(0x331c), 0x04 },
	{ CCI_REG8(0x331e), 0x41 },
	{ CCI_REG8(0x331f), 0x51 },
	{ CCI_REG8(0x3320), 0x09 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x334c), 0x08 },
	{ CCI_REG8(0x3356), 0x09 },
	{ CCI_REG8(0x3364), 0x17 },
	{ CCI_REG8(0x338e), 0xfd },
	{ CCI_REG8(0x3390), 0x08 },
	{ CCI_REG8(0x3391), 0x18 },
	{ CCI_REG8(0x3392), 0x38 },
	{ CCI_REG8(0x3393), 0x20 },
	{ CCI_REG8(0x3394), 0x20 },
	{ CCI_REG8(0x3395), 0x20 },
	{ CCI_REG8(0x3396), 0x08 },
	{ CCI_REG8(0x3397), 0x18 },
	{ CCI_REG8(0x3398), 0x38 },
	{ CCI_REG8(0x3399), 0x20 },
	{ CCI_REG8(0x339a), 0x20 },
	{ CCI_REG8(0x339b), 0x20 },
	{ CCI_REG8(0x339c), 0x20 },
	{ CCI_REG8(0x33ac), 0x10 },
	{ CCI_REG8(0x33ae), 0x18 },
	{ CCI_REG8(0x33af), 0x19 },
	{ CCI_REG8(0x360f), 0x01 },
	{ CCI_REG8(0x3620), 0x08 },
	{ CCI_REG8(0x3637), 0x25 },
	{ CCI_REG8(0x363a), 0x12 },
	{ CCI_REG8(0x3670), 0x0a },
	{ CCI_REG8(0x3671), 0x07 },
	{ CCI_REG8(0x3672), 0x57 },
	{ CCI_REG8(0x3673), 0x5e },
	{ CCI_REG8(0x3674), 0x84 },
	{ CCI_REG8(0x3675), 0x88 },
	{ CCI_REG8(0x3676), 0x8a },
	{ CCI_REG8(0x367a), 0x58 },
	{ CCI_REG8(0x367b), 0x78 },
	{ CCI_REG8(0x367c), 0x58 },
	{ CCI_REG8(0x367d), 0x78 },
	{ CCI_REG8(0x3690), 0x33 },
	{ CCI_REG8(0x3691), 0x43 },
	{ CCI_REG8(0x3692), 0x34 },
	{ CCI_REG8(0x369c), 0x40 },
	{ CCI_REG8(0x369d), 0x78 },
	{ CCI_REG8(0x36ea), 0x39 },
	{ CCI_REG8(0x36eb), 0x0d },
	{ CCI_REG8(0x36ec), 0x1c },
	{ CCI_REG8(0x36ed), 0x24 },
	{ CCI_REG8(0x36fa), 0x39 },
	{ CCI_REG8(0x36fb), 0x33 },
	{ CCI_REG8(0x36fc), 0x10 },
	{ CCI_REG8(0x36fd), 0x14 },
	{ CCI_REG8(0x3908), 0x41 },
	{ CCI_REG8(0x396c), 0x0e },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0xb6 },
	{ CCI_REG8(0x3e02), 0x00 },
	{ CCI_REG8(0x3e03), 0x0b },
	{ CCI_REG8(0x3e08), 0x03 },
	{ CCI_REG8(0x3e09), 0x40 },
	{ CCI_REG8(0x3e1b), 0x2a },
	{ CCI_REG8(0x4509), 0x30 },
	{ CCI_REG8(0x4819), 0x08 },
	{ CCI_REG8(0x481b), 0x05 },
	{ CCI_REG8(0x481d), 0x11 },
	{ CCI_REG8(0x481f), 0x04 },
	{ CCI_REG8(0x4821), 0x09 },
	{ CCI_REG8(0x4823), 0x04 },
	{ CCI_REG8(0x4825), 0x04 },
	{ CCI_REG8(0x4827), 0x04 },
	{ CCI_REG8(0x4829), 0x07 },
	{ CCI_REG8(0x57a8), 0xd0 },
	{ CCI_REG8(0x36e9), 0x23 },
	{ CCI_REG8(0x36f9), 0x23 },
};

static const s64 sc401ai_link_freqs[] = { SC401AI_LINK_FREQ };

static const char * const sc401ai_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc401ai {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc401ai_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc401ai *to_sc401ai(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc401ai, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc401ai_gain *sc401ai_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc401ai_gains) - 1;

	gain = clamp(gain, SC401AI_GAIN_UNITY, SC401AI_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc401ai_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc401ai_gains[lo];
}

static int sc401ai_set_gain(struct sc401ai *sc401ai, u32 gain)
{
	const struct sc401ai_gain *g = sc401ai_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc401ai_gain_regs); i++)
		cci_write(sc401ai->regmap, sc401ai_gain_regs[i], g->val[i], &ret);

	return ret;
}

static int sc401ai_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc401ai_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc401ai_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc401ai *sc401ai = container_of(ctrl->handler, struct sc401ai, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = min_t(s64, SC401AI_EXPOSURE_MAX,
				    SC401AI_HEIGHT + ctrl->val -
				    SC401AI_EXPOSURE_MARGIN);

		ret = __v4l2_ctrl_modify_range(sc401ai->exposure,
					       sc401ai->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc401ai->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc401ai->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc401ai->regmap, SC401AI_REG_EXPOSURE,
			  ctrl->val << 5, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc401ai_set_gain(sc401ai, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc401ai->regmap, SC401AI_REG_VTS,
			  SC401AI_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc401ai->regmap, SC401AI_REG_FLIP,
				SC401AI_FLIP_MIRROR | SC401AI_FLIP_VFLIP,
				(sc401ai->hflip->val ? SC401AI_FLIP_MIRROR : 0) |
				(sc401ai->vflip->val ? SC401AI_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc401ai->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc401ai_ctrl_ops = {
	.try_ctrl = sc401ai_try_ctrl,
	.s_ctrl = sc401ai_set_ctrl,
};

static int sc401ai_init_controls(struct sc401ai *sc401ai)
{
	struct v4l2_ctrl_handler *hdl = &sc401ai->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc401ai_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC401AI_PIXEL_RATE,
			  SC401AI_PIXEL_RATE, 1, SC401AI_PIXEL_RATE);

	sc401ai->hblank = v4l2_ctrl_new_std(hdl, &sc401ai_ctrl_ops,
					    V4L2_CID_HBLANK,
					   SC401AI_HTS - SC401AI_WIDTH,
					   SC401AI_HTS - SC401AI_WIDTH, 1,
					   SC401AI_HTS - SC401AI_WIDTH);
	if (sc401ai->hblank)
		sc401ai->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc401ai->vblank = v4l2_ctrl_new_std(hdl, &sc401ai_ctrl_ops,
					    V4L2_CID_VBLANK,
					   SC401AI_VTS_MIN - SC401AI_HEIGHT,
					   SC401AI_VTS_MAX - SC401AI_HEIGHT, 1,
					   SC401AI_VTS_DEF - SC401AI_HEIGHT);

	sc401ai->exposure = v4l2_ctrl_new_std(hdl, &sc401ai_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					     SC401AI_EXPOSURE_MIN,
					     SC401AI_VTS_DEF -
					     SC401AI_EXPOSURE_MARGIN, 1,
					     SC401AI_VTS_DEF -
					     SC401AI_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc401ai_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC401AI_GAIN_UNITY, SC401AI_GAIN_MAX, 1,
			  SC401AI_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc401ai->hflip = v4l2_ctrl_new_std(hdl, &sc401ai_ctrl_ops, V4L2_CID_HFLIP,
					   0, 1, 1, 0);
	sc401ai->vflip = v4l2_ctrl_new_std(hdl, &sc401ai_ctrl_ops, V4L2_CID_VFLIP,
					   0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc401ai->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc401ai->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc401ai_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc401ai->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc401ai_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc401ai *sc401ai = to_sc401ai(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc401ai->supplies),
				    sc401ai->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc401ai->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc401ai->supplies),
				       sc401ai->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc401ai->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc401ai->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc401ai->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc401ai->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc401ai_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc401ai *sc401ai = to_sc401ai(sd);

	gpiod_set_value_cansleep(sc401ai->reset_gpio, 1);
	gpiod_set_value_cansleep(sc401ai->pwdn_gpio, 1);
	clk_disable_unprepare(sc401ai->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc401ai->supplies), sc401ai->supplies);

	return 0;
}

static int sc401ai_identify(struct sc401ai *sc401ai)
{
	u64 id;
	int ret;

	ret = cci_read(sc401ai->regmap, SC401AI_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc401ai->dev, ret, "failed to read chip id\n");

	if (id != SC401AI_CHIP_ID)
		return dev_err_probe(sc401ai->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc401ai_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc401ai *sc401ai = to_sc401ai(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc401ai->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc401ai->regmap, SC401AI_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc401ai->regmap, sc401ai_2560x1440_regs,
				  ARRAY_SIZE(sc401ai_2560x1440_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc401ai->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc401ai->regmap, SC401AI_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc401ai->dev);

	return ret;
}

static int sc401ai_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc401ai *sc401ai = to_sc401ai(sd);
	int ret;

	ret = cci_write(sc401ai->regmap, SC401AI_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc401ai->dev);

	return ret;
}

static void sc401ai_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC401AI_WIDTH;
	fmt->height = SC401AI_HEIGHT;
	fmt->code = SC401AI_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc401ai_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc401ai_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC401AI_WIDTH;
	crop->height = SC401AI_HEIGHT;

	return 0;
}

static int sc401ai_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc401ai_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc401ai_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC401AI_MBUS_CODE;

	return 0;
}

static int sc401ai_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC401AI_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC401AI_WIDTH;
	fse->max_width = SC401AI_WIDTH;
	fse->min_height = SC401AI_HEIGHT;
	fse->max_height = SC401AI_HEIGHT;

	return 0;
}

static int sc401ai_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC401AI_WIDTH;
		sel->r.height = SC401AI_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc401ai_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc401ai_pad_ops = {
	.enum_mbus_code = sc401ai_enum_mbus_code,
	.enum_frame_size = sc401ai_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc401ai_set_fmt,
	.get_selection = sc401ai_get_selection,
	.enable_streams = sc401ai_enable_streams,
	.disable_streams = sc401ai_disable_streams,
};

static const struct v4l2_subdev_ops sc401ai_subdev_ops = {
	.video = &sc401ai_video_ops,
	.pad = &sc401ai_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc401ai_internal_ops = {
	.init_state = sc401ai_init_state,
};

static int sc401ai_check_endpoint(struct sc401ai *sc401ai)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc401ai->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc401ai->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc401ai->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc401ai->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC401AI_LINK_FREQ)
		ret = dev_err_probe(sc401ai->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC401AI_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc401ai_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc401ai *sc401ai;
	unsigned int i;
	int ret;

	sc401ai = devm_kzalloc(dev, sizeof(*sc401ai), GFP_KERNEL);
	if (!sc401ai)
		return -ENOMEM;

	sc401ai->dev = dev;

	ret = sc401ai_check_endpoint(sc401ai);
	if (ret)
		return ret;

	sc401ai->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc401ai->regmap))
		return dev_err_probe(dev, PTR_ERR(sc401ai->regmap),
				     "failed to init CCI\n");

	sc401ai->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
							SC401AI_XCLK_FREQ);
	if (IS_ERR(sc401ai->xclk))
		return dev_err_probe(dev, PTR_ERR(sc401ai->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc401ai_supply_names); i++)
		sc401ai->supplies[i].supply = sc401ai_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc401ai->supplies),
				      sc401ai->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc401ai->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc401ai->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc401ai->reset_gpio),
				     "failed to get reset gpio\n");

	sc401ai->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(sc401ai->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc401ai->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc401ai->sd, client, &sc401ai_subdev_ops);
	sc401ai->sd.internal_ops = &sc401ai_internal_ops;
	sc401ai->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc401ai->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc401ai->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc401ai->sd.entity, 1, &sc401ai->pad);
	if (ret)
		return ret;

	ret = sc401ai_init_controls(sc401ai);
	if (ret)
		goto err_entity;

	sc401ai->sd.state_lock = sc401ai->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc401ai->sd);
	if (ret)
		goto err_ctrls;

	ret = sc401ai_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc401ai_identify(sc401ai);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc401ai->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc401ai_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc401ai->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc401ai->ctrls);
err_entity:
	media_entity_cleanup(&sc401ai->sd.entity);

	return ret;
}

static void sc401ai_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc401ai *sc401ai = to_sc401ai(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc401ai->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc401ai_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc401ai_pm_ops, sc401ai_power_off,
				 sc401ai_power_on, NULL);

static const struct of_device_id sc401ai_of_match[] = {
	{ .compatible = "smartsens,sc401ai" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc401ai_of_match);

static struct i2c_driver sc401ai_driver = {
	.driver = {
		.name = "sc401ai",
		.of_match_table = sc401ai_of_match,
		.pm = pm_ptr(&sc401ai_pm_ops),
	},
	.probe = sc401ai_probe,
	.remove = sc401ai_remove,
};
module_i2c_driver(sc401ai_driver);

MODULE_DESCRIPTION("SmartSens SC401AI image sensor driver");
MODULE_LICENSE("GPL");
