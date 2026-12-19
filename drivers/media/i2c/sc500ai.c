// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC500AI 2880x1620 RAW10 MIPI CSI-2 image sensor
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

#define SC500AI_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC500AI_REG_STREAM		CCI_REG8(0x0100)
#define SC500AI_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC500AI_CHIP_ID			0xce1f
#define SC500AI_REG_VTS			CCI_REG16(0x320e)
#define SC500AI_REG_FLIP			CCI_REG8(0x3221)
#define SC500AI_FLIP_MIRROR		GENMASK(2, 1)
#define SC500AI_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in half lines, 3e00[3:0] 3e01 3e02[7:4] */
/* Pixel correction, switched by the gain registers as 3e08 << 8 | 3e09 */
#define SC500AI_REG_DPC			CCI_REG8(0x5799)
#define SC500AI_DPC_ON			0x3f47
#define SC500AI_DPC_OFF			0x2f5f
#define SC500AI_REG_REV_A		CCI_REG8(0x3109)
#define SC500AI_REG_REV_B		CCI_REG8(0x3040)
#define SC500AI_REG_TUNE_A		CCI_REG8(0x336d)
#define SC500AI_REG_TUNE_B		CCI_REG8(0x363c)
#define SC500AI_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC500AI_WIDTH			2880
#define SC500AI_HEIGHT			1620
#define SC500AI_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC500AI_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 792 Mbit/s carry 158.4 Mpixel/s of RAW10 */
#define SC500AI_LINK_FREQ		396000000
#define SC500AI_PIXEL_RATE		158400000
#define SC500AI_HTS			3200
/* The vendor sequence leaves 1980 lines of 3200 pixel clocks (25 fps); 1650 is 30 fps */
#define SC500AI_VTS_MIN			1650
#define SC500AI_VTS_DEF			1980
#define SC500AI_VTS_MAX			0xffff
#define SC500AI_EXPOSURE_MIN		2
#define SC500AI_EXPOSURE_MARGIN		5
/* The exposure is written shifted left by 5 into a 20 bit register */
#define SC500AI_EXPOSURE_MAX		0x7fff

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x3e08, 0x3e09). 0x5799 is switched with a hysteresis, see
 * sc500ai_set_gain().
 */
#define SC500AI_GAIN_UNITY		1024
#define SC500AI_GAIN_MAX			24644

struct sc500ai_gain {
	u32 gain;
	u8 val[2];
};

static const u32 sc500ai_gain_regs[] = { CCI_REG8(0x3e08), CCI_REG8(0x3e09) };

static const struct sc500ai_gain sc500ai_gains[] = {
	{ 1024, { 0x03, 0x40 } },
	{ 1040, { 0x03, 0x41 } },
	{ 1055, { 0x03, 0x42 } },
	{ 1072, { 0x03, 0x43 } },
	{ 1088, { 0x03, 0x44 } },
	{ 1103, { 0x03, 0x45 } },
	{ 1120, { 0x03, 0x46 } },
	{ 1135, { 0x03, 0x47 } },
	{ 1152, { 0x03, 0x48 } },
	{ 1168, { 0x03, 0x49 } },
	{ 1183, { 0x03, 0x4a } },
	{ 1200, { 0x03, 0x4b } },
	{ 1216, { 0x03, 0x4c } },
	{ 1231, { 0x03, 0x4d } },
	{ 1248, { 0x03, 0x4e } },
	{ 1263, { 0x03, 0x4f } },
	{ 1280, { 0x03, 0x50 } },
	{ 1296, { 0x03, 0x51 } },
	{ 1311, { 0x03, 0x52 } },
	{ 1328, { 0x03, 0x53 } },
	{ 1344, { 0x03, 0x54 } },
	{ 1359, { 0x03, 0x55 } },
	{ 1376, { 0x03, 0x56 } },
	{ 1391, { 0x03, 0x57 } },
	{ 1408, { 0x03, 0x58 } },
	{ 1424, { 0x03, 0x59 } },
	{ 1439, { 0x03, 0x5a } },
	{ 1456, { 0x03, 0x5b } },
	{ 1472, { 0x03, 0x5c } },
	{ 1487, { 0x03, 0x5d } },
	{ 1504, { 0x03, 0x5e } },
	{ 1519, { 0x03, 0x5f } },
	{ 1536, { 0x03, 0x60 } },
	{ 1552, { 0x23, 0x40 } },
	{ 1576, { 0x23, 0x41 } },
	{ 1600, { 0x23, 0x42 } },
	{ 1625, { 0x23, 0x43 } },
	{ 1649, { 0x23, 0x44 } },
	{ 1673, { 0x23, 0x45 } },
	{ 1697, { 0x23, 0x46 } },
	{ 1722, { 0x23, 0x47 } },
	{ 1746, { 0x23, 0x48 } },
	{ 1770, { 0x23, 0x49 } },
	{ 1795, { 0x23, 0x4a } },
	{ 1819, { 0x23, 0x4b } },
	{ 1843, { 0x23, 0x4c } },
	{ 1867, { 0x23, 0x4d } },
	{ 1892, { 0x23, 0x4e } },
	{ 1915, { 0x23, 0x4f } },
	{ 1940, { 0x23, 0x50 } },
	{ 1965, { 0x23, 0x51 } },
	{ 1988, { 0x23, 0x52 } },
	{ 2013, { 0x23, 0x53 } },
	{ 2037, { 0x23, 0x54 } },
	{ 2061, { 0x23, 0x55 } },
	{ 2085, { 0x23, 0x56 } },
	{ 2110, { 0x23, 0x57 } },
	{ 2135, { 0x23, 0x58 } },
	{ 2158, { 0x23, 0x59 } },
	{ 2183, { 0x23, 0x5a } },
	{ 2207, { 0x23, 0x5b } },
	{ 2231, { 0x23, 0x5c } },
	{ 2255, { 0x23, 0x5d } },
	{ 2280, { 0x23, 0x5e } },
	{ 2304, { 0x23, 0x5f } },
	{ 2328, { 0x23, 0x60 } },
	{ 2353, { 0x23, 0x61 } },
	{ 2376, { 0x23, 0x62 } },
	{ 2401, { 0x23, 0x63 } },
	{ 2425, { 0x23, 0x64 } },
	{ 2449, { 0x23, 0x65 } },
	{ 2473, { 0x23, 0x66 } },
	{ 2498, { 0x23, 0x67 } },
	{ 2523, { 0x23, 0x68 } },
	{ 2546, { 0x23, 0x69 } },
	{ 2571, { 0x23, 0x6a } },
	{ 2595, { 0x23, 0x6b } },
	{ 2619, { 0x23, 0x6c } },
	{ 2643, { 0x23, 0x6d } },
	{ 2668, { 0x23, 0x6e } },
	{ 2692, { 0x23, 0x6f } },
	{ 2716, { 0x23, 0x70 } },
	{ 2741, { 0x23, 0x71 } },
	{ 2764, { 0x23, 0x72 } },
	{ 2789, { 0x23, 0x73 } },
	{ 2813, { 0x23, 0x74 } },
	{ 2837, { 0x23, 0x75 } },
	{ 2862, { 0x23, 0x76 } },
	{ 2886, { 0x23, 0x77 } },
	{ 2911, { 0x23, 0x78 } },
	{ 2934, { 0x23, 0x79 } },
	{ 2959, { 0x23, 0x7a } },
	{ 2983, { 0x23, 0x7b } },
	{ 3007, { 0x23, 0x7c } },
	{ 3032, { 0x23, 0x7d } },
	{ 3056, { 0x23, 0x7e } },
	{ 3080, { 0x23, 0x7f } },
	{ 3104, { 0x27, 0x40 } },
	{ 3152, { 0x27, 0x41 } },
	{ 3202, { 0x27, 0x42 } },
	{ 3250, { 0x27, 0x43 } },
	{ 3299, { 0x27, 0x44 } },
	{ 3347, { 0x27, 0x45 } },
	{ 3395, { 0x27, 0x46 } },
	{ 3444, { 0x27, 0x47 } },
	{ 3492, { 0x27, 0x48 } },
	{ 3540, { 0x27, 0x49 } },
	{ 3590, { 0x27, 0x4a } },
	{ 3638, { 0x27, 0x4b } },
	{ 3687, { 0x27, 0x4c } },
	{ 3735, { 0x27, 0x4d } },
	{ 3783, { 0x27, 0x4e } },
	{ 3832, { 0x27, 0x4f } },
	{ 3880, { 0x27, 0x50 } },
	{ 3929, { 0x27, 0x51 } },
	{ 3978, { 0x27, 0x52 } },
	{ 4026, { 0x27, 0x53 } },
	{ 4075, { 0x27, 0x54 } },
	{ 4123, { 0x27, 0x55 } },
	{ 4171, { 0x27, 0x56 } },
	{ 4220, { 0x27, 0x57 } },
	{ 4269, { 0x27, 0x58 } },
	{ 4317, { 0x27, 0x59 } },
	{ 4366, { 0x27, 0x5a } },
	{ 4414, { 0x27, 0x5b } },
	{ 4463, { 0x27, 0x5c } },
	{ 4511, { 0x27, 0x5d } },
	{ 4559, { 0x27, 0x5e } },
	{ 4609, { 0x27, 0x5f } },
	{ 4657, { 0x27, 0x60 } },
	{ 4705, { 0x27, 0x61 } },
	{ 4754, { 0x27, 0x62 } },
	{ 4802, { 0x27, 0x63 } },
	{ 4851, { 0x27, 0x64 } },
	{ 4899, { 0x27, 0x65 } },
	{ 4947, { 0x27, 0x66 } },
	{ 4997, { 0x27, 0x67 } },
	{ 5045, { 0x27, 0x68 } },
	{ 5093, { 0x27, 0x69 } },
	{ 5142, { 0x27, 0x6a } },
	{ 5190, { 0x27, 0x6b } },
	{ 5239, { 0x27, 0x6c } },
	{ 5287, { 0x27, 0x6d } },
	{ 5336, { 0x27, 0x6e } },
	{ 5385, { 0x27, 0x6f } },
	{ 5433, { 0x27, 0x70 } },
	{ 5481, { 0x27, 0x71 } },
	{ 5530, { 0x27, 0x72 } },
	{ 5578, { 0x27, 0x73 } },
	{ 5627, { 0x27, 0x74 } },
	{ 5676, { 0x27, 0x75 } },
	{ 5724, { 0x27, 0x76 } },
	{ 5773, { 0x27, 0x77 } },
	{ 5821, { 0x27, 0x78 } },
	{ 5869, { 0x27, 0x79 } },
	{ 5918, { 0x27, 0x7a } },
	{ 5966, { 0x27, 0x7b } },
	{ 6016, { 0x27, 0x7c } },
	{ 6064, { 0x27, 0x7d } },
	{ 6112, { 0x27, 0x7e } },
	{ 6161, { 0x27, 0x7f } },
	{ 6209, { 0x2f, 0x40 } },
	{ 6306, { 0x2f, 0x41 } },
	{ 6404, { 0x2f, 0x42 } },
	{ 6500, { 0x2f, 0x43 } },
	{ 6597, { 0x2f, 0x44 } },
	{ 6694, { 0x2f, 0x45 } },
	{ 6792, { 0x2f, 0x46 } },
	{ 6888, { 0x2f, 0x47 } },
	{ 6985, { 0x2f, 0x48 } },
	{ 7083, { 0x2f, 0x49 } },
	{ 7180, { 0x2f, 0x4a } },
	{ 7276, { 0x2f, 0x4b } },
	{ 7373, { 0x2f, 0x4c } },
	{ 7471, { 0x2f, 0x4d } },
	{ 7568, { 0x2f, 0x4e } },
	{ 7664, { 0x2f, 0x4f } },
	{ 7761, { 0x2f, 0x50 } },
	{ 7859, { 0x2f, 0x51 } },
	{ 7956, { 0x2f, 0x52 } },
	{ 8052, { 0x2f, 0x53 } },
	{ 8150, { 0x2f, 0x54 } },
	{ 8247, { 0x2f, 0x55 } },
	{ 8344, { 0x2f, 0x56 } },
	{ 8440, { 0x2f, 0x57 } },
	{ 8538, { 0x2f, 0x58 } },
	{ 8635, { 0x2f, 0x59 } },
	{ 8732, { 0x2f, 0x5a } },
	{ 8828, { 0x2f, 0x5b } },
	{ 8926, { 0x2f, 0x5c } },
	{ 9023, { 0x2f, 0x5d } },
	{ 9120, { 0x2f, 0x5e } },
	{ 9217, { 0x2f, 0x5f } },
	{ 9314, { 0x2f, 0x60 } },
	{ 9411, { 0x2f, 0x61 } },
	{ 9508, { 0x2f, 0x62 } },
	{ 9605, { 0x2f, 0x63 } },
	{ 9702, { 0x2f, 0x64 } },
	{ 9799, { 0x2f, 0x65 } },
	{ 9896, { 0x2f, 0x66 } },
	{ 9993, { 0x2f, 0x67 } },
	{ 10090, { 0x2f, 0x68 } },
	{ 10187, { 0x2f, 0x69 } },
	{ 10285, { 0x2f, 0x6a } },
	{ 10381, { 0x2f, 0x6b } },
	{ 10478, { 0x2f, 0x6c } },
	{ 10575, { 0x2f, 0x6d } },
	{ 10673, { 0x2f, 0x6e } },
	{ 10769, { 0x2f, 0x6f } },
	{ 10866, { 0x2f, 0x70 } },
	{ 10963, { 0x2f, 0x71 } },
	{ 11061, { 0x2f, 0x72 } },
	{ 11157, { 0x2f, 0x73 } },
	{ 11254, { 0x2f, 0x74 } },
	{ 11352, { 0x2f, 0x75 } },
	{ 11449, { 0x2f, 0x76 } },
	{ 11545, { 0x2f, 0x77 } },
	{ 11642, { 0x2f, 0x78 } },
	{ 11740, { 0x2f, 0x79 } },
	{ 11837, { 0x2f, 0x7a } },
	{ 11933, { 0x2f, 0x7b } },
	{ 12030, { 0x2f, 0x7c } },
	{ 12128, { 0x2f, 0x7d } },
	{ 12225, { 0x2f, 0x7e } },
	{ 12321, { 0x2f, 0x7f } },
	{ 12419, { 0x3f, 0x40 } },
	{ 12613, { 0x3f, 0x41 } },
	{ 12807, { 0x3f, 0x42 } },
	{ 13001, { 0x3f, 0x43 } },
	{ 13195, { 0x3f, 0x44 } },
	{ 13389, { 0x3f, 0x45 } },
	{ 13583, { 0x3f, 0x46 } },
	{ 13777, { 0x3f, 0x47 } },
	{ 13971, { 0x3f, 0x48 } },
	{ 14166, { 0x3f, 0x49 } },
	{ 14359, { 0x3f, 0x4a } },
	{ 14554, { 0x3f, 0x4b } },
	{ 14747, { 0x3f, 0x4c } },
	{ 14942, { 0x3f, 0x4d } },
	{ 15135, { 0x3f, 0x4e } },
	{ 15330, { 0x3f, 0x4f } },
	{ 15523, { 0x3f, 0x50 } },
	{ 15718, { 0x3f, 0x51 } },
	{ 15911, { 0x3f, 0x52 } },
	{ 16106, { 0x3f, 0x53 } },
	{ 16300, { 0x3f, 0x54 } },
	{ 16494, { 0x3f, 0x55 } },
	{ 16688, { 0x3f, 0x56 } },
	{ 16882, { 0x3f, 0x57 } },
	{ 17076, { 0x3f, 0x58 } },
	{ 17270, { 0x3f, 0x59 } },
	{ 17464, { 0x3f, 0x5a } },
	{ 17658, { 0x3f, 0x5b } },
	{ 17852, { 0x3f, 0x5c } },
	{ 18046, { 0x3f, 0x5d } },
	{ 18240, { 0x3f, 0x5e } },
	{ 18435, { 0x3f, 0x5f } },
	{ 18628, { 0x3f, 0x60 } },
	{ 18823, { 0x3f, 0x61 } },
	{ 19016, { 0x3f, 0x62 } },
	{ 19211, { 0x3f, 0x63 } },
	{ 19404, { 0x3f, 0x64 } },
	{ 19598, { 0x3f, 0x65 } },
	{ 19792, { 0x3f, 0x66 } },
	{ 19987, { 0x3f, 0x67 } },
	{ 20179, { 0x3f, 0x68 } },
	{ 20375, { 0x3f, 0x69 } },
	{ 20569, { 0x3f, 0x6a } },
	{ 20762, { 0x3f, 0x6b } },
	{ 20957, { 0x3f, 0x6c } },
	{ 21151, { 0x3f, 0x6d } },
	{ 21345, { 0x3f, 0x6e } },
	{ 21539, { 0x3f, 0x6f } },
	{ 21733, { 0x3f, 0x70 } },
	{ 21927, { 0x3f, 0x71 } },
	{ 22121, { 0x3f, 0x72 } },
	{ 22316, { 0x3f, 0x73 } },
	{ 22509, { 0x3f, 0x74 } },
	{ 22704, { 0x3f, 0x75 } },
	{ 22897, { 0x3f, 0x76 } },
	{ 23092, { 0x3f, 0x77 } },
	{ 23284, { 0x3f, 0x78 } },
	{ 23480, { 0x3f, 0x79 } },
	{ 23672, { 0x3f, 0x7a } },
	{ 23867, { 0x3f, 0x7b } },
	{ 24061, { 0x3f, 0x7c } },
	{ 24256, { 0x3f, 0x7d } },
	{ 24449, { 0x3f, 0x7e } },
	{ 24644, { 0x3f, 0x7f } },
};

/* 2 lanes, 24 MHz xclk, 792 Mbit/s per lane, 158.4 MHz pixel clock */
static const struct cci_reg_sequence sc500ai_2880x1620_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x36f9), 0x80 },
	{ CCI_REG8(0x3018), 0x32 },
	{ CCI_REG8(0x3019), 0x0c },
	{ CCI_REG8(0x301f), 0x17 },
	{ CCI_REG8(0x3253), 0x0a },
	{ CCI_REG8(0x3301), 0x0a },
	{ CCI_REG8(0x3302), 0x18 },
	{ CCI_REG8(0x3303), 0x10 },
	{ CCI_REG8(0x3304), 0x60 },
	{ CCI_REG8(0x3306), 0x60 },
	{ CCI_REG8(0x3308), 0x10 },
	{ CCI_REG8(0x3309), 0x70 },
	{ CCI_REG8(0x330a), 0x00 },
	{ CCI_REG8(0x330b), 0xf0 },
	{ CCI_REG8(0x330d), 0x18 },
	{ CCI_REG8(0x330e), 0x20 },
	{ CCI_REG8(0x330f), 0x02 },
	{ CCI_REG8(0x3310), 0x02 },
	{ CCI_REG8(0x331c), 0x04 },
	{ CCI_REG8(0x331e), 0x51 },
	{ CCI_REG8(0x331f), 0x61 },
	{ CCI_REG8(0x3320), 0x09 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x334c), 0x08 },
	{ CCI_REG8(0x3356), 0x09 },
	{ CCI_REG8(0x3364), 0x17 },
	{ CCI_REG8(0x336d), 0x03 },
	{ CCI_REG8(0x3390), 0x08 },
	{ CCI_REG8(0x3391), 0x18 },
	{ CCI_REG8(0x3392), 0x38 },
	{ CCI_REG8(0x3393), 0x0a },
	{ CCI_REG8(0x3394), 0x20 },
	{ CCI_REG8(0x3395), 0x20 },
	{ CCI_REG8(0x3396), 0x08 },
	{ CCI_REG8(0x3397), 0x18 },
	{ CCI_REG8(0x3398), 0x38 },
	{ CCI_REG8(0x3399), 0x0a },
	{ CCI_REG8(0x339a), 0x20 },
	{ CCI_REG8(0x339b), 0x20 },
	{ CCI_REG8(0x339c), 0x20 },
	{ CCI_REG8(0x33ac), 0x10 },
	{ CCI_REG8(0x33ae), 0x10 },
	{ CCI_REG8(0x33af), 0x19 },
	{ CCI_REG8(0x360f), 0x01 },
	{ CCI_REG8(0x3622), 0x03 },
	{ CCI_REG8(0x363a), 0x1f },
	{ CCI_REG8(0x363c), 0x40 },
	{ CCI_REG8(0x3651), 0x7d },
	{ CCI_REG8(0x3670), 0x0a },
	{ CCI_REG8(0x3671), 0x07 },
	{ CCI_REG8(0x3672), 0x17 },
	{ CCI_REG8(0x3673), 0x1e },
	{ CCI_REG8(0x3674), 0x82 },
	{ CCI_REG8(0x3675), 0x64 },
	{ CCI_REG8(0x3676), 0x66 },
	{ CCI_REG8(0x367a), 0x48 },
	{ CCI_REG8(0x367b), 0x78 },
	{ CCI_REG8(0x367c), 0x58 },
	{ CCI_REG8(0x367d), 0x78 },
	{ CCI_REG8(0x3690), 0x34 },
	{ CCI_REG8(0x3691), 0x34 },
	{ CCI_REG8(0x3692), 0x54 },
	{ CCI_REG8(0x369c), 0x48 },
	{ CCI_REG8(0x369d), 0x78 },
	{ CCI_REG8(0x36ea), 0x35 },
	{ CCI_REG8(0x36eb), 0x0c },
	{ CCI_REG8(0x36ec), 0x0a },
	{ CCI_REG8(0x36ed), 0x34 },
	{ CCI_REG8(0x36fa), 0xf5 },
	{ CCI_REG8(0x36fb), 0x35 },
	{ CCI_REG8(0x36fc), 0x10 },
	{ CCI_REG8(0x36fd), 0x04 },
	{ CCI_REG8(0x3904), 0x04 },
	{ CCI_REG8(0x3908), 0x41 },
	{ CCI_REG8(0x391d), 0x04 },
	{ CCI_REG8(0x39c2), 0x30 },
	{ CCI_REG8(0x3e01), 0xcd },
	{ CCI_REG8(0x3e02), 0xc0 },
	{ CCI_REG8(0x3e16), 0x00 },
	{ CCI_REG8(0x3e17), 0x80 },
	{ CCI_REG8(0x4500), 0x88 },
	{ CCI_REG8(0x4509), 0x20 },
	{ CCI_REG8(0x4837), 0x14 },
	{ CCI_REG8(0x5799), 0x00 },
	{ CCI_REG8(0x59e0), 0x60 },
	{ CCI_REG8(0x59e1), 0x08 },
	{ CCI_REG8(0x59e2), 0x3f },
	{ CCI_REG8(0x59e3), 0x18 },
	{ CCI_REG8(0x59e4), 0x18 },
	{ CCI_REG8(0x59e5), 0x3f },
	{ CCI_REG8(0x59e7), 0x02 },
	{ CCI_REG8(0x59e8), 0x38 },
	{ CCI_REG8(0x59e9), 0x20 },
	{ CCI_REG8(0x59ea), 0x0c },
	{ CCI_REG8(0x59ec), 0x08 },
	{ CCI_REG8(0x59ed), 0x02 },
	{ CCI_REG8(0x59ee), 0xa0 },
	{ CCI_REG8(0x59ef), 0x08 },
	{ CCI_REG8(0x59f4), 0x18 },
	{ CCI_REG8(0x59f5), 0x10 },
	{ CCI_REG8(0x59f6), 0x0c },
	{ CCI_REG8(0x59f9), 0x02 },
	{ CCI_REG8(0x59fa), 0x18 },
	{ CCI_REG8(0x59fb), 0x10 },
	{ CCI_REG8(0x59fc), 0x0c },
	{ CCI_REG8(0x59ff), 0x02 },
	{ CCI_REG8(0x320e), 0x07 },
	{ CCI_REG8(0x320f), 0xbc },
	{ CCI_REG8(0x36e9), 0x20 },
	{ CCI_REG8(0x36f9), 0x57 },
};

static const s64 sc500ai_link_freqs[] = { SC500AI_LINK_FREQ };

static const char * const sc500ai_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc500ai {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc500ai_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	bool dpc_on;
};

static inline struct sc500ai *to_sc500ai(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc500ai, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc500ai_gain *sc500ai_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc500ai_gains) - 1;

	gain = clamp(gain, SC500AI_GAIN_UNITY, SC500AI_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc500ai_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc500ai_gains[lo];
}

static int sc500ai_set_gain(struct sc500ai *sc500ai, u32 gain)
{
	const struct sc500ai_gain *g = sc500ai_gain_floor(gain);
	u16 reg = g->val[0] << 8 | g->val[1];
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc500ai_gain_regs); i++)
		cci_write(sc500ai->regmap, sc500ai_gain_regs[i], g->val[i], &ret);

	/* On at the high threshold, off only at the low one, as the vendor does */
	if (reg >= SC500AI_DPC_ON && !sc500ai->dpc_on) {
		cci_write(sc500ai->regmap, SC500AI_REG_DPC, 0x07, &ret);
		sc500ai->dpc_on = true;
	} else if (reg <= SC500AI_DPC_OFF && sc500ai->dpc_on) {
		cci_write(sc500ai->regmap, SC500AI_REG_DPC, 0x00, &ret);
		sc500ai->dpc_on = false;
	}

	return ret;
}

static int sc500ai_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc500ai_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc500ai_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc500ai *sc500ai = container_of(ctrl->handler, struct sc500ai, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = min_t(s64, SC500AI_EXPOSURE_MAX,
				    SC500AI_HEIGHT + ctrl->val -
				    SC500AI_EXPOSURE_MARGIN);

		ret = __v4l2_ctrl_modify_range(sc500ai->exposure,
					       sc500ai->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc500ai->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc500ai->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc500ai->regmap, SC500AI_REG_EXPOSURE,
			  ctrl->val << 5, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc500ai_set_gain(sc500ai, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc500ai->regmap, SC500AI_REG_VTS,
			  SC500AI_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc500ai->regmap, SC500AI_REG_FLIP,
				SC500AI_FLIP_MIRROR | SC500AI_FLIP_VFLIP,
				(sc500ai->hflip->val ? SC500AI_FLIP_MIRROR : 0) |
				(sc500ai->vflip->val ? SC500AI_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc500ai->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc500ai_ctrl_ops = {
	.try_ctrl = sc500ai_try_ctrl,
	.s_ctrl = sc500ai_set_ctrl,
};

static int sc500ai_init_controls(struct sc500ai *sc500ai)
{
	struct v4l2_ctrl_handler *hdl = &sc500ai->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc500ai_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC500AI_PIXEL_RATE,
			  SC500AI_PIXEL_RATE, 1, SC500AI_PIXEL_RATE);

	sc500ai->hblank = v4l2_ctrl_new_std(hdl, &sc500ai_ctrl_ops,
					    V4L2_CID_HBLANK,
					   SC500AI_HTS - SC500AI_WIDTH,
					   SC500AI_HTS - SC500AI_WIDTH, 1,
					   SC500AI_HTS - SC500AI_WIDTH);
	if (sc500ai->hblank)
		sc500ai->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc500ai->vblank = v4l2_ctrl_new_std(hdl, &sc500ai_ctrl_ops,
					    V4L2_CID_VBLANK,
					   SC500AI_VTS_MIN - SC500AI_HEIGHT,
					   SC500AI_VTS_MAX - SC500AI_HEIGHT, 1,
					   SC500AI_VTS_DEF - SC500AI_HEIGHT);

	sc500ai->exposure = v4l2_ctrl_new_std(hdl, &sc500ai_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					     SC500AI_EXPOSURE_MIN,
					     SC500AI_VTS_DEF -
					     SC500AI_EXPOSURE_MARGIN, 1,
					     SC500AI_VTS_DEF -
					     SC500AI_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc500ai_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC500AI_GAIN_UNITY, SC500AI_GAIN_MAX, 1,
			  SC500AI_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc500ai->hflip = v4l2_ctrl_new_std(hdl, &sc500ai_ctrl_ops, V4L2_CID_HFLIP,
					   0, 1, 1, 0);
	sc500ai->vflip = v4l2_ctrl_new_std(hdl, &sc500ai_ctrl_ops, V4L2_CID_VFLIP,
					   0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc500ai->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc500ai->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc500ai_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc500ai->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc500ai_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc500ai *sc500ai = to_sc500ai(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc500ai->supplies),
				    sc500ai->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc500ai->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc500ai->supplies),
				       sc500ai->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc500ai->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc500ai->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc500ai->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc500ai->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc500ai_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc500ai *sc500ai = to_sc500ai(sd);

	gpiod_set_value_cansleep(sc500ai->reset_gpio, 1);
	gpiod_set_value_cansleep(sc500ai->pwdn_gpio, 1);
	clk_disable_unprepare(sc500ai->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc500ai->supplies), sc500ai->supplies);

	return 0;
}

static int sc500ai_identify(struct sc500ai *sc500ai)
{
	u64 id;
	int ret;

	ret = cci_read(sc500ai->regmap, SC500AI_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc500ai->dev, ret, "failed to read chip id\n");

	if (id != SC500AI_CHIP_ID)
		return dev_err_probe(sc500ai->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

/* The vendor driver tunes two registers by what 0x3109 and 0x3040 read */
static int sc500ai_tune_revision(struct sc500ai *sc500ai)
{
	u64 val;
	int ret = 0;

	cci_read(sc500ai->regmap, SC500AI_REG_REV_A, &val, &ret);
	cci_write(sc500ai->regmap, SC500AI_REG_TUNE_A, val == 1 ? 0x23 : 0x03, &ret);
	cci_read(sc500ai->regmap, SC500AI_REG_REV_B, &val, &ret);
	cci_write(sc500ai->regmap, SC500AI_REG_TUNE_B, val == 1 ? 0x42 : 0x40, &ret);

	return ret;
}

static int sc500ai_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc500ai *sc500ai = to_sc500ai(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc500ai->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc500ai->regmap, SC500AI_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc500ai->regmap, sc500ai_2880x1620_regs,
				  ARRAY_SIZE(sc500ai_2880x1620_regs), NULL);
	if (ret)
		goto err_put;

	ret = sc500ai_tune_revision(sc500ai);
	if (ret)
		goto err_put;

	/* The sequence leaves 0x5799 off */
	sc500ai->dpc_on = false;

	ret = __v4l2_ctrl_handler_setup(&sc500ai->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc500ai->regmap, SC500AI_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc500ai->dev);

	return ret;
}

static int sc500ai_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc500ai *sc500ai = to_sc500ai(sd);
	int ret;

	ret = cci_write(sc500ai->regmap, SC500AI_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc500ai->dev);

	return ret;
}

static void sc500ai_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC500AI_WIDTH;
	fmt->height = SC500AI_HEIGHT;
	fmt->code = SC500AI_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc500ai_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc500ai_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC500AI_WIDTH;
	crop->height = SC500AI_HEIGHT;

	return 0;
}

static int sc500ai_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc500ai_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc500ai_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC500AI_MBUS_CODE;

	return 0;
}

static int sc500ai_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC500AI_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC500AI_WIDTH;
	fse->max_width = SC500AI_WIDTH;
	fse->min_height = SC500AI_HEIGHT;
	fse->max_height = SC500AI_HEIGHT;

	return 0;
}

static int sc500ai_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC500AI_WIDTH;
		sel->r.height = SC500AI_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc500ai_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc500ai_pad_ops = {
	.enum_mbus_code = sc500ai_enum_mbus_code,
	.enum_frame_size = sc500ai_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc500ai_set_fmt,
	.get_selection = sc500ai_get_selection,
	.enable_streams = sc500ai_enable_streams,
	.disable_streams = sc500ai_disable_streams,
};

static const struct v4l2_subdev_ops sc500ai_subdev_ops = {
	.video = &sc500ai_video_ops,
	.pad = &sc500ai_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc500ai_internal_ops = {
	.init_state = sc500ai_init_state,
};

static int sc500ai_check_endpoint(struct sc500ai *sc500ai)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc500ai->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc500ai->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc500ai->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc500ai->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC500AI_LINK_FREQ)
		ret = dev_err_probe(sc500ai->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC500AI_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc500ai_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc500ai *sc500ai;
	unsigned int i;
	int ret;

	sc500ai = devm_kzalloc(dev, sizeof(*sc500ai), GFP_KERNEL);
	if (!sc500ai)
		return -ENOMEM;

	sc500ai->dev = dev;

	ret = sc500ai_check_endpoint(sc500ai);
	if (ret)
		return ret;

	sc500ai->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc500ai->regmap))
		return dev_err_probe(dev, PTR_ERR(sc500ai->regmap),
				     "failed to init CCI\n");

	sc500ai->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
							SC500AI_XCLK_FREQ);
	if (IS_ERR(sc500ai->xclk))
		return dev_err_probe(dev, PTR_ERR(sc500ai->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc500ai_supply_names); i++)
		sc500ai->supplies[i].supply = sc500ai_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc500ai->supplies),
				      sc500ai->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc500ai->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc500ai->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc500ai->reset_gpio),
				     "failed to get reset gpio\n");

	sc500ai->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(sc500ai->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc500ai->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc500ai->sd, client, &sc500ai_subdev_ops);
	sc500ai->sd.internal_ops = &sc500ai_internal_ops;
	sc500ai->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc500ai->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc500ai->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc500ai->sd.entity, 1, &sc500ai->pad);
	if (ret)
		return ret;

	ret = sc500ai_init_controls(sc500ai);
	if (ret)
		goto err_entity;

	sc500ai->sd.state_lock = sc500ai->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc500ai->sd);
	if (ret)
		goto err_ctrls;

	ret = sc500ai_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc500ai_identify(sc500ai);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc500ai->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc500ai_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc500ai->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc500ai->ctrls);
err_entity:
	media_entity_cleanup(&sc500ai->sd.entity);

	return ret;
}

static void sc500ai_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc500ai *sc500ai = to_sc500ai(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc500ai->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc500ai_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc500ai_pm_ops, sc500ai_power_off,
				 sc500ai_power_on, NULL);

static const struct of_device_id sc500ai_of_match[] = {
	{ .compatible = "smartsens,sc500ai" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc500ai_of_match);

static struct i2c_driver sc500ai_driver = {
	.driver = {
		.name = "sc500ai",
		.of_match_table = sc500ai_of_match,
		.pm = pm_ptr(&sc500ai_pm_ops),
	},
	.probe = sc500ai_probe,
	.remove = sc500ai_remove,
};
module_i2c_driver(sc500ai_driver);

MODULE_DESCRIPTION("SmartSens SC500AI image sensor driver");
MODULE_LICENSE("GPL");
