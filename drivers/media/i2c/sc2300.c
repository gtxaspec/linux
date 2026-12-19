// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC2300 1920x1080 RAW10 parallel (DVP) image sensor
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

#define SC2300_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC2300_REG_STREAM		CCI_REG8(0x0100)
#define SC2300_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC2300_CHIP_ID			0x2300
#define SC2300_REG_VTS			CCI_REG16(0x320e)
#define SC2300_REG_FLIP			CCI_REG8(0x3221)
#define SC2300_FLIP_MIRROR		GENMASK(2, 1)
#define SC2300_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC2300_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC2300_WIDTH			1920
#define SC2300_HEIGHT			1080
#define SC2300_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC2300_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* The pixel clock of the parallel bus */
#define SC2300_PIXEL_RATE		72000000
#define SC2300_HTS			2560
/* The vendor sequence leaves 1125 lines of 2560 pixel clocks (25 fps); 938 is 30 fps */
#define SC2300_VTS_MIN			938
#define SC2300_VTS_DEF			1125
#define SC2300_VTS_MAX			0xffff
#define SC2300_EXPOSURE_MIN		2
#define SC2300_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x3e08, 0x3e09, 0x3620, 0x3622).
 */
#define SC2300_GAIN_UNITY		1024
#define SC2300_GAIN_MAX			77728

struct sc2300_gain {
	u32 gain;
	u8 val[4];
};

static const u32 sc2300_gain_regs[] = {
	CCI_REG8(0x3e08),
	CCI_REG8(0x3e09),
	CCI_REG8(0x3620),
	CCI_REG8(0x3622),
};

static const struct sc2300_gain sc2300_gains[] = {
	{ 1024, { 0x03, 0x20, 0x58, 0x06 } },
	{ 1056, { 0x03, 0x21, 0x58, 0x06 } },
	{ 1084, { 0x03, 0x22, 0x58, 0x06 } },
	{ 1118, { 0x03, 0x23, 0x58, 0x06 } },
	{ 1150, { 0x03, 0x24, 0x58, 0x06 } },
	{ 1179, { 0x03, 0x25, 0x58, 0x06 } },
	{ 1210, { 0x03, 0x26, 0x58, 0x06 } },
	{ 1250, { 0x03, 0x27, 0x58, 0x06 } },
	{ 1284, { 0x03, 0x28, 0x58, 0x06 } },
	{ 1317, { 0x03, 0x29, 0x58, 0x06 } },
	{ 1352, { 0x03, 0x2a, 0x58, 0x06 } },
	{ 1383, { 0x03, 0x2b, 0x58, 0x06 } },
	{ 1415, { 0x03, 0x2c, 0x58, 0x06 } },
	{ 1445, { 0x03, 0x2d, 0x58, 0x06 } },
	{ 1479, { 0x03, 0x2e, 0x58, 0x06 } },
	{ 1510, { 0x03, 0x2f, 0x58, 0x06 } },
	{ 1543, { 0x03, 0x30, 0x58, 0x06 } },
	{ 1574, { 0x03, 0x31, 0x58, 0x06 } },
	{ 1606, { 0x03, 0x32, 0x58, 0x06 } },
	{ 1637, { 0x03, 0x33, 0x58, 0x06 } },
	{ 1669, { 0x03, 0x34, 0x58, 0x06 } },
	{ 1703, { 0x03, 0x35, 0x58, 0x06 } },
	{ 1733, { 0x03, 0x36, 0x58, 0x06 } },
	{ 1765, { 0x03, 0x37, 0x58, 0x06 } },
	{ 1799, { 0x03, 0x38, 0x58, 0x06 } },
	{ 1830, { 0x03, 0x39, 0x58, 0x06 } },
	{ 1863, { 0x03, 0x3a, 0x58, 0x06 } },
	{ 1894, { 0x03, 0x3b, 0x58, 0x06 } },
	{ 1925, { 0x03, 0x3c, 0x58, 0x06 } },
	{ 1958, { 0x03, 0x3d, 0x58, 0x06 } },
	{ 1990, { 0x03, 0x3e, 0x58, 0x06 } },
	{ 2024, { 0x03, 0x3f, 0x58, 0x06 } },
	{ 2048, { 0x07, 0x20, 0x58, 0x02 } },
	{ 2112, { 0x07, 0x21, 0x58, 0x02 } },
	{ 2169, { 0x07, 0x22, 0x58, 0x02 } },
	{ 2235, { 0x07, 0x23, 0x58, 0x02 } },
	{ 2300, { 0x07, 0x24, 0x58, 0x02 } },
	{ 2358, { 0x07, 0x25, 0x58, 0x02 } },
	{ 2420, { 0x07, 0x26, 0x58, 0x02 } },
	{ 2458, { 0x23, 0x20, 0x58, 0x02 } },
	{ 2534, { 0x23, 0x21, 0x58, 0x02 } },
	{ 2603, { 0x23, 0x22, 0x58, 0x02 } },
	{ 2682, { 0x23, 0x23, 0x58, 0x02 } },
	{ 2760, { 0x23, 0x24, 0x58, 0x02 } },
	{ 2830, { 0x23, 0x25, 0x58, 0x02 } },
	{ 2904, { 0x23, 0x26, 0x58, 0x02 } },
	{ 3001, { 0x23, 0x27, 0x58, 0x02 } },
	{ 3081, { 0x23, 0x28, 0x58, 0x02 } },
	{ 3160, { 0x23, 0x29, 0x58, 0x02 } },
	{ 3245, { 0x23, 0x2a, 0x58, 0x02 } },
	{ 3319, { 0x23, 0x2b, 0x58, 0x02 } },
	{ 3396, { 0x23, 0x2c, 0x58, 0x02 } },
	{ 3467, { 0x23, 0x2d, 0x58, 0x02 } },
	{ 3550, { 0x23, 0x2e, 0x58, 0x02 } },
	{ 3624, { 0x23, 0x2f, 0x58, 0x02 } },
	{ 3703, { 0x23, 0x30, 0x58, 0x02 } },
	{ 3777, { 0x23, 0x31, 0x58, 0x02 } },
	{ 3854, { 0x23, 0x32, 0x58, 0x02 } },
	{ 3928, { 0x23, 0x33, 0x58, 0x02 } },
	{ 4005, { 0x23, 0x34, 0x58, 0x02 } },
	{ 4087, { 0x23, 0x35, 0x58, 0x02 } },
	{ 4158, { 0x23, 0x36, 0x58, 0x02 } },
	{ 4235, { 0x23, 0x37, 0x58, 0x02 } },
	{ 4318, { 0x23, 0x38, 0x58, 0x02 } },
	{ 4392, { 0x23, 0x39, 0x58, 0x02 } },
	{ 4471, { 0x23, 0x3a, 0x58, 0x02 } },
	{ 4545, { 0x23, 0x3b, 0x58, 0x02 } },
	{ 4619, { 0x23, 0x3c, 0x58, 0x02 } },
	{ 4699, { 0x23, 0x3d, 0x58, 0x02 } },
	{ 4776, { 0x23, 0x3e, 0x58, 0x02 } },
	{ 4858, { 0x23, 0x3f, 0x58, 0x02 } },
	{ 4915, { 0x27, 0x20, 0x58, 0x02 } },
	{ 5069, { 0x27, 0x21, 0x58, 0x02 } },
	{ 5205, { 0x27, 0x22, 0x58, 0x02 } },
	{ 5364, { 0x27, 0x23, 0x58, 0x02 } },
	{ 5519, { 0x27, 0x24, 0x58, 0x02 } },
	{ 5660, { 0x27, 0x25, 0x58, 0x02 } },
	{ 5808, { 0x27, 0x26, 0x58, 0x02 } },
	{ 6002, { 0x27, 0x27, 0x58, 0x02 } },
	{ 6161, { 0x27, 0x28, 0x58, 0x02 } },
	{ 6320, { 0x27, 0x29, 0x58, 0x02 } },
	{ 6491, { 0x27, 0x2a, 0x58, 0x02 } },
	{ 6639, { 0x27, 0x2b, 0x58, 0x02 } },
	{ 6793, { 0x27, 0x2c, 0x58, 0x02 } },
	{ 6935, { 0x27, 0x2d, 0x58, 0x02 } },
	{ 7100, { 0x27, 0x2e, 0x58, 0x02 } },
	{ 7247, { 0x27, 0x2f, 0x58, 0x02 } },
	{ 7406, { 0x27, 0x30, 0x58, 0x02 } },
	{ 7554, { 0x27, 0x31, 0x58, 0x02 } },
	{ 7708, { 0x27, 0x32, 0x58, 0x02 } },
	{ 7856, { 0x27, 0x33, 0x58, 0x02 } },
	{ 8010, { 0x27, 0x34, 0x58, 0x02 } },
	{ 8175, { 0x27, 0x35, 0x58, 0x02 } },
	{ 8317, { 0x27, 0x36, 0x58, 0x02 } },
	{ 8470, { 0x27, 0x37, 0x58, 0x02 } },
	{ 8635, { 0x27, 0x38, 0x58, 0x02 } },
	{ 8783, { 0x27, 0x39, 0x58, 0x02 } },
	{ 8942, { 0x27, 0x3a, 0x58, 0x02 } },
	{ 9091, { 0x27, 0x3b, 0x58, 0x02 } },
	{ 9238, { 0x27, 0x3c, 0x58, 0x02 } },
	{ 9398, { 0x27, 0x3d, 0x58, 0x02 } },
	{ 9551, { 0x27, 0x3e, 0x58, 0x02 } },
	{ 9716, { 0x27, 0x3f, 0x58, 0x02 } },
	{ 9830, { 0x2f, 0x20, 0x58, 0x02 } },
	{ 10137, { 0x2f, 0x21, 0x58, 0x02 } },
	{ 10410, { 0x2f, 0x22, 0x58, 0x02 } },
	{ 10728, { 0x2f, 0x23, 0x58, 0x02 } },
	{ 11038, { 0x2f, 0x24, 0x58, 0x02 } },
	{ 11320, { 0x2f, 0x25, 0x58, 0x02 } },
	{ 11616, { 0x2f, 0x26, 0x58, 0x02 } },
	{ 12003, { 0x2f, 0x27, 0x58, 0x02 } },
	{ 12322, { 0x2f, 0x28, 0x58, 0x02 } },
	{ 12640, { 0x2f, 0x29, 0x58, 0x02 } },
	{ 12981, { 0x2f, 0x2a, 0x58, 0x02 } },
	{ 13277, { 0x2f, 0x2b, 0x58, 0x02 } },
	{ 13585, { 0x2f, 0x2c, 0x58, 0x02 } },
	{ 13869, { 0x2f, 0x2d, 0x58, 0x02 } },
	{ 14199, { 0x2f, 0x2e, 0x58, 0x02 } },
	{ 14494, { 0x2f, 0x2f, 0x58, 0x02 } },
	{ 14813, { 0x2f, 0x30, 0x58, 0x02 } },
	{ 15109, { 0x2f, 0x31, 0x58, 0x02 } },
	{ 15416, { 0x2f, 0x32, 0x58, 0x02 } },
	{ 15712, { 0x2f, 0x33, 0x58, 0x02 } },
	{ 16019, { 0x2f, 0x34, 0x58, 0x02 } },
	{ 16349, { 0x2f, 0x35, 0x58, 0x02 } },
	{ 16633, { 0x2f, 0x36, 0x58, 0x02 } },
	{ 16941, { 0x2f, 0x37, 0x58, 0x02 } },
	{ 17270, { 0x2f, 0x38, 0x58, 0x02 } },
	{ 17567, { 0x2f, 0x39, 0x58, 0x02 } },
	{ 17884, { 0x2f, 0x3a, 0x58, 0x02 } },
	{ 18181, { 0x2f, 0x3b, 0x58, 0x02 } },
	{ 18476, { 0x2f, 0x3c, 0x58, 0x02 } },
	{ 18795, { 0x2f, 0x3d, 0x58, 0x02 } },
	{ 19102, { 0x2f, 0x3e, 0x58, 0x02 } },
	{ 19432, { 0x2f, 0x3f, 0x58, 0x02 } },
	{ 19660, { 0x3f, 0x20, 0x58, 0x02 } },
	{ 20274, { 0x3f, 0x21, 0x58, 0x02 } },
	{ 20820, { 0x3f, 0x22, 0x58, 0x02 } },
	{ 21457, { 0x3f, 0x23, 0x58, 0x02 } },
	{ 22076, { 0x3f, 0x24, 0x58, 0x02 } },
	{ 22640, { 0x3f, 0x25, 0x58, 0x02 } },
	{ 23232, { 0x3f, 0x26, 0x58, 0x02 } },
	{ 24006, { 0x3f, 0x27, 0x58, 0x02 } },
	{ 24643, { 0x3f, 0x28, 0x58, 0x02 } },
	{ 25280, { 0x3f, 0x29, 0x58, 0x02 } },
	{ 25963, { 0x3f, 0x2a, 0x58, 0x02 } },
	{ 26554, { 0x3f, 0x2b, 0x58, 0x02 } },
	{ 27170, { 0x3f, 0x2c, 0x58, 0x02 } },
	{ 27738, { 0x3f, 0x2d, 0x58, 0x02 } },
	{ 28398, { 0x3f, 0x2e, 0x58, 0x02 } },
	{ 28988, { 0x3f, 0x2f, 0x58, 0x02 } },
	{ 29625, { 0x3f, 0x30, 0x58, 0x02 } },
	{ 30217, { 0x3f, 0x31, 0x58, 0x02 } },
	{ 30832, { 0x3f, 0x32, 0x58, 0x02 } },
	{ 31424, { 0x3f, 0x33, 0x58, 0x02 } },
	{ 32037, { 0x3f, 0x34, 0x58, 0x02 } },
	{ 32698, { 0x3f, 0x35, 0x58, 0x02 } },
	{ 33266, { 0x3f, 0x36, 0x58, 0x02 } },
	{ 33881, { 0x3f, 0x37, 0x58, 0x02 } },
	{ 34540, { 0x3f, 0x38, 0x58, 0x02 } },
	{ 35133, { 0x3f, 0x39, 0x58, 0x02 } },
	{ 35769, { 0x3f, 0x3a, 0x58, 0x02 } },
	{ 36361, { 0x3f, 0x3b, 0x58, 0x02 } },
	{ 36952, { 0x3f, 0x3c, 0x58, 0x02 } },
	{ 37590, { 0x3f, 0x3d, 0x58, 0x02 } },
	{ 38204, { 0x3f, 0x3e, 0x58, 0x02 } },
	{ 38864, { 0x3f, 0x3f, 0x58, 0x02 } },
	{ 39319, { 0x7f, 0x20, 0x58, 0x02 } },
	{ 40548, { 0x7f, 0x21, 0x58, 0x02 } },
	{ 41639, { 0x7f, 0x22, 0x58, 0x02 } },
	{ 42913, { 0x7f, 0x23, 0x58, 0x02 } },
	{ 44152, { 0x7f, 0x24, 0x58, 0x02 } },
	{ 45280, { 0x7f, 0x25, 0x58, 0x02 } },
	{ 46463, { 0x7f, 0x26, 0x58, 0x02 } },
	{ 48011, { 0x7f, 0x27, 0x58, 0x02 } },
	{ 49286, { 0x7f, 0x28, 0x58, 0x02 } },
	{ 50560, { 0x7f, 0x29, 0x58, 0x02 } },
	{ 51925, { 0x7f, 0x2a, 0x58, 0x02 } },
	{ 53108, { 0x7f, 0x2b, 0x58, 0x02 } },
	{ 54339, { 0x7f, 0x2c, 0x58, 0x02 } },
	{ 55475, { 0x7f, 0x2d, 0x58, 0x02 } },
	{ 56796, { 0x7f, 0x2e, 0x58, 0x02 } },
	{ 57976, { 0x7f, 0x2f, 0x58, 0x02 } },
	{ 59250, { 0x7f, 0x30, 0x58, 0x02 } },
	{ 60433, { 0x7f, 0x31, 0x58, 0x02 } },
	{ 61664, { 0x7f, 0x32, 0x58, 0x02 } },
	{ 62847, { 0x7f, 0x33, 0x58, 0x02 } },
	{ 64074, { 0x7f, 0x34, 0x58, 0x02 } },
	{ 65395, { 0x7f, 0x35, 0x58, 0x02 } },
	{ 66531, { 0x7f, 0x36, 0x58, 0x02 } },
	{ 67761, { 0x7f, 0x37, 0x58, 0x02 } },
	{ 69080, { 0x7f, 0x38, 0x58, 0x02 } },
	{ 70265, { 0x7f, 0x39, 0x58, 0x02 } },
	{ 71536, { 0x7f, 0x3a, 0x58, 0x02 } },
	{ 72722, { 0x7f, 0x3b, 0x58, 0x02 } },
	{ 73904, { 0x7f, 0x3c, 0x58, 0x02 } },
	{ 75179, { 0x7f, 0x3d, 0x58, 0x02 } },
	{ 76408, { 0x7f, 0x3e, 0x58, 0x02 } },
	{ 77728, { 0x7f, 0x3f, 0x58, 0x02 } },
};

/* 1080p, 24 MHz xclk, 72 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence sc2300_1920x1080_regs[] = {
	{ CCI_REG8(0x3e03), 0x03 },
	{ CCI_REG8(0x3620), 0x44 },
	{ CCI_REG8(0x3627), 0x04 },
	{ CCI_REG8(0x3621), 0x28 },
	{ CCI_REG8(0x3641), 0x03 },
	{ CCI_REG8(0x3d08), 0x01 },
	{ CCI_REG8(0x3640), 0x01 },
	{ CCI_REG8(0x3300), 0x20 },
	{ CCI_REG8(0x3e03), 0x0b },
	{ CCI_REG8(0x3635), 0x88 },
	{ CCI_REG8(0x320c), 0x0a },
	{ CCI_REG8(0x320d), 0x50 },
	{ CCI_REG8(0x320e), 0x04 },
	{ CCI_REG8(0x320f), 0x65 },
	{ CCI_REG8(0x3e0f), 0x05 },
	{ CCI_REG8(0x3305), 0x00 },
	{ CCI_REG8(0x3306), 0xd0 },
	{ CCI_REG8(0x330a), 0x02 },
	{ CCI_REG8(0x330b), 0x38 },
	{ CCI_REG8(0x363a), 0x06 },
	{ CCI_REG8(0x3632), 0x42 },
	{ CCI_REG8(0x3622), 0x02 },
	{ CCI_REG8(0x3630), 0x48 },
	{ CCI_REG8(0x3631), 0x80 },
	{ CCI_REG8(0x3334), 0xc0 },
	{ CCI_REG8(0x3e0e), 0x06 },
	{ CCI_REG8(0x3637), 0x83 },
	{ CCI_REG8(0x3638), 0x83 },
	{ CCI_REG8(0x3620), 0x46 },
	{ CCI_REG8(0x3035), 0xca },
	{ CCI_REG8(0x330b), 0x78 },
	{ CCI_REG8(0x3416), 0x44 },
	{ CCI_REG8(0x363a), 0x04 },
	{ CCI_REG8(0x3e09), 0x20 },
	{ CCI_REG8(0x337f), 0x03 },
	{ CCI_REG8(0x3368), 0x04 },
	{ CCI_REG8(0x3369), 0x00 },
	{ CCI_REG8(0x336a), 0x00 },
	{ CCI_REG8(0x336b), 0x00 },
	{ CCI_REG8(0x3367), 0x08 },
	{ CCI_REG8(0x330e), 0x80 },
	{ CCI_REG8(0x3620), 0x58 },
	{ CCI_REG8(0x3632), 0x41 },
	{ CCI_REG8(0x3639), 0x04 },
	{ CCI_REG8(0x363a), 0x08 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3e01), 0x8c },
	{ CCI_REG8(0x3e14), 0xb0 },
	{ CCI_REG8(0x3038), 0x41 },
	{ CCI_REG8(0x3309), 0x30 },
	{ CCI_REG8(0x331f), 0x27 },
	{ CCI_REG8(0x3321), 0x2a },
	{ CCI_REG8(0x3620), 0x54 },
	{ CCI_REG8(0x3627), 0x03 },
	{ CCI_REG8(0x3632), 0x40 },
	{ CCI_REG8(0x363a), 0x07 },
	{ CCI_REG8(0x3635), 0x80 },
	{ CCI_REG8(0x3621), 0x28 },
	{ CCI_REG8(0x3626), 0x30 },
	{ CCI_REG8(0x3633), 0xf4 },
	{ CCI_REG8(0x3632), 0x00 },
	{ CCI_REG8(0x3630), 0x4f },
	{ CCI_REG8(0x3637), 0x84 },
	{ CCI_REG8(0x3670), 0x20 },
	{ CCI_REG8(0x3683), 0x88 },
	{ CCI_REG8(0x3684), 0x84 },
	{ CCI_REG8(0x3685), 0x80 },
	{ CCI_REG8(0x369a), 0x07 },
	{ CCI_REG8(0x369b), 0x0f },
	{ CCI_REG8(0x330e), 0x30 },
	{ CCI_REG8(0x3208), 0x07 },
	{ CCI_REG8(0x3209), 0x80 },
	{ CCI_REG8(0x320a), 0x04 },
	{ CCI_REG8(0x320b), 0x38 },
	{ CCI_REG8(0x320c), 0x0a },
	{ CCI_REG8(0x320d), 0x00 },
	{ CCI_REG8(0x3039), 0x31 },
	{ CCI_REG8(0x303a), 0xa6 },
	{ CCI_REG8(0x3306), 0x90 },
	{ CCI_REG8(0x330b), 0x78 },
};

static const char * const sc2300_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc2300 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc2300_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc2300 *to_sc2300(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc2300, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc2300_gain *sc2300_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc2300_gains) - 1;

	gain = clamp(gain, SC2300_GAIN_UNITY, SC2300_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc2300_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc2300_gains[lo];
}

static int sc2300_set_gain(struct sc2300 *sc2300, u32 gain)
{
	const struct sc2300_gain *g = sc2300_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc2300_gain_regs); i++)
		cci_write(sc2300->regmap, sc2300_gain_regs[i], g->val[i], &ret);

	return ret;
}

static int sc2300_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc2300_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc2300_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc2300 *sc2300 = container_of(ctrl->handler, struct sc2300, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC2300_HEIGHT + ctrl->val - SC2300_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc2300->exposure,
					       sc2300->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc2300->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc2300->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc2300->regmap, SC2300_REG_EXPOSURE,
			  ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc2300_set_gain(sc2300, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc2300->regmap, SC2300_REG_VTS,
			  SC2300_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc2300->regmap, SC2300_REG_FLIP,
				SC2300_FLIP_MIRROR | SC2300_FLIP_VFLIP,
				(sc2300->hflip->val ? SC2300_FLIP_MIRROR : 0) |
				(sc2300->vflip->val ? SC2300_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc2300->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc2300_ctrl_ops = {
	.try_ctrl = sc2300_try_ctrl,
	.s_ctrl = sc2300_set_ctrl,
};

static int sc2300_init_controls(struct sc2300 *sc2300)
{
	struct v4l2_ctrl_handler *hdl = &sc2300->ctrls;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC2300_PIXEL_RATE,
			  SC2300_PIXEL_RATE, 1, SC2300_PIXEL_RATE);

	sc2300->hblank = v4l2_ctrl_new_std(hdl, &sc2300_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC2300_HTS - SC2300_WIDTH,
					   SC2300_HTS - SC2300_WIDTH, 1,
					   SC2300_HTS - SC2300_WIDTH);
	if (sc2300->hblank)
		sc2300->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc2300->vblank = v4l2_ctrl_new_std(hdl, &sc2300_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC2300_VTS_MIN - SC2300_HEIGHT,
					   SC2300_VTS_MAX - SC2300_HEIGHT, 1,
					   SC2300_VTS_DEF - SC2300_HEIGHT);

	sc2300->exposure = v4l2_ctrl_new_std(hdl, &sc2300_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC2300_EXPOSURE_MIN,
					     SC2300_VTS_DEF -
					     SC2300_EXPOSURE_MARGIN, 1,
					     SC2300_VTS_DEF -
					     SC2300_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc2300_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC2300_GAIN_UNITY, SC2300_GAIN_MAX, 1,
			  SC2300_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc2300->hflip = v4l2_ctrl_new_std(hdl, &sc2300_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc2300->vflip = v4l2_ctrl_new_std(hdl, &sc2300_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc2300->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc2300->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc2300_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc2300->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc2300_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2300 *sc2300 = to_sc2300(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc2300->supplies),
				    sc2300->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc2300->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc2300->supplies),
				       sc2300->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc2300->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc2300->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc2300->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc2300->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc2300_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2300 *sc2300 = to_sc2300(sd);

	gpiod_set_value_cansleep(sc2300->reset_gpio, 1);
	gpiod_set_value_cansleep(sc2300->pwdn_gpio, 1);
	clk_disable_unprepare(sc2300->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc2300->supplies), sc2300->supplies);

	return 0;
}

static int sc2300_identify(struct sc2300 *sc2300)
{
	u64 id;
	int ret;

	ret = cci_read(sc2300->regmap, SC2300_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc2300->dev, ret, "failed to read chip id\n");

	if (id != SC2300_CHIP_ID)
		return dev_err_probe(sc2300->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc2300_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc2300 *sc2300 = to_sc2300(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc2300->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc2300->regmap, SC2300_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc2300->regmap, sc2300_1920x1080_regs,
				  ARRAY_SIZE(sc2300_1920x1080_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc2300->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc2300->regmap, SC2300_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc2300->dev);

	return ret;
}

static int sc2300_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc2300 *sc2300 = to_sc2300(sd);
	int ret;

	ret = cci_write(sc2300->regmap, SC2300_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc2300->dev);

	return ret;
}

static void sc2300_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC2300_WIDTH;
	fmt->height = SC2300_HEIGHT;
	fmt->code = SC2300_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc2300_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc2300_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC2300_WIDTH;
	crop->height = SC2300_HEIGHT;

	return 0;
}

static int sc2300_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc2300_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc2300_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC2300_MBUS_CODE;

	return 0;
}

static int sc2300_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC2300_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC2300_WIDTH;
	fse->max_width = SC2300_WIDTH;
	fse->min_height = SC2300_HEIGHT;
	fse->max_height = SC2300_HEIGHT;

	return 0;
}

static int sc2300_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC2300_WIDTH;
		sel->r.height = SC2300_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc2300_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc2300_pad_ops = {
	.enum_mbus_code = sc2300_enum_mbus_code,
	.enum_frame_size = sc2300_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc2300_set_fmt,
	.get_selection = sc2300_get_selection,
	.enable_streams = sc2300_enable_streams,
	.disable_streams = sc2300_disable_streams,
};

static const struct v4l2_subdev_ops sc2300_subdev_ops = {
	.video = &sc2300_video_ops,
	.pad = &sc2300_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc2300_internal_ops = {
	.init_state = sc2300_init_state,
};

static int sc2300_check_endpoint(struct sc2300 *sc2300)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc2300->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc2300->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc2300->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(sc2300->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int sc2300_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc2300 *sc2300;
	unsigned int i;
	int ret;

	sc2300 = devm_kzalloc(dev, sizeof(*sc2300), GFP_KERNEL);
	if (!sc2300)
		return -ENOMEM;

	sc2300->dev = dev;

	ret = sc2300_check_endpoint(sc2300);
	if (ret)
		return ret;

	sc2300->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc2300->regmap))
		return dev_err_probe(dev, PTR_ERR(sc2300->regmap),
				     "failed to init CCI\n");

	sc2300->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC2300_XCLK_FREQ);
	if (IS_ERR(sc2300->xclk))
		return dev_err_probe(dev, PTR_ERR(sc2300->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc2300_supply_names); i++)
		sc2300->supplies[i].supply = sc2300_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc2300->supplies),
				      sc2300->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc2300->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc2300->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2300->reset_gpio),
				     "failed to get reset gpio\n");

	sc2300->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc2300->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2300->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc2300->sd, client, &sc2300_subdev_ops);
	sc2300->sd.internal_ops = &sc2300_internal_ops;
	sc2300->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc2300->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc2300->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc2300->sd.entity, 1, &sc2300->pad);
	if (ret)
		return ret;

	ret = sc2300_init_controls(sc2300);
	if (ret)
		goto err_entity;

	sc2300->sd.state_lock = sc2300->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc2300->sd);
	if (ret)
		goto err_ctrls;

	ret = sc2300_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc2300_identify(sc2300);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc2300->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc2300_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc2300->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc2300->ctrls);
err_entity:
	media_entity_cleanup(&sc2300->sd.entity);

	return ret;
}

static void sc2300_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc2300 *sc2300 = to_sc2300(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc2300->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc2300_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc2300_pm_ops, sc2300_power_off,
				 sc2300_power_on, NULL);

static const struct of_device_id sc2300_of_match[] = {
	{ .compatible = "smartsens,sc2300" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc2300_of_match);

static struct i2c_driver sc2300_driver = {
	.driver = {
		.name = "sc2300",
		.of_match_table = sc2300_of_match,
		.pm = pm_ptr(&sc2300_pm_ops),
	},
	.probe = sc2300_probe,
	.remove = sc2300_remove,
};
module_i2c_driver(sc2300_driver);

MODULE_DESCRIPTION("SmartSens SC2300 image sensor driver");
MODULE_LICENSE("GPL");
