// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC3335 2304x1296 RAW10 MIPI CSI-2 image sensor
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

#define SC3335_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC3335_REG_STREAM		CCI_REG8(0x0100)
#define SC3335_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC3335_CHIP_ID			0xcc1a
#define SC3335_REG_VTS			CCI_REG16(0x320e)
#define SC3335_REG_FLIP			CCI_REG8(0x3221)
#define SC3335_FLIP_MIRROR		GENMASK(2, 1)
#define SC3335_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in half lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC3335_REG_LOGIC		CCI_REG8(0x3109)
#define SC3335_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC3335_WIDTH			2304
#define SC3335_HEIGHT			1296
#define SC3335_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC3335_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 510 Mbit/s carry 102.0 Mpixel/s of RAW10 */
#define SC3335_LINK_FREQ		255000000
#define SC3335_PIXEL_RATE		102000000
#define SC3335_HTS			2500
/*
 * 1360 lines of 2500 pixel clocks make 30 fps, the fastest the sensor mode
 * runs; the vendor sequence leaves 1632 (25 fps)
 */
#define SC3335_VTS_MIN			1360
#define SC3335_VTS_DEF			1632
#define SC3335_VTS_MAX			0xffff
#define SC3335_EXPOSURE_MIN		2
#define SC3335_EXPOSURE_MARGIN		5
/* The exposure is written shifted left by 5 into a 20 bit register */
#define SC3335_EXPOSURE_MAX		0x7fff

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x3e08, 0x3e09, 0x363c, 0x330e, 0x5799).
 */
#define SC3335_GAIN_UNITY		1024
#define SC3335_GAIN_MAX			16255

struct sc3335_gain {
	u32 gain;
	u8 val[5];
};

static const u32 sc3335_gain_regs[] = {
	CCI_REG8(0x3e08),
	CCI_REG8(0x3e09),
	CCI_REG8(0x363c),
	CCI_REG8(0x330e),
	CCI_REG8(0x5799),
};

static const struct sc3335_gain sc3335_gains[] = {
	{ 1024, { 0x03, 0x40, 0x05, 0x29, 0x00 } },
	{ 1040, { 0x03, 0x41, 0x05, 0x29, 0x00 } },
	{ 1056, { 0x03, 0x42, 0x05, 0x29, 0x00 } },
	{ 1072, { 0x03, 0x43, 0x05, 0x29, 0x00 } },
	{ 1089, { 0x03, 0x44, 0x05, 0x29, 0x00 } },
	{ 1104, { 0x03, 0x45, 0x05, 0x29, 0x00 } },
	{ 1120, { 0x03, 0x46, 0x05, 0x29, 0x00 } },
	{ 1136, { 0x03, 0x47, 0x05, 0x29, 0x00 } },
	{ 1152, { 0x03, 0x48, 0x05, 0x29, 0x00 } },
	{ 1168, { 0x03, 0x49, 0x05, 0x29, 0x00 } },
	{ 1184, { 0x03, 0x4a, 0x05, 0x29, 0x00 } },
	{ 1200, { 0x03, 0x4b, 0x05, 0x29, 0x00 } },
	{ 1216, { 0x03, 0x4c, 0x05, 0x29, 0x00 } },
	{ 1232, { 0x03, 0x4d, 0x05, 0x29, 0x00 } },
	{ 1248, { 0x03, 0x4e, 0x05, 0x29, 0x00 } },
	{ 1264, { 0x03, 0x4f, 0x05, 0x29, 0x00 } },
	{ 1280, { 0x03, 0x50, 0x05, 0x29, 0x00 } },
	{ 1296, { 0x03, 0x51, 0x05, 0x29, 0x00 } },
	{ 1312, { 0x03, 0x52, 0x05, 0x29, 0x00 } },
	{ 1328, { 0x03, 0x53, 0x05, 0x29, 0x00 } },
	{ 1344, { 0x03, 0x54, 0x05, 0x29, 0x00 } },
	{ 1360, { 0x03, 0x55, 0x05, 0x29, 0x00 } },
	{ 1376, { 0x03, 0x56, 0x05, 0x29, 0x00 } },
	{ 1392, { 0x03, 0x57, 0x05, 0x29, 0x00 } },
	{ 1408, { 0x03, 0x58, 0x05, 0x29, 0x00 } },
	{ 1424, { 0x03, 0x59, 0x05, 0x29, 0x00 } },
	{ 1440, { 0x03, 0x5a, 0x05, 0x29, 0x00 } },
	{ 1456, { 0x03, 0x5b, 0x05, 0x29, 0x00 } },
	{ 1472, { 0x03, 0x5c, 0x05, 0x29, 0x00 } },
	{ 1488, { 0x03, 0x5d, 0x05, 0x29, 0x00 } },
	{ 1504, { 0x03, 0x5e, 0x05, 0x29, 0x00 } },
	{ 1520, { 0x03, 0x5f, 0x05, 0x29, 0x00 } },
	{ 1536, { 0x03, 0x60, 0x05, 0x29, 0x00 } },
	{ 1552, { 0x03, 0x61, 0x05, 0x29, 0x00 } },
	{ 1568, { 0x03, 0x62, 0x05, 0x29, 0x00 } },
	{ 1584, { 0x03, 0x63, 0x05, 0x29, 0x00 } },
	{ 1600, { 0x03, 0x64, 0x05, 0x29, 0x00 } },
	{ 1616, { 0x03, 0x65, 0x05, 0x29, 0x00 } },
	{ 1632, { 0x03, 0x66, 0x05, 0x29, 0x00 } },
	{ 1648, { 0x03, 0x67, 0x05, 0x29, 0x00 } },
	{ 1664, { 0x03, 0x68, 0x05, 0x29, 0x00 } },
	{ 1680, { 0x03, 0x69, 0x05, 0x29, 0x00 } },
	{ 1696, { 0x03, 0x6a, 0x05, 0x29, 0x00 } },
	{ 1712, { 0x03, 0x6b, 0x05, 0x29, 0x00 } },
	{ 1728, { 0x03, 0x6c, 0x05, 0x29, 0x00 } },
	{ 1744, { 0x03, 0x6d, 0x05, 0x29, 0x00 } },
	{ 1760, { 0x03, 0x6e, 0x05, 0x29, 0x00 } },
	{ 1776, { 0x03, 0x6f, 0x05, 0x29, 0x00 } },
	{ 1792, { 0x03, 0x70, 0x05, 0x29, 0x00 } },
	{ 1808, { 0x03, 0x71, 0x05, 0x29, 0x00 } },
	{ 1824, { 0x03, 0x72, 0x05, 0x29, 0x00 } },
	{ 1840, { 0x03, 0x73, 0x05, 0x29, 0x00 } },
	{ 1856, { 0x03, 0x74, 0x05, 0x29, 0x00 } },
	{ 1872, { 0x03, 0x75, 0x05, 0x29, 0x00 } },
	{ 1888, { 0x03, 0x76, 0x05, 0x29, 0x00 } },
	{ 1904, { 0x03, 0x77, 0x05, 0x29, 0x00 } },
	{ 1920, { 0x03, 0x78, 0x05, 0x29, 0x00 } },
	{ 1936, { 0x03, 0x79, 0x05, 0x29, 0x00 } },
	{ 1952, { 0x03, 0x7a, 0x05, 0x29, 0x00 } },
	{ 1968, { 0x03, 0x7b, 0x05, 0x29, 0x00 } },
	{ 1984, { 0x03, 0x7c, 0x05, 0x29, 0x00 } },
	{ 2000, { 0x03, 0x7d, 0x05, 0x29, 0x00 } },
	{ 2016, { 0x03, 0x7e, 0x05, 0x29, 0x00 } },
	{ 2032, { 0x03, 0x7f, 0x05, 0x29, 0x00 } },
	{ 2048, { 0x07, 0x40, 0x07, 0x25, 0x00 } },
	{ 2080, { 0x07, 0x41, 0x07, 0x25, 0x00 } },
	{ 2112, { 0x07, 0x42, 0x07, 0x25, 0x00 } },
	{ 2144, { 0x07, 0x43, 0x07, 0x25, 0x00 } },
	{ 2176, { 0x07, 0x44, 0x07, 0x25, 0x00 } },
	{ 2208, { 0x07, 0x45, 0x07, 0x25, 0x00 } },
	{ 2240, { 0x07, 0x46, 0x07, 0x25, 0x00 } },
	{ 2272, { 0x07, 0x47, 0x07, 0x25, 0x00 } },
	{ 2304, { 0x07, 0x48, 0x07, 0x25, 0x00 } },
	{ 2336, { 0x07, 0x49, 0x07, 0x25, 0x00 } },
	{ 2368, { 0x07, 0x4a, 0x07, 0x25, 0x00 } },
	{ 2400, { 0x07, 0x4b, 0x07, 0x25, 0x00 } },
	{ 2432, { 0x07, 0x4c, 0x07, 0x25, 0x00 } },
	{ 2464, { 0x07, 0x4d, 0x07, 0x25, 0x00 } },
	{ 2496, { 0x07, 0x4e, 0x07, 0x25, 0x00 } },
	{ 2528, { 0x07, 0x4f, 0x07, 0x25, 0x00 } },
	{ 2560, { 0x07, 0x50, 0x07, 0x25, 0x00 } },
	{ 2592, { 0x07, 0x51, 0x07, 0x25, 0x00 } },
	{ 2624, { 0x07, 0x52, 0x07, 0x25, 0x00 } },
	{ 2656, { 0x07, 0x53, 0x07, 0x25, 0x00 } },
	{ 2688, { 0x07, 0x54, 0x07, 0x25, 0x00 } },
	{ 2720, { 0x07, 0x55, 0x07, 0x25, 0x00 } },
	{ 2752, { 0x07, 0x56, 0x07, 0x25, 0x00 } },
	{ 2784, { 0x07, 0x57, 0x07, 0x25, 0x00 } },
	{ 2816, { 0x07, 0x58, 0x07, 0x25, 0x00 } },
	{ 2848, { 0x07, 0x59, 0x07, 0x25, 0x00 } },
	{ 2880, { 0x07, 0x5a, 0x07, 0x25, 0x00 } },
	{ 2912, { 0x07, 0x5b, 0x07, 0x25, 0x00 } },
	{ 2944, { 0x07, 0x5c, 0x07, 0x25, 0x00 } },
	{ 2976, { 0x07, 0x5d, 0x07, 0x25, 0x00 } },
	{ 3008, { 0x07, 0x5e, 0x07, 0x25, 0x00 } },
	{ 3040, { 0x07, 0x5f, 0x07, 0x25, 0x00 } },
	{ 3072, { 0x07, 0x60, 0x07, 0x25, 0x00 } },
	{ 3104, { 0x07, 0x61, 0x07, 0x25, 0x00 } },
	{ 3136, { 0x07, 0x62, 0x07, 0x25, 0x00 } },
	{ 3168, { 0x07, 0x63, 0x07, 0x25, 0x00 } },
	{ 3200, { 0x07, 0x64, 0x07, 0x25, 0x00 } },
	{ 3232, { 0x07, 0x65, 0x07, 0x25, 0x00 } },
	{ 3264, { 0x07, 0x66, 0x07, 0x25, 0x00 } },
	{ 3296, { 0x07, 0x67, 0x07, 0x25, 0x00 } },
	{ 3328, { 0x07, 0x68, 0x07, 0x25, 0x00 } },
	{ 3360, { 0x07, 0x69, 0x07, 0x25, 0x00 } },
	{ 3392, { 0x07, 0x6a, 0x07, 0x25, 0x00 } },
	{ 3424, { 0x07, 0x6b, 0x07, 0x25, 0x00 } },
	{ 3456, { 0x07, 0x6c, 0x07, 0x25, 0x00 } },
	{ 3488, { 0x07, 0x6d, 0x07, 0x25, 0x00 } },
	{ 3520, { 0x07, 0x6e, 0x07, 0x25, 0x00 } },
	{ 3552, { 0x07, 0x6f, 0x07, 0x25, 0x00 } },
	{ 3584, { 0x07, 0x70, 0x07, 0x25, 0x00 } },
	{ 3616, { 0x07, 0x71, 0x07, 0x25, 0x00 } },
	{ 3648, { 0x07, 0x72, 0x07, 0x25, 0x00 } },
	{ 3680, { 0x07, 0x73, 0x07, 0x25, 0x00 } },
	{ 3712, { 0x07, 0x74, 0x07, 0x25, 0x00 } },
	{ 3744, { 0x07, 0x75, 0x07, 0x25, 0x00 } },
	{ 3776, { 0x07, 0x76, 0x07, 0x25, 0x00 } },
	{ 3808, { 0x07, 0x77, 0x07, 0x25, 0x00 } },
	{ 3840, { 0x07, 0x78, 0x07, 0x25, 0x00 } },
	{ 3872, { 0x07, 0x79, 0x07, 0x25, 0x00 } },
	{ 3904, { 0x07, 0x7a, 0x07, 0x25, 0x00 } },
	{ 3936, { 0x07, 0x7b, 0x07, 0x25, 0x00 } },
	{ 3968, { 0x07, 0x7c, 0x07, 0x25, 0x00 } },
	{ 4000, { 0x07, 0x7d, 0x07, 0x25, 0x00 } },
	{ 4032, { 0x07, 0x7e, 0x07, 0x25, 0x00 } },
	{ 4064, { 0x07, 0x7f, 0x07, 0x25, 0x00 } },
	{ 4096, { 0x0f, 0x40, 0x07, 0x25, 0x00 } },
	{ 4160, { 0x0f, 0x41, 0x07, 0x25, 0x00 } },
	{ 4224, { 0x0f, 0x42, 0x07, 0x25, 0x00 } },
	{ 4288, { 0x0f, 0x43, 0x07, 0x25, 0x00 } },
	{ 4352, { 0x0f, 0x44, 0x07, 0x25, 0x00 } },
	{ 4416, { 0x0f, 0x45, 0x07, 0x25, 0x00 } },
	{ 4480, { 0x0f, 0x46, 0x07, 0x25, 0x00 } },
	{ 4544, { 0x0f, 0x47, 0x07, 0x25, 0x00 } },
	{ 4608, { 0x0f, 0x48, 0x07, 0x25, 0x00 } },
	{ 4672, { 0x0f, 0x49, 0x07, 0x25, 0x00 } },
	{ 4736, { 0x0f, 0x4a, 0x07, 0x25, 0x00 } },
	{ 4800, { 0x0f, 0x4b, 0x07, 0x25, 0x00 } },
	{ 4864, { 0x0f, 0x4c, 0x07, 0x25, 0x00 } },
	{ 4928, { 0x0f, 0x4d, 0x07, 0x25, 0x00 } },
	{ 4992, { 0x0f, 0x4e, 0x07, 0x25, 0x00 } },
	{ 5056, { 0x0f, 0x4f, 0x07, 0x25, 0x00 } },
	{ 5120, { 0x0f, 0x50, 0x07, 0x25, 0x00 } },
	{ 5184, { 0x0f, 0x51, 0x07, 0x25, 0x00 } },
	{ 5248, { 0x0f, 0x52, 0x07, 0x25, 0x00 } },
	{ 5312, { 0x0f, 0x53, 0x07, 0x25, 0x00 } },
	{ 5376, { 0x0f, 0x54, 0x07, 0x25, 0x00 } },
	{ 5440, { 0x0f, 0x55, 0x07, 0x25, 0x00 } },
	{ 5504, { 0x0f, 0x56, 0x07, 0x25, 0x00 } },
	{ 5568, { 0x0f, 0x57, 0x07, 0x25, 0x00 } },
	{ 5632, { 0x0f, 0x58, 0x07, 0x25, 0x00 } },
	{ 5696, { 0x0f, 0x59, 0x07, 0x25, 0x00 } },
	{ 5760, { 0x0f, 0x5a, 0x07, 0x25, 0x00 } },
	{ 5824, { 0x0f, 0x5b, 0x07, 0x25, 0x00 } },
	{ 5888, { 0x0f, 0x5c, 0x07, 0x25, 0x00 } },
	{ 5952, { 0x0f, 0x5d, 0x07, 0x25, 0x00 } },
	{ 6016, { 0x0f, 0x5e, 0x07, 0x25, 0x00 } },
	{ 6080, { 0x0f, 0x5f, 0x07, 0x25, 0x00 } },
	{ 6144, { 0x0f, 0x60, 0x07, 0x25, 0x07 } },
	{ 6208, { 0x0f, 0x61, 0x07, 0x25, 0x07 } },
	{ 6272, { 0x0f, 0x62, 0x07, 0x25, 0x07 } },
	{ 6336, { 0x0f, 0x63, 0x07, 0x25, 0x07 } },
	{ 6400, { 0x0f, 0x64, 0x07, 0x25, 0x07 } },
	{ 6464, { 0x0f, 0x65, 0x07, 0x25, 0x07 } },
	{ 6528, { 0x0f, 0x66, 0x07, 0x25, 0x07 } },
	{ 6592, { 0x0f, 0x67, 0x07, 0x25, 0x07 } },
	{ 6656, { 0x0f, 0x68, 0x07, 0x25, 0x07 } },
	{ 6720, { 0x0f, 0x69, 0x07, 0x25, 0x07 } },
	{ 6784, { 0x0f, 0x6a, 0x07, 0x25, 0x07 } },
	{ 6848, { 0x0f, 0x6b, 0x07, 0x25, 0x07 } },
	{ 6912, { 0x0f, 0x6c, 0x07, 0x25, 0x07 } },
	{ 6976, { 0x0f, 0x6d, 0x07, 0x25, 0x07 } },
	{ 7040, { 0x0f, 0x6e, 0x07, 0x25, 0x07 } },
	{ 7104, { 0x0f, 0x6f, 0x07, 0x25, 0x07 } },
	{ 7168, { 0x0f, 0x70, 0x07, 0x25, 0x07 } },
	{ 7232, { 0x0f, 0x71, 0x07, 0x25, 0x07 } },
	{ 7296, { 0x0f, 0x72, 0x07, 0x25, 0x07 } },
	{ 7360, { 0x0f, 0x73, 0x07, 0x25, 0x07 } },
	{ 7424, { 0x0f, 0x74, 0x07, 0x25, 0x07 } },
	{ 7488, { 0x0f, 0x75, 0x07, 0x25, 0x07 } },
	{ 7552, { 0x0f, 0x76, 0x07, 0x25, 0x07 } },
	{ 7616, { 0x0f, 0x77, 0x07, 0x25, 0x07 } },
	{ 7680, { 0x0f, 0x78, 0x07, 0x25, 0x07 } },
	{ 7744, { 0x0f, 0x79, 0x07, 0x25, 0x07 } },
	{ 7808, { 0x0f, 0x7a, 0x07, 0x25, 0x07 } },
	{ 7872, { 0x0f, 0x7b, 0x07, 0x25, 0x07 } },
	{ 7936, { 0x0f, 0x7c, 0x07, 0x25, 0x07 } },
	{ 8000, { 0x0f, 0x7d, 0x07, 0x25, 0x07 } },
	{ 8064, { 0x0f, 0x7e, 0x07, 0x25, 0x07 } },
	{ 8128, { 0x0f, 0x7f, 0x07, 0x25, 0x07 } },
	{ 8192, { 0x1f, 0x40, 0x07, 0x18, 0x07 } },
	{ 8320, { 0x1f, 0x41, 0x07, 0x18, 0x07 } },
	{ 8448, { 0x1f, 0x42, 0x07, 0x18, 0x07 } },
	{ 8576, { 0x1f, 0x43, 0x07, 0x18, 0x07 } },
	{ 8704, { 0x1f, 0x44, 0x07, 0x18, 0x07 } },
	{ 8832, { 0x1f, 0x45, 0x07, 0x18, 0x07 } },
	{ 8960, { 0x1f, 0x46, 0x07, 0x18, 0x07 } },
	{ 9088, { 0x1f, 0x47, 0x07, 0x18, 0x07 } },
	{ 9216, { 0x1f, 0x48, 0x07, 0x18, 0x07 } },
	{ 9344, { 0x1f, 0x49, 0x07, 0x18, 0x07 } },
	{ 9472, { 0x1f, 0x4a, 0x07, 0x18, 0x07 } },
	{ 9600, { 0x1f, 0x4b, 0x07, 0x18, 0x07 } },
	{ 9728, { 0x1f, 0x4c, 0x07, 0x18, 0x07 } },
	{ 9856, { 0x1f, 0x4d, 0x07, 0x18, 0x07 } },
	{ 9984, { 0x1f, 0x4e, 0x07, 0x18, 0x07 } },
	{ 10112, { 0x1f, 0x4f, 0x07, 0x18, 0x07 } },
	{ 10240, { 0x1f, 0x50, 0x07, 0x18, 0x07 } },
	{ 10368, { 0x1f, 0x51, 0x07, 0x18, 0x07 } },
	{ 10496, { 0x1f, 0x52, 0x07, 0x18, 0x07 } },
	{ 10624, { 0x1f, 0x53, 0x07, 0x18, 0x07 } },
	{ 10752, { 0x1f, 0x54, 0x07, 0x18, 0x07 } },
	{ 10880, { 0x1f, 0x55, 0x07, 0x18, 0x07 } },
	{ 11008, { 0x1f, 0x56, 0x07, 0x18, 0x07 } },
	{ 11136, { 0x1f, 0x57, 0x07, 0x18, 0x07 } },
	{ 11263, { 0x1f, 0x58, 0x07, 0x18, 0x07 } },
	{ 11392, { 0x1f, 0x59, 0x07, 0x18, 0x07 } },
	{ 11520, { 0x1f, 0x5a, 0x07, 0x18, 0x07 } },
	{ 11648, { 0x1f, 0x5b, 0x07, 0x18, 0x07 } },
	{ 11775, { 0x1f, 0x5c, 0x07, 0x18, 0x07 } },
	{ 11903, { 0x1f, 0x5d, 0x07, 0x18, 0x07 } },
	{ 12031, { 0x1f, 0x5e, 0x07, 0x18, 0x07 } },
	{ 12159, { 0x1f, 0x5f, 0x07, 0x18, 0x07 } },
	{ 12287, { 0x1f, 0x60, 0x07, 0x18, 0x07 } },
	{ 12415, { 0x1f, 0x61, 0x07, 0x18, 0x07 } },
	{ 12544, { 0x1f, 0x62, 0x07, 0x18, 0x07 } },
	{ 12671, { 0x1f, 0x63, 0x07, 0x18, 0x07 } },
	{ 12799, { 0x1f, 0x64, 0x07, 0x18, 0x07 } },
	{ 12927, { 0x1f, 0x65, 0x07, 0x18, 0x07 } },
	{ 13055, { 0x1f, 0x66, 0x07, 0x18, 0x07 } },
	{ 13183, { 0x1f, 0x67, 0x07, 0x18, 0x07 } },
	{ 13311, { 0x1f, 0x68, 0x07, 0x18, 0x07 } },
	{ 13439, { 0x1f, 0x69, 0x07, 0x18, 0x07 } },
	{ 13567, { 0x1f, 0x6a, 0x07, 0x18, 0x07 } },
	{ 13695, { 0x1f, 0x6b, 0x07, 0x18, 0x07 } },
	{ 13823, { 0x1f, 0x6c, 0x07, 0x18, 0x07 } },
	{ 13951, { 0x1f, 0x6d, 0x07, 0x18, 0x07 } },
	{ 14079, { 0x1f, 0x6e, 0x07, 0x18, 0x07 } },
	{ 14207, { 0x1f, 0x6f, 0x07, 0x18, 0x07 } },
	{ 14335, { 0x1f, 0x70, 0x07, 0x18, 0x07 } },
	{ 14463, { 0x1f, 0x71, 0x07, 0x18, 0x07 } },
	{ 14591, { 0x1f, 0x72, 0x07, 0x18, 0x07 } },
	{ 14719, { 0x1f, 0x73, 0x07, 0x18, 0x07 } },
	{ 14847, { 0x1f, 0x74, 0x07, 0x18, 0x07 } },
	{ 14975, { 0x1f, 0x75, 0x07, 0x18, 0x07 } },
	{ 15103, { 0x1f, 0x76, 0x07, 0x18, 0x07 } },
	{ 15231, { 0x1f, 0x77, 0x07, 0x18, 0x07 } },
	{ 15359, { 0x1f, 0x78, 0x07, 0x18, 0x07 } },
	{ 15487, { 0x1f, 0x79, 0x07, 0x18, 0x07 } },
	{ 15615, { 0x1f, 0x7a, 0x07, 0x18, 0x07 } },
	{ 15743, { 0x1f, 0x7b, 0x07, 0x18, 0x07 } },
	{ 15871, { 0x1f, 0x7c, 0x07, 0x18, 0x07 } },
	{ 15999, { 0x1f, 0x7d, 0x07, 0x18, 0x07 } },
	{ 16127, { 0x1f, 0x7e, 0x07, 0x18, 0x07 } },
	{ 16255, { 0x1f, 0x7f, 0x07, 0x18, 0x07 } },
};

/* 2 lanes, 24 MHz xclk, 510 Mbit/s per lane, 102.0 MHz pixel clock */
static const struct cci_reg_sequence sc3335_2304x1296_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x36f9), 0x80 },
	{ CCI_REG8(0x301f), 0x10 },
	{ CCI_REG8(0x320c), 0x04 },
	{ CCI_REG8(0x320d), 0xe2 },
	{ CCI_REG8(0x320e), 0x06 },
	{ CCI_REG8(0x320f), 0x60 },
	{ CCI_REG8(0x3253), 0x04 },
	{ CCI_REG8(0x3301), 0x04 },
	{ CCI_REG8(0x3302), 0x10 },
	{ CCI_REG8(0x3304), 0x40 },
	{ CCI_REG8(0x3306), 0x40 },
	{ CCI_REG8(0x3309), 0x50 },
	{ CCI_REG8(0x330b), 0xb6 },
	{ CCI_REG8(0x330e), 0x29 },
	{ CCI_REG8(0x3310), 0x06 },
	{ CCI_REG8(0x3314), 0x96 },
	{ CCI_REG8(0x331e), 0x39 },
	{ CCI_REG8(0x331f), 0x49 },
	{ CCI_REG8(0x3320), 0x09 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x334c), 0x01 },
	{ CCI_REG8(0x3364), 0x17 },
	{ CCI_REG8(0x3367), 0x01 },
	{ CCI_REG8(0x3390), 0x04 },
	{ CCI_REG8(0x3391), 0x08 },
	{ CCI_REG8(0x3392), 0x38 },
	{ CCI_REG8(0x3393), 0x05 },
	{ CCI_REG8(0x3394), 0x09 },
	{ CCI_REG8(0x3395), 0x16 },
	{ CCI_REG8(0x33ac), 0x0c },
	{ CCI_REG8(0x33ae), 0x1c },
	{ CCI_REG8(0x3622), 0x16 },
	{ CCI_REG8(0x3637), 0x22 },
	{ CCI_REG8(0x363a), 0x1f },
	{ CCI_REG8(0x363c), 0x05 },
	{ CCI_REG8(0x3670), 0x0e },
	{ CCI_REG8(0x3674), 0xb0 },
	{ CCI_REG8(0x3675), 0x88 },
	{ CCI_REG8(0x3676), 0x68 },
	{ CCI_REG8(0x3677), 0x84 },
	{ CCI_REG8(0x3678), 0x85 },
	{ CCI_REG8(0x3679), 0x86 },
	{ CCI_REG8(0x367c), 0x18 },
	{ CCI_REG8(0x367d), 0x38 },
	{ CCI_REG8(0x367e), 0x08 },
	{ CCI_REG8(0x367f), 0x18 },
	{ CCI_REG8(0x3690), 0x43 },
	{ CCI_REG8(0x3691), 0x43 },
	{ CCI_REG8(0x3692), 0x44 },
	{ CCI_REG8(0x369c), 0x18 },
	{ CCI_REG8(0x369d), 0x38 },
	{ CCI_REG8(0x36ea), 0x1e },
	{ CCI_REG8(0x36eb), 0x0d },
	{ CCI_REG8(0x36ec), 0x1c },
	{ CCI_REG8(0x36ed), 0x24 },
	{ CCI_REG8(0x36fa), 0x1e },
	{ CCI_REG8(0x36fb), 0x00 },
	{ CCI_REG8(0x36fc), 0x10 },
	{ CCI_REG8(0x36fd), 0x24 },
	{ CCI_REG8(0x3908), 0x82 },
	{ CCI_REG8(0x391f), 0x18 },
	{ CCI_REG8(0x3e01), 0xa8 },
	{ CCI_REG8(0x3e02), 0x20 },
	{ CCI_REG8(0x3f09), 0x48 },
	{ CCI_REG8(0x4505), 0x08 },
	{ CCI_REG8(0x4509), 0x20 },
	{ CCI_REG8(0x4819), 0x07 },
	{ CCI_REG8(0x481b), 0x04 },
	{ CCI_REG8(0x481d), 0x0e },
	{ CCI_REG8(0x481f), 0x03 },
	{ CCI_REG8(0x4821), 0x09 },
	{ CCI_REG8(0x4823), 0x04 },
	{ CCI_REG8(0x4825), 0x03 },
	{ CCI_REG8(0x4827), 0x03 },
	{ CCI_REG8(0x4829), 0x06 },
	{ CCI_REG8(0x5799), 0x00 },
	{ CCI_REG8(0x59e0), 0x60 },
	{ CCI_REG8(0x59e1), 0x08 },
	{ CCI_REG8(0x59e2), 0x3f },
	{ CCI_REG8(0x59e3), 0x18 },
	{ CCI_REG8(0x59e4), 0x18 },
	{ CCI_REG8(0x59e5), 0x3f },
	{ CCI_REG8(0x59e6), 0x06 },
	{ CCI_REG8(0x59e7), 0x02 },
	{ CCI_REG8(0x59e8), 0x38 },
	{ CCI_REG8(0x59e9), 0x10 },
	{ CCI_REG8(0x59ea), 0x0c },
	{ CCI_REG8(0x59eb), 0x10 },
	{ CCI_REG8(0x59ec), 0x04 },
	{ CCI_REG8(0x59ed), 0x02 },
	{ CCI_REG8(0x36e9), 0x50 },
	{ CCI_REG8(0x36f9), 0x50 },
};

static const s64 sc3335_link_freqs[] = { SC3335_LINK_FREQ };

static const char * const sc3335_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc3335 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc3335_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc3335 *to_sc3335(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc3335, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc3335_gain *sc3335_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc3335_gains) - 1;

	gain = clamp(gain, SC3335_GAIN_UNITY, SC3335_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc3335_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc3335_gains[lo];
}

static int sc3335_set_gain(struct sc3335 *sc3335, u32 gain)
{
	const struct sc3335_gain *g = sc3335_gain_floor(gain);
	u64 logic = 1;
	unsigned int i;
	u8 val;
	int ret = 0;

	/* The tuning values below are those of the parts whose 0x3109 reads 1 */
	cci_read(sc3335->regmap, SC3335_REG_LOGIC, &logic, &ret);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(sc3335_gain_regs); i++) {
		val = g->val[i];
		if (sc3335_gain_regs[i] == CCI_REG8(0x363c) && logic != 1)
			val++;
		cci_write(sc3335->regmap, sc3335_gain_regs[i], val, &ret);
	}

	return ret;
}

static int sc3335_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc3335_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc3335_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc3335 *sc3335 = container_of(ctrl->handler, struct sc3335, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = min_t(s64, SC3335_EXPOSURE_MAX,
				    SC3335_HEIGHT + ctrl->val -
				    SC3335_EXPOSURE_MARGIN);

		ret = __v4l2_ctrl_modify_range(sc3335->exposure,
					       sc3335->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc3335->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc3335->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc3335->regmap, SC3335_REG_EXPOSURE,
			  ctrl->val << 5, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc3335_set_gain(sc3335, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc3335->regmap, SC3335_REG_VTS,
			  SC3335_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc3335->regmap, SC3335_REG_FLIP,
				SC3335_FLIP_MIRROR | SC3335_FLIP_VFLIP,
				(sc3335->hflip->val ? SC3335_FLIP_MIRROR : 0) |
				(sc3335->vflip->val ? SC3335_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc3335->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc3335_ctrl_ops = {
	.try_ctrl = sc3335_try_ctrl,
	.s_ctrl = sc3335_set_ctrl,
};

static int sc3335_init_controls(struct sc3335 *sc3335)
{
	struct v4l2_ctrl_handler *hdl = &sc3335->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc3335_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC3335_PIXEL_RATE,
			  SC3335_PIXEL_RATE, 1, SC3335_PIXEL_RATE);

	sc3335->hblank = v4l2_ctrl_new_std(hdl, &sc3335_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC3335_HTS - SC3335_WIDTH,
					   SC3335_HTS - SC3335_WIDTH, 1,
					   SC3335_HTS - SC3335_WIDTH);
	if (sc3335->hblank)
		sc3335->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc3335->vblank = v4l2_ctrl_new_std(hdl, &sc3335_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC3335_VTS_MIN - SC3335_HEIGHT,
					   SC3335_VTS_MAX - SC3335_HEIGHT, 1,
					   SC3335_VTS_DEF - SC3335_HEIGHT);

	sc3335->exposure = v4l2_ctrl_new_std(hdl, &sc3335_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC3335_EXPOSURE_MIN,
					     SC3335_VTS_DEF -
					     SC3335_EXPOSURE_MARGIN, 1,
					     SC3335_VTS_DEF -
					     SC3335_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc3335_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC3335_GAIN_UNITY, SC3335_GAIN_MAX, 1,
			  SC3335_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc3335->hflip = v4l2_ctrl_new_std(hdl, &sc3335_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc3335->vflip = v4l2_ctrl_new_std(hdl, &sc3335_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc3335->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc3335->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc3335_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc3335->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc3335_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc3335 *sc3335 = to_sc3335(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc3335->supplies),
				    sc3335->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc3335->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc3335->supplies),
				       sc3335->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc3335->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc3335->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc3335->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc3335->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc3335_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc3335 *sc3335 = to_sc3335(sd);

	gpiod_set_value_cansleep(sc3335->reset_gpio, 1);
	gpiod_set_value_cansleep(sc3335->pwdn_gpio, 1);
	clk_disable_unprepare(sc3335->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc3335->supplies), sc3335->supplies);

	return 0;
}

static int sc3335_identify(struct sc3335 *sc3335)
{
	u64 id;
	int ret;

	ret = cci_read(sc3335->regmap, SC3335_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc3335->dev, ret, "failed to read chip id\n");

	if (id != SC3335_CHIP_ID)
		return dev_err_probe(sc3335->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc3335_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc3335 *sc3335 = to_sc3335(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc3335->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc3335->regmap, SC3335_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc3335->regmap, sc3335_2304x1296_regs,
				  ARRAY_SIZE(sc3335_2304x1296_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc3335->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc3335->regmap, SC3335_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc3335->dev);

	return ret;
}

static int sc3335_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc3335 *sc3335 = to_sc3335(sd);
	int ret;

	ret = cci_write(sc3335->regmap, SC3335_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc3335->dev);

	return ret;
}

static void sc3335_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC3335_WIDTH;
	fmt->height = SC3335_HEIGHT;
	fmt->code = SC3335_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc3335_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc3335_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC3335_WIDTH;
	crop->height = SC3335_HEIGHT;

	return 0;
}

static int sc3335_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc3335_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc3335_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC3335_MBUS_CODE;

	return 0;
}

static int sc3335_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC3335_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC3335_WIDTH;
	fse->max_width = SC3335_WIDTH;
	fse->min_height = SC3335_HEIGHT;
	fse->max_height = SC3335_HEIGHT;

	return 0;
}

static int sc3335_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC3335_WIDTH;
		sel->r.height = SC3335_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc3335_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc3335_pad_ops = {
	.enum_mbus_code = sc3335_enum_mbus_code,
	.enum_frame_size = sc3335_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc3335_set_fmt,
	.get_selection = sc3335_get_selection,
	.enable_streams = sc3335_enable_streams,
	.disable_streams = sc3335_disable_streams,
};

static const struct v4l2_subdev_ops sc3335_subdev_ops = {
	.video = &sc3335_video_ops,
	.pad = &sc3335_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc3335_internal_ops = {
	.init_state = sc3335_init_state,
};

static int sc3335_check_endpoint(struct sc3335 *sc3335)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc3335->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc3335->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc3335->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc3335->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC3335_LINK_FREQ)
		ret = dev_err_probe(sc3335->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC3335_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc3335_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc3335 *sc3335;
	unsigned int i;
	int ret;

	sc3335 = devm_kzalloc(dev, sizeof(*sc3335), GFP_KERNEL);
	if (!sc3335)
		return -ENOMEM;

	sc3335->dev = dev;

	ret = sc3335_check_endpoint(sc3335);
	if (ret)
		return ret;

	sc3335->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc3335->regmap))
		return dev_err_probe(dev, PTR_ERR(sc3335->regmap),
				     "failed to init CCI\n");

	sc3335->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC3335_XCLK_FREQ);
	if (IS_ERR(sc3335->xclk))
		return dev_err_probe(dev, PTR_ERR(sc3335->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc3335_supply_names); i++)
		sc3335->supplies[i].supply = sc3335_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc3335->supplies),
				      sc3335->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc3335->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc3335->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc3335->reset_gpio),
				     "failed to get reset gpio\n");

	sc3335->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc3335->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc3335->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc3335->sd, client, &sc3335_subdev_ops);
	sc3335->sd.internal_ops = &sc3335_internal_ops;
	sc3335->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc3335->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc3335->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc3335->sd.entity, 1, &sc3335->pad);
	if (ret)
		return ret;

	ret = sc3335_init_controls(sc3335);
	if (ret)
		goto err_entity;

	sc3335->sd.state_lock = sc3335->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc3335->sd);
	if (ret)
		goto err_ctrls;

	ret = sc3335_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc3335_identify(sc3335);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc3335->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc3335_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc3335->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc3335->ctrls);
err_entity:
	media_entity_cleanup(&sc3335->sd.entity);

	return ret;
}

static void sc3335_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc3335 *sc3335 = to_sc3335(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc3335->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc3335_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc3335_pm_ops, sc3335_power_off,
				 sc3335_power_on, NULL);

static const struct of_device_id sc3335_of_match[] = {
	{ .compatible = "smartsens,sc3335" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc3335_of_match);

static struct i2c_driver sc3335_driver = {
	.driver = {
		.name = "sc3335",
		.of_match_table = sc3335_of_match,
		.pm = pm_ptr(&sc3335_pm_ops),
	},
	.probe = sc3335_probe,
	.remove = sc3335_remove,
};
module_i2c_driver(sc3335_driver);

MODULE_DESCRIPTION("SmartSens SC3335 image sensor driver");
MODULE_LICENSE("GPL");
