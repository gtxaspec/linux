// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC3235 1920x1080 RAW10 MIPI CSI-2 image sensor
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

#define SC3235_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC3235_REG_STREAM		CCI_REG8(0x0100)
#define SC3235_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC3235_CHIP_ID			0xcc05
#define SC3235_REG_VTS			CCI_REG16(0x320e)
#define SC3235_REG_FLIP			CCI_REG8(0x3221)
#define SC3235_FLIP_MIRROR		GENMASK(2, 1)
#define SC3235_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in half lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC3235_REG_GROUP_HOLD		CCI_REG8(0x3812)
#define SC3235_REG_NOISE		CCI_REG8(0x3314)
#define SC3235_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC3235_WIDTH			1920
#define SC3235_HEIGHT			1080
#define SC3235_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC3235_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 486 Mbit/s carry 97.2 Mpixel/s of RAW10 */
#define SC3235_LINK_FREQ		243000000
#define SC3235_PIXEL_RATE		97200000
#define SC3235_HTS			2400
/*
 * The vendor sequence leaves 1620 lines of 2400 pixel clocks (25 fps); the
 * vendor driver allows up to 30 fps, which is 1350 lines
 */
#define SC3235_VTS_MIN			1350
#define SC3235_VTS_DEF			1620
#define SC3235_VTS_MAX			0xffff
#define SC3235_EXPOSURE_MIN		2
#define SC3235_EXPOSURE_MARGIN		4
/* The exposure is written shifted left by 5 into a 20 bit register */
#define SC3235_EXPOSURE_MAX		0x7fff

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x3e08, 0x3e09, 0x3632, 0x3306, 0x330b).
 */
#define SC3235_GAIN_UNITY		1024
#define SC3235_GAIN_MAX			16128

struct sc3235_gain {
	u32 gain;
	u8 val[5];
};

static const u32 sc3235_gain_regs[] = {
	CCI_REG8(0x3e08),
	CCI_REG8(0x3e09),
	CCI_REG8(0x3632),
	CCI_REG8(0x3306),
	CCI_REG8(0x330b),
};

static const struct sc3235_gain sc3235_gains[] = {
	{ 1024, { 0x03, 0x20, 0x18, 0x50, 0xd0 } },
	{ 1056, { 0x03, 0x21, 0x18, 0x50, 0xd0 } },
	{ 1089, { 0x03, 0x22, 0x18, 0x50, 0xd0 } },
	{ 1120, { 0x03, 0x23, 0x18, 0x50, 0xd0 } },
	{ 1152, { 0x03, 0x24, 0x18, 0x50, 0xd0 } },
	{ 1184, { 0x03, 0x25, 0x18, 0x50, 0xd0 } },
	{ 1216, { 0x03, 0x26, 0x18, 0x50, 0xd0 } },
	{ 1248, { 0x03, 0x27, 0x18, 0x50, 0xd0 } },
	{ 1280, { 0x03, 0x28, 0x18, 0x50, 0xd0 } },
	{ 1312, { 0x03, 0x29, 0x18, 0x50, 0xd0 } },
	{ 1344, { 0x03, 0x2a, 0x18, 0x50, 0xd0 } },
	{ 1376, { 0x03, 0x2b, 0x18, 0x50, 0xd0 } },
	{ 1408, { 0x03, 0x2c, 0x18, 0x50, 0xd0 } },
	{ 1440, { 0x03, 0x2d, 0x18, 0x50, 0xd0 } },
	{ 1473, { 0x03, 0x2e, 0x18, 0x50, 0xd0 } },
	{ 1504, { 0x03, 0x2f, 0x18, 0x50, 0xd0 } },
	{ 1536, { 0x03, 0x30, 0x18, 0x50, 0xd0 } },
	{ 1568, { 0x03, 0x31, 0x18, 0x50, 0xd0 } },
	{ 1601, { 0x03, 0x32, 0x18, 0x50, 0xd0 } },
	{ 1632, { 0x03, 0x33, 0x18, 0x50, 0xd0 } },
	{ 1664, { 0x03, 0x34, 0x18, 0x50, 0xd0 } },
	{ 1696, { 0x03, 0x35, 0x18, 0x50, 0xd0 } },
	{ 1729, { 0x03, 0x36, 0x18, 0x50, 0xd0 } },
	{ 1760, { 0x03, 0x37, 0x18, 0x50, 0xd0 } },
	{ 1792, { 0x03, 0x38, 0x18, 0x50, 0xd0 } },
	{ 1824, { 0x03, 0x39, 0x18, 0x50, 0xd0 } },
	{ 1856, { 0x03, 0x3a, 0x18, 0x50, 0xd0 } },
	{ 1888, { 0x03, 0x3b, 0x18, 0x50, 0xd0 } },
	{ 1920, { 0x03, 0x3c, 0x18, 0x50, 0xd0 } },
	{ 1952, { 0x03, 0x3d, 0x18, 0x50, 0xd0 } },
	{ 1984, { 0x03, 0x3e, 0x18, 0x50, 0xd0 } },
	{ 2016, { 0x03, 0x3f, 0x18, 0x50, 0xd0 } },
	{ 2048, { 0x07, 0x20, 0x58, 0x58, 0xd8 } },
	{ 2113, { 0x07, 0x21, 0x58, 0x58, 0xd8 } },
	{ 2176, { 0x07, 0x22, 0x58, 0x58, 0xd8 } },
	{ 2241, { 0x07, 0x23, 0x58, 0x58, 0xd8 } },
	{ 2304, { 0x07, 0x24, 0x58, 0x58, 0xd8 } },
	{ 2369, { 0x07, 0x25, 0x58, 0x58, 0xd8 } },
	{ 2432, { 0x07, 0x26, 0x58, 0x58, 0xd8 } },
	{ 2496, { 0x07, 0x27, 0x58, 0x58, 0xd8 } },
	{ 2560, { 0x07, 0x28, 0x58, 0x58, 0xd8 } },
	{ 2640, { 0x07, 0x29, 0x58, 0x58, 0xd8 } },
	{ 2688, { 0x07, 0x2a, 0x58, 0x58, 0xd8 } },
	{ 2753, { 0x07, 0x2b, 0x58, 0x58, 0xd8 } },
	{ 2816, { 0x07, 0x2c, 0x58, 0x58, 0xd8 } },
	{ 2877, { 0x07, 0x2d, 0x58, 0x58, 0xd8 } },
	{ 2944, { 0x07, 0x2e, 0x58, 0x58, 0xd8 } },
	{ 3011, { 0x07, 0x2f, 0x58, 0x58, 0xd8 } },
	{ 3072, { 0x07, 0x30, 0x58, 0x58, 0xd8 } },
	{ 3133, { 0x07, 0x31, 0x58, 0x58, 0xd8 } },
	{ 3200, { 0x07, 0x32, 0x58, 0x58, 0xd8 } },
	{ 3267, { 0x07, 0x33, 0x58, 0x58, 0xd8 } },
	{ 3328, { 0x07, 0x34, 0x58, 0x58, 0xd8 } },
	{ 3389, { 0x07, 0x35, 0x58, 0x58, 0xd8 } },
	{ 3456, { 0x07, 0x36, 0x58, 0x58, 0xd8 } },
	{ 3523, { 0x07, 0x37, 0x58, 0x58, 0xd8 } },
	{ 3584, { 0x07, 0x38, 0x58, 0x58, 0xd8 } },
	{ 3645, { 0x07, 0x39, 0x58, 0x58, 0xd8 } },
	{ 3712, { 0x07, 0x3a, 0x58, 0x58, 0xd8 } },
	{ 3779, { 0x07, 0x3b, 0x58, 0x58, 0xd8 } },
	{ 3840, { 0x07, 0x3c, 0x58, 0x58, 0xd8 } },
	{ 3901, { 0x07, 0x3d, 0x58, 0x58, 0xd8 } },
	{ 3968, { 0x07, 0x3e, 0x58, 0x58, 0xd8 } },
	{ 4035, { 0x07, 0x3f, 0x58, 0x58, 0xd8 } },
	{ 4096, { 0x0f, 0x20, 0x58, 0x58, 0xd8 } },
	{ 4229, { 0x0f, 0x21, 0x58, 0x58, 0xd8 } },
	{ 4352, { 0x0f, 0x22, 0x58, 0x58, 0xd8 } },
	{ 4485, { 0x0f, 0x23, 0x58, 0x58, 0xd8 } },
	{ 4608, { 0x0f, 0x24, 0x58, 0x58, 0xd8 } },
	{ 4741, { 0x0f, 0x25, 0x58, 0x58, 0xd8 } },
	{ 4864, { 0x0f, 0x26, 0x58, 0x58, 0xd8 } },
	{ 4997, { 0x0f, 0x27, 0x58, 0x58, 0xd8 } },
	{ 5120, { 0x0f, 0x28, 0x58, 0x58, 0xd8 } },
	{ 5253, { 0x0f, 0x29, 0x58, 0x58, 0xd8 } },
	{ 5376, { 0x0f, 0x2a, 0x58, 0x58, 0xd8 } },
	{ 5509, { 0x0f, 0x2b, 0x58, 0x58, 0xd8 } },
	{ 5632, { 0x0f, 0x2c, 0x58, 0x58, 0xd8 } },
	{ 5765, { 0x0f, 0x2d, 0x58, 0x58, 0xd8 } },
	{ 5888, { 0x0f, 0x2e, 0x58, 0x58, 0xd8 } },
	{ 6021, { 0x0f, 0x2f, 0x58, 0x58, 0xd8 } },
	{ 6144, { 0x0f, 0x30, 0x58, 0x58, 0xd8 } },
	{ 6277, { 0x0f, 0x31, 0x58, 0x58, 0xd8 } },
	{ 6400, { 0x0f, 0x32, 0x58, 0x58, 0xd8 } },
	{ 6533, { 0x0f, 0x33, 0x58, 0x58, 0xd8 } },
	{ 6656, { 0x0f, 0x34, 0x58, 0x58, 0xd8 } },
	{ 6789, { 0x0f, 0x35, 0x58, 0x58, 0xd8 } },
	{ 6912, { 0x0f, 0x36, 0x58, 0x58, 0xd8 } },
	{ 7045, { 0x0f, 0x37, 0x58, 0x58, 0xd8 } },
	{ 7168, { 0x0f, 0x38, 0x58, 0x58, 0xd8 } },
	{ 7301, { 0x0f, 0x39, 0x58, 0x58, 0xd8 } },
	{ 7424, { 0x0f, 0x3a, 0x58, 0x58, 0xd8 } },
	{ 7557, { 0x0f, 0x3b, 0x58, 0x58, 0xd8 } },
	{ 7680, { 0x0f, 0x3c, 0x58, 0x58, 0xd8 } },
	{ 7813, { 0x0f, 0x3d, 0x58, 0x58, 0xd8 } },
	{ 7936, { 0x0f, 0x3e, 0x58, 0x58, 0xd8 } },
	{ 8069, { 0x0f, 0x3f, 0x58, 0x58, 0xd8 } },
	{ 8192, { 0x1f, 0x20, 0xd8, 0x5c, 0xdb } },
	{ 8448, { 0x1f, 0x21, 0xd8, 0x5c, 0xdb } },
	{ 8704, { 0x1f, 0x22, 0xd8, 0x5c, 0xdb } },
	{ 8960, { 0x1f, 0x23, 0xd8, 0x5c, 0xdb } },
	{ 9216, { 0x1f, 0x24, 0xd8, 0x5c, 0xdb } },
	{ 9472, { 0x1f, 0x25, 0xd8, 0x5c, 0xdb } },
	{ 9728, { 0x1f, 0x26, 0xd8, 0x5c, 0xdb } },
	{ 9984, { 0x1f, 0x27, 0xd8, 0x5c, 0xdb } },
	{ 10240, { 0x1f, 0x28, 0xd8, 0x5c, 0xdb } },
	{ 10496, { 0x1f, 0x29, 0xd8, 0x5c, 0xdb } },
	{ 10752, { 0x1f, 0x2a, 0xd8, 0x5c, 0xdb } },
	{ 11008, { 0x1f, 0x2b, 0xd8, 0x5c, 0xdb } },
	{ 11264, { 0x1f, 0x2c, 0xd8, 0x5c, 0xdb } },
	{ 11520, { 0x1f, 0x2d, 0xd8, 0x5c, 0xdb } },
	{ 11776, { 0x1f, 0x2e, 0xd8, 0x5c, 0xdb } },
	{ 12032, { 0x1f, 0x2f, 0xd8, 0x5c, 0xdb } },
	{ 12288, { 0x1f, 0x30, 0xd8, 0x5c, 0xdb } },
	{ 12544, { 0x1f, 0x31, 0xd8, 0x5c, 0xdb } },
	{ 12800, { 0x1f, 0x32, 0xd8, 0x5c, 0xdb } },
	{ 13056, { 0x1f, 0x33, 0xd8, 0x5c, 0xdb } },
	{ 13312, { 0x1f, 0x34, 0xd8, 0x5c, 0xdb } },
	{ 13568, { 0x1f, 0x35, 0xd8, 0x5c, 0xdb } },
	{ 13824, { 0x1f, 0x36, 0xd8, 0x5c, 0xdb } },
	{ 14080, { 0x1f, 0x37, 0xd8, 0x5c, 0xdb } },
	{ 14336, { 0x1f, 0x38, 0xd8, 0x5c, 0xdb } },
	{ 14592, { 0x1f, 0x39, 0xd8, 0x5c, 0xdb } },
	{ 14848, { 0x1f, 0x3a, 0xd8, 0x5c, 0xdb } },
	{ 15104, { 0x1f, 0x3b, 0xd8, 0x5c, 0xdb } },
	{ 15360, { 0x1f, 0x3c, 0xd8, 0x5c, 0xdb } },
	{ 15616, { 0x1f, 0x3d, 0xd8, 0x5c, 0xdb } },
	{ 15872, { 0x1f, 0x3e, 0xd8, 0x5c, 0xdb } },
	{ 16128, { 0x1f, 0x3f, 0xd8, 0x5c, 0xdb } },
};

/* 2 lanes, 24 MHz xclk, 486 Mbit/s per lane, 97.2 MHz pixel clock */
static const struct cci_reg_sequence sc3235_1920x1080_regs[] = {
	{ CCI_REG8(0x301f), 0x26 },
	{ CCI_REG8(0x3038), 0x66 },
	{ CCI_REG8(0x3253), 0x08 },
	{ CCI_REG8(0x3301), 0x11 },
	{ CCI_REG8(0x3304), 0x30 },
	{ CCI_REG8(0x3306), 0x50 },
	{ CCI_REG8(0x330a), 0x00 },
	{ CCI_REG8(0x330b), 0xd0 },
	{ CCI_REG8(0x330e), 0x30 },
	{ CCI_REG8(0x3314), 0x94 },
	{ CCI_REG8(0x331c), 0x01 },
	{ CCI_REG8(0x331e), 0x29 },
	{ CCI_REG8(0x3320), 0x03 },
	{ CCI_REG8(0x3347), 0x05 },
	{ CCI_REG8(0x334c), 0x10 },
	{ CCI_REG8(0x3356), 0x01 },
	{ CCI_REG8(0x3364), 0x17 },
	{ CCI_REG8(0x3367), 0x10 },
	{ CCI_REG8(0x3368), 0x04 },
	{ CCI_REG8(0x3369), 0x00 },
	{ CCI_REG8(0x336a), 0x00 },
	{ CCI_REG8(0x336b), 0x00 },
	{ CCI_REG8(0x3390), 0x08 },
	{ CCI_REG8(0x3391), 0x38 },
	{ CCI_REG8(0x3392), 0x38 },
	{ CCI_REG8(0x3393), 0x1a },
	{ CCI_REG8(0x3394), 0x88 },
	{ CCI_REG8(0x3395), 0x88 },
	{ CCI_REG8(0x360f), 0x05 },
	{ CCI_REG8(0x3614), 0x80 },
	{ CCI_REG8(0x3622), 0xf6 },
	{ CCI_REG8(0x3630), 0xc3 },
	{ CCI_REG8(0x3631), 0x8a },
	{ CCI_REG8(0x3632), 0x18 },
	{ CCI_REG8(0x3633), 0x44 },
	{ CCI_REG8(0x3635), 0x20 },
	{ CCI_REG8(0x3637), 0x2c },
	{ CCI_REG8(0x3638), 0x28 },
	{ CCI_REG8(0x363a), 0xa8 },
	{ CCI_REG8(0x363b), 0x20 },
	{ CCI_REG8(0x363c), 0x06 },
	{ CCI_REG8(0x3641), 0x00 },
	{ CCI_REG8(0x3670), 0x0a },
	{ CCI_REG8(0x3671), 0xf6 },
	{ CCI_REG8(0x3672), 0x76 },
	{ CCI_REG8(0x3673), 0x16 },
	{ CCI_REG8(0x3674), 0xa0 },
	{ CCI_REG8(0x3675), 0x98 },
	{ CCI_REG8(0x3676), 0x6a },
	{ CCI_REG8(0x367a), 0x08 },
	{ CCI_REG8(0x367b), 0x38 },
	{ CCI_REG8(0x367c), 0x08 },
	{ CCI_REG8(0x367d), 0x38 },
	{ CCI_REG8(0x3690), 0x64 },
	{ CCI_REG8(0x3691), 0x63 },
	{ CCI_REG8(0x3692), 0x64 },
	{ CCI_REG8(0x369c), 0x08 },
	{ CCI_REG8(0x369d), 0x38 },
	{ CCI_REG8(0x36e9), 0x23 },
	{ CCI_REG8(0x36ea), 0x25 },
	{ CCI_REG8(0x36eb), 0x05 },
	{ CCI_REG8(0x36ec), 0x15 },
	{ CCI_REG8(0x36ed), 0x04 },
	{ CCI_REG8(0x36f9), 0x33 },
	{ CCI_REG8(0x36fa), 0x25 },
	{ CCI_REG8(0x36fb), 0x23 },
	{ CCI_REG8(0x36fc), 0x01 },
	{ CCI_REG8(0x36fd), 0x04 },
	{ CCI_REG8(0x3900), 0x29 },
	{ CCI_REG8(0x3902), 0xc5 },
	{ CCI_REG8(0x3905), 0xd1 },
	{ CCI_REG8(0x3906), 0x62 },
	{ CCI_REG8(0x3908), 0x41 },
	{ CCI_REG8(0x3909), 0x00 },
	{ CCI_REG8(0x390a), 0x19 },
	{ CCI_REG8(0x390b), 0x00 },
	{ CCI_REG8(0x390c), 0x4c },
	{ CCI_REG8(0x390d), 0x00 },
	{ CCI_REG8(0x390e), 0x19 },
	{ CCI_REG8(0x390f), 0x00 },
	{ CCI_REG8(0x3910), 0x4c },
	{ CCI_REG8(0x391d), 0x04 },
	{ CCI_REG8(0x391e), 0x00 },
	{ CCI_REG8(0x3920), 0x00 },
	{ CCI_REG8(0x3921), 0x4c },
	{ CCI_REG8(0x3922), 0x00 },
	{ CCI_REG8(0x3923), 0x19 },
	{ CCI_REG8(0x3924), 0x00 },
	{ CCI_REG8(0x3925), 0x4c },
	{ CCI_REG8(0x3926), 0x00 },
	{ CCI_REG8(0x3927), 0x19 },
	{ CCI_REG8(0x3933), 0x0a },
	{ CCI_REG8(0x3934), 0x28 },
	{ CCI_REG8(0x3935), 0x18 },
	{ CCI_REG8(0x3936), 0x08 },
	{ CCI_REG8(0x3937), 0x13 },
	{ CCI_REG8(0x3940), 0x68 },
	{ CCI_REG8(0x3942), 0x02 },
	{ CCI_REG8(0x3943), 0x33 },
	{ CCI_REG8(0x3e01), 0xa8 },
	{ CCI_REG8(0x3e02), 0x40 },
	{ CCI_REG8(0x3e09), 0x20 },
	{ CCI_REG8(0x3e1b), 0x35 },
	{ CCI_REG8(0x3e25), 0x03 },
	{ CCI_REG8(0x3e26), 0x20 },
	{ CCI_REG8(0x5781), 0x04 },
	{ CCI_REG8(0x5782), 0x04 },
	{ CCI_REG8(0x5783), 0x02 },
	{ CCI_REG8(0x5784), 0x02 },
	{ CCI_REG8(0x5785), 0x40 },
	{ CCI_REG8(0x5786), 0x20 },
	{ CCI_REG8(0x5787), 0x18 },
	{ CCI_REG8(0x5788), 0x10 },
	{ CCI_REG8(0x5789), 0x10 },
	{ CCI_REG8(0x578a), 0x30 },
	{ CCI_REG8(0x57a4), 0xa0 },
	{ CCI_REG8(0x320e), 0x06 },
	{ CCI_REG8(0x320f), 0x54 },
};

static const s64 sc3235_link_freqs[] = { SC3235_LINK_FREQ };

static const char * const sc3235_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc3235 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc3235_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc3235 *to_sc3235(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc3235, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc3235_gain *sc3235_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc3235_gains) - 1;

	gain = clamp(gain, SC3235_GAIN_UNITY, SC3235_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc3235_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc3235_gains[lo];
}

static int sc3235_set_gain(struct sc3235 *sc3235, u32 gain)
{
	const struct sc3235_gain *g = sc3235_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	/* The vendor driver holds the register group while it retunes */
	cci_write(sc3235->regmap, SC3235_REG_GROUP_HOLD, 0x00, &ret);
	for (i = 0; i < ARRAY_SIZE(sc3235_gain_regs); i++)
		cci_write(sc3235->regmap, sc3235_gain_regs[i], g->val[i], &ret);
	cci_write(sc3235->regmap, SC3235_REG_GROUP_HOLD, 0x30, &ret);

	return ret;
}

/* The vendor driver switches 0x3314 with the exposure and keeps it in between */
static int sc3235_set_exposure(struct sc3235 *sc3235, u32 exposure)
{
	u32 lines = exposure * 2;
	int ret = 0;

	cci_write(sc3235->regmap, SC3235_REG_GROUP_HOLD, 0x00, &ret);
	cci_write(sc3235->regmap, SC3235_REG_EXPOSURE, exposure << 5, &ret);
	if (lines < 0x250)
		cci_write(sc3235->regmap, SC3235_REG_NOISE, 0x14, &ret);
	else if (lines > 0x450)
		cci_write(sc3235->regmap, SC3235_REG_NOISE, 0x04, &ret);
	cci_write(sc3235->regmap, SC3235_REG_GROUP_HOLD, 0x30, &ret);

	return ret;
}

static int sc3235_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc3235_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc3235_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc3235 *sc3235 = container_of(ctrl->handler, struct sc3235, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = min_t(s64, SC3235_EXPOSURE_MAX,
				    SC3235_HEIGHT + ctrl->val -
				    SC3235_EXPOSURE_MARGIN);

		ret = __v4l2_ctrl_modify_range(sc3235->exposure,
					       sc3235->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc3235->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc3235->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = sc3235_set_exposure(sc3235, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc3235_set_gain(sc3235, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc3235->regmap, SC3235_REG_VTS,
			  SC3235_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc3235->regmap, SC3235_REG_FLIP,
				SC3235_FLIP_MIRROR | SC3235_FLIP_VFLIP,
				(sc3235->hflip->val ? SC3235_FLIP_MIRROR : 0) |
				(sc3235->vflip->val ? SC3235_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc3235->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc3235_ctrl_ops = {
	.try_ctrl = sc3235_try_ctrl,
	.s_ctrl = sc3235_set_ctrl,
};

static int sc3235_init_controls(struct sc3235 *sc3235)
{
	struct v4l2_ctrl_handler *hdl = &sc3235->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc3235_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC3235_PIXEL_RATE,
			  SC3235_PIXEL_RATE, 1, SC3235_PIXEL_RATE);

	sc3235->hblank = v4l2_ctrl_new_std(hdl, &sc3235_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC3235_HTS - SC3235_WIDTH,
					   SC3235_HTS - SC3235_WIDTH, 1,
					   SC3235_HTS - SC3235_WIDTH);
	if (sc3235->hblank)
		sc3235->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc3235->vblank = v4l2_ctrl_new_std(hdl, &sc3235_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC3235_VTS_MIN - SC3235_HEIGHT,
					   SC3235_VTS_MAX - SC3235_HEIGHT, 1,
					   SC3235_VTS_DEF - SC3235_HEIGHT);

	sc3235->exposure = v4l2_ctrl_new_std(hdl, &sc3235_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC3235_EXPOSURE_MIN,
					     SC3235_VTS_DEF -
					     SC3235_EXPOSURE_MARGIN, 1,
					     SC3235_VTS_DEF -
					     SC3235_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc3235_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC3235_GAIN_UNITY, SC3235_GAIN_MAX, 1,
			  SC3235_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc3235->hflip = v4l2_ctrl_new_std(hdl, &sc3235_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc3235->vflip = v4l2_ctrl_new_std(hdl, &sc3235_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc3235->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc3235->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc3235_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc3235->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc3235_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc3235 *sc3235 = to_sc3235(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc3235->supplies),
				    sc3235->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc3235->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc3235->supplies),
				       sc3235->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc3235->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc3235->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc3235->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc3235->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc3235_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc3235 *sc3235 = to_sc3235(sd);

	gpiod_set_value_cansleep(sc3235->reset_gpio, 1);
	gpiod_set_value_cansleep(sc3235->pwdn_gpio, 1);
	clk_disable_unprepare(sc3235->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc3235->supplies), sc3235->supplies);

	return 0;
}

static int sc3235_identify(struct sc3235 *sc3235)
{
	u64 id;
	int ret;

	ret = cci_read(sc3235->regmap, SC3235_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc3235->dev, ret, "failed to read chip id\n");

	if (id != SC3235_CHIP_ID)
		return dev_err_probe(sc3235->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc3235_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc3235 *sc3235 = to_sc3235(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc3235->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc3235->regmap, SC3235_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc3235->regmap, sc3235_1920x1080_regs,
				  ARRAY_SIZE(sc3235_1920x1080_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc3235->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc3235->regmap, SC3235_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc3235->dev);

	return ret;
}

static int sc3235_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc3235 *sc3235 = to_sc3235(sd);
	int ret;

	ret = cci_write(sc3235->regmap, SC3235_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc3235->dev);

	return ret;
}

static void sc3235_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC3235_WIDTH;
	fmt->height = SC3235_HEIGHT;
	fmt->code = SC3235_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc3235_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc3235_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC3235_WIDTH;
	crop->height = SC3235_HEIGHT;

	return 0;
}

static int sc3235_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc3235_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc3235_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC3235_MBUS_CODE;

	return 0;
}

static int sc3235_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC3235_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC3235_WIDTH;
	fse->max_width = SC3235_WIDTH;
	fse->min_height = SC3235_HEIGHT;
	fse->max_height = SC3235_HEIGHT;

	return 0;
}

static int sc3235_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC3235_WIDTH;
		sel->r.height = SC3235_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc3235_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc3235_pad_ops = {
	.enum_mbus_code = sc3235_enum_mbus_code,
	.enum_frame_size = sc3235_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc3235_set_fmt,
	.get_selection = sc3235_get_selection,
	.enable_streams = sc3235_enable_streams,
	.disable_streams = sc3235_disable_streams,
};

static const struct v4l2_subdev_ops sc3235_subdev_ops = {
	.video = &sc3235_video_ops,
	.pad = &sc3235_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc3235_internal_ops = {
	.init_state = sc3235_init_state,
};

static int sc3235_check_endpoint(struct sc3235 *sc3235)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc3235->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc3235->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc3235->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc3235->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC3235_LINK_FREQ)
		ret = dev_err_probe(sc3235->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC3235_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc3235_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc3235 *sc3235;
	unsigned int i;
	int ret;

	sc3235 = devm_kzalloc(dev, sizeof(*sc3235), GFP_KERNEL);
	if (!sc3235)
		return -ENOMEM;

	sc3235->dev = dev;

	ret = sc3235_check_endpoint(sc3235);
	if (ret)
		return ret;

	sc3235->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc3235->regmap))
		return dev_err_probe(dev, PTR_ERR(sc3235->regmap),
				     "failed to init CCI\n");

	sc3235->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC3235_XCLK_FREQ);
	if (IS_ERR(sc3235->xclk))
		return dev_err_probe(dev, PTR_ERR(sc3235->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc3235_supply_names); i++)
		sc3235->supplies[i].supply = sc3235_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc3235->supplies),
				      sc3235->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc3235->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc3235->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc3235->reset_gpio),
				     "failed to get reset gpio\n");

	sc3235->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc3235->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc3235->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc3235->sd, client, &sc3235_subdev_ops);
	sc3235->sd.internal_ops = &sc3235_internal_ops;
	sc3235->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc3235->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc3235->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc3235->sd.entity, 1, &sc3235->pad);
	if (ret)
		return ret;

	ret = sc3235_init_controls(sc3235);
	if (ret)
		goto err_entity;

	sc3235->sd.state_lock = sc3235->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc3235->sd);
	if (ret)
		goto err_ctrls;

	ret = sc3235_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc3235_identify(sc3235);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc3235->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc3235_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc3235->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc3235->ctrls);
err_entity:
	media_entity_cleanup(&sc3235->sd.entity);

	return ret;
}

static void sc3235_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc3235 *sc3235 = to_sc3235(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc3235->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc3235_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc3235_pm_ops, sc3235_power_off,
				 sc3235_power_on, NULL);

static const struct of_device_id sc3235_of_match[] = {
	{ .compatible = "smartsens,sc3235" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc3235_of_match);

static struct i2c_driver sc3235_driver = {
	.driver = {
		.name = "sc3235",
		.of_match_table = sc3235_of_match,
		.pm = pm_ptr(&sc3235_pm_ops),
	},
	.probe = sc3235_probe,
	.remove = sc3235_remove,
};
module_i2c_driver(sc3235_driver);

MODULE_DESCRIPTION("SmartSens SC3235 image sensor driver");
MODULE_LICENSE("GPL");
