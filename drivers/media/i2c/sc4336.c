// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC4336 2560x1440 RAW10 MIPI CSI-2 image sensor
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

#define SC4336_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC4336_REG_STREAM		CCI_REG8(0x0100)
#define SC4336_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC4336_CHIP_ID			0xdc42
#define SC4336_REG_VTS			CCI_REG16(0x320e)
#define SC4336_REG_FLIP			CCI_REG8(0x3221)
#define SC4336_FLIP_MIRROR		GENMASK(2, 1)
#define SC4336_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC4336_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC4336_WIDTH			2560
#define SC4336_HEIGHT			1440
#define SC4336_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC4336_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 630 Mbit/s carry 126.0 Mpixel/s of RAW10 */
#define SC4336_LINK_FREQ		315000000
#define SC4336_PIXEL_RATE		126000000
#define SC4336_HTS			2800
/* 1500 lines of 2800 pixel clocks make 30 fps, the fastest the sensor mode runs */
#define SC4336_VTS_MIN			1500
#define SC4336_VTS_DEF			1500
#define SC4336_VTS_MAX			0xffff
#define SC4336_EXPOSURE_MIN		2
#define SC4336_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x3e09, 0x3e07, 0x3632, 0x3631, 0x3636).
 */
#define SC4336_GAIN_UNITY		1024
#define SC4336_GAIN_MAX			16128

struct sc4336_gain {
	u32 gain;
	u8 val[5];
};

static const u32 sc4336_gain_regs[] = {
	CCI_REG8(0x3e09),
	CCI_REG8(0x3e07),
	CCI_REG8(0x3632),
	CCI_REG8(0x3631),
	CCI_REG8(0x3636),
};

static const struct sc4336_gain sc4336_gains[] = {
	{ 1024, { 0x00, 0x80, 0x18, 0x88, 0x25 } },
	{ 1056, { 0x00, 0x84, 0x18, 0x88, 0x25 } },
	{ 1089, { 0x00, 0x88, 0x18, 0x88, 0x25 } },
	{ 1120, { 0x00, 0x8c, 0x18, 0x88, 0x25 } },
	{ 1152, { 0x00, 0x90, 0x18, 0x88, 0x25 } },
	{ 1184, { 0x00, 0x94, 0x18, 0x88, 0x25 } },
	{ 1216, { 0x00, 0x98, 0x18, 0x88, 0x25 } },
	{ 1248, { 0x00, 0x9c, 0x18, 0x88, 0x25 } },
	{ 1280, { 0x00, 0xa0, 0x18, 0x88, 0x25 } },
	{ 1312, { 0x00, 0xa4, 0x18, 0x88, 0x25 } },
	{ 1344, { 0x00, 0xa8, 0x18, 0x88, 0x25 } },
	{ 1376, { 0x00, 0xac, 0x18, 0x88, 0x25 } },
	{ 1408, { 0x00, 0xb0, 0x18, 0x88, 0x25 } },
	{ 1440, { 0x00, 0xb4, 0x18, 0x88, 0x25 } },
	{ 1473, { 0x00, 0xb8, 0x18, 0x88, 0x25 } },
	{ 1504, { 0x00, 0xbc, 0x18, 0x88, 0x25 } },
	{ 1536, { 0x00, 0xc0, 0x18, 0x88, 0x25 } },
	{ 1568, { 0x00, 0xc4, 0x18, 0x88, 0x25 } },
	{ 1601, { 0x00, 0xc8, 0x18, 0x88, 0x25 } },
	{ 1632, { 0x00, 0xcc, 0x18, 0x88, 0x25 } },
	{ 1664, { 0x00, 0xd0, 0x18, 0x88, 0x25 } },
	{ 1696, { 0x00, 0xd4, 0x18, 0x88, 0x25 } },
	{ 1729, { 0x00, 0xd8, 0x18, 0x88, 0x25 } },
	{ 1760, { 0x00, 0xdc, 0x18, 0x88, 0x25 } },
	{ 1792, { 0x00, 0xe0, 0x18, 0x88, 0x25 } },
	{ 1824, { 0x00, 0xe4, 0x18, 0x88, 0x25 } },
	{ 1856, { 0x00, 0xe8, 0x18, 0x88, 0x25 } },
	{ 1888, { 0x00, 0xec, 0x18, 0x88, 0x25 } },
	{ 1920, { 0x00, 0xf0, 0x18, 0x88, 0x25 } },
	{ 1952, { 0x00, 0xf4, 0x18, 0x88, 0x25 } },
	{ 1984, { 0x00, 0xf8, 0x18, 0x88, 0x25 } },
	{ 2016, { 0x00, 0xfc, 0x18, 0x88, 0x25 } },
	{ 2048, { 0x08, 0x80, 0x18, 0x8e, 0x25 } },
	{ 2113, { 0x08, 0x84, 0x18, 0x8e, 0x25 } },
	{ 2176, { 0x08, 0x88, 0x18, 0x8e, 0x25 } },
	{ 2241, { 0x08, 0x8c, 0x18, 0x8e, 0x25 } },
	{ 2304, { 0x08, 0x90, 0x18, 0x8e, 0x25 } },
	{ 2369, { 0x08, 0x94, 0x18, 0x8e, 0x25 } },
	{ 2432, { 0x08, 0x98, 0x18, 0x8e, 0x25 } },
	{ 2496, { 0x08, 0x9c, 0x18, 0x8e, 0x25 } },
	{ 2560, { 0x08, 0xa0, 0x18, 0x8e, 0x25 } },
	{ 2640, { 0x08, 0xa4, 0x18, 0x8e, 0x25 } },
	{ 2688, { 0x08, 0xa8, 0x18, 0x8e, 0x25 } },
	{ 2753, { 0x08, 0xac, 0x18, 0x8e, 0x25 } },
	{ 2816, { 0x08, 0xb0, 0x18, 0x8e, 0x25 } },
	{ 2877, { 0x08, 0xb4, 0x18, 0x8e, 0x25 } },
	{ 2944, { 0x08, 0xb8, 0x18, 0x8e, 0x25 } },
	{ 3011, { 0x08, 0xbc, 0x18, 0x8e, 0x25 } },
	{ 3072, { 0x08, 0xc0, 0x18, 0x8e, 0x25 } },
	{ 3133, { 0x08, 0xc4, 0x18, 0x8e, 0x25 } },
	{ 3200, { 0x08, 0xc8, 0x18, 0x8e, 0x25 } },
	{ 3267, { 0x08, 0xcc, 0x18, 0x8e, 0x25 } },
	{ 3328, { 0x08, 0xd0, 0x18, 0x8e, 0x25 } },
	{ 3389, { 0x08, 0xd4, 0x18, 0x8e, 0x25 } },
	{ 3456, { 0x08, 0xd8, 0x18, 0x8e, 0x25 } },
	{ 3523, { 0x08, 0xdc, 0x18, 0x8e, 0x25 } },
	{ 3584, { 0x08, 0xe0, 0x18, 0x8e, 0x25 } },
	{ 3645, { 0x08, 0xe4, 0x18, 0x8e, 0x25 } },
	{ 3712, { 0x08, 0xe8, 0x18, 0x8e, 0x25 } },
	{ 3779, { 0x08, 0xec, 0x18, 0x8e, 0x25 } },
	{ 3840, { 0x08, 0xf0, 0x18, 0x8e, 0x25 } },
	{ 3901, { 0x08, 0xf4, 0x18, 0x8e, 0x25 } },
	{ 3968, { 0x08, 0xf8, 0x18, 0x8e, 0x25 } },
	{ 4035, { 0x08, 0xfc, 0x18, 0x8e, 0x25 } },
	{ 4096, { 0x09, 0x80, 0x18, 0x8e, 0x25 } },
	{ 4229, { 0x09, 0x84, 0x18, 0x8e, 0x25 } },
	{ 4352, { 0x09, 0x88, 0x18, 0x8e, 0x25 } },
	{ 4485, { 0x09, 0x8c, 0x18, 0x8e, 0x25 } },
	{ 4608, { 0x09, 0x90, 0x18, 0x8e, 0x25 } },
	{ 4741, { 0x09, 0x94, 0x18, 0x8e, 0x25 } },
	{ 4864, { 0x09, 0x98, 0x18, 0x8e, 0x25 } },
	{ 4997, { 0x09, 0x9c, 0x18, 0x8e, 0x25 } },
	{ 5120, { 0x09, 0xa0, 0x18, 0x8e, 0x25 } },
	{ 5253, { 0x09, 0xa4, 0x18, 0x8e, 0x25 } },
	{ 5376, { 0x09, 0xa8, 0x18, 0x8e, 0x25 } },
	{ 5509, { 0x09, 0xac, 0x18, 0x8e, 0x25 } },
	{ 5632, { 0x09, 0xb0, 0x18, 0x8e, 0x25 } },
	{ 5765, { 0x09, 0xb4, 0x18, 0x8e, 0x25 } },
	{ 5888, { 0x09, 0xb8, 0x18, 0x8e, 0x25 } },
	{ 6021, { 0x09, 0xbc, 0x18, 0x8e, 0x25 } },
	{ 6144, { 0x09, 0xc0, 0x18, 0x8e, 0x25 } },
	{ 6277, { 0x09, 0xc4, 0x18, 0x8e, 0x25 } },
	{ 6400, { 0x09, 0xc8, 0x18, 0x8e, 0x25 } },
	{ 6533, { 0x09, 0xcc, 0x18, 0x8e, 0x25 } },
	{ 6656, { 0x09, 0xd0, 0x18, 0x8e, 0x25 } },
	{ 6789, { 0x09, 0xd4, 0x18, 0x8e, 0x25 } },
	{ 6912, { 0x09, 0xd8, 0x18, 0x8e, 0x25 } },
	{ 7045, { 0x09, 0xdc, 0x18, 0x8e, 0x25 } },
	{ 7168, { 0x09, 0xe0, 0x18, 0x8e, 0x25 } },
	{ 7301, { 0x09, 0xe4, 0x18, 0x8e, 0x25 } },
	{ 7424, { 0x09, 0xe8, 0x18, 0x8e, 0x25 } },
	{ 7557, { 0x09, 0xec, 0x18, 0x8e, 0x25 } },
	{ 7680, { 0x09, 0xf0, 0x18, 0x8e, 0x25 } },
	{ 7813, { 0x09, 0xf4, 0x18, 0x8e, 0x25 } },
	{ 7936, { 0x09, 0xf8, 0x18, 0x8e, 0x25 } },
	{ 8069, { 0x09, 0xfc, 0x18, 0x8e, 0x25 } },
	{ 8192, { 0x0b, 0x80, 0x18, 0x8e, 0x25 } },
	{ 8448, { 0x0b, 0x84, 0x18, 0x8e, 0x25 } },
	{ 8704, { 0x0b, 0x88, 0x18, 0x8e, 0x25 } },
	{ 8960, { 0x0b, 0x8c, 0x18, 0x8e, 0x25 } },
	{ 9216, { 0x0b, 0x90, 0x18, 0x8e, 0x25 } },
	{ 9472, { 0x0b, 0x94, 0x18, 0x8e, 0x25 } },
	{ 9728, { 0x0b, 0x98, 0x18, 0x8e, 0x25 } },
	{ 9984, { 0x0b, 0x9c, 0x18, 0x8e, 0x25 } },
	{ 10240, { 0x0b, 0xa0, 0x18, 0x8e, 0x25 } },
	{ 10496, { 0x0b, 0xa4, 0x18, 0x8e, 0x25 } },
	{ 10752, { 0x0b, 0xa8, 0x18, 0x8e, 0x25 } },
	{ 11008, { 0x0b, 0xac, 0x18, 0x8e, 0x25 } },
	{ 11264, { 0x0b, 0xb0, 0x18, 0x8e, 0x25 } },
	{ 11520, { 0x0b, 0xb4, 0x18, 0x8e, 0x25 } },
	{ 11776, { 0x0b, 0xb8, 0x18, 0x8e, 0x25 } },
	{ 12032, { 0x0b, 0xbc, 0x18, 0x8e, 0x25 } },
	{ 12288, { 0x0b, 0xc0, 0x18, 0x8e, 0x25 } },
	{ 12544, { 0x0b, 0xc4, 0x18, 0x8e, 0x25 } },
	{ 12800, { 0x0b, 0xc8, 0x18, 0x8e, 0x25 } },
	{ 13056, { 0x0b, 0xcc, 0x18, 0x8e, 0x25 } },
	{ 13312, { 0x0b, 0xd0, 0x18, 0x8e, 0x25 } },
	{ 13568, { 0x0b, 0xd4, 0x18, 0x8e, 0x25 } },
	{ 13824, { 0x0b, 0xd8, 0x18, 0x8e, 0x25 } },
	{ 14080, { 0x0b, 0xdc, 0x18, 0x8e, 0x25 } },
	{ 14336, { 0x0b, 0xe0, 0x18, 0x8e, 0x25 } },
	{ 14592, { 0x0b, 0xe4, 0x18, 0x8e, 0x25 } },
	{ 14848, { 0x0b, 0xe8, 0x18, 0x8e, 0x25 } },
	{ 15104, { 0x0b, 0xec, 0x18, 0x8e, 0x25 } },
	{ 15360, { 0x0b, 0xf0, 0x18, 0x8e, 0x25 } },
	{ 15616, { 0x0b, 0xf4, 0x18, 0x8e, 0x25 } },
	{ 15872, { 0x0b, 0xf8, 0x18, 0x8e, 0x25 } },
	{ 16128, { 0x0b, 0xfc, 0x18, 0x8e, 0x25 } },
};

/* 2 lanes, 24 MHz xclk, 630 Mbit/s per lane, 126.0 MHz pixel clock */
static const struct cci_reg_sequence sc4336_2560x1440_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x301f), 0x01 },
	{ CCI_REG8(0x30b8), 0x44 },
	{ CCI_REG8(0x3221), 0x66 },
	{ CCI_REG8(0x3253), 0x10 },
	{ CCI_REG8(0x3301), 0x0a },
	{ CCI_REG8(0x3302), 0xff },
	{ CCI_REG8(0x3305), 0x00 },
	{ CCI_REG8(0x3306), 0x90 },
	{ CCI_REG8(0x3308), 0x20 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0xb0 },
	{ CCI_REG8(0x330d), 0xf0 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x335e), 0x06 },
	{ CCI_REG8(0x335f), 0x0a },
	{ CCI_REG8(0x3364), 0x5e },
	{ CCI_REG8(0x337d), 0x0e },
	{ CCI_REG8(0x3390), 0x08 },
	{ CCI_REG8(0x3391), 0x09 },
	{ CCI_REG8(0x3392), 0x0f },
	{ CCI_REG8(0x3393), 0x18 },
	{ CCI_REG8(0x3394), 0x60 },
	{ CCI_REG8(0x3395), 0xff },
	{ CCI_REG8(0x3396), 0x08 },
	{ CCI_REG8(0x3397), 0x09 },
	{ CCI_REG8(0x3398), 0x0f },
	{ CCI_REG8(0x3399), 0x0a },
	{ CCI_REG8(0x339a), 0x18 },
	{ CCI_REG8(0x339b), 0x60 },
	{ CCI_REG8(0x339c), 0xff },
	{ CCI_REG8(0x33a2), 0x04 },
	{ CCI_REG8(0x33ad), 0x3c },
	{ CCI_REG8(0x33b2), 0x40 },
	{ CCI_REG8(0x33b3), 0x30 },
	{ CCI_REG8(0x33f8), 0x00 },
	{ CCI_REG8(0x33f9), 0xa0 },
	{ CCI_REG8(0x33fa), 0x00 },
	{ CCI_REG8(0x33fb), 0xe0 },
	{ CCI_REG8(0x33fc), 0x09 },
	{ CCI_REG8(0x33fd), 0x1f },
	{ CCI_REG8(0x349f), 0x03 },
	{ CCI_REG8(0x34a6), 0x09 },
	{ CCI_REG8(0x34a7), 0x1f },
	{ CCI_REG8(0x34a8), 0x28 },
	{ CCI_REG8(0x34a9), 0x28 },
	{ CCI_REG8(0x34aa), 0x01 },
	{ CCI_REG8(0x34ab), 0xd0 },
	{ CCI_REG8(0x34ac), 0x02 },
	{ CCI_REG8(0x34ad), 0x10 },
	{ CCI_REG8(0x34f8), 0x1f },
	{ CCI_REG8(0x34f9), 0x20 },
	{ CCI_REG8(0x3630), 0xc0 },
	{ CCI_REG8(0x3631), 0x84 },
	{ CCI_REG8(0x3633), 0x44 },
	{ CCI_REG8(0x3637), 0x4c },
	{ CCI_REG8(0x3641), 0x38 },
	{ CCI_REG8(0x3670), 0x56 },
	{ CCI_REG8(0x3674), 0xc0 },
	{ CCI_REG8(0x3675), 0xa0 },
	{ CCI_REG8(0x3676), 0xa0 },
	{ CCI_REG8(0x3677), 0x84 },
	{ CCI_REG8(0x3678), 0x88 },
	{ CCI_REG8(0x3679), 0x8a },
	{ CCI_REG8(0x367c), 0x09 },
	{ CCI_REG8(0x367d), 0x0b },
	{ CCI_REG8(0x367e), 0x08 },
	{ CCI_REG8(0x367f), 0x0f },
	{ CCI_REG8(0x3696), 0x44 },
	{ CCI_REG8(0x3697), 0x54 },
	{ CCI_REG8(0x3698), 0x54 },
	{ CCI_REG8(0x36a0), 0x0f },
	{ CCI_REG8(0x36a1), 0x1f },
	{ CCI_REG8(0x36b0), 0x81 },
	{ CCI_REG8(0x36b1), 0x83 },
	{ CCI_REG8(0x36b2), 0x85 },
	{ CCI_REG8(0x36b3), 0x8b },
	{ CCI_REG8(0x36b4), 0x09 },
	{ CCI_REG8(0x36b5), 0x0b },
	{ CCI_REG8(0x36b6), 0x0f },
	{ CCI_REG8(0x370f), 0x01 },
	{ CCI_REG8(0x3722), 0x09 },
	{ CCI_REG8(0x3724), 0x21 },
	{ CCI_REG8(0x3771), 0x09 },
	{ CCI_REG8(0x3772), 0x05 },
	{ CCI_REG8(0x3773), 0x05 },
	{ CCI_REG8(0x377a), 0x0f },
	{ CCI_REG8(0x377b), 0x1f },
	{ CCI_REG8(0x3905), 0x8c },
	{ CCI_REG8(0x391d), 0x04 },
	{ CCI_REG8(0x3926), 0x21 },
	{ CCI_REG8(0x3933), 0x80 },
	{ CCI_REG8(0x3934), 0x03 },
	{ CCI_REG8(0x3935), 0x00 },
	{ CCI_REG8(0x3936), 0x1b },
	{ CCI_REG8(0x3937), 0x76 },
	{ CCI_REG8(0x3938), 0x75 },
	{ CCI_REG8(0x3939), 0x00 },
	{ CCI_REG8(0x393a), 0x00 },
	{ CCI_REG8(0x39dc), 0x02 },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0x5d },
	{ CCI_REG8(0x3e02), 0x40 },
	{ CCI_REG8(0x440e), 0x02 },
	{ CCI_REG8(0x4509), 0x28 },
	{ CCI_REG8(0x450d), 0x32 },
	{ CCI_REG8(0x5000), 0x06 },
	{ CCI_REG8(0x5799), 0x46 },
	{ CCI_REG8(0x579a), 0x77 },
	{ CCI_REG8(0x57d9), 0x46 },
	{ CCI_REG8(0x57da), 0x77 },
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
	{ CCI_REG8(0x36e9), 0x44 },
	{ CCI_REG8(0x37f9), 0x44 },
};

static const s64 sc4336_link_freqs[] = { SC4336_LINK_FREQ };

static const char * const sc4336_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc4336 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc4336_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc4336 *to_sc4336(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc4336, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc4336_gain *sc4336_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc4336_gains) - 1;

	gain = clamp(gain, SC4336_GAIN_UNITY, SC4336_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc4336_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc4336_gains[lo];
}

static int sc4336_set_gain(struct sc4336 *sc4336, u32 gain)
{
	const struct sc4336_gain *g = sc4336_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc4336_gain_regs); i++)
		cci_write(sc4336->regmap, sc4336_gain_regs[i], g->val[i], &ret);

	return ret;
}

static int sc4336_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc4336_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc4336_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc4336 *sc4336 = container_of(ctrl->handler, struct sc4336, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC4336_HEIGHT + ctrl->val - SC4336_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc4336->exposure,
					       sc4336->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc4336->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc4336->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc4336->regmap, SC4336_REG_EXPOSURE,
			  ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc4336_set_gain(sc4336, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc4336->regmap, SC4336_REG_VTS,
			  SC4336_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc4336->regmap, SC4336_REG_FLIP,
				SC4336_FLIP_MIRROR | SC4336_FLIP_VFLIP,
				(sc4336->hflip->val ? SC4336_FLIP_MIRROR : 0) |
				(sc4336->vflip->val ? SC4336_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc4336->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc4336_ctrl_ops = {
	.try_ctrl = sc4336_try_ctrl,
	.s_ctrl = sc4336_set_ctrl,
};

static int sc4336_init_controls(struct sc4336 *sc4336)
{
	struct v4l2_ctrl_handler *hdl = &sc4336->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc4336_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC4336_PIXEL_RATE,
			  SC4336_PIXEL_RATE, 1, SC4336_PIXEL_RATE);

	sc4336->hblank = v4l2_ctrl_new_std(hdl, &sc4336_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC4336_HTS - SC4336_WIDTH,
					   SC4336_HTS - SC4336_WIDTH, 1,
					   SC4336_HTS - SC4336_WIDTH);
	if (sc4336->hblank)
		sc4336->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc4336->vblank = v4l2_ctrl_new_std(hdl, &sc4336_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC4336_VTS_MIN - SC4336_HEIGHT,
					   SC4336_VTS_MAX - SC4336_HEIGHT, 1,
					   SC4336_VTS_DEF - SC4336_HEIGHT);

	sc4336->exposure = v4l2_ctrl_new_std(hdl, &sc4336_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC4336_EXPOSURE_MIN,
					     SC4336_VTS_DEF -
					     SC4336_EXPOSURE_MARGIN, 1,
					     SC4336_VTS_DEF -
					     SC4336_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc4336_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC4336_GAIN_UNITY, SC4336_GAIN_MAX, 1,
			  SC4336_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc4336->hflip = v4l2_ctrl_new_std(hdl, &sc4336_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc4336->vflip = v4l2_ctrl_new_std(hdl, &sc4336_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc4336->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc4336->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc4336_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc4336->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc4336_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc4336 *sc4336 = to_sc4336(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc4336->supplies),
				    sc4336->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc4336->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc4336->supplies),
				       sc4336->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc4336->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc4336->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc4336->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc4336->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc4336_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc4336 *sc4336 = to_sc4336(sd);

	gpiod_set_value_cansleep(sc4336->reset_gpio, 1);
	gpiod_set_value_cansleep(sc4336->pwdn_gpio, 1);
	clk_disable_unprepare(sc4336->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc4336->supplies), sc4336->supplies);

	return 0;
}

static int sc4336_identify(struct sc4336 *sc4336)
{
	u64 id;
	int ret;

	ret = cci_read(sc4336->regmap, SC4336_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc4336->dev, ret, "failed to read chip id\n");

	if (id != SC4336_CHIP_ID)
		return dev_err_probe(sc4336->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc4336_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc4336 *sc4336 = to_sc4336(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc4336->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc4336->regmap, SC4336_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc4336->regmap, sc4336_2560x1440_regs,
				  ARRAY_SIZE(sc4336_2560x1440_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc4336->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc4336->regmap, SC4336_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc4336->dev);

	return ret;
}

static int sc4336_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc4336 *sc4336 = to_sc4336(sd);
	int ret;

	ret = cci_write(sc4336->regmap, SC4336_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc4336->dev);

	return ret;
}

static void sc4336_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC4336_WIDTH;
	fmt->height = SC4336_HEIGHT;
	fmt->code = SC4336_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc4336_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc4336_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC4336_WIDTH;
	crop->height = SC4336_HEIGHT;

	return 0;
}

static int sc4336_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc4336_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc4336_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC4336_MBUS_CODE;

	return 0;
}

static int sc4336_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC4336_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC4336_WIDTH;
	fse->max_width = SC4336_WIDTH;
	fse->min_height = SC4336_HEIGHT;
	fse->max_height = SC4336_HEIGHT;

	return 0;
}

static int sc4336_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC4336_WIDTH;
		sel->r.height = SC4336_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc4336_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc4336_pad_ops = {
	.enum_mbus_code = sc4336_enum_mbus_code,
	.enum_frame_size = sc4336_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc4336_set_fmt,
	.get_selection = sc4336_get_selection,
	.enable_streams = sc4336_enable_streams,
	.disable_streams = sc4336_disable_streams,
};

static const struct v4l2_subdev_ops sc4336_subdev_ops = {
	.video = &sc4336_video_ops,
	.pad = &sc4336_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc4336_internal_ops = {
	.init_state = sc4336_init_state,
};

static int sc4336_check_endpoint(struct sc4336 *sc4336)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc4336->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc4336->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc4336->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc4336->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC4336_LINK_FREQ)
		ret = dev_err_probe(sc4336->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC4336_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc4336_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc4336 *sc4336;
	unsigned int i;
	int ret;

	sc4336 = devm_kzalloc(dev, sizeof(*sc4336), GFP_KERNEL);
	if (!sc4336)
		return -ENOMEM;

	sc4336->dev = dev;

	ret = sc4336_check_endpoint(sc4336);
	if (ret)
		return ret;

	sc4336->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc4336->regmap))
		return dev_err_probe(dev, PTR_ERR(sc4336->regmap),
				     "failed to init CCI\n");

	sc4336->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC4336_XCLK_FREQ);
	if (IS_ERR(sc4336->xclk))
		return dev_err_probe(dev, PTR_ERR(sc4336->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc4336_supply_names); i++)
		sc4336->supplies[i].supply = sc4336_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc4336->supplies),
				      sc4336->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc4336->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc4336->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc4336->reset_gpio),
				     "failed to get reset gpio\n");

	sc4336->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc4336->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc4336->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc4336->sd, client, &sc4336_subdev_ops);
	sc4336->sd.internal_ops = &sc4336_internal_ops;
	sc4336->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc4336->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc4336->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc4336->sd.entity, 1, &sc4336->pad);
	if (ret)
		return ret;

	ret = sc4336_init_controls(sc4336);
	if (ret)
		goto err_entity;

	sc4336->sd.state_lock = sc4336->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc4336->sd);
	if (ret)
		goto err_ctrls;

	ret = sc4336_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc4336_identify(sc4336);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc4336->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc4336_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc4336->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc4336->ctrls);
err_entity:
	media_entity_cleanup(&sc4336->sd.entity);

	return ret;
}

static void sc4336_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc4336 *sc4336 = to_sc4336(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc4336->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc4336_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc4336_pm_ops, sc4336_power_off,
				 sc4336_power_on, NULL);

static const struct of_device_id sc4336_of_match[] = {
	{ .compatible = "smartsens,sc4336" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc4336_of_match);

static struct i2c_driver sc4336_driver = {
	.driver = {
		.name = "sc4336",
		.of_match_table = sc4336_of_match,
		.pm = pm_ptr(&sc4336_pm_ops),
	},
	.probe = sc4336_probe,
	.remove = sc4336_remove,
};
module_i2c_driver(sc4336_driver);

MODULE_DESCRIPTION("SmartSens SC4336 image sensor driver");
MODULE_LICENSE("GPL");
