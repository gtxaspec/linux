// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the PixArt PS5250 1920x1080 RAW10 DVP image sensor
 *
 * The register sequence and the analogue gain steps are those of the
 * sensor vendor's driver. Analogue gain is exposed in linear Q10 units
 * (1024 = 1.0x) and the driver rounds a request down to the nearest step
 * the sensor has, so a consumer reads back the gain the sensor really has.
 * The registers are in pages; the ones that change at run time are in page 1
 * and take effect when 0x09 is written. The exposure is set as the number of
 * lines from the end of the frame at which it starts, so it follows the frame
 * length.
 *
 * Copyright 2026 gtxaspec
 */

#include <linux/array_size.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define PS5250_REG_PAGE			CCI_REG8(0xef)
#define PS5250_REG_LATCH			CCI_REG8(0x09)
#define PS5250_REG_LPF			CCI_REG16(0x0a)
#define PS5250_REG_OFFNY			CCI_REG16(0x0c)
#define PS5250_REG_AGAIN			CCI_REG8(0x83)
#define PS5250_REG_CHIP_ID		CCI_REG16(0x00)
#define PS5250_CHIP_ID			0x5250

#define PS5250_WIDTH			1920
#define PS5250_HEIGHT			1080
#define PS5250_MBUS_CODE			MEDIA_BUS_FMT_SBGGR10_1X10
#define PS5250_XCLK_FREQ			(24 * HZ_PER_MHZ)
#define PS5250_PIXEL_RATE		(76000 * HZ_PER_KHZ)
#define PS5250_HTS			2252
#define PS5250_VTS_MIN			1125
#define PS5250_VTS_DEF			1349
#define PS5250_VTS_MAX			0xffff
#define PS5250_EXPOSURE_MIN		2
#define PS5250_EXPOSURE_MARGIN		2

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain register is in sixteenths of an octave, from 1.0x to 32.0x.
 */
#define PS5250_GAIN_UNITY		1024
#define PS5250_GAIN_MAX			32766

static const u32 ps5250_gains[] = {
	1024,
	1088,
	1152,
	1216,
	1280,
	1344,
	1408,
	1472,
	1536,
	1600,
	1664,
	1728,
	1792,
	1856,
	1920,
	1984,
	2048,
	2176,
	2304,
	2432,
	2560,
	2688,
	2816,
	2944,
	3072,
	3200,
	3328,
	3456,
	3584,
	3712,
	3840,
	3968,
	4096,
	4352,
	4608,
	4864,
	5120,
	5376,
	5632,
	5888,
	6144,
	6400,
	6656,
	6912,
	7168,
	7424,
	7680,
	7936,
	8192,
	8704,
	9216,
	9728,
	10240,
	10752,
	11263,
	11775,
	12287,
	12799,
	13311,
	13823,
	14335,
	14847,
	15359,
	15871,
	16383,
	17407,
	18431,
	19455,
	20479,
	21503,
	22527,
	23551,
	24575,
	25599,
	26623,
	27646,
	28671,
	29694,
	30718,
	31742,
	32766,
};

/* 1080p, 24 MHz xclk, 76.00 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence ps5250_regs_0[] = {
	{ CCI_REG8(0xef), 0x00 },
	{ CCI_REG8(0x06), 0x02 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0xa0 },
	{ CCI_REG8(0x10), 0x00 },
	{ CCI_REG8(0x11), 0x00 },
	{ CCI_REG8(0x12), 0x80 },
	{ CCI_REG8(0x13), 0x00 },
	{ CCI_REG8(0x14), 0xbf },
	{ CCI_REG8(0x15), 0x07 },
	{ CCI_REG8(0x16), 0xbf },
	{ CCI_REG8(0x17), 0xbf },
	{ CCI_REG8(0x18), 0xbf },
	{ CCI_REG8(0x19), 0x64 },
	{ CCI_REG8(0x1b), 0x64 },
	{ CCI_REG8(0x1c), 0x64 },
	{ CCI_REG8(0x1d), 0x64 },
	{ CCI_REG8(0x1e), 0x64 },
	{ CCI_REG8(0x1f), 0x64 },
	{ CCI_REG8(0x20), 0x64 },
	{ CCI_REG8(0x21), 0x00 },
	{ CCI_REG8(0x23), 0x00 },
	{ CCI_REG8(0x24), 0x00 },
	{ CCI_REG8(0x25), 0x00 },
	{ CCI_REG8(0x26), 0x00 },
	{ CCI_REG8(0x27), 0x00 },
	{ CCI_REG8(0x28), 0x00 },
	{ CCI_REG8(0x29), 0x64 },
	{ CCI_REG8(0x2b), 0x64 },
	{ CCI_REG8(0x2c), 0x64 },
	{ CCI_REG8(0x2d), 0x64 },
	{ CCI_REG8(0x2e), 0x64 },
	{ CCI_REG8(0x2f), 0x64 },
	{ CCI_REG8(0x30), 0x64 },
	{ CCI_REG8(0x31), 0x0f },
	{ CCI_REG8(0x32), 0x00 },
	{ CCI_REG8(0x33), 0x64 },
	{ CCI_REG8(0x34), 0x64 },
	{ CCI_REG8(0x54), 0xc3 },
	{ CCI_REG8(0x55), 0x21 },
	{ CCI_REG8(0x56), 0x1d },
	{ CCI_REG8(0x57), 0x2d },
	{ CCI_REG8(0x58), 0x3d },
	{ CCI_REG8(0x5a), 0x00 },
	{ CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5c), 0x00 },
	{ CCI_REG8(0x5e), 0x01 },
	{ CCI_REG8(0x5f), 0x90 },
	{ CCI_REG8(0x60), 0x9a },
	{ CCI_REG8(0x61), 0xff },
	{ CCI_REG8(0x62), 0x07 },
	{ CCI_REG8(0x63), 0x46 },
	{ CCI_REG8(0x64), 0x05 },
	{ CCI_REG8(0x65), 0x82 },
	{ CCI_REG8(0x66), 0x05 },
	{ CCI_REG8(0x67), 0xbe },
	{ CCI_REG8(0x68), 0x05 },
	{ CCI_REG8(0x69), 0x05 },
	{ CCI_REG8(0x6a), 0x36 },
	{ CCI_REG8(0x6b), 0x00 },
	{ CCI_REG8(0x6c), 0x00 },
	{ CCI_REG8(0x6d), 0x00 },
	{ CCI_REG8(0x6e), 0x00 },
	{ CCI_REG8(0x6f), 0x20 },
	{ CCI_REG8(0x70), 0x00 },
	{ CCI_REG8(0x71), 0x1c },
	{ CCI_REG8(0x72), 0x00 },
	{ CCI_REG8(0x73), 0x96 },
	{ CCI_REG8(0x74), 0x96 },
	{ CCI_REG8(0x75), 0x00 },
	{ CCI_REG8(0x76), 0xfd },
	{ CCI_REG8(0x77), 0xfd },
	{ CCI_REG8(0x78), 0x77 },
	{ CCI_REG8(0x79), 0x34 },
	{ CCI_REG8(0x7a), 0x00 },
	{ CCI_REG8(0x7b), 0x03 },
	{ CCI_REG8(0x7c), 0x96 },
	{ CCI_REG8(0x7d), 0xf8 },
	{ CCI_REG8(0x7e), 0x00 },
	{ CCI_REG8(0x7f), 0xa0 },
	{ CCI_REG8(0x80), 0x0e },
	{ CCI_REG8(0x81), 0x80 },
	{ CCI_REG8(0x82), 0x71 },
	{ CCI_REG8(0x83), 0x01 },
	{ CCI_REG8(0x84), 0x00 },
	{ CCI_REG8(0x85), 0x96 },
	{ CCI_REG8(0x86), 0x00 },
	{ CCI_REG8(0x87), 0xc8 },
	{ CCI_REG8(0x88), 0x09 },
	{ CCI_REG8(0x89), 0x01 },
	{ CCI_REG8(0x8b), 0x00 },
	{ CCI_REG8(0x8c), 0x00 },
	{ CCI_REG8(0x8d), 0x00 },
	{ CCI_REG8(0x8e), 0x00 },
	{ CCI_REG8(0x8f), 0x00 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x91), 0x00 },
	{ CCI_REG8(0x92), 0x11 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x00 },
	{ CCI_REG8(0x95), 0x00 },
	{ CCI_REG8(0x96), 0x00 },
	{ CCI_REG8(0x97), 0x00 },
	{ CCI_REG8(0x99), 0x00 },
	{ CCI_REG8(0x9a), 0x00 },
	{ CCI_REG8(0x9b), 0x09 },
	{ CCI_REG8(0x9c), 0x00 },
	{ CCI_REG8(0x9d), 0x00 },
	{ CCI_REG8(0x9e), 0x08 },
	{ CCI_REG8(0x9f), 0x03 },
	{ CCI_REG8(0xa0), 0xe0 },
	{ CCI_REG8(0xa1), 0x40 },
	{ CCI_REG8(0xa2), 0x30 },
	{ CCI_REG8(0xa3), 0x03 },
	{ CCI_REG8(0xa4), 0xff },
	{ CCI_REG8(0xa6), 0x00 },
	{ CCI_REG8(0xa8), 0x00 },
	{ CCI_REG8(0xa9), 0x11 },
	{ CCI_REG8(0xaa), 0x65 },
	{ CCI_REG8(0xab), 0x65 },
	{ CCI_REG8(0xad), 0x00 },
	{ CCI_REG8(0xae), 0x00 },
	{ CCI_REG8(0xaf), 0x00 },
	{ CCI_REG8(0xb0), 0x00 },
	{ CCI_REG8(0xb1), 0x00 },
	{ CCI_REG8(0xbe), 0x15 },
	{ CCI_REG8(0xbf), 0x00 },
	{ CCI_REG8(0xc0), 0x10 },
	{ CCI_REG8(0xc1), 0x01 },
	{ CCI_REG8(0xc7), 0x10 },
	{ CCI_REG8(0xc8), 0x01 },
	{ CCI_REG8(0xc9), 0x00 },
	{ CCI_REG8(0xca), 0x55 },
	{ CCI_REG8(0xcb), 0x06 },
	{ CCI_REG8(0xcc), 0x09 },
	{ CCI_REG8(0xcd), 0x00 },
	{ CCI_REG8(0xce), 0xa2 },
	{ CCI_REG8(0xcf), 0x00 },
	{ CCI_REG8(0xd0), 0x02 },
	{ CCI_REG8(0xd1), 0x10 },
	{ CCI_REG8(0xd2), 0x1e },
	{ CCI_REG8(0xd3), 0x19 },
	{ CCI_REG8(0xd4), 0x04 },
	{ CCI_REG8(0xd5), 0x18 },
	{ CCI_REG8(0xd6), 0xc8 },
	{ CCI_REG8(0xd9), 0x64 },
	{ CCI_REG8(0xda), 0x12 },
	{ CCI_REG8(0xdb), 0x84 },
	{ CCI_REG8(0xdc), 0x31 },
	{ CCI_REG8(0xf0), 0x00 },
	{ CCI_REG8(0xf1), 0x00 },
	{ CCI_REG8(0xf2), 0x00 },
	{ CCI_REG8(0xf3), 0x00 },
	{ CCI_REG8(0xf4), 0x00 },
	{ CCI_REG8(0xf5), 0x40 },
	{ CCI_REG8(0xf6), 0x00 },
	{ CCI_REG8(0xf7), 0x00 },
	{ CCI_REG8(0xf8), 0x00 },
	{ CCI_REG8(0xed), 0x01 },
	{ CCI_REG8(0xef), 0x01 },
	{ CCI_REG8(0x02), 0xff },
	{ CCI_REG8(0x03), 0x03 },
	{ CCI_REG8(0x04), 0x10 },
	{ CCI_REG8(0x05), 0x01 },
	{ CCI_REG8(0x06), 0xff },
	{ CCI_REG8(0x07), 0x04 },
	{ CCI_REG8(0x08), 0x00 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x05 },
	{ CCI_REG8(0x0b), 0x44 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x0d), 0x02 },
	{ CCI_REG8(0x0e), 0x01 },
	{ CCI_REG8(0x0f), 0x2c },
	{ CCI_REG8(0x10), 0x00 },
	{ CCI_REG8(0x11), 0x00 },
	{ CCI_REG8(0x12), 0x00 },
	{ CCI_REG8(0x13), 0x00 },
	{ CCI_REG8(0x14), 0x01 },
	{ CCI_REG8(0x15), 0x00 },
	{ CCI_REG8(0x16), 0x00 },
	{ CCI_REG8(0x17), 0x00 },
	{ CCI_REG8(0x1a), 0x00 },
	{ CCI_REG8(0x1b), 0x07 },
	{ CCI_REG8(0x1c), 0x90 },
	{ CCI_REG8(0x1d), 0x04 },
	{ CCI_REG8(0x1e), 0x43 },
	{ CCI_REG8(0x1f), 0x00 },
	{ CCI_REG8(0x20), 0x04 },
	{ CCI_REG8(0x21), 0x00 },
	{ CCI_REG8(0x22), 0xd4 },
	{ CCI_REG8(0x23), 0x10 },
	{ CCI_REG8(0x24), 0xa0 },
	{ CCI_REG8(0x25), 0x00 },
	{ CCI_REG8(0x26), 0x08 },
	{ CCI_REG8(0x27), 0x08 },
	{ CCI_REG8(0x28), 0xcc },
	{ CCI_REG8(0x29), 0x02 },
	{ CCI_REG8(0x2a), 0x08 },
	{ CCI_REG8(0x2b), 0x93 },
	{ CCI_REG8(0x2c), 0x10 },
	{ CCI_REG8(0x2d), 0x12 },
	{ CCI_REG8(0x2e), 0x78 },
	{ CCI_REG8(0x2f), 0x10 },
	{ CCI_REG8(0x30), 0x2e },
	{ CCI_REG8(0x31), 0x84 },
	{ CCI_REG8(0x32), 0x10 },
	{ CCI_REG8(0x33), 0x2e },
	{ CCI_REG8(0x34), 0x84 },
	{ CCI_REG8(0x35), 0x01 },
	{ CCI_REG8(0x36), 0x00 },
	{ CCI_REG8(0x37), 0x90 },
	{ CCI_REG8(0x38), 0x44 },
	{ CCI_REG8(0x39), 0xc2 },
	{ CCI_REG8(0x3a), 0xff },
	{ CCI_REG8(0x3b), 0x0a },
	{ CCI_REG8(0x3c), 0x08 },
	{ CCI_REG8(0x3d), 0x04 },
	{ CCI_REG8(0x3e), 0x20 },
	{ CCI_REG8(0x3f), 0x22 },
	{ CCI_REG8(0x40), 0xff },
	{ CCI_REG8(0x41), 0x0f },
	{ CCI_REG8(0x42), 0xc8 },
	{ CCI_REG8(0x43), 0xff },
	{ CCI_REG8(0x44), 0x04 },
	{ CCI_REG8(0x47), 0x00 },
	{ CCI_REG8(0x48), 0x73 },
	{ CCI_REG8(0x49), 0x0a },
	{ CCI_REG8(0x4a), 0x21 },
	{ CCI_REG8(0x4b), 0x1e },
	{ CCI_REG8(0x4c), 0xbe },
	{ CCI_REG8(0x4d), 0x08 },
	{ CCI_REG8(0x4e), 0x41 },
	{ CCI_REG8(0x4f), 0x01 },
	{ CCI_REG8(0x50), 0x08 },
	{ CCI_REG8(0x51), 0x03 },
	{ CCI_REG8(0x52), 0xe8 },
	{ CCI_REG8(0x53), 0x08 },
	{ CCI_REG8(0x54), 0x00 },
	{ CCI_REG8(0x55), 0x00 },
	{ CCI_REG8(0x56), 0x0a },
	{ CCI_REG8(0x57), 0x01 },
	{ CCI_REG8(0x58), 0x2c },
	{ CCI_REG8(0x59), 0x00 },
	{ CCI_REG8(0x5a), 0xd6 },
	{ CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5c), 0xc8 },
	{ CCI_REG8(0x5d), 0x01 },
	{ CCI_REG8(0x5e), 0x9e },
	{ CCI_REG8(0x5f), 0x00 },
	{ CCI_REG8(0x60), 0x3c },
	{ CCI_REG8(0x61), 0x09 },
	{ CCI_REG8(0x62), 0x4a },
	{ CCI_REG8(0x63), 0x18 },
	{ CCI_REG8(0x64), 0x02 },
	{ CCI_REG8(0x65), 0x01 },
	{ CCI_REG8(0x66), 0x27 },
	{ CCI_REG8(0x69), 0x07 },
	{ CCI_REG8(0x6a), 0x02 },
	{ CCI_REG8(0x6b), 0x9e },
	{ CCI_REG8(0x6c), 0x10 },
	{ CCI_REG8(0x6d), 0xc8 },
	{ CCI_REG8(0x6e), 0x04 },
	{ CCI_REG8(0x6f), 0x06 },
	{ CCI_REG8(0x70), 0x00 },
	{ CCI_REG8(0x71), 0xc8 },
	{ CCI_REG8(0x72), 0x09 },
	{ CCI_REG8(0x73), 0x56 },
	{ CCI_REG8(0x74), 0x00 },
	{ CCI_REG8(0x75), 0x00 },
	{ CCI_REG8(0x76), 0x00 },
	{ CCI_REG8(0x77), 0x00 },
	{ CCI_REG8(0x78), 0x00 },
	{ CCI_REG8(0x79), 0x0f },
	{ CCI_REG8(0x7a), 0x00 },
	{ CCI_REG8(0x7b), 0x00 },
	{ CCI_REG8(0x7c), 0x38 },
	{ CCI_REG8(0x7d), 0x00 },
	{ CCI_REG8(0x7e), 0x04 },
	{ CCI_REG8(0x7f), 0x00 },
	{ CCI_REG8(0x80), 0x00 },
	{ CCI_REG8(0x83), 0x00 },
	{ CCI_REG8(0x87), 0x00 },
	{ CCI_REG8(0x88), 0x0b },
	{ CCI_REG8(0x89), 0x00 },
	{ CCI_REG8(0x8a), 0x04 },
	{ CCI_REG8(0x8b), 0x44 },
	{ CCI_REG8(0x8c), 0x00 },
	{ CCI_REG8(0x8d), 0x00 },
	{ CCI_REG8(0x8e), 0x8a },
	{ CCI_REG8(0x8f), 0x00 },
	{ CCI_REG8(0x90), 0x21 },
	{ CCI_REG8(0x91), 0xbd },
	{ CCI_REG8(0x92), 0x80 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0xff },
	{ CCI_REG8(0x95), 0x00 },
	{ CCI_REG8(0x96), 0x00 },
	{ CCI_REG8(0x97), 0x01 },
	{ CCI_REG8(0x98), 0x02 },
	{ CCI_REG8(0x99), 0x02 },
	{ CCI_REG8(0x9a), 0x50 },
	{ CCI_REG8(0x9b), 0x03 },
	{ CCI_REG8(0x9c), 0x54 },
	{ CCI_REG8(0x9d), 0x07 },
	{ CCI_REG8(0x9e), 0x30 },
	{ CCI_REG8(0x9f), 0x00 },
	{ CCI_REG8(0xa0), 0x00 },
	{ CCI_REG8(0xa1), 0x00 },
	{ CCI_REG8(0xa2), 0x00 },
	{ CCI_REG8(0xa3), 0x00 },
	{ CCI_REG8(0xa4), 0x0d },
	{ CCI_REG8(0xa5), 0x04 },
	{ CCI_REG8(0xa6), 0x38 },
	{ CCI_REG8(0xa7), 0x00 },
	{ CCI_REG8(0xa8), 0x06 },
	{ CCI_REG8(0xa9), 0x07 },
	{ CCI_REG8(0xaa), 0x80 },
	{ CCI_REG8(0xab), 0x01 },
	{ CCI_REG8(0xad), 0x00 },
	{ CCI_REG8(0xae), 0x00 },
	{ CCI_REG8(0xaf), 0x00 },
	{ CCI_REG8(0xb0), 0x50 },
	{ CCI_REG8(0xb1), 0x00 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb3), 0x00 },
	{ CCI_REG8(0xb4), 0x50 },
	{ CCI_REG8(0xb5), 0x07 },
	{ CCI_REG8(0xb6), 0x80 },
	{ CCI_REG8(0xb7), 0x82 },
	{ CCI_REG8(0xb8), 0x0a },
	{ CCI_REG8(0xb9), 0x9e },
	{ CCI_REG8(0xba), 0x48 },
	{ CCI_REG8(0xbb), 0xcc },
	{ CCI_REG8(0xbc), 0x48 },
	{ CCI_REG8(0xbd), 0xc2 },
	{ CCI_REG8(0xbe), 0x48 },
	{ CCI_REG8(0xbf), 0xc2 },
	{ CCI_REG8(0xc0), 0x54 },
	{ CCI_REG8(0xc1), 0xcc },
	{ CCI_REG8(0xc2), 0x54 },
	{ CCI_REG8(0xc3), 0x27 },
	{ CCI_REG8(0xc4), 0x12 },
	{ CCI_REG8(0xc5), 0x02 },
	{ CCI_REG8(0xc6), 0x00 },
	{ CCI_REG8(0xc7), 0x00 },
	{ CCI_REG8(0xc8), 0x50 },
	{ CCI_REG8(0xc9), 0xe5 },
	{ CCI_REG8(0xca), 0x00 },
	{ CCI_REG8(0xcb), 0x00 },
	{ CCI_REG8(0xcc), 0x3c },
	{ CCI_REG8(0xce), 0xf0 },
	{ CCI_REG8(0xcf), 0x80 },
	{ CCI_REG8(0xd0), 0xc2 },
	{ CCI_REG8(0xd1), 0x04 },
	{ CCI_REG8(0xd2), 0x54 },
	{ CCI_REG8(0xd3), 0x17 },
	{ CCI_REG8(0xd4), 0x00 },
	{ CCI_REG8(0xd5), 0x01 },
	{ CCI_REG8(0xd6), 0x00 },
	{ CCI_REG8(0xd7), 0x06 },
	{ CCI_REG8(0xd8), 0x5e },
	{ CCI_REG8(0xd9), 0x66 },
	{ CCI_REG8(0xda), 0x70 },
	{ CCI_REG8(0xdb), 0x70 },
	{ CCI_REG8(0xdc), 0x10 },
	{ CCI_REG8(0xdd), 0x72 },
	{ CCI_REG8(0xde), 0x43 },
	{ CCI_REG8(0xdf), 0x40 },
	{ CCI_REG8(0xe0), 0x42 },
	{ CCI_REG8(0xe1), 0x11 },
	{ CCI_REG8(0xe2), 0x6d },
	{ CCI_REG8(0xe3), 0x21 },
	{ CCI_REG8(0xe4), 0x60 },
	{ CCI_REG8(0xe6), 0x00 },
	{ CCI_REG8(0xe7), 0x00 },
	{ CCI_REG8(0xea), 0x7a },
	{ CCI_REG8(0xf0), 0x03 },
	{ CCI_REG8(0xf1), 0x16 },
	{ CCI_REG8(0xf2), 0x24 },
	{ CCI_REG8(0xf4), 0x06 },
	{ CCI_REG8(0xf5), 0x11 },
	{ CCI_REG8(0xf6), 0xc8 },
	{ CCI_REG8(0xf7), 0x02 },
	{ CCI_REG8(0xf8), 0x00 },
	{ CCI_REG8(0xf9), 0x15 },
	{ CCI_REG8(0xfa), 0x3d },
	{ CCI_REG8(0xfb), 0x02 },
	{ CCI_REG8(0xfc), 0x28 },
	{ CCI_REG8(0xfd), 0x32 },
	{ CCI_REG8(0x09), 0x01 },
	{ CCI_REG8(0xef), 0x02 },
	{ CCI_REG8(0x10), 0x00 },
	{ CCI_REG8(0x20), 0x01 },
	{ CCI_REG8(0x21), 0x18 },
	{ CCI_REG8(0x22), 0x0c },
	{ CCI_REG8(0x23), 0x08 },
	{ CCI_REG8(0x24), 0x05 },
	{ CCI_REG8(0x25), 0x03 },
	{ CCI_REG8(0x26), 0x02 },
	{ CCI_REG8(0x27), 0x00 },
	{ CCI_REG8(0x28), 0x07 },
	{ CCI_REG8(0x29), 0x08 },
	{ CCI_REG8(0x2e), 0x00 },
	{ CCI_REG8(0x30), 0xbf },
	{ CCI_REG8(0x31), 0x06 },
	{ CCI_REG8(0x32), 0x07 },
	{ CCI_REG8(0x33), 0x85 },
	{ CCI_REG8(0x34), 0x00 },
	{ CCI_REG8(0x35), 0x00 },
	{ CCI_REG8(0x36), 0x01 },
	{ CCI_REG8(0x37), 0x00 },
	{ CCI_REG8(0x38), 0x00 },
	{ CCI_REG8(0x39), 0x00 },
	{ CCI_REG8(0x3a), 0xce },
	{ CCI_REG8(0x3b), 0x17 },
	{ CCI_REG8(0x3c), 0x64 },
	{ CCI_REG8(0x3d), 0x04 },
	{ CCI_REG8(0x3e), 0x00 },
	{ CCI_REG8(0x3f), 0x0a },
	{ CCI_REG8(0x40), 0x0a },
	{ CCI_REG8(0x41), 0x09 },
	{ CCI_REG8(0x42), 0x0a },
	{ CCI_REG8(0x43), 0x09 },
	{ CCI_REG8(0x45), 0x00 },
	{ CCI_REG8(0x46), 0x00 },
	{ CCI_REG8(0x47), 0x00 },
	{ CCI_REG8(0x48), 0x00 },
	{ CCI_REG8(0x49), 0x00 },
	{ CCI_REG8(0x4a), 0x00 },
	{ CCI_REG8(0x4b), 0x00 },
	{ CCI_REG8(0x4c), 0x00 },
	{ CCI_REG8(0x4d), 0x00 },
	{ CCI_REG8(0x88), 0x01 },
	{ CCI_REG8(0xa0), 0x00 },
	{ CCI_REG8(0xa1), 0x00 },
	{ CCI_REG8(0xa2), 0x00 },
	{ CCI_REG8(0xa3), 0x00 },
	{ CCI_REG8(0xa4), 0x00 },
	{ CCI_REG8(0xa5), 0x00 },
	{ CCI_REG8(0xa6), 0x00 },
	{ CCI_REG8(0xa7), 0x00 },
	{ CCI_REG8(0xa9), 0x00 },
	{ CCI_REG8(0xaa), 0x00 },
	{ CCI_REG8(0xab), 0x00 },
	{ CCI_REG8(0xb2), 0x01 },
	{ CCI_REG8(0xb3), 0x00 },
	{ CCI_REG8(0xb4), 0x03 },
	{ CCI_REG8(0xb5), 0x01 },
	{ CCI_REG8(0xb6), 0x04 },
	{ CCI_REG8(0xb7), 0x01 },
	{ CCI_REG8(0xb8), 0x04 },
	{ CCI_REG8(0xb9), 0x00 },
	{ CCI_REG8(0xba), 0x00 },
	{ CCI_REG8(0xbb), 0x00 },
	{ CCI_REG8(0xbc), 0x00 },
	{ CCI_REG8(0xbd), 0x00 },
	{ CCI_REG8(0xbe), 0x00 },
	{ CCI_REG8(0xcb), 0xbd },
	{ CCI_REG8(0xcc), 0x00 },
	{ CCI_REG8(0xcd), 0x00 },
	{ CCI_REG8(0xce), 0x00 },
	{ CCI_REG8(0xcf), 0x00 },
	{ CCI_REG8(0xd0), 0x00 },
	{ CCI_REG8(0xd1), 0x00 },
	{ CCI_REG8(0xd2), 0x00 },
	{ CCI_REG8(0xd3), 0x00 },
	{ CCI_REG8(0xd4), 0x01 },
	{ CCI_REG8(0xd5), 0x00 },
	{ CCI_REG8(0xd6), 0x00 },
	{ CCI_REG8(0xd7), 0x00 },
	{ CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xd9), 0x00 },
	{ CCI_REG8(0xda), 0x00 },
	{ CCI_REG8(0xdb), 0x00 },
	{ CCI_REG8(0xdc), 0x00 },
	{ CCI_REG8(0xdd), 0xf0 },
	{ CCI_REG8(0xde), 0x04 },
	{ CCI_REG8(0xdf), 0x97 },
	{ CCI_REG8(0xe0), 0x50 },
	{ CCI_REG8(0xe1), 0x50 },
	{ CCI_REG8(0xe2), 0x14 },
	{ CCI_REG8(0xe3), 0x1b },
	{ CCI_REG8(0xe4), 0x3f },
	{ CCI_REG8(0xe5), 0xff },
	{ CCI_REG8(0xe6), 0x00 },
	{ CCI_REG8(0xf0), 0x00 },
	{ CCI_REG8(0xf1), 0x00 },
	{ CCI_REG8(0xf2), 0x00 },
	{ CCI_REG8(0xf3), 0x00 },
	{ CCI_REG8(0xf6), 0x00 },
	{ CCI_REG8(0xf7), 0x00 },
	{ CCI_REG8(0xfd), 0x18 },
	{ CCI_REG8(0xfe), 0x9e },
	{ CCI_REG8(0xed), 0x01 },
	{ CCI_REG8(0xef), 0x05 },
	{ CCI_REG8(0x03), 0x10 },
	{ CCI_REG8(0x04), 0xe0 },
	{ CCI_REG8(0x05), 0x01 },
	{ CCI_REG8(0x06), 0x00 },
	{ CCI_REG8(0x07), 0x80 },
	{ CCI_REG8(0x08), 0x02 },
	{ CCI_REG8(0x09), 0x09 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x06 },
	{ CCI_REG8(0x0c), 0x0c },
	{ CCI_REG8(0x0d), 0xa1 },
	{ CCI_REG8(0x0e), 0x00 },
	{ CCI_REG8(0x0f), 0x00 },
	{ CCI_REG8(0x10), 0x01 },
	{ CCI_REG8(0x11), 0x00 },
	{ CCI_REG8(0x12), 0x00 },
	{ CCI_REG8(0x13), 0x00 },
	{ CCI_REG8(0x14), 0xb8 },
	{ CCI_REG8(0x15), 0x07 },
	{ CCI_REG8(0x16), 0x06 },
	{ CCI_REG8(0x17), 0x06 },
	{ CCI_REG8(0x18), 0x03 },
	{ CCI_REG8(0x19), 0x04 },
	{ CCI_REG8(0x1a), 0x06 },
	{ CCI_REG8(0x1b), 0x06 },
	{ CCI_REG8(0x1c), 0x07 },
	{ CCI_REG8(0x1d), 0x08 },
	{ CCI_REG8(0x1e), 0x1a },
	{ CCI_REG8(0x1f), 0x00 },
	{ CCI_REG8(0x20), 0x00 },
	{ CCI_REG8(0x21), 0x1e },
	{ CCI_REG8(0x22), 0x1e },
	{ CCI_REG8(0x23), 0x01 },
	{ CCI_REG8(0x24), 0x04 },
	{ CCI_REG8(0x25), 0x00 },
	{ CCI_REG8(0x27), 0x00 },
	{ CCI_REG8(0x28), 0x00 },
	{ CCI_REG8(0x2a), 0x08 },
	{ CCI_REG8(0x2b), 0x02 },
	{ CCI_REG8(0x2c), 0xa4 },
	{ CCI_REG8(0x2d), 0x06 },
	{ CCI_REG8(0x2e), 0x00 },
	{ CCI_REG8(0x2f), 0x05 },
	{ CCI_REG8(0x30), 0xe0 },
	{ CCI_REG8(0x31), 0x01 },
	{ CCI_REG8(0x32), 0x00 },
	{ CCI_REG8(0x33), 0x00 },
	{ CCI_REG8(0x34), 0x00 },
	{ CCI_REG8(0x35), 0x00 },
	{ CCI_REG8(0x36), 0x00 },
	{ CCI_REG8(0x37), 0x00 },
	{ CCI_REG8(0x38), 0x0e },
	{ CCI_REG8(0x39), 0x01 },
	{ CCI_REG8(0x3a), 0x02 },
	{ CCI_REG8(0x3b), 0x01 },
	{ CCI_REG8(0x3c), 0x00 },
	{ CCI_REG8(0x3d), 0x00 },
	{ CCI_REG8(0x3e), 0x00 },
	{ CCI_REG8(0x3f), 0x01 },
	{ CCI_REG8(0x40), 0x19 },
	{ CCI_REG8(0x41), 0x2b },
	{ CCI_REG8(0x42), 0x00 },
	{ CCI_REG8(0x43), 0x04 },
	{ CCI_REG8(0x46), 0x00 },
	{ CCI_REG8(0x47), 0x04 },
	{ CCI_REG8(0x48), 0x00 },
	{ CCI_REG8(0x49), 0x01 },
	{ CCI_REG8(0x4d), 0x02 },
	{ CCI_REG8(0x4f), 0x00 },
	{ CCI_REG8(0x54), 0x05 },
	{ CCI_REG8(0x55), 0x01 },
	{ CCI_REG8(0x56), 0x05 },
	{ CCI_REG8(0x57), 0x01 },
	{ CCI_REG8(0x58), 0x02 },
	{ CCI_REG8(0x59), 0x01 },
	{ CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5c), 0x03 },
	{ CCI_REG8(0x5d), 0x00 },
	{ CCI_REG8(0x5e), 0x07 },
	{ CCI_REG8(0x5f), 0x08 },
	{ CCI_REG8(0x60), 0x00 },
	{ CCI_REG8(0x61), 0x00 },
	{ CCI_REG8(0x62), 0x00 },
	{ CCI_REG8(0x63), 0x28 },
	{ CCI_REG8(0x64), 0x30 },
	{ CCI_REG8(0x65), 0x9e },
	{ CCI_REG8(0x66), 0xb9 },
	{ CCI_REG8(0x67), 0x52 },
	{ CCI_REG8(0x68), 0x70 },
	{ CCI_REG8(0x69), 0x4e },
	{ CCI_REG8(0x70), 0x00 },
	{ CCI_REG8(0x71), 0x00 },
	{ CCI_REG8(0x72), 0x00 },
	{ CCI_REG8(0x90), 0x04 },
	{ CCI_REG8(0x91), 0x01 },
	{ CCI_REG8(0x92), 0x00 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x94), 0x03 },
	{ CCI_REG8(0x96), 0x00 },
	{ CCI_REG8(0x97), 0x01 },
	{ CCI_REG8(0x98), 0x01 },
	{ CCI_REG8(0x9a), 0x00 },
	{ CCI_REG8(0x9b), 0x00 },
	{ CCI_REG8(0x9c), 0x80 },
	{ CCI_REG8(0xa0), 0x00 },
	{ CCI_REG8(0xa1), 0x01 },
	{ CCI_REG8(0xa2), 0x00 },
	{ CCI_REG8(0xa3), 0x01 },
	{ CCI_REG8(0xa4), 0x00 },
	{ CCI_REG8(0xa5), 0x01 },
	{ CCI_REG8(0xa6), 0x00 },
	{ CCI_REG8(0xa7), 0x00 },
	{ CCI_REG8(0xaa), 0x00 },
	{ CCI_REG8(0xab), 0x0f },
	{ CCI_REG8(0xac), 0x08 },
	{ CCI_REG8(0xad), 0x09 },
	{ CCI_REG8(0xae), 0x0a },
	{ CCI_REG8(0xaf), 0x0b },
	{ CCI_REG8(0xb0), 0x00 },
	{ CCI_REG8(0xb1), 0x04 },
	{ CCI_REG8(0xb2), 0x01 },
	{ CCI_REG8(0xb3), 0x00 },
	{ CCI_REG8(0xb4), 0x00 },
	{ CCI_REG8(0xb5), 0x0a },
	{ CCI_REG8(0xb6), 0x0a },
	{ CCI_REG8(0xb7), 0x0a },
	{ CCI_REG8(0xb8), 0x0a },
	{ CCI_REG8(0xb9), 0x00 },
	{ CCI_REG8(0xba), 0x00 },
	{ CCI_REG8(0xbb), 0x00 },
	{ CCI_REG8(0xbc), 0x00 },
	{ CCI_REG8(0xbd), 0x00 },
	{ CCI_REG8(0xbe), 0x00 },
	{ CCI_REG8(0xbf), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc1), 0x00 },
	{ CCI_REG8(0xc2), 0x00 },
	{ CCI_REG8(0xc3), 0x00 },
	{ CCI_REG8(0xc4), 0x00 },
	{ CCI_REG8(0xc5), 0x00 },
	{ CCI_REG8(0xc6), 0x00 },
	{ CCI_REG8(0xc7), 0x00 },
	{ CCI_REG8(0xc8), 0x00 },
	{ CCI_REG8(0xd3), 0x80 },
	{ CCI_REG8(0xd4), 0x00 },
	{ CCI_REG8(0xd5), 0x00 },
	{ CCI_REG8(0xd6), 0x03 },
	{ CCI_REG8(0xd7), 0x77 },
	{ CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xf0), 0x00 },
	{ CCI_REG8(0xed), 0x01 },
	{ CCI_REG8(0xef), 0x06 },
	{ CCI_REG8(0x00), 0x00 },
	{ CCI_REG8(0x01), 0x00 },
	{ CCI_REG8(0x02), 0x03 },
	{ CCI_REG8(0x03), 0x01 },
	{ CCI_REG8(0x04), 0x00 },
	{ CCI_REG8(0x05), 0x30 },
	{ CCI_REG8(0x06), 0x00 },
	{ CCI_REG8(0x07), 0x00 },
	{ CCI_REG8(0x08), 0x00 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x00 },
	{ CCI_REG8(0x0b), 0x00 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x0d), 0x00 },
	{ CCI_REG8(0x0e), 0x00 },
	{ CCI_REG8(0x0f), 0x00 },
	{ CCI_REG8(0x10), 0x00 },
	{ CCI_REG8(0x17), 0x00 },
	{ CCI_REG8(0x18), 0x00 },
	{ CCI_REG8(0x1f), 0x04 },
	{ CCI_REG8(0x20), 0x00 },
	{ CCI_REG8(0x21), 0x00 },
	{ CCI_REG8(0x22), 0x00 },
	{ CCI_REG8(0x28), 0x1b },
	{ CCI_REG8(0x29), 0x00 },
	{ CCI_REG8(0x2a), 0x00 },
	{ CCI_REG8(0x2b), 0x00 },
	{ CCI_REG8(0x2c), 0x08 },
	{ CCI_REG8(0x30), 0xb6 },
	{ CCI_REG8(0x31), 0x04 },
	{ CCI_REG8(0x32), 0x16 },
	{ CCI_REG8(0x33), 0x43 },
	{ CCI_REG8(0x34), 0x80 },
	{ CCI_REG8(0x35), 0x80 },
	{ CCI_REG8(0x36), 0x80 },
	{ CCI_REG8(0x37), 0x80 },
	{ CCI_REG8(0x38), 0xf4 },
	{ CCI_REG8(0x39), 0xf4 },
	{ CCI_REG8(0x3a), 0x88 },
	{ CCI_REG8(0x3b), 0x52 },
	{ CCI_REG8(0x3c), 0x52 },
	{ CCI_REG8(0x3d), 0x52 },
	{ CCI_REG8(0x3e), 0x0a },
	{ CCI_REG8(0x3f), 0x0a },
	{ CCI_REG8(0x40), 0x00 },
	{ CCI_REG8(0x41), 0x00 },
	{ CCI_REG8(0x42), 0x00 },
	{ CCI_REG8(0x43), 0x00 },
	{ CCI_REG8(0x44), 0x00 },
	{ CCI_REG8(0x45), 0x80 },
	{ CCI_REG8(0x46), 0x00 },
	{ CCI_REG8(0x49), 0x0c },
	{ CCI_REG8(0x5a), 0x00 },
	{ CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5e), 0x90 },
	{ CCI_REG8(0x60), 0x90 },
	{ CCI_REG8(0x64), 0x40 },
	{ CCI_REG8(0x65), 0x01 },
	{ CCI_REG8(0x66), 0x60 },
	{ CCI_REG8(0x67), 0x11 },
	{ CCI_REG8(0x68), 0x60 },
	{ CCI_REG8(0x69), 0x51 },
	{ CCI_REG8(0x6a), 0x70 },
	{ CCI_REG8(0x6b), 0x91 },
	{ CCI_REG8(0x6c), 0x81 },
	{ CCI_REG8(0x6d), 0x11 },
	{ CCI_REG8(0x6e), 0x82 },
	{ CCI_REG8(0x6f), 0x11 },
	{ CCI_REG8(0x70), 0x83 },
	{ CCI_REG8(0x71), 0x11 },
	{ CCI_REG8(0x72), 0x94 },
	{ CCI_REG8(0x73), 0x11 },
	{ CCI_REG8(0x74), 0x86 },
	{ CCI_REG8(0x75), 0x10 },
	{ CCI_REG8(0x76), 0x87 },
	{ CCI_REG8(0x77), 0x10 },
	{ CCI_REG8(0x78), 0x88 },
	{ CCI_REG8(0x79), 0x10 },
	{ CCI_REG8(0x7a), 0x79 },
	{ CCI_REG8(0x7b), 0x10 },
	{ CCI_REG8(0x7c), 0x69 },
	{ CCI_REG8(0x7d), 0x90 },
	{ CCI_REG8(0x7e), 0x69 },
	{ CCI_REG8(0x7f), 0xd0 },
	{ CCI_REG8(0x80), 0x4a },
	{ CCI_REG8(0x81), 0x0c },
	{ CCI_REG8(0x82), 0x0a },
	{ CCI_REG8(0x83), 0x20 },
	{ CCI_REG8(0x84), 0x60 },
	{ CCI_REG8(0x85), 0x01 },
	{ CCI_REG8(0x86), 0x70 },
	{ CCI_REG8(0x87), 0x41 },
	{ CCI_REG8(0x88), 0x80 },
	{ CCI_REG8(0x89), 0xc1 },
	{ CCI_REG8(0x8a), 0x81 },
	{ CCI_REG8(0x8b), 0xc1 },
	{ CCI_REG8(0x8c), 0x92 },
	{ CCI_REG8(0x8d), 0xc1 },
	{ CCI_REG8(0x8e), 0x84 },
	{ CCI_REG8(0x8f), 0xd8 },
	{ CCI_REG8(0x90), 0x85 },
	{ CCI_REG8(0x91), 0xd8 },
	{ CCI_REG8(0x92), 0x76 },
	{ CCI_REG8(0x93), 0xd8 },
	{ CCI_REG8(0x94), 0x67 },
	{ CCI_REG8(0x95), 0x58 },
	{ CCI_REG8(0x96), 0x07 },
	{ CCI_REG8(0x97), 0x98 },
	{ CCI_REG8(0xac), 0x00 },
	{ CCI_REG8(0xad), 0x03 },
	{ CCI_REG8(0xae), 0x00 },
	{ CCI_REG8(0xaf), 0xe8 },
	{ CCI_REG8(0xb0), 0x00 },
	{ CCI_REG8(0xb1), 0x80 },
	{ CCI_REG8(0xb2), 0x80 },
	{ CCI_REG8(0xb3), 0x80 },
	{ CCI_REG8(0xb4), 0x80 },
	{ CCI_REG8(0xbd), 0x00 },
	{ CCI_REG8(0xbe), 0x03 },
	{ CCI_REG8(0xbf), 0x00 },
	{ CCI_REG8(0xc0), 0xe8 },
	{ CCI_REG8(0xc1), 0x00 },
	{ CCI_REG8(0xc2), 0x80 },
	{ CCI_REG8(0xc3), 0x80 },
	{ CCI_REG8(0xc4), 0x80 },
	{ CCI_REG8(0xc5), 0x80 },
	{ CCI_REG8(0xe0), 0x01 },
	{ CCI_REG8(0xe2), 0x03 },
	{ CCI_REG8(0xf0), 0x00 },
	{ CCI_REG8(0xf3), 0x00 },
	{ CCI_REG8(0xf4), 0x00 },
	{ CCI_REG8(0xf5), 0x00 },
	{ CCI_REG8(0xf6), 0x00 },
	{ CCI_REG8(0xf7), 0x00 },
	{ CCI_REG8(0xfa), 0x00 },
	{ CCI_REG8(0xfb), 0x00 },
	{ CCI_REG8(0xfc), 0x00 },
	{ CCI_REG8(0xed), 0x01 },
};

static const struct cci_reg_sequence ps5250_stream_on_0[] = {
	{ CCI_REG8(0xef), 0x01 },
	{ CCI_REG8(0x05), 0x01 },
	{ CCI_REG8(0x02), 0xfb },
	{ CCI_REG8(0x09), 0x01 },
	{ CCI_REG8(0xef), 0x01 },
};

static const struct cci_reg_sequence ps5250_stream_on_1[] = {
	{ CCI_REG8(0xef), 0x00 },
	{ CCI_REG8(0x11), 0x00 },
};

static const struct cci_reg_sequence ps5250_stream_off_0[] = {
	{ CCI_REG8(0xef), 0x00 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0xef), 0x01 },
	{ CCI_REG8(0x05), 0x05 },
	{ CCI_REG8(0x09), 0x01 },
};

static const char * const ps5250_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct ps5250 {
	struct device *dev;
	u32 vts;

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ps5250_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct ps5250 *to_ps5250(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ps5250, sd);
}

/* The register (index) of the largest gain step not above a Q10 request */
static unsigned int ps5250_gain_reg(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(ps5250_gains) - 1;

	gain = clamp(gain, PS5250_GAIN_UNITY, PS5250_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (ps5250_gains[mid] <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return lo;
}

/* The page 1 registers take effect when the latch is written */
static int ps5250_latch(struct ps5250 *ps5250)
{
	return cci_write(ps5250->regmap, PS5250_REG_LATCH, 1, NULL);
}

static int ps5250_set_gain(struct ps5250 *ps5250, u32 gain)
{
	int ret = 0;

	cci_write(ps5250->regmap, PS5250_REG_PAGE, 1, &ret);
	cci_write(ps5250->regmap, PS5250_REG_AGAIN, ps5250_gain_reg(gain) & 0x7f, &ret);
	if (ret)
		return ret;

	return ps5250_latch(ps5250);
}

static int ps5250_set_exposure(struct ps5250 *ps5250, u32 exposure)
{
	int ret = 0;

	cci_write(ps5250->regmap, PS5250_REG_PAGE, 1, &ret);
	cci_write(ps5250->regmap, PS5250_REG_OFFNY, ps5250->vts - exposure, &ret);
	if (ret)
		return ret;

	return ps5250_latch(ps5250);
}

static int ps5250_set_vts(struct ps5250 *ps5250, u32 vts)
{
	int ret = 0;

	ps5250->vts = vts;
	cci_write(ps5250->regmap, PS5250_REG_PAGE, 1, &ret);
	cci_write(ps5250->regmap, PS5250_REG_LPF, vts - 1, &ret);
	if (ret)
		return ret;
	ret = ps5250_latch(ps5250);
	if (ret)
		return ret;

	/* The exposure counts from the end of the frame: keep its length */
	return ps5250_set_exposure(ps5250, ps5250->exposure->val);
}

static int ps5250_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = ps5250_gains[ps5250_gain_reg(ctrl->val)];

	return 0;
}

static int ps5250_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ps5250 *ps5250 = container_of(ctrl->handler, struct ps5250, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = PS5250_HEIGHT + ctrl->val - PS5250_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(ps5250->exposure,
					       ps5250->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, ps5250->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(ps5250->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = ps5250_set_exposure(ps5250, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = ps5250_set_gain(ps5250, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = ps5250_set_vts(ps5250, PS5250_HEIGHT + ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(ps5250->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ps5250_ctrl_ops = {
	.try_ctrl = ps5250_try_ctrl,
	.s_ctrl = ps5250_set_ctrl,
};

static int ps5250_init_controls(struct ps5250 *ps5250)
{
	struct v4l2_ctrl_handler *hdl = &ps5250->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, PS5250_PIXEL_RATE,
			  PS5250_PIXEL_RATE, 1, PS5250_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &ps5250_ctrl_ops, V4L2_CID_HBLANK,
				 PS5250_HTS - PS5250_WIDTH,
				 PS5250_HTS - PS5250_WIDTH, 1,
				 PS5250_HTS - PS5250_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ps5250->vblank = v4l2_ctrl_new_std(hdl, &ps5250_ctrl_ops, V4L2_CID_VBLANK,
					   PS5250_VTS_MIN - PS5250_HEIGHT,
					  PS5250_VTS_MAX - PS5250_HEIGHT, 1,
					  PS5250_VTS_DEF - PS5250_HEIGHT);

	ps5250->exposure = v4l2_ctrl_new_std(hdl, &ps5250_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					    PS5250_EXPOSURE_MIN,
					    PS5250_VTS_DEF - PS5250_EXPOSURE_MARGIN,
					    1,
					    PS5250_VTS_DEF - PS5250_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &ps5250_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  PS5250_GAIN_UNITY, PS5250_GAIN_MAX, 1, PS5250_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(ps5250->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &ps5250_ctrl_ops, &props);
	if (ret)
		goto err_free;

	ps5250->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int ps5250_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ps5250 *ps5250 = to_ps5250(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ps5250->supplies),
				    ps5250->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ps5250->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(ps5250->supplies),
				       ps5250->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(ps5250->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(ps5250->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(ps5250->reset_gpio, 1);
	fsleep(40000);
	gpiod_set_value_cansleep(ps5250->reset_gpio, 0);
	fsleep(100000);

	return 0;
}

static int ps5250_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ps5250 *ps5250 = to_ps5250(sd);

	gpiod_set_value_cansleep(ps5250->reset_gpio, 1);
	gpiod_set_value_cansleep(ps5250->pwdn_gpio, 1);
	clk_disable_unprepare(ps5250->xclk);
	regulator_bulk_disable(ARRAY_SIZE(ps5250->supplies), ps5250->supplies);

	return 0;
}

static int ps5250_identify(struct ps5250 *ps5250)
{
	u64 id;
	int ret = 0;

	cci_write(ps5250->regmap, PS5250_REG_PAGE, 0, &ret);
	cci_read(ps5250->regmap, PS5250_REG_CHIP_ID, &id, &ret);
	if (ret)
		return dev_err_probe(ps5250->dev, ret, "failed to read chip id\n");

	if (id != PS5250_CHIP_ID)
		return dev_err_probe(ps5250->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int ps5250_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct ps5250 *ps5250 = to_ps5250(sd);
	int ret;

	ret = pm_runtime_resume_and_get(ps5250->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(ps5250->regmap, ps5250_regs_0,
				  ARRAY_SIZE(ps5250_regs_0), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&ps5250->ctrls);
	if (ret)
		goto err_put;

	ret = cci_multi_reg_write(ps5250->regmap, ps5250_stream_on_0,
				  ARRAY_SIZE(ps5250_stream_on_0), NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(ps5250->regmap, ps5250_stream_on_1,
				  ARRAY_SIZE(ps5250_stream_on_1), NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(ps5250->dev);

	return ret;
}

static int ps5250_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct ps5250 *ps5250 = to_ps5250(sd);
	int ret;

	ret = 0;
	if (!ret)
		ret = cci_multi_reg_write(ps5250->regmap, ps5250_stream_off_0,
					  ARRAY_SIZE(ps5250_stream_off_0), NULL);
	pm_runtime_put_autosuspend(ps5250->dev);

	return ret;
}

static void ps5250_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = PS5250_WIDTH;
	fmt->height = PS5250_HEIGHT;
	fmt->code = PS5250_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ps5250_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	ps5250_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = PS5250_WIDTH;
	crop->height = PS5250_HEIGHT;

	return 0;
}

static int ps5250_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	ps5250_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int ps5250_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = PS5250_MBUS_CODE;

	return 0;
}

static int ps5250_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != PS5250_MBUS_CODE)
		return -EINVAL;

	fse->min_width = PS5250_WIDTH;
	fse->max_width = PS5250_WIDTH;
	fse->min_height = PS5250_HEIGHT;
	fse->max_height = PS5250_HEIGHT;

	return 0;
}

static int ps5250_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = PS5250_WIDTH;
		sel->r.height = PS5250_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops ps5250_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ps5250_pad_ops = {
	.enum_mbus_code = ps5250_enum_mbus_code,
	.enum_frame_size = ps5250_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ps5250_set_fmt,
	.get_selection = ps5250_get_selection,
	.enable_streams = ps5250_enable_streams,
	.disable_streams = ps5250_disable_streams,
};

static const struct v4l2_subdev_ops ps5250_subdev_ops = {
	.video = &ps5250_video_ops,
	.pad = &ps5250_pad_ops,
};

static const struct v4l2_subdev_internal_ops ps5250_internal_ops = {
	.init_state = ps5250_init_state,
};

static int ps5250_check_endpoint(struct ps5250 *ps5250)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(ps5250->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(ps5250->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(ps5250->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(ps5250->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int ps5250_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ps5250 *ps5250;
	unsigned int i;
	int ret;

	ps5250 = devm_kzalloc(dev, sizeof(*ps5250), GFP_KERNEL);
	if (!ps5250)
		return -ENOMEM;

	ps5250->dev = dev;
	ps5250->vts = PS5250_VTS_DEF;

	ret = ps5250_check_endpoint(ps5250);
	if (ret)
		return ret;

	ps5250->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(ps5250->regmap))
		return dev_err_probe(dev, PTR_ERR(ps5250->regmap),
				     "failed to init CCI\n");

	ps5250->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       PS5250_XCLK_FREQ);
	if (IS_ERR(ps5250->xclk))
		return dev_err_probe(dev, PTR_ERR(ps5250->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(ps5250_supply_names); i++)
		ps5250->supplies[i].supply = ps5250_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ps5250->supplies),
				      ps5250->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ps5250->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ps5250->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ps5250->reset_gpio),
				     "failed to get reset gpio\n");

	ps5250->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(ps5250->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(ps5250->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&ps5250->sd, client, &ps5250_subdev_ops);
	ps5250->sd.internal_ops = &ps5250_internal_ops;
	ps5250->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ps5250->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ps5250->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ps5250->sd.entity, 1, &ps5250->pad);
	if (ret)
		return ret;

	ret = ps5250_init_controls(ps5250);
	if (ret)
		goto err_entity;

	ps5250->sd.state_lock = ps5250->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&ps5250->sd);
	if (ret)
		goto err_ctrls;

	ret = ps5250_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = ps5250_identify(ps5250);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&ps5250->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	ps5250_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&ps5250->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&ps5250->ctrls);
err_entity:
	media_entity_cleanup(&ps5250->sd.entity);

	return ret;
}

static void ps5250_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ps5250 *ps5250 = to_ps5250(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ps5250->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ps5250_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ps5250_pm_ops, ps5250_power_off,
				 ps5250_power_on, NULL);

static const struct of_device_id ps5250_of_match[] = {
	{ .compatible = "pixart,ps5250" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ps5250_of_match);

static struct i2c_driver ps5250_driver = {
	.driver = {
		.name = "ps5250",
		.of_match_table = ps5250_of_match,
		.pm = pm_ptr(&ps5250_pm_ops),
	},
	.probe = ps5250_probe,
	.remove = ps5250_remove,
};
module_i2c_driver(ps5250_driver);

MODULE_DESCRIPTION("SOI PS5250 image sensor driver");
MODULE_LICENSE("GPL");
