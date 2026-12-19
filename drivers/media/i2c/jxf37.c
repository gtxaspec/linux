// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SOI JXF37 1920x1080 RAW10 MIPI CSI-2 and parallel (DVP) image sensor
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

#define JXF37_REG_MODE			CCI_REG8(0x12)
#define JXF37_MODE_VFLIP			BIT(4)
#define JXF37_MODE_STANDBY		BIT(6)
#define JXF37_MODE_RESET			BIT(7)
#define JXF37_REG_VWIN			CCI_REG8(0x28)
/* A register write through the group mechanism: address, then data */
#define JXF37_REG_GROUP			CCI_REG8(0x1f)
#define JXF37_GROUP_LATCH			GENMASK(7, 6)
#define JXF37_REG_GRP_ADDR_L		CCI_REG8(0xc0)
#define JXF37_REG_GRP_DATA_L		CCI_REG8(0xc1)
#define JXF37_REG_GRP_ADDR_H		CCI_REG8(0xc2)
#define JXF37_REG_GRP_DATA_H		CCI_REG8(0xc3)
#define JXF37_REG_CHIP_ID		CCI_REG16(0x0a)
#define JXF37_CHIP_ID			0x0f37
#define JXF37_REG_VTS			CCI_REG16_LE(0x22)
/* The exposure in lines, low byte first */
#define JXF37_REG_EXPOSURE		CCI_REG16_LE(0x01)

#define JXF37_WIDTH			1920
#define JXF37_HEIGHT			1080
/*
 * The flipped frame has a different Bayer order: the vendor driver reports
 * GRBG while the vertical flip is on, and moves the window by four lines
 */
#define JXF37_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define JXF37_MBUS_CODE_VFLIP		MEDIA_BUS_FMT_SGRBG10_1X10
#define JXF37_XCLK_FREQ		(24 * HZ_PER_MHZ)
#define JXF37_LINK_FREQ		324000000
/* The vendor sequence leaves 1500 lines of 3456 pixel clocks (25 fps); 1250 is 30 fps */
#define JXF37_VTS_MAX			0xffff
#define JXF37_EXPOSURE_MIN		2
#define JXF37_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x00, 0x2f, 0x0c, 0x82).
 */
#define JXF37_GAIN_UNITY		1024
#define JXF37_GAIN_MAX			15872

struct jxf37_gain {
	u32 gain;
	u8 val[4];
};

static const u32 jxf37_gain_regs[] = {
	CCI_REG8(0x00),
	CCI_REG8(0x2f),
	CCI_REG8(0x0c),
	CCI_REG8(0x82),
};

static const struct jxf37_gain jxf37_gains[] = {
	{ 1024, { 0x00, 0x64, 0x40, 0x23 } },
	{ 1088, { 0x01, 0x64, 0x40, 0x23 } },
	{ 1152, { 0x02, 0x64, 0x40, 0x23 } },
	{ 1216, { 0x03, 0x64, 0x40, 0x23 } },
	{ 1280, { 0x04, 0x64, 0x40, 0x23 } },
	{ 1344, { 0x05, 0x64, 0x40, 0x23 } },
	{ 1408, { 0x06, 0x64, 0x40, 0x23 } },
	{ 1472, { 0x07, 0x64, 0x40, 0x23 } },
	{ 1536, { 0x08, 0x64, 0x40, 0x23 } },
	{ 1600, { 0x09, 0x64, 0x40, 0x23 } },
	{ 1664, { 0x0a, 0x64, 0x40, 0x23 } },
	{ 1728, { 0x0b, 0x64, 0x40, 0x23 } },
	{ 1792, { 0x0c, 0x64, 0x40, 0x23 } },
	{ 1856, { 0x0d, 0x64, 0x40, 0x23 } },
	{ 1920, { 0x0e, 0x64, 0x40, 0x23 } },
	{ 1984, { 0x0f, 0x64, 0x40, 0x23 } },
	{ 2048, { 0x10, 0x44, 0x00, 0x21 } },
	{ 2176, { 0x11, 0x44, 0x00, 0x21 } },
	{ 2304, { 0x12, 0x44, 0x00, 0x21 } },
	{ 2432, { 0x13, 0x44, 0x00, 0x21 } },
	{ 2560, { 0x14, 0x44, 0x00, 0x21 } },
	{ 2688, { 0x15, 0x44, 0x00, 0x21 } },
	{ 2816, { 0x16, 0x44, 0x00, 0x21 } },
	{ 2944, { 0x17, 0x44, 0x00, 0x21 } },
	{ 3072, { 0x18, 0x44, 0x00, 0x21 } },
	{ 3200, { 0x19, 0x44, 0x00, 0x21 } },
	{ 3328, { 0x1a, 0x44, 0x00, 0x21 } },
	{ 3456, { 0x1b, 0x44, 0x00, 0x21 } },
	{ 3584, { 0x1c, 0x44, 0x00, 0x21 } },
	{ 3712, { 0x1d, 0x44, 0x00, 0x21 } },
	{ 3840, { 0x1e, 0x44, 0x00, 0x21 } },
	{ 3968, { 0x1f, 0x44, 0x00, 0x21 } },
	{ 4096, { 0x20, 0x44, 0x00, 0x21 } },
	{ 4352, { 0x21, 0x44, 0x00, 0x21 } },
	{ 4608, { 0x22, 0x44, 0x00, 0x21 } },
	{ 4864, { 0x23, 0x44, 0x00, 0x21 } },
	{ 5120, { 0x24, 0x44, 0x00, 0x21 } },
	{ 5376, { 0x25, 0x44, 0x00, 0x21 } },
	{ 5632, { 0x26, 0x44, 0x00, 0x21 } },
	{ 5888, { 0x27, 0x44, 0x00, 0x21 } },
	{ 6144, { 0x28, 0x44, 0x00, 0x21 } },
	{ 6400, { 0x29, 0x44, 0x00, 0x21 } },
	{ 6656, { 0x2a, 0x44, 0x00, 0x21 } },
	{ 6912, { 0x2b, 0x44, 0x00, 0x21 } },
	{ 7168, { 0x2c, 0x44, 0x00, 0x21 } },
	{ 7424, { 0x2d, 0x44, 0x00, 0x21 } },
	{ 7680, { 0x2e, 0x44, 0x00, 0x21 } },
	{ 7936, { 0x2f, 0x44, 0x00, 0x21 } },
	{ 8192, { 0x30, 0x44, 0x00, 0x21 } },
	{ 8704, { 0x31, 0x44, 0x00, 0x21 } },
	{ 9216, { 0x32, 0x44, 0x00, 0x21 } },
	{ 9728, { 0x33, 0x44, 0x00, 0x21 } },
	{ 10240, { 0x34, 0x44, 0x00, 0x21 } },
	{ 10752, { 0x35, 0x44, 0x00, 0x21 } },
	{ 11264, { 0x36, 0x44, 0x00, 0x21 } },
	{ 11776, { 0x37, 0x44, 0x00, 0x21 } },
	{ 12288, { 0x38, 0x44, 0x00, 0x21 } },
	{ 12800, { 0x39, 0x44, 0x00, 0x21 } },
	{ 13312, { 0x3a, 0x44, 0x00, 0x21 } },
	{ 13824, { 0x3b, 0x44, 0x00, 0x21 } },
	{ 14336, { 0x3c, 0x44, 0x00, 0x21 } },
	{ 14848, { 0x3d, 0x44, 0x00, 0x21 } },
	{ 15360, { 0x3e, 0x44, 0x00, 0x21 } },
	{ 15872, { 0x3f, 0x44, 0x00, 0x21 } },
};

/* 2 lanes, 24 MHz xclk, 648 Mbit/s per lane, 129.6 MHz pixel clock */
static const struct cci_reg_sequence jxf37_csi2_regs[] = {
	{ CCI_REG8(0x48), 0x8a },
	{ CCI_REG8(0x48), 0x0a },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x14 },
	{ CCI_REG8(0x10), 0x36 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x0d), 0xf0 },
	{ CCI_REG8(0x5f), 0x41 },
	{ CCI_REG8(0x60), 0x20 },
	{ CCI_REG8(0x58), 0x12 },
	{ CCI_REG8(0x57), 0x60 },
	{ CCI_REG8(0x9d), 0x00 },
	{ CCI_REG8(0x20), 0xc0 },
	{ CCI_REG8(0x21), 0x06 },
	{ CCI_REG8(0x22), 0xdc },
	{ CCI_REG8(0x23), 0x05 },
	{ CCI_REG8(0x24), 0xc0 },
	{ CCI_REG8(0x25), 0x38 },
	{ CCI_REG8(0x26), 0x43 },
	{ CCI_REG8(0x27), 0x5a },
	{ CCI_REG8(0x28), 0x15 },
	{ CCI_REG8(0x29), 0x06 },
	{ CCI_REG8(0x2a), 0x4a },
	{ CCI_REG8(0x2b), 0x16 },
	{ CCI_REG8(0x2c), 0x00 },
	{ CCI_REG8(0x2d), 0x00 },
	{ CCI_REG8(0x2e), 0x14 },
	{ CCI_REG8(0x2f), 0x44 },
	{ CCI_REG8(0x41), 0xc8 },
	{ CCI_REG8(0x42), 0x3b },
	{ CCI_REG8(0x47), 0x62 },
	{ CCI_REG8(0x76), 0x60 },
	{ CCI_REG8(0x77), 0x09 },
	{ CCI_REG8(0x1d), 0x00 },
	{ CCI_REG8(0x1e), 0x04 },
	{ CCI_REG8(0x6c), 0x40 },
	{ CCI_REG8(0x6e), 0x2c },
	{ CCI_REG8(0x70), 0xd0 },
	{ CCI_REG8(0x71), 0xd3 },
	{ CCI_REG8(0x72), 0xd4 },
	{ CCI_REG8(0x73), 0x58 },
	{ CCI_REG8(0x74), 0x02 },
	{ CCI_REG8(0x78), 0xae },
	{ CCI_REG8(0x89), 0x01 },
	{ CCI_REG8(0x6b), 0x20 },
	{ CCI_REG8(0x86), 0x40 },
	{ CCI_REG8(0x31), 0x0c },
	{ CCI_REG8(0x32), 0x38 },
	{ CCI_REG8(0x33), 0x6c },
	{ CCI_REG8(0x34), 0x88 },
	{ CCI_REG8(0x35), 0x88 },
	{ CCI_REG8(0x3a), 0xaf },
	{ CCI_REG8(0x3b), 0x00 },
	{ CCI_REG8(0x3c), 0x57 },
	{ CCI_REG8(0x3d), 0x78 },
	{ CCI_REG8(0x3e), 0xff },
	{ CCI_REG8(0x3f), 0xf8 },
	{ CCI_REG8(0x40), 0xff },
	{ CCI_REG8(0x56), 0xb2 },
	{ CCI_REG8(0x59), 0xe8 },
	{ CCI_REG8(0x5a), 0x04 },
	{ CCI_REG8(0x85), 0x70 },
	{ CCI_REG8(0x8a), 0x04 },
	{ CCI_REG8(0x91), 0x13 },
	{ CCI_REG8(0x9b), 0x03 },
	{ CCI_REG8(0x9c), 0xe1 },
	{ CCI_REG8(0xa9), 0x78 },
	{ CCI_REG8(0x5b), 0xb0 },
	{ CCI_REG8(0x5c), 0x71 },
	{ CCI_REG8(0x5d), 0xf6 },
	{ CCI_REG8(0x5e), 0x14 },
	{ CCI_REG8(0x62), 0x01 },
	{ CCI_REG8(0x63), 0x0f },
	{ CCI_REG8(0x64), 0xc0 },
	{ CCI_REG8(0x65), 0x02 },
	{ CCI_REG8(0x67), 0x65 },
	{ CCI_REG8(0x66), 0x04 },
	{ CCI_REG8(0x68), 0x00 },
	{ CCI_REG8(0x69), 0x7c },
	{ CCI_REG8(0x6a), 0x12 },
	{ CCI_REG8(0x7a), 0x80 },
	{ CCI_REG8(0x82), 0x21 },
	{ CCI_REG8(0x8f), 0x91 },
	{ CCI_REG8(0xae), 0x30 },
	{ CCI_REG8(0x13), 0x81 },
	{ CCI_REG8(0x96), 0x04 },
	{ CCI_REG8(0x4a), 0x05 },
	{ CCI_REG8(0x7e), 0xcd },
	{ CCI_REG8(0x50), 0x02 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0xaf), 0x12 },
	{ CCI_REG8(0x80), 0x41 },
	{ CCI_REG8(0x7b), 0x4a },
	{ CCI_REG8(0x7c), 0x08 },
	{ CCI_REG8(0x7f), 0x57 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x8c), 0xff },
	{ CCI_REG8(0x8d), 0xc7 },
	{ CCI_REG8(0x8e), 0x00 },
	{ CCI_REG8(0x8b), 0x01 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x81), 0x74 },
	{ CCI_REG8(0x19), 0x20 },
	{ CCI_REG8(0x46), 0x00 },
	{ CCI_REG8(0x48), 0x8a },
	{ CCI_REG8(0x48), 0x0a },
};

/* Parallel bus, 24 MHz xclk, 86.4 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence jxf37_dvp_regs[] = {
	{ CCI_REG8(0x48), 0x85 },
	{ CCI_REG8(0x48), 0x05 },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x14 },
	{ CCI_REG8(0x10), 0x48 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x0d), 0xf0 },
	{ CCI_REG8(0x5f), 0x41 },
	{ CCI_REG8(0x60), 0x20 },
	{ CCI_REG8(0x58), 0x12 },
	{ CCI_REG8(0x57), 0x60 },
	{ CCI_REG8(0x9d), 0x00 },
	{ CCI_REG8(0x20), 0x00 },
	{ CCI_REG8(0x21), 0x05 },
	{ CCI_REG8(0x22), 0x46 },
	{ CCI_REG8(0x23), 0x05 },
	{ CCI_REG8(0x24), 0xc0 },
	{ CCI_REG8(0x25), 0x38 },
	{ CCI_REG8(0x26), 0x43 },
	{ CCI_REG8(0x27), 0x9a },
	{ CCI_REG8(0x28), 0x19 },
	{ CCI_REG8(0x29), 0x04 },
	{ CCI_REG8(0x2a), 0x8a },
	{ CCI_REG8(0x2b), 0x14 },
	{ CCI_REG8(0x2c), 0x00 },
	{ CCI_REG8(0x2d), 0x00 },
	{ CCI_REG8(0x2e), 0x14 },
	{ CCI_REG8(0x2f), 0x44 },
	{ CCI_REG8(0x41), 0xc8 },
	{ CCI_REG8(0x42), 0x3b },
	{ CCI_REG8(0x47), 0x42 },
	{ CCI_REG8(0x76), 0x60 },
	{ CCI_REG8(0x77), 0x09 },
	{ CCI_REG8(0x1d), 0xff },
	{ CCI_REG8(0x1e), 0x1f },
	{ CCI_REG8(0x6c), 0xc0 },
	{ CCI_REG8(0x31), 0x08 },
	{ CCI_REG8(0x32), 0x27 },
	{ CCI_REG8(0x33), 0x60 },
	{ CCI_REG8(0x34), 0x5e },
	{ CCI_REG8(0x35), 0x5e },
	{ CCI_REG8(0x3a), 0xaf },
	{ CCI_REG8(0x3b), 0x00 },
	{ CCI_REG8(0x3c), 0x48 },
	{ CCI_REG8(0x3d), 0x5b },
	{ CCI_REG8(0x3e), 0xff },
	{ CCI_REG8(0x3f), 0xa8 },
	{ CCI_REG8(0x40), 0xff },
	{ CCI_REG8(0x56), 0xb2 },
	{ CCI_REG8(0x59), 0x9e },
	{ CCI_REG8(0x5a), 0x04 },
	{ CCI_REG8(0x85), 0x4d },
	{ CCI_REG8(0x8a), 0x04 },
	{ CCI_REG8(0x91), 0x13 },
	{ CCI_REG8(0x9b), 0x03 },
	{ CCI_REG8(0x9c), 0xe1 },
	{ CCI_REG8(0xa9), 0x78 },
	{ CCI_REG8(0x5b), 0xb0 },
	{ CCI_REG8(0x5c), 0x71 },
	{ CCI_REG8(0x5d), 0xf6 },
	{ CCI_REG8(0x5e), 0x14 },
	{ CCI_REG8(0x62), 0x01 },
	{ CCI_REG8(0x63), 0x0f },
	{ CCI_REG8(0x64), 0xc0 },
	{ CCI_REG8(0x65), 0x02 },
	{ CCI_REG8(0x67), 0x65 },
	{ CCI_REG8(0x66), 0x04 },
	{ CCI_REG8(0x68), 0x00 },
	{ CCI_REG8(0x69), 0x7c },
	{ CCI_REG8(0x6a), 0x12 },
	{ CCI_REG8(0x7a), 0x80 },
	{ CCI_REG8(0x82), 0x21 },
	{ CCI_REG8(0x8f), 0x91 },
	{ CCI_REG8(0xae), 0x30 },
	{ CCI_REG8(0x13), 0x81 },
	{ CCI_REG8(0x96), 0x04 },
	{ CCI_REG8(0x4a), 0x05 },
	{ CCI_REG8(0x7e), 0xcd },
	{ CCI_REG8(0x50), 0x02 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0xaf), 0x12 },
	{ CCI_REG8(0x80), 0x41 },
	{ CCI_REG8(0x7b), 0x4a },
	{ CCI_REG8(0x7c), 0x08 },
	{ CCI_REG8(0x7f), 0x57 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x8c), 0xff },
	{ CCI_REG8(0x8d), 0xc7 },
	{ CCI_REG8(0x8e), 0x00 },
	{ CCI_REG8(0x8b), 0x01 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x81), 0x74 },
	{ CCI_REG8(0x19), 0x20 },
	{ CCI_REG8(0x46), 0x00 },
	{ CCI_REG8(0x48), 0x85 },
	{ CCI_REG8(0x48), 0x05 },
};

static const s64 jxf37_link_freqs[] = { JXF37_LINK_FREQ };

/* What differs between the buses the sensor can be wired to */
struct jxf37_mode {
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
	u32 pixel_rate;
	u32 hts;
	u32 vts_min;
	u32 vts_def;
	bool csi2;
};

static const struct jxf37_mode jxf37_csi2_mode = {
	.regs = jxf37_csi2_regs,
	.num_regs = ARRAY_SIZE(jxf37_csi2_regs),
	.pixel_rate = 129600000,
	.hts = 3456,
	.vts_min = 1250,
	.vts_def = 1500,
	.csi2 = true,
};

static const struct jxf37_mode jxf37_dvp_mode = {
	.regs = jxf37_dvp_regs,
	.num_regs = ARRAY_SIZE(jxf37_dvp_regs),
	.pixel_rate = 86400000,
	.hts = 2560,
	.vts_min = 1125,
	.vts_def = 1350,
};

static const char * const jxf37_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct jxf37 {
	struct device *dev;
	const struct jxf37_mode *mode;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(jxf37_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
};

static inline struct jxf37 *to_jxf37(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jxf37, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct jxf37_gain *jxf37_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(jxf37_gains) - 1;

	gain = clamp(gain, JXF37_GAIN_UNITY, JXF37_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (jxf37_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &jxf37_gains[lo];
}

static int jxf37_set_gain(struct jxf37 *jxf37, u32 gain)
{
	const struct jxf37_gain *g = jxf37_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(jxf37_gain_regs); i++)
		cci_write(jxf37->regmap, jxf37_gain_regs[i], g->val[i], &ret);

	return ret;
}

static u32 jxf37_mbus_code(bool vflip)
{
	return vflip ? JXF37_MBUS_CODE_VFLIP : JXF37_MBUS_CODE;
}

/*
 * The mode bit and the window start go in through the register group so
 * that they take effect together
 */
static int jxf37_set_vflip(struct jxf37 *jxf37, bool on)
{
	u64 mode, group;
	int ret = 0;

	cci_read(jxf37->regmap, JXF37_REG_MODE, &mode, &ret);
	mode = on ? mode | JXF37_MODE_VFLIP : mode & ~JXF37_MODE_VFLIP;
	cci_write(jxf37->regmap, JXF37_REG_GRP_ADDR_L, 0x12, &ret);
	cci_write(jxf37->regmap, JXF37_REG_GRP_DATA_L, mode, &ret);
	cci_write(jxf37->regmap, JXF37_REG_GRP_ADDR_H, 0x28, &ret);
	cci_write(jxf37->regmap, JXF37_REG_GRP_DATA_H, on ? 0x19 : 0x15, &ret);
	cci_read(jxf37->regmap, JXF37_REG_GROUP, &group, &ret);
	cci_write(jxf37->regmap, JXF37_REG_GROUP, group | JXF37_GROUP_LATCH, &ret);

	return ret;
}

static int jxf37_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = jxf37_gain_floor(ctrl->val)->gain;

	return 0;
}

static int jxf37_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jxf37 *jxf37 = container_of(ctrl->handler, struct jxf37, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = JXF37_HEIGHT + ctrl->val - JXF37_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(jxf37->exposure,
					       jxf37->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, jxf37->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	/* The format follows the flip even while the sensor is off */
	if (ctrl->id == V4L2_CID_VFLIP) {
		struct v4l2_subdev_state *state;

		state = v4l2_subdev_get_locked_active_state(&jxf37->sd);
		if (state)
			v4l2_subdev_state_get_format(state, 0)->code =
				jxf37_mbus_code(ctrl->val);
	}

	if (!pm_runtime_get_if_active(jxf37->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(jxf37->regmap, JXF37_REG_EXPOSURE,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = jxf37_set_gain(jxf37, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(jxf37->regmap, JXF37_REG_VTS,
			  JXF37_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_VFLIP:
		ret = jxf37_set_vflip(jxf37, ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(jxf37->dev);

	return ret;
}

static const struct v4l2_ctrl_ops jxf37_ctrl_ops = {
	.try_ctrl = jxf37_try_ctrl,
	.s_ctrl = jxf37_set_ctrl,
};

static int jxf37_init_controls(struct jxf37 *jxf37)
{
	struct v4l2_ctrl_handler *hdl = &jxf37->ctrls;
	struct v4l2_fwnode_device_properties props;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	if (jxf37->mode->csi2) {
		struct v4l2_ctrl *link_freq;

		link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						   0, 0, jxf37_link_freqs);
		if (link_freq)
			link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	}

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, jxf37->mode->pixel_rate,
			  jxf37->mode->pixel_rate, 1, jxf37->mode->pixel_rate);

	jxf37->hblank = v4l2_ctrl_new_std(hdl, &jxf37_ctrl_ops,
					  V4L2_CID_HBLANK,
					   jxf37->mode->hts - JXF37_WIDTH,
					   jxf37->mode->hts - JXF37_WIDTH, 1,
					   jxf37->mode->hts - JXF37_WIDTH);
	if (jxf37->hblank)
		jxf37->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	jxf37->vblank = v4l2_ctrl_new_std(hdl, &jxf37_ctrl_ops,
					  V4L2_CID_VBLANK,
					   jxf37->mode->vts_min - JXF37_HEIGHT,
					   JXF37_VTS_MAX - JXF37_HEIGHT, 1,
					   jxf37->mode->vts_def - JXF37_HEIGHT);

	jxf37->exposure = v4l2_ctrl_new_std(hdl, &jxf37_ctrl_ops,
					    V4L2_CID_EXPOSURE,
					     JXF37_EXPOSURE_MIN,
					     jxf37->mode->vts_def -
					     JXF37_EXPOSURE_MARGIN, 1,
					     jxf37->mode->vts_def -
					     JXF37_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &jxf37_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  JXF37_GAIN_UNITY, JXF37_GAIN_MAX, 1,
			  JXF37_GAIN_UNITY);

	jxf37->vflip = v4l2_ctrl_new_std(hdl, &jxf37_ctrl_ops, V4L2_CID_VFLIP,
					 0, 1, 1, 0);
	if (jxf37->vflip)
		jxf37->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(jxf37->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &jxf37_ctrl_ops, &props);
	if (ret)
		goto err_free;

	jxf37->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int jxf37_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxf37 *jxf37 = to_jxf37(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(jxf37->supplies),
				    jxf37->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(jxf37->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(jxf37->supplies),
				       jxf37->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(jxf37->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(jxf37->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(jxf37->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(jxf37->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int jxf37_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxf37 *jxf37 = to_jxf37(sd);

	gpiod_set_value_cansleep(jxf37->reset_gpio, 1);
	gpiod_set_value_cansleep(jxf37->pwdn_gpio, 1);
	clk_disable_unprepare(jxf37->xclk);
	regulator_bulk_disable(ARRAY_SIZE(jxf37->supplies), jxf37->supplies);

	return 0;
}

static int jxf37_identify(struct jxf37 *jxf37)
{
	u64 id;
	int ret;

	ret = cci_read(jxf37->regmap, JXF37_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(jxf37->dev, ret, "failed to read chip id\n");

	if (id != JXF37_CHIP_ID)
		return dev_err_probe(jxf37->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int jxf37_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct jxf37 *jxf37 = to_jxf37(sd);
	int ret;

	ret = pm_runtime_resume_and_get(jxf37->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(jxf37->regmap, JXF37_REG_MODE, JXF37_MODE_RESET, NULL);
	if (ret)
		goto err_put;
	fsleep(5000);

	ret = cci_write(jxf37->regmap, JXF37_REG_MODE, JXF37_MODE_STANDBY | 0x20, NULL);
	if (ret)
		goto err_put;

	ret = cci_multi_reg_write(jxf37->regmap, jxf37->mode->regs,
				  jxf37->mode->num_regs, NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&jxf37->ctrls);
	if (ret)
		goto err_put;

	ret = cci_update_bits(jxf37->regmap, JXF37_REG_MODE, JXF37_MODE_STANDBY, 0, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(jxf37->dev);

	return ret;
}

static int jxf37_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct jxf37 *jxf37 = to_jxf37(sd);
	int ret;

	ret = cci_update_bits(jxf37->regmap, JXF37_REG_MODE,
			      JXF37_MODE_STANDBY, JXF37_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(jxf37->dev);

	return ret;
}

static void jxf37_fill_format(struct jxf37 *jxf37, struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = JXF37_WIDTH;
	fmt->height = JXF37_HEIGHT;
	fmt->code = jxf37_mbus_code(jxf37->vflip && jxf37->vflip->val);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int jxf37_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	jxf37_fill_format(to_jxf37(sd), v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = JXF37_WIDTH;
	crop->height = JXF37_HEIGHT;

	return 0;
}

static int jxf37_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	jxf37_fill_format(to_jxf37(sd), &fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int jxf37_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = jxf37_mbus_code(to_jxf37(sd)->vflip->val);

	return 0;
}

static int jxf37_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index ||
	    fse->code != jxf37_mbus_code(to_jxf37(sd)->vflip->val))
		return -EINVAL;

	fse->min_width = JXF37_WIDTH;
	fse->max_width = JXF37_WIDTH;
	fse->min_height = JXF37_HEIGHT;
	fse->max_height = JXF37_HEIGHT;

	return 0;
}

static int jxf37_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = JXF37_WIDTH;
		sel->r.height = JXF37_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops jxf37_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops jxf37_pad_ops = {
	.enum_mbus_code = jxf37_enum_mbus_code,
	.enum_frame_size = jxf37_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = jxf37_set_fmt,
	.get_selection = jxf37_get_selection,
	.enable_streams = jxf37_enable_streams,
	.disable_streams = jxf37_disable_streams,
};

static const struct v4l2_subdev_ops jxf37_subdev_ops = {
	.video = &jxf37_video_ops,
	.pad = &jxf37_pad_ops,
};

static const struct v4l2_subdev_internal_ops jxf37_internal_ops = {
	.init_state = jxf37_init_state,
};

static int jxf37_check_endpoint(struct jxf37 *jxf37)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_UNKNOWN };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(jxf37->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(jxf37->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(jxf37->dev, ret,
				     "failed to parse endpoint\n");

	switch (ep.bus_type) {
	case V4L2_MBUS_CSI2_DPHY:
		jxf37->mode = &jxf37_csi2_mode;
		if (ep.bus.mipi_csi2.num_data_lanes != 2)
			ret = dev_err_probe(jxf37->dev, -EINVAL,
					    "only 2 data lanes are supported\n");
		else if (ep.nr_of_link_frequencies != 1 ||
			 ep.link_frequencies[0] != JXF37_LINK_FREQ)
			ret = dev_err_probe(jxf37->dev, -EINVAL,
					    "link-frequencies must be <%u>\n",
					    JXF37_LINK_FREQ);
		break;
	case V4L2_MBUS_PARALLEL:
		jxf37->mode = &jxf37_dvp_mode;
		if (ep.bus.parallel.bus_width != 10)
			ret = dev_err_probe(jxf37->dev, -EINVAL,
					    "bus-width must be 10\n");
		break;
	default:
		ret = dev_err_probe(jxf37->dev, -EINVAL, "unsupported bus type\n");
		break;
	}

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int jxf37_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jxf37 *jxf37;
	unsigned int i;
	int ret;

	jxf37 = devm_kzalloc(dev, sizeof(*jxf37), GFP_KERNEL);
	if (!jxf37)
		return -ENOMEM;

	jxf37->dev = dev;

	ret = jxf37_check_endpoint(jxf37);
	if (ret)
		return ret;

	jxf37->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(jxf37->regmap))
		return dev_err_probe(dev, PTR_ERR(jxf37->regmap),
				     "failed to init CCI\n");

	jxf37->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						      JXF37_XCLK_FREQ);
	if (IS_ERR(jxf37->xclk))
		return dev_err_probe(dev, PTR_ERR(jxf37->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(jxf37_supply_names); i++)
		jxf37->supplies[i].supply = jxf37_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(jxf37->supplies),
				      jxf37->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	jxf37->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(jxf37->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(jxf37->reset_gpio),
				     "failed to get reset gpio\n");

	jxf37->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(jxf37->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(jxf37->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&jxf37->sd, client, &jxf37_subdev_ops);
	jxf37->sd.internal_ops = &jxf37_internal_ops;
	jxf37->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	jxf37->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	jxf37->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&jxf37->sd.entity, 1, &jxf37->pad);
	if (ret)
		return ret;

	ret = jxf37_init_controls(jxf37);
	if (ret)
		goto err_entity;

	jxf37->sd.state_lock = jxf37->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&jxf37->sd);
	if (ret)
		goto err_ctrls;

	ret = jxf37_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = jxf37_identify(jxf37);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&jxf37->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	jxf37_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&jxf37->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&jxf37->ctrls);
err_entity:
	media_entity_cleanup(&jxf37->sd.entity);

	return ret;
}

static void jxf37_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jxf37 *jxf37 = to_jxf37(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&jxf37->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jxf37_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(jxf37_pm_ops, jxf37_power_off,
				 jxf37_power_on, NULL);

static const struct of_device_id jxf37_of_match[] = {
	{ .compatible = "soi,jxf37" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jxf37_of_match);

static struct i2c_driver jxf37_driver = {
	.driver = {
		.name = "jxf37",
		.of_match_table = jxf37_of_match,
		.pm = pm_ptr(&jxf37_pm_ops),
	},
	.probe = jxf37_probe,
	.remove = jxf37_remove,
};
module_i2c_driver(jxf37_driver);

MODULE_DESCRIPTION("SOI JXF37 image sensor driver");
MODULE_LICENSE("GPL");
