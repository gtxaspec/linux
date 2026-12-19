// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SOI JXQ03 2304x1296 RAW10 MIPI CSI-2 image sensor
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

#define JXQ03_REG_MODE			CCI_REG8(0x12)
#define JXQ03_MODE_VFLIP			BIT(4)
#define JXQ03_MODE_STANDBY		BIT(6)
#define JXQ03_MODE_RESET			BIT(7)
#define JXQ03_REG_VWIN			CCI_REG8(0x28)
/* A register write through the group mechanism: address, then data */
#define JXQ03_REG_GROUP			CCI_REG8(0x1f)
#define JXQ03_GROUP_LATCH			GENMASK(7, 6)
#define JXQ03_REG_GRP_ADDR_L		CCI_REG8(0xc0)
#define JXQ03_REG_GRP_DATA_L		CCI_REG8(0xc1)
#define JXQ03_REG_GRP_ADDR_H		CCI_REG8(0xc2)
#define JXQ03_REG_GRP_DATA_H		CCI_REG8(0xc3)
#define JXQ03_REG_CHIP_ID		CCI_REG16(0x0a)
#define JXQ03_CHIP_ID			0x0507
#define JXQ03_REG_VTS			CCI_REG16_LE(0x22)
/* The exposure in lines, low byte first */
#define JXQ03_REG_EXPOSURE		CCI_REG16_LE(0x01)

#define JXQ03_WIDTH			2304
#define JXQ03_HEIGHT			1296
#define JXQ03_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define JXQ03_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 720 Mbit/s carry 143.9 Mpixel/s of RAW10 */
#define JXQ03_LINK_FREQ		360000000
#define JXQ03_PIXEL_RATE		143910000
#define JXQ03_HTS			3600
/* The vendor sequence leaves 1600 lines of 3600 pixel clocks (25 fps); 1333 is 30 fps */
#define JXQ03_VTS_MIN			1333
#define JXQ03_VTS_DEF			1600
#define JXQ03_VTS_MAX			0xffff
#define JXQ03_EXPOSURE_MIN		2
#define JXQ03_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers and of the registers the vendor driver switches with the
 * gain (0x00, 0x0c, 0x3b, 0x82).
 */
#define JXQ03_GAIN_UNITY		1024
#define JXQ03_GAIN_MAX			31744

struct jxq03_gain {
	u32 gain;
	u8 val[4];
};

static const u32 jxq03_gain_regs[] = {
	CCI_REG8(0x00),
	CCI_REG8(0x0c),
	CCI_REG8(0x3b),
	CCI_REG8(0x82),
};

static const struct jxq03_gain jxq03_gains[] = {
	{ 1024, { 0x00, 0x64, 0x00, 0x03 } },
	{ 1088, { 0x01, 0x64, 0x00, 0x03 } },
	{ 1152, { 0x02, 0x64, 0x00, 0x03 } },
	{ 1216, { 0x03, 0x64, 0x00, 0x03 } },
	{ 1280, { 0x04, 0x64, 0x00, 0x03 } },
	{ 1344, { 0x05, 0x64, 0x00, 0x03 } },
	{ 1408, { 0x06, 0x64, 0x00, 0x03 } },
	{ 1472, { 0x07, 0x64, 0x00, 0x03 } },
	{ 1536, { 0x08, 0x64, 0x00, 0x03 } },
	{ 1600, { 0x09, 0x64, 0x00, 0x03 } },
	{ 1664, { 0x0a, 0x64, 0x00, 0x03 } },
	{ 1728, { 0x0b, 0x64, 0x00, 0x03 } },
	{ 1792, { 0x0c, 0x64, 0x00, 0x03 } },
	{ 1856, { 0x0d, 0x64, 0x00, 0x03 } },
	{ 1920, { 0x0e, 0x64, 0x00, 0x03 } },
	{ 1984, { 0x0f, 0x64, 0x00, 0x03 } },
	{ 2048, { 0x10, 0x24, 0x38, 0x01 } },
	{ 2176, { 0x11, 0x24, 0x38, 0x01 } },
	{ 2304, { 0x12, 0x24, 0x38, 0x01 } },
	{ 2432, { 0x13, 0x24, 0x38, 0x01 } },
	{ 2560, { 0x14, 0x24, 0x38, 0x01 } },
	{ 2688, { 0x15, 0x24, 0x38, 0x01 } },
	{ 2816, { 0x16, 0x24, 0x38, 0x01 } },
	{ 2944, { 0x17, 0x24, 0x38, 0x01 } },
	{ 3072, { 0x18, 0x24, 0x38, 0x01 } },
	{ 3200, { 0x19, 0x24, 0x38, 0x01 } },
	{ 3328, { 0x1a, 0x24, 0x38, 0x01 } },
	{ 3456, { 0x1b, 0x24, 0x38, 0x01 } },
	{ 3584, { 0x1c, 0x24, 0x38, 0x01 } },
	{ 3712, { 0x1d, 0x24, 0x38, 0x01 } },
	{ 3840, { 0x1e, 0x24, 0x38, 0x01 } },
	{ 3968, { 0x1f, 0x24, 0x38, 0x01 } },
	{ 4096, { 0x20, 0x24, 0x38, 0x01 } },
	{ 4352, { 0x21, 0x24, 0x38, 0x01 } },
	{ 4608, { 0x22, 0x24, 0x38, 0x01 } },
	{ 4864, { 0x23, 0x24, 0x38, 0x01 } },
	{ 5120, { 0x24, 0x24, 0x38, 0x01 } },
	{ 5376, { 0x25, 0x24, 0x38, 0x01 } },
	{ 5632, { 0x26, 0x24, 0x38, 0x01 } },
	{ 5888, { 0x27, 0x24, 0x38, 0x01 } },
	{ 6144, { 0x28, 0x24, 0x38, 0x01 } },
	{ 6400, { 0x29, 0x24, 0x38, 0x01 } },
	{ 6656, { 0x2a, 0x24, 0x38, 0x01 } },
	{ 6912, { 0x2b, 0x24, 0x38, 0x01 } },
	{ 7168, { 0x2c, 0x24, 0x38, 0x01 } },
	{ 7424, { 0x2d, 0x24, 0x38, 0x01 } },
	{ 7680, { 0x2e, 0x24, 0x38, 0x01 } },
	{ 7936, { 0x2f, 0x24, 0x38, 0x01 } },
	{ 8192, { 0x30, 0x24, 0x38, 0x01 } },
	{ 8704, { 0x31, 0x24, 0x38, 0x01 } },
	{ 9216, { 0x32, 0x24, 0x38, 0x01 } },
	{ 9728, { 0x33, 0x24, 0x38, 0x01 } },
	{ 10240, { 0x34, 0x24, 0x38, 0x01 } },
	{ 10752, { 0x35, 0x24, 0x38, 0x01 } },
	{ 11264, { 0x36, 0x24, 0x38, 0x01 } },
	{ 11776, { 0x37, 0x24, 0x38, 0x01 } },
	{ 12288, { 0x38, 0x24, 0x38, 0x01 } },
	{ 12800, { 0x39, 0x24, 0x38, 0x01 } },
	{ 13312, { 0x3a, 0x24, 0x38, 0x01 } },
	{ 13824, { 0x3b, 0x24, 0x38, 0x01 } },
	{ 14336, { 0x3c, 0x24, 0x38, 0x01 } },
	{ 14848, { 0x3d, 0x24, 0x38, 0x01 } },
	{ 15360, { 0x3e, 0x24, 0x38, 0x01 } },
	{ 15872, { 0x3f, 0x24, 0x38, 0x01 } },
	{ 16384, { 0x40, 0x24, 0x38, 0x01 } },
	{ 17408, { 0x41, 0x24, 0x38, 0x01 } },
	{ 18432, { 0x42, 0x24, 0x38, 0x01 } },
	{ 19456, { 0x43, 0x24, 0x38, 0x01 } },
	{ 20480, { 0x44, 0x24, 0x38, 0x01 } },
	{ 21504, { 0x45, 0x24, 0x38, 0x01 } },
	{ 22528, { 0x46, 0x24, 0x38, 0x01 } },
	{ 23552, { 0x47, 0x24, 0x38, 0x01 } },
	{ 24576, { 0x48, 0x24, 0x38, 0x01 } },
	{ 25600, { 0x49, 0x24, 0x38, 0x01 } },
	{ 26624, { 0x4a, 0x24, 0x38, 0x01 } },
	{ 27648, { 0x4b, 0x24, 0x38, 0x01 } },
	{ 28672, { 0x4c, 0x24, 0x38, 0x01 } },
	{ 29696, { 0x4d, 0x24, 0x38, 0x01 } },
	{ 30720, { 0x4e, 0x24, 0x38, 0x01 } },
	{ 31744, { 0x4f, 0x24, 0x38, 0x01 } },
};

/* 2 lanes, 24 MHz xclk, 720 Mbit/s per lane, 143.9 MHz pixel clock */
static const struct cci_reg_sequence jxq03_2304x1296_regs[] = {
	{ CCI_REG8(0x48), 0x96 },
	{ CCI_REG8(0x48), 0x16 },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x14 },
	{ CCI_REG8(0x10), 0x3c },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x0d), 0xb0 },
	{ CCI_REG8(0x5f), 0x41 },
	{ CCI_REG8(0x60), 0x20 },
	{ CCI_REG8(0x58), 0x1a },
	{ CCI_REG8(0x57), 0x60 },
	{ CCI_REG8(0x20), 0x84 },
	{ CCI_REG8(0x21), 0x03 },
	{ CCI_REG8(0x22), 0x40 },
	{ CCI_REG8(0x23), 0x06 },
	{ CCI_REG8(0x24), 0x40 },
	{ CCI_REG8(0x25), 0x10 },
	{ CCI_REG8(0x26), 0x52 },
	{ CCI_REG8(0x27), 0x76 },
	{ CCI_REG8(0x28), 0x15 },
	{ CCI_REG8(0x29), 0x03 },
	{ CCI_REG8(0x2a), 0x70 },
	{ CCI_REG8(0x2b), 0x13 },
	{ CCI_REG8(0x2c), 0x00 },
	{ CCI_REG8(0x2d), 0x00 },
	{ CCI_REG8(0x2e), 0x4a },
	{ CCI_REG8(0x2f), 0x64 },
	{ CCI_REG8(0x41), 0x84 },
	{ CCI_REG8(0x42), 0x14 },
	{ CCI_REG8(0x47), 0x42 },
	{ CCI_REG8(0x76), 0x40 },
	{ CCI_REG8(0x77), 0x0b },
	{ CCI_REG8(0x80), 0x00 },
	{ CCI_REG8(0xaf), 0x22 },
	{ CCI_REG8(0xab), 0x00 },
	{ CCI_REG8(0x46), 0x00 },
	{ CCI_REG8(0x1d), 0x00 },
	{ CCI_REG8(0x1e), 0x04 },
	{ CCI_REG8(0x6c), 0x40 },
	{ CCI_REG8(0x6e), 0x2c },
	{ CCI_REG8(0x70), 0xd9 },
	{ CCI_REG8(0x71), 0xd0 },
	{ CCI_REG8(0x72), 0xd5 },
	{ CCI_REG8(0x73), 0x59 },
	{ CCI_REG8(0x74), 0x02 },
	{ CCI_REG8(0x78), 0x96 },
	{ CCI_REG8(0x89), 0x01 },
	{ CCI_REG8(0x6b), 0x20 },
	{ CCI_REG8(0x86), 0x40 },
	{ CCI_REG8(0x31), 0x0a },
	{ CCI_REG8(0x32), 0x21 },
	{ CCI_REG8(0x33), 0x5c },
	{ CCI_REG8(0x34), 0x44 },
	{ CCI_REG8(0x35), 0x40 },
	{ CCI_REG8(0x3a), 0xa0 },
	{ CCI_REG8(0x3b), 0x38 },
	{ CCI_REG8(0x3c), 0x50 },
	{ CCI_REG8(0x3d), 0x5b },
	{ CCI_REG8(0x3e), 0xff },
	{ CCI_REG8(0x3f), 0x56 },
	{ CCI_REG8(0x40), 0xff },
	{ CCI_REG8(0x56), 0xb2 },
	{ CCI_REG8(0x59), 0x50 },
	{ CCI_REG8(0x5a), 0x04 },
	{ CCI_REG8(0x85), 0x34 },
	{ CCI_REG8(0x8a), 0x04 },
	{ CCI_REG8(0x91), 0x08 },
	{ CCI_REG8(0xa9), 0x08 },
	{ CCI_REG8(0x9c), 0xe1 },
	{ CCI_REG8(0x5b), 0xa0 },
	{ CCI_REG8(0x5c), 0x80 },
	{ CCI_REG8(0x5d), 0xef },
	{ CCI_REG8(0x5e), 0x14 },
	{ CCI_REG8(0x64), 0xe0 },
	{ CCI_REG8(0x66), 0x04 },
	{ CCI_REG8(0x67), 0x77 },
	{ CCI_REG8(0x68), 0x00 },
	{ CCI_REG8(0x69), 0x41 },
	{ CCI_REG8(0x7a), 0xa0 },
	{ CCI_REG8(0x8f), 0x91 },
	{ CCI_REG8(0x9d), 0x70 },
	{ CCI_REG8(0xae), 0x30 },
	{ CCI_REG8(0x13), 0x81 },
	{ CCI_REG8(0x96), 0x04 },
	{ CCI_REG8(0x4a), 0x01 },
	{ CCI_REG8(0x7e), 0xc9 },
	{ CCI_REG8(0x50), 0x02 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0x7b), 0x4a },
	{ CCI_REG8(0x7c), 0x0f },
	{ CCI_REG8(0x7f), 0x57 },
	{ CCI_REG8(0x62), 0x21 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x8c), 0xff },
	{ CCI_REG8(0x8d), 0xc7 },
	{ CCI_REG8(0x8e), 0x00 },
	{ CCI_REG8(0x8b), 0x01 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0xbb), 0x11 },
	{ CCI_REG8(0x6a), 0x12 },
	{ CCI_REG8(0x65), 0x32 },
	{ CCI_REG8(0x82), 0x01 },
	{ CCI_REG8(0xa3), 0x20 },
	{ CCI_REG8(0xa0), 0x01 },
	{ CCI_REG8(0x81), 0x74 },
	{ CCI_REG8(0xa2), 0xff },
	{ CCI_REG8(0x19), 0x20 },
	{ CCI_REG8(0x48), 0x96 },
	{ CCI_REG8(0x48), 0x16 },
};

static const s64 jxq03_link_freqs[] = { JXQ03_LINK_FREQ };

static const char * const jxq03_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct jxq03 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(jxq03_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
};

static inline struct jxq03 *to_jxq03(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jxq03, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct jxq03_gain *jxq03_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(jxq03_gains) - 1;

	gain = clamp(gain, JXQ03_GAIN_UNITY, JXQ03_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (jxq03_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &jxq03_gains[lo];
}

static int jxq03_set_gain(struct jxq03 *jxq03, u32 gain)
{
	const struct jxq03_gain *g = jxq03_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(jxq03_gain_regs); i++)
		cci_write(jxq03->regmap, jxq03_gain_regs[i], g->val[i], &ret);

	return ret;
}

/*
 * Flipping moves the first line of the window by one, which keeps the Bayer
 * order: the mode bit and the window start go in through the register group
 * so that they take effect together
 */
static int jxq03_set_vflip(struct jxq03 *jxq03, bool on)
{
	u64 mode, group;
	int ret = 0;

	cci_read(jxq03->regmap, JXQ03_REG_MODE, &mode, &ret);
	mode = on ? mode | JXQ03_MODE_VFLIP : mode & ~JXQ03_MODE_VFLIP;
	cci_write(jxq03->regmap, JXQ03_REG_GRP_ADDR_L, 0x12, &ret);
	cci_write(jxq03->regmap, JXQ03_REG_GRP_DATA_L, mode, &ret);
	cci_write(jxq03->regmap, JXQ03_REG_GRP_ADDR_H, 0x28, &ret);
	cci_write(jxq03->regmap, JXQ03_REG_GRP_DATA_H, on ? 0x16 : 0x15, &ret);
	cci_read(jxq03->regmap, JXQ03_REG_GROUP, &group, &ret);
	cci_write(jxq03->regmap, JXQ03_REG_GROUP, group | JXQ03_GROUP_LATCH, &ret);

	return ret;
}

static int jxq03_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = jxq03_gain_floor(ctrl->val)->gain;

	return 0;
}

static int jxq03_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jxq03 *jxq03 = container_of(ctrl->handler, struct jxq03, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = JXQ03_HEIGHT + ctrl->val - JXQ03_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(jxq03->exposure,
					       jxq03->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, jxq03->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(jxq03->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(jxq03->regmap, JXQ03_REG_EXPOSURE,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = jxq03_set_gain(jxq03, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(jxq03->regmap, JXQ03_REG_VTS,
			  JXQ03_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_VFLIP:
		ret = jxq03_set_vflip(jxq03, ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(jxq03->dev);

	return ret;
}

static const struct v4l2_ctrl_ops jxq03_ctrl_ops = {
	.try_ctrl = jxq03_try_ctrl,
	.s_ctrl = jxq03_set_ctrl,
};

static int jxq03_init_controls(struct jxq03 *jxq03)
{
	struct v4l2_ctrl_handler *hdl = &jxq03->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   jxq03_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, JXQ03_PIXEL_RATE,
			  JXQ03_PIXEL_RATE, 1, JXQ03_PIXEL_RATE);

	jxq03->hblank = v4l2_ctrl_new_std(hdl, &jxq03_ctrl_ops,
					  V4L2_CID_HBLANK,
					   JXQ03_HTS - JXQ03_WIDTH,
					   JXQ03_HTS - JXQ03_WIDTH, 1,
					   JXQ03_HTS - JXQ03_WIDTH);
	if (jxq03->hblank)
		jxq03->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	jxq03->vblank = v4l2_ctrl_new_std(hdl, &jxq03_ctrl_ops,
					  V4L2_CID_VBLANK,
					   JXQ03_VTS_MIN - JXQ03_HEIGHT,
					   JXQ03_VTS_MAX - JXQ03_HEIGHT, 1,
					   JXQ03_VTS_DEF - JXQ03_HEIGHT);

	jxq03->exposure = v4l2_ctrl_new_std(hdl, &jxq03_ctrl_ops,
					    V4L2_CID_EXPOSURE,
					     JXQ03_EXPOSURE_MIN,
					     JXQ03_VTS_DEF -
					     JXQ03_EXPOSURE_MARGIN, 1,
					     JXQ03_VTS_DEF -
					     JXQ03_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &jxq03_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  JXQ03_GAIN_UNITY, JXQ03_GAIN_MAX, 1,
			  JXQ03_GAIN_UNITY);

	jxq03->vflip = v4l2_ctrl_new_std(hdl, &jxq03_ctrl_ops, V4L2_CID_VFLIP,
					 0, 1, 1, 0);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(jxq03->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &jxq03_ctrl_ops, &props);
	if (ret)
		goto err_free;

	jxq03->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int jxq03_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxq03 *jxq03 = to_jxq03(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(jxq03->supplies),
				    jxq03->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(jxq03->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(jxq03->supplies),
				       jxq03->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(jxq03->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(jxq03->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(jxq03->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(jxq03->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int jxq03_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxq03 *jxq03 = to_jxq03(sd);

	gpiod_set_value_cansleep(jxq03->reset_gpio, 1);
	gpiod_set_value_cansleep(jxq03->pwdn_gpio, 1);
	clk_disable_unprepare(jxq03->xclk);
	regulator_bulk_disable(ARRAY_SIZE(jxq03->supplies), jxq03->supplies);

	return 0;
}

static int jxq03_identify(struct jxq03 *jxq03)
{
	u64 id;
	int ret;

	ret = cci_read(jxq03->regmap, JXQ03_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(jxq03->dev, ret, "failed to read chip id\n");

	if (id != JXQ03_CHIP_ID)
		return dev_err_probe(jxq03->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int jxq03_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct jxq03 *jxq03 = to_jxq03(sd);
	int ret;

	ret = pm_runtime_resume_and_get(jxq03->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(jxq03->regmap, JXQ03_REG_MODE, JXQ03_MODE_RESET, NULL);
	if (ret)
		goto err_put;
	fsleep(5000);

	ret = cci_write(jxq03->regmap, JXQ03_REG_MODE, JXQ03_MODE_STANDBY, NULL);
	if (ret)
		goto err_put;

	ret = cci_multi_reg_write(jxq03->regmap, jxq03_2304x1296_regs,
				  ARRAY_SIZE(jxq03_2304x1296_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&jxq03->ctrls);
	if (ret)
		goto err_put;

	ret = cci_update_bits(jxq03->regmap, JXQ03_REG_MODE, JXQ03_MODE_STANDBY, 0, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(jxq03->dev);

	return ret;
}

static int jxq03_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct jxq03 *jxq03 = to_jxq03(sd);
	int ret;

	ret = cci_update_bits(jxq03->regmap, JXQ03_REG_MODE,
			      JXQ03_MODE_STANDBY, JXQ03_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(jxq03->dev);

	return ret;
}

static void jxq03_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = JXQ03_WIDTH;
	fmt->height = JXQ03_HEIGHT;
	fmt->code = JXQ03_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int jxq03_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	jxq03_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = JXQ03_WIDTH;
	crop->height = JXQ03_HEIGHT;

	return 0;
}

static int jxq03_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	jxq03_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int jxq03_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = JXQ03_MBUS_CODE;

	return 0;
}

static int jxq03_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != JXQ03_MBUS_CODE)
		return -EINVAL;

	fse->min_width = JXQ03_WIDTH;
	fse->max_width = JXQ03_WIDTH;
	fse->min_height = JXQ03_HEIGHT;
	fse->max_height = JXQ03_HEIGHT;

	return 0;
}

static int jxq03_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = JXQ03_WIDTH;
		sel->r.height = JXQ03_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops jxq03_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops jxq03_pad_ops = {
	.enum_mbus_code = jxq03_enum_mbus_code,
	.enum_frame_size = jxq03_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = jxq03_set_fmt,
	.get_selection = jxq03_get_selection,
	.enable_streams = jxq03_enable_streams,
	.disable_streams = jxq03_disable_streams,
};

static const struct v4l2_subdev_ops jxq03_subdev_ops = {
	.video = &jxq03_video_ops,
	.pad = &jxq03_pad_ops,
};

static const struct v4l2_subdev_internal_ops jxq03_internal_ops = {
	.init_state = jxq03_init_state,
};

static int jxq03_check_endpoint(struct jxq03 *jxq03)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(jxq03->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(jxq03->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(jxq03->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(jxq03->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != JXQ03_LINK_FREQ)
		ret = dev_err_probe(jxq03->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    JXQ03_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int jxq03_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jxq03 *jxq03;
	unsigned int i;
	int ret;

	jxq03 = devm_kzalloc(dev, sizeof(*jxq03), GFP_KERNEL);
	if (!jxq03)
		return -ENOMEM;

	jxq03->dev = dev;

	ret = jxq03_check_endpoint(jxq03);
	if (ret)
		return ret;

	jxq03->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(jxq03->regmap))
		return dev_err_probe(dev, PTR_ERR(jxq03->regmap),
				     "failed to init CCI\n");

	jxq03->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						      JXQ03_XCLK_FREQ);
	if (IS_ERR(jxq03->xclk))
		return dev_err_probe(dev, PTR_ERR(jxq03->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(jxq03_supply_names); i++)
		jxq03->supplies[i].supply = jxq03_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(jxq03->supplies),
				      jxq03->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	jxq03->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(jxq03->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(jxq03->reset_gpio),
				     "failed to get reset gpio\n");

	jxq03->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(jxq03->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(jxq03->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&jxq03->sd, client, &jxq03_subdev_ops);
	jxq03->sd.internal_ops = &jxq03_internal_ops;
	jxq03->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	jxq03->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	jxq03->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&jxq03->sd.entity, 1, &jxq03->pad);
	if (ret)
		return ret;

	ret = jxq03_init_controls(jxq03);
	if (ret)
		goto err_entity;

	jxq03->sd.state_lock = jxq03->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&jxq03->sd);
	if (ret)
		goto err_ctrls;

	ret = jxq03_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = jxq03_identify(jxq03);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&jxq03->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	jxq03_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&jxq03->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&jxq03->ctrls);
err_entity:
	media_entity_cleanup(&jxq03->sd.entity);

	return ret;
}

static void jxq03_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jxq03 *jxq03 = to_jxq03(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&jxq03->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jxq03_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(jxq03_pm_ops, jxq03_power_off,
				 jxq03_power_on, NULL);

static const struct of_device_id jxq03_of_match[] = {
	{ .compatible = "soi,jxq03" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jxq03_of_match);

static struct i2c_driver jxq03_driver = {
	.driver = {
		.name = "jxq03",
		.of_match_table = jxq03_of_match,
		.pm = pm_ptr(&jxq03_pm_ops),
	},
	.probe = jxq03_probe,
	.remove = jxq03_remove,
};
module_i2c_driver(jxq03_driver);

MODULE_DESCRIPTION("SOI JXQ03 image sensor driver");
MODULE_LICENSE("GPL");
