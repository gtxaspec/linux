// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the PixArt PS5260 1920x1080 RAW10 DVP image sensor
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

#define PS5260_REG_PAGE			CCI_REG8(0xef)
#define PS5260_REG_LATCH			CCI_REG8(0x09)
#define PS5260_REG_LPF			CCI_REG16(0x0a)
#define PS5260_REG_OFFNY			CCI_REG16(0x0c)
#define PS5260_REG_AGAIN			CCI_REG8(0x83)
#define PS5260_REG_CHIP_ID		CCI_REG16(0x00)
#define PS5260_CHIP_ID			0x5260
#define PS5260_REG_INT_NE		CCI_REG16(0x0e)
#define PS5260_REG_INT_NEP_H		CCI_REG8(0x10)
#define PS5260_REG_INT_NEP_L		CCI_REG8(0x12)
#define PS5260_REG_GAIN_MODE		CCI_REG8(0x18)
#define PS5260_NEPLS_LB			25
#define PS5260_NEPLS_UB			200
#define PS5260_NEPLS_SCALE		38
#define PS5260_NE_NEP_CONST		(0x868 + 0x19)
/* The gain switches to the low range below 4x and back above 6x */
#define PS5260_GAIN_LS_MODE		32
#define PS5260_GAIN_HS_MODE		40

#define PS5260_WIDTH			1920
#define PS5260_HEIGHT			1080
#define PS5260_MBUS_CODE			MEDIA_BUS_FMT_SBGGR10_1X10
#define PS5260_XCLK_FREQ			(24 * HZ_PER_MHZ)
#define PS5260_PIXEL_RATE		38002500
#define PS5260_HTS			2252
#define PS5260_VTS_MIN			1125
#define PS5260_VTS_DEF			1125
#define PS5260_VTS_MAX			0xffff
#define PS5260_EXPOSURE_MIN		2
#define PS5260_EXPOSURE_MARGIN		2

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain register is in sixteenths of an octave, from 1.0x to 32.0x.
 */
#define PS5260_GAIN_UNITY		1024
#define PS5260_GAIN_MAX			32766

static const u32 ps5260_gains[] = {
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

/* 1080p, 24 MHz xclk, 38.00 MHz pixel clock, 15 fps */
static const struct cci_reg_sequence ps5260_regs_0[] = {
	{ CCI_REG8(0xef), 0x00 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x13), 0x01 },
	{ CCI_REG8(0x16), 0xbc },
	{ CCI_REG8(0x38), 0x28 },
	{ CCI_REG8(0x3c), 0x02 },
	{ CCI_REG8(0x5f), 0x64 },
	{ CCI_REG8(0x61), 0xde },
	{ CCI_REG8(0x62), 0x14 },
	{ CCI_REG8(0x69), 0x10 },
	{ CCI_REG8(0x75), 0x0b },
	{ CCI_REG8(0x77), 0x06 },
	{ CCI_REG8(0x7e), 0x19 },
	{ CCI_REG8(0x85), 0x88 },
	{ CCI_REG8(0x9e), 0x00 },
	{ CCI_REG8(0xa0), 0x01 },
	{ CCI_REG8(0xa2), 0x09 },
	{ CCI_REG8(0xbe), 0x15 },
	{ CCI_REG8(0xbf), 0x80 },
	{ CCI_REG8(0xdf), 0x1e },
	{ CCI_REG8(0xe1), 0x05 },
	{ CCI_REG8(0xe2), 0x03 },
	{ CCI_REG8(0xe3), 0x20 },
	{ CCI_REG8(0xe4), 0x0f },
	{ CCI_REG8(0xe5), 0x07 },
	{ CCI_REG8(0xe6), 0x05 },
	{ CCI_REG8(0xf3), 0xb1 },
	{ CCI_REG8(0xf8), 0x5a },
	{ CCI_REG8(0xed), 0x01 },
	{ CCI_REG8(0xef), 0x01 },
	{ CCI_REG8(0x05), 0x01 },
	{ CCI_REG8(0x07), 0x01 },
	{ CCI_REG8(0x08), 0x46 },
	{ CCI_REG8(0x0a), 0x04 },
	{ CCI_REG8(0x0b), 0x64 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x0d), 0x03 },
	{ CCI_REG8(0x0e), 0x08 },
	{ CCI_REG8(0x0f), 0x68 },
	{ CCI_REG8(0x18), 0x01 },
	{ CCI_REG8(0x19), 0x23 },
	{ CCI_REG8(0x27), 0x08 },
	{ CCI_REG8(0x28), 0xcc },
	{ CCI_REG8(0x37), 0x90 },
	{ CCI_REG8(0x3a), 0xf0 },
	{ CCI_REG8(0x3b), 0x20 },
	{ CCI_REG8(0x40), 0xf0 },
	{ CCI_REG8(0x42), 0xd6 },
	{ CCI_REG8(0x43), 0x20 },
	{ CCI_REG8(0x5c), 0x1e },
	{ CCI_REG8(0x5d), 0x0a },
	{ CCI_REG8(0x5e), 0x32 },
	{ CCI_REG8(0x67), 0x11 },
	{ CCI_REG8(0x68), 0xf4 },
	{ CCI_REG8(0x69), 0xc2 },
	{ CCI_REG8(0x7a), 0x00 },
	{ CCI_REG8(0x7b), 0x98 },
	{ CCI_REG8(0x7c), 0x07 },
	{ CCI_REG8(0x7d), 0xa0 },
	{ CCI_REG8(0x83), 0x02 },
	{ CCI_REG8(0x8f), 0x00 },
	{ CCI_REG8(0x90), 0x01 },
	{ CCI_REG8(0x92), 0x80 },
	{ CCI_REG8(0xa3), 0x00 },
	{ CCI_REG8(0xa4), 0x0e },
	{ CCI_REG8(0xa5), 0x04 },
	{ CCI_REG8(0xa6), 0x38 },
	{ CCI_REG8(0xa7), 0x00 },
	{ CCI_REG8(0xa8), 0x00 },
	{ CCI_REG8(0xa9), 0x07 },
	{ CCI_REG8(0xaa), 0x80 },
	{ CCI_REG8(0xab), 0x04 },
	{ CCI_REG8(0xae), 0x28 },
	{ CCI_REG8(0xb0), 0x28 },
	{ CCI_REG8(0xb3), 0x0a },
	{ CCI_REG8(0xb6), 0x08 },
	{ CCI_REG8(0xb7), 0x68 },
	{ CCI_REG8(0xb8), 0x04 },
	{ CCI_REG8(0xb9), 0xe4 },
	{ CCI_REG8(0xbe), 0x00 },
	{ CCI_REG8(0xbf), 0x00 },
	{ CCI_REG8(0xc0), 0x00 },
	{ CCI_REG8(0xc1), 0x00 },
	{ CCI_REG8(0xc4), 0x60 },
	{ CCI_REG8(0xc6), 0x60 },
	{ CCI_REG8(0xc7), 0x0a },
	{ CCI_REG8(0xc8), 0xc8 },
	{ CCI_REG8(0xc9), 0x35 },
	{ CCI_REG8(0xce), 0x6c },
	{ CCI_REG8(0xcf), 0x82 },
	{ CCI_REG8(0xd0), 0x02 },
	{ CCI_REG8(0xd1), 0x60 },
	{ CCI_REG8(0xd5), 0x49 },
	{ CCI_REG8(0xd7), 0x0a },
	{ CCI_REG8(0xd8), 0xe8 },
	{ CCI_REG8(0xda), 0xc0 },
	{ CCI_REG8(0xdd), 0x42 },
	{ CCI_REG8(0xde), 0x43 },
	{ CCI_REG8(0xe2), 0x9a },
	{ CCI_REG8(0xe4), 0x00 },
	{ CCI_REG8(0xf0), 0x7c },
	{ CCI_REG8(0xf1), 0x16 },
	{ CCI_REG8(0xf2), 0x24 },
	{ CCI_REG8(0xf3), 0x0c },
	{ CCI_REG8(0xf4), 0x01 },
	{ CCI_REG8(0xf5), 0x19 },
	{ CCI_REG8(0xf6), 0x16 },
	{ CCI_REG8(0xf7), 0x00 },
	{ CCI_REG8(0xf8), 0x48 },
	{ CCI_REG8(0xf9), 0x05 },
	{ CCI_REG8(0xfa), 0x55 },
	{ CCI_REG8(0x09), 0x01 },
	{ CCI_REG8(0xef), 0x02 },
	{ CCI_REG8(0x2e), 0x0c },
	{ CCI_REG8(0x33), 0x8c },
	{ CCI_REG8(0x3c), 0xc8 },
	{ CCI_REG8(0x4e), 0x02 },
	{ CCI_REG8(0xb0), 0x81 },
	{ CCI_REG8(0xed), 0x01 },
	{ CCI_REG8(0xef), 0x05 },
	{ CCI_REG8(0x0f), 0x00 },
	{ CCI_REG8(0x43), 0x01 },
	{ CCI_REG8(0x44), 0x00 },
	{ CCI_REG8(0xed), 0x01 },
	{ CCI_REG8(0xef), 0x06 },
	{ CCI_REG8(0x00), 0x0c },
	{ CCI_REG8(0x02), 0x13 },
	{ CCI_REG8(0x06), 0x02 },
	{ CCI_REG8(0x07), 0x02 },
	{ CCI_REG8(0x08), 0x02 },
	{ CCI_REG8(0x09), 0x02 },
	{ CCI_REG8(0x0f), 0x12 },
	{ CCI_REG8(0x10), 0x6c },
	{ CCI_REG8(0x11), 0x12 },
	{ CCI_REG8(0x12), 0x6c },
	{ CCI_REG8(0x18), 0x26 },
	{ CCI_REG8(0x1a), 0x26 },
	{ CCI_REG8(0x28), 0x00 },
	{ CCI_REG8(0x2d), 0x00 },
	{ CCI_REG8(0x2e), 0x6c },
	{ CCI_REG8(0x2f), 0x6c },
	{ CCI_REG8(0x4a), 0x26 },
	{ CCI_REG8(0x4b), 0x26 },
	{ CCI_REG8(0x9e), 0x80 },
	{ CCI_REG8(0xdf), 0x04 },
	{ CCI_REG8(0xed), 0x01 },
	{ CCI_REG8(0xef), 0x00 },
	{ CCI_REG8(0x11), 0x00 },
	{ CCI_REG8(0xed), 0x01 },
};

static const struct cci_reg_sequence ps5260_regs_1[] = {
	{ CCI_REG8(0xef), 0x01 },
	{ CCI_REG8(0x02), 0xfb },
};

static const char * const ps5260_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct ps5260 {
	struct device *dev;
	u32 vts;
	bool low_range;

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ps5260_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct ps5260 *to_ps5260(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ps5260, sd);
}

/* The register (index) of the largest gain step not above a Q10 request */
static unsigned int ps5260_gain_reg(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(ps5260_gains) - 1;

	gain = clamp(gain, PS5260_GAIN_UNITY, PS5260_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (ps5260_gains[mid] <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return lo;
}

/* The page 1 registers take effect when the latch is written */
static int ps5260_latch(struct ps5260 *ps5260)
{
	return cci_write(ps5260->regmap, PS5260_REG_LATCH, 1, NULL);
}

static int ps5260_set_gain(struct ps5260 *ps5260, u32 gain)
{
	unsigned int reg = ps5260_gain_reg(gain);
	int ret = 0;

	/* The range switch has a hysteresis: 4x down, 6x up */
	if (reg > PS5260_GAIN_HS_MODE)
		ps5260->low_range = false;
	else if (reg < PS5260_GAIN_LS_MODE)
		ps5260->low_range = true;
	if (!ps5260->low_range)
		reg -= 16;

	cci_write(ps5260->regmap, PS5260_REG_PAGE, 1, &ret);
	cci_write(ps5260->regmap, PS5260_REG_GAIN_MODE, ps5260->low_range, &ret);
	cci_write(ps5260->regmap, PS5260_REG_AGAIN, reg & 0xff, &ret);
	if (ret)
		return ret;

	return ps5260_latch(ps5260);
}

static int ps5260_set_exposure(struct ps5260 *ps5260, u32 exposure)
{
	u32 off = ps5260->vts - exposure - 1;
	u32 nep = PS5260_NEPLS_LB + ((off * PS5260_NEPLS_SCALE) >> 8);
	int ret = 0;

	nep = clamp(nep, PS5260_NEPLS_LB, PS5260_NEPLS_UB);

	cci_write(ps5260->regmap, PS5260_REG_PAGE, 1, &ret);
	cci_write(ps5260->regmap, PS5260_REG_OFFNY, off, &ret);
	cci_write(ps5260->regmap, PS5260_REG_INT_NE, PS5260_NE_NEP_CONST - nep, &ret);
	cci_write(ps5260->regmap, PS5260_REG_INT_NEP_H, (nep >> 8) << 2, &ret);
	cci_write(ps5260->regmap, PS5260_REG_INT_NEP_L, nep & 0xff, &ret);
	if (ret)
		return ret;

	return ps5260_latch(ps5260);
}

static int ps5260_set_vts(struct ps5260 *ps5260, u32 vts)
{
	int ret = 0;

	ps5260->vts = vts;
	cci_write(ps5260->regmap, PS5260_REG_PAGE, 1, &ret);
	cci_write(ps5260->regmap, PS5260_REG_LPF, vts - 1, &ret);
	if (ret)
		return ret;
	ret = ps5260_latch(ps5260);
	if (ret)
		return ret;

	/* The exposure counts from the end of the frame: keep its length */
	return ps5260_set_exposure(ps5260, ps5260->exposure->val);
}

static int ps5260_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = ps5260_gains[ps5260_gain_reg(ctrl->val)];

	return 0;
}

static int ps5260_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ps5260 *ps5260 = container_of(ctrl->handler, struct ps5260, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = PS5260_HEIGHT + ctrl->val - PS5260_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(ps5260->exposure,
					       ps5260->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, ps5260->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(ps5260->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = ps5260_set_exposure(ps5260, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = ps5260_set_gain(ps5260, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = ps5260_set_vts(ps5260, PS5260_HEIGHT + ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(ps5260->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ps5260_ctrl_ops = {
	.try_ctrl = ps5260_try_ctrl,
	.s_ctrl = ps5260_set_ctrl,
};

static int ps5260_init_controls(struct ps5260 *ps5260)
{
	struct v4l2_ctrl_handler *hdl = &ps5260->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, PS5260_PIXEL_RATE,
			  PS5260_PIXEL_RATE, 1, PS5260_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &ps5260_ctrl_ops, V4L2_CID_HBLANK,
				 PS5260_HTS - PS5260_WIDTH,
				 PS5260_HTS - PS5260_WIDTH, 1,
				 PS5260_HTS - PS5260_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ps5260->vblank = v4l2_ctrl_new_std(hdl, &ps5260_ctrl_ops, V4L2_CID_VBLANK,
					   PS5260_VTS_MIN - PS5260_HEIGHT,
					  PS5260_VTS_MAX - PS5260_HEIGHT, 1,
					  PS5260_VTS_DEF - PS5260_HEIGHT);

	ps5260->exposure = v4l2_ctrl_new_std(hdl, &ps5260_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					    PS5260_EXPOSURE_MIN,
					    PS5260_VTS_DEF - PS5260_EXPOSURE_MARGIN,
					    1,
					    PS5260_VTS_DEF - PS5260_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &ps5260_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  PS5260_GAIN_UNITY, PS5260_GAIN_MAX, 1, PS5260_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(ps5260->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &ps5260_ctrl_ops, &props);
	if (ret)
		goto err_free;

	ps5260->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int ps5260_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ps5260 *ps5260 = to_ps5260(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ps5260->supplies),
				    ps5260->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ps5260->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(ps5260->supplies),
				       ps5260->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(ps5260->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(ps5260->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(ps5260->reset_gpio, 1);
	fsleep(40000);
	gpiod_set_value_cansleep(ps5260->reset_gpio, 0);
	fsleep(100000);

	return 0;
}

static int ps5260_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ps5260 *ps5260 = to_ps5260(sd);

	gpiod_set_value_cansleep(ps5260->reset_gpio, 1);
	gpiod_set_value_cansleep(ps5260->pwdn_gpio, 1);
	clk_disable_unprepare(ps5260->xclk);
	regulator_bulk_disable(ARRAY_SIZE(ps5260->supplies), ps5260->supplies);

	return 0;
}

static int ps5260_identify(struct ps5260 *ps5260)
{
	u64 id;
	int ret = 0;

	cci_write(ps5260->regmap, PS5260_REG_PAGE, 0, &ret);
	cci_read(ps5260->regmap, PS5260_REG_CHIP_ID, &id, &ret);
	if (ret)
		return dev_err_probe(ps5260->dev, ret, "failed to read chip id\n");

	if (id != PS5260_CHIP_ID)
		return dev_err_probe(ps5260->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

/*
 * The vendor driver has no stream on/off sequence: the sensor outputs from
 * the end of the register table until it is powered off.
 */
static int ps5260_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct ps5260 *ps5260 = to_ps5260(sd);
	int ret;

	ret = pm_runtime_resume_and_get(ps5260->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(ps5260->regmap, ps5260_regs_0,
				  ARRAY_SIZE(ps5260_regs_0), NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(ps5260->regmap, ps5260_regs_1,
				  ARRAY_SIZE(ps5260_regs_1), NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = __v4l2_ctrl_handler_setup(&ps5260->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(ps5260->dev);

	return ret;
}

static int ps5260_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct ps5260 *ps5260 = to_ps5260(sd);

	pm_runtime_put_autosuspend(ps5260->dev);

	return 0;
}

static void ps5260_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = PS5260_WIDTH;
	fmt->height = PS5260_HEIGHT;
	fmt->code = PS5260_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ps5260_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	ps5260_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = PS5260_WIDTH;
	crop->height = PS5260_HEIGHT;

	return 0;
}

static int ps5260_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	ps5260_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int ps5260_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = PS5260_MBUS_CODE;

	return 0;
}

static int ps5260_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != PS5260_MBUS_CODE)
		return -EINVAL;

	fse->min_width = PS5260_WIDTH;
	fse->max_width = PS5260_WIDTH;
	fse->min_height = PS5260_HEIGHT;
	fse->max_height = PS5260_HEIGHT;

	return 0;
}

static int ps5260_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = PS5260_WIDTH;
		sel->r.height = PS5260_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops ps5260_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ps5260_pad_ops = {
	.enum_mbus_code = ps5260_enum_mbus_code,
	.enum_frame_size = ps5260_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ps5260_set_fmt,
	.get_selection = ps5260_get_selection,
	.enable_streams = ps5260_enable_streams,
	.disable_streams = ps5260_disable_streams,
};

static const struct v4l2_subdev_ops ps5260_subdev_ops = {
	.video = &ps5260_video_ops,
	.pad = &ps5260_pad_ops,
};

static const struct v4l2_subdev_internal_ops ps5260_internal_ops = {
	.init_state = ps5260_init_state,
};

static int ps5260_check_endpoint(struct ps5260 *ps5260)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(ps5260->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(ps5260->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(ps5260->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(ps5260->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int ps5260_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ps5260 *ps5260;
	unsigned int i;
	int ret;

	ps5260 = devm_kzalloc(dev, sizeof(*ps5260), GFP_KERNEL);
	if (!ps5260)
		return -ENOMEM;

	ps5260->dev = dev;
	ps5260->vts = PS5260_VTS_DEF;

	ret = ps5260_check_endpoint(ps5260);
	if (ret)
		return ret;

	ps5260->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(ps5260->regmap))
		return dev_err_probe(dev, PTR_ERR(ps5260->regmap),
				     "failed to init CCI\n");

	ps5260->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       PS5260_XCLK_FREQ);
	if (IS_ERR(ps5260->xclk))
		return dev_err_probe(dev, PTR_ERR(ps5260->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(ps5260_supply_names); i++)
		ps5260->supplies[i].supply = ps5260_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ps5260->supplies),
				      ps5260->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ps5260->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ps5260->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ps5260->reset_gpio),
				     "failed to get reset gpio\n");

	ps5260->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(ps5260->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(ps5260->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&ps5260->sd, client, &ps5260_subdev_ops);
	ps5260->sd.internal_ops = &ps5260_internal_ops;
	ps5260->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ps5260->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ps5260->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ps5260->sd.entity, 1, &ps5260->pad);
	if (ret)
		return ret;

	ret = ps5260_init_controls(ps5260);
	if (ret)
		goto err_entity;

	ps5260->sd.state_lock = ps5260->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&ps5260->sd);
	if (ret)
		goto err_ctrls;

	ret = ps5260_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = ps5260_identify(ps5260);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&ps5260->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	ps5260_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&ps5260->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&ps5260->ctrls);
err_entity:
	media_entity_cleanup(&ps5260->sd.entity);

	return ret;
}

static void ps5260_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ps5260 *ps5260 = to_ps5260(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ps5260->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ps5260_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ps5260_pm_ops, ps5260_power_off,
				 ps5260_power_on, NULL);

static const struct of_device_id ps5260_of_match[] = {
	{ .compatible = "pixart,ps5260" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ps5260_of_match);

static struct i2c_driver ps5260_driver = {
	.driver = {
		.name = "ps5260",
		.of_match_table = ps5260_of_match,
		.pm = pm_ptr(&ps5260_pm_ops),
	},
	.probe = ps5260_probe,
	.remove = ps5260_remove,
};
module_i2c_driver(ps5260_driver);

MODULE_DESCRIPTION("SOI PS5260 image sensor driver");
MODULE_LICENSE("GPL");
