// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the OmniVision OV2735B 1920x1080 RAW10 DVP image sensor
 *
 * This is the parallel-output register set of the sensor vendor's driver
 * (the mainline ov2735 driver is the MIPI CSI-2 variant of the chip). The
 * register sequence and the analogue gain steps are the vendor's. Analogue
 * gain is exposed in linear Q10 units (1024 = 1.0x) and the driver rounds a
 * request down to the nearest step the sensor has, so a consumer reads back
 * the gain the sensor really has.
 *
 * Copyright 2026 gtxaspec
 */

#include <linux/array_size.h>
#include <linux/bitops.h>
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

/* Registers sit behind a page register */
#define OV2735B_REG_PAGE		CCI_REG8(0xfd)
#define OV2735B_REG_CHIP_ID_H		CCI_REG8(0x02)	/* page 0 */
#define OV2735B_REG_CHIP_ID_L		CCI_REG8(0x03)
#define OV2735B_REG_FRAME_SYNC		CCI_REG8(0x01)	/* page 1: latch the writes below */
#define OV2735B_FRAME_SYNC_APPLY	0x01
#define OV2735B_REG_EXPOSURE_H		CCI_REG8(0x03)
#define OV2735B_REG_EXPOSURE_L		CCI_REG8(0x04)
#define OV2735B_REG_FRAME_EXP_SEP	CCI_REG8(0x0d)
#define OV2735B_FRAME_EXP_SEP_EN	0x10
#define OV2735B_REG_VTS_H		CCI_REG8(0x0e)
#define OV2735B_REG_VTS_L		CCI_REG8(0x0f)
#define OV2735B_REG_AGAIN		CCI_REG8(0x24)
#define OV2735B_REG_FLIP		CCI_REG8(0x3f)
#define OV2735B_FLIP_VFLIP		BIT(1)
#define OV2735B_CHIP_ID			0x2735
#define OV2735B_REG_OUTPUT_A		CCI_REG8(0x36)	/* page 0: output on/off */
#define OV2735B_REG_OUTPUT_B		CCI_REG8(0x37)
#define OV2735B_OUTPUT_ON		0x00
#define OV2735B_OUTPUT_OFF		0x01

#define OV2735B_WIDTH			1920
#define OV2735B_HEIGHT			1080
#define OV2735B_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define OV2735B_MBUS_CODE_FLIPPED	MEDIA_BUS_FMT_SGRBG10_1X10
#define OV2735B_XCLK_FREQ		(24 * HZ_PER_MHZ)
#define OV2735B_PIXEL_RATE		(84 * HZ_PER_MHZ)
#define OV2735B_HTS			2106
#define OV2735B_VTS_MIN			1329	/* 30 fps */
#define OV2735B_VTS_DEF			1595
#define OV2735B_VTS_MAX			0xffff
#define OV2735B_EXPOSURE_MIN		4
#define OV2735B_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain register is the gain in sixteenths; the sensor takes every code
 * up to 2x, every second one up to 4x, every fourth up to 8x and every
 * eighth above, so 64 steps up to 15.5x.
 */
#define OV2735B_GAIN_UNITY		1024
#define OV2735B_GAIN_PER_CODE		(OV2735B_GAIN_UNITY / 16)

static const u8 ov2735b_gain_codes[] = {
	0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
	0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f,
	0x20, 0x22, 0x24, 0x26, 0x28, 0x2a, 0x2c, 0x2e,
	0x30, 0x32, 0x34, 0x36, 0x38, 0x3a, 0x3c, 0x3e,
	0x40, 0x44, 0x48, 0x4c, 0x50, 0x54, 0x58, 0x5c,
	0x60, 0x64, 0x68, 0x6c, 0x70, 0x74, 0x78, 0x7c,
	0x80, 0x88, 0x90, 0x98, 0xa0, 0xa8, 0xb0, 0xb8,
	0xc0, 0xc8, 0xd0, 0xd8, 0xe0, 0xe8, 0xf0, 0xf8,
};

/* 1080p, 24 MHz xclk, 84 MHz pixel clock, 25 fps, after the page 0 select */
static const struct cci_reg_sequence ov2735b_1080p_regs[] = {
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x2f), 0x10 },
	{ CCI_REG8(0x34), 0x00 },
	{ CCI_REG8(0x30), 0x15 },
	{ CCI_REG8(0x33), 0x01 },
	{ CCI_REG8(0x35), 0x20 },
	{ CCI_REG8(0x1d), 0xa5 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x0d), 0x00 },
	{ CCI_REG8(0x30), 0x00 },
	{ CCI_REG8(0x03), 0x01 },
	{ CCI_REG8(0x04), 0x8f },
	{ CCI_REG8(0x01), 0x01 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0x20 },
	{ CCI_REG8(0x06), 0x0a },
	{ CCI_REG8(0x24), 0x10 },
	{ CCI_REG8(0x01), 0x01 },
	{ CCI_REG8(0xfb), 0x73 },
	{ CCI_REG8(0x01), 0x01 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x1a), 0x6b },
	{ CCI_REG8(0x1c), 0xea },
	{ CCI_REG8(0x16), 0x0c },
	{ CCI_REG8(0x21), 0x00 },
	{ CCI_REG8(0x11), 0x63 },
	{ CCI_REG8(0x19), 0xc3 },
	{ CCI_REG8(0x26), 0xda },
	{ CCI_REG8(0x29), 0x01 },
	{ CCI_REG8(0x33), 0x6f },
	{ CCI_REG8(0x2a), 0xd2 },
	{ CCI_REG8(0x2c), 0x40 },
	{ CCI_REG8(0xd0), 0x02 },
	{ CCI_REG8(0xd1), 0x01 },
	{ CCI_REG8(0xd2), 0x20 },
	{ CCI_REG8(0xd3), 0x04 },
	{ CCI_REG8(0xd4), 0x2a },
	{ CCI_REG8(0x50), 0x00 },
	{ CCI_REG8(0x51), 0x2c },
	{ CCI_REG8(0x52), 0x29 },
	{ CCI_REG8(0x53), 0x00 },
	{ CCI_REG8(0x55), 0x44 },
	{ CCI_REG8(0x58), 0x29 },
	{ CCI_REG8(0x5a), 0x00 },
	{ CCI_REG8(0x5b), 0x00 },
	{ CCI_REG8(0x5d), 0x00 },
	{ CCI_REG8(0x64), 0x2f },
	{ CCI_REG8(0x66), 0x62 },
	{ CCI_REG8(0x68), 0x5b },
	{ CCI_REG8(0x75), 0x46 },
	{ CCI_REG8(0x76), 0xf0 },
	{ CCI_REG8(0x77), 0x4f },
	{ CCI_REG8(0x78), 0xef },
	{ CCI_REG8(0x72), 0xcf },
	{ CCI_REG8(0x73), 0x36 },
	{ CCI_REG8(0x7d), 0x0d },
	{ CCI_REG8(0x7e), 0x0d },
	{ CCI_REG8(0x8a), 0x77 },
	{ CCI_REG8(0x8b), 0x77 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0xb1), 0x82 },
	{ CCI_REG8(0xb3), 0x0b },
	{ CCI_REG8(0xb4), 0x14 },
	{ CCI_REG8(0x9d), 0x40 },
	{ CCI_REG8(0xa1), 0x05 },
	{ CCI_REG8(0x94), 0x44 },
	{ CCI_REG8(0x95), 0x33 },
	{ CCI_REG8(0x96), 0x1f },
	{ CCI_REG8(0x98), 0x45 },
	{ CCI_REG8(0x9c), 0x10 },
	{ CCI_REG8(0xb5), 0x70 },
	{ CCI_REG8(0xa0), 0x00 },
	{ CCI_REG8(0x25), 0xe0 },
	{ CCI_REG8(0x20), 0x7b },
	{ CCI_REG8(0x8f), 0x88 },
	{ CCI_REG8(0x91), 0x40 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0xfd), 0x02 },
	{ CCI_REG8(0x5e), 0x03 },
	{ CCI_REG8(0xfd), 0x02 },
	{ CCI_REG8(0x60), 0xf0 },
	{ CCI_REG8(0xa1), 0x04 },
	{ CCI_REG8(0xa3), 0x40 },
	{ CCI_REG8(0xa5), 0x02 },
	{ CCI_REG8(0xa7), 0xc4 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x86), 0x77 },
	{ CCI_REG8(0x89), 0x77 },
	{ CCI_REG8(0x87), 0x74 },
	{ CCI_REG8(0x88), 0x74 },
	{ CCI_REG8(0xfc), 0xe0 },
	{ CCI_REG8(0xfe), 0xe0 },
	{ CCI_REG8(0xf0), 0x40 },
	{ CCI_REG8(0xf1), 0x40 },
	{ CCI_REG8(0xf2), 0x40 },
	{ CCI_REG8(0xf3), 0x40 },
	{ CCI_REG8(0xfd), 0x02 },
	{ CCI_REG8(0x36), 0x08 },
	{ CCI_REG8(0xa0), 0x00 },
	{ CCI_REG8(0xa1), 0x08 },
	{ CCI_REG8(0xa2), 0x04 },
	{ CCI_REG8(0xa3), 0x38 },
	{ CCI_REG8(0xa4), 0x00 },
	{ CCI_REG8(0xa5), 0x04 },
	{ CCI_REG8(0xa6), 0x03 },
	{ CCI_REG8(0xa7), 0xc0 },
	{ CCI_REG8(0xfd), 0x03 },
	{ CCI_REG8(0xc0), 0x01 },
	{ CCI_REG8(0xfd), 0x04 },
	{ CCI_REG8(0x22), 0x14 },
	{ CCI_REG8(0x23), 0x14 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x06), 0xe0 },
	{ CCI_REG8(0x01), 0x01 },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x1b), 0x00 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x0d), 0x10 },
	{ CCI_REG8(0x0e), 0x06 },
	{ CCI_REG8(0x0f), 0x3b },
	{ CCI_REG8(0x01), 0x01 },
};

static const char * const ov2735b_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct ov2735b {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov2735b_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
};

static inline struct ov2735b *to_ov2735b(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov2735b, sd);
}

/* The register code of the largest gain step not above a Q10 request */
static u8 ov2735b_gain_code(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(ov2735b_gain_codes) - 1; i > 0; i--)
		if (ov2735b_gain_codes[i] * OV2735B_GAIN_PER_CODE <= gain)
			break;

	return ov2735b_gain_codes[i];
}

static int ov2735b_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = ov2735b_gain_code(ctrl->val) * OV2735B_GAIN_PER_CODE;

	return 0;
}

static int ov2735b_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov2735b *ov2735b = container_of(ctrl->handler, struct ov2735b, ctrls);
	u64 val;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = OV2735B_HEIGHT + ctrl->val - OV2735B_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(ov2735b->exposure,
					       ov2735b->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, ov2735b->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(ov2735b->dev))
		return 0;

	cci_write(ov2735b->regmap, OV2735B_REG_PAGE, 1, &ret);

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(ov2735b->regmap, OV2735B_REG_EXPOSURE_L, ctrl->val & 0xff, &ret);
		cci_write(ov2735b->regmap, OV2735B_REG_EXPOSURE_H, ctrl->val >> 8, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(ov2735b->regmap, OV2735B_REG_AGAIN,
			  ov2735b_gain_code(ctrl->val), &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(ov2735b->regmap, OV2735B_REG_FRAME_EXP_SEP,
			  OV2735B_FRAME_EXP_SEP_EN, &ret);
		cci_write(ov2735b->regmap, OV2735B_REG_VTS_H,
			  (OV2735B_HEIGHT + ctrl->val) >> 8, &ret);
		cci_write(ov2735b->regmap, OV2735B_REG_VTS_L,
			  (OV2735B_HEIGHT + ctrl->val) & 0xff, &ret);
		break;
	case V4L2_CID_VFLIP:
		cci_read(ov2735b->regmap, OV2735B_REG_FLIP, &val, &ret);
		cci_write(ov2735b->regmap, OV2735B_REG_FLIP,
			  ctrl->val ? val | OV2735B_FLIP_VFLIP : val & ~OV2735B_FLIP_VFLIP,
			  &ret);
		break;
	default:
		goto out;
	}
	cci_write(ov2735b->regmap, OV2735B_REG_FRAME_SYNC, OV2735B_FRAME_SYNC_APPLY, &ret);

out:
	pm_runtime_put(ov2735b->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov2735b_ctrl_ops = {
	.try_ctrl = ov2735b_try_ctrl,
	.s_ctrl = ov2735b_set_ctrl,
};

static int ov2735b_init_controls(struct ov2735b *ov2735b)
{
	struct v4l2_ctrl_handler *hdl = &ov2735b->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, OV2735B_PIXEL_RATE,
			  OV2735B_PIXEL_RATE, 1, OV2735B_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &ov2735b_ctrl_ops, V4L2_CID_HBLANK,
				 OV2735B_HTS - OV2735B_WIDTH,
				 OV2735B_HTS - OV2735B_WIDTH, 1,
				 OV2735B_HTS - OV2735B_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov2735b->vblank = v4l2_ctrl_new_std(hdl, &ov2735b_ctrl_ops, V4L2_CID_VBLANK,
					    OV2735B_VTS_MIN - OV2735B_HEIGHT,
					    OV2735B_VTS_MAX - OV2735B_HEIGHT, 1,
					    OV2735B_VTS_DEF - OV2735B_HEIGHT);

	ov2735b->exposure = v4l2_ctrl_new_std(hdl, &ov2735b_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      OV2735B_EXPOSURE_MIN,
					      OV2735B_VTS_DEF - OV2735B_EXPOSURE_MARGIN,
					      1,
					      OV2735B_VTS_DEF - OV2735B_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &ov2735b_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV2735B_GAIN_UNITY,
			  ov2735b_gain_codes[ARRAY_SIZE(ov2735b_gain_codes) - 1] *
			  OV2735B_GAIN_PER_CODE, 1, OV2735B_GAIN_UNITY);

	/* Flipping changes the Bayer order, which get_fmt reports */
	ov2735b->vflip = v4l2_ctrl_new_std(hdl, &ov2735b_ctrl_ops, V4L2_CID_VFLIP,
					   0, 1, 1, 0);
	if (ov2735b->vflip)
		ov2735b->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(ov2735b->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &ov2735b_ctrl_ops, &props);
	if (ret)
		goto err_free;

	ov2735b->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int ov2735b_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov2735b *ov2735b = to_ov2735b(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ov2735b->supplies),
				    ov2735b->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ov2735b->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(ov2735b->supplies),
				       ov2735b->supplies);
		return ret;
	}

	/* Same pulses as the vendor driver: power down, then reset */
	gpiod_set_value_cansleep(ov2735b->pwdn_gpio, 1);
	fsleep(50000);
	gpiod_set_value_cansleep(ov2735b->pwdn_gpio, 0);
	fsleep(10000);

	gpiod_set_value_cansleep(ov2735b->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(ov2735b->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(ov2735b->reset_gpio, 0);
	fsleep(30000);

	return 0;
}

static int ov2735b_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov2735b *ov2735b = to_ov2735b(sd);

	gpiod_set_value_cansleep(ov2735b->reset_gpio, 1);
	gpiod_set_value_cansleep(ov2735b->pwdn_gpio, 1);
	clk_disable_unprepare(ov2735b->xclk);
	regulator_bulk_disable(ARRAY_SIZE(ov2735b->supplies), ov2735b->supplies);

	return 0;
}

static int ov2735b_identify(struct ov2735b *ov2735b)
{
	u64 hi, lo;
	int ret = 0;

	cci_write(ov2735b->regmap, OV2735B_REG_PAGE, 0, &ret);
	cci_read(ov2735b->regmap, OV2735B_REG_CHIP_ID_H, &hi, &ret);
	cci_read(ov2735b->regmap, OV2735B_REG_CHIP_ID_L, &lo, &ret);
	if (ret)
		return dev_err_probe(ov2735b->dev, ret, "failed to read chip id\n");

	if ((hi << 8 | lo) != OV2735B_CHIP_ID)
		return dev_err_probe(ov2735b->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", hi << 8 | lo);

	return 0;
}

static int ov2735b_set_output(struct ov2735b *ov2735b, u32 val)
{
	int ret = 0;

	cci_write(ov2735b->regmap, OV2735B_REG_PAGE, 0, &ret);
	cci_write(ov2735b->regmap, OV2735B_REG_OUTPUT_A, val, &ret);
	cci_write(ov2735b->regmap, OV2735B_REG_OUTPUT_B, val, &ret);

	return ret;
}

static int ov2735b_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov2735b *ov2735b = to_ov2735b(sd);
	int ret;

	ret = pm_runtime_resume_and_get(ov2735b->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(ov2735b->regmap, OV2735B_REG_PAGE, 0, NULL);
	if (ret)
		goto err_put;

	fsleep(5000);

	ret = cci_multi_reg_write(ov2735b->regmap, ov2735b_1080p_regs,
				  ARRAY_SIZE(ov2735b_1080p_regs), NULL);
	if (ret)
		goto err_put;

	ret = ov2735b_set_output(ov2735b, OV2735B_OUTPUT_ON);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&ov2735b->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(ov2735b->dev);

	return ret;
}

static int ov2735b_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov2735b *ov2735b = to_ov2735b(sd);
	int ret;

	ret = ov2735b_set_output(ov2735b, OV2735B_OUTPUT_OFF);
	pm_runtime_put_autosuspend(ov2735b->dev);

	return ret;
}

static void ov2735b_fill_format(struct v4l2_mbus_framefmt *fmt, bool vflip)
{
	fmt->width = OV2735B_WIDTH;
	fmt->height = OV2735B_HEIGHT;
	fmt->code = vflip ? OV2735B_MBUS_CODE_FLIPPED : OV2735B_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov2735b_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	ov2735b_fill_format(v4l2_subdev_state_get_format(state, 0), false);
	crop->left = 0;
	crop->top = 0;
	crop->width = OV2735B_WIDTH;
	crop->height = OV2735B_HEIGHT;

	return 0;
}

static int ov2735b_get_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	struct ov2735b *ov2735b = to_ov2735b(sd);

	/* the state lock is the control lock: read the control without it */
	ov2735b_fill_format(&fmt->format, ov2735b->vflip->cur.val);

	return 0;
}

static int ov2735b_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	return ov2735b_get_fmt(sd, state, fmt);
}

static int ov2735b_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = OV2735B_MBUS_CODE;

	return 0;
}

static int ov2735b_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != OV2735B_MBUS_CODE)
		return -EINVAL;

	fse->min_width = OV2735B_WIDTH;
	fse->max_width = OV2735B_WIDTH;
	fse->min_height = OV2735B_HEIGHT;
	fse->max_height = OV2735B_HEIGHT;

	return 0;
}

static int ov2735b_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = OV2735B_WIDTH;
		sel->r.height = OV2735B_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops ov2735b_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov2735b_pad_ops = {
	.enum_mbus_code = ov2735b_enum_mbus_code,
	.enum_frame_size = ov2735b_enum_frame_size,
	.get_fmt = ov2735b_get_fmt,
	.set_fmt = ov2735b_set_fmt,
	.get_selection = ov2735b_get_selection,
	.enable_streams = ov2735b_enable_streams,
	.disable_streams = ov2735b_disable_streams,
};

static const struct v4l2_subdev_ops ov2735b_subdev_ops = {
	.video = &ov2735b_video_ops,
	.pad = &ov2735b_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov2735b_internal_ops = {
	.init_state = ov2735b_init_state,
};

static int ov2735b_check_endpoint(struct ov2735b *ov2735b)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(ov2735b->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(ov2735b->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(ov2735b->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(ov2735b->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int ov2735b_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov2735b *ov2735b;
	unsigned int i;
	int ret;

	ov2735b = devm_kzalloc(dev, sizeof(*ov2735b), GFP_KERNEL);
	if (!ov2735b)
		return -ENOMEM;

	ov2735b->dev = dev;

	ret = ov2735b_check_endpoint(ov2735b);
	if (ret)
		return ret;

	ov2735b->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(ov2735b->regmap))
		return dev_err_probe(dev, PTR_ERR(ov2735b->regmap),
				     "failed to init CCI\n");

	ov2735b->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
							OV2735B_XCLK_FREQ);
	if (IS_ERR(ov2735b->xclk))
		return dev_err_probe(dev, PTR_ERR(ov2735b->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(ov2735b_supply_names); i++)
		ov2735b->supplies[i].supply = ov2735b_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov2735b->supplies),
				      ov2735b->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ov2735b->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov2735b->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ov2735b->reset_gpio),
				     "failed to get reset gpio\n");

	ov2735b->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(ov2735b->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(ov2735b->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&ov2735b->sd, client, &ov2735b_subdev_ops);
	ov2735b->sd.internal_ops = &ov2735b_internal_ops;
	ov2735b->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov2735b->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov2735b->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov2735b->sd.entity, 1, &ov2735b->pad);
	if (ret)
		return ret;

	ret = ov2735b_init_controls(ov2735b);
	if (ret)
		goto err_entity;

	ov2735b->sd.state_lock = ov2735b->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&ov2735b->sd);
	if (ret)
		goto err_ctrls;

	ret = ov2735b_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = ov2735b_identify(ov2735b);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&ov2735b->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	ov2735b_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&ov2735b->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&ov2735b->ctrls);
err_entity:
	media_entity_cleanup(&ov2735b->sd.entity);

	return ret;
}

static void ov2735b_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov2735b *ov2735b = to_ov2735b(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ov2735b->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ov2735b_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov2735b_pm_ops, ov2735b_power_off,
				 ov2735b_power_on, NULL);

static const struct of_device_id ov2735b_of_match[] = {
	{ .compatible = "ovti,ov2735b" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov2735b_of_match);

static struct i2c_driver ov2735b_driver = {
	.driver = {
		.name = "ov2735b",
		.of_match_table = ov2735b_of_match,
		.pm = pm_ptr(&ov2735b_pm_ops),
	},
	.probe = ov2735b_probe,
	.remove = ov2735b_remove,
};
module_i2c_driver(ov2735b_driver);

MODULE_DESCRIPTION("OmniVision OV2735B DVP image sensor driver");
MODULE_LICENSE("GPL");
