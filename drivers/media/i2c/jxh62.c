// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SOI JXH62 1280x720 RAW10 DVP and MIPI CSI-2 image sensor
 *
 * The register sequence and the analogue gain steps are those of the
 * sensor vendor's driver. Analogue gain is exposed in linear Q10 units
 * (1024 = 1.0x) and the driver rounds a request down to the nearest step
 * the sensor has, so a consumer reads back the gain the sensor really has.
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

#define JXH62_REG_AGAIN			CCI_REG8(0x00)
#define JXH62_REG_EXPOSURE_L		CCI_REG8(0x01)
#define JXH62_REG_EXPOSURE_H		CCI_REG8(0x02)
#define JXH62_REG_CHIP_ID_H		CCI_REG8(0x0a)
#define JXH62_REG_CHIP_ID_L		CCI_REG8(0x0b)
#define JXH62_REG_GROUP			CCI_REG8(0x1f)
#define JXH62_GROUP_LATCH		BIT(7)
/* A register write through the group mechanism: address, then data */
#define JXH62_REG_GRP_ADDR_L		CCI_REG8(0xc0)
#define JXH62_REG_GRP_DATA_L		CCI_REG8(0xc1)
#define JXH62_REG_GRP_ADDR_H		CCI_REG8(0xc2)
#define JXH62_REG_GRP_DATA_H		CCI_REG8(0xc3)
#define JXH62_VTS_L_ADDR		0x22
#define JXH62_VTS_H_ADDR		0x23
#define JXH62_CHIP_ID			0xa062
#define JXH62_REG_MODE			CCI_REG8(0x12)
#define JXH62_MODE_STANDBY		0x40

#define JXH62_WIDTH			1280
#define JXH62_HEIGHT			720
#define JXH62_MBUS_CODE			MEDIA_BUS_FMT_SBGGR10_1X10
#define JXH62_XCLK_FREQ			(24 * HZ_PER_MHZ)
#define JXH62_LINK_FREQ		400000000
#define JXH62_VTS_MAX			0xffff
#define JXH62_EXPOSURE_MIN		2
#define JXH62_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain register is an octave in bits 6:4 and sixteenths of it in 3:0:
 * gain = 2^(reg >> 4) * (1 + (reg & 15) / 16).
 */
#define JXH62_GAIN_UNITY		1024
#define JXH62_GAIN_REG_MAX		0x4f
#define JXH62_GAIN_MAX			31744

/* 720p, 24 MHz xclk, 36 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence jxh62_dvp_regs_a[] = {
	{ CCI_REG8(0x12), 0x40 },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x00 },
	{ CCI_REG8(0x10), 0x18 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x19), 0x68 },
	{ CCI_REG8(0x20), 0x40 },
	{ CCI_REG8(0x21), 0x06 },
	{ CCI_REG8(0x22), 0x84 },
	{ CCI_REG8(0x23), 0x03 },
	{ CCI_REG8(0x24), 0x00 },
	{ CCI_REG8(0x25), 0xd0 },
	{ CCI_REG8(0x26), 0x25 },
	{ CCI_REG8(0x27), 0x10 },
	{ CCI_REG8(0x28), 0x15 },
	{ CCI_REG8(0x29), 0x02 },
	{ CCI_REG8(0x2a), 0x01 },
	{ CCI_REG8(0x2b), 0x21 },
	{ CCI_REG8(0x2c), 0x08 },
	{ CCI_REG8(0x2d), 0x01 },
	{ CCI_REG8(0x2e), 0xbb },
	{ CCI_REG8(0x2f), 0xc0 },
	{ CCI_REG8(0x41), 0x88 },
	{ CCI_REG8(0x42), 0x12 },
	{ CCI_REG8(0x39), 0x90 },
	{ CCI_REG8(0x1d), 0xff },
	{ CCI_REG8(0x1e), 0x9f },
	{ CCI_REG8(0x7a), 0x80 },
	{ CCI_REG8(0x1f), 0x20 },
	{ CCI_REG8(0x30), 0x90 },
	{ CCI_REG8(0x31), 0x0c },
	{ CCI_REG8(0x32), 0xff },
	{ CCI_REG8(0x33), 0x0c },
	{ CCI_REG8(0x34), 0x4b },
	{ CCI_REG8(0x35), 0xe3 },
	{ CCI_REG8(0x36), 0x0a },
	{ CCI_REG8(0x38), 0x40 },
	{ CCI_REG8(0x3a), 0x08 },
	{ CCI_REG8(0x56), 0x02 },
	{ CCI_REG8(0x60), 0x01 },
	{ CCI_REG8(0x0d), 0x50 },
	{ CCI_REG8(0x57), 0x80 },
	{ CCI_REG8(0x58), 0x33 },
	{ CCI_REG8(0x5a), 0x04 },
	{ CCI_REG8(0x5b), 0xb6 },
	{ CCI_REG8(0x5c), 0x08 },
	{ CCI_REG8(0x5d), 0x67 },
	{ CCI_REG8(0x5e), 0x04 },
	{ CCI_REG8(0x5f), 0x08 },
	{ CCI_REG8(0x66), 0x28 },
	{ CCI_REG8(0x67), 0xf8 },
	{ CCI_REG8(0x68), 0x04 },
	{ CCI_REG8(0x69), 0x74 },
	{ CCI_REG8(0x6a), 0x1f },
	{ CCI_REG8(0x63), 0x82 },
	{ CCI_REG8(0x6c), 0xc0 },
	{ CCI_REG8(0x6e), 0x5c },
	{ CCI_REG8(0x82), 0x01 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x46), 0xc2 },
	{ CCI_REG8(0x48), 0x7e },
	{ CCI_REG8(0x62), 0x40 },
	{ CCI_REG8(0x7d), 0x57 },
	{ CCI_REG8(0x7e), 0x28 },
	{ CCI_REG8(0x80), 0x00 },
	{ CCI_REG8(0x4a), 0x05 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0x13), 0x81 },
	{ CCI_REG8(0x59), 0x97 },
	{ CCI_REG8(0x12), 0x00 },
};

/* After a 500 ms settle */
static const struct cci_reg_sequence jxh62_dvp_regs_b[] = {
	{ CCI_REG8(0x47), 0x47 },
	{ CCI_REG8(0x47), 0x44 },
	{ CCI_REG8(0x1f), 0x21 },
};

/* One lane, 24 MHz xclk, 800 Mbit/s, 43.2 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence jxh62_csi2_regs_a[] = {
	{ CCI_REG8(0x12), 0x40 },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x09 },
	{ CCI_REG8(0x10), 0x24 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x19), 0x68 },
	{ CCI_REG8(0x20), 0x00 },
	{ CCI_REG8(0x21), 0x09 },
	{ CCI_REG8(0x22), 0xee },
	{ CCI_REG8(0x23), 0x02 },
	{ CCI_REG8(0x24), 0x00 },
	{ CCI_REG8(0x25), 0xd0 },
	{ CCI_REG8(0x26), 0x25 },
	{ CCI_REG8(0x27), 0x94 },
	{ CCI_REG8(0x28), 0x15 },
	{ CCI_REG8(0x29), 0x02 },
	{ CCI_REG8(0x2a), 0x43 },
	{ CCI_REG8(0x2b), 0x21 },
	{ CCI_REG8(0x2c), 0x08 },
	{ CCI_REG8(0x2d), 0x01 },
	{ CCI_REG8(0x2e), 0xbb },
	{ CCI_REG8(0x2f), 0xc0 },
	{ CCI_REG8(0x41), 0x88 },
	{ CCI_REG8(0x42), 0x12 },
	{ CCI_REG8(0x39), 0x90 },
	{ CCI_REG8(0x1d), 0x00 },
	{ CCI_REG8(0x1e), 0x04 },
	{ CCI_REG8(0x7a), 0x4c },
	{ CCI_REG8(0x70), 0x89 },
	{ CCI_REG8(0x71), 0x8a },
	{ CCI_REG8(0x72), 0x48 },
	{ CCI_REG8(0x73), 0x43 },
	{ CCI_REG8(0x74), 0x52 },
	{ CCI_REG8(0x75), 0x2b },
	{ CCI_REG8(0x76), 0x40 },
	{ CCI_REG8(0x77), 0x06 },
	{ CCI_REG8(0x78), 0x20 },
	{ CCI_REG8(0x66), 0x38 },
	{ CCI_REG8(0x1f), 0x00 },
	{ CCI_REG8(0x30), 0x98 },
	{ CCI_REG8(0x31), 0x0e },
	{ CCI_REG8(0x32), 0xf0 },
	{ CCI_REG8(0x33), 0x0e },
	{ CCI_REG8(0x34), 0x2c },
	{ CCI_REG8(0x35), 0xa3 },
	{ CCI_REG8(0x38), 0x40 },
	{ CCI_REG8(0x3a), 0x08 },
	{ CCI_REG8(0x56), 0x02 },
	{ CCI_REG8(0x60), 0x01 },
	{ CCI_REG8(0x0d), 0x50 },
	{ CCI_REG8(0x57), 0x80 },
	{ CCI_REG8(0x58), 0x33 },
	{ CCI_REG8(0x5a), 0x04 },
	{ CCI_REG8(0x5b), 0xb6 },
	{ CCI_REG8(0x5c), 0x08 },
	{ CCI_REG8(0x5d), 0x67 },
	{ CCI_REG8(0x5e), 0x04 },
	{ CCI_REG8(0x5f), 0x08 },
	{ CCI_REG8(0x66), 0x28 },
	{ CCI_REG8(0x67), 0xf8 },
	{ CCI_REG8(0x68), 0x00 },
	{ CCI_REG8(0x69), 0x74 },
	{ CCI_REG8(0x6a), 0x1f },
	{ CCI_REG8(0x63), 0x80 },
	{ CCI_REG8(0x6c), 0xc0 },
	{ CCI_REG8(0x6e), 0x5c },
	{ CCI_REG8(0x82), 0x01 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x46), 0xc2 },
	{ CCI_REG8(0x48), 0x7e },
	{ CCI_REG8(0x62), 0x40 },
	{ CCI_REG8(0x7d), 0x57 },
	{ CCI_REG8(0x7e), 0x28 },
	{ CCI_REG8(0x80), 0x00 },
	{ CCI_REG8(0x4a), 0x05 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0x13), 0x81 },
	{ CCI_REG8(0x59), 0x97 },
	{ CCI_REG8(0x12), 0x00 },
};

static const struct cci_reg_sequence jxh62_csi2_regs_b[] = {
	{ CCI_REG8(0x47), 0x47 },
	{ CCI_REG8(0x47), 0x44 },
	{ CCI_REG8(0x1f), 0x01 },
};

static const s64 jxh62_link_freqs[] = { JXH62_LINK_FREQ };

/* What differs between the buses the sensor can be wired to */
struct jxh62_mode {
	const struct cci_reg_sequence *regs_a;
	unsigned int num_a;
	const struct cci_reg_sequence *regs_b;
	unsigned int num_b;
	unsigned int settle_ms;
	u32 pixel_rate;
	u32 hts;
	u32 vts_min;
	u32 vts_def;
	bool csi2;
};

static const struct jxh62_mode jxh62_dvp_mode = {
	.regs_a = jxh62_dvp_regs_a,
	.num_a = ARRAY_SIZE(jxh62_dvp_regs_a),
	.regs_b = jxh62_dvp_regs_b,
	.num_b = ARRAY_SIZE(jxh62_dvp_regs_b),
	.settle_ms = 500,
	.pixel_rate = 36000000,
	.hts = 1600,
	.vts_min = 750,
	.vts_def = 900,
};

static const struct jxh62_mode jxh62_csi2_mode = {
	.regs_a = jxh62_csi2_regs_a,
	.num_a = ARRAY_SIZE(jxh62_csi2_regs_a),
	.regs_b = jxh62_csi2_regs_b,
	.num_b = ARRAY_SIZE(jxh62_csi2_regs_b),
	.pixel_rate = 43200000,
	.hts = 2304,
	.vts_min = 625,
	.vts_def = 750,
	.csi2 = true,
};

static const char * const jxh62_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct jxh62 {
	struct device *dev;
	const struct jxh62_mode *mode;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(jxh62_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct jxh62 *to_jxh62(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jxh62, sd);
}

/* The register of the largest gain step not above a Q10 request */
static u8 jxh62_gain_reg(u32 gain)
{
	unsigned int octave, mant;

	gain = clamp_t(u32, gain, JXH62_GAIN_UNITY, JXH62_GAIN_MAX);
	octave = ilog2(gain / JXH62_GAIN_UNITY);
	mant = (gain << 4 >> octave) / JXH62_GAIN_UNITY - 16;

	return octave << 4 | min(mant, 15u);
}

static u32 jxh62_gain_of_reg(u8 reg)
{
	return ((16 + (reg & 15)) << (reg >> 4)) * (JXH62_GAIN_UNITY / 16);
}

static int jxh62_set_gain(struct jxh62 *jxh62, u32 gain)
{
	return cci_write(jxh62->regmap, JXH62_REG_AGAIN, jxh62_gain_reg(gain) & 0x7f, NULL);
}

static int jxh62_set_vts(struct jxh62 *jxh62, u32 vts)
{
	u64 val;
	int ret = 0;

	cci_write(jxh62->regmap, JXH62_REG_GRP_ADDR_L, JXH62_VTS_L_ADDR, &ret);
	cci_write(jxh62->regmap, JXH62_REG_GRP_DATA_L, vts & 0xff, &ret);
	cci_write(jxh62->regmap, JXH62_REG_GRP_ADDR_H, JXH62_VTS_H_ADDR, &ret);
	cci_write(jxh62->regmap, JXH62_REG_GRP_DATA_H, vts >> 8, &ret);
	cci_read(jxh62->regmap, JXH62_REG_GROUP, &val, &ret);
	/* Takes effect at the next frame; the bit clears itself */
	cci_write(jxh62->regmap, JXH62_REG_GROUP, val | JXH62_GROUP_LATCH, &ret);

	return ret;
}

static int jxh62_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = jxh62_gain_of_reg(jxh62_gain_reg(ctrl->val));

	return 0;
}

static int jxh62_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jxh62 *jxh62 = container_of(ctrl->handler, struct jxh62, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = JXH62_HEIGHT + ctrl->val - JXH62_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(jxh62->exposure,
					       jxh62->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, jxh62->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(jxh62->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(jxh62->regmap, JXH62_REG_EXPOSURE_L, ctrl->val & 0xff, &ret);
		cci_write(jxh62->regmap, JXH62_REG_EXPOSURE_H, ctrl->val >> 8, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = jxh62_set_gain(jxh62, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = jxh62_set_vts(jxh62, JXH62_HEIGHT + ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(jxh62->dev);

	return ret;
}

static const struct v4l2_ctrl_ops jxh62_ctrl_ops = {
	.try_ctrl = jxh62_try_ctrl,
	.s_ctrl = jxh62_set_ctrl,
};

static int jxh62_init_controls(struct jxh62 *jxh62)
{
	struct v4l2_ctrl_handler *hdl = &jxh62->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	if (jxh62->mode->csi2) {
		struct v4l2_ctrl *link_freq;

		link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ,
						   0, 0, jxh62_link_freqs);
		if (link_freq)
			link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	}

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, jxh62->mode->pixel_rate,
			  jxh62->mode->pixel_rate, 1, jxh62->mode->pixel_rate);

	ctrl = v4l2_ctrl_new_std(hdl, &jxh62_ctrl_ops, V4L2_CID_HBLANK,
				 jxh62->mode->hts - JXH62_WIDTH,
				 jxh62->mode->hts - JXH62_WIDTH, 1,
				 jxh62->mode->hts - JXH62_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	jxh62->vblank = v4l2_ctrl_new_std(hdl, &jxh62_ctrl_ops, V4L2_CID_VBLANK,
					  jxh62->mode->vts_min - JXH62_HEIGHT,
					  JXH62_VTS_MAX - JXH62_HEIGHT, 1,
					  jxh62->mode->vts_def - JXH62_HEIGHT);

	jxh62->exposure = v4l2_ctrl_new_std(hdl, &jxh62_ctrl_ops,
					    V4L2_CID_EXPOSURE,
					    JXH62_EXPOSURE_MIN,
					    jxh62->mode->vts_def - JXH62_EXPOSURE_MARGIN,
					    1,
					    jxh62->mode->vts_def - JXH62_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &jxh62_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  JXH62_GAIN_UNITY, JXH62_GAIN_MAX, 1, JXH62_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(jxh62->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &jxh62_ctrl_ops, &props);
	if (ret)
		goto err_free;

	jxh62->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int jxh62_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxh62 *jxh62 = to_jxh62(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(jxh62->supplies),
				    jxh62->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(jxh62->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(jxh62->supplies),
				       jxh62->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(jxh62->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(jxh62->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(jxh62->reset_gpio, 1);
	fsleep(40000);
	gpiod_set_value_cansleep(jxh62->reset_gpio, 0);
	fsleep(100000);

	return 0;
}

static int jxh62_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxh62 *jxh62 = to_jxh62(sd);

	gpiod_set_value_cansleep(jxh62->reset_gpio, 1);
	gpiod_set_value_cansleep(jxh62->pwdn_gpio, 1);
	clk_disable_unprepare(jxh62->xclk);
	regulator_bulk_disable(ARRAY_SIZE(jxh62->supplies), jxh62->supplies);

	return 0;
}

static int jxh62_identify(struct jxh62 *jxh62)
{
	u64 hi, lo;
	int ret = 0;

	cci_read(jxh62->regmap, JXH62_REG_CHIP_ID_H, &hi, &ret);
	cci_read(jxh62->regmap, JXH62_REG_CHIP_ID_L, &lo, &ret);
	if (ret)
		return dev_err_probe(jxh62->dev, ret, "failed to read chip id\n");

	if ((hi << 8 | lo) != JXH62_CHIP_ID)
		return dev_err_probe(jxh62->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", hi << 8 | lo);

	return 0;
}

static int jxh62_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct jxh62 *jxh62 = to_jxh62(sd);
	int ret;

	ret = pm_runtime_resume_and_get(jxh62->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(jxh62->regmap, jxh62->mode->regs_a,
				  jxh62->mode->num_a, NULL);
	if (ret)
		goto err_put;

	if (jxh62->mode->settle_ms)
		msleep(jxh62->mode->settle_ms);

	ret = cci_multi_reg_write(jxh62->regmap, jxh62->mode->regs_b,
				  jxh62->mode->num_b, NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&jxh62->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(jxh62->dev);

	return ret;
}

static int jxh62_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct jxh62 *jxh62 = to_jxh62(sd);
	int ret;

	ret = cci_write(jxh62->regmap, JXH62_REG_MODE, JXH62_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(jxh62->dev);

	return ret;
}

static void jxh62_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = JXH62_WIDTH;
	fmt->height = JXH62_HEIGHT;
	fmt->code = JXH62_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int jxh62_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	jxh62_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = JXH62_WIDTH;
	crop->height = JXH62_HEIGHT;

	return 0;
}

static int jxh62_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	jxh62_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int jxh62_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = JXH62_MBUS_CODE;

	return 0;
}

static int jxh62_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != JXH62_MBUS_CODE)
		return -EINVAL;

	fse->min_width = JXH62_WIDTH;
	fse->max_width = JXH62_WIDTH;
	fse->min_height = JXH62_HEIGHT;
	fse->max_height = JXH62_HEIGHT;

	return 0;
}

static int jxh62_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = JXH62_WIDTH;
		sel->r.height = JXH62_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops jxh62_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops jxh62_pad_ops = {
	.enum_mbus_code = jxh62_enum_mbus_code,
	.enum_frame_size = jxh62_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = jxh62_set_fmt,
	.get_selection = jxh62_get_selection,
	.enable_streams = jxh62_enable_streams,
	.disable_streams = jxh62_disable_streams,
};

static const struct v4l2_subdev_ops jxh62_subdev_ops = {
	.video = &jxh62_video_ops,
	.pad = &jxh62_pad_ops,
};

static const struct v4l2_subdev_internal_ops jxh62_internal_ops = {
	.init_state = jxh62_init_state,
};

static int jxh62_check_endpoint(struct jxh62 *jxh62)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_UNKNOWN };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(jxh62->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(jxh62->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(jxh62->dev, ret,
				     "failed to parse endpoint\n");

	switch (ep.bus_type) {
	case V4L2_MBUS_CSI2_DPHY:
		jxh62->mode = &jxh62_csi2_mode;
		if (ep.bus.mipi_csi2.num_data_lanes != 1)
			ret = dev_err_probe(jxh62->dev, -EINVAL,
					    "only 1 data lane is supported\n");
		else if (ep.nr_of_link_frequencies != 1 ||
			 ep.link_frequencies[0] != JXH62_LINK_FREQ)
			ret = dev_err_probe(jxh62->dev, -EINVAL,
					    "link-frequencies must be <%u>\n",
					    JXH62_LINK_FREQ);
		break;
	case V4L2_MBUS_PARALLEL:
		jxh62->mode = &jxh62_dvp_mode;
		if (ep.bus.parallel.bus_width != 10)
			ret = dev_err_probe(jxh62->dev, -EINVAL,
					    "bus-width must be 10\n");
		break;
	default:
		ret = dev_err_probe(jxh62->dev, -EINVAL, "unsupported bus type\n");
		break;
	}

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int jxh62_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jxh62 *jxh62;
	unsigned int i;
	int ret;

	jxh62 = devm_kzalloc(dev, sizeof(*jxh62), GFP_KERNEL);
	if (!jxh62)
		return -ENOMEM;

	jxh62->dev = dev;

	ret = jxh62_check_endpoint(jxh62);
	if (ret)
		return ret;

	jxh62->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(jxh62->regmap))
		return dev_err_probe(dev, PTR_ERR(jxh62->regmap),
				     "failed to init CCI\n");

	jxh62->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						      JXH62_XCLK_FREQ);
	if (IS_ERR(jxh62->xclk))
		return dev_err_probe(dev, PTR_ERR(jxh62->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(jxh62_supply_names); i++)
		jxh62->supplies[i].supply = jxh62_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(jxh62->supplies),
				      jxh62->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	jxh62->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(jxh62->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(jxh62->reset_gpio),
				     "failed to get reset gpio\n");

	jxh62->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(jxh62->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(jxh62->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&jxh62->sd, client, &jxh62_subdev_ops);
	jxh62->sd.internal_ops = &jxh62_internal_ops;
	jxh62->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	jxh62->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	jxh62->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&jxh62->sd.entity, 1, &jxh62->pad);
	if (ret)
		return ret;

	ret = jxh62_init_controls(jxh62);
	if (ret)
		goto err_entity;

	jxh62->sd.state_lock = jxh62->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&jxh62->sd);
	if (ret)
		goto err_ctrls;

	ret = jxh62_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = jxh62_identify(jxh62);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&jxh62->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	jxh62_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&jxh62->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&jxh62->ctrls);
err_entity:
	media_entity_cleanup(&jxh62->sd.entity);

	return ret;
}

static void jxh62_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jxh62 *jxh62 = to_jxh62(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&jxh62->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jxh62_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(jxh62_pm_ops, jxh62_power_off,
				 jxh62_power_on, NULL);

static const struct of_device_id jxh62_of_match[] = {
	{ .compatible = "soi,jxh62" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jxh62_of_match);

static struct i2c_driver jxh62_driver = {
	.driver = {
		.name = "jxh62",
		.of_match_table = jxh62_of_match,
		.pm = pm_ptr(&jxh62_pm_ops),
	},
	.probe = jxh62_probe,
	.remove = jxh62_remove,
};
module_i2c_driver(jxh62_driver);

MODULE_DESCRIPTION("SOI JXH62 image sensor driver");
MODULE_LICENSE("GPL");
