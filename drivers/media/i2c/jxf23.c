// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SOI JXF23 1920x1080 RAW10 DVP image sensor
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

#define JXF23_REG_AGAIN			CCI_REG8(0x00)
#define JXF23_REG_EXPOSURE_L		CCI_REG8(0x01)
#define JXF23_REG_EXPOSURE_H		CCI_REG8(0x02)
#define JXF23_REG_CHIP_ID_H		CCI_REG8(0x0a)
#define JXF23_REG_CHIP_ID_L		CCI_REG8(0x0b)
#define JXF23_REG_GAIN_RANGE		CCI_REG8(0x0c)
#define JXF23_REG_GROUP			CCI_REG8(0x1f)
#define JXF23_GROUP_LATCH		BIT(7)
#define JXF23_REG_GAIN_BIAS		CCI_REG8(0x66)
/* A register write through the group mechanism: address, then data */
#define JXF23_REG_GRP_ADDR_L		CCI_REG8(0xc0)
#define JXF23_REG_GRP_DATA_L		CCI_REG8(0xc1)
#define JXF23_REG_GRP_ADDR_H		CCI_REG8(0xc2)
#define JXF23_REG_GRP_DATA_H		CCI_REG8(0xc3)
#define JXF23_VTS_L_ADDR		0x22
#define JXF23_VTS_H_ADDR		0x23
#define JXF23_CHIP_ID			0x0f23
#define JXF23_REG_MODE			CCI_REG8(0x12)
#define JXF23_MODE_STANDBY		0x40

#define JXF23_WIDTH			1920
#define JXF23_HEIGHT			1080
#define JXF23_MBUS_CODE			MEDIA_BUS_FMT_SBGGR10_1X10
#define JXF23_XCLK_FREQ			(24 * HZ_PER_MHZ)
#define JXF23_PIXEL_RATE		(86400 * HZ_PER_KHZ)
#define JXF23_HTS			2560
#define JXF23_VTS_MIN			1125
#define JXF23_VTS_DEF			1350
#define JXF23_VTS_MAX			0xffff
#define JXF23_EXPOSURE_MIN		2
#define JXF23_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain register is an octave in bits 6:4 and sixteenths of it in 3:0:
 * gain = 2^(reg >> 4) * (1 + (reg & 15) / 16).
 */
#define JXF23_GAIN_UNITY		1024
#define JXF23_GAIN_REG_MAX		0x4f
#define JXF23_GAIN_MAX			31744

/* 1080p, 24 MHz xclk, 86.4 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence jxf23_1080p_regs_a[] = {
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x14 },
	{ CCI_REG8(0x10), 0x40 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x48), 0x05 },
	{ CCI_REG8(0x96), 0xaa },
	{ CCI_REG8(0x94), 0xc0 },
	{ CCI_REG8(0x97), 0x8d },
	{ CCI_REG8(0x96), 0x00 },
	{ CCI_REG8(0x12), 0x40 },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x14 },
	{ CCI_REG8(0x10), 0x48 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x0d), 0x50 },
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
	{ CCI_REG8(0x27), 0xc3 },
	{ CCI_REG8(0x28), 0x19 },
	{ CCI_REG8(0x29), 0x04 },
	{ CCI_REG8(0x2c), 0x00 },
	{ CCI_REG8(0x2d), 0x00 },
	{ CCI_REG8(0x2e), 0x18 },
	{ CCI_REG8(0x2f), 0x44 },
	{ CCI_REG8(0x41), 0xc9 },
	{ CCI_REG8(0x42), 0x13 },
	{ CCI_REG8(0x46), 0x00 },
	{ CCI_REG8(0x76), 0x60 },
	{ CCI_REG8(0x77), 0x09 },
	{ CCI_REG8(0x1d), 0xff },
	{ CCI_REG8(0x1e), 0x9f },
	{ CCI_REG8(0x6c), 0xc0 },
	{ CCI_REG8(0x2a), 0xb1 },
	{ CCI_REG8(0x2b), 0x24 },
	{ CCI_REG8(0x31), 0x08 },
	{ CCI_REG8(0x32), 0x4f },
	{ CCI_REG8(0x33), 0x20 },
	{ CCI_REG8(0x34), 0x5e },
	{ CCI_REG8(0x35), 0x5e },
	{ CCI_REG8(0x3a), 0xaf },
	{ CCI_REG8(0x56), 0x32 },
	{ CCI_REG8(0x59), 0xbf },
	{ CCI_REG8(0x5a), 0x04 },
	{ CCI_REG8(0x85), 0x5a },
	{ CCI_REG8(0x8a), 0x04 },
	{ CCI_REG8(0x8f), 0x90 },
	{ CCI_REG8(0x91), 0x13 },
	{ CCI_REG8(0x5b), 0xa0 },
	{ CCI_REG8(0x5c), 0xf0 },
	{ CCI_REG8(0x5d), 0xf4 },
	{ CCI_REG8(0x5e), 0x1f },
	{ CCI_REG8(0x62), 0x04 },
	{ CCI_REG8(0x63), 0x0f },
	{ CCI_REG8(0x64), 0xc0 },
	{ CCI_REG8(0x66), 0x44 },
	{ CCI_REG8(0x67), 0x73 },
	{ CCI_REG8(0x69), 0x7c },
	{ CCI_REG8(0x6a), 0x28 },
	{ CCI_REG8(0x7a), 0xc0 },
	{ CCI_REG8(0x4a), 0x05 },
	{ CCI_REG8(0x7e), 0xcd },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0x50), 0x02 },
	{ CCI_REG8(0x7b), 0x4a },
	{ CCI_REG8(0x7c), 0x0c },
	{ CCI_REG8(0x7f), 0x57 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x8e), 0x00 },
	{ CCI_REG8(0x8c), 0xff },
	{ CCI_REG8(0x8d), 0xc7 },
	{ CCI_REG8(0x8b), 0x01 },
	{ CCI_REG8(0x0c), 0x40 },
	{ CCI_REG8(0x65), 0x02 },
	{ CCI_REG8(0x80), 0x1a },
	{ CCI_REG8(0x81), 0xc0 },
	{ CCI_REG8(0x19), 0x20 },
	{ CCI_REG8(0x12), 0x00 },
	{ CCI_REG8(0x48), 0x85 },
};

/* After a 500 ms settle */
static const struct cci_reg_sequence jxf23_1080p_regs_b[] = {
	{ CCI_REG8(0x48), 0x05 },
	{ CCI_REG8(0x1f), 0x01 },
	{ CCI_REG8(0x99), 0x0f },
	{ CCI_REG8(0x9b), 0x0f },
};

static const char * const jxf23_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct jxf23 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(jxf23_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct jxf23 *to_jxf23(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jxf23, sd);
}

/* The register of the largest gain step not above a Q10 request */
static u8 jxf23_gain_reg(u32 gain)
{
	unsigned int octave, mant;

	gain = clamp_t(u32, gain, JXF23_GAIN_UNITY, JXF23_GAIN_MAX);
	octave = ilog2(gain / JXF23_GAIN_UNITY);
	mant = (gain << 4 >> octave) / JXF23_GAIN_UNITY - 16;

	return octave << 4 | min(mant, 15u);
}

static u32 jxf23_gain_of_reg(u8 reg)
{
	return ((16 + (reg & 15)) << (reg >> 4)) * (JXF23_GAIN_UNITY / 16);
}

static int jxf23_set_gain(struct jxf23 *jxf23, u32 gain)
{
	u8 reg = jxf23_gain_reg(gain);
	int ret = 0;

	/* The sensor wants its analogue bias to follow the gain range */
	if (reg < 0x10) {
		cci_write(jxf23->regmap, JXF23_REG_GAIN_RANGE, 0x00, &ret);
		cci_write(jxf23->regmap, JXF23_REG_GAIN_BIAS, 0x04, &ret);
	} else if (reg < 0x30) {
		cci_write(jxf23->regmap, JXF23_REG_GAIN_RANGE, 0x00, &ret);
		cci_write(jxf23->regmap, JXF23_REG_GAIN_BIAS, 0x24, &ret);
	} else {
		cci_write(jxf23->regmap, JXF23_REG_GAIN_RANGE, 0x40, &ret);
	}
	cci_write(jxf23->regmap, JXF23_REG_AGAIN, reg & 0x7f, &ret);

	return ret;
}

static int jxf23_set_vts(struct jxf23 *jxf23, u32 vts)
{
	u64 val;
	int ret = 0;

	cci_write(jxf23->regmap, JXF23_REG_GRP_ADDR_L, JXF23_VTS_L_ADDR, &ret);
	cci_write(jxf23->regmap, JXF23_REG_GRP_DATA_L, vts & 0xff, &ret);
	cci_write(jxf23->regmap, JXF23_REG_GRP_ADDR_H, JXF23_VTS_H_ADDR, &ret);
	cci_write(jxf23->regmap, JXF23_REG_GRP_DATA_H, vts >> 8, &ret);
	cci_read(jxf23->regmap, JXF23_REG_GROUP, &val, &ret);
	/* Takes effect at the next frame; the bit clears itself */
	cci_write(jxf23->regmap, JXF23_REG_GROUP, val | JXF23_GROUP_LATCH, &ret);

	return ret;
}

static int jxf23_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = jxf23_gain_of_reg(jxf23_gain_reg(ctrl->val));

	return 0;
}

static int jxf23_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jxf23 *jxf23 = container_of(ctrl->handler, struct jxf23, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = JXF23_HEIGHT + ctrl->val - JXF23_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(jxf23->exposure,
					       jxf23->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, jxf23->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(jxf23->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(jxf23->regmap, JXF23_REG_EXPOSURE_L, ctrl->val & 0xff, &ret);
		cci_write(jxf23->regmap, JXF23_REG_EXPOSURE_H, ctrl->val >> 8, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = jxf23_set_gain(jxf23, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = jxf23_set_vts(jxf23, JXF23_HEIGHT + ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(jxf23->dev);

	return ret;
}

static const struct v4l2_ctrl_ops jxf23_ctrl_ops = {
	.try_ctrl = jxf23_try_ctrl,
	.s_ctrl = jxf23_set_ctrl,
};

static int jxf23_init_controls(struct jxf23 *jxf23)
{
	struct v4l2_ctrl_handler *hdl = &jxf23->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, JXF23_PIXEL_RATE,
			  JXF23_PIXEL_RATE, 1, JXF23_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &jxf23_ctrl_ops, V4L2_CID_HBLANK,
				 JXF23_HTS - JXF23_WIDTH,
				 JXF23_HTS - JXF23_WIDTH, 1,
				 JXF23_HTS - JXF23_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	jxf23->vblank = v4l2_ctrl_new_std(hdl, &jxf23_ctrl_ops, V4L2_CID_VBLANK,
					  JXF23_VTS_MIN - JXF23_HEIGHT,
					  JXF23_VTS_MAX - JXF23_HEIGHT, 1,
					  JXF23_VTS_DEF - JXF23_HEIGHT);

	jxf23->exposure = v4l2_ctrl_new_std(hdl, &jxf23_ctrl_ops,
					    V4L2_CID_EXPOSURE,
					    JXF23_EXPOSURE_MIN,
					    JXF23_VTS_DEF - JXF23_EXPOSURE_MARGIN,
					    1,
					    JXF23_VTS_DEF - JXF23_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &jxf23_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  JXF23_GAIN_UNITY, JXF23_GAIN_MAX, 1, JXF23_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(jxf23->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &jxf23_ctrl_ops, &props);
	if (ret)
		goto err_free;

	jxf23->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int jxf23_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxf23 *jxf23 = to_jxf23(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(jxf23->supplies),
				    jxf23->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(jxf23->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(jxf23->supplies),
				       jxf23->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(jxf23->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(jxf23->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(jxf23->reset_gpio, 1);
	fsleep(40000);
	gpiod_set_value_cansleep(jxf23->reset_gpio, 0);
	fsleep(100000);

	return 0;
}

static int jxf23_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxf23 *jxf23 = to_jxf23(sd);

	gpiod_set_value_cansleep(jxf23->reset_gpio, 1);
	gpiod_set_value_cansleep(jxf23->pwdn_gpio, 1);
	clk_disable_unprepare(jxf23->xclk);
	regulator_bulk_disable(ARRAY_SIZE(jxf23->supplies), jxf23->supplies);

	return 0;
}

static int jxf23_identify(struct jxf23 *jxf23)
{
	u64 hi, lo;
	int ret = 0;

	cci_read(jxf23->regmap, JXF23_REG_CHIP_ID_H, &hi, &ret);
	cci_read(jxf23->regmap, JXF23_REG_CHIP_ID_L, &lo, &ret);
	if (ret)
		return dev_err_probe(jxf23->dev, ret, "failed to read chip id\n");

	if ((hi << 8 | lo) != JXF23_CHIP_ID)
		return dev_err_probe(jxf23->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", hi << 8 | lo);

	return 0;
}

/*
 * The vendor driver has no stream on/off sequence: the sensor outputs from
 * the end of the register table until it is powered off.
 */
static int jxf23_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct jxf23 *jxf23 = to_jxf23(sd);
	int ret;

	ret = pm_runtime_resume_and_get(jxf23->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(jxf23->regmap, jxf23_1080p_regs_a,
				  ARRAY_SIZE(jxf23_1080p_regs_a), NULL);
	if (ret)
		goto err_put;

	msleep(500);

	ret = cci_multi_reg_write(jxf23->regmap, jxf23_1080p_regs_b,
				  ARRAY_SIZE(jxf23_1080p_regs_b), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&jxf23->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(jxf23->dev);

	return ret;
}

static int jxf23_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct jxf23 *jxf23 = to_jxf23(sd);
	int ret;

	ret = cci_write(jxf23->regmap, JXF23_REG_MODE, JXF23_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(jxf23->dev);

	return ret;
}

static void jxf23_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = JXF23_WIDTH;
	fmt->height = JXF23_HEIGHT;
	fmt->code = JXF23_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int jxf23_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	jxf23_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = JXF23_WIDTH;
	crop->height = JXF23_HEIGHT;

	return 0;
}

static int jxf23_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	jxf23_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int jxf23_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = JXF23_MBUS_CODE;

	return 0;
}

static int jxf23_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != JXF23_MBUS_CODE)
		return -EINVAL;

	fse->min_width = JXF23_WIDTH;
	fse->max_width = JXF23_WIDTH;
	fse->min_height = JXF23_HEIGHT;
	fse->max_height = JXF23_HEIGHT;

	return 0;
}

static int jxf23_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = JXF23_WIDTH;
		sel->r.height = JXF23_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops jxf23_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops jxf23_pad_ops = {
	.enum_mbus_code = jxf23_enum_mbus_code,
	.enum_frame_size = jxf23_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = jxf23_set_fmt,
	.get_selection = jxf23_get_selection,
	.enable_streams = jxf23_enable_streams,
	.disable_streams = jxf23_disable_streams,
};

static const struct v4l2_subdev_ops jxf23_subdev_ops = {
	.video = &jxf23_video_ops,
	.pad = &jxf23_pad_ops,
};

static const struct v4l2_subdev_internal_ops jxf23_internal_ops = {
	.init_state = jxf23_init_state,
};

static int jxf23_check_endpoint(struct jxf23 *jxf23)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(jxf23->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(jxf23->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(jxf23->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(jxf23->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int jxf23_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jxf23 *jxf23;
	unsigned int i;
	int ret;

	jxf23 = devm_kzalloc(dev, sizeof(*jxf23), GFP_KERNEL);
	if (!jxf23)
		return -ENOMEM;

	jxf23->dev = dev;

	ret = jxf23_check_endpoint(jxf23);
	if (ret)
		return ret;

	jxf23->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(jxf23->regmap))
		return dev_err_probe(dev, PTR_ERR(jxf23->regmap),
				     "failed to init CCI\n");

	jxf23->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						      JXF23_XCLK_FREQ);
	if (IS_ERR(jxf23->xclk))
		return dev_err_probe(dev, PTR_ERR(jxf23->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(jxf23_supply_names); i++)
		jxf23->supplies[i].supply = jxf23_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(jxf23->supplies),
				      jxf23->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	jxf23->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(jxf23->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(jxf23->reset_gpio),
				     "failed to get reset gpio\n");

	jxf23->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(jxf23->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(jxf23->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&jxf23->sd, client, &jxf23_subdev_ops);
	jxf23->sd.internal_ops = &jxf23_internal_ops;
	jxf23->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	jxf23->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	jxf23->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&jxf23->sd.entity, 1, &jxf23->pad);
	if (ret)
		return ret;

	ret = jxf23_init_controls(jxf23);
	if (ret)
		goto err_entity;

	jxf23->sd.state_lock = jxf23->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&jxf23->sd);
	if (ret)
		goto err_ctrls;

	ret = jxf23_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = jxf23_identify(jxf23);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&jxf23->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	jxf23_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&jxf23->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&jxf23->ctrls);
err_entity:
	media_entity_cleanup(&jxf23->sd.entity);

	return ret;
}

static void jxf23_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jxf23 *jxf23 = to_jxf23(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&jxf23->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jxf23_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(jxf23_pm_ops, jxf23_power_off,
				 jxf23_power_on, NULL);

static const struct of_device_id jxf23_of_match[] = {
	{ .compatible = "soi,jxf23" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jxf23_of_match);

static struct i2c_driver jxf23_driver = {
	.driver = {
		.name = "jxf23",
		.of_match_table = jxf23_of_match,
		.pm = pm_ptr(&jxf23_pm_ops),
	},
	.probe = jxf23_probe,
	.remove = jxf23_remove,
};
module_i2c_driver(jxf23_driver);

MODULE_DESCRIPTION("SOI JXF23 image sensor driver");
MODULE_LICENSE("GPL");
