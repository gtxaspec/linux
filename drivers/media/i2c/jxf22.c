// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SOI JXF22 1920x1080 RAW10 DVP image sensor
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

#define JXF22_REG_AGAIN			CCI_REG8(0x00)
#define JXF22_REG_EXPOSURE_L		CCI_REG8(0x01)
#define JXF22_REG_EXPOSURE_H		CCI_REG8(0x02)
#define JXF22_REG_CHIP_ID_H		CCI_REG8(0x0a)
#define JXF22_REG_CHIP_ID_L		CCI_REG8(0x0b)
#define JXF22_REG_GROUP			CCI_REG8(0x1f)
#define JXF22_GROUP_LATCH		BIT(7)
/* A register write through the group mechanism: address, then data */
#define JXF22_REG_GRP_ADDR_L		CCI_REG8(0xc0)
#define JXF22_REG_GRP_DATA_L		CCI_REG8(0xc1)
#define JXF22_REG_GRP_ADDR_H		CCI_REG8(0xc2)
#define JXF22_REG_GRP_DATA_H		CCI_REG8(0xc3)
#define JXF22_VTS_L_ADDR		0x22
#define JXF22_VTS_H_ADDR		0x23
#define JXF22_CHIP_ID			0x0f22
#define JXF22_REG_MODE			CCI_REG8(0x12)
#define JXF22_MODE_STANDBY		0x40

#define JXF22_WIDTH			1920
#define JXF22_HEIGHT			1080
#define JXF22_MBUS_CODE			MEDIA_BUS_FMT_SBGGR10_1X10
#define JXF22_XCLK_FREQ			(24 * HZ_PER_MHZ)
#define JXF22_PIXEL_RATE		(81000 * HZ_PER_KHZ)
#define JXF22_HTS			2400
#define JXF22_VTS_MIN			1125
#define JXF22_VTS_DEF			1350
#define JXF22_VTS_MAX			0xffff
#define JXF22_EXPOSURE_MIN		2
#define JXF22_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain register is an octave in bits 6:4 and sixteenths of it in 3:0:
 * gain = 2^(reg >> 4) * (1 + (reg & 15) / 16).
 */
#define JXF22_GAIN_UNITY		1024
#define JXF22_GAIN_REG_MAX		0x4f
#define JXF22_GAIN_MAX			31744

/* 1080p, 24 MHz xclk, 81 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence jxf22_regs_a[] = {
	{ CCI_REG8(0x12), 0x40 },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x00 },
	{ CCI_REG8(0x10), 0x36 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x5f), 0x01 },
	{ CCI_REG8(0x60), 0x0a },
	{ CCI_REG8(0x19), 0x20 },
	{ CCI_REG8(0x48), 0x05 },
	{ CCI_REG8(0x20), 0xb0 },
	{ CCI_REG8(0x21), 0x04 },
	{ CCI_REG8(0x22), 0x46 },
	{ CCI_REG8(0x23), 0x05 },
	{ CCI_REG8(0x24), 0xc0 },
	{ CCI_REG8(0x25), 0x38 },
	{ CCI_REG8(0x26), 0x43 },
	{ CCI_REG8(0x27), 0xcc },
	{ CCI_REG8(0x28), 0x18 },
	{ CCI_REG8(0x29), 0x01 },
	{ CCI_REG8(0x2a), 0xc0 },
	{ CCI_REG8(0x2b), 0x21 },
	{ CCI_REG8(0x2c), 0x04 },
	{ CCI_REG8(0x2d), 0x01 },
	{ CCI_REG8(0x2e), 0x15 },
	{ CCI_REG8(0x2f), 0x44 },
	{ CCI_REG8(0x41), 0xcc },
	{ CCI_REG8(0x42), 0x03 },
	{ CCI_REG8(0x39), 0x90 },
	{ CCI_REG8(0x1d), 0xff },
	{ CCI_REG8(0x1e), 0x9f },
	{ CCI_REG8(0x6c), 0x90 },
	{ CCI_REG8(0x30), 0x8c },
	{ CCI_REG8(0x31), 0x0c },
	{ CCI_REG8(0x32), 0xf0 },
	{ CCI_REG8(0x33), 0x0c },
	{ CCI_REG8(0x34), 0x1f },
	{ CCI_REG8(0x35), 0xe3 },
	{ CCI_REG8(0x36), 0x0e },
	{ CCI_REG8(0x37), 0x34 },
	{ CCI_REG8(0x38), 0x13 },
	{ CCI_REG8(0x3a), 0x08 },
	{ CCI_REG8(0x3b), 0x30 },
	{ CCI_REG8(0x3c), 0xc0 },
	{ CCI_REG8(0x3d), 0x00 },
	{ CCI_REG8(0x3e), 0x00 },
	{ CCI_REG8(0x3f), 0x00 },
	{ CCI_REG8(0x40), 0x00 },
	{ CCI_REG8(0x6f), 0x03 },
	{ CCI_REG8(0x0d), 0x14 },
	{ CCI_REG8(0x56), 0x32 },
	{ CCI_REG8(0x5a), 0x20 },
	{ CCI_REG8(0x5b), 0xb3 },
	{ CCI_REG8(0x5c), 0xf7 },
	{ CCI_REG8(0x5d), 0xf0 },
	{ CCI_REG8(0x62), 0x80 },
	{ CCI_REG8(0x63), 0x80 },
	{ CCI_REG8(0x64), 0x00 },
	{ CCI_REG8(0x67), 0x75 },
	{ CCI_REG8(0x68), 0x04 },
	{ CCI_REG8(0x6a), 0x4d },
	{ CCI_REG8(0x8f), 0x18 },
	{ CCI_REG8(0x91), 0x04 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x59), 0x97 },
	{ CCI_REG8(0x4a), 0x05 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0x50), 0x02 },
	{ CCI_REG8(0x47), 0x22 },
	{ CCI_REG8(0x7e), 0xcd },
	{ CCI_REG8(0x7f), 0x52 },
	{ CCI_REG8(0x7b), 0x57 },
	{ CCI_REG8(0x7c), 0x28 },
	{ CCI_REG8(0x80), 0x00 },
	{ CCI_REG8(0x13), 0x81 },
	{ CCI_REG8(0x93), 0x5c },
	{ CCI_REG8(0x45), 0x89 },
};

/* After a 500 ms settle */
static const struct cci_reg_sequence jxf22_regs_b[] = {
	{ CCI_REG8(0x45), 0x09 },
	{ CCI_REG8(0x1f), 0x01 },
};

static const char * const jxf22_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct jxf22 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(jxf22_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct jxf22 *to_jxf22(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jxf22, sd);
}

/* The register of the largest gain step not above a Q10 request */
static u8 jxf22_gain_reg(u32 gain)
{
	unsigned int octave, mant;

	gain = clamp_t(u32, gain, JXF22_GAIN_UNITY, JXF22_GAIN_MAX);
	octave = ilog2(gain / JXF22_GAIN_UNITY);
	mant = (gain << 4 >> octave) / JXF22_GAIN_UNITY - 16;

	return octave << 4 | min(mant, 15u);
}

static u32 jxf22_gain_of_reg(u8 reg)
{
	return ((16 + (reg & 15)) << (reg >> 4)) * (JXF22_GAIN_UNITY / 16);
}

static int jxf22_set_gain(struct jxf22 *jxf22, u32 gain)
{
	return cci_write(jxf22->regmap, JXF22_REG_AGAIN, jxf22_gain_reg(gain) & 0x7f, NULL);
}

static int jxf22_set_vts(struct jxf22 *jxf22, u32 vts)
{
	u64 val;
	int ret = 0;

	cci_write(jxf22->regmap, JXF22_REG_GRP_ADDR_L, JXF22_VTS_L_ADDR, &ret);
	cci_write(jxf22->regmap, JXF22_REG_GRP_DATA_L, vts & 0xff, &ret);
	cci_write(jxf22->regmap, JXF22_REG_GRP_ADDR_H, JXF22_VTS_H_ADDR, &ret);
	cci_write(jxf22->regmap, JXF22_REG_GRP_DATA_H, vts >> 8, &ret);
	cci_read(jxf22->regmap, JXF22_REG_GROUP, &val, &ret);
	/* Takes effect at the next frame; the bit clears itself */
	cci_write(jxf22->regmap, JXF22_REG_GROUP, val | JXF22_GROUP_LATCH, &ret);

	return ret;
}

static int jxf22_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = jxf22_gain_of_reg(jxf22_gain_reg(ctrl->val));

	return 0;
}

static int jxf22_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jxf22 *jxf22 = container_of(ctrl->handler, struct jxf22, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = JXF22_HEIGHT + ctrl->val - JXF22_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(jxf22->exposure,
					       jxf22->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, jxf22->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(jxf22->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(jxf22->regmap, JXF22_REG_EXPOSURE_L, ctrl->val & 0xff, &ret);
		cci_write(jxf22->regmap, JXF22_REG_EXPOSURE_H, ctrl->val >> 8, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = jxf22_set_gain(jxf22, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = jxf22_set_vts(jxf22, JXF22_HEIGHT + ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(jxf22->dev);

	return ret;
}

static const struct v4l2_ctrl_ops jxf22_ctrl_ops = {
	.try_ctrl = jxf22_try_ctrl,
	.s_ctrl = jxf22_set_ctrl,
};

static int jxf22_init_controls(struct jxf22 *jxf22)
{
	struct v4l2_ctrl_handler *hdl = &jxf22->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, JXF22_PIXEL_RATE,
			  JXF22_PIXEL_RATE, 1, JXF22_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &jxf22_ctrl_ops, V4L2_CID_HBLANK,
				 JXF22_HTS - JXF22_WIDTH,
				 JXF22_HTS - JXF22_WIDTH, 1,
				 JXF22_HTS - JXF22_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	jxf22->vblank = v4l2_ctrl_new_std(hdl, &jxf22_ctrl_ops, V4L2_CID_VBLANK,
					  JXF22_VTS_MIN - JXF22_HEIGHT,
					  JXF22_VTS_MAX - JXF22_HEIGHT, 1,
					  JXF22_VTS_DEF - JXF22_HEIGHT);

	jxf22->exposure = v4l2_ctrl_new_std(hdl, &jxf22_ctrl_ops,
					    V4L2_CID_EXPOSURE,
					    JXF22_EXPOSURE_MIN,
					    JXF22_VTS_DEF - JXF22_EXPOSURE_MARGIN,
					    1,
					    JXF22_VTS_DEF - JXF22_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &jxf22_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  JXF22_GAIN_UNITY, JXF22_GAIN_MAX, 1, JXF22_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(jxf22->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &jxf22_ctrl_ops, &props);
	if (ret)
		goto err_free;

	jxf22->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int jxf22_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxf22 *jxf22 = to_jxf22(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(jxf22->supplies),
				    jxf22->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(jxf22->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(jxf22->supplies),
				       jxf22->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(jxf22->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(jxf22->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(jxf22->reset_gpio, 1);
	fsleep(40000);
	gpiod_set_value_cansleep(jxf22->reset_gpio, 0);
	fsleep(100000);

	return 0;
}

static int jxf22_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxf22 *jxf22 = to_jxf22(sd);

	gpiod_set_value_cansleep(jxf22->reset_gpio, 1);
	gpiod_set_value_cansleep(jxf22->pwdn_gpio, 1);
	clk_disable_unprepare(jxf22->xclk);
	regulator_bulk_disable(ARRAY_SIZE(jxf22->supplies), jxf22->supplies);

	return 0;
}

static int jxf22_identify(struct jxf22 *jxf22)
{
	u64 hi, lo;
	int ret = 0;

	cci_read(jxf22->regmap, JXF22_REG_CHIP_ID_H, &hi, &ret);
	cci_read(jxf22->regmap, JXF22_REG_CHIP_ID_L, &lo, &ret);
	if (ret)
		return dev_err_probe(jxf22->dev, ret, "failed to read chip id\n");

	if ((hi << 8 | lo) != JXF22_CHIP_ID)
		return dev_err_probe(jxf22->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", hi << 8 | lo);

	return 0;
}

static int jxf22_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct jxf22 *jxf22 = to_jxf22(sd);
	int ret;

	ret = pm_runtime_resume_and_get(jxf22->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(jxf22->regmap, jxf22_regs_a,
				  ARRAY_SIZE(jxf22_regs_a), NULL);
	if (ret)
		goto err_put;

	msleep(500);

	ret = cci_multi_reg_write(jxf22->regmap, jxf22_regs_b,
				  ARRAY_SIZE(jxf22_regs_b), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&jxf22->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(jxf22->dev);

	return ret;
}

static int jxf22_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct jxf22 *jxf22 = to_jxf22(sd);
	int ret;

	ret = cci_write(jxf22->regmap, JXF22_REG_MODE, JXF22_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(jxf22->dev);

	return ret;
}

static void jxf22_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = JXF22_WIDTH;
	fmt->height = JXF22_HEIGHT;
	fmt->code = JXF22_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int jxf22_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	jxf22_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = JXF22_WIDTH;
	crop->height = JXF22_HEIGHT;

	return 0;
}

static int jxf22_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	jxf22_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int jxf22_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = JXF22_MBUS_CODE;

	return 0;
}

static int jxf22_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != JXF22_MBUS_CODE)
		return -EINVAL;

	fse->min_width = JXF22_WIDTH;
	fse->max_width = JXF22_WIDTH;
	fse->min_height = JXF22_HEIGHT;
	fse->max_height = JXF22_HEIGHT;

	return 0;
}

static int jxf22_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = JXF22_WIDTH;
		sel->r.height = JXF22_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops jxf22_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops jxf22_pad_ops = {
	.enum_mbus_code = jxf22_enum_mbus_code,
	.enum_frame_size = jxf22_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = jxf22_set_fmt,
	.get_selection = jxf22_get_selection,
	.enable_streams = jxf22_enable_streams,
	.disable_streams = jxf22_disable_streams,
};

static const struct v4l2_subdev_ops jxf22_subdev_ops = {
	.video = &jxf22_video_ops,
	.pad = &jxf22_pad_ops,
};

static const struct v4l2_subdev_internal_ops jxf22_internal_ops = {
	.init_state = jxf22_init_state,
};

static int jxf22_check_endpoint(struct jxf22 *jxf22)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(jxf22->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(jxf22->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(jxf22->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(jxf22->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int jxf22_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jxf22 *jxf22;
	unsigned int i;
	int ret;

	jxf22 = devm_kzalloc(dev, sizeof(*jxf22), GFP_KERNEL);
	if (!jxf22)
		return -ENOMEM;

	jxf22->dev = dev;

	ret = jxf22_check_endpoint(jxf22);
	if (ret)
		return ret;

	jxf22->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(jxf22->regmap))
		return dev_err_probe(dev, PTR_ERR(jxf22->regmap),
				     "failed to init CCI\n");

	jxf22->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						      JXF22_XCLK_FREQ);
	if (IS_ERR(jxf22->xclk))
		return dev_err_probe(dev, PTR_ERR(jxf22->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(jxf22_supply_names); i++)
		jxf22->supplies[i].supply = jxf22_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(jxf22->supplies),
				      jxf22->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	jxf22->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(jxf22->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(jxf22->reset_gpio),
				     "failed to get reset gpio\n");

	jxf22->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(jxf22->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(jxf22->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&jxf22->sd, client, &jxf22_subdev_ops);
	jxf22->sd.internal_ops = &jxf22_internal_ops;
	jxf22->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	jxf22->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	jxf22->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&jxf22->sd.entity, 1, &jxf22->pad);
	if (ret)
		return ret;

	ret = jxf22_init_controls(jxf22);
	if (ret)
		goto err_entity;

	jxf22->sd.state_lock = jxf22->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&jxf22->sd);
	if (ret)
		goto err_ctrls;

	ret = jxf22_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = jxf22_identify(jxf22);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&jxf22->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	jxf22_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&jxf22->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&jxf22->ctrls);
err_entity:
	media_entity_cleanup(&jxf22->sd.entity);

	return ret;
}

static void jxf22_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jxf22 *jxf22 = to_jxf22(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&jxf22->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jxf22_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(jxf22_pm_ops, jxf22_power_off,
				 jxf22_power_on, NULL);

static const struct of_device_id jxf22_of_match[] = {
	{ .compatible = "soi,jxf22" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jxf22_of_match);

static struct i2c_driver jxf22_driver = {
	.driver = {
		.name = "jxf22",
		.of_match_table = jxf22_of_match,
		.pm = pm_ptr(&jxf22_pm_ops),
	},
	.probe = jxf22_probe,
	.remove = jxf22_remove,
};
module_i2c_driver(jxf22_driver);

MODULE_DESCRIPTION("SOI JXF22 image sensor driver");
MODULE_LICENSE("GPL");
