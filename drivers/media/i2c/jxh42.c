// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SOI JXH42 1280x720 RAW10 DVP image sensor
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

#define JXH42_REG_AGAIN			CCI_REG8(0x00)
#define JXH42_REG_EXPOSURE_L		CCI_REG8(0x01)
#define JXH42_REG_EXPOSURE_H		CCI_REG8(0x02)
#define JXH42_REG_CHIP_ID_H		CCI_REG8(0x0a)
#define JXH42_REG_CHIP_ID_L		CCI_REG8(0x0b)
#define JXH42_REG_GROUP			CCI_REG8(0x1f)
#define JXH42_GROUP_LATCH		BIT(7)
/* A register write through the group mechanism: address, then data */
#define JXH42_REG_GRP_ADDR_L		CCI_REG8(0xc0)
#define JXH42_REG_GRP_DATA_L		CCI_REG8(0xc1)
#define JXH42_REG_GRP_ADDR_H		CCI_REG8(0xc2)
#define JXH42_REG_GRP_DATA_H		CCI_REG8(0xc3)
#define JXH42_VTS_L_ADDR		0x22
#define JXH42_VTS_H_ADDR		0x23
#define JXH42_CHIP_ID			0xa042
#define JXH42_REG_MODE			CCI_REG8(0x12)
#define JXH42_MODE_STANDBY		0x40

#define JXH42_WIDTH			1280
#define JXH42_HEIGHT			720
#define JXH42_MBUS_CODE			MEDIA_BUS_FMT_SGBRG10_1X10
#define JXH42_XCLK_FREQ			(24 * HZ_PER_MHZ)
#define JXH42_PIXEL_RATE		(36000 * HZ_PER_KHZ)
#define JXH42_HTS			1600
#define JXH42_VTS_MIN			750
#define JXH42_VTS_DEF			900
#define JXH42_VTS_MAX			0xffff
#define JXH42_EXPOSURE_MIN		2
#define JXH42_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain register is an octave in bits 6:4 and sixteenths of it in 3:0:
 * gain = 2^(reg >> 4) * (1 + (reg & 15) / 16).
 */
#define JXH42_GAIN_UNITY		1024
#define JXH42_GAIN_REG_MAX		0x4f
#define JXH42_GAIN_MAX			31744

/* 720p, 24 MHz xclk, 36 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence jxh42_regs_a[] = {
	{ CCI_REG8(0x12), 0x40 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0x0d), 0x40 },
	{ CCI_REG8(0x1f), 0x04 },
	{ CCI_REG8(0x0e), 0x1d },
	{ CCI_REG8(0x0f), 0x09 },
	{ CCI_REG8(0x10), 0x1e },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x20), 0x40 },
	{ CCI_REG8(0x21), 0x06 },
	{ CCI_REG8(0x22), 0x84 },
	{ CCI_REG8(0x23), 0x03 },
	{ CCI_REG8(0x24), 0x00 },
	{ CCI_REG8(0x25), 0xd0 },
	{ CCI_REG8(0x26), 0x25 },
	{ CCI_REG8(0x28), 0x0d },
	{ CCI_REG8(0x29), 0x01 },
	{ CCI_REG8(0x2a), 0x24 },
	{ CCI_REG8(0x2b), 0x29 },
	{ CCI_REG8(0x2d), 0x00 },
	{ CCI_REG8(0x2e), 0xb9 },
	{ CCI_REG8(0x2f), 0x00 },
	{ CCI_REG8(0x30), 0x92 },
	{ CCI_REG8(0x31), 0x0a },
	{ CCI_REG8(0x32), 0xaa },
	{ CCI_REG8(0x33), 0x14 },
	{ CCI_REG8(0x34), 0x38 },
	{ CCI_REG8(0x35), 0x54 },
	{ CCI_REG8(0x42), 0x41 },
	{ CCI_REG8(0x43), 0x50 },
	{ CCI_REG8(0x1d), 0xff },
	{ CCI_REG8(0x1e), 0x9f },
	{ CCI_REG8(0x6c), 0x90 },
	{ CCI_REG8(0x73), 0xb3 },
	{ CCI_REG8(0x70), 0x68 },
	{ CCI_REG8(0x76), 0x40 },
	{ CCI_REG8(0x77), 0x06 },
	{ CCI_REG8(0x71), 0x4a },
	{ CCI_REG8(0x72), 0x48 },
	{ CCI_REG8(0x6d), 0xa2 },
	{ CCI_REG8(0x48), 0x40 },
	{ CCI_REG8(0x60), 0xa4 },
	{ CCI_REG8(0x61), 0xff },
	{ CCI_REG8(0x62), 0x40 },
	{ CCI_REG8(0x65), 0x00 },
	{ CCI_REG8(0x66), 0x20 },
	{ CCI_REG8(0x67), 0x30 },
	{ CCI_REG8(0x68), 0x04 },
	{ CCI_REG8(0x69), 0x74 },
	{ CCI_REG8(0x6f), 0x24 },
	{ CCI_REG8(0x6a), 0x09 },
	{ CCI_REG8(0x13), 0x87 },
	{ CCI_REG8(0x14), 0x80 },
	{ CCI_REG8(0x16), 0xc0 },
	{ CCI_REG8(0x17), 0x40 },
	{ CCI_REG8(0x18), 0xbb },
	{ CCI_REG8(0x38), 0x35 },
	{ CCI_REG8(0x39), 0x98 },
	{ CCI_REG8(0x4a), 0x03 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0x00), 0x00 },
};

static const char * const jxh42_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct jxh42 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(jxh42_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct jxh42 *to_jxh42(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jxh42, sd);
}

/* The register of the largest gain step not above a Q10 request */
static u8 jxh42_gain_reg(u32 gain)
{
	unsigned int octave, mant;

	gain = clamp_t(u32, gain, JXH42_GAIN_UNITY, JXH42_GAIN_MAX);
	octave = ilog2(gain / JXH42_GAIN_UNITY);
	mant = (gain << 4 >> octave) / JXH42_GAIN_UNITY - 16;

	return octave << 4 | min(mant, 15u);
}

static u32 jxh42_gain_of_reg(u8 reg)
{
	return ((16 + (reg & 15)) << (reg >> 4)) * (JXH42_GAIN_UNITY / 16);
}

static int jxh42_set_gain(struct jxh42 *jxh42, u32 gain)
{
	return cci_write(jxh42->regmap, JXH42_REG_AGAIN, jxh42_gain_reg(gain) & 0x7f, NULL);
}

static int jxh42_set_vts(struct jxh42 *jxh42, u32 vts)
{
	u64 val;
	int ret = 0;

	cci_write(jxh42->regmap, JXH42_REG_GRP_ADDR_L, JXH42_VTS_L_ADDR, &ret);
	cci_write(jxh42->regmap, JXH42_REG_GRP_DATA_L, vts & 0xff, &ret);
	cci_write(jxh42->regmap, JXH42_REG_GRP_ADDR_H, JXH42_VTS_H_ADDR, &ret);
	cci_write(jxh42->regmap, JXH42_REG_GRP_DATA_H, vts >> 8, &ret);
	cci_read(jxh42->regmap, JXH42_REG_GROUP, &val, &ret);
	/* Takes effect at the next frame; the bit clears itself */
	cci_write(jxh42->regmap, JXH42_REG_GROUP, val | JXH42_GROUP_LATCH, &ret);

	return ret;
}

static int jxh42_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = jxh42_gain_of_reg(jxh42_gain_reg(ctrl->val));

	return 0;
}

static int jxh42_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jxh42 *jxh42 = container_of(ctrl->handler, struct jxh42, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = JXH42_HEIGHT + ctrl->val - JXH42_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(jxh42->exposure,
					       jxh42->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, jxh42->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(jxh42->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(jxh42->regmap, JXH42_REG_EXPOSURE_L, ctrl->val & 0xff, &ret);
		cci_write(jxh42->regmap, JXH42_REG_EXPOSURE_H, ctrl->val >> 8, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = jxh42_set_gain(jxh42, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		ret = jxh42_set_vts(jxh42, JXH42_HEIGHT + ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(jxh42->dev);

	return ret;
}

static const struct v4l2_ctrl_ops jxh42_ctrl_ops = {
	.try_ctrl = jxh42_try_ctrl,
	.s_ctrl = jxh42_set_ctrl,
};

static int jxh42_init_controls(struct jxh42 *jxh42)
{
	struct v4l2_ctrl_handler *hdl = &jxh42->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, JXH42_PIXEL_RATE,
			  JXH42_PIXEL_RATE, 1, JXH42_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &jxh42_ctrl_ops, V4L2_CID_HBLANK,
				 JXH42_HTS - JXH42_WIDTH,
				 JXH42_HTS - JXH42_WIDTH, 1,
				 JXH42_HTS - JXH42_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	jxh42->vblank = v4l2_ctrl_new_std(hdl, &jxh42_ctrl_ops, V4L2_CID_VBLANK,
					  JXH42_VTS_MIN - JXH42_HEIGHT,
					  JXH42_VTS_MAX - JXH42_HEIGHT, 1,
					  JXH42_VTS_DEF - JXH42_HEIGHT);

	jxh42->exposure = v4l2_ctrl_new_std(hdl, &jxh42_ctrl_ops,
					    V4L2_CID_EXPOSURE,
					    JXH42_EXPOSURE_MIN,
					    JXH42_VTS_DEF - JXH42_EXPOSURE_MARGIN,
					    1,
					    JXH42_VTS_DEF - JXH42_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &jxh42_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  JXH42_GAIN_UNITY, JXH42_GAIN_MAX, 1, JXH42_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(jxh42->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &jxh42_ctrl_ops, &props);
	if (ret)
		goto err_free;

	jxh42->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int jxh42_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxh42 *jxh42 = to_jxh42(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(jxh42->supplies),
				    jxh42->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(jxh42->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(jxh42->supplies),
				       jxh42->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(jxh42->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(jxh42->reset_gpio, 0);
	fsleep(10000);
	gpiod_set_value_cansleep(jxh42->reset_gpio, 1);
	fsleep(40000);
	gpiod_set_value_cansleep(jxh42->reset_gpio, 0);
	fsleep(100000);

	return 0;
}

static int jxh42_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxh42 *jxh42 = to_jxh42(sd);

	gpiod_set_value_cansleep(jxh42->reset_gpio, 1);
	gpiod_set_value_cansleep(jxh42->pwdn_gpio, 1);
	clk_disable_unprepare(jxh42->xclk);
	regulator_bulk_disable(ARRAY_SIZE(jxh42->supplies), jxh42->supplies);

	return 0;
}

static int jxh42_identify(struct jxh42 *jxh42)
{
	u64 hi, lo;
	int ret = 0;

	cci_read(jxh42->regmap, JXH42_REG_CHIP_ID_H, &hi, &ret);
	cci_read(jxh42->regmap, JXH42_REG_CHIP_ID_L, &lo, &ret);
	if (ret)
		return dev_err_probe(jxh42->dev, ret, "failed to read chip id\n");

	if ((hi << 8 | lo) != JXH42_CHIP_ID)
		return dev_err_probe(jxh42->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", hi << 8 | lo);

	return 0;
}

/* The vendor driver tunes a few registers by the silicon version in 0x09 */
static int jxh42_tune_version(struct jxh42 *jxh42)
{
	u64 ver;
	int ret = 0;

	cci_read(jxh42->regmap, CCI_REG8(0x09), &ver, &ret);
	if (ret)
		return ret;

	if (ver == 0x00 || ver == 0x80) {
		cci_write(jxh42->regmap, CCI_REG8(0x27), 0x46, &ret);
		cci_write(jxh42->regmap, CCI_REG8(0x2c), 0x00, &ret);
		cci_write(jxh42->regmap, CCI_REG8(0x63), 0x19, &ret);
	}

	if (ver == 0x81) {
		cci_write(jxh42->regmap, CCI_REG8(0x27), 0x3c, &ret);
		cci_write(jxh42->regmap, CCI_REG8(0x2c), 0x04, &ret);
		cci_write(jxh42->regmap, CCI_REG8(0x63), 0x51, &ret);
	}

	return ret;
}

static int jxh42_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct jxh42 *jxh42 = to_jxh42(sd);
	int ret;

	ret = pm_runtime_resume_and_get(jxh42->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(jxh42->regmap, jxh42_regs_a,
				  ARRAY_SIZE(jxh42_regs_a), NULL);
	if (ret)
		goto err_put;

	ret = jxh42_tune_version(jxh42);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&jxh42->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(jxh42->regmap, JXH42_REG_MODE, 0x00, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(jxh42->dev);

	return ret;
}

static int jxh42_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct jxh42 *jxh42 = to_jxh42(sd);
	int ret;

	ret = cci_write(jxh42->regmap, JXH42_REG_MODE, JXH42_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(jxh42->dev);

	return ret;
}

static void jxh42_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = JXH42_WIDTH;
	fmt->height = JXH42_HEIGHT;
	fmt->code = JXH42_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int jxh42_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	jxh42_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = JXH42_WIDTH;
	crop->height = JXH42_HEIGHT;

	return 0;
}

static int jxh42_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	jxh42_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int jxh42_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = JXH42_MBUS_CODE;

	return 0;
}

static int jxh42_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != JXH42_MBUS_CODE)
		return -EINVAL;

	fse->min_width = JXH42_WIDTH;
	fse->max_width = JXH42_WIDTH;
	fse->min_height = JXH42_HEIGHT;
	fse->max_height = JXH42_HEIGHT;

	return 0;
}

static int jxh42_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = JXH42_WIDTH;
		sel->r.height = JXH42_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops jxh42_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops jxh42_pad_ops = {
	.enum_mbus_code = jxh42_enum_mbus_code,
	.enum_frame_size = jxh42_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = jxh42_set_fmt,
	.get_selection = jxh42_get_selection,
	.enable_streams = jxh42_enable_streams,
	.disable_streams = jxh42_disable_streams,
};

static const struct v4l2_subdev_ops jxh42_subdev_ops = {
	.video = &jxh42_video_ops,
	.pad = &jxh42_pad_ops,
};

static const struct v4l2_subdev_internal_ops jxh42_internal_ops = {
	.init_state = jxh42_init_state,
};

static int jxh42_check_endpoint(struct jxh42 *jxh42)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(jxh42->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(jxh42->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(jxh42->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(jxh42->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int jxh42_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jxh42 *jxh42;
	unsigned int i;
	int ret;

	jxh42 = devm_kzalloc(dev, sizeof(*jxh42), GFP_KERNEL);
	if (!jxh42)
		return -ENOMEM;

	jxh42->dev = dev;

	ret = jxh42_check_endpoint(jxh42);
	if (ret)
		return ret;

	jxh42->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(jxh42->regmap))
		return dev_err_probe(dev, PTR_ERR(jxh42->regmap),
				     "failed to init CCI\n");

	jxh42->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						      JXH42_XCLK_FREQ);
	if (IS_ERR(jxh42->xclk))
		return dev_err_probe(dev, PTR_ERR(jxh42->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(jxh42_supply_names); i++)
		jxh42->supplies[i].supply = jxh42_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(jxh42->supplies),
				      jxh42->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	jxh42->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(jxh42->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(jxh42->reset_gpio),
				     "failed to get reset gpio\n");

	jxh42->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(jxh42->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(jxh42->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&jxh42->sd, client, &jxh42_subdev_ops);
	jxh42->sd.internal_ops = &jxh42_internal_ops;
	jxh42->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	jxh42->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	jxh42->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&jxh42->sd.entity, 1, &jxh42->pad);
	if (ret)
		return ret;

	ret = jxh42_init_controls(jxh42);
	if (ret)
		goto err_entity;

	jxh42->sd.state_lock = jxh42->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&jxh42->sd);
	if (ret)
		goto err_ctrls;

	ret = jxh42_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = jxh42_identify(jxh42);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&jxh42->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	jxh42_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&jxh42->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&jxh42->ctrls);
err_entity:
	media_entity_cleanup(&jxh42->sd.entity);

	return ret;
}

static void jxh42_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jxh42 *jxh42 = to_jxh42(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&jxh42->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jxh42_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(jxh42_pm_ops, jxh42_power_off,
				 jxh42_power_on, NULL);

static const struct of_device_id jxh42_of_match[] = {
	{ .compatible = "soi,jxh42" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jxh42_of_match);

static struct i2c_driver jxh42_driver = {
	.driver = {
		.name = "jxh42",
		.of_match_table = jxh42_of_match,
		.pm = pm_ptr(&jxh42_pm_ops),
	},
	.probe = jxh42_probe,
	.remove = jxh42_remove,
};
module_i2c_driver(jxh42_driver);

MODULE_DESCRIPTION("SOI JXH42 image sensor driver");
MODULE_LICENSE("GPL");
