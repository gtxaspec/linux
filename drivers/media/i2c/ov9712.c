// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the OmniVision OV9712 1280x800 RAW10 DVP image sensor
 *
 * The register sequence and the analogue gain steps are those of the
 * sensor vendor's driver. Analogue gain is exposed in linear Q10 units
 * (1024 = 1.0x) and the driver rounds a request down to the nearest step
 * the sensor has, so a consumer reads back the gain the sensor really has.
 *
 * Copyright 2026 gtxaspec
 */

#include <linux/array_size.h>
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

#define OV9712_REG_AGAIN		CCI_REG8(0x00)
#define OV9712_REG_EXPOSURE_L		CCI_REG8(0x10)
#define OV9712_REG_EXPOSURE_H		CCI_REG8(0x16)
#define OV9712_REG_CHIP_ID_H		CCI_REG8(0x0a)
#define OV9712_REG_CHIP_ID_L		CCI_REG8(0x0b)
#define OV9712_REG_SCCB_SYS		CCI_REG8(0x12)
#define OV9712_SCCB_RESET		0x80
#define OV9712_REG_VTS_L		CCI_REG8(0x3d)
#define OV9712_REG_VTS_H		CCI_REG8(0x3e)
#define OV9712_CHIP_ID			0x9711
#define OV9712_REG_OUTPUT		CCI_REG8(0x09)
#define OV9712_OUTPUT_OFF		0x10

#define OV9712_WIDTH			1280
#define OV9712_HEIGHT			800
#define OV9712_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define OV9712_XCLK_FREQ		(24 * HZ_PER_MHZ)
#define OV9712_PIXEL_RATE		(42 * HZ_PER_MHZ)
#define OV9712_HTS			1688
#define OV9712_VTS_DEF			995
#define OV9712_VTS_MAX			0xffff
#define OV9712_EXPOSURE_MIN		1
#define OV9712_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The steps are those of the vendor driver: the register is a coarse stage
 * in bits 7:4 and a fine step in bits 3:0.
 */
#define OV9712_GAIN_UNITY		1024

struct ov9712_gain {
	u16 gain;
	u8 reg;
};

static const struct ov9712_gain ov9712_gains[] = {
	{ 1024, 0x00 },
	{ 1109, 0x01 },
	{ 1175, 0x02 },
	{ 1240, 0x03 },
	{ 1305, 0x04 },
	{ 1370, 0x05 },
	{ 1436, 0x06 },
	{ 1501, 0x07 },
	{ 1566, 0x08 },
	{ 1631, 0x09 },
	{ 1697, 0x0a },
	{ 1762, 0x0b },
	{ 1827, 0x0c },
	{ 1893, 0x0d },
	{ 1958, 0x0e },
	{ 2023, 0x0f },
	{ 2088, 0x10 },
	{ 2219, 0x11 },
	{ 2349, 0x12 },
	{ 2480, 0x13 },
	{ 2610, 0x14 },
	{ 2741, 0x15 },
	{ 2871, 0x16 },
	{ 3002, 0x17 },
	{ 3132, 0x18 },
	{ 3263, 0x19 },
	{ 3394, 0x1a },
	{ 3524, 0x1b },
	{ 3655, 0x1c },
	{ 3785, 0x1d },
	{ 3916, 0x1e },
	{ 4046, 0x1f },
	{ 4177, 0x30 },
	{ 4438, 0x31 },
	{ 4699, 0x32 },
	{ 4960, 0x33 },
	{ 5221, 0x34 },
	{ 5482, 0x35 },
	{ 5743, 0x36 },
	{ 6004, 0x37 },
	{ 6265, 0x38 },
	{ 6526, 0x39 },
	{ 6787, 0x3a },
	{ 7048, 0x3b },
	{ 7309, 0x3c },
	{ 7570, 0x3d },
	{ 7831, 0x3e },
	{ 8092, 0x3f },
	{ 8353, 0x70 },
	{ 8875, 0x71 },
	{ 9397, 0x72 },
	{ 9920, 0x73 },
	{ 10442, 0x74 },
	{ 10964, 0x75 },
	{ 11486, 0x76 },
	{ 12008, 0x77 },
	{ 12530, 0x78 },
	{ 13052, 0x79 },
	{ 13574, 0x7a },
	{ 14096, 0x7b },
	{ 14618, 0x7c },
	{ 15140, 0x7d },
	{ 15662, 0x7e },
	{ 16185, 0x7f },
	{ 16707, 0xf0 },
	{ 17751, 0xf1 },
	{ 18795, 0xf2 },
	{ 19839, 0xf3 },
	{ 20883, 0xf4 },
	{ 21927, 0xf5 },
	{ 22972, 0xf6 },
	{ 24016, 0xf7 },
	{ 25060, 0xf8 },
	{ 26104, 0xf9 },
	{ 27148, 0xfa },
	{ 28192, 0xfb },
	{ 29236, 0xfc },
	{ 30281, 0xfd },
	{ 31325, 0xfe },
	{ 32369, 0xff },
};

/* 1280x800, 24 MHz xclk, 42 MHz pixel clock, 25 fps, after the software reset */
static const struct cci_reg_sequence ov9712_800p_regs[] = {
	{ CCI_REG8(0x09), 0x10 },
	{ CCI_REG8(0x1e), 0x07 },
	{ CCI_REG8(0x5f), 0x18 },
	{ CCI_REG8(0x69), 0x04 },
	{ CCI_REG8(0x65), 0x2a },
	{ CCI_REG8(0x68), 0x0a },
	{ CCI_REG8(0x39), 0x28 },
	{ CCI_REG8(0x4d), 0x90 },
	{ CCI_REG8(0xc1), 0x80 },
	{ CCI_REG8(0x0c), 0x30 },
	{ CCI_REG8(0x6d), 0x02 },
	{ CCI_REG8(0x96), 0x01 },
	{ CCI_REG8(0xbc), 0x68 },
	{ CCI_REG8(0x12), 0x00 },
	{ CCI_REG8(0x3b), 0x00 },
	{ CCI_REG8(0x97), 0x80 },
	{ CCI_REG8(0x17), 0x25 },
	{ CCI_REG8(0x18), 0xa2 },
	{ CCI_REG8(0x19), 0x01 },
	{ CCI_REG8(0x1a), 0xca },
	{ CCI_REG8(0x03), 0x0a },
	{ CCI_REG8(0x32), 0x07 },
	{ CCI_REG8(0x98), 0x00 },
	{ CCI_REG8(0x99), 0x00 },
	{ CCI_REG8(0x9a), 0x00 },
	{ CCI_REG8(0x57), 0x00 },
	{ CCI_REG8(0x58), 0xc8 },
	{ CCI_REG8(0x59), 0xa0 },
	{ CCI_REG8(0x4c), 0x13 },
	{ CCI_REG8(0x4b), 0x36 },
	{ CCI_REG8(0x3d), 0xe3 },
	{ CCI_REG8(0x3e), 0x03 },
	{ CCI_REG8(0x3d), 0xc4 },
	{ CCI_REG8(0x3e), 0x0a },
	{ CCI_REG8(0xbd), 0xa0 },
	{ CCI_REG8(0xbe), 0xc8 },
	{ CCI_REG8(0x41), 0x84 },
	{ CCI_REG8(0x4e), 0x55 },
	{ CCI_REG8(0x4f), 0x55 },
	{ CCI_REG8(0x50), 0x55 },
	{ CCI_REG8(0x51), 0x55 },
	{ CCI_REG8(0x24), 0x55 },
	{ CCI_REG8(0x25), 0x40 },
	{ CCI_REG8(0x26), 0xa1 },
	{ CCI_REG8(0x5c), 0x52 },
	{ CCI_REG8(0x5d), 0x00 },
	{ CCI_REG8(0x5d), 0x00 },
	{ CCI_REG8(0x11), 0x01 },
	{ CCI_REG8(0x2a), 0x98 },
	{ CCI_REG8(0x2b), 0x06 },
	{ CCI_REG8(0x2d), 0x00 },
	{ CCI_REG8(0x2e), 0x00 },
	{ CCI_REG8(0x13), 0x80 },
	{ CCI_REG8(0x14), 0x40 },
	{ CCI_REG8(0x4a), 0x00 },
	{ CCI_REG8(0x49), 0xce },
	{ CCI_REG8(0x22), 0x03 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x60), 0x9d },
	{ CCI_REG8(0x10), 0x10 },
	{ CCI_REG8(0x16), 0x10 },
	{ CCI_REG8(0x00), 0x0f },
	{ CCI_REG8(0x10), 0x00 },
	{ CCI_REG8(0x16), 0x01 },
	{ CCI_REG8(0x00), 0x00 },
	{ CCI_REG8(0x38), 0x00 },
	{ CCI_REG8(0x01), 0x40 },
	{ CCI_REG8(0x02), 0x40 },
	{ CCI_REG8(0x05), 0x40 },
	{ CCI_REG8(0x06), 0x00 },
	{ CCI_REG8(0x07), 0x00 },
};

static const char * const ov9712_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct ov9712 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov9712_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct ov9712 *to_ov9712(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov9712, sd);
}

static const struct ov9712_gain *ov9712_gain_floor(u32 gain)
{
	unsigned int i;

	for (i = ARRAY_SIZE(ov9712_gains) - 1; i > 0; i--)
		if (ov9712_gains[i].gain <= gain)
			break;

	return &ov9712_gains[i];
}

static int ov9712_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = ov9712_gain_floor(ctrl->val)->gain;

	return 0;
}

static int ov9712_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov9712 *ov9712 = container_of(ctrl->handler, struct ov9712, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = OV9712_HEIGHT + ctrl->val - OV9712_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(ov9712->exposure,
					       ov9712->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, ov9712->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(ov9712->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(ov9712->regmap, OV9712_REG_EXPOSURE_L, ctrl->val & 0xff, &ret);
		cci_write(ov9712->regmap, OV9712_REG_EXPOSURE_H, ctrl->val >> 8, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(ov9712->regmap, OV9712_REG_AGAIN,
			  ov9712_gain_floor(ctrl->val)->reg & 0x7f, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(ov9712->regmap, OV9712_REG_VTS_L,
			  (OV9712_HEIGHT + ctrl->val) & 0xff, &ret);
		cci_write(ov9712->regmap, OV9712_REG_VTS_H,
			  (OV9712_HEIGHT + ctrl->val) >> 8, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(ov9712->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov9712_ctrl_ops = {
	.try_ctrl = ov9712_try_ctrl,
	.s_ctrl = ov9712_set_ctrl,
};

static int ov9712_init_controls(struct ov9712 *ov9712)
{
	struct v4l2_ctrl_handler *hdl = &ov9712->ctrls;
	const struct ov9712_gain *last = &ov9712_gains[ARRAY_SIZE(ov9712_gains) - 1];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, OV9712_PIXEL_RATE,
			  OV9712_PIXEL_RATE, 1, OV9712_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &ov9712_ctrl_ops, V4L2_CID_HBLANK,
				 OV9712_HTS - OV9712_WIDTH,
				 OV9712_HTS - OV9712_WIDTH, 1,
				 OV9712_HTS - OV9712_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov9712->vblank = v4l2_ctrl_new_std(hdl, &ov9712_ctrl_ops, V4L2_CID_VBLANK,
					   OV9712_VTS_DEF - OV9712_HEIGHT,
					   OV9712_VTS_MAX - OV9712_HEIGHT, 1,
					   OV9712_VTS_DEF - OV9712_HEIGHT);

	ov9712->exposure = v4l2_ctrl_new_std(hdl, &ov9712_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     OV9712_EXPOSURE_MIN,
					     OV9712_VTS_DEF - OV9712_EXPOSURE_MARGIN,
					     1,
					     OV9712_VTS_DEF - OV9712_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &ov9712_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV9712_GAIN_UNITY, last->gain, 1, OV9712_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(ov9712->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &ov9712_ctrl_ops, &props);
	if (ret)
		goto err_free;

	ov9712->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int ov9712_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov9712 *ov9712 = to_ov9712(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ov9712->supplies),
				    ov9712->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ov9712->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(ov9712->supplies),
				       ov9712->supplies);
		return ret;
	}

	/* Same pulses as the vendor driver: reset, then power down */
	gpiod_set_value_cansleep(ov9712->reset_gpio, 0);
	fsleep(20000);
	gpiod_set_value_cansleep(ov9712->reset_gpio, 1);
	fsleep(20000);
	gpiod_set_value_cansleep(ov9712->reset_gpio, 0);
	fsleep(1000);

	gpiod_set_value_cansleep(ov9712->pwdn_gpio, 1);
	fsleep(150000);
	gpiod_set_value_cansleep(ov9712->pwdn_gpio, 0);
	fsleep(10000);

	return 0;
}

static int ov9712_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov9712 *ov9712 = to_ov9712(sd);

	gpiod_set_value_cansleep(ov9712->reset_gpio, 1);
	gpiod_set_value_cansleep(ov9712->pwdn_gpio, 1);
	clk_disable_unprepare(ov9712->xclk);
	regulator_bulk_disable(ARRAY_SIZE(ov9712->supplies), ov9712->supplies);

	return 0;
}

static int ov9712_identify(struct ov9712 *ov9712)
{
	u64 hi, lo;
	int ret = 0;

	cci_read(ov9712->regmap, OV9712_REG_CHIP_ID_H, &hi, &ret);
	cci_read(ov9712->regmap, OV9712_REG_CHIP_ID_L, &lo, &ret);
	if (ret)
		return dev_err_probe(ov9712->dev, ret, "failed to read chip id\n");

	if ((hi << 8 | lo) != OV9712_CHIP_ID)
		return dev_err_probe(ov9712->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", hi << 8 | lo);

	return 0;
}

/*
 * The vendor driver has no stream on/off sequence: the sensor outputs from
 * the end of the register table until it is powered off.
 */
static int ov9712_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct ov9712 *ov9712 = to_ov9712(sd);
	int ret;

	ret = pm_runtime_resume_and_get(ov9712->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(ov9712->regmap, OV9712_REG_SCCB_SYS, OV9712_SCCB_RESET, NULL);
	if (ret)
		goto err_put;

	fsleep(10000);

	ret = cci_multi_reg_write(ov9712->regmap, ov9712_800p_regs,
				  ARRAY_SIZE(ov9712_800p_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&ov9712->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(ov9712->dev);

	return ret;
}

static int ov9712_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov9712 *ov9712 = to_ov9712(sd);
	int ret;

	ret = cci_write(ov9712->regmap, OV9712_REG_OUTPUT, OV9712_OUTPUT_OFF, NULL);
	pm_runtime_put_autosuspend(ov9712->dev);

	return ret;
}

static void ov9712_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = OV9712_WIDTH;
	fmt->height = OV9712_HEIGHT;
	fmt->code = OV9712_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov9712_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	ov9712_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = OV9712_WIDTH;
	crop->height = OV9712_HEIGHT;

	return 0;
}

static int ov9712_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	ov9712_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int ov9712_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = OV9712_MBUS_CODE;

	return 0;
}

static int ov9712_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != OV9712_MBUS_CODE)
		return -EINVAL;

	fse->min_width = OV9712_WIDTH;
	fse->max_width = OV9712_WIDTH;
	fse->min_height = OV9712_HEIGHT;
	fse->max_height = OV9712_HEIGHT;

	return 0;
}

static int ov9712_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = OV9712_WIDTH;
		sel->r.height = OV9712_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops ov9712_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov9712_pad_ops = {
	.enum_mbus_code = ov9712_enum_mbus_code,
	.enum_frame_size = ov9712_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov9712_set_fmt,
	.get_selection = ov9712_get_selection,
	.enable_streams = ov9712_enable_streams,
	.disable_streams = ov9712_disable_streams,
};

static const struct v4l2_subdev_ops ov9712_subdev_ops = {
	.video = &ov9712_video_ops,
	.pad = &ov9712_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov9712_internal_ops = {
	.init_state = ov9712_init_state,
};

static int ov9712_check_endpoint(struct ov9712 *ov9712)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(ov9712->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(ov9712->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(ov9712->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(ov9712->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int ov9712_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov9712 *ov9712;
	unsigned int i;
	int ret;

	ov9712 = devm_kzalloc(dev, sizeof(*ov9712), GFP_KERNEL);
	if (!ov9712)
		return -ENOMEM;

	ov9712->dev = dev;

	ret = ov9712_check_endpoint(ov9712);
	if (ret)
		return ret;

	ov9712->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(ov9712->regmap))
		return dev_err_probe(dev, PTR_ERR(ov9712->regmap),
				     "failed to init CCI\n");

	ov9712->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       OV9712_XCLK_FREQ);
	if (IS_ERR(ov9712->xclk))
		return dev_err_probe(dev, PTR_ERR(ov9712->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(ov9712_supply_names); i++)
		ov9712->supplies[i].supply = ov9712_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov9712->supplies),
				      ov9712->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ov9712->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov9712->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ov9712->reset_gpio),
				     "failed to get reset gpio\n");

	ov9712->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(ov9712->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(ov9712->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&ov9712->sd, client, &ov9712_subdev_ops);
	ov9712->sd.internal_ops = &ov9712_internal_ops;
	ov9712->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov9712->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov9712->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov9712->sd.entity, 1, &ov9712->pad);
	if (ret)
		return ret;

	ret = ov9712_init_controls(ov9712);
	if (ret)
		goto err_entity;

	ov9712->sd.state_lock = ov9712->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&ov9712->sd);
	if (ret)
		goto err_ctrls;

	ret = ov9712_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = ov9712_identify(ov9712);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&ov9712->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	ov9712_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&ov9712->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&ov9712->ctrls);
err_entity:
	media_entity_cleanup(&ov9712->sd.entity);

	return ret;
}

static void ov9712_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov9712 *ov9712 = to_ov9712(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ov9712->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		ov9712_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov9712_pm_ops, ov9712_power_off,
				 ov9712_power_on, NULL);

static const struct of_device_id ov9712_of_match[] = {
	{ .compatible = "ovti,ov9712" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ov9712_of_match);

static struct i2c_driver ov9712_driver = {
	.driver = {
		.name = "ov9712",
		.of_match_table = ov9712_of_match,
		.pm = pm_ptr(&ov9712_pm_ops),
	},
	.probe = ov9712_probe,
	.remove = ov9712_remove,
};
module_i2c_driver(ov9712_driver);

MODULE_DESCRIPTION("OmniVision OV9712 image sensor driver");
MODULE_LICENSE("GPL");
