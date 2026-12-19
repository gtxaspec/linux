// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the OmniVision OS02B10 1920x1080 RAW10 DVP image sensor
 *
 * The register sequence and the analogue gain steps are those of the
 * sensor vendor's driver. Analogue gain is exposed in linear Q10 units
 * (1024 = 1.0x) and the driver rounds a request down to the nearest step
 * the sensor has, so a consumer reads back the gain the sensor really has.
 * The registers are in pages; page 1 holds the ones that change at run
 * time and takes effect when 0x01 is written.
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

#define OS02B10_REG_PAGE			CCI_REG8(0xfd)
#define OS02B10_REG_LATCH			CCI_REG8(0x01)
#define OS02B10_REG_EXPOSURE		CCI_REG16(0x03)
#define OS02B10_REG_AGAIN			CCI_REG8(0x24)
#define OS02B10_REG_VTS_EN		CCI_REG8(0x0d)
#define OS02B10_VTS_EN_SEPARATE		0x10
#define OS02B10_REG_VTS			CCI_REG16(0x0e)
#define OS02B10_REG_CHIP_ID		CCI_REG16(0x02)
#define OS02B10_CHIP_ID			0x2308

#define OS02B10_WIDTH			1920
#define OS02B10_HEIGHT			1080
#define OS02B10_MBUS_CODE			MEDIA_BUS_FMT_SBGGR10_1X10
#define OS02B10_XCLK_FREQ			(24 * HZ_PER_MHZ)
#define OS02B10_PIXEL_RATE		(84000 * HZ_PER_KHZ)
#define OS02B10_HTS			2468
#define OS02B10_VTS_MIN			1135
#define OS02B10_VTS_DEF			1361
#define OS02B10_VTS_MAX			0xffff
#define OS02B10_EXPOSURE_MIN		2
#define OS02B10_EXPOSURE_MARGIN		8

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain register is in 1/32 steps: 0x20 is 1.0x and 0xf8 is 7.75x.
 */
#define OS02B10_GAIN_UNITY		1024
#define OS02B10_GAIN_REG_MIN		0x20
#define OS02B10_GAIN_REG_MAX		0xf8
#define OS02B10_GAIN_STEP			(OS02B10_GAIN_UNITY / OS02B10_GAIN_REG_MIN)
#define OS02B10_GAIN_MAX			(OS02B10_GAIN_REG_MAX * OS02B10_GAIN_STEP)

/* 1080p, 24 MHz xclk, 84 MHz pixel clock, 25 fps */
static const struct cci_reg_sequence os02b10_1080p_regs[] = {
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x1b), 0x00 },
	{ CCI_REG8(0x1d), 0xaa },
	{ CCI_REG8(0x2f), 0x10 },
	{ CCI_REG8(0x30), 0x15 },
	{ CCI_REG8(0x33), 0x81 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x03), 0x01 },
	{ CCI_REG8(0x04), 0x54 },
	{ CCI_REG8(0x05), 0x00 },
	{ CCI_REG8(0x06), 0xf4 },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0x0a), 0xab },
	{ CCI_REG8(0x24), 0xf0 },
	{ CCI_REG8(0x39), 0x08 },
	{ CCI_REG8(0x01), 0x01 },
	{ CCI_REG8(0x11), 0x50 },
	{ CCI_REG8(0x16), 0xe8 },
	{ CCI_REG8(0x19), 0xa1 },
	{ CCI_REG8(0x1e), 0x09 },
	{ CCI_REG8(0x1f), 0xa4 },
	{ CCI_REG8(0x33), 0x60 },
	{ CCI_REG8(0x12), 0x04 },
	{ CCI_REG8(0x13), 0x60 },
	{ CCI_REG8(0x1a), 0xfb },
	{ CCI_REG8(0x20), 0x03 },
	{ CCI_REG8(0x25), 0xbe },
	{ CCI_REG8(0x26), 0x09 },
	{ CCI_REG8(0x29), 0x0b },
	{ CCI_REG8(0x2a), 0x6d },
	{ CCI_REG8(0x2c), 0x60 },
	{ CCI_REG8(0x2e), 0x02 },
	{ CCI_REG8(0x44), 0x03 },
	{ CCI_REG8(0x45), 0xfe },
	{ CCI_REG8(0x55), 0x0d },
	{ CCI_REG8(0x57), 0x20 },
	{ CCI_REG8(0x59), 0xef },
	{ CCI_REG8(0x5a), 0xff },
	{ CCI_REG8(0x5b), 0x01 },
	{ CCI_REG8(0x5c), 0xf0 },
	{ CCI_REG8(0x66), 0x34 },
	{ CCI_REG8(0x68), 0x36 },
	{ CCI_REG8(0x71), 0x4a },
	{ CCI_REG8(0x73), 0x35 },
	{ CCI_REG8(0x7c), 0xbb },
	{ CCI_REG8(0x8a), 0x55 },
	{ CCI_REG8(0x8b), 0x55 },
	{ CCI_REG8(0xc0), 0xe0 },
	{ CCI_REG8(0xc1), 0xe0 },
	{ CCI_REG8(0xc2), 0xe0 },
	{ CCI_REG8(0xc3), 0xe0 },
	{ CCI_REG8(0xc4), 0x36 },
	{ CCI_REG8(0xc5), 0x36 },
	{ CCI_REG8(0xc6), 0x36 },
	{ CCI_REG8(0xc7), 0x36 },
	{ CCI_REG8(0xfb), 0x53 },
	{ CCI_REG8(0xf0), 0x00 },
	{ CCI_REG8(0xf1), 0x00 },
	{ CCI_REG8(0xf2), 0x00 },
	{ CCI_REG8(0xf3), 0x00 },
	{ CCI_REG8(0xf5), 0x80 },
	{ CCI_REG8(0xfd), 0x02 },
	{ CCI_REG8(0x34), 0xff },
	{ CCI_REG8(0x60), 0xff },
	{ CCI_REG8(0xfd), 0x02 },
	{ CCI_REG8(0x14), 0x03 },
	{ CCI_REG8(0x15), 0xfc },
	{ CCI_REG8(0x16), 0x03 },
	{ CCI_REG8(0x17), 0xfc },
	{ CCI_REG8(0x18), 0xf0 },
	{ CCI_REG8(0x19), 0xf0 },
	{ CCI_REG8(0xa0), 0x00 },
	{ CCI_REG8(0xa1), 0x00 },
	{ CCI_REG8(0xa2), 0x04 },
	{ CCI_REG8(0xa3), 0x38 },
	{ CCI_REG8(0xa4), 0x00 },
	{ CCI_REG8(0xa5), 0x04 },
	{ CCI_REG8(0xa6), 0x03 },
	{ CCI_REG8(0xa7), 0xc0 },
	{ CCI_REG8(0xfd), 0x02 },
	{ CCI_REG8(0xc0), 0x40 },
	{ CCI_REG8(0xc1), 0x40 },
	{ CCI_REG8(0xc2), 0x42 },
	{ CCI_REG8(0xc3), 0x42 },
	{ CCI_REG8(0xc5), 0x40 },
	{ CCI_REG8(0xc6), 0x40 },
	{ CCI_REG8(0xc7), 0x42 },
	{ CCI_REG8(0xc8), 0x42 },
	{ CCI_REG8(0xca), 0x40 },
	{ CCI_REG8(0xcb), 0x40 },
	{ CCI_REG8(0xcc), 0x42 },
	{ CCI_REG8(0xcd), 0x42 },
	{ CCI_REG8(0xcf), 0x40 },
	{ CCI_REG8(0xd0), 0x40 },
	{ CCI_REG8(0xd1), 0x42 },
	{ CCI_REG8(0xd2), 0x42 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x1b), 0x00 },
};

static const char * const os02b10_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct os02b10 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(os02b10_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct os02b10 *to_os02b10(struct v4l2_subdev *sd)
{
	return container_of(sd, struct os02b10, sd);
}

/* The gain of the largest step not above a Q10 request */
static u32 os02b10_gain_floor(u32 gain)
{
	return clamp(gain, OS02B10_GAIN_UNITY, OS02B10_GAIN_MAX) / OS02B10_GAIN_STEP *
	       OS02B10_GAIN_STEP;
}

/* The page 1 registers take effect when the latch is written */
static int os02b10_write_page1(struct os02b10 *os02b10, u32 reg, u32 val)
{
	int ret = 0;

	cci_write(os02b10->regmap, OS02B10_REG_PAGE, 1, &ret);
	cci_write(os02b10->regmap, reg, val, &ret);
	cci_write(os02b10->regmap, OS02B10_REG_LATCH, 1, &ret);

	return ret;
}

static int os02b10_set_vts(struct os02b10 *os02b10, u32 vts)
{
	int ret = 0;

	cci_write(os02b10->regmap, OS02B10_REG_PAGE, 1, &ret);
	cci_write(os02b10->regmap, OS02B10_REG_VTS_EN, OS02B10_VTS_EN_SEPARATE, &ret);
	cci_write(os02b10->regmap, OS02B10_REG_VTS, vts, &ret);
	cci_write(os02b10->regmap, OS02B10_REG_LATCH, 1, &ret);

	return ret;
}

static int os02b10_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = os02b10_gain_floor(ctrl->val);

	return 0;
}

static int os02b10_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct os02b10 *os02b10 = container_of(ctrl->handler, struct os02b10, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = OS02B10_HEIGHT + ctrl->val - OS02B10_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(os02b10->exposure,
					       os02b10->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, os02b10->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(os02b10->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = os02b10_write_page1(os02b10, OS02B10_REG_EXPOSURE, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = os02b10_write_page1(os02b10, OS02B10_REG_AGAIN,
					  os02b10_gain_floor(ctrl->val) / OS02B10_GAIN_STEP);
		break;
	case V4L2_CID_VBLANK:
		ret = os02b10_set_vts(os02b10, OS02B10_HEIGHT + ctrl->val);
		break;
	default:
		break;
	}

	pm_runtime_put(os02b10->dev);

	return ret;
}

static const struct v4l2_ctrl_ops os02b10_ctrl_ops = {
	.try_ctrl = os02b10_try_ctrl,
	.s_ctrl = os02b10_set_ctrl,
};

static int os02b10_init_controls(struct os02b10 *os02b10)
{
	struct v4l2_ctrl_handler *hdl = &os02b10->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, OS02B10_PIXEL_RATE,
			  OS02B10_PIXEL_RATE, 1, OS02B10_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &os02b10_ctrl_ops, V4L2_CID_HBLANK,
				 OS02B10_HTS - OS02B10_WIDTH,
				 OS02B10_HTS - OS02B10_WIDTH, 1,
				 OS02B10_HTS - OS02B10_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	os02b10->vblank = v4l2_ctrl_new_std(hdl, &os02b10_ctrl_ops, V4L2_CID_VBLANK,
					    OS02B10_VTS_MIN - OS02B10_HEIGHT,
					  OS02B10_VTS_MAX - OS02B10_HEIGHT, 1,
					  OS02B10_VTS_DEF - OS02B10_HEIGHT);

	os02b10->exposure = v4l2_ctrl_new_std(hdl, &os02b10_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					    OS02B10_EXPOSURE_MIN,
					    OS02B10_VTS_DEF - OS02B10_EXPOSURE_MARGIN,
					    1,
					    OS02B10_VTS_DEF - OS02B10_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &os02b10_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OS02B10_GAIN_UNITY, OS02B10_GAIN_MAX, 1, OS02B10_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(os02b10->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &os02b10_ctrl_ops, &props);
	if (ret)
		goto err_free;

	os02b10->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int os02b10_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct os02b10 *os02b10 = to_os02b10(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(os02b10->supplies),
				    os02b10->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(os02b10->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(os02b10->supplies),
				       os02b10->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(os02b10->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(os02b10->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(os02b10->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(os02b10->reset_gpio, 0);
	fsleep(15000);

	return 0;
}

static int os02b10_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct os02b10 *os02b10 = to_os02b10(sd);

	gpiod_set_value_cansleep(os02b10->reset_gpio, 1);
	gpiod_set_value_cansleep(os02b10->pwdn_gpio, 1);
	clk_disable_unprepare(os02b10->xclk);
	regulator_bulk_disable(ARRAY_SIZE(os02b10->supplies), os02b10->supplies);

	return 0;
}

static int os02b10_identify(struct os02b10 *os02b10)
{
	u64 id;
	int ret = 0;

	cci_write(os02b10->regmap, OS02B10_REG_PAGE, 0, &ret);
	cci_read(os02b10->regmap, OS02B10_REG_CHIP_ID, &id, &ret);
	if (ret)
		return dev_err_probe(os02b10->dev, ret, "failed to read chip id\n");

	if (id != OS02B10_CHIP_ID)
		return dev_err_probe(os02b10->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

/*
 * The vendor driver has no stream on/off sequence: the sensor outputs from
 * the end of the register table until it is powered off.
 */
static int os02b10_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct os02b10 *os02b10 = to_os02b10(sd);
	int ret;

	ret = pm_runtime_resume_and_get(os02b10->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(os02b10->regmap, os02b10_1080p_regs,
				  ARRAY_SIZE(os02b10_1080p_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&os02b10->ctrls);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(os02b10->dev);

	return ret;
}

static int os02b10_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct os02b10 *os02b10 = to_os02b10(sd);

	pm_runtime_put_autosuspend(os02b10->dev);

	return 0;
}

static void os02b10_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = OS02B10_WIDTH;
	fmt->height = OS02B10_HEIGHT;
	fmt->code = OS02B10_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int os02b10_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	os02b10_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = OS02B10_WIDTH;
	crop->height = OS02B10_HEIGHT;

	return 0;
}

static int os02b10_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	os02b10_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int os02b10_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = OS02B10_MBUS_CODE;

	return 0;
}

static int os02b10_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != OS02B10_MBUS_CODE)
		return -EINVAL;

	fse->min_width = OS02B10_WIDTH;
	fse->max_width = OS02B10_WIDTH;
	fse->min_height = OS02B10_HEIGHT;
	fse->max_height = OS02B10_HEIGHT;

	return 0;
}

static int os02b10_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = OS02B10_WIDTH;
		sel->r.height = OS02B10_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops os02b10_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops os02b10_pad_ops = {
	.enum_mbus_code = os02b10_enum_mbus_code,
	.enum_frame_size = os02b10_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = os02b10_set_fmt,
	.get_selection = os02b10_get_selection,
	.enable_streams = os02b10_enable_streams,
	.disable_streams = os02b10_disable_streams,
};

static const struct v4l2_subdev_ops os02b10_subdev_ops = {
	.video = &os02b10_video_ops,
	.pad = &os02b10_pad_ops,
};

static const struct v4l2_subdev_internal_ops os02b10_internal_ops = {
	.init_state = os02b10_init_state,
};

static int os02b10_check_endpoint(struct os02b10 *os02b10)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct fwnode_handle *handle;
	int ret = 0;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(os02b10->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(os02b10->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(os02b10->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.parallel.bus_width != 10)
		ret = dev_err_probe(os02b10->dev, -EINVAL,
				    "bus-width must be 10\n");

	return ret;
}

static int os02b10_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct os02b10 *os02b10;
	unsigned int i;
	int ret;

	os02b10 = devm_kzalloc(dev, sizeof(*os02b10), GFP_KERNEL);
	if (!os02b10)
		return -ENOMEM;

	os02b10->dev = dev;

	ret = os02b10_check_endpoint(os02b10);
	if (ret)
		return ret;

	os02b10->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(os02b10->regmap))
		return dev_err_probe(dev, PTR_ERR(os02b10->regmap),
				     "failed to init CCI\n");

	os02b10->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
							OS02B10_XCLK_FREQ);
	if (IS_ERR(os02b10->xclk))
		return dev_err_probe(dev, PTR_ERR(os02b10->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(os02b10_supply_names); i++)
		os02b10->supplies[i].supply = os02b10_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(os02b10->supplies),
				      os02b10->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	os02b10->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(os02b10->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(os02b10->reset_gpio),
				     "failed to get reset gpio\n");

	os02b10->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(os02b10->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(os02b10->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&os02b10->sd, client, &os02b10_subdev_ops);
	os02b10->sd.internal_ops = &os02b10_internal_ops;
	os02b10->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	os02b10->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	os02b10->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&os02b10->sd.entity, 1, &os02b10->pad);
	if (ret)
		return ret;

	ret = os02b10_init_controls(os02b10);
	if (ret)
		goto err_entity;

	os02b10->sd.state_lock = os02b10->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&os02b10->sd);
	if (ret)
		goto err_ctrls;

	ret = os02b10_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = os02b10_identify(os02b10);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&os02b10->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	os02b10_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&os02b10->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&os02b10->ctrls);
err_entity:
	media_entity_cleanup(&os02b10->sd.entity);

	return ret;
}

static void os02b10_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct os02b10 *os02b10 = to_os02b10(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&os02b10->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		os02b10_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(os02b10_pm_ops, os02b10_power_off,
				 os02b10_power_on, NULL);

static const struct of_device_id os02b10_of_match[] = {
	{ .compatible = "ovti,os02b10" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, os02b10_of_match);

static struct i2c_driver os02b10_driver = {
	.driver = {
		.name = "os02b10",
		.of_match_table = os02b10_of_match,
		.pm = pm_ptr(&os02b10_pm_ops),
	},
	.probe = os02b10_probe,
	.remove = os02b10_remove,
};
module_i2c_driver(os02b10_driver);

MODULE_DESCRIPTION("SOI OS02B10 image sensor driver");
MODULE_LICENSE("GPL");
