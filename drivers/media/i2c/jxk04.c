// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SOI JXK04 2560x1440 RAW10 MIPI CSI-2 image sensor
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

#define JXK04_REG_MODE			CCI_REG8(0x12)
#define JXK04_MODE_STANDBY		BIT(6)
#define JXK04_MODE_RESET			BIT(7)
#define JXK04_REG_CHIP_ID		CCI_REG16(0x0a)
#define JXK04_CHIP_ID			0x0404
#define JXK04_REG_VTS			CCI_REG16_LE(0x22)
/* The exposure in lines, low byte first */
#define JXK04_REG_EXPOSURE		CCI_REG16_LE(0x01)

#define JXK04_WIDTH			2560
#define JXK04_HEIGHT			1440
#define JXK04_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define JXK04_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 800 Mbit/s carry 86.4 Mpixel/s of RAW10 */
#define JXK04_LINK_FREQ		400000000
#define JXK04_PIXEL_RATE		86400000
#define JXK04_HTS			1728
/* The vendor sequence leaves 1672 lines of 1728 pixel clocks (29.9 fps), the fastest it names */
#define JXK04_VTS_MIN			1672
#define JXK04_VTS_DEF			1672
#define JXK04_VTS_MAX			0xffff
#define JXK04_EXPOSURE_MIN		2
#define JXK04_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers (0x00).
 */
#define JXK04_GAIN_UNITY		1024
#define JXK04_GAIN_MAX			15872

struct jxk04_gain {
	u32 gain;
	u8 val;
};

#define JXK04_REG_GAIN			CCI_REG8(0x00)

static const struct jxk04_gain jxk04_gains[] = {
	{ 1024, 0x00 },
	{ 1088, 0x01 },
	{ 1152, 0x02 },
	{ 1216, 0x03 },
	{ 1280, 0x04 },
	{ 1344, 0x05 },
	{ 1408, 0x06 },
	{ 1472, 0x07 },
	{ 1536, 0x08 },
	{ 1600, 0x09 },
	{ 1664, 0x0a },
	{ 1728, 0x0b },
	{ 1792, 0x0c },
	{ 1856, 0x0d },
	{ 1920, 0x0e },
	{ 1984, 0x0f },
	{ 2048, 0x10 },
	{ 2176, 0x11 },
	{ 2304, 0x12 },
	{ 2432, 0x13 },
	{ 2560, 0x14 },
	{ 2688, 0x15 },
	{ 2816, 0x16 },
	{ 2944, 0x17 },
	{ 3072, 0x18 },
	{ 3200, 0x19 },
	{ 3328, 0x1a },
	{ 3456, 0x1b },
	{ 3584, 0x1c },
	{ 3712, 0x1d },
	{ 3840, 0x1e },
	{ 3968, 0x1f },
	{ 4096, 0x20 },
	{ 4352, 0x21 },
	{ 4608, 0x22 },
	{ 4864, 0x23 },
	{ 5120, 0x24 },
	{ 5376, 0x25 },
	{ 5632, 0x26 },
	{ 5888, 0x27 },
	{ 6144, 0x28 },
	{ 6400, 0x29 },
	{ 6656, 0x2a },
	{ 6912, 0x2b },
	{ 7168, 0x2c },
	{ 7424, 0x2d },
	{ 7680, 0x2e },
	{ 7936, 0x2f },
	{ 8192, 0x30 },
	{ 8704, 0x31 },
	{ 9216, 0x32 },
	{ 9728, 0x33 },
	{ 10240, 0x34 },
	{ 10752, 0x35 },
	{ 11264, 0x36 },
	{ 11776, 0x37 },
	{ 12288, 0x38 },
	{ 12800, 0x39 },
	{ 13312, 0x3a },
	{ 13824, 0x3b },
	{ 14336, 0x3c },
	{ 14848, 0x3d },
	{ 15360, 0x3e },
	{ 15872, 0x3f },
};

/* 2 lanes, 24 MHz xclk, 800 Mbit/s per lane, 86.4 MHz pixel clock */
static const struct cci_reg_sequence jxk04_2560x1440_regs[] = {
	{ CCI_REG8(0x48), 0x86 },
	{ CCI_REG8(0x48), 0x06 },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x04 },
	{ CCI_REG8(0x10), 0x48 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x0d), 0x50 },
	{ CCI_REG8(0x57), 0xc0 },
	{ CCI_REG8(0x58), 0x30 },
	{ CCI_REG8(0x5f), 0x01 },
	{ CCI_REG8(0x60), 0x19 },
	{ CCI_REG8(0x61), 0x10 },
	{ CCI_REG8(0x20), 0xb0 },
	{ CCI_REG8(0x21), 0x01 },
	{ CCI_REG8(0x22), 0x88 },
	{ CCI_REG8(0x23), 0x06 },
	{ CCI_REG8(0x24), 0x40 },
	{ CCI_REG8(0x25), 0xa0 },
	{ CCI_REG8(0x26), 0x51 },
	{ CCI_REG8(0x27), 0x41 },
	{ CCI_REG8(0x28), 0x15 },
	{ CCI_REG8(0x29), 0x01 },
	{ CCI_REG8(0x2b), 0x11 },
	{ CCI_REG8(0x2c), 0x10 },
	{ CCI_REG8(0x2d), 0x0a },
	{ CCI_REG8(0x2e), 0x78 },
	{ CCI_REG8(0x2f), 0x44 },
	{ CCI_REG8(0x41), 0x84 },
	{ CCI_REG8(0x42), 0x02 },
	{ CCI_REG8(0x46), 0x18 },
	{ CCI_REG8(0x47), 0x42 },
	{ CCI_REG8(0x80), 0x03 },
	{ CCI_REG8(0xaf), 0x12 },
	{ CCI_REG8(0xbd), 0x00 },
	{ CCI_REG8(0xbe), 0x0a },
	{ CCI_REG8(0x9b), 0x83 },
	{ CCI_REG8(0x1d), 0x00 },
	{ CCI_REG8(0x1e), 0x04 },
	{ CCI_REG8(0x6c), 0x40 },
	{ CCI_REG8(0x70), 0xd1 },
	{ CCI_REG8(0x71), 0x8b },
	{ CCI_REG8(0x72), 0x6d },
	{ CCI_REG8(0x73), 0x49 },
	{ CCI_REG8(0x75), 0x1b },
	{ CCI_REG8(0x74), 0x12 },
	{ CCI_REG8(0x89), 0x0a },
	{ CCI_REG8(0x0c), 0x60 },
	{ CCI_REG8(0x6b), 0x00 },
	{ CCI_REG8(0x86), 0x00 },
	{ CCI_REG8(0x9e), 0x80 },
	{ CCI_REG8(0x78), 0x14 },
	{ CCI_REG8(0x2a), 0x3a },
	{ CCI_REG8(0x30), 0x8c },
	{ CCI_REG8(0x31), 0x0c },
	{ CCI_REG8(0x32), 0x16 },
	{ CCI_REG8(0x33), 0x15 },
	{ CCI_REG8(0x34), 0x2f },
	{ CCI_REG8(0x35), 0x2f },
	{ CCI_REG8(0x3a), 0xa0 },
	{ CCI_REG8(0x3b), 0x00 },
	{ CCI_REG8(0x3c), 0x54 },
	{ CCI_REG8(0x3d), 0x56 },
	{ CCI_REG8(0x3e), 0xc8 },
	{ CCI_REG8(0x56), 0x12 },
	{ CCI_REG8(0x59), 0x38 },
	{ CCI_REG8(0x85), 0x1f },
	{ CCI_REG8(0x8a), 0x04 },
	{ CCI_REG8(0x91), 0x22 },
	{ CCI_REG8(0x9c), 0xe1 },
	{ CCI_REG8(0x5b), 0xe0 },
	{ CCI_REG8(0x5c), 0x4e },
	{ CCI_REG8(0x5d), 0xe4 },
	{ CCI_REG8(0x5e), 0x22 },
	{ CCI_REG8(0x64), 0xe0 },
	{ CCI_REG8(0x65), 0x07 },
	{ CCI_REG8(0x66), 0x04 },
	{ CCI_REG8(0x67), 0x21 },
	{ CCI_REG8(0x68), 0x00 },
	{ CCI_REG8(0x69), 0xf4 },
	{ CCI_REG8(0x6a), 0x4b },
	{ CCI_REG8(0x7a), 0x90 },
	{ CCI_REG8(0x82), 0x20 },
	{ CCI_REG8(0x8f), 0x90 },
	{ CCI_REG8(0x9d), 0x70 },
	{ CCI_REG8(0xbf), 0x01 },
	{ CCI_REG8(0x57), 0x0f },
	{ CCI_REG8(0xbf), 0x00 },
	{ CCI_REG8(0x97), 0xfa },
	{ CCI_REG8(0x13), 0x81 },
	{ CCI_REG8(0x96), 0x04 },
	{ CCI_REG8(0x4a), 0x05 },
	{ CCI_REG8(0x7e), 0xcd },
	{ CCI_REG8(0xa7), 0x84 },
	{ CCI_REG8(0x50), 0x02 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0x7b), 0x4a },
	{ CCI_REG8(0x7c), 0x12 },
	{ CCI_REG8(0x7f), 0x57 },
	{ CCI_REG8(0x62), 0x21 },
	{ CCI_REG8(0x90), 0x00 },
	{ CCI_REG8(0x8c), 0xff },
	{ CCI_REG8(0x8d), 0xc7 },
	{ CCI_REG8(0x8e), 0x00 },
	{ CCI_REG8(0x8b), 0x01 },
	{ CCI_REG8(0xa3), 0x20 },
	{ CCI_REG8(0xa0), 0x01 },
	{ CCI_REG8(0x81), 0x74 },
	{ CCI_REG8(0xa2), 0xb1 },
	{ CCI_REG8(0x19), 0x20 },
};

static const s64 jxk04_link_freqs[] = { JXK04_LINK_FREQ };

static const char * const jxk04_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct jxk04 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(jxk04_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct jxk04 *to_jxk04(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jxk04, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct jxk04_gain *jxk04_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(jxk04_gains) - 1;

	gain = clamp(gain, JXK04_GAIN_UNITY, JXK04_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (jxk04_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &jxk04_gains[lo];
}

static int jxk04_set_gain(struct jxk04 *jxk04, u32 gain)
{
	return cci_write(jxk04->regmap, JXK04_REG_GAIN, jxk04_gain_floor(gain)->val, NULL);
}

static int jxk04_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = jxk04_gain_floor(ctrl->val)->gain;

	return 0;
}

static int jxk04_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jxk04 *jxk04 = container_of(ctrl->handler, struct jxk04, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = JXK04_HEIGHT + ctrl->val - JXK04_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(jxk04->exposure,
					       jxk04->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, jxk04->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(jxk04->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(jxk04->regmap, JXK04_REG_EXPOSURE,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = jxk04_set_gain(jxk04, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(jxk04->regmap, JXK04_REG_VTS,
			  JXK04_HEIGHT + ctrl->val, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(jxk04->dev);

	return ret;
}

static const struct v4l2_ctrl_ops jxk04_ctrl_ops = {
	.try_ctrl = jxk04_try_ctrl,
	.s_ctrl = jxk04_set_ctrl,
};

static int jxk04_init_controls(struct jxk04 *jxk04)
{
	struct v4l2_ctrl_handler *hdl = &jxk04->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   jxk04_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, JXK04_PIXEL_RATE,
			  JXK04_PIXEL_RATE, 1, JXK04_PIXEL_RATE);

	jxk04->hblank = v4l2_ctrl_new_std(hdl, &jxk04_ctrl_ops,
					  V4L2_CID_HBLANK,
					   JXK04_HTS - JXK04_WIDTH,
					   JXK04_HTS - JXK04_WIDTH, 1,
					   JXK04_HTS - JXK04_WIDTH);
	if (jxk04->hblank)
		jxk04->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	jxk04->vblank = v4l2_ctrl_new_std(hdl, &jxk04_ctrl_ops,
					  V4L2_CID_VBLANK,
					   JXK04_VTS_MIN - JXK04_HEIGHT,
					   JXK04_VTS_MAX - JXK04_HEIGHT, 1,
					   JXK04_VTS_DEF - JXK04_HEIGHT);

	jxk04->exposure = v4l2_ctrl_new_std(hdl, &jxk04_ctrl_ops,
					    V4L2_CID_EXPOSURE,
					     JXK04_EXPOSURE_MIN,
					     JXK04_VTS_DEF -
					     JXK04_EXPOSURE_MARGIN, 1,
					     JXK04_VTS_DEF -
					     JXK04_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &jxk04_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  JXK04_GAIN_UNITY, JXK04_GAIN_MAX, 1,
			  JXK04_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(jxk04->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &jxk04_ctrl_ops, &props);
	if (ret)
		goto err_free;

	jxk04->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int jxk04_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxk04 *jxk04 = to_jxk04(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(jxk04->supplies),
				    jxk04->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(jxk04->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(jxk04->supplies),
				       jxk04->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(jxk04->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(jxk04->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(jxk04->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(jxk04->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int jxk04_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxk04 *jxk04 = to_jxk04(sd);

	gpiod_set_value_cansleep(jxk04->reset_gpio, 1);
	gpiod_set_value_cansleep(jxk04->pwdn_gpio, 1);
	clk_disable_unprepare(jxk04->xclk);
	regulator_bulk_disable(ARRAY_SIZE(jxk04->supplies), jxk04->supplies);

	return 0;
}

static int jxk04_identify(struct jxk04 *jxk04)
{
	u64 id;
	int ret;

	ret = cci_read(jxk04->regmap, JXK04_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(jxk04->dev, ret, "failed to read chip id\n");

	if (id != JXK04_CHIP_ID)
		return dev_err_probe(jxk04->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int jxk04_enable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct jxk04 *jxk04 = to_jxk04(sd);
	int ret;

	ret = pm_runtime_resume_and_get(jxk04->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(jxk04->regmap, JXK04_REG_MODE, JXK04_MODE_RESET, NULL);
	if (ret)
		goto err_put;
	fsleep(5000);

	ret = cci_write(jxk04->regmap, JXK04_REG_MODE, JXK04_MODE_STANDBY, NULL);
	if (ret)
		goto err_put;

	ret = cci_multi_reg_write(jxk04->regmap, jxk04_2560x1440_regs,
				  ARRAY_SIZE(jxk04_2560x1440_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&jxk04->ctrls);
	if (ret)
		goto err_put;

	ret = cci_update_bits(jxk04->regmap, JXK04_REG_MODE, JXK04_MODE_STANDBY, 0, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(jxk04->dev);

	return ret;
}

static int jxk04_disable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct jxk04 *jxk04 = to_jxk04(sd);
	int ret;

	ret = cci_update_bits(jxk04->regmap, JXK04_REG_MODE,
			      JXK04_MODE_STANDBY, JXK04_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(jxk04->dev);

	return ret;
}

static void jxk04_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = JXK04_WIDTH;
	fmt->height = JXK04_HEIGHT;
	fmt->code = JXK04_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int jxk04_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	jxk04_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = JXK04_WIDTH;
	crop->height = JXK04_HEIGHT;

	return 0;
}

static int jxk04_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	jxk04_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int jxk04_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = JXK04_MBUS_CODE;

	return 0;
}

static int jxk04_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != JXK04_MBUS_CODE)
		return -EINVAL;

	fse->min_width = JXK04_WIDTH;
	fse->max_width = JXK04_WIDTH;
	fse->min_height = JXK04_HEIGHT;
	fse->max_height = JXK04_HEIGHT;

	return 0;
}

static int jxk04_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = JXK04_WIDTH;
		sel->r.height = JXK04_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops jxk04_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops jxk04_pad_ops = {
	.enum_mbus_code = jxk04_enum_mbus_code,
	.enum_frame_size = jxk04_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = jxk04_set_fmt,
	.get_selection = jxk04_get_selection,
	.enable_streams = jxk04_enable_streams,
	.disable_streams = jxk04_disable_streams,
};

static const struct v4l2_subdev_ops jxk04_subdev_ops = {
	.video = &jxk04_video_ops,
	.pad = &jxk04_pad_ops,
};

static const struct v4l2_subdev_internal_ops jxk04_internal_ops = {
	.init_state = jxk04_init_state,
};

static int jxk04_check_endpoint(struct jxk04 *jxk04)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(jxk04->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(jxk04->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(jxk04->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(jxk04->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != JXK04_LINK_FREQ)
		ret = dev_err_probe(jxk04->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    JXK04_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int jxk04_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jxk04 *jxk04;
	unsigned int i;
	int ret;

	jxk04 = devm_kzalloc(dev, sizeof(*jxk04), GFP_KERNEL);
	if (!jxk04)
		return -ENOMEM;

	jxk04->dev = dev;

	ret = jxk04_check_endpoint(jxk04);
	if (ret)
		return ret;

	jxk04->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(jxk04->regmap))
		return dev_err_probe(dev, PTR_ERR(jxk04->regmap),
				     "failed to init CCI\n");

	jxk04->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						      JXK04_XCLK_FREQ);
	if (IS_ERR(jxk04->xclk))
		return dev_err_probe(dev, PTR_ERR(jxk04->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(jxk04_supply_names); i++)
		jxk04->supplies[i].supply = jxk04_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(jxk04->supplies),
				      jxk04->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	jxk04->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(jxk04->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(jxk04->reset_gpio),
				     "failed to get reset gpio\n");

	jxk04->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						   GPIOD_OUT_HIGH);
	if (IS_ERR(jxk04->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(jxk04->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&jxk04->sd, client, &jxk04_subdev_ops);
	jxk04->sd.internal_ops = &jxk04_internal_ops;
	jxk04->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	jxk04->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	jxk04->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&jxk04->sd.entity, 1, &jxk04->pad);
	if (ret)
		return ret;

	ret = jxk04_init_controls(jxk04);
	if (ret)
		goto err_entity;

	jxk04->sd.state_lock = jxk04->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&jxk04->sd);
	if (ret)
		goto err_ctrls;

	ret = jxk04_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = jxk04_identify(jxk04);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&jxk04->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	jxk04_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&jxk04->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&jxk04->ctrls);
err_entity:
	media_entity_cleanup(&jxk04->sd.entity);

	return ret;
}

static void jxk04_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jxk04 *jxk04 = to_jxk04(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&jxk04->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jxk04_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(jxk04_pm_ops, jxk04_power_off,
				 jxk04_power_on, NULL);

static const struct of_device_id jxk04_of_match[] = {
	{ .compatible = "soi,jxk04" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jxk04_of_match);

static struct i2c_driver jxk04_driver = {
	.driver = {
		.name = "jxk04",
		.of_match_table = jxk04_of_match,
		.pm = pm_ptr(&jxk04_pm_ops),
	},
	.probe = jxk04_probe,
	.remove = jxk04_remove,
};
module_i2c_driver(jxk04_driver);

MODULE_DESCRIPTION("SOI JXK04 image sensor driver");
MODULE_LICENSE("GPL");
