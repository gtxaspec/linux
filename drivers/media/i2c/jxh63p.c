// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SOI JXH63P 1280x720 RAW10 MIPI CSI-2 image sensor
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

#define JXH63P_REG_MODE			CCI_REG8(0x12)
#define JXH63P_MODE_STANDBY		BIT(6)
#define JXH63P_MODE_RESET			BIT(7)
#define JXH63P_REG_CHIP_ID		CCI_REG16(0x0a)
#define JXH63P_CHIP_ID			0x0848
#define JXH63P_REG_VTS			CCI_REG16_LE(0x22)
/* The exposure in lines, low byte first */
#define JXH63P_REG_EXPOSURE		CCI_REG16_LE(0x01)

#define JXH63P_WIDTH			1280
#define JXH63P_HEIGHT			720
#define JXH63P_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define JXH63P_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* One lane at 216 Mbit/s carries 43.2 Mpixel/s of RAW10 */
#define JXH63P_LINK_FREQ		108000000
#define JXH63P_PIXEL_RATE		43200000
#define JXH63P_HTS			1920
/* The vendor sequence leaves 750 lines of 1920 pixel clocks (30 fps), the fastest it names */
#define JXH63P_VTS_MIN			750
#define JXH63P_VTS_DEF			750
#define JXH63P_VTS_MAX			0xffff
#define JXH63P_EXPOSURE_MIN		2
#define JXH63P_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the
 * gain registers (0x00).
 */
#define JXH63P_GAIN_UNITY		1024
#define JXH63P_GAIN_MAX			31744

struct jxh63p_gain {
	u32 gain;
	u8 val;
};

#define JXH63P_REG_GAIN			CCI_REG8(0x00)

static const struct jxh63p_gain jxh63p_gains[] = {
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
	{ 16384, 0x40 },
	{ 17408, 0x41 },
	{ 18432, 0x42 },
	{ 19456, 0x43 },
	{ 20480, 0x44 },
	{ 21504, 0x45 },
	{ 22528, 0x46 },
	{ 23552, 0x47 },
	{ 24576, 0x48 },
	{ 25600, 0x49 },
	{ 26624, 0x4a },
	{ 27648, 0x4b },
	{ 28672, 0x4c },
	{ 29696, 0x4d },
	{ 30720, 0x4e },
	{ 31744, 0x4f },
};

/* 1 lane, 24 MHz xclk, 216 Mbit/s per lane, 43.2 MHz pixel clock */
static const struct cci_reg_sequence jxh63p_1280x720_regs[] = {
	{ CCI_REG8(0x48), 0x85 },
	{ CCI_REG8(0x48), 0x05 },
	{ CCI_REG8(0x0e), 0x11 },
	{ CCI_REG8(0x0f), 0x84 },
	{ CCI_REG8(0x10), 0x24 },
	{ CCI_REG8(0x11), 0x80 },
	{ CCI_REG8(0x57), 0x60 },
	{ CCI_REG8(0x58), 0x18 },
	{ CCI_REG8(0x61), 0x10 },
	{ CCI_REG8(0x46), 0x08 },
	{ CCI_REG8(0x0d), 0xa0 },
	{ CCI_REG8(0x20), 0xc0 },
	{ CCI_REG8(0x21), 0x03 },
	{ CCI_REG8(0x22), 0xee },
	{ CCI_REG8(0x23), 0x02 },
	{ CCI_REG8(0x24), 0x80 },
	{ CCI_REG8(0x25), 0xd0 },
	{ CCI_REG8(0x26), 0x22 },
	{ CCI_REG8(0x27), 0xd6 },
	{ CCI_REG8(0x28), 0x15 },
	{ CCI_REG8(0x29), 0x02 },
	{ CCI_REG8(0x2a), 0xcb },
	{ CCI_REG8(0x2b), 0x12 },
	{ CCI_REG8(0x2c), 0x00 },
	{ CCI_REG8(0x2d), 0x00 },
	{ CCI_REG8(0x2e), 0xba },
	{ CCI_REG8(0x2f), 0x60 },
	{ CCI_REG8(0x41), 0x84 },
	{ CCI_REG8(0x42), 0x02 },
	{ CCI_REG8(0x47), 0x46 },
	{ CCI_REG8(0x76), 0x40 },
	{ CCI_REG8(0x77), 0x06 },
	{ CCI_REG8(0x80), 0x01 },
	{ CCI_REG8(0xaf), 0x22 },
	{ CCI_REG8(0x8a), 0x00 },
	{ CCI_REG8(0xa6), 0x00 },
	{ CCI_REG8(0xab), 0x00 },
	{ CCI_REG8(0x8d), 0x49 },
	{ CCI_REG8(0x1d), 0x00 },
	{ CCI_REG8(0x1e), 0x04 },
	{ CCI_REG8(0x6c), 0x50 },
	{ CCI_REG8(0x9e), 0xf8 },
	{ CCI_REG8(0x6e), 0x2c },
	{ CCI_REG8(0x70), 0x8c },
	{ CCI_REG8(0x71), 0x6d },
	{ CCI_REG8(0x72), 0x6a },
	{ CCI_REG8(0x73), 0x46 },
	{ CCI_REG8(0x74), 0x02 },
	{ CCI_REG8(0x78), 0x8e },
	{ CCI_REG8(0x89), 0x01 },
	{ CCI_REG8(0x6b), 0x20 },
	{ CCI_REG8(0x86), 0x40 },
	{ CCI_REG8(0x9c), 0xe1 },
	{ CCI_REG8(0x3a), 0xac },
	{ CCI_REG8(0x3b), 0x18 },
	{ CCI_REG8(0x3c), 0x5d },
	{ CCI_REG8(0x3d), 0x80 },
	{ CCI_REG8(0x3e), 0x6e },
	{ CCI_REG8(0x31), 0x07 },
	{ CCI_REG8(0x32), 0x14 },
	{ CCI_REG8(0x33), 0x12 },
	{ CCI_REG8(0x34), 0x1c },
	{ CCI_REG8(0x35), 0x1c },
	{ CCI_REG8(0x56), 0x12 },
	{ CCI_REG8(0x59), 0x20 },
	{ CCI_REG8(0x85), 0x14 },
	{ CCI_REG8(0x64), 0xd2 },
	{ CCI_REG8(0x8f), 0x90 },
	{ CCI_REG8(0xa4), 0x87 },
	{ CCI_REG8(0xa7), 0x80 },
	{ CCI_REG8(0xa9), 0x48 },
	{ CCI_REG8(0x45), 0x01 },
	{ CCI_REG8(0x5b), 0xa0 },
	{ CCI_REG8(0x5c), 0x6c },
	{ CCI_REG8(0x5d), 0x44 },
	{ CCI_REG8(0x5e), 0x81 },
	{ CCI_REG8(0x63), 0x0f },
	{ CCI_REG8(0x65), 0x12 },
	{ CCI_REG8(0x66), 0x43 },
	{ CCI_REG8(0x67), 0x79 },
	{ CCI_REG8(0x68), 0x00 },
	{ CCI_REG8(0x69), 0x78 },
	{ CCI_REG8(0x6a), 0x28 },
	{ CCI_REG8(0x7a), 0x66 },
	{ CCI_REG8(0xa5), 0x03 },
	{ CCI_REG8(0x94), 0xc0 },
	{ CCI_REG8(0x13), 0x81 },
	{ CCI_REG8(0x96), 0x84 },
	{ CCI_REG8(0xb7), 0x4a },
	{ CCI_REG8(0x4a), 0x01 },
	{ CCI_REG8(0xb5), 0x0c },
	{ CCI_REG8(0xa1), 0x0f },
	{ CCI_REG8(0xa3), 0x40 },
	{ CCI_REG8(0xb1), 0x00 },
	{ CCI_REG8(0x93), 0x00 },
	{ CCI_REG8(0x7e), 0x4c },
	{ CCI_REG8(0x50), 0x02 },
	{ CCI_REG8(0x49), 0x10 },
	{ CCI_REG8(0x8e), 0x40 },
	{ CCI_REG8(0x7f), 0x56 },
	{ CCI_REG8(0x0c), 0x00 },
	{ CCI_REG8(0xbc), 0x11 },
	{ CCI_REG8(0x82), 0x00 },
	{ CCI_REG8(0x19), 0x20 },
	{ CCI_REG8(0x1f), 0x10 },
	{ CCI_REG8(0x1b), 0x4f },
	{ CCI_REG8(0x00), 0x00 },
	{ CCI_REG8(0x01), 0x6f },
	{ CCI_REG8(0x02), 0x00 },
};

static const s64 jxh63p_link_freqs[] = { JXH63P_LINK_FREQ };

static const char * const jxh63p_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct jxh63p {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(jxh63p_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct jxh63p *to_jxh63p(struct v4l2_subdev *sd)
{
	return container_of(sd, struct jxh63p, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct jxh63p_gain *jxh63p_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(jxh63p_gains) - 1;

	gain = clamp(gain, JXH63P_GAIN_UNITY, JXH63P_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (jxh63p_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &jxh63p_gains[lo];
}

static int jxh63p_set_gain(struct jxh63p *jxh63p, u32 gain)
{
	return cci_write(jxh63p->regmap, JXH63P_REG_GAIN, jxh63p_gain_floor(gain)->val, NULL);
}

static int jxh63p_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = jxh63p_gain_floor(ctrl->val)->gain;

	return 0;
}

static int jxh63p_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct jxh63p *jxh63p = container_of(ctrl->handler, struct jxh63p, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = JXH63P_HEIGHT + ctrl->val - JXH63P_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(jxh63p->exposure,
					       jxh63p->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, jxh63p->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(jxh63p->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(jxh63p->regmap, JXH63P_REG_EXPOSURE,
			  ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = jxh63p_set_gain(jxh63p, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(jxh63p->regmap, JXH63P_REG_VTS,
			  JXH63P_HEIGHT + ctrl->val, &ret);
		break;
	default:
		break;
	}

	pm_runtime_put(jxh63p->dev);

	return ret;
}

static const struct v4l2_ctrl_ops jxh63p_ctrl_ops = {
	.try_ctrl = jxh63p_try_ctrl,
	.s_ctrl = jxh63p_set_ctrl,
};

static int jxh63p_init_controls(struct jxh63p *jxh63p)
{
	struct v4l2_ctrl_handler *hdl = &jxh63p->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   jxh63p_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, JXH63P_PIXEL_RATE,
			  JXH63P_PIXEL_RATE, 1, JXH63P_PIXEL_RATE);

	jxh63p->hblank = v4l2_ctrl_new_std(hdl, &jxh63p_ctrl_ops,
					   V4L2_CID_HBLANK,
					   JXH63P_HTS - JXH63P_WIDTH,
					   JXH63P_HTS - JXH63P_WIDTH, 1,
					   JXH63P_HTS - JXH63P_WIDTH);
	if (jxh63p->hblank)
		jxh63p->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	jxh63p->vblank = v4l2_ctrl_new_std(hdl, &jxh63p_ctrl_ops,
					   V4L2_CID_VBLANK,
					   JXH63P_VTS_MIN - JXH63P_HEIGHT,
					   JXH63P_VTS_MAX - JXH63P_HEIGHT, 1,
					   JXH63P_VTS_DEF - JXH63P_HEIGHT);

	jxh63p->exposure = v4l2_ctrl_new_std(hdl, &jxh63p_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     JXH63P_EXPOSURE_MIN,
					     JXH63P_VTS_DEF -
					     JXH63P_EXPOSURE_MARGIN, 1,
					     JXH63P_VTS_DEF -
					     JXH63P_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &jxh63p_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  JXH63P_GAIN_UNITY, JXH63P_GAIN_MAX, 1,
			  JXH63P_GAIN_UNITY);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(jxh63p->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &jxh63p_ctrl_ops, &props);
	if (ret)
		goto err_free;

	jxh63p->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int jxh63p_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxh63p *jxh63p = to_jxh63p(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(jxh63p->supplies),
				    jxh63p->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(jxh63p->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(jxh63p->supplies),
				       jxh63p->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(jxh63p->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(jxh63p->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(jxh63p->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(jxh63p->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int jxh63p_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct jxh63p *jxh63p = to_jxh63p(sd);

	gpiod_set_value_cansleep(jxh63p->reset_gpio, 1);
	gpiod_set_value_cansleep(jxh63p->pwdn_gpio, 1);
	clk_disable_unprepare(jxh63p->xclk);
	regulator_bulk_disable(ARRAY_SIZE(jxh63p->supplies), jxh63p->supplies);

	return 0;
}

static int jxh63p_identify(struct jxh63p *jxh63p)
{
	u64 id;
	int ret;

	ret = cci_read(jxh63p->regmap, JXH63P_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(jxh63p->dev, ret, "failed to read chip id\n");

	if (id != JXH63P_CHIP_ID)
		return dev_err_probe(jxh63p->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int jxh63p_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct jxh63p *jxh63p = to_jxh63p(sd);
	int ret;

	ret = pm_runtime_resume_and_get(jxh63p->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(jxh63p->regmap, JXH63P_REG_MODE, JXH63P_MODE_RESET, NULL);
	if (ret)
		goto err_put;
	fsleep(5000);

	ret = cci_write(jxh63p->regmap, JXH63P_REG_MODE, JXH63P_MODE_STANDBY | 0x00, NULL);
	if (ret)
		goto err_put;

	ret = cci_multi_reg_write(jxh63p->regmap, jxh63p_1280x720_regs,
				  ARRAY_SIZE(jxh63p_1280x720_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&jxh63p->ctrls);
	if (ret)
		goto err_put;

	ret = cci_update_bits(jxh63p->regmap, JXH63P_REG_MODE, JXH63P_MODE_STANDBY, 0, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(jxh63p->dev);

	return ret;
}

static int jxh63p_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct jxh63p *jxh63p = to_jxh63p(sd);
	int ret;

	ret = cci_update_bits(jxh63p->regmap, JXH63P_REG_MODE,
			      JXH63P_MODE_STANDBY, JXH63P_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(jxh63p->dev);

	return ret;
}

static void jxh63p_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = JXH63P_WIDTH;
	fmt->height = JXH63P_HEIGHT;
	fmt->code = JXH63P_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int jxh63p_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	jxh63p_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = JXH63P_WIDTH;
	crop->height = JXH63P_HEIGHT;

	return 0;
}

static int jxh63p_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	jxh63p_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int jxh63p_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = JXH63P_MBUS_CODE;

	return 0;
}

static int jxh63p_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != JXH63P_MBUS_CODE)
		return -EINVAL;

	fse->min_width = JXH63P_WIDTH;
	fse->max_width = JXH63P_WIDTH;
	fse->min_height = JXH63P_HEIGHT;
	fse->max_height = JXH63P_HEIGHT;

	return 0;
}

static int jxh63p_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = JXH63P_WIDTH;
		sel->r.height = JXH63P_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops jxh63p_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops jxh63p_pad_ops = {
	.enum_mbus_code = jxh63p_enum_mbus_code,
	.enum_frame_size = jxh63p_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = jxh63p_set_fmt,
	.get_selection = jxh63p_get_selection,
	.enable_streams = jxh63p_enable_streams,
	.disable_streams = jxh63p_disable_streams,
};

static const struct v4l2_subdev_ops jxh63p_subdev_ops = {
	.video = &jxh63p_video_ops,
	.pad = &jxh63p_pad_ops,
};

static const struct v4l2_subdev_internal_ops jxh63p_internal_ops = {
	.init_state = jxh63p_init_state,
};

static int jxh63p_check_endpoint(struct jxh63p *jxh63p)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(jxh63p->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(jxh63p->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(jxh63p->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 1)
		ret = dev_err_probe(jxh63p->dev, -EINVAL,
				    "only 1 data lane is supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != JXH63P_LINK_FREQ)
		ret = dev_err_probe(jxh63p->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    JXH63P_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int jxh63p_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct jxh63p *jxh63p;
	unsigned int i;
	int ret;

	jxh63p = devm_kzalloc(dev, sizeof(*jxh63p), GFP_KERNEL);
	if (!jxh63p)
		return -ENOMEM;

	jxh63p->dev = dev;

	ret = jxh63p_check_endpoint(jxh63p);
	if (ret)
		return ret;

	jxh63p->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(jxh63p->regmap))
		return dev_err_probe(dev, PTR_ERR(jxh63p->regmap),
				     "failed to init CCI\n");

	jxh63p->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       JXH63P_XCLK_FREQ);
	if (IS_ERR(jxh63p->xclk))
		return dev_err_probe(dev, PTR_ERR(jxh63p->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(jxh63p_supply_names); i++)
		jxh63p->supplies[i].supply = jxh63p_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(jxh63p->supplies),
				      jxh63p->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	jxh63p->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(jxh63p->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(jxh63p->reset_gpio),
				     "failed to get reset gpio\n");

	jxh63p->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(jxh63p->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(jxh63p->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&jxh63p->sd, client, &jxh63p_subdev_ops);
	jxh63p->sd.internal_ops = &jxh63p_internal_ops;
	jxh63p->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	jxh63p->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	jxh63p->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&jxh63p->sd.entity, 1, &jxh63p->pad);
	if (ret)
		return ret;

	ret = jxh63p_init_controls(jxh63p);
	if (ret)
		goto err_entity;

	jxh63p->sd.state_lock = jxh63p->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&jxh63p->sd);
	if (ret)
		goto err_ctrls;

	ret = jxh63p_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = jxh63p_identify(jxh63p);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&jxh63p->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	jxh63p_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&jxh63p->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&jxh63p->ctrls);
err_entity:
	media_entity_cleanup(&jxh63p->sd.entity);

	return ret;
}

static void jxh63p_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct jxh63p *jxh63p = to_jxh63p(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&jxh63p->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		jxh63p_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(jxh63p_pm_ops, jxh63p_power_off,
				 jxh63p_power_on, NULL);

static const struct of_device_id jxh63p_of_match[] = {
	{ .compatible = "soi,jxh63p" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jxh63p_of_match);

static struct i2c_driver jxh63p_driver = {
	.driver = {
		.name = "jxh63p",
		.of_match_table = jxh63p_of_match,
		.pm = pm_ptr(&jxh63p_pm_ops),
	},
	.probe = jxh63p_probe,
	.remove = jxh63p_remove,
};
module_i2c_driver(jxh63p_driver);

MODULE_DESCRIPTION("SOI JXH63P image sensor driver");
MODULE_LICENSE("GPL");
