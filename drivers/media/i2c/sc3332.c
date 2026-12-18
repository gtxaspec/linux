// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC3332 2304x1296 RAW10 MIPI CSI-2 image sensor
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

#define SC3332_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC3332_REG_STREAM		CCI_REG8(0x0100)
#define SC3332_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC3332_CHIP_ID			0xcc44
#define SC3332_REG_VTS			CCI_REG16(0x320e)
#define SC3332_REG_FLIP			CCI_REG8(0x3221)
#define SC3332_FLIP_MIRROR		GENMASK(2, 1)
#define SC3332_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC3332_REG_EXPOSURE		CCI_REG24(0x3e00)
#define SC3332_REG_GAIN_COARSE		CCI_REG8(0x3e09)
#define SC3332_REG_GAIN_FINE		CCI_REG8(0x3e07)

#define SC3332_WIDTH			2304
#define SC3332_HEIGHT			1296
#define SC3332_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC3332_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 510 Mbit/s carry 102.0 Mpixel/s of RAW10 */
#define SC3332_LINK_FREQ		255000000
#define SC3332_PIXEL_RATE		102000000
#define SC3332_HTS			2500
/* 1360 lines of 2500 pixel clocks make 30 fps, the fastest the sensor mode runs */
#define SC3332_VTS_MIN			1360
#define SC3332_VTS_DEF			1360
#define SC3332_VTS_MAX			0xffff
#define SC3332_EXPOSURE_MIN		2
#define SC3332_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * The gain is a coarse factor (reg 0x3e09) times a fine factor in 1/128
 * steps of 4, 0x80..0xfc (reg 0x3e07): 160 steps up to 31.5x, and 32x as the
 * last step, which only exists with the fine factor at 0x80.
 */
#define SC3332_GAIN_UNITY		1024
#define SC3332_GAIN_FINE_MIN		0x80
#define SC3332_GAIN_FINE_MAX		0xfc
#define SC3332_GAIN_FINE_STEP		4
#define SC3332_GAIN_MAX			32768

struct sc3332_coarse {
	u8 reg;
	u8 factor;
};

static const struct sc3332_coarse sc3332_coarse[] = {
	{ 0x00, 1 }, { 0x08, 2 }, { 0x09, 4 }, { 0x0b, 8 }, { 0x0f, 16 },
	{ 0x1f, 32 },
};

/* 2 lanes, 24 MHz xclk, 510 Mbit/s per lane, 102.0 MHz pixel clock */
static const struct cci_reg_sequence sc3332_2304x1296_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x37f9), 0x80 },
	{ CCI_REG8(0x301f), 0x02 },
	{ CCI_REG8(0x30b8), 0x44 },
	{ CCI_REG8(0x320e), 0x07 },
	{ CCI_REG8(0x320f), 0xf8 },
	{ CCI_REG8(0x3253), 0x10 },
	{ CCI_REG8(0x3301), 0x08 },
	{ CCI_REG8(0x3302), 0xff },
	{ CCI_REG8(0x3305), 0x00 },
	{ CCI_REG8(0x3306), 0x90 },
	{ CCI_REG8(0x3308), 0x18 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x330b), 0xc0 },
	{ CCI_REG8(0x330d), 0x70 },
	{ CCI_REG8(0x330e), 0x30 },
	{ CCI_REG8(0x3314), 0x15 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3334), 0x40 },
	{ CCI_REG8(0x335e), 0x06 },
	{ CCI_REG8(0x335f), 0x0a },
	{ CCI_REG8(0x3364), 0x5e },
	{ CCI_REG8(0x337d), 0x0e },
	{ CCI_REG8(0x3390), 0x08 },
	{ CCI_REG8(0x3391), 0x09 },
	{ CCI_REG8(0x3392), 0x0f },
	{ CCI_REG8(0x3393), 0x10 },
	{ CCI_REG8(0x3394), 0x80 },
	{ CCI_REG8(0x3395), 0xff },
	{ CCI_REG8(0x33a2), 0x04 },
	{ CCI_REG8(0x33ad), 0x2c },
	{ CCI_REG8(0x33b3), 0x48 },
	{ CCI_REG8(0x33f8), 0x00 },
	{ CCI_REG8(0x33f9), 0xc0 },
	{ CCI_REG8(0x33fa), 0x00 },
	{ CCI_REG8(0x33fb), 0xf0 },
	{ CCI_REG8(0x33fc), 0x0b },
	{ CCI_REG8(0x33fd), 0x0f },
	{ CCI_REG8(0x349f), 0x03 },
	{ CCI_REG8(0x34a6), 0x0b },
	{ CCI_REG8(0x34a7), 0x0f },
	{ CCI_REG8(0x34a8), 0x40 },
	{ CCI_REG8(0x34a9), 0x30 },
	{ CCI_REG8(0x34aa), 0x01 },
	{ CCI_REG8(0x34ab), 0xf0 },
	{ CCI_REG8(0x34ac), 0x02 },
	{ CCI_REG8(0x34ad), 0x10 },
	{ CCI_REG8(0x34f8), 0x1f },
	{ CCI_REG8(0x34f9), 0x30 },
	{ CCI_REG8(0x3630), 0xf0 },
	{ CCI_REG8(0x3631), 0x8c },
	{ CCI_REG8(0x3632), 0x78 },
	{ CCI_REG8(0x3633), 0x33 },
	{ CCI_REG8(0x363a), 0xcc },
	{ CCI_REG8(0x363c), 0x0f },
	{ CCI_REG8(0x363f), 0xc0 },
	{ CCI_REG8(0x3641), 0x00 },
	{ CCI_REG8(0x3670), 0x5e },
	{ CCI_REG8(0x3674), 0xf0 },
	{ CCI_REG8(0x3675), 0xf0 },
	{ CCI_REG8(0x3676), 0xd0 },
	{ CCI_REG8(0x3677), 0x87 },
	{ CCI_REG8(0x3678), 0x8a },
	{ CCI_REG8(0x3679), 0x8d },
	{ CCI_REG8(0x367c), 0x08 },
	{ CCI_REG8(0x367d), 0x0f },
	{ CCI_REG8(0x367e), 0x08 },
	{ CCI_REG8(0x367f), 0x0f },
	{ CCI_REG8(0x3690), 0x74 },
	{ CCI_REG8(0x3691), 0x78 },
	{ CCI_REG8(0x3692), 0x78 },
	{ CCI_REG8(0x3696), 0x33 },
	{ CCI_REG8(0x3697), 0x33 },
	{ CCI_REG8(0x3698), 0x45 },
	{ CCI_REG8(0x369c), 0x0b },
	{ CCI_REG8(0x369d), 0x0f },
	{ CCI_REG8(0x36a0), 0x09 },
	{ CCI_REG8(0x36a1), 0x0f },
	{ CCI_REG8(0x36b0), 0x88 },
	{ CCI_REG8(0x36b1), 0x91 },
	{ CCI_REG8(0x36b2), 0xa4 },
	{ CCI_REG8(0x36b3), 0xcf },
	{ CCI_REG8(0x36b4), 0x09 },
	{ CCI_REG8(0x36b5), 0x0b },
	{ CCI_REG8(0x36b6), 0x0f },
	{ CCI_REG8(0x36ea), 0x11 },
	{ CCI_REG8(0x36eb), 0x0c },
	{ CCI_REG8(0x36ec), 0x1c },
	{ CCI_REG8(0x36ed), 0x26 },
	{ CCI_REG8(0x370f), 0x01 },
	{ CCI_REG8(0x3722), 0x05 },
	{ CCI_REG8(0x3724), 0x31 },
	{ CCI_REG8(0x3771), 0x09 },
	{ CCI_REG8(0x3772), 0x05 },
	{ CCI_REG8(0x3773), 0x05 },
	{ CCI_REG8(0x377a), 0x0b },
	{ CCI_REG8(0x377b), 0x0f },
	{ CCI_REG8(0x37fa), 0x11 },
	{ CCI_REG8(0x37fb), 0x31 },
	{ CCI_REG8(0x37fc), 0x11 },
	{ CCI_REG8(0x37fd), 0x08 },
	{ CCI_REG8(0x3904), 0x04 },
	{ CCI_REG8(0x3905), 0x8c },
	{ CCI_REG8(0x391d), 0x01 },
	{ CCI_REG8(0x3922), 0x1f },
	{ CCI_REG8(0x3925), 0x0f },
	{ CCI_REG8(0x3926), 0x21 },
	{ CCI_REG8(0x3933), 0x80 },
	{ CCI_REG8(0x3934), 0x03 },
	{ CCI_REG8(0x3937), 0x6f },
	{ CCI_REG8(0x39dc), 0x02 },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0x7f },
	{ CCI_REG8(0x3e02), 0x00 },
	{ CCI_REG8(0x440e), 0x02 },
	{ CCI_REG8(0x4509), 0x28 },
	{ CCI_REG8(0x450d), 0x32 },
	{ CCI_REG8(0x4819), 0x07 },
	{ CCI_REG8(0x481b), 0x04 },
	{ CCI_REG8(0x481d), 0x0e },
	{ CCI_REG8(0x481f), 0x03 },
	{ CCI_REG8(0x4821), 0x09 },
	{ CCI_REG8(0x4823), 0x04 },
	{ CCI_REG8(0x4825), 0x03 },
	{ CCI_REG8(0x4827), 0x03 },
	{ CCI_REG8(0x4829), 0x06 },
	{ CCI_REG8(0x5780), 0x66 },
	{ CCI_REG8(0x578d), 0x40 },
	{ CCI_REG8(0x320e), 0x0a },
	{ CCI_REG8(0x320f), 0xa0 },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0xa9 },
	{ CCI_REG8(0x3e02), 0x80 },
	{ CCI_REG8(0x36e9), 0x54 },
	{ CCI_REG8(0x37f9), 0x47 },
};

static const s64 sc3332_link_freqs[] = { SC3332_LINK_FREQ };

static const char * const sc3332_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc3332 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc3332_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc3332 *to_sc3332(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc3332, sd);
}

/*
 * The largest gain the sensor has that is not above @gain: the register
 * pair for it, and the Q10 gain it makes.
 */
static u32 sc3332_gain_floor(u32 gain, u8 *coarse_reg, u8 *fine_reg)
{
	unsigned int c, fine;

	gain = clamp(gain, SC3332_GAIN_UNITY, SC3332_GAIN_MAX);

	for (c = ARRAY_SIZE(sc3332_coarse) - 1; c > 0; c--)
		if (sc3332_coarse[c].factor * SC3332_GAIN_UNITY <= gain)
			break;

	fine = gain / (sc3332_coarse[c].factor * 8);
	fine = clamp(fine, SC3332_GAIN_FINE_MIN, SC3332_GAIN_FINE_MAX);
	fine = round_down(fine, SC3332_GAIN_FINE_STEP);
	/* The 32x step has no fine factor above 1.0 */
	if (c == ARRAY_SIZE(sc3332_coarse) - 1)
		fine = SC3332_GAIN_FINE_MIN;

	*coarse_reg = sc3332_coarse[c].reg;
	*fine_reg = fine;

	return sc3332_coarse[c].factor * fine * 8;
}

static int sc3332_set_gain(struct sc3332 *sc3332, u32 gain)
{
	u8 coarse, fine;
	int ret = 0;

	sc3332_gain_floor(gain, &coarse, &fine);

	cci_write(sc3332->regmap, SC3332_REG_GAIN_COARSE, coarse, &ret);
	cci_write(sc3332->regmap, SC3332_REG_GAIN_FINE, fine, &ret);

	return ret;
}

static int sc3332_try_ctrl(struct v4l2_ctrl *ctrl)
{
	u8 coarse, fine;

	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc3332_gain_floor(ctrl->val, &coarse, &fine);

	return 0;
}

static int sc3332_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc3332 *sc3332 = container_of(ctrl->handler, struct sc3332, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC3332_HEIGHT + ctrl->val - SC3332_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc3332->exposure,
					       sc3332->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc3332->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc3332->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc3332->regmap, SC3332_REG_EXPOSURE,
			  ctrl->val << 4, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc3332_set_gain(sc3332, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc3332->regmap, SC3332_REG_VTS,
			  SC3332_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc3332->regmap, SC3332_REG_FLIP,
				SC3332_FLIP_MIRROR | SC3332_FLIP_VFLIP,
				(sc3332->hflip->val ? SC3332_FLIP_MIRROR : 0) |
				(sc3332->vflip->val ? SC3332_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc3332->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc3332_ctrl_ops = {
	.try_ctrl = sc3332_try_ctrl,
	.s_ctrl = sc3332_set_ctrl,
};

static int sc3332_init_controls(struct sc3332 *sc3332)
{
	struct v4l2_ctrl_handler *hdl = &sc3332->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc3332_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC3332_PIXEL_RATE,
			  SC3332_PIXEL_RATE, 1, SC3332_PIXEL_RATE);

	sc3332->hblank = v4l2_ctrl_new_std(hdl, &sc3332_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC3332_HTS - SC3332_WIDTH,
					   SC3332_HTS - SC3332_WIDTH, 1,
					   SC3332_HTS - SC3332_WIDTH);
	if (sc3332->hblank)
		sc3332->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc3332->vblank = v4l2_ctrl_new_std(hdl, &sc3332_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC3332_VTS_MIN - SC3332_HEIGHT,
					   SC3332_VTS_MAX - SC3332_HEIGHT, 1,
					   SC3332_VTS_DEF - SC3332_HEIGHT);

	sc3332->exposure = v4l2_ctrl_new_std(hdl, &sc3332_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC3332_EXPOSURE_MIN,
					     SC3332_VTS_DEF -
					     SC3332_EXPOSURE_MARGIN, 1,
					     SC3332_VTS_DEF -
					     SC3332_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc3332_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC3332_GAIN_UNITY, SC3332_GAIN_MAX, 1,
			  SC3332_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc3332->hflip = v4l2_ctrl_new_std(hdl, &sc3332_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc3332->vflip = v4l2_ctrl_new_std(hdl, &sc3332_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc3332->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc3332->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc3332_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc3332->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc3332_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc3332 *sc3332 = to_sc3332(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc3332->supplies),
				    sc3332->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc3332->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc3332->supplies),
				       sc3332->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc3332->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc3332->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc3332->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc3332->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc3332_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc3332 *sc3332 = to_sc3332(sd);

	gpiod_set_value_cansleep(sc3332->reset_gpio, 1);
	gpiod_set_value_cansleep(sc3332->pwdn_gpio, 1);
	clk_disable_unprepare(sc3332->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc3332->supplies), sc3332->supplies);

	return 0;
}

static int sc3332_identify(struct sc3332 *sc3332)
{
	u64 id;
	int ret;

	ret = cci_read(sc3332->regmap, SC3332_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc3332->dev, ret, "failed to read chip id\n");

	if (id != SC3332_CHIP_ID)
		return dev_err_probe(sc3332->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc3332_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc3332 *sc3332 = to_sc3332(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc3332->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc3332->regmap, SC3332_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc3332->regmap, sc3332_2304x1296_regs,
				  ARRAY_SIZE(sc3332_2304x1296_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc3332->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc3332->regmap, SC3332_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc3332->dev);

	return ret;
}

static int sc3332_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc3332 *sc3332 = to_sc3332(sd);
	int ret;

	ret = cci_write(sc3332->regmap, SC3332_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc3332->dev);

	return ret;
}

static void sc3332_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC3332_WIDTH;
	fmt->height = SC3332_HEIGHT;
	fmt->code = SC3332_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc3332_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc3332_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC3332_WIDTH;
	crop->height = SC3332_HEIGHT;

	return 0;
}

static int sc3332_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc3332_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc3332_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC3332_MBUS_CODE;

	return 0;
}

static int sc3332_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC3332_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC3332_WIDTH;
	fse->max_width = SC3332_WIDTH;
	fse->min_height = SC3332_HEIGHT;
	fse->max_height = SC3332_HEIGHT;

	return 0;
}

static int sc3332_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC3332_WIDTH;
		sel->r.height = SC3332_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc3332_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc3332_pad_ops = {
	.enum_mbus_code = sc3332_enum_mbus_code,
	.enum_frame_size = sc3332_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc3332_set_fmt,
	.get_selection = sc3332_get_selection,
	.enable_streams = sc3332_enable_streams,
	.disable_streams = sc3332_disable_streams,
};

static const struct v4l2_subdev_ops sc3332_subdev_ops = {
	.video = &sc3332_video_ops,
	.pad = &sc3332_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc3332_internal_ops = {
	.init_state = sc3332_init_state,
};

static int sc3332_check_endpoint(struct sc3332 *sc3332)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc3332->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc3332->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc3332->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc3332->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC3332_LINK_FREQ)
		ret = dev_err_probe(sc3332->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC3332_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc3332_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc3332 *sc3332;
	unsigned int i;
	int ret;

	sc3332 = devm_kzalloc(dev, sizeof(*sc3332), GFP_KERNEL);
	if (!sc3332)
		return -ENOMEM;

	sc3332->dev = dev;

	ret = sc3332_check_endpoint(sc3332);
	if (ret)
		return ret;

	sc3332->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc3332->regmap))
		return dev_err_probe(dev, PTR_ERR(sc3332->regmap),
				     "failed to init CCI\n");

	sc3332->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC3332_XCLK_FREQ);
	if (IS_ERR(sc3332->xclk))
		return dev_err_probe(dev, PTR_ERR(sc3332->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc3332_supply_names); i++)
		sc3332->supplies[i].supply = sc3332_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc3332->supplies),
				      sc3332->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc3332->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc3332->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc3332->reset_gpio),
				     "failed to get reset gpio\n");

	sc3332->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc3332->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc3332->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc3332->sd, client, &sc3332_subdev_ops);
	sc3332->sd.internal_ops = &sc3332_internal_ops;
	sc3332->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc3332->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc3332->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc3332->sd.entity, 1, &sc3332->pad);
	if (ret)
		return ret;

	ret = sc3332_init_controls(sc3332);
	if (ret)
		goto err_entity;

	sc3332->sd.state_lock = sc3332->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc3332->sd);
	if (ret)
		goto err_ctrls;

	ret = sc3332_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc3332_identify(sc3332);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc3332->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc3332_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc3332->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc3332->ctrls);
err_entity:
	media_entity_cleanup(&sc3332->sd.entity);

	return ret;
}

static void sc3332_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc3332 *sc3332 = to_sc3332(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc3332->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc3332_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc3332_pm_ops, sc3332_power_off,
				 sc3332_power_on, NULL);

static const struct of_device_id sc3332_of_match[] = {
	{ .compatible = "smartsens,sc3332" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc3332_of_match);

static struct i2c_driver sc3332_driver = {
	.driver = {
		.name = "sc3332",
		.of_match_table = sc3332_of_match,
		.pm = pm_ptr(&sc3332_pm_ops),
	},
	.probe = sc3332_probe,
	.remove = sc3332_remove,
};
module_i2c_driver(sc3332_driver);

MODULE_DESCRIPTION("SmartSens SC3332 image sensor driver");
MODULE_LICENSE("GPL");
