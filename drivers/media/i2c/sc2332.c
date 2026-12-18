// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC2332 1920x1080 RAW10 MIPI CSI-2 image sensor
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

#define SC2332_REG_SOFT_RESET		CCI_REG8(0x0103)
#define SC2332_REG_STREAM		CCI_REG8(0x0100)
#define SC2332_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC2332_CHIP_ID			0xcb17
#define SC2332_REG_VTS			CCI_REG16(0x320e)
#define SC2332_REG_FLIP			CCI_REG8(0x3221)
#define SC2332_FLIP_MIRROR		GENMASK(2, 1)
#define SC2332_FLIP_VFLIP		GENMASK(6, 5)
/* The exposure in half lines, 3e00[3:0] 3e01 3e02[7:4] */
#define SC2332_REG_EXPOSURE		CCI_REG24(0x3e00)

#define SC2332_WIDTH			1920
#define SC2332_HEIGHT			1080
#define SC2332_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC2332_XCLK_FREQ		(24 * HZ_PER_MHZ)
/* Two lanes at 360 Mbit/s carry 72.0 Mpixel/s of RAW10 */
#define SC2332_LINK_FREQ		180000000
#define SC2332_PIXEL_RATE		72000000
#define SC2332_HTS			2132
/* 1350 lines of 2132 pixel clocks make 25 fps, the fastest the 72 MHz pixel clock runs */
#define SC2332_VTS_MIN			1350
#define SC2332_VTS_DEF			1350
#define SC2332_VTS_MAX			0xffff
#define SC2332_EXPOSURE_MIN		2
#define SC2332_EXPOSURE_MARGIN		2
/* The exposure is written shifted left by 5 into a 20 bit register */
#define SC2332_EXPOSURE_MAX		0x7fff

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * Each step is the gain the vendor table gives for a set of values of the gain
 * registers (0x3e08, 0x3e09).
 */
#define SC2332_GAIN_UNITY		1024
#define SC2332_GAIN_MAX			15872

struct sc2332_gain {
	u32 gain;
	u8 val[2];
};

static const u32 sc2332_gain_regs[] = { CCI_REG8(0x3e08), CCI_REG8(0x3e09) };

static const struct sc2332_gain sc2332_gains[] = {
	{ 1024, { 0x03, 0x20 } },
	{ 1089, { 0x03, 0x22 } },
	{ 1152, { 0x03, 0x24 } },
	{ 1216, { 0x03, 0x26 } },
	{ 1280, { 0x03, 0x28 } },
	{ 1344, { 0x03, 0x2a } },
	{ 1408, { 0x03, 0x2c } },
	{ 1473, { 0x03, 0x2e } },
	{ 1536, { 0x03, 0x30 } },
	{ 1601, { 0x03, 0x32 } },
	{ 1664, { 0x03, 0x34 } },
	{ 1729, { 0x03, 0x36 } },
	{ 1792, { 0x03, 0x38 } },
	{ 1856, { 0x03, 0x3a } },
	{ 1920, { 0x03, 0x3c } },
	{ 1984, { 0x03, 0x3e } },
	{ 2048, { 0x07, 0x20 } },
	{ 2176, { 0x07, 0x22 } },
	{ 2304, { 0x07, 0x24 } },
	{ 2432, { 0x07, 0x26 } },
	{ 2560, { 0x07, 0x28 } },
	{ 2688, { 0x07, 0x2a } },
	{ 2816, { 0x07, 0x2c } },
	{ 2944, { 0x07, 0x2e } },
	{ 3072, { 0x07, 0x30 } },
	{ 3200, { 0x07, 0x32 } },
	{ 3328, { 0x07, 0x34 } },
	{ 3456, { 0x07, 0x36 } },
	{ 3584, { 0x07, 0x38 } },
	{ 3712, { 0x07, 0x3a } },
	{ 3840, { 0x07, 0x3c } },
	{ 3968, { 0x07, 0x3e } },
	{ 4096, { 0x0f, 0x20 } },
	{ 4352, { 0x0f, 0x22 } },
	{ 4608, { 0x0f, 0x24 } },
	{ 4864, { 0x0f, 0x26 } },
	{ 5120, { 0x0f, 0x28 } },
	{ 5376, { 0x0f, 0x2a } },
	{ 5632, { 0x0f, 0x2c } },
	{ 5888, { 0x0f, 0x2e } },
	{ 6144, { 0x0f, 0x30 } },
	{ 6400, { 0x0f, 0x32 } },
	{ 6656, { 0x0f, 0x34 } },
	{ 6912, { 0x0f, 0x36 } },
	{ 7168, { 0x0f, 0x38 } },
	{ 7424, { 0x0f, 0x3a } },
	{ 7680, { 0x0f, 0x3c } },
	{ 7936, { 0x0f, 0x3e } },
	{ 8192, { 0x1f, 0x20 } },
	{ 8704, { 0x1f, 0x22 } },
	{ 9216, { 0x1f, 0x24 } },
	{ 9728, { 0x1f, 0x26 } },
	{ 10240, { 0x1f, 0x28 } },
	{ 10752, { 0x1f, 0x2a } },
	{ 11264, { 0x1f, 0x2c } },
	{ 11776, { 0x1f, 0x2e } },
	{ 12288, { 0x1f, 0x30 } },
	{ 12800, { 0x1f, 0x32 } },
	{ 13312, { 0x1f, 0x34 } },
	{ 13824, { 0x1f, 0x36 } },
	{ 14336, { 0x1f, 0x38 } },
	{ 14848, { 0x1f, 0x3a } },
	{ 15360, { 0x1f, 0x3c } },
	{ 15872, { 0x1f, 0x3e } },
};

/* 2 lanes, 24 MHz xclk, 360 Mbit/s per lane, 72.0 MHz pixel clock */
static const struct cci_reg_sequence sc2332_1920x1080_regs[] = {
	{ CCI_REG8(0x36e9), 0x80 },
	{ CCI_REG8(0x36f9), 0x80 },
	{ CCI_REG8(0x301c), 0x78 },
	{ CCI_REG8(0x3208), 0x07 },
	{ CCI_REG8(0x3209), 0x80 },
	{ CCI_REG8(0x320a), 0x04 },
	{ CCI_REG8(0x320b), 0x38 },
	{ CCI_REG8(0x320c), 0x08 },
	{ CCI_REG8(0x320d), 0x54 },
	{ CCI_REG8(0x320e), 0x05 },
	{ CCI_REG8(0x320f), 0x46 },
	{ CCI_REG8(0x3214), 0x11 },
	{ CCI_REG8(0x3215), 0x11 },
	{ CCI_REG8(0x3253), 0x0c },
	{ CCI_REG8(0x3274), 0x09 },
	{ CCI_REG8(0x3301), 0x05 },
	{ CCI_REG8(0x3304), 0x68 },
	{ CCI_REG8(0x3306), 0x40 },
	{ CCI_REG8(0x330b), 0xcc },
	{ CCI_REG8(0x330e), 0x38 },
	{ CCI_REG8(0x331c), 0x01 },
	{ CCI_REG8(0x331e), 0x61 },
	{ CCI_REG8(0x3333), 0x10 },
	{ CCI_REG8(0x3364), 0x17 },
	{ CCI_REG8(0x3391), 0x18 },
	{ CCI_REG8(0x3392), 0x38 },
	{ CCI_REG8(0x3393), 0x0a },
	{ CCI_REG8(0x3394), 0x10 },
	{ CCI_REG8(0x3395), 0x50 },
	{ CCI_REG8(0x3620), 0x88 },
	{ CCI_REG8(0x3622), 0x06 },
	{ CCI_REG8(0x3630), 0xd8 },
	{ CCI_REG8(0x3634), 0x44 },
	{ CCI_REG8(0x3637), 0x16 },
	{ CCI_REG8(0x363a), 0x1f },
	{ CCI_REG8(0x3670), 0x1c },
	{ CCI_REG8(0x3677), 0x84 },
	{ CCI_REG8(0x3678), 0x86 },
	{ CCI_REG8(0x3679), 0x8b },
	{ CCI_REG8(0x367e), 0x18 },
	{ CCI_REG8(0x367f), 0x38 },
	{ CCI_REG8(0x3690), 0x53 },
	{ CCI_REG8(0x3691), 0x63 },
	{ CCI_REG8(0x3692), 0x63 },
	{ CCI_REG8(0x369c), 0x08 },
	{ CCI_REG8(0x369d), 0x38 },
	{ CCI_REG8(0x36a4), 0x08 },
	{ CCI_REG8(0x36a5), 0x18 },
	{ CCI_REG8(0x36a8), 0x08 },
	{ CCI_REG8(0x36a9), 0x28 },
	{ CCI_REG8(0x36aa), 0x2a },
	{ CCI_REG8(0x36ea), 0x31 },
	{ CCI_REG8(0x36eb), 0x0c },
	{ CCI_REG8(0x36ec), 0x1c },
	{ CCI_REG8(0x36ed), 0x14 },
	{ CCI_REG8(0x36fa), 0x30 },
	{ CCI_REG8(0x36fb), 0x00 },
	{ CCI_REG8(0x36fc), 0x11 },
	{ CCI_REG8(0x36fd), 0x34 },
	{ CCI_REG8(0x391d), 0x0c },
	{ CCI_REG8(0x3e01), 0x95 },
	{ CCI_REG8(0x3e02), 0x60 },
	{ CCI_REG8(0x3e03), 0x0b },
	{ CCI_REG8(0x3e08), 0x03 },
	{ CCI_REG8(0x3e09), 0x20 },
	{ CCI_REG8(0x3e1b), 0x15 },
	{ CCI_REG8(0x3f03), 0x2c },
	{ CCI_REG8(0x4509), 0x20 },
	{ CCI_REG8(0x4819), 0x05 },
	{ CCI_REG8(0x481b), 0x03 },
	{ CCI_REG8(0x481d), 0x0a },
	{ CCI_REG8(0x481f), 0x02 },
	{ CCI_REG8(0x4821), 0x08 },
	{ CCI_REG8(0x4823), 0x03 },
	{ CCI_REG8(0x4825), 0x02 },
	{ CCI_REG8(0x4827), 0x03 },
	{ CCI_REG8(0x4829), 0x04 },
	{ CCI_REG8(0x578a), 0x30 },
	{ CCI_REG8(0x578b), 0x30 },
	{ CCI_REG8(0x5793), 0x18 },
	{ CCI_REG8(0x5794), 0x10 },
	{ CCI_REG8(0x36e9), 0x20 },
	{ CCI_REG8(0x36f9), 0x20 },
};

static const s64 sc2332_link_freqs[] = { SC2332_LINK_FREQ };

static const char * const sc2332_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc2332 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc2332_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc2332 *to_sc2332(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc2332, sd);
}

/* The step with the largest gain that is not above @gain */
static const struct sc2332_gain *sc2332_gain_floor(u32 gain)
{
	unsigned int lo = 0, hi = ARRAY_SIZE(sc2332_gains) - 1;

	gain = clamp(gain, SC2332_GAIN_UNITY, SC2332_GAIN_MAX);

	while (lo < hi) {
		unsigned int mid = (lo + hi + 1) / 2;

		if (sc2332_gains[mid].gain <= gain)
			lo = mid;
		else
			hi = mid - 1;
	}

	return &sc2332_gains[lo];
}

static int sc2332_set_gain(struct sc2332 *sc2332, u32 gain)
{
	const struct sc2332_gain *g = sc2332_gain_floor(gain);
	unsigned int i;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(sc2332_gain_regs); i++)
		cci_write(sc2332->regmap, sc2332_gain_regs[i], g->val[i], &ret);

	return ret;
}

static int sc2332_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc2332_gain_floor(ctrl->val)->gain;

	return 0;
}

static int sc2332_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc2332 *sc2332 = container_of(ctrl->handler, struct sc2332, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = min_t(s64, SC2332_EXPOSURE_MAX,
				    SC2332_HEIGHT + ctrl->val -
				    SC2332_EXPOSURE_MARGIN);

		ret = __v4l2_ctrl_modify_range(sc2332->exposure,
					       sc2332->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc2332->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc2332->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(sc2332->regmap, SC2332_REG_EXPOSURE,
			  ctrl->val << 5, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc2332_set_gain(sc2332, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc2332->regmap, SC2332_REG_VTS,
			  SC2332_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc2332->regmap, SC2332_REG_FLIP,
				SC2332_FLIP_MIRROR | SC2332_FLIP_VFLIP,
				(sc2332->hflip->val ? SC2332_FLIP_MIRROR : 0) |
				(sc2332->vflip->val ? SC2332_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc2332->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc2332_ctrl_ops = {
	.try_ctrl = sc2332_try_ctrl,
	.s_ctrl = sc2332_set_ctrl,
};

static int sc2332_init_controls(struct sc2332 *sc2332)
{
	struct v4l2_ctrl_handler *hdl = &sc2332->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   sc2332_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC2332_PIXEL_RATE,
			  SC2332_PIXEL_RATE, 1, SC2332_PIXEL_RATE);

	sc2332->hblank = v4l2_ctrl_new_std(hdl, &sc2332_ctrl_ops,
					   V4L2_CID_HBLANK,
					   SC2332_HTS - SC2332_WIDTH,
					   SC2332_HTS - SC2332_WIDTH, 1,
					   SC2332_HTS - SC2332_WIDTH);
	if (sc2332->hblank)
		sc2332->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc2332->vblank = v4l2_ctrl_new_std(hdl, &sc2332_ctrl_ops,
					   V4L2_CID_VBLANK,
					   SC2332_VTS_MIN - SC2332_HEIGHT,
					   SC2332_VTS_MAX - SC2332_HEIGHT, 1,
					   SC2332_VTS_DEF - SC2332_HEIGHT);

	sc2332->exposure = v4l2_ctrl_new_std(hdl, &sc2332_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC2332_EXPOSURE_MIN,
					     SC2332_VTS_DEF -
					     SC2332_EXPOSURE_MARGIN, 1,
					     SC2332_VTS_DEF -
					     SC2332_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc2332_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC2332_GAIN_UNITY, SC2332_GAIN_MAX, 1,
			  SC2332_GAIN_UNITY);

	/* The vendor driver reports the same Bayer order in every flip state */
	sc2332->hflip = v4l2_ctrl_new_std(hdl, &sc2332_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc2332->vflip = v4l2_ctrl_new_std(hdl, &sc2332_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc2332->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc2332->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc2332_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc2332->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc2332_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2332 *sc2332 = to_sc2332(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc2332->supplies),
				    sc2332->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc2332->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc2332->supplies),
				       sc2332->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc2332->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc2332->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc2332->reset_gpio, 1);
	fsleep(10000);
	gpiod_set_value_cansleep(sc2332->reset_gpio, 0);
	fsleep(10000);

	return 0;
}

static int sc2332_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc2332 *sc2332 = to_sc2332(sd);

	gpiod_set_value_cansleep(sc2332->reset_gpio, 1);
	gpiod_set_value_cansleep(sc2332->pwdn_gpio, 1);
	clk_disable_unprepare(sc2332->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc2332->supplies), sc2332->supplies);

	return 0;
}

static int sc2332_identify(struct sc2332 *sc2332)
{
	u64 id;
	int ret;

	ret = cci_read(sc2332->regmap, SC2332_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc2332->dev, ret, "failed to read chip id\n");

	if (id != SC2332_CHIP_ID)
		return dev_err_probe(sc2332->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc2332_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc2332 *sc2332 = to_sc2332(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc2332->dev);
	if (ret < 0)
		return ret;

	ret = cci_write(sc2332->regmap, SC2332_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err_put;
	fsleep(2000);

	ret = cci_multi_reg_write(sc2332->regmap, sc2332_1920x1080_regs,
				  ARRAY_SIZE(sc2332_1920x1080_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc2332->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc2332->regmap, SC2332_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc2332->dev);

	return ret;
}

static int sc2332_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc2332 *sc2332 = to_sc2332(sd);
	int ret;

	ret = cci_write(sc2332->regmap, SC2332_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc2332->dev);

	return ret;
}

static void sc2332_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC2332_WIDTH;
	fmt->height = SC2332_HEIGHT;
	fmt->code = SC2332_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc2332_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc2332_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC2332_WIDTH;
	crop->height = SC2332_HEIGHT;

	return 0;
}

static int sc2332_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc2332_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc2332_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC2332_MBUS_CODE;

	return 0;
}

static int sc2332_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC2332_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC2332_WIDTH;
	fse->max_width = SC2332_WIDTH;
	fse->min_height = SC2332_HEIGHT;
	fse->max_height = SC2332_HEIGHT;

	return 0;
}

static int sc2332_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC2332_WIDTH;
		sel->r.height = SC2332_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc2332_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc2332_pad_ops = {
	.enum_mbus_code = sc2332_enum_mbus_code,
	.enum_frame_size = sc2332_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc2332_set_fmt,
	.get_selection = sc2332_get_selection,
	.enable_streams = sc2332_enable_streams,
	.disable_streams = sc2332_disable_streams,
};

static const struct v4l2_subdev_ops sc2332_subdev_ops = {
	.video = &sc2332_video_ops,
	.pad = &sc2332_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc2332_internal_ops = {
	.init_state = sc2332_init_state,
};

static int sc2332_check_endpoint(struct sc2332 *sc2332)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc2332->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc2332->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc2332->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc2332->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC2332_LINK_FREQ)
		ret = dev_err_probe(sc2332->dev, -EINVAL,
				    "link-frequencies must be <%u>\n",
				    SC2332_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc2332_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc2332 *sc2332;
	unsigned int i;
	int ret;

	sc2332 = devm_kzalloc(dev, sizeof(*sc2332), GFP_KERNEL);
	if (!sc2332)
		return -ENOMEM;

	sc2332->dev = dev;

	ret = sc2332_check_endpoint(sc2332);
	if (ret)
		return ret;

	sc2332->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc2332->regmap))
		return dev_err_probe(dev, PTR_ERR(sc2332->regmap),
				     "failed to init CCI\n");

	sc2332->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC2332_XCLK_FREQ);
	if (IS_ERR(sc2332->xclk))
		return dev_err_probe(dev, PTR_ERR(sc2332->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc2332_supply_names); i++)
		sc2332->supplies[i].supply = sc2332_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc2332->supplies),
				      sc2332->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc2332->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc2332->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2332->reset_gpio),
				     "failed to get reset gpio\n");

	sc2332->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc2332->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc2332->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc2332->sd, client, &sc2332_subdev_ops);
	sc2332->sd.internal_ops = &sc2332_internal_ops;
	sc2332->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc2332->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc2332->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc2332->sd.entity, 1, &sc2332->pad);
	if (ret)
		return ret;

	ret = sc2332_init_controls(sc2332);
	if (ret)
		goto err_entity;

	sc2332->sd.state_lock = sc2332->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc2332->sd);
	if (ret)
		goto err_ctrls;

	ret = sc2332_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc2332_identify(sc2332);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc2332->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc2332_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc2332->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc2332->ctrls);
err_entity:
	media_entity_cleanup(&sc2332->sd.entity);

	return ret;
}

static void sc2332_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc2332 *sc2332 = to_sc2332(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc2332->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc2332_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc2332_pm_ops, sc2332_power_off,
				 sc2332_power_on, NULL);

static const struct of_device_id sc2332_of_match[] = {
	{ .compatible = "smartsens,sc2332" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc2332_of_match);

static struct i2c_driver sc2332_driver = {
	.driver = {
		.name = "sc2332",
		.of_match_table = sc2332_of_match,
		.pm = pm_ptr(&sc2332_pm_ops),
	},
	.probe = sc2332_probe,
	.remove = sc2332_remove,
};
module_i2c_driver(sc2332_driver);

MODULE_DESCRIPTION("SmartSens SC2332 image sensor driver");
MODULE_LICENSE("GPL");
