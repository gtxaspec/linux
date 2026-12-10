// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the SmartSens SC4236 RAW10 MIPI CSI-2 image sensor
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

#define SC4236_REG_STREAM		CCI_REG8(0x0100)
#define SC4236_REG_RESET		CCI_REG8(0x0103)
#define SC4236_REG_FLIP			CCI_REG8(0x3221)
#define SC4236_FLIP_HFLIP		GENMASK(2, 1)
#define SC4236_FLIP_VFLIP		GENMASK(6, 5)
#define SC4236_REG_VTS_H		CCI_REG8(0x320e)
#define SC4236_REG_VTS_L		CCI_REG8(0x320f)
#define SC4236_REG_EXP_H		CCI_REG8(0x3e00)
#define SC4236_REG_EXP_M		CCI_REG8(0x3e01)
#define SC4236_REG_EXP_L		CCI_REG8(0x3e02)
#define SC4236_REG_AGAIN_COARSE		CCI_REG8(0x3e08)
#define SC4236_REG_AGAIN_FINE		CCI_REG8(0x3e09)
#define SC4236_REG_CHIP_ID		CCI_REG16(0x3107)
#define SC4236_CHIP_ID			0x3235
/* A write bracket that makes several registers take effect together */
#define SC4236_REG_GROUP		CCI_REG8(0x3812)
#define SC4236_REG_NOISE		CCI_REG8(0x3301)
#define SC4236_REG_EXP_NOISE		CCI_REG8(0x3314)

#define SC4236_WIDTH			2048
#define SC4236_HEIGHT			1536
#define SC4236_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define SC4236_XCLK_FREQ		(24 * HZ_PER_MHZ)
#define SC4236_LINK_FREQ		(300 * HZ_PER_MHZ)
#define SC4236_PIXEL_RATE		(120 * HZ_PER_MHZ)
#define SC4236_HTS			2500
#define SC4236_VTS_MIN			1600
#define SC4236_VTS_DEF			1920
#define SC4236_VTS_MAX			0xffff
#define SC4236_EXPOSURE_MIN		3
#define SC4236_EXPOSURE_MARGIN		4

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 * The gain is a coarse stage of 1x, 2x, 4x or 8x and a fine step of sixteenths
 * (16 to 31) of it. The vendor driver stops one fine step short of 16x.
 */
#define SC4236_GAIN_UNITY		1024
#define SC4236_FINE_MIN			16
#define SC4236_FINE_MAX			31
#define SC4236_STAGES			4

/* 1 line of the ISP is 2 counts of the sensor's exposure register */
#define SC4236_EXPOSURE_SCALE		2

/*
 * 2048x1536, 24 MHz xclk, 600 Mbit/s per lane, 120 MHz pixel clock, 25 fps
 * (up to 30 fps with a frame of 1600 lines)
 */
static const struct cci_reg_sequence sc4236_1536p_regs[] = {
	{ CCI_REG8(0x0103), 0x01 },
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x301c), 0x78 },
	{ CCI_REG8(0x3640), 0x02 },
	{ CCI_REG8(0x3641), 0x02 },
	{ CCI_REG8(0x3018), 0x33 },
	{ CCI_REG8(0x3031), 0x0a },
	{ CCI_REG8(0x3037), 0x20 },
	{ CCI_REG8(0x3001), 0xfe },
	{ CCI_REG8(0x4603), 0x00 },
	{ CCI_REG8(0x303f), 0x01 },
	{ CCI_REG8(0x337f), 0x03 },
	{ CCI_REG8(0x3368), 0x04 },
	{ CCI_REG8(0x3369), 0x00 },
	{ CCI_REG8(0x336a), 0x00 },
	{ CCI_REG8(0x336b), 0x00 },
	{ CCI_REG8(0x3367), 0x08 },
	{ CCI_REG8(0x3307), 0x18 },
	{ CCI_REG8(0x3632), 0x18 },
	{ CCI_REG8(0x3038), 0xcc },
	{ CCI_REG8(0x363c), 0x05 },
	{ CCI_REG8(0x363d), 0x05 },
	{ CCI_REG8(0x3639), 0x09 },
	{ CCI_REG8(0x363a), 0x1f },
	{ CCI_REG8(0x363b), 0x0c },
	{ CCI_REG8(0x3908), 0x15 },
	{ CCI_REG8(0x3620), 0x28 },
	{ CCI_REG8(0x3631), 0x88 },
	{ CCI_REG8(0x3636), 0x24 },
	{ CCI_REG8(0x3638), 0x18 },
	{ CCI_REG8(0x3625), 0x03 },
	{ CCI_REG8(0x4837), 0x20 },
	{ CCI_REG8(0x3333), 0x20 },
	{ CCI_REG8(0x330a), 0x01 },
	{ CCI_REG8(0x366e), 0x08 },
	{ CCI_REG8(0x366f), 0x2f },
	{ CCI_REG8(0x3306), 0x60 },
	{ CCI_REG8(0x330b), 0x10 },
	{ CCI_REG8(0x3f00), 0x0f },
	{ CCI_REG8(0x3320), 0x06 },
	{ CCI_REG8(0x3326), 0x00 },
	{ CCI_REG8(0x331e), 0x21 },
	{ CCI_REG8(0x331f), 0x71 },
	{ CCI_REG8(0x3308), 0x18 },
	{ CCI_REG8(0x3303), 0x30 },
	{ CCI_REG8(0x3309), 0x80 },
	{ CCI_REG8(0x3933), 0x0a },
	{ CCI_REG8(0x3942), 0x02 },
	{ CCI_REG8(0x3941), 0x14 },
	{ CCI_REG8(0x394c), 0x08 },
	{ CCI_REG8(0x394d), 0x14 },
	{ CCI_REG8(0x3954), 0x18 },
	{ CCI_REG8(0x3955), 0x18 },
	{ CCI_REG8(0x3958), 0x10 },
	{ CCI_REG8(0x3959), 0x20 },
	{ CCI_REG8(0x395a), 0x38 },
	{ CCI_REG8(0x395b), 0x38 },
	{ CCI_REG8(0x395c), 0x20 },
	{ CCI_REG8(0x395d), 0x10 },
	{ CCI_REG8(0x395e), 0x24 },
	{ CCI_REG8(0x395f), 0x00 },
	{ CCI_REG8(0x3960), 0xc4 },
	{ CCI_REG8(0x3961), 0xb1 },
	{ CCI_REG8(0x3637), 0x63 },
	{ CCI_REG8(0x3366), 0x78 },
	{ CCI_REG8(0x33aa), 0x00 },
	{ CCI_REG8(0x320c), 0x09 },
	{ CCI_REG8(0x320d), 0xc4 },
	{ CCI_REG8(0x3f04), 0x04 },
	{ CCI_REG8(0x3f05), 0xbe },
	{ CCI_REG8(0x320e), 0x07 },
	{ CCI_REG8(0x320f), 0x80 },
	{ CCI_REG8(0x3235), 0x0c },
	{ CCI_REG8(0x3236), 0x7e },
	{ CCI_REG8(0x36e9), 0x02 },
	{ CCI_REG8(0x36ea), 0x36 },
	{ CCI_REG8(0x36eb), 0x06 },
	{ CCI_REG8(0x36ec), 0x0e },
	{ CCI_REG8(0x36ed), 0x03 },
	{ CCI_REG8(0x36f9), 0x01 },
	{ CCI_REG8(0x36fa), 0x8a },
	{ CCI_REG8(0x36fb), 0x00 },
	{ CCI_REG8(0x3222), 0x29 },
	{ CCI_REG8(0x3901), 0x02 },
	{ CCI_REG8(0x3635), 0xe2 },
	{ CCI_REG8(0x3963), 0x80 },
	{ CCI_REG8(0x3e1e), 0x34 },
	{ CCI_REG8(0x3211), 0x04 },
	{ CCI_REG8(0x3213), 0x04 },
	{ CCI_REG8(0x320a), 0x06 },
	{ CCI_REG8(0x320b), 0x00 },
	{ CCI_REG8(0x3202), 0x00 },
	{ CCI_REG8(0x3203), 0x00 },
	{ CCI_REG8(0x3206), 0x06 },
	{ CCI_REG8(0x3207), 0x0b },
	{ CCI_REG8(0x330f), 0x04 },
	{ CCI_REG8(0x3310), 0x20 },
	{ CCI_REG8(0x3314), 0x04 },
	{ CCI_REG8(0x330e), 0x50 },
	{ CCI_REG8(0x4827), 0x46 },
	{ CCI_REG8(0x3650), 0x42 },
	{ CCI_REG8(0x5000), 0x06 },
	{ CCI_REG8(0x5780), 0x7f },
	{ CCI_REG8(0x5781), 0x04 },
	{ CCI_REG8(0x5782), 0x03 },
	{ CCI_REG8(0x5783), 0x02 },
	{ CCI_REG8(0x5784), 0x01 },
	{ CCI_REG8(0x5785), 0x18 },
	{ CCI_REG8(0x5786), 0x10 },
	{ CCI_REG8(0x5787), 0x08 },
	{ CCI_REG8(0x5788), 0x02 },
	{ CCI_REG8(0x5789), 0x20 },
	{ CCI_REG8(0x578a), 0x30 },
	{ CCI_REG8(0x3962), 0x09 },
	{ CCI_REG8(0x3946), 0x48 },
	{ CCI_REG8(0x3947), 0x20 },
	{ CCI_REG8(0x3948), 0x0a },
	{ CCI_REG8(0x3949), 0x10 },
	{ CCI_REG8(0x394a), 0x28 },
	{ CCI_REG8(0x394b), 0x48 },
	{ CCI_REG8(0x394e), 0x28 },
	{ CCI_REG8(0x3950), 0x20 },
	{ CCI_REG8(0x3951), 0x10 },
	{ CCI_REG8(0x3940), 0x15 },
	{ CCI_REG8(0x3934), 0x16 },
	{ CCI_REG8(0x3943), 0x20 },
	{ CCI_REG8(0x3952), 0x68 },
	{ CCI_REG8(0x3953), 0x38 },
	{ CCI_REG8(0x3956), 0x38 },
	{ CCI_REG8(0x3957), 0x78 },
	{ CCI_REG8(0x394f), 0x40 },
	{ CCI_REG8(0x3200), 0x00 },
	{ CCI_REG8(0x3201), 0x84 },
	{ CCI_REG8(0x3204), 0x08 },
	{ CCI_REG8(0x3205), 0x8b },
	{ CCI_REG8(0x3208), 0x08 },
	{ CCI_REG8(0x3209), 0x00 },
	{ CCI_REG8(0x3802), 0x00 },
	{ CCI_REG8(0x3e00), 0x00 },
	{ CCI_REG8(0x3e01), 0xc7 },
	{ CCI_REG8(0x3e02), 0xc0 },
	{ CCI_REG8(0x3e03), 0x0b },
	{ CCI_REG8(0x3e06), 0x00 },
	{ CCI_REG8(0x3e07), 0x80 },
	{ CCI_REG8(0x3e08), 0x03 },
	{ CCI_REG8(0x3e09), 0x10 },
	{ CCI_REG8(0x3301), 0x1e },
	{ CCI_REG8(0x3633), 0x23 },
	{ CCI_REG8(0x3630), 0x80 },
	{ CCI_REG8(0x3622), 0xf6 },
};

static const char * const sc4236_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct sc4236 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sc4236_supply_names)];

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
};

static inline struct sc4236 *to_sc4236(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc4236, sd);
}

static u32 sc4236_gain_max(void)
{
	return ((SC4236_FINE_MAX - 1) << (SC4236_STAGES - 1)) * (SC4236_GAIN_UNITY / 16);
}

/* The largest gain step not above a Q10 request, as a stage and a fine step */
static u32 sc4236_gain_floor(u32 gain, unsigned int *stage, unsigned int *fine)
{
	unsigned int s, f;

	gain = clamp_t(u32, gain, SC4236_GAIN_UNITY, sc4236_gain_max());
	s = min_t(unsigned int, ilog2(gain / SC4236_GAIN_UNITY), SC4236_STAGES - 1);
	f = min_t(unsigned int, (gain >> s) / (SC4236_GAIN_UNITY / 16), SC4236_FINE_MAX);
	f = max(f, SC4236_FINE_MIN);

	if (stage)
		*stage = s;
	if (fine)
		*fine = f;

	return (f << s) * (SC4236_GAIN_UNITY / 16);
}

static int sc4236_set_gain(struct sc4236 *sc4236, u32 gain)
{
	unsigned int stage, fine;
	int ret = 0;

	sc4236_gain_floor(gain, &stage, &fine);

	cci_write(sc4236->regmap, SC4236_REG_AGAIN_FINE, fine, &ret);
	cci_write(sc4236->regmap, SC4236_REG_AGAIN_COARSE,
		  (((1 << stage) - 1) << 2) | 0x03, &ret);
	/* The sensor wants less analogue noise reduction on the first stage */
	cci_write(sc4236->regmap, SC4236_REG_GROUP, 0x00, &ret);
	cci_write(sc4236->regmap, SC4236_REG_NOISE, stage ? 0x50 : 0x1e, &ret);
	cci_write(sc4236->regmap, SC4236_REG_GROUP, 0x30, &ret);

	return ret;
}

static int sc4236_set_exposure(struct sc4236 *sc4236, u32 lines)
{
	u32 val = lines * SC4236_EXPOSURE_SCALE;
	int ret = 0;

	cci_write(sc4236->regmap, SC4236_REG_EXP_H, (val >> 12) & 0x0f, &ret);
	cci_write(sc4236->regmap, SC4236_REG_EXP_M, (val >> 4) & 0xff, &ret);
	cci_write(sc4236->regmap, SC4236_REG_EXP_L, (val & 0x0f) << 4, &ret);
	if (val < 160)
		cci_write(sc4236->regmap, SC4236_REG_EXP_NOISE, 0x14, &ret);
	else if (val > 320)
		cci_write(sc4236->regmap, SC4236_REG_EXP_NOISE, 0x04, &ret);

	return ret;
}

static int sc4236_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = sc4236_gain_floor(ctrl->val, NULL, NULL);

	return 0;
}

static int sc4236_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc4236 *sc4236 = container_of(ctrl->handler, struct sc4236, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC4236_HEIGHT + ctrl->val - SC4236_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc4236->exposure,
					       sc4236->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, sc4236->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(sc4236->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = sc4236_set_exposure(sc4236, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc4236_set_gain(sc4236, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(sc4236->regmap, SC4236_REG_VTS_L,
			  (SC4236_HEIGHT + ctrl->val) & 0xff, &ret);
		cci_write(sc4236->regmap, SC4236_REG_VTS_H,
			  (SC4236_HEIGHT + ctrl->val) >> 8, &ret);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		cci_update_bits(sc4236->regmap, SC4236_REG_FLIP,
				SC4236_FLIP_HFLIP | SC4236_FLIP_VFLIP,
				(sc4236->hflip->val ? SC4236_FLIP_HFLIP : 0) |
				(sc4236->vflip->val ? SC4236_FLIP_VFLIP : 0),
				&ret);
		break;
	default:
		break;
	}

	pm_runtime_put(sc4236->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc4236_ctrl_ops = {
	.try_ctrl = sc4236_try_ctrl,
	.s_ctrl = sc4236_set_ctrl,
};

static const s64 sc4236_link_freqs[] = { SC4236_LINK_FREQ };

static int sc4236_init_controls(struct sc4236 *sc4236)
{
	struct v4l2_ctrl_handler *hdl = &sc4236->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ctrl = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
				      sc4236_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, SC4236_PIXEL_RATE,
			  SC4236_PIXEL_RATE, 1, SC4236_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &sc4236_ctrl_ops, V4L2_CID_HBLANK,
				 SC4236_HTS - SC4236_WIDTH,
				 SC4236_HTS - SC4236_WIDTH, 1,
				 SC4236_HTS - SC4236_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sc4236->vblank = v4l2_ctrl_new_std(hdl, &sc4236_ctrl_ops, V4L2_CID_VBLANK,
					   SC4236_VTS_MIN - SC4236_HEIGHT,
					   SC4236_VTS_MAX - SC4236_HEIGHT, 1,
					   SC4236_VTS_DEF - SC4236_HEIGHT);

	sc4236->exposure = v4l2_ctrl_new_std(hdl, &sc4236_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     SC4236_EXPOSURE_MIN,
					     SC4236_VTS_DEF - SC4236_EXPOSURE_MARGIN,
					     1,
					     SC4236_VTS_DEF - SC4236_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &sc4236_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SC4236_GAIN_UNITY, sc4236_gain_max(), 1, SC4236_GAIN_UNITY);

	sc4236->hflip = v4l2_ctrl_new_std(hdl, &sc4236_ctrl_ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sc4236->vflip = v4l2_ctrl_new_std(hdl, &sc4236_ctrl_ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sc4236->hflip);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(sc4236->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &sc4236_ctrl_ops, &props);
	if (ret)
		goto err_free;

	sc4236->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int sc4236_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc4236 *sc4236 = to_sc4236(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sc4236->supplies),
				    sc4236->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(sc4236->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(sc4236->supplies),
				       sc4236->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(sc4236->pwdn_gpio, 0);

	/* Same pulse as the vendor driver: released, asserted, released */
	gpiod_set_value_cansleep(sc4236->reset_gpio, 0);
	fsleep(5000);
	gpiod_set_value_cansleep(sc4236->reset_gpio, 1);
	fsleep(5000);
	gpiod_set_value_cansleep(sc4236->reset_gpio, 0);
	fsleep(5000);

	return 0;
}

static int sc4236_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc4236 *sc4236 = to_sc4236(sd);

	gpiod_set_value_cansleep(sc4236->reset_gpio, 1);
	gpiod_set_value_cansleep(sc4236->pwdn_gpio, 1);
	clk_disable_unprepare(sc4236->xclk);
	regulator_bulk_disable(ARRAY_SIZE(sc4236->supplies), sc4236->supplies);

	return 0;
}

static int sc4236_identify(struct sc4236 *sc4236)
{
	u64 id;
	int ret;

	ret = cci_read(sc4236->regmap, SC4236_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(sc4236->dev, ret, "failed to read chip id\n");

	if (id != SC4236_CHIP_ID)
		return dev_err_probe(sc4236->dev, -ENODEV,
				     "unexpected chip id 0x%04llx\n", id);

	return 0;
}

static int sc4236_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct sc4236 *sc4236 = to_sc4236(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sc4236->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(sc4236->regmap, sc4236_1536p_regs,
				  ARRAY_SIZE(sc4236_1536p_regs), NULL);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&sc4236->ctrls);
	if (ret)
		goto err_put;

	ret = cci_write(sc4236->regmap, SC4236_REG_STREAM, 1, NULL);
	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(sc4236->dev);

	return ret;
}

static int sc4236_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct sc4236 *sc4236 = to_sc4236(sd);
	int ret;

	ret = cci_write(sc4236->regmap, SC4236_REG_STREAM, 0, NULL);
	pm_runtime_put_autosuspend(sc4236->dev);

	return ret;
}

static void sc4236_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = SC4236_WIDTH;
	fmt->height = SC4236_HEIGHT;
	fmt->code = SC4236_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sc4236_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	sc4236_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = SC4236_WIDTH;
	crop->height = SC4236_HEIGHT;

	return 0;
}

static int sc4236_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	sc4236_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int sc4236_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC4236_MBUS_CODE;

	return 0;
}

static int sc4236_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC4236_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC4236_WIDTH;
	fse->max_width = SC4236_WIDTH;
	fse->min_height = SC4236_HEIGHT;
	fse->max_height = SC4236_HEIGHT;

	return 0;
}

static int sc4236_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = SC4236_WIDTH;
		sel->r.height = SC4236_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops sc4236_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sc4236_pad_ops = {
	.enum_mbus_code = sc4236_enum_mbus_code,
	.enum_frame_size = sc4236_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc4236_set_fmt,
	.get_selection = sc4236_get_selection,
	.enable_streams = sc4236_enable_streams,
	.disable_streams = sc4236_disable_streams,
};

static const struct v4l2_subdev_ops sc4236_subdev_ops = {
	.video = &sc4236_video_ops,
	.pad = &sc4236_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc4236_internal_ops = {
	.init_state = sc4236_init_state,
};

static int sc4236_check_endpoint(struct sc4236 *sc4236)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(sc4236->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(sc4236->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(sc4236->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(sc4236->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != SC4236_LINK_FREQ)
		ret = dev_err_probe(sc4236->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    SC4236_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int sc4236_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc4236 *sc4236;
	unsigned int i;
	int ret;

	sc4236 = devm_kzalloc(dev, sizeof(*sc4236), GFP_KERNEL);
	if (!sc4236)
		return -ENOMEM;

	sc4236->dev = dev;

	ret = sc4236_check_endpoint(sc4236);
	if (ret)
		return ret;

	sc4236->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc4236->regmap))
		return dev_err_probe(dev, PTR_ERR(sc4236->regmap),
				     "failed to init CCI\n");

	sc4236->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       SC4236_XCLK_FREQ);
	if (IS_ERR(sc4236->xclk))
		return dev_err_probe(dev, PTR_ERR(sc4236->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(sc4236_supply_names); i++)
		sc4236->supplies[i].supply = sc4236_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sc4236->supplies),
				      sc4236->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	sc4236->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc4236->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc4236->reset_gpio),
				     "failed to get reset gpio\n");

	sc4236->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sc4236->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sc4236->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&sc4236->sd, client, &sc4236_subdev_ops);
	sc4236->sd.internal_ops = &sc4236_internal_ops;
	sc4236->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc4236->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sc4236->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sc4236->sd.entity, 1, &sc4236->pad);
	if (ret)
		return ret;

	ret = sc4236_init_controls(sc4236);
	if (ret)
		goto err_entity;

	sc4236->sd.state_lock = sc4236->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sc4236->sd);
	if (ret)
		goto err_ctrls;

	ret = sc4236_power_on(dev);
	if (ret)
		goto err_subdev;

	ret = sc4236_identify(sc4236);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&sc4236->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	sc4236_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc4236->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&sc4236->ctrls);
err_entity:
	media_entity_cleanup(&sc4236->sd.entity);

	return ret;
}

static void sc4236_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc4236 *sc4236 = to_sc4236(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc4236->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc4236_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc4236_pm_ops, sc4236_power_off,
				 sc4236_power_on, NULL);

static const struct of_device_id sc4236_of_match[] = {
	{ .compatible = "smartsens,sc4236" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc4236_of_match);

static struct i2c_driver sc4236_driver = {
	.driver = {
		.name = "sc4236",
		.of_match_table = sc4236_of_match,
		.pm = pm_ptr(&sc4236_pm_ops),
	},
	.probe = sc4236_probe,
	.remove = sc4236_remove,
};
module_i2c_driver(sc4236_driver);

MODULE_DESCRIPTION("SmartSens SC4236 image sensor driver");
MODULE_LICENSE("GPL");
