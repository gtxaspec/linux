// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the OmniVision OS02N10 1920x1080 RAW10 MIPI CSI-2 image sensor
 *
 * The register sequences are those of the sensor vendor's drivers for the
 * primary and the secondary sensor of a two-sensor camera. Analogue gain is
 * exposed in linear Q10 units (1024 = 1.0x) and the driver rounds a request
 * down to the nearest step the sensor has, so a consumer reads back the gain
 * the sensor really has.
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
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* Every register lives on a page, selected by register 0xfd */
#define OS02N10_REG_PAGE		CCI_REG8(0xfd)
#define OS02N10_PAGE_0			0
#define OS02N10_PAGE_1			1

/* Page 0 */
#define OS02N10_REG_CHIP_ID0		CCI_REG8(0x02)
#define OS02N10_REG_CHIP_ID1		CCI_REG8(0x03)
#define OS02N10_REG_CHIP_ID2		CCI_REG8(0x04)
#define OS02N10_REG_CHIP_ID3		CCI_REG8(0x05)
#define OS02N10_CHIP_ID			0x53024e10
#define OS02N10_REG_STREAM		CCI_REG8(0x23)
#define OS02N10_STREAM_ON		0x01
#define OS02N10_STREAM_OFF		0x00
#define OS02N10_REG_LATCH		CCI_REG8(0xfb)

/* Page 1; the sensor takes the values written there when 0xfe is written */
#define OS02N10_REG_EXPOSURE		CCI_REG16(0x0e)
#define OS02N10_REG_VTS			CCI_REG16(0x14)
#define OS02N10_REG_AGAIN		CCI_REG8(0x24)
#define OS02N10_REG_UPDATE		CCI_REG8(0xfe)
#define OS02N10_UPDATE			0x02
/* The primary sensor of a frame synchronised pair, once it streams */
#define OS02N10_REG_SYNC_HI		CCI_REG8(0xd6)
#define OS02N10_REG_SYNC_LO		CCI_REG8(0xd7)

/*
 * The master of a frame synchronised pair starts the sync when the receiver
 * is running, which only the host knows: it presses this button then
 */
#define OS02N10_CID_FRAME_SYNC_START	(V4L2_CID_USER_BASE | 0x1f00)

#define OS02N10_WIDTH			1920
#define OS02N10_HEIGHT			1080
#define OS02N10_MBUS_CODE		MEDIA_BUS_FMT_SBGGR10_1X10
#define OS02N10_XCLK_FREQ		(27 * HZ_PER_MHZ)
/* Two lanes at 783 Mbit/s */
#define OS02N10_LINK_FREQ		391500000UL
/* The line is 4350 pixel clocks long: 1142 lines of it are 15 fps */
#define OS02N10_HTS			4350
#define OS02N10_PIXEL_RATE		74515500
#define OS02N10_VTS_DEF			1142
#define OS02N10_VTS_MAX			0xffff
#define OS02N10_EXPOSURE_MIN		2
#define OS02N10_EXPOSURE_MARGIN		9

/*
 * V4L2_CID_ANALOGUE_GAIN unit: linear gain in Q10 fixed point, 1024 = 1.0x.
 *
 * The register is the gain in 1/16: every step up to 2x, every second one
 * up to 4x, every fourth one up to 8x and every eighth one up to 15.5x.
 */
#define OS02N10_GAIN_UNITY		1024
#define OS02N10_GAIN_REG_MIN		0x10
#define OS02N10_GAIN_REG_MAX		0xf8
#define OS02N10_GAIN_PER_REG		(OS02N10_GAIN_UNITY / OS02N10_GAIN_REG_MIN)

enum os02n10_sync {
	OS02N10_SYNC_NONE,
	OS02N10_SYNC_MASTER,
	OS02N10_SYNC_SLAVE,
};

/* in the order of enum os02n10_sync after OS02N10_SYNC_NONE */
static const char * const os02n10_sync_names[] = { "master", "slave" };

/* What the primary and the secondary sensor have in common, up to the VTS */
static const struct cci_reg_sequence os02n10_regs_a[] = {
	{ CCI_REG8(0xfc), 0x01 },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0xba), 0x02 },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0xb1), 0x14 },
	{ CCI_REG8(0xba), 0x00 },
	{ CCI_REG8(0x1a), 0x00 },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x0e), 0x01 },
	{ CCI_REG8(0x0f), 0x00 },
	{ CCI_REG8(0x24), 0x10 },
	{ CCI_REG8(0x14), 0x04 },
	{ CCI_REG8(0x15), 0x76 },
};

/* The secondary sensor takes its frame start from the primary one */
static const struct cci_reg_sequence os02n10_slave_regs_a[] = {
	{ CCI_REG8(0x17), 0x01 },
};

static const struct cci_reg_sequence os02n10_regs_b[] = {
	{ CCI_REG8(0x2f), 0x30 },
	{ CCI_REG8(0xfe), 0x02 },
	{ CCI_REG8(0x2b), 0xff },
	{ CCI_REG8(0x30), 0x00 },
	{ CCI_REG8(0x31), 0x16 },
	{ CCI_REG8(0x32), 0x25 },
	{ CCI_REG8(0x33), 0xfb },
	{ CCI_REG8(0xfd), 0x01 },
	{ CCI_REG8(0x50), 0x03 },
	{ CCI_REG8(0x51), 0x07 },
	{ CCI_REG8(0x52), 0x04 },
	{ CCI_REG8(0x53), 0x05 },
	{ CCI_REG8(0x57), 0x52 },
	{ CCI_REG8(0x66), 0x04 },
	{ CCI_REG8(0x6d), 0x58 },
	{ CCI_REG8(0x77), 0x01 },
	{ CCI_REG8(0x79), 0x44 },
	{ CCI_REG8(0x7c), 0x01 },
	{ CCI_REG8(0x90), 0x3b },
	{ CCI_REG8(0x91), 0x0b },
	{ CCI_REG8(0x92), 0x18 },
	{ CCI_REG8(0x95), 0x40 },
	{ CCI_REG8(0x99), 0x05 },
	{ CCI_REG8(0xaa), 0x0e },
	{ CCI_REG8(0xab), 0x0c },
	{ CCI_REG8(0xac), 0x10 },
	{ CCI_REG8(0xad), 0x10 },
	{ CCI_REG8(0xae), 0x20 },
	{ CCI_REG8(0xb0), 0x0e },
	{ CCI_REG8(0xb1), 0x0f },
	{ CCI_REG8(0xb2), 0x1a },
	{ CCI_REG8(0xb3), 0x1c },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0xb0), 0x00 },
	{ CCI_REG8(0xb1), 0x14 },
	{ CCI_REG8(0xb2), 0x00 },
	{ CCI_REG8(0xb3), 0x10 },
	{ CCI_REG8(0xfd), 0x03 },
	{ CCI_REG8(0x08), 0x00 },
	{ CCI_REG8(0x09), 0x20 },
	{ CCI_REG8(0x0a), 0x02 },
	{ CCI_REG8(0x0b), 0x80 },
	{ CCI_REG8(0x11), 0x41 },
	{ CCI_REG8(0x12), 0x41 },
	{ CCI_REG8(0x13), 0x41 },
	{ CCI_REG8(0x14), 0x41 },
	{ CCI_REG8(0x17), 0x68 },
	{ CCI_REG8(0x18), 0x68 },
	{ CCI_REG8(0x19), 0x68 },
	{ CCI_REG8(0x1a), 0x68 },
	{ CCI_REG8(0x1b), 0xc0 },
	{ CCI_REG8(0x1d), 0x01 },
	{ CCI_REG8(0x1f), 0x80 },
	{ CCI_REG8(0x20), 0x40 },
	{ CCI_REG8(0x21), 0x80 },
	{ CCI_REG8(0x22), 0x40 },
	{ CCI_REG8(0x23), 0x88 },
	{ CCI_REG8(0x4b), 0x06 },
	{ CCI_REG8(0x58), 0x7b },
	{ CCI_REG8(0x59), 0x17 },
	{ CCI_REG8(0x5a), 0x32 },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x08), 0x1d },
	{ CCI_REG8(0x09), 0x00 },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x13), 0xbe },
	{ CCI_REG8(0x14), 0x02 },
	{ CCI_REG8(0x4c), 0x24 },
	{ CCI_REG8(0xb6), 0x00 },
	{ CCI_REG8(0xb7), 0x08 },
	{ CCI_REG8(0xb9), 0xd6 },
	{ CCI_REG8(0xc6), 0xa5 },
	{ CCI_REG8(0xc7), 0x77 },
	{ CCI_REG8(0xc9), 0x22 },
	{ CCI_REG8(0xca), 0x52 },
	{ CCI_REG8(0xd7), 0xaa },
	{ CCI_REG8(0xbc), 0x1f },
	{ CCI_REG8(0xbd), 0x60 },
	{ CCI_REG8(0xbe), 0x78 },
	{ CCI_REG8(0xbf), 0xa5 },
	{ CCI_REG8(0xcb), 0x00 },
	{ CCI_REG8(0xcc), 0x00 },
	{ CCI_REG8(0xce), 0x20 },
	{ CCI_REG8(0xcf), 0x3f },
	{ CCI_REG8(0xd0), 0x76 },
	{ CCI_REG8(0xd1), 0xec },
	{ CCI_REG8(0xfd), 0x04 },
	{ CCI_REG8(0x1b), 0x01 },
	{ CCI_REG8(0xfd), 0x03 },
	{ CCI_REG8(0x01), 0x04 },
	{ CCI_REG8(0x02), 0x07 },
	{ CCI_REG8(0x03), 0x80 },
	{ CCI_REG8(0x05), 0x04 },
	{ CCI_REG8(0x06), 0x04 },
	{ CCI_REG8(0x07), 0x38 },
	{ CCI_REG8(0xfd), 0x00 },
	{ CCI_REG8(0x1e), 0x0f },
	{ CCI_REG8(0x1d), 0xa1 },
	{ CCI_REG8(0x21), 0x04 },
	{ CCI_REG8(0x24), 0x02 },
	{ CCI_REG8(0x27), 0x07 },
	{ CCI_REG8(0x28), 0x80 },
	{ CCI_REG8(0x29), 0x04 },
	{ CCI_REG8(0x2a), 0x38 },
	{ CCI_REG8(0x2d), 0x04 },
	{ CCI_REG8(0x2e), 0x03 },
	{ CCI_REG8(0x2f), 0x0c },
	{ CCI_REG8(0x31), 0x04 },
	{ CCI_REG8(0x32), 0x1a },
	{ CCI_REG8(0x33), 0x04 },
	{ CCI_REG8(0x34), 0x05 },
	{ CCI_REG8(0x3f), 0x40 },
	{ CCI_REG8(0x40), 0xf3 },
	{ CCI_REG8(0xfd), 0x00 },
};

static const struct cci_reg_sequence os02n10_regs_c[] = {
	{ CCI_REG8(0x52), 0x01 },
};

static const struct cci_reg_sequence os02n10_master_regs_d[] = {
	{ CCI_REG8(0xe7), 0x01 },
	{ OS02N10_REG_PAGE, OS02N10_PAGE_1 },
	{ CCI_REG8(0xd0), 0x80 },
	{ CCI_REG8(0xd3), 0x01 },
	{ CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xd9), 0x01 },
	{ CCI_REG8(0xda), 0x01 },
	{ CCI_REG8(0xdb), 0x00 },
};

static const struct cci_reg_sequence os02n10_slave_regs_d[] = {
	{ OS02N10_REG_PAGE, OS02N10_PAGE_1 },
	{ CCI_REG8(0xd0), 0x10 },
	{ OS02N10_REG_SYNC_HI, 0x00 },
	{ OS02N10_REG_SYNC_LO, 0x08 },
	{ CCI_REG8(0xdd), 0x03 },
	{ CCI_REG8(0x4b), 0xc0 },
};

static const struct cci_reg_sequence os02n10_regs_e[] = {
	{ OS02N10_REG_PAGE, OS02N10_PAGE_0 },
	{ CCI_REG8(0xd0), 0x76 },
};

static const struct cci_reg_sequence os02n10_master_regs_f[] = {
	{ CCI_REG8(0xd3), 0x04 },
	{ CCI_REG8(0xd4), 0x04 },
	{ CCI_REG8(0xd5), 0x04 },
};

static const struct cci_reg_sequence os02n10_regs_g[] = {
	{ OS02N10_REG_SYNC_HI, 0xaa },
	{ OS02N10_REG_SYNC_LO, 0xaa },
};

static const struct cci_reg_sequence os02n10_master_regs_h[] = {
	{ CCI_REG8(0xd8), 0x00 },
	{ CCI_REG8(0xd9), 0x00 },
	{ CCI_REG8(0xda), 0x00 },
	{ CCI_REG8(0xdb), 0x00 },
};

static const struct cci_reg_sequence os02n10_slave_regs_h[] = {
	{ CCI_REG8(0xdd), 0x00 },
};

static const s64 os02n10_link_freqs[] = { OS02N10_LINK_FREQ };

static const char * const os02n10_supply_names[] = {
	"iovdd",
	"avdd",
	"dvdd",
};

struct os02n10 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(os02n10_supply_names)];
	enum os02n10_sync sync;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct os02n10 *to_os02n10(struct v4l2_subdev *sd)
{
	return container_of(sd, struct os02n10, sd);
}

/* Round down to a gain the sensor has: the steps widen with the gain */
static u32 os02n10_gain_floor(u32 gain)
{
	u32 reg = clamp(gain / OS02N10_GAIN_PER_REG, OS02N10_GAIN_REG_MIN,
			OS02N10_GAIN_REG_MAX);

	if (reg >= 0x80)
		reg &= ~7;
	else if (reg >= 0x40)
		reg &= ~3;
	else if (reg >= 0x20)
		reg &= ~1;

	return reg * OS02N10_GAIN_PER_REG;
}

static int os02n10_try_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_ANALOGUE_GAIN)
		ctrl->val = os02n10_gain_floor(ctrl->val);

	return 0;
}

static int os02n10_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct os02n10 *os02n10 = container_of(ctrl->handler, struct os02n10, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = OS02N10_HEIGHT + ctrl->val - OS02N10_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(os02n10->exposure,
					       os02n10->exposure->minimum,
					       exp_max, 1,
					       min_t(s64, os02n10->exposure->val,
						     exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(os02n10->dev))
		return 0;

	cci_write(os02n10->regmap, OS02N10_REG_PAGE, OS02N10_PAGE_1, &ret);

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(os02n10->regmap, OS02N10_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(os02n10->regmap, OS02N10_REG_AGAIN,
			  ctrl->val / OS02N10_GAIN_PER_REG, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(os02n10->regmap, OS02N10_REG_VTS,
			  OS02N10_HEIGHT + ctrl->val, &ret);
		break;
	case OS02N10_CID_FRAME_SYNC_START:
		cci_write(os02n10->regmap, OS02N10_REG_SYNC_HI, 0x04, &ret);
		cci_write(os02n10->regmap, OS02N10_REG_SYNC_LO, 0x70, &ret);
		goto out;
	default:
		goto out;
	}

	cci_write(os02n10->regmap, OS02N10_REG_UPDATE, OS02N10_UPDATE, &ret);
out:
	pm_runtime_put(os02n10->dev);

	return ret;
}

static const struct v4l2_ctrl_ops os02n10_ctrl_ops = {
	.try_ctrl = os02n10_try_ctrl,
	.s_ctrl = os02n10_set_ctrl,
};

static const struct v4l2_ctrl_config os02n10_sync_start = {
	.ops = &os02n10_ctrl_ops,
	.id = OS02N10_CID_FRAME_SYNC_START,
	.name = "Frame Sync Start",
	.type = V4L2_CTRL_TYPE_BUTTON,
	.flags = V4L2_CTRL_FLAG_WRITE_ONLY | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE,
};

static int os02n10_init_controls(struct os02n10 *os02n10)
{
	struct v4l2_ctrl_handler *hdl = &os02n10->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	link_freq = v4l2_ctrl_new_int_menu(hdl, NULL, V4L2_CID_LINK_FREQ, 0, 0,
					   os02n10_link_freqs);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE, OS02N10_PIXEL_RATE,
			  OS02N10_PIXEL_RATE, 1, OS02N10_PIXEL_RATE);

	os02n10->hblank = v4l2_ctrl_new_std(hdl, &os02n10_ctrl_ops,
					    V4L2_CID_HBLANK,
					    OS02N10_HTS - OS02N10_WIDTH,
					    OS02N10_HTS - OS02N10_WIDTH, 1,
					    OS02N10_HTS - OS02N10_WIDTH);
	if (os02n10->hblank)
		os02n10->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* The default frame is the shortest one the line allows: 15 fps */
	os02n10->vblank = v4l2_ctrl_new_std(hdl, &os02n10_ctrl_ops,
					    V4L2_CID_VBLANK,
					    OS02N10_VTS_DEF - OS02N10_HEIGHT,
					    OS02N10_VTS_MAX - OS02N10_HEIGHT, 1,
					    OS02N10_VTS_DEF - OS02N10_HEIGHT);

	os02n10->exposure = v4l2_ctrl_new_std(hdl, &os02n10_ctrl_ops,
					      V4L2_CID_EXPOSURE,
					      OS02N10_EXPOSURE_MIN,
					      OS02N10_VTS_DEF -
					      OS02N10_EXPOSURE_MARGIN, 1,
					      OS02N10_VTS_DEF -
					      OS02N10_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &os02n10_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OS02N10_GAIN_UNITY,
			  OS02N10_GAIN_REG_MAX * OS02N10_GAIN_PER_REG, 1,
			  OS02N10_GAIN_UNITY);

	if (os02n10->sync == OS02N10_SYNC_MASTER)
		v4l2_ctrl_new_custom(hdl, &os02n10_sync_start, NULL);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(os02n10->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &os02n10_ctrl_ops, &props);
	if (ret)
		goto err_free;

	os02n10->sd.ctrl_handler = hdl;

	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);

	return ret;
}

static int os02n10_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct os02n10 *os02n10 = to_os02n10(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(os02n10->supplies),
				    os02n10->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(os02n10->xclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(os02n10->supplies),
				       os02n10->supplies);
		return ret;
	}

	gpiod_set_value_cansleep(os02n10->pwdn_gpio, 0);
	fsleep(10000);

	return 0;
}

static int os02n10_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct os02n10 *os02n10 = to_os02n10(sd);

	gpiod_set_value_cansleep(os02n10->pwdn_gpio, 1);
	clk_disable_unprepare(os02n10->xclk);
	regulator_bulk_disable(ARRAY_SIZE(os02n10->supplies), os02n10->supplies);

	return 0;
}

/*
 * The pulse of the vendor driver, given once at probe. The RESETB pin of a
 * two-sensor camera can be one line for both sensors, so it is never
 * asserted again when the sensor is powered off or on.
 */
static void os02n10_reset(struct os02n10 *os02n10)
{
	gpiod_set_value_cansleep(os02n10->reset_gpio, 1);
	fsleep(100000);
	gpiod_set_value_cansleep(os02n10->reset_gpio, 0);
	fsleep(100000);
}

static int os02n10_identify(struct os02n10 *os02n10)
{
	u64 id = 0, v;
	int ret = 0;

	cci_write(os02n10->regmap, OS02N10_REG_PAGE, OS02N10_PAGE_0, &ret);
	cci_read(os02n10->regmap, OS02N10_REG_CHIP_ID0, &v, &ret);
	id = v << 24;
	cci_read(os02n10->regmap, OS02N10_REG_CHIP_ID1, &v, &ret);
	id |= v << 16;
	cci_read(os02n10->regmap, OS02N10_REG_CHIP_ID2, &v, &ret);
	id |= v << 8;
	cci_read(os02n10->regmap, OS02N10_REG_CHIP_ID3, &v, &ret);
	id |= v;
	if (ret)
		return dev_err_probe(os02n10->dev, ret, "failed to read chip id\n");

	if (id != OS02N10_CHIP_ID)
		return dev_err_probe(os02n10->dev, -ENODEV,
				     "unexpected chip id 0x%08llx\n", id);

	return 0;
}

static void os02n10_seq(struct regmap *map, const struct cci_reg_sequence *seq,
			unsigned int len, int *ret)
{
	cci_multi_reg_write(map, seq, len, ret);
}

static int os02n10_write_regs(struct os02n10 *os02n10)
{
	bool slave = os02n10->sync == OS02N10_SYNC_SLAVE;
	struct regmap *map = os02n10->regmap;
	int ret = 0;

	os02n10_seq(map, os02n10_regs_a, ARRAY_SIZE(os02n10_regs_a), &ret);
	if (slave)
		os02n10_seq(map, os02n10_slave_regs_a, ARRAY_SIZE(os02n10_slave_regs_a), &ret);
	os02n10_seq(map, os02n10_regs_b, ARRAY_SIZE(os02n10_regs_b), &ret);
	cci_write(map, CCI_REG8(0x1a), slave ? 0x11 : 0x12, &ret);
	os02n10_seq(map, os02n10_regs_c, ARRAY_SIZE(os02n10_regs_c), &ret);
	if (slave)
		os02n10_seq(map, os02n10_slave_regs_d, ARRAY_SIZE(os02n10_slave_regs_d), &ret);
	else
		os02n10_seq(map, os02n10_master_regs_d, ARRAY_SIZE(os02n10_master_regs_d), &ret);
	os02n10_seq(map, os02n10_regs_e, ARRAY_SIZE(os02n10_regs_e), &ret);
	if (!slave)
		os02n10_seq(map, os02n10_master_regs_f, ARRAY_SIZE(os02n10_master_regs_f), &ret);
	os02n10_seq(map, os02n10_regs_g, ARRAY_SIZE(os02n10_regs_g), &ret);
	if (slave)
		os02n10_seq(map, os02n10_slave_regs_h, ARRAY_SIZE(os02n10_slave_regs_h), &ret);
	else
		os02n10_seq(map, os02n10_master_regs_h, ARRAY_SIZE(os02n10_master_regs_h), &ret);

	cci_write(map, OS02N10_REG_PAGE, OS02N10_PAGE_0, &ret);

	return ret;
}

static int os02n10_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct os02n10 *os02n10 = to_os02n10(sd);
	struct regmap *map = os02n10->regmap;
	int ret;

	ret = pm_runtime_resume_and_get(os02n10->dev);
	if (ret < 0)
		return ret;

	ret = os02n10_write_regs(os02n10);
	if (ret)
		goto err_put;

	ret = __v4l2_ctrl_handler_setup(&os02n10->ctrls);
	if (ret)
		goto err_put;

	cci_write(map, OS02N10_REG_PAGE, OS02N10_PAGE_0, &ret);
	cci_write(map, OS02N10_REG_STREAM, OS02N10_STREAM_ON, &ret);
	cci_write(map, OS02N10_REG_LATCH, 0x03, &ret);

	if (ret)
		goto err_put;

	return 0;

err_put:
	pm_runtime_put_autosuspend(os02n10->dev);

	return ret;
}

static int os02n10_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct os02n10 *os02n10 = to_os02n10(sd);
	int ret = 0;

	cci_write(os02n10->regmap, OS02N10_REG_PAGE, OS02N10_PAGE_0, &ret);
	cci_write(os02n10->regmap, OS02N10_REG_STREAM, OS02N10_STREAM_OFF, &ret);
	pm_runtime_put_autosuspend(os02n10->dev);

	return ret;
}

static void os02n10_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = OS02N10_WIDTH;
	fmt->height = OS02N10_HEIGHT;
	fmt->code = OS02N10_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int os02n10_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, 0);

	os02n10_fill_format(v4l2_subdev_state_get_format(state, 0));
	crop->left = 0;
	crop->top = 0;
	crop->width = OS02N10_WIDTH;
	crop->height = OS02N10_HEIGHT;

	return 0;
}

static int os02n10_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked for, report the one we have */
	os02n10_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int os02n10_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = OS02N10_MBUS_CODE;

	return 0;
}

static int os02n10_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != OS02N10_MBUS_CODE)
		return -EINVAL;

	fse->min_width = OS02N10_WIDTH;
	fse->max_width = OS02N10_WIDTH;
	fse->min_height = OS02N10_HEIGHT;
	fse->max_height = OS02N10_HEIGHT;

	return 0;
}

static int os02n10_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = OS02N10_WIDTH;
		sel->r.height = OS02N10_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops os02n10_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops os02n10_pad_ops = {
	.enum_mbus_code = os02n10_enum_mbus_code,
	.enum_frame_size = os02n10_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = os02n10_set_fmt,
	.get_selection = os02n10_get_selection,
	.enable_streams = os02n10_enable_streams,
	.disable_streams = os02n10_disable_streams,
};

static const struct v4l2_subdev_ops os02n10_subdev_ops = {
	.video = &os02n10_video_ops,
	.pad = &os02n10_pad_ops,
};

static const struct v4l2_subdev_internal_ops os02n10_internal_ops = {
	.init_state = os02n10_init_state,
};

static int os02n10_check_endpoint(struct os02n10 *os02n10)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *handle;
	int ret;

	handle = fwnode_graph_get_endpoint_by_id(dev_fwnode(os02n10->dev), 0, 0,
						 FWNODE_GRAPH_ENDPOINT_NEXT |
						 FWNODE_GRAPH_DEVICE_DISABLED);
	if (!handle)
		return dev_err_probe(os02n10->dev, -EINVAL,
				     "missing endpoint node\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(handle, &ep);
	fwnode_handle_put(handle);
	if (ret)
		return dev_err_probe(os02n10->dev, ret,
				     "failed to parse endpoint\n");

	if (ep.bus.mipi_csi2.num_data_lanes != 2)
		ret = dev_err_probe(os02n10->dev, -EINVAL,
				    "only 2 data lanes are supported\n");
	else if (ep.nr_of_link_frequencies != 1 ||
		 ep.link_frequencies[0] != OS02N10_LINK_FREQ)
		ret = dev_err_probe(os02n10->dev, -EINVAL,
				    "link-frequencies must be <%lu>\n",
				    OS02N10_LINK_FREQ);

	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static int os02n10_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct os02n10 *os02n10;
	const char *role;
	unsigned int i;
	int ret;

	os02n10 = devm_kzalloc(dev, sizeof(*os02n10), GFP_KERNEL);
	if (!os02n10)
		return -ENOMEM;

	os02n10->dev = dev;

	ret = os02n10_check_endpoint(os02n10);
	if (ret)
		return ret;

	if (!device_property_read_string(dev, "ovti,frame-sync", &role)) {
		i = match_string(os02n10_sync_names,
				 ARRAY_SIZE(os02n10_sync_names), role);
		if (i >= ARRAY_SIZE(os02n10_sync_names))
			return dev_err_probe(dev, -EINVAL,
					     "bad ovti,frame-sync %s\n", role);
		os02n10->sync = OS02N10_SYNC_MASTER + i;
	}

	os02n10->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(os02n10->regmap))
		return dev_err_probe(dev, PTR_ERR(os02n10->regmap),
				     "failed to init CCI\n");

	os02n10->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
							OS02N10_XCLK_FREQ);
	if (IS_ERR(os02n10->xclk))
		return dev_err_probe(dev, PTR_ERR(os02n10->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(os02n10_supply_names); i++)
		os02n10->supplies[i].supply = os02n10_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(os02n10->supplies),
				      os02n10->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	os02n10->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(os02n10->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(os02n10->reset_gpio),
				     "failed to get reset gpio\n");

	os02n10->pwdn_gpio = devm_gpiod_get_optional(dev, "powerdown",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(os02n10->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(os02n10->pwdn_gpio),
				     "failed to get powerdown gpio\n");

	v4l2_i2c_subdev_init(&os02n10->sd, client, &os02n10_subdev_ops);
	os02n10->sd.internal_ops = &os02n10_internal_ops;
	os02n10->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	os02n10->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	os02n10->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&os02n10->sd.entity, 1, &os02n10->pad);
	if (ret)
		return ret;

	ret = os02n10_init_controls(os02n10);
	if (ret)
		goto err_entity;

	os02n10->sd.state_lock = os02n10->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&os02n10->sd);
	if (ret)
		goto err_ctrls;

	ret = os02n10_power_on(dev);
	if (ret)
		goto err_subdev;

	os02n10_reset(os02n10);

	ret = os02n10_identify(os02n10);
	if (ret)
		goto err_power;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&os02n10->sd);
	if (ret)
		goto err_rpm;

	pm_runtime_put_autosuspend(dev);

	return 0;

err_rpm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
err_power:
	os02n10_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&os02n10->sd);
err_ctrls:
	v4l2_ctrl_handler_free(&os02n10->ctrls);
err_entity:
	media_entity_cleanup(&os02n10->sd.entity);

	return ret;
}

static void os02n10_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct os02n10 *os02n10 = to_os02n10(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&os02n10->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		os02n10_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(os02n10_pm_ops, os02n10_power_off,
				 os02n10_power_on, NULL);

static const struct of_device_id os02n10_of_match[] = {
	{ .compatible = "ovti,os02n10" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, os02n10_of_match);

static struct i2c_driver os02n10_driver = {
	.driver = {
		.name = "os02n10",
		.of_match_table = os02n10_of_match,
		.pm = pm_ptr(&os02n10_pm_ops),
	},
	.probe = os02n10_probe,
	.remove = os02n10_remove,
};
module_i2c_driver(os02n10_driver);

MODULE_DESCRIPTION("OmniVision OS02N10 image sensor driver");
MODULE_LICENSE("GPL");
