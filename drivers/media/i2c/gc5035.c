// SPDX-License-Identifier: GPL-2.0-only
/*
 * GalaxyCore GC5035 5 MP image sensor driver
 *
 * The register tables come from the MediaTek kernel of the Xiaomi Redmi 9A.
 * Not in here: the defect pixel list in the sensor's OTP memory.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define GC5035_REG_PAGE		0xfe
#define GC5035_REG_ID_H		0xf0
#define GC5035_REG_ID_L		0xf1
#define  GC5035_ID		0x5035
/* Page 0 */
#define GC5035_REG_EXPOSURE_H	0x03
#define GC5035_REG_EXPOSURE_L	0x04
#define GC5035_REG_STREAMING	0x3e
#define  GC5035_STREAMING_ON	0x91
#define  GC5035_STREAMING_OFF	0x01
#define GC5035_REG_VTS_H	0x41
#define GC5035_REG_VTS_L	0x42
#define GC5035_REG_FINE_GAIN_H	0xb1
#define GC5035_REG_FINE_GAIN_L	0xb2
#define GC5035_REG_GAIN		0xb6

#define GC5035_WIDTH		2592
#define GC5035_HEIGHT		1944
#define GC5035_CODE		MEDIA_BUS_FMT_SRGGB10_1X10
#define GC5035_LANES		2U
#define GC5035_CLOCK_RATE	(26 * HZ_PER_MHZ)
#define GC5035_DVDD_UV		1200000

/* The sensor takes the frame length and the exposure in steps of 4 lines */
#define GC5035_VTS_MAX		0x3ffc
#define GC5035_EXPOSURE_MIN	4
#define GC5035_EXPOSURE_STEP	4
#define GC5035_EXPOSURE_MARGIN	16
/* The gain is code / 256 */
#define GC5035_GAIN_UNIT	256
#define GC5035_GAIN_MIN		GC5035_GAIN_UNIT
#define GC5035_GAIN_MAX		(16 * GC5035_GAIN_UNIT)

/* The steps of the analogue gain: its value and its register */
static const struct {
	u16 gain;
	u8 reg;
} gc5035_gains[] = {
	{ 256, 0 }, { 302, 1 }, { 358, 2 }, { 425, 3 }, { 502, 8 }, { 599, 9 },
	{ 717, 10 }, { 845, 11 }, { 998, 12 }, { 1203, 13 }, { 1434, 14 }, { 1710, 15 },
	{ 1997, 16 }, { 2355, 17 }, { 2816, 18 }, { 3318, 19 }, { 3994, 20 },
};

static const char * const gc5035_supply_names[] = { "dovdd", "avdd", "dvdd" };
#define GC5035_SUPPLY_DVDD	2

struct gc5035_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u64 pixel_rate;
	unsigned int link_freq;		/* index */
	const struct reg_sequence *regs;
	unsigned int num_regs;
};

struct gc5035 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *clk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(gc5035_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	const struct gc5035_mode *mode;
};

static const struct reg_sequence gc5035_init[] = {
	{ 0xfc, 0x01 }, { 0xf4, 0x40 }, { 0xf5, 0xe9 }, { 0xf6, 0x14 },
	{ 0xf8, 0x45 }, { 0xf9, 0x82 }, { 0xfa, 0x00 }, { 0xfc, 0x81 },
	{ 0xfe, 0x00 }, { 0x36, 0x01 }, { 0xd3, 0x87 }, { 0x36, 0x00 },
	{ 0x33, 0x00 }, { 0xfe, 0x03 }, { 0x01, 0xe7 }, { 0xf7, 0x01 },
	{ 0xfc, 0x8f }, { 0xfc, 0x8f }, { 0xfc, 0x8e }, { 0xfe, 0x00 },
	{ 0xee, 0x30 }, { 0x87, 0x18 }, { 0xfe, 0x01 }, { 0x8c, 0x90 },
	{ 0xfe, 0x00 }, { 0xfe, 0x00 }, { 0x05, 0x02 }, { 0x06, 0xde },
	{ 0x9d, 0x34 }, { 0x09, 0x00 }, { 0x0a, 0x04 }, { 0x0b, 0x00 },
	{ 0x0c, 0x03 }, { 0x0d, 0x07 }, { 0x0e, 0xa8 }, { 0x0f, 0x0a },
	{ 0x10, 0x30 }, { 0x11, 0x02 }, { 0x17, 0x80 }, { 0x19, 0x05 },
	{ 0xfe, 0x02 }, { 0x30, 0x03 }, { 0x31, 0x03 }, { 0xfe, 0x00 },
	{ 0xd9, 0xc0 }, { 0x1b, 0x20 }, { 0x21, 0x48 }, { 0x28, 0x22 },
	{ 0x29, 0x58 }, { 0x44, 0x20 }, { 0x4b, 0x10 }, { 0x4e, 0x1a },
	{ 0x50, 0x11 }, { 0x52, 0x33 }, { 0x53, 0x44 }, { 0x55, 0x10 },
	{ 0x5b, 0x11 }, { 0xc5, 0x02 }, { 0x8c, 0x1a }, { 0xfe, 0x02 },
	{ 0x33, 0x05 }, { 0x32, 0x38 }, { 0xfe, 0x00 }, { 0x91, 0x80 },
	{ 0x92, 0x28 }, { 0x93, 0x20 }, { 0x95, 0xa0 }, { 0x96, 0xe0 },
	{ 0xd5, 0xfc }, { 0x97, 0x28 }, { 0x16, 0x0c }, { 0x1a, 0x1a },
	{ 0x1f, 0x11 }, { 0x20, 0x10 }, { 0x46, 0x83 }, { 0x4a, 0x04 },
	{ 0x54, 0x02 }, { 0x62, 0x00 }, { 0x72, 0x8f }, { 0x73, 0x89 },
	{ 0x7a, 0x05 }, { 0x7d, 0xcc }, { 0x90, 0x00 }, { 0xce, 0x18 },
	{ 0xd0, 0xb2 }, { 0xd2, 0x40 }, { 0xe6, 0xe0 }, { 0xfe, 0x01 },
	{ 0x87, 0x51 }, { 0xfe, 0x02 }, { 0x12, 0x01 }, { 0x13, 0x01 },
	{ 0x14, 0x01 }, { 0x15, 0x02 }, { 0x22, 0x7c }, { 0x91, 0x00 },
	{ 0x92, 0x00 }, { 0x93, 0x00 }, { 0x94, 0x00 }, { 0xfe, 0x00 },
	{ 0xfc, 0x88 }, { 0xfe, 0x10 }, { 0xfe, 0x00 }, { 0xfc, 0x8e },
	{ 0xfe, 0x00 }, { 0xfe, 0x00 }, { 0xfe, 0x00 }, { 0xfc, 0x88 },
	{ 0xfe, 0x10 }, { 0xfe, 0x00 }, { 0xfc, 0x8e }, { 0xfe, 0x00 },
	{ 0xb0, 0x6e }, { 0xb1, 0x01 }, { 0xb2, 0x00 }, { 0xb3, 0x00 },
	{ 0xb4, 0x00 }, { 0xb6, 0x00 }, { 0xfe, 0x01 }, { 0x53, 0x00 },
	{ 0x89, 0x03 }, { 0x60, 0x40 }, { 0xfe, 0x01 }, { 0x42, 0x21 },
	{ 0x49, 0x03 }, { 0x4a, 0xff }, { 0x4b, 0xc0 }, { 0x55, 0x00 },
	{ 0xfe, 0x01 }, { 0x41, 0x28 }, { 0x4c, 0x00 }, { 0x4d, 0x00 },
	{ 0x4e, 0x3c }, { 0x44, 0x08 }, { 0x48, 0x02 }, { 0xfe, 0x01 },
	{ 0x91, 0x00 }, { 0x92, 0x08 }, { 0x93, 0x00 }, { 0x94, 0x07 },
	{ 0x95, 0x07 }, { 0x96, 0x98 }, { 0x97, 0x0a }, { 0x98, 0x20 },
	{ 0x99, 0x00 }, { 0xfe, 0x03 }, { 0x02, 0x57 }, { 0x03, 0xb7 },
	{ 0x15, 0x14 }, { 0x18, 0x0f }, { 0x21, 0x22 }, { 0x22, 0x07 },
	{ 0x23, 0x48 }, { 0x24, 0x12 }, { 0x25, 0x28 }, { 0x26, 0x09 },
	{ 0x29, 0x06 }, { 0x2a, 0x58 }, { 0x2b, 0x09 }, { 0xfe, 0x01 },
	{ 0x8c, 0x10 }, { 0xfe, 0x00 }, { 0x3e, 0x01 },
};

static const struct reg_sequence gc5035_mode_2592x1944[] = {
	{ 0xfe, 0x00 }, { 0x3e, 0x01 }, { 0xfc, 0x01 }, { 0xf4, 0x40 },
	{ 0xf5, 0xe9 }, { 0xf6, 0x14 }, { 0xf8, 0x45 }, { 0xf9, 0x82 },
	{ 0xfa, 0x00 }, { 0xfc, 0x81 }, { 0xfe, 0x00 }, { 0x36, 0x01 },
	{ 0xd3, 0x87 }, { 0x36, 0x00 }, { 0x33, 0x00 }, { 0xfe, 0x03 },
	{ 0x01, 0xe7 }, { 0xf7, 0x01 }, { 0xfc, 0x8f }, { 0xfc, 0x8f },
	{ 0xfc, 0x8e }, { 0xfe, 0x00 }, { 0xee, 0x30 }, { 0x87, 0x18 },
	{ 0xfe, 0x01 }, { 0x8c, 0x90 }, { 0xfe, 0x00 }, { 0xfe, 0x00 },
	{ 0x05, 0x02 }, { 0x06, 0xde }, { 0x9d, 0x34 }, { 0x09, 0x00 },
	{ 0x0a, 0x04 }, { 0x0b, 0x00 }, { 0x0c, 0x03 }, { 0x0d, 0x07 },
	{ 0x0e, 0xa8 }, { 0x0f, 0x0a }, { 0x10, 0x30 }, { 0x21, 0x48 },
	{ 0x29, 0x58 }, { 0x44, 0x20 }, { 0x4e, 0x1a }, { 0x8c, 0x1a },
	{ 0x91, 0x80 }, { 0x92, 0x28 }, { 0x93, 0x20 }, { 0x95, 0xa0 },
	{ 0x96, 0xe0 }, { 0xd5, 0xfc }, { 0x97, 0x28 }, { 0x1f, 0x11 },
	{ 0xce, 0x18 }, { 0xd0, 0xb2 }, { 0xfe, 0x02 }, { 0x14, 0x01 },
	{ 0x15, 0x02 }, { 0xfe, 0x00 }, { 0xfc, 0x88 }, { 0xfe, 0x10 },
	{ 0xfe, 0x00 }, { 0xfc, 0x8e }, { 0xfe, 0x00 }, { 0xfe, 0x00 },
	{ 0xfe, 0x00 }, { 0xfc, 0x88 }, { 0xfe, 0x10 }, { 0xfe, 0x00 },
	{ 0xfc, 0x8e }, { 0xfe, 0x01 }, { 0x49, 0x03 }, { 0x4a, 0xff },
	{ 0x4b, 0xc0 }, { 0xfe, 0x01 }, { 0x4e, 0x3c }, { 0x44, 0x08 },
	{ 0xfe, 0x01 }, { 0x91, 0x00 }, { 0x92, 0x08 }, { 0x93, 0x00 },
	{ 0x94, 0x07 }, { 0x95, 0x07 }, { 0x96, 0x98 }, { 0x97, 0x0a },
	{ 0x98, 0x20 }, { 0x99, 0x00 }, { 0xfe, 0x03 }, { 0x02, 0x57 },
	{ 0x22, 0x07 }, { 0x26, 0x09 }, { 0x29, 0x06 }, { 0x2b, 0x09 },
	{ 0xfe, 0x01 }, { 0x8c, 0x10 }, { 0xfe, 0x00 },
};

static const struct reg_sequence gc5035_mode_1296x972[] = {
	{ 0xfe, 0x00 }, { 0x3e, 0x01 }, { 0xfc, 0x01 }, { 0xf4, 0x40 },
	{ 0xf5, 0xe4 }, { 0xf6, 0x14 }, { 0xf8, 0x45 }, { 0xf9, 0x12 },
	{ 0xfa, 0x01 }, { 0xfc, 0x81 }, { 0xfe, 0x00 }, { 0x36, 0x01 },
	{ 0xd3, 0x87 }, { 0x36, 0x00 }, { 0x33, 0x20 }, { 0xfe, 0x03 },
	{ 0x01, 0x87 }, { 0xf7, 0x11 }, { 0xfc, 0x8f }, { 0xfc, 0x8f },
	{ 0xfc, 0x8e }, { 0xfe, 0x00 }, { 0xee, 0x30 }, { 0x87, 0x18 },
	{ 0xfe, 0x01 }, { 0x8c, 0x90 }, { 0xfe, 0x00 }, { 0xfe, 0x00 },
	{ 0x05, 0x02 }, { 0x06, 0xde }, { 0x9d, 0x34 }, { 0x09, 0x00 },
	{ 0x0a, 0x04 }, { 0x0b, 0x00 }, { 0x0c, 0x03 }, { 0x0d, 0x07 },
	{ 0x0e, 0xa8 }, { 0x0f, 0x0a }, { 0x10, 0x30 }, { 0x21, 0x60 },
	{ 0x29, 0x30 }, { 0x44, 0x18 }, { 0x4e, 0x20 }, { 0x8c, 0x20 },
	{ 0x91, 0x15 }, { 0x92, 0x3a }, { 0x93, 0x20 }, { 0x95, 0x45 },
	{ 0x96, 0x35 }, { 0xd5, 0xf0 }, { 0x97, 0x20 }, { 0x1f, 0x19 },
	{ 0xce, 0x18 }, { 0xd0, 0xb3 }, { 0xfe, 0x02 }, { 0x14, 0x02 },
	{ 0x15, 0x00 }, { 0xfe, 0x00 }, { 0xfc, 0x88 }, { 0xfe, 0x10 },
	{ 0xfe, 0x00 }, { 0xfc, 0x8e }, { 0xfe, 0x00 }, { 0xfe, 0x00 },
	{ 0xfe, 0x00 }, { 0xfc, 0x88 }, { 0xfe, 0x10 }, { 0xfe, 0x00 },
	{ 0xfc, 0x8e }, { 0xfe, 0x01 }, { 0x49, 0x00 }, { 0x4a, 0x01 },
	{ 0x4b, 0xf8 }, { 0xfe, 0x01 }, { 0x4e, 0x06 }, { 0x44, 0x02 },
	{ 0xfe, 0x01 }, { 0x91, 0x00 }, { 0x92, 0x04 }, { 0x93, 0x00 },
	{ 0x94, 0x03 }, { 0x95, 0x03 }, { 0x96, 0xcc }, { 0x97, 0x05 },
	{ 0x98, 0x10 }, { 0x99, 0x00 }, { 0xfe, 0x03 }, { 0x02, 0x58 },
	{ 0x22, 0x03 }, { 0x26, 0x06 }, { 0x29, 0x03 }, { 0x2b, 0x06 },
	{ 0xfe, 0x01 }, { 0x8c, 0x10 }, { 0xfe, 0x00 },
};

static const s64 gc5035_link_freqs[] = { 448500 * HZ_PER_KHZ, 224250 * HZ_PER_KHZ };

/* The first mode is the default */
static const struct gc5035_mode gc5035_modes[] = {
	{
		.width = 2592,
		.height = 1944,
		.hts = 2936,
		.vts = 2036,
		.pixel_rate = 179400 * HZ_PER_KHZ,
		.link_freq = 0,
		.regs = gc5035_mode_2592x1944,
		.num_regs = ARRAY_SIZE(gc5035_mode_2592x1944),
	}, {
		.width = 1296,
		.height = 972,
		.hts = 1468,
		.vts = 2036,
		.pixel_rate = 89700 * HZ_PER_KHZ,
		.link_freq = 1,
		.regs = gc5035_mode_1296x972,
		.num_regs = ARRAY_SIZE(gc5035_mode_1296x972),
	},
};

static struct gc5035 *to_gc5035(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc5035, sd);
}

/* ---- Registers ---- */

/* Writes a pair of registers of page 0 */
static int gc5035_write_pair(struct gc5035 *sensor, u8 reg, u32 value)
{
	const struct reg_sequence regs[] = {
		{ GC5035_REG_PAGE, 0 },
		{ reg, value >> 8 },
		{ reg + 1, value & 0xff },
	};

	return regmap_multi_reg_write(sensor->regmap, regs, ARRAY_SIZE(regs));
}

static int gc5035_write_mode(struct gc5035 *sensor)
{
	int ret;

	ret = regmap_multi_reg_write(sensor->regmap, gc5035_init, ARRAY_SIZE(gc5035_init));
	if (ret)
		return ret;

	return regmap_multi_reg_write(sensor->regmap, sensor->mode->regs,
				      sensor->mode->num_regs);
}

static int gc5035_write_streaming(struct gc5035 *sensor, bool on)
{
	const struct reg_sequence regs[] = {
		{ GC5035_REG_PAGE, 0 },
		{ GC5035_REG_STREAMING, on ? GC5035_STREAMING_ON : GC5035_STREAMING_OFF },
	};

	return regmap_multi_reg_write(sensor->regmap, regs, ARRAY_SIZE(regs));
}

static int gc5035_write_vts(struct gc5035 *sensor, u32 lines)
{
	return gc5035_write_pair(sensor, GC5035_REG_VTS_H, round_down(lines, 4));
}

static int gc5035_write_exposure(struct gc5035 *sensor, u32 lines)
{
	return gc5035_write_pair(sensor, GC5035_REG_EXPOSURE_H, lines);
}

/* The analogue gain has coarse steps; the fine gain makes up the rest */
static int gc5035_write_gain(struct gc5035 *sensor, u32 code)
{
	unsigned int i = ARRAY_SIZE(gc5035_gains) - 1;
	u32 fine;
	int ret;

	while (i && gc5035_gains[i].gain > code)
		i--;
	fine = code * GC5035_GAIN_UNIT / gc5035_gains[i].gain;

	ret = gc5035_write_pair(sensor, GC5035_REG_FINE_GAIN_H, fine & ~3);
	if (ret)
		return ret;

	return regmap_write(sensor->regmap, GC5035_REG_GAIN, gc5035_gains[i].reg);
}

static int gc5035_identify(struct gc5035 *sensor)
{
	unsigned int high, low;
	int ret;

	ret = regmap_read(sensor->regmap, GC5035_REG_ID_H, &high);
	if (!ret)
		ret = regmap_read(sensor->regmap, GC5035_REG_ID_L, &low);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "does not answer\n");
	if ((high << 8 | low) != GC5035_ID)
		return dev_err_probe(sensor->dev, -ENODEV, "unknown chip 0x%02x%02x\n", high, low);

	return 0;
}

static const struct regmap_config gc5035_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
};

/* ---- Controls ---- */

static int gc5035_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc5035 *sensor = container_of(ctrl->handler, struct gc5035, ctrls);
	int ret;

	/* The longest exposure follows the frame length */
	if (ctrl->id == V4L2_CID_VBLANK) {
		u32 max = sensor->mode->height + ctrl->val - GC5035_EXPOSURE_MARGIN;

		max = round_down(max, GC5035_EXPOSURE_STEP);
		ret = __v4l2_ctrl_modify_range(sensor->exposure, GC5035_EXPOSURE_MIN, max,
					       GC5035_EXPOSURE_STEP, max);
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		ret = gc5035_write_vts(sensor, sensor->mode->height + ctrl->val);
		break;
	case V4L2_CID_EXPOSURE:
		ret = gc5035_write_exposure(sensor, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc5035_write_gain(sensor, ctrl->val);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc5035_ctrl_ops = {
	.s_ctrl = gc5035_set_ctrl,
};

static int gc5035_init_controls(struct gc5035 *sensor)
{
	struct v4l2_ctrl_handler *handler = &sensor->ctrls;
	const struct v4l2_ctrl_ops *ops = &gc5035_ctrl_ops;
	const struct gc5035_mode *mode = sensor->mode;
	u32 vblank = mode->vts - mode->height;
	u32 exposure = round_down(mode->vts - GC5035_EXPOSURE_MARGIN, GC5035_EXPOSURE_STEP);
	struct v4l2_fwnode_device_properties props;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(handler, 8);
	sensor->link_freq = v4l2_ctrl_new_int_menu(handler, NULL, V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(gc5035_link_freqs) - 1,
						   mode->link_freq, gc5035_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->pixel_rate = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_PIXEL_RATE,
					       1, S64_MAX, 1, mode->pixel_rate);
	sensor->hblank = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_HBLANK,
					   mode->hts - mode->width, mode->hts - mode->width, 1,
					   mode->hts - mode->width);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->vblank = v4l2_ctrl_new_std(handler, ops, V4L2_CID_VBLANK, vblank,
					   GC5035_VTS_MAX - mode->height, 1, vblank);
	sensor->exposure = v4l2_ctrl_new_std(handler, ops, V4L2_CID_EXPOSURE,
					     GC5035_EXPOSURE_MIN, exposure,
					     GC5035_EXPOSURE_STEP, exposure);
	v4l2_ctrl_new_std(handler, ops, V4L2_CID_ANALOGUE_GAIN, GC5035_GAIN_MIN,
			  GC5035_GAIN_MAX, 1, GC5035_GAIN_MIN);
	v4l2_ctrl_new_fwnode_properties(handler, ops, &props);
	if (handler->error) {
		ret = handler->error;
		v4l2_ctrl_handler_free(handler);
		return ret;
	}

	sensor->sd.ctrl_handler = handler;

	return 0;
}

/* ---- Subdevice ---- */

static void gc5035_fill_format(const struct gc5035_mode *mode, struct v4l2_mbus_framefmt *format)
{
	format->width = mode->width;
	format->height = mode->height;
	format->code = GC5035_CODE;
	format->field = V4L2_FIELD_NONE;
	format->colorspace = V4L2_COLORSPACE_RAW;
	format->ycbcr_enc = V4L2_YCBCR_ENC_601;
	format->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	format->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc5035_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = GC5035_CODE;

	return 0;
}

static int gc5035_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *size)
{
	if (size->index >= ARRAY_SIZE(gc5035_modes) || size->code != GC5035_CODE)
		return -EINVAL;

	size->min_width = gc5035_modes[size->index].width;
	size->max_width = size->min_width;
	size->min_height = gc5035_modes[size->index].height;
	size->max_height = size->min_height;

	return 0;
}

static int gc5035_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct gc5035 *sensor = to_gc5035(sd);
	const struct gc5035_mode *mode;
	u32 blank;
	int ret;

	mode = v4l2_find_nearest_size(gc5035_modes, ARRAY_SIZE(gc5035_modes), width, height,
				      fmt->format.width, fmt->format.height);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && mode != sensor->mode) {
		if (v4l2_subdev_is_streaming(sd))
			return -EBUSY;

		sensor->mode = mode;
		ret = __v4l2_ctrl_s_ctrl(sensor->link_freq, mode->link_freq);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl_int64(sensor->pixel_rate, mode->pixel_rate);
		if (ret)
			return ret;
		blank = mode->hts - mode->width;
		ret = __v4l2_ctrl_modify_range(sensor->hblank, blank, blank, 1, blank);
		if (ret)
			return ret;
		blank = mode->vts - mode->height;
		ret = __v4l2_ctrl_modify_range(sensor->vblank, blank, GC5035_VTS_MAX - mode->height,
					       1, blank);
		if (ret)
			return ret;
		ret = __v4l2_ctrl_s_ctrl(sensor->vblank, blank);
		if (ret)
			return ret;
	}

	gc5035_fill_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int gc5035_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		/* Every mode shows the whole sensor */
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = GC5035_WIDTH;
		sel->r.height = GC5035_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gc5035_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	gc5035_fill_format(&gc5035_modes[0], v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static int gc5035_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 u32 pad, u64 streams)
{
	struct gc5035 *sensor = to_gc5035(sd);
	int ret;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret)
		return ret;

	ret = gc5035_write_mode(sensor);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (!ret)
		ret = gc5035_write_streaming(sensor, true);
	if (ret) {
		dev_err(sensor->dev, "cannot start: %d\n", ret);
		pm_runtime_put(sensor->dev);
	}

	return ret;
}

static int gc5035_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  u32 pad, u64 streams)
{
	struct gc5035 *sensor = to_gc5035(sd);
	int ret;

	ret = gc5035_write_streaming(sensor, false);
	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_subdev_video_ops gc5035_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops gc5035_pad_ops = {
	.enum_mbus_code = gc5035_enum_mbus_code,
	.enum_frame_size = gc5035_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc5035_set_fmt,
	.get_selection = gc5035_get_selection,
	.enable_streams = gc5035_enable_streams,
	.disable_streams = gc5035_disable_streams,
};

static const struct v4l2_subdev_ops gc5035_subdev_ops = {
	.video = &gc5035_video_ops,
	.pad = &gc5035_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc5035_internal_ops = {
	.init_state = gc5035_init_state,
};

static const struct media_entity_operations gc5035_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* ---- Device ---- */

static int gc5035_power_on(struct device *dev)
{
	struct gc5035 *sensor = to_gc5035(dev_get_drvdata(dev));
	struct regulator *dvdd = sensor->supplies[GC5035_SUPPLY_DVDD].consumer;
	int ret;

	ret = regulator_set_voltage(dvdd, GC5035_DVDD_UV, 1200000);
	if (ret)
		return ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	if (ret)
		goto err_voltage;

	ret = clk_prepare_enable(sensor->clk);
	if (ret)
		goto err_supplies;

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(5000, 6000);

	return 0;

err_supplies:
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
err_voltage:
	regulator_set_voltage(dvdd, 0, INT_MAX);
	return ret;
}

static int gc5035_power_off(struct device *dev)
{
	struct gc5035 *sensor = to_gc5035(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(sensor->reset, 1);
	clk_disable_unprepare(sensor->clk);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	/* Other sensors on the rail may need another voltage */
	regulator_set_voltage(sensor->supplies[GC5035_SUPPLY_DVDD].consumer, 0, INT_MAX);

	return 0;
}

static int gc5035_check_endpoint(struct device *dev)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *endpoint;
	unsigned long freqs;
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0, 0);
	if (!endpoint)
		return dev_err_probe(dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &vep);
	fwnode_handle_put(endpoint);
	if (ret)
		return dev_err_probe(dev, ret, "bad endpoint\n");

	if (vep.bus.mipi_csi2.num_data_lanes != GC5035_LANES)
		ret = dev_err_probe(dev, -EINVAL, "only %u data lanes work\n", GC5035_LANES);
	else
		ret = v4l2_link_freq_to_bitmap(dev, vep.link_frequencies,
					       vep.nr_of_link_frequencies, gc5035_link_freqs,
					       ARRAY_SIZE(gc5035_link_freqs), &freqs);
	if (!ret && freqs != GENMASK(ARRAY_SIZE(gc5035_link_freqs) - 1, 0))
		ret = dev_err_probe(dev, -EINVAL, "link frequencies are missing\n");
	v4l2_fwnode_endpoint_free(&vep);

	return ret;
}

static int gc5035_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc5035 *sensor;
	unsigned long rate;
	int ret;

	ret = gc5035_check_endpoint(dev);
	if (ret)
		return ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;
	sensor->mode = &gc5035_modes[0];

	sensor->regmap = devm_regmap_init_i2c(client, &gc5035_regmap_config);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	sensor->clk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->clk))
		return dev_err_probe(dev, PTR_ERR(sensor->clk), "no clock\n");
	rate = clk_get_rate(sensor->clk);
	if (rate != GC5035_CLOCK_RATE)
		return dev_err_probe(dev, -EINVAL, "clock at %lu Hz, not %lu\n", rate,
				     GC5035_CLOCK_RATE);

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "no reset GPIO\n");

	for (unsigned int i = 0; i < ARRAY_SIZE(sensor->supplies); i++)
		sensor->supplies[i].supply = gc5035_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies), sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "no supplies\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &gc5035_subdev_ops);
	sensor->sd.internal_ops = &gc5035_internal_ops;

	ret = gc5035_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot power on\n");

	ret = gc5035_identify(sensor);
	if (ret)
		goto err_power;

	ret = gc5035_init_controls(sensor);
	if (ret)
		goto err_power;

	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->sd.entity.ops = &gc5035_entity_ops;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_controls;

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret) {
		dev_err_probe(dev, ret, "cannot register\n");
		goto err_pm;
	}

	pm_runtime_idle(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_controls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
err_power:
	gc5035_power_off(dev);
	return ret;
}

static void gc5035_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc5035 *sensor = to_gc5035(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(sensor->dev);
	if (!pm_runtime_status_suspended(sensor->dev))
		gc5035_power_off(sensor->dev);
	pm_runtime_set_suspended(sensor->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(gc5035_pm_ops, gc5035_power_off, gc5035_power_on, NULL);

static const struct of_device_id gc5035_of_match[] = {
	{ .compatible = "galaxycore,gc5035" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc5035_of_match);

static struct i2c_driver gc5035_driver = {
	.driver = {
		.name = "gc5035",
		.of_match_table = gc5035_of_match,
		.pm = pm_ptr(&gc5035_pm_ops),
	},
	.probe = gc5035_probe,
	.remove = gc5035_remove,
};
module_i2c_driver(gc5035_driver);

MODULE_DESCRIPTION("GalaxyCore GC5035 5 MP image sensor driver");
MODULE_LICENSE("GPL");
