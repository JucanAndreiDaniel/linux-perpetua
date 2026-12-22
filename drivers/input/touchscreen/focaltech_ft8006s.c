// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT8006S in-cell touch and display controller, the touch side on SPI
 *
 * The controller has no flash. It loses its firmware whenever the display
 * side is reset, so this driver follows the panel and loads the firmware
 * each time the panel has been prepared. While the panel is blanked but still
 * powered, the firmware waits for a double tap.
 *
 * Copyright (c) 2026 Jucan Andrei Daniel
 */

#include <linux/completion.h>
#include <linux/crc-ccitt.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#include <drm/drm_panel.h>

/* A transfer is a header, three dummy bytes, the data and, on a read, a CRC. */
#define FT8006S_HEADER_LEN		7
#define FT8006S_CRC_LEN			2
#define FT8006S_READ			0xa0
#define FT8006S_STATUS_ERROR		0xa0
#define FT8006S_CS_HIGH_US		150
#define FT8006S_RETRIES			3

/* The boot ROM */
#define FT8006S_ROM_START_APP		0x08
#define FT8006S_ROM_ENTER		0x55
#define FT8006S_ROM_READ_ID		0x90
#define FT8006S_ROM_SET_ADDR		0xad
#define FT8006S_ROM_WRITE		0xae
#define FT8006S_ROM_CHECKSUM		0xcc
#define FT8006S_ROM_CHECKSUM_READ	0xcd
#define FT8006S_ROM_CHECKSUM_STATUS	0xce
#define FT8006S_ROM_CHECKSUM_DONE	0xa5
#define FT8006S_ROM_DELAY_MS		12
#define FT8006S_WRITE_SIZE		(SZ_32K - 16)

/*
 * The firmware file holds two applications. The second one, at 64 KiB, is for
 * factory tests: it reports touches, but no gestures.
 */
#define FT8006S_FW_LEN_OFFSET		0x100

/* The running firmware */
#define FT8006S_REG_REPORT		0x01
#define FT8006S_REG_ID_LOW		0x9f
#define FT8006S_REG_ID_HIGH		0xa3
#define FT8006S_ID			0x8632

#define FT8006S_MAX_TOUCHES		10
#define FT8006S_POINT_LEN		6
#define FT8006S_REPORT_LEN		90
#define FT8006S_REPORT_ID		0x90

/* The gesture part of a report, after the touches */
#define FT8006S_REG_GESTURE		0xd0
#define FT8006S_REPORT_GESTURE_ON	62
#define FT8006S_REPORT_GESTURE_ID	64
#define FT8006S_GESTURE_DOUBLE_TAP	0x24

struct ft8006s {
	struct spi_device *spi;
	struct gpio_desc *reset_gpio;
	struct input_dev *input;
	struct input_dev *gesture_input;
	struct touchscreen_properties prop;
	struct drm_panel_follower follower;
	const char *firmware_name;
	struct completion resumed;
	bool running;
	bool gesture;
	bool irq_wake;
	u8 *tx;
	u8 *rx;
};

static int ft8006s_transfer(struct ft8006s *ts, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = len,
	};
	int ret;

	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	fsleep(FT8006S_CS_HIGH_US);
	if (ret)
		return ret;

	return ts->rx[3] & FT8006S_STATUS_ERROR ? -EIO : 0;
}

static int ft8006s_write(struct ft8006s *ts, u8 cmd, const void *data, size_t len)
{
	int ret, i;

	for (i = 0; i < FT8006S_RETRIES; i++) {
		memset(ts->tx, 0, FT8006S_HEADER_LEN);
		ts->tx[0] = cmd;
		put_unaligned_be16(len, &ts->tx[2]);
		if (len)
			memcpy(&ts->tx[FT8006S_HEADER_LEN], data, len);

		ret = ft8006s_transfer(ts, FT8006S_HEADER_LEN + len);
		if (!ret)
			break;
	}

	return ret;
}

static int ft8006s_read(struct ft8006s *ts, u8 cmd, void *data, size_t len)
{
	const u8 *payload = &ts->rx[FT8006S_HEADER_LEN];
	int ret, i;

	for (i = 0; i < FT8006S_RETRIES; i++) {
		memset(ts->tx, 0, FT8006S_HEADER_LEN + len + FT8006S_CRC_LEN);
		ts->tx[0] = cmd;
		ts->tx[1] = FT8006S_READ;
		put_unaligned_be16(len, &ts->tx[2]);

		ret = ft8006s_transfer(ts, FT8006S_HEADER_LEN + len + FT8006S_CRC_LEN);
		if (!ret && crc_ccitt(0xffff, payload, len) != get_unaligned_le16(&payload[len]))
			ret = -EBADMSG;
		if (!ret) {
			memcpy(data, payload, len);
			break;
		}
	}

	return ret;
}

static int ft8006s_enter_rom(struct ft8006s *ts)
{
	u8 id[2];
	int i;

	for (i = 0; i < 10; i++) {
		gpiod_set_value_cansleep(ts->reset_gpio, 1);
		fsleep(1000);
		gpiod_set_value_cansleep(ts->reset_gpio, 0);
		msleep(FT8006S_ROM_DELAY_MS);

		if (ft8006s_write(ts, FT8006S_ROM_ENTER, NULL, 0))
			continue;
		msleep(FT8006S_ROM_DELAY_MS);

		if (!ft8006s_read(ts, FT8006S_ROM_READ_ID, id, sizeof(id)) &&
		    get_unaligned_be16(id) == FT8006S_ID)
			return 0;
	}

	return -ENODEV;
}

static u16 ft8006s_checksum(const u8 *data, size_t len)
{
	u16 sum = 0;
	size_t i;
	int bit;

	for (i = 0; i + 1 < len; i += 2) {
		sum ^= get_unaligned_be16(&data[i]);
		for (bit = 0; bit < 16; bit++)
			sum = sum & 1 ? (sum >> 1) ^ 0x8408 : sum >> 1;
	}

	return sum;
}

static int ft8006s_verify(struct ft8006s *ts, const u8 *data, size_t len)
{
	u8 args[6] = {}, status, sum[2];
	int ret, i;

	/* Start address and length */
	put_unaligned_be24(len, &args[3]);
	ret = ft8006s_write(ts, FT8006S_ROM_CHECKSUM, args, sizeof(args));
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = ft8006s_read(ts, FT8006S_ROM_CHECKSUM_STATUS, &status, 1);
		if (ret)
			return ret;
		if (status == FT8006S_ROM_CHECKSUM_DONE)
			break;
		fsleep(1000);
	}
	if (status != FT8006S_ROM_CHECKSUM_DONE)
		return -ETIMEDOUT;

	ret = ft8006s_read(ts, FT8006S_ROM_CHECKSUM_READ, sum, sizeof(sum));
	if (ret)
		return ret;

	return get_unaligned_be16(sum) == ft8006s_checksum(data, len) ? 0 : -EBADMSG;
}

static int ft8006s_load(struct ft8006s *ts, const u8 *app, size_t len)
{
	size_t offset, chunk;
	u8 addr[3], id[2];
	int ret, i;

	ret = ft8006s_enter_rom(ts);
	if (ret)
		return ret;

	for (offset = 0; offset < len; offset += chunk) {
		chunk = min_t(size_t, len - offset, FT8006S_WRITE_SIZE);

		put_unaligned_be24(offset, addr);
		ret = ft8006s_write(ts, FT8006S_ROM_SET_ADDR, addr, sizeof(addr));
		if (ret)
			return ret;
		ret = ft8006s_write(ts, FT8006S_ROM_WRITE, app + offset, chunk);
		if (ret)
			return ret;
	}

	ret = ft8006s_verify(ts, app, len);
	if (ret)
		return ret;

	ret = ft8006s_write(ts, FT8006S_ROM_START_APP, NULL, 0);
	if (ret)
		return ret;

	for (i = 0; i < 50; i++) {
		msleep(20);
		if (!ft8006s_read(ts, FT8006S_REG_ID_HIGH, &id[0], 1) &&
		    !ft8006s_read(ts, FT8006S_REG_ID_LOW, &id[1], 1) &&
		    get_unaligned_be16(id) == FT8006S_ID)
			return 0;
	}

	return -ETIMEDOUT;
}

static int ft8006s_start(struct ft8006s *ts)
{
	struct device *dev = &ts->spi->dev;
	const struct firmware *fw;
	u16 len;
	int ret, i;

	ret = request_firmware(&fw, ts->firmware_name, dev);
	if (ret)
		return ret;

	ret = -EINVAL;
	if (fw->size < FT8006S_FW_LEN_OFFSET + 4)
		goto out;

	/* The length of the application, followed by its complement */
	len = get_unaligned_be16(&fw->data[FT8006S_FW_LEN_OFFSET]);
	if ((len ^ get_unaligned_be16(&fw->data[FT8006S_FW_LEN_OFFSET + 2])) != 0xffff ||
	    len > fw->size)
		goto out;

	for (i = 0; i < FT8006S_RETRIES; i++) {
		ret = ft8006s_load(ts, fw->data, len);
		if (!ret)
			break;
	}

out:
	release_firmware(fw);
	if (ret)
		dev_err(dev, "Failed to start %s: %d\n", ts->firmware_name, ret);

	return ret;
}

static int ft8006s_enter_gesture(struct ft8006s *ts)
{
	/* The gestures to detect; the stock driver selects them all */
	static const u8 masks[] = { 0xd1, 0xd2, 0xd5, 0xd6, 0xd7, 0xd8 };
	const u8 all = 0xff, on = 1;
	u8 state;
	int ret, i, j;

	for (i = 0; i < 5; i++) {
		for (j = 0; j < ARRAY_SIZE(masks); j++) {
			ret = ft8006s_write(ts, masks[j], &all, 1);
			if (ret)
				return ret;
		}
		ret = ft8006s_write(ts, FT8006S_REG_GESTURE, &on, 1);
		if (ret)
			return ret;

		fsleep(1000);
		if (!ft8006s_read(ts, FT8006S_REG_GESTURE, &state, 1) && state == on)
			return 0;
	}

	return -ETIMEDOUT;
}

static void ft8006s_report_gesture(struct ft8006s *ts, const u8 *report)
{
	if (report[FT8006S_REPORT_GESTURE_ON] != 1 ||
	    report[FT8006S_REPORT_GESTURE_ID] != FT8006S_GESTURE_DOUBLE_TAP)
		return;

	pm_wakeup_event(&ts->spi->dev, 500);
	input_report_key(ts->gesture_input, KEY_WAKEUP, 1);
	input_sync(ts->gesture_input);
	input_report_key(ts->gesture_input, KEY_WAKEUP, 0);
	input_sync(ts->gesture_input);
}

static irqreturn_t ft8006s_irq(int irq, void *data)
{
	struct ft8006s *ts = data;
	u8 report[FT8006S_REPORT_LEN];
	unsigned int count, i;

	/* A double tap that wakes the system arrives before the SPI bus is back */
	if (!wait_for_completion_timeout(&ts->resumed, msecs_to_jiffies(2000)))
		return IRQ_HANDLED;

	if (ft8006s_read(ts, FT8006S_REG_REPORT, report, sizeof(report)) ||
	    (report[0] & 0xf0) != FT8006S_REPORT_ID)
		return IRQ_HANDLED;

	if (ts->gesture) {
		ft8006s_report_gesture(ts, report);
		return IRQ_HANDLED;
	}

	/* All ones: the firmware has nothing to report */
	count = report[1] & 0x0f;
	if (count > FT8006S_MAX_TOUCHES)
		count = 0;

	for (i = 0; i < count; i++) {
		const u8 *p = &report[2 + i * FT8006S_POINT_LEN];
		unsigned int event = p[0] >> 6, id = p[2] >> 4;

		/* 0 is down, 1 up and 2 contact */
		if (id >= FT8006S_MAX_TOUCHES || event == 1 || event == 3)
			continue;

		input_mt_slot(ts->input, id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop,
				       get_unaligned_be16(&p[0]) & 0xfff,
				       get_unaligned_be16(&p[2]) & 0xfff, true);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static void ft8006s_stop(struct ft8006s *ts)
{
	if (!ts->running)
		return;

	ts->running = false;
	disable_irq(ts->spi->irq);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static int ft8006s_panel_prepared(struct drm_panel_follower *follower)
{
	struct ft8006s *ts = container_of(follower, struct ft8006s, follower);
	int ret;

	ft8006s_stop(ts);
	ts->gesture = false;

	ret = ft8006s_start(ts);
	if (ret)
		return ret;

	ts->running = true;
	enable_irq(ts->spi->irq);

	return 0;
}

/* The stock driver also selects gestures before the display goes to sleep */
static int ft8006s_panel_disabling(struct drm_panel_follower *follower)
{
	struct ft8006s *ts = container_of(follower, struct ft8006s, follower);
	struct device *dev = &ts->spi->dev;
	int ret;

	if (!ts->running)
		return 0;

	ft8006s_stop(ts);
	if (!device_may_wakeup(dev))
		return 0;

	ret = ft8006s_enter_gesture(ts);
	if (ret) {
		dev_warn(dev, "Failed to wait for a double tap: %d\n", ret);
		return 0;
	}

	ts->gesture = true;
	ts->running = true;
	enable_irq(ts->spi->irq);

	return 0;
}

static int ft8006s_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ft8006s *ts = container_of(follower, struct ft8006s, follower);

	/* The panel stays powered for the double tap */
	if (!ts->gesture)
		ft8006s_stop(ts);

	return 0;
}

static const struct drm_panel_follower_funcs ft8006s_follower_funcs = {
	.panel_prepared = ft8006s_panel_prepared,
	.panel_disabling = ft8006s_panel_disabling,
	.panel_unpreparing = ft8006s_panel_unpreparing,
};

static int ft8006s_probe(struct spi_device *spi)
{
	const size_t buf_len = FT8006S_HEADER_LEN + FT8006S_WRITE_SIZE;
	struct device *dev = &spi->dev;
	struct ft8006s *ts;
	int ret;

	if (!drm_is_panel_follower(dev))
		return dev_err_probe(dev, -EINVAL, "No panel to follow\n");

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	init_completion(&ts->resumed);
	complete_all(&ts->resumed);
	spi_set_drvdata(spi, ts);
	ts->tx = devm_kmalloc(dev, buf_len, GFP_KERNEL);
	ts->rx = devm_kmalloc(dev, buf_len, GFP_KERNEL);
	if (!ts->tx || !ts->rx)
		return -ENOMEM;

	ret = device_property_read_string(dev, "firmware-name", &ts->firmware_name);
	if (ret)
		return dev_err_probe(dev, ret, "No firmware-name\n");

	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "Failed to get the reset GPIO\n");

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;

	ts->input->name = "FocalTech FT8006S touchscreen";
	ts->input->id.bustype = BUS_SPI;
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_Y);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	ret = input_mt_init_slots(ts->input, FT8006S_MAX_TOUCHES,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ts->gesture_input = devm_input_allocate_device(dev);
	if (!ts->gesture_input)
		return -ENOMEM;

	ts->gesture_input->name = "FocalTech FT8006S gestures";
	ts->gesture_input->id.bustype = BUS_SPI;
	input_set_capability(ts->gesture_input, EV_KEY, KEY_WAKEUP);

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ft8006s_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request the interrupt\n");

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	ret = input_register_device(ts->gesture_input);
	if (ret)
		return ret;

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return ret;
	}

	ts->follower.funcs = &ft8006s_follower_funcs;
	ret = devm_drm_panel_add_follower(dev, &ts->follower);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to follow the panel\n");

	return 0;
}

static int ft8006s_suspend(struct device *dev)
{
	struct ft8006s *ts = dev_get_drvdata(dev);

	reinit_completion(&ts->resumed);
	ts->irq_wake = ts->gesture && !enable_irq_wake(ts->spi->irq);

	return 0;
}

static int ft8006s_resume(struct device *dev)
{
	struct ft8006s *ts = dev_get_drvdata(dev);

	if (ts->irq_wake)
		disable_irq_wake(ts->spi->irq);
	ts->irq_wake = false;
	complete_all(&ts->resumed);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft8006s_pm_ops, ft8006s_suspend, ft8006s_resume);

static const struct of_device_id ft8006s_of_match[] = {
	{ .compatible = "focaltech,ft8006s" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8006s_of_match);

static const struct spi_device_id ft8006s_id[] = {
	{ "ft8006s" },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft8006s_id);

static struct spi_driver ft8006s_driver = {
	.driver = {
		.name = "focaltech_ft8006s",
		.of_match_table = ft8006s_of_match,
		.pm = pm_sleep_ptr(&ft8006s_pm_ops),
	},
	.probe = ft8006s_probe,
	.id_table = ft8006s_id,
};
module_spi_driver(ft8006s_driver);

MODULE_DESCRIPTION("FocalTech FT8006S touchscreen driver");
MODULE_LICENSE("GPL");
