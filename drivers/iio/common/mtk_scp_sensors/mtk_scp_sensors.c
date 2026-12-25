// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sensors behind the SCP of the MediaTek MT6765
 *
 * The sensors sit on a bus of the SCP, whose stock firmware drives them. It
 * takes commands in frames of its hub and writes samples to a ring in memory.
 *
 * Copyright (c) 2026 Jucan Andrei Daniel
 */

#include <linux/bitfield.h>
#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/mtk_scp.h>
#include <linux/unaligned.h>
#include <linux/units.h>
#include <linux/workqueue.h>

/* Numbers of the messages in this firmware, others than in enum scp_ipi_id */
#define SENSOR_IPI			8
#define SENSOR_IPI_HUB			24
#define SENSOR_IPI_HUB_DONE		25

#define SENSOR_SET_CONFIG		4
#define SENSOR_EVENT			6
#define SENSOR_EVENT_STARTED		0
#define SENSOR_TIMEOUT			msecs_to_jiffies(500)

/* The firmware finds its sensors first, which takes 1.5 s. */
#define SENSOR_START			msecs_to_jiffies(5000)

#define HUB_SYNC			0x31
#define HUB_WRITE			0x1091
#define HUB_HEADER			10
#define HUB_CRC				4
#define HUB_ACCEPTED			1
#define HUB_CONFIG_EVENT		0x300
#define HUB_RATE			(50 << 10)
#define HUB_DISABLE			0
#define HUB_ENABLE			1
#define HUB_CONFIGURE			3
#define HUB_MAX_DATA			8

/* The ring: a header, then records */
#define RING_HEADER			16
#define RING_RECORD			44
#define RING_VALUE			12
#define RING_ACTION			GENMASK(15, 8)

/* Switch a sensor off when nobody has read it for this long */
#define SENSOR_IDLE			msecs_to_jiffies(3000)
#define SENSOR_FIRST_SAMPLE_MS		1000

/* lux = raw * this / 1000, among others */
#define LIGHT_CALI_DEFAULT		500
#define LIGHT_CALI_MAX_SCALE		100

enum { SENSOR_ACCEL, SENSOR_LIGHT, SENSOR_PROX, SENSOR_COUNT };

/* Commands count from one, records from zero */
static const u8 sensor_types[SENSOR_COUNT] = { 1, 5, 8 };

struct mtk_scp_sensors {
	struct device *dev;
	struct mtk_scp *scp;
	struct rproc *rproc;
	void __iomem *ring;
	phys_addr_t ring_phys;
	u32 ring_size;
	struct mutex lock;	/* the hub, the ring and the state below */
	struct delayed_work idle;
	struct completion ready;
	struct completion reply;
	bool started;	/* and knows neither the ring nor what is on */
	u32 seq;
	u32 reply_len;
	bool accepted;
	bool on[SENSOR_COUNT];
	bool valid[SENSOR_COUNT];
	unsigned long used[SENSOR_COUNT];
	s32 value[SENSOR_COUNT][3];
	__le32 levels[2];	/* of proximity: near above the first, far below the second */
	__le32 light_cali;	/* 0: the firmware's own */
	struct iio_mount_matrix orientation;
};

struct sensor_set_config {
	u8 type;
	u8 action;
	__le16 reserved;
	__le32 base;
	__le32 size;
	__le64 ap_time;
	__le64 arch_counter;
};

struct hub_config {
	__le32 event;
	__le64 latency;
	__le32 rate;
	u8 type;
	u8 command;
	__le16 flags;
} __packed;

/* CRC-32 over little-endian words, the highest bit of each first */
static u32 hub_crc(const u8 *buf, size_t len)
{
	u32 crc = ~0;
	size_t i;

	for (i = 0; i < len; i += 4) {
		u8 word[4] = {};

		memcpy(word, buf + i, min_t(size_t, 4, len - i));
		swap(word[0], word[3]);
		swap(word[1], word[2]);
		crc = crc32_be(crc, word, sizeof(word));
	}

	return crc;
}

static void hub_reply(void *data, unsigned int len, void *priv)
{
	struct mtk_scp_sensors *st = priv;
	const u8 *frame = data;
	unsigned int size;

	if (len < HUB_HEADER + 1 + HUB_CRC || get_unaligned_le32(&frame[1]) != st->seq)
		return;

	size = HUB_HEADER + frame[9];
	if (size + HUB_CRC > len || get_unaligned_le32(&frame[size]) != hub_crc(frame, size))
		return;

	st->accepted = frame[HUB_HEADER] == HUB_ACCEPTED;
	st->reply_len = len;
	complete(&st->reply);
}

/* Of its other messages, samples are in the ring already. */
static void sensor_notify(void *data, unsigned int len, void *priv)
{
	struct mtk_scp_sensors *st = priv;
	const u8 *msg = data;

	if (len < 3)
		return;

	if (msg[1] == SENSOR_EVENT && msg[2] == SENSOR_EVENT_STARTED) {
		WRITE_ONCE(st->started, true);
		complete(&st->ready);
	} else if (msg[1] == SENSOR_SET_CONFIG) {
		complete(&st->reply);
	}
}

static int hub_command(struct mtk_scp_sensors *st, int sensor, u8 command,
		       const void *data, size_t len)
{
	u8 frame[HUB_HEADER + sizeof(struct hub_config) + HUB_MAX_DATA + HUB_CRC];
	struct hub_config config = {
		.event = cpu_to_le32(HUB_CONFIG_EVENT),
		.type = sensor_types[sensor],
		.command = command,
	};
	size_t size = HUB_HEADER + sizeof(config) + len;
	int ret;

	if (command == HUB_ENABLE)
		config.rate = cpu_to_le32(HUB_RATE);

	frame[0] = HUB_SYNC;
	put_unaligned_le32(++st->seq, &frame[1]);
	put_unaligned_le32(HUB_WRITE, &frame[5]);
	frame[9] = sizeof(config) + len;
	memcpy(&frame[HUB_HEADER], &config, sizeof(config));
	memcpy(&frame[HUB_HEADER + sizeof(config)], data, len);
	put_unaligned_le32(hub_crc(frame, size), &frame[size]);

	reinit_completion(&st->reply);
	ret = scp_ipi_send(st->scp, SENSOR_IPI_HUB, frame, size + HUB_CRC, 0);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&st->reply, SENSOR_TIMEOUT))
		return -ETIMEDOUT;

	/* The hub keeps its reply until told how much of it was read. */
	ret = scp_ipi_send(st->scp, SENSOR_IPI_HUB_DONE, &st->reply_len,
			   sizeof(st->reply_len), 0);
	if (ret)
		return ret;

	return st->accepted ? 0 : -EIO;
}

static int sensor_enable(struct mtk_scp_sensors *st, int sensor, bool enable)
{
	int ret;

	ret = hub_command(st, sensor, enable ? HUB_ENABLE : HUB_DISABLE, NULL, 0);
	if (!ret && enable && sensor == SENSOR_PROX && st->levels[0] && st->levels[1])
		ret = hub_command(st, sensor, HUB_CONFIGURE, st->levels,
				  sizeof(st->levels));
	if (!ret && enable && sensor == SENSOR_LIGHT && st->light_cali)
		ret = hub_command(st, sensor, HUB_CONFIGURE, &st->light_cali,
				  sizeof(st->light_cali));
	if (ret)
		return ret;

	st->on[sensor] = enable;
	st->valid[sensor] = false;
	memset(st->value[sensor], 0, sizeof(st->value[sensor]));

	return 0;
}

static int sensor_setup_ring(struct mtk_scp_sensors *st)
{
	struct sensor_set_config config = {
		.action = SENSOR_SET_CONFIG,
		.base = cpu_to_le32(st->ring_phys),
	};
	int ret;

	WRITE_ONCE(st->started, false);
	memset(st->on, 0, sizeof(st->on));

	writel(0, st->ring);
	writel(0, st->ring + 4);
	writel(st->ring_size, st->ring + 8);

	reinit_completion(&st->reply);
	ret = scp_ipi_send(st->scp, SENSOR_IPI, &config, sizeof(config), 0);
	if (ret)
		return ret;

	return wait_for_completion_timeout(&st->reply, SENSOR_TIMEOUT) ? 0 : -ETIMEDOUT;
}

static void sensor_drain(struct mtk_scp_sensors *st)
{
	u32 read = readl(st->ring), write = readl(st->ring + 4);
	int sensor;

	/* A crash of the firmware can leave anything here. */
	if (read >= st->ring_size || write >= st->ring_size ||
	    read % RING_RECORD || write % RING_RECORD)
		return;

	for (; read != write; read = (read + RING_RECORD) % st->ring_size) {
		u32 record[RING_RECORD / 4];

		memcpy_fromio(record, st->ring + RING_HEADER + read, sizeof(record));
		/* Zero is a sample; the others are a flush and calibrations. */
		if (FIELD_GET(RING_ACTION, record[0]))
			continue;
		for (sensor = 0; sensor < SENSOR_COUNT; sensor++) {
			if ((record[0] & 0xff) != sensor_types[sensor] - 1)
				continue;
			memcpy(st->value[sensor], &record[RING_VALUE / 4],
			       sizeof(st->value[sensor]));
			st->valid[sensor] = true;
		}
	}
	writel(write, st->ring);
}

static int sensor_read(struct mtk_scp_sensors *st, int sensor, int axis, int *val)
{
	int ret, wait;

	guard(mutex)(&st->lock);

	/* The firmware starts again after a crash. */
	if (READ_ONCE(st->started)) {
		ret = sensor_setup_ring(st);
		if (ret)
			return ret;
	}

	if (!st->on[sensor]) {
		ret = sensor_enable(st, sensor, true);
		if (ret)
			return ret;
	}
	st->used[sensor] = jiffies;
	mod_delayed_work(system_dfl_wq, &st->idle, SENSOR_IDLE);

	for (wait = 0; ; wait += 10) {
		sensor_drain(st);
		if (st->valid[sensor])
			break;
		if (wait >= SENSOR_FIRST_SAMPLE_MS) {
			/* The light sensor reports changes only, from dark. */
			if (sensor != SENSOR_LIGHT)
				return -ETIMEDOUT;
			st->valid[sensor] = true;
			break;
		}
		fsleep(10000);
	}
	*val = st->value[sensor][axis];

	return 0;
}

static void sensor_idle(struct work_struct *work)
{
	struct mtk_scp_sensors *st = container_of(to_delayed_work(work),
						  struct mtk_scp_sensors, idle);
	bool on = false;
	int i;

	guard(mutex)(&st->lock);

	for (i = 0; i < SENSOR_COUNT; i++) {
		if (st->on[i] && time_after_eq(jiffies, st->used[i] + SENSOR_IDLE) &&
		    sensor_enable(st, i, false))
			dev_warn(st->dev, "sensor %d does not switch off\n", i);
		on |= st->on[i];
	}
	if (on)
		mod_delayed_work(system_dfl_wq, &st->idle, SENSOR_IDLE);
}

static int mtk_scp_sensors_read_raw(struct iio_dev *indio_dev,
				    struct iio_chan_spec const *chan,
				    int *val, int *val2, long mask)
{
	struct mtk_scp_sensors *st = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
		ret = sensor_read(st, chan->address, chan->scan_index, val);
		if (ret)
			return ret;
		/* Second value: 1 is far. More is nearer here. */
		if (chan->type == IIO_PROXIMITY)
			*val = !*val;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* mm/s^2 */
		*val = 0;
		*val2 = 1000;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_CALIBSCALE:
		scoped_guard(mutex, &st->lock)
			*val = le32_to_cpu(st->light_cali) ?: LIGHT_CALI_DEFAULT;
		*val2 = LIGHT_CALI_DEFAULT;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

/* The factory measures how much light reaches the sensor of each phone. */
static int mtk_scp_sensors_write_raw(struct iio_dev *indio_dev,
				     struct iio_chan_spec const *chan,
				     int val, int val2, long mask)
{
	struct mtk_scp_sensors *st = iio_priv(indio_dev);
	u32 cali;

	if (mask != IIO_CHAN_INFO_CALIBSCALE)
		return -EINVAL;

	if (val < 0 || val2 < 0 || val >= LIGHT_CALI_MAX_SCALE)
		return -EINVAL;
	cali = val * LIGHT_CALI_DEFAULT +
	       DIV_ROUND_CLOSEST(val2, MICRO / LIGHT_CALI_DEFAULT);
	if (!cali)
		return -EINVAL;

	guard(mutex)(&st->lock);
	st->light_cali = cpu_to_le32(cali);

	/* The next read switches it on with the new value. */
	return st->on[SENSOR_LIGHT] ? sensor_enable(st, SENSOR_LIGHT, false) : 0;
}

static int mtk_scp_sensors_read_event(struct iio_dev *indio_dev,
				      const struct iio_chan_spec *chan,
				      enum iio_event_type type,
				      enum iio_event_direction dir,
				      enum iio_event_info info, int *val, int *val2)
{
	struct mtk_scp_sensors *st = iio_priv(indio_dev);

	guard(mutex)(&st->lock);
	*val = le32_to_cpu(st->levels[dir != IIO_EV_DIR_RISING]);

	return IIO_VAL_INT;
}

/*
 * The levels differ from phone to phone: the factory stores them. The sensor
 * reports far until it has them, and ignores them unless the first is higher.
 */
static int mtk_scp_sensors_write_event(struct iio_dev *indio_dev,
				       const struct iio_chan_spec *chan,
				       enum iio_event_type type,
				       enum iio_event_direction dir,
				       enum iio_event_info info, int val, int val2)
{
	struct mtk_scp_sensors *st = iio_priv(indio_dev);

	if (val <= 0)
		return -EINVAL;

	guard(mutex)(&st->lock);
	st->levels[dir != IIO_EV_DIR_RISING] = cpu_to_le32(val);

	/* The next read switches it on with the new levels. */
	return st->on[SENSOR_PROX] ? sensor_enable(st, SENSOR_PROX, false) : 0;
}

static const struct iio_info mtk_scp_sensors_info = {
	.read_raw = mtk_scp_sensors_read_raw,
	.write_raw = mtk_scp_sensors_write_raw,
	.read_event_value = mtk_scp_sensors_read_event,
	.write_event_value = mtk_scp_sensors_write_event,
};

static const struct iio_event_spec mtk_scp_sensors_levels[] = {
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_RISING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	}, {
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_FALLING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	},
};

static ssize_t near_level_show(struct iio_dev *indio_dev, uintptr_t priv,
			       const struct iio_chan_spec *chan, char *buf)
{
	return sysfs_emit(buf, "1\n");
}

static const struct iio_chan_spec_ext_info mtk_scp_sensors_prox_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = near_level_show,
	},
	{ }
};

static const struct iio_mount_matrix *
mtk_scp_sensors_orientation(const struct iio_dev *indio_dev, const struct iio_chan_spec *chan)
{
	struct mtk_scp_sensors *st = iio_priv(indio_dev);

	return &st->orientation;
}

static const struct iio_chan_spec_ext_info mtk_scp_sensors_ext_info[] = {
	IIO_MOUNT_MATRIX(IIO_SHARED_BY_TYPE, mtk_scp_sensors_orientation),
	{ }
};

#define ACCEL_CHANNEL(_axis, _index) {					\
	.type = IIO_ACCEL,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.address = SENSOR_ACCEL,					\
	.scan_index = _index,						\
	.ext_info = mtk_scp_sensors_ext_info,				\
}

static const struct iio_chan_spec mtk_scp_sensors_channels[] = {
	ACCEL_CHANNEL(X, 0),
	ACCEL_CHANNEL(Y, 1),
	ACCEL_CHANNEL(Z, 2),
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED) |
				      BIT(IIO_CHAN_INFO_CALIBSCALE),
		.address = SENSOR_LIGHT,
	}, {
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.address = SENSOR_PROX,
		.scan_index = 1,
		.event_spec = mtk_scp_sensors_levels,
		.num_event_specs = ARRAY_SIZE(mtk_scp_sensors_levels),
		.ext_info = mtk_scp_sensors_prox_info,
	},
};

static void mtk_scp_sensors_stop(void *data)
{
	struct mtk_scp_sensors *st = data;
	int i;

	cancel_delayed_work_sync(&st->idle);
	for (i = 0; i < SENSOR_COUNT; i++)
		if (st->on[i])
			sensor_enable(st, i, false);
	scp_ipi_unregister(st->scp, SENSOR_IPI);
	scp_ipi_unregister(st->scp, SENSOR_IPI_HUB);
	rproc_shutdown(st->rproc);
}

static void mtk_scp_sensors_put(void *data)
{
	scp_put(data);
}

static int mtk_scp_sensors_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_scp_sensors *st;
	struct iio_dev *indio_dev;
	struct resource res;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	st->dev = dev;
	platform_set_drvdata(pdev, indio_dev);
	init_completion(&st->ready);
	init_completion(&st->reply);
	INIT_DELAYED_WORK(&st->idle, sensor_idle);
	ret = devm_mutex_init(dev, &st->lock);
	if (ret)
		return ret;

	ret = iio_read_mount_matrix(dev, &st->orientation);
	if (ret)
		return ret;

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret, "no memory for the samples\n");

	st->ring_phys = res.start;
	st->ring_size = rounddown(resource_size(&res) - RING_HEADER, RING_RECORD);
	st->ring = devm_ioremap_wc(dev, res.start, resource_size(&res));
	if (!st->ring)
		return -ENOMEM;

	st->scp = scp_get(pdev);
	if (!st->scp)
		return dev_err_probe(dev, -EPROBE_DEFER, "the SCP is not there yet\n");
	ret = devm_add_action_or_reset(dev, mtk_scp_sensors_put, st->scp);
	if (ret)
		return ret;

	st->rproc = scp_get_rproc(st->scp);
	ret = scp_ipi_register(st->scp, SENSOR_IPI, sensor_notify, st);
	if (ret)
		return ret;
	ret = scp_ipi_register(st->scp, SENSOR_IPI_HUB, hub_reply, st);
	if (ret)
		goto err_ipi;

	ret = rproc_boot(st->rproc);
	if (ret) {
		dev_err_probe(dev, ret, "the SCP does not start\n");
		goto err_hub;
	}
	ret = devm_add_action_or_reset(dev, mtk_scp_sensors_stop, st);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&st->ready, SENSOR_START))
		return dev_err_probe(dev, -ETIMEDOUT, "the firmware reports no sensors\n");

	ret = sensor_setup_ring(st);
	if (ret)
		return dev_err_probe(dev, ret, "the SCP does not take the sample buffer\n");

	indio_dev->name = "mtk-scp-sensors";
	indio_dev->info = &mtk_scp_sensors_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = mtk_scp_sensors_channels;
	indio_dev->num_channels = ARRAY_SIZE(mtk_scp_sensors_channels);

	return devm_iio_device_register(dev, indio_dev);

err_hub:
	scp_ipi_unregister(st->scp, SENSOR_IPI_HUB);
err_ipi:
	scp_ipi_unregister(st->scp, SENSOR_IPI);
	return ret;
}

/* The next read switches them on again. */
static int mtk_scp_sensors_suspend(struct device *dev)
{
	struct mtk_scp_sensors *st = iio_priv(dev_get_drvdata(dev));
	int i;

	cancel_delayed_work_sync(&st->idle);

	guard(mutex)(&st->lock);

	for (i = 0; i < SENSOR_COUNT; i++)
		if (st->on[i] && sensor_enable(st, i, false))
			dev_warn(dev, "sensor %d does not switch off\n", i);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_scp_sensors_pm_ops, mtk_scp_sensors_suspend, NULL);

static const struct of_device_id mtk_scp_sensors_of_match[] = {
	{ .compatible = "mediatek,mt6765-scp-sensors" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_scp_sensors_of_match);

static struct platform_driver mtk_scp_sensors_driver = {
	.driver = {
		.name = "mtk-scp-sensors",
		.of_match_table = mtk_scp_sensors_of_match,
		.pm = pm_sleep_ptr(&mtk_scp_sensors_pm_ops),
	},
	.probe = mtk_scp_sensors_probe,
};
module_platform_driver(mtk_scp_sensors_driver);

MODULE_DESCRIPTION("Sensors behind the MediaTek SCP");
MODULE_LICENSE("GPL");
