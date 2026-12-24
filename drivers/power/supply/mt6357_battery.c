// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery monitor of the MediaTek MT6357 PMIC
 *
 * The FGADC measures the current through a sense resistor, the AUXADC the
 * voltage. The capacity comes from both, through the ADC battery helper.
 *
 * With a thermistor and a table of limits, the driver also keeps the charger
 * within what the battery takes at its temperature.
 */

#include <linux/alarmtimer.h>
#include <linux/cleanup.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>

#include "adc-battery-helper.h"

#define FGADC_CMD_MASK		GENMASK(3, 0)
#define FGADC_CMD_IDLE		0
#define FGADC_CMD_LATCH		BIT(0)
#define FGADC_CMD_CLEAR		BIT(3)
#define FGADC_LATCHED		BIT(15)

#define FGADC_POLL_US		10
#define FGADC_TIMEOUT_US	10000

/* The voltage over the sense resistor, for one step of the FGADC */
#define FGADC_NV_PER_STEP	3143

#define CHARGE_POLL_TIME	(10 * HZ)
/* The temperature changes slowly while the rest of the device sleeps. */
#define CHARGE_SLEEP_MS		(2 * 60 * 1000)
#define CHARGE_WAKE_MS		3000
#define CHARGE_HYSTERESIS_MC	1000
#define CHARGE_NORMAL_MC	25000
#define CHARGE_READ_TRIES	3
/* The table has one row more, without current, on both sides. */
#define CHARGE_LEVEL_UNSET	-1

struct mt6357_battery_limits {
	s32 from;	/* degrees Celsius */
	s32 to;
	u32 ua;
	u32 uv;
};

struct mt6357_battery {
	/* Must be the first member, see the ADC battery helper */
	struct adc_battery_helper helper;
	struct regmap *regmap;
	struct iio_channel *voltage;
	u32 sense_uohm;

	struct device *dev;
	struct iio_channel *temperature;
	struct power_supply *charger;
	struct mt6357_battery_limits *limits;
	int num_limits;
	bool ready;
	struct delayed_work charge_work;
	struct alarm alarm;
	int level;
	int read_errors;
};

static int mt6357_battery_read_current(struct mt6357_battery *bat, int *ua)
{
	struct regmap *regmap = bat->regmap;
	unsigned int val, raw;
	int ret, err;

	ret = regmap_update_bits(regmap, MT6357_FGADC_CON1, FGADC_CMD_MASK,
				 FGADC_CMD_LATCH);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(regmap, MT6357_FGADC_CON1, val,
				       val & FGADC_LATCHED, FGADC_POLL_US,
				       FGADC_TIMEOUT_US);
	if (!ret)
		ret = regmap_read(regmap, MT6357_FGADC_CUR_CON0, &raw);

	/* Release the latch even after an error, or the next read fails too. */
	err = regmap_update_bits(regmap, MT6357_FGADC_CON1, FGADC_CMD_MASK,
				 FGADC_CMD_CLEAR);
	if (!err)
		err = regmap_read_poll_timeout(regmap, MT6357_FGADC_CON1, val,
					       !(val & FGADC_LATCHED),
					       FGADC_POLL_US, FGADC_TIMEOUT_US);
	if (!err)
		err = regmap_update_bits(regmap, MT6357_FGADC_CON1,
					 FGADC_CMD_MASK, FGADC_CMD_IDLE);
	if (ret || err)
		return ret ?: err;

	*ua = div_s64((s64)(s16)raw * FGADC_NV_PER_STEP * 1000, bat->sense_uohm);
	return 0;
}

static int mt6357_battery_read(struct power_supply *psy, int *volt, int *curr)
{
	struct mt6357_battery *bat = power_supply_get_drvdata(psy);
	int ret;

	ret = iio_read_channel_processed_scale(bat->voltage, volt, 1000);
	if (ret < 0)
		return ret;

	return mt6357_battery_read_current(bat, curr);
}

static int mt6357_battery_read_temp(struct mt6357_battery *bat, int *mc)
{
	int ret = iio_read_channel_processed(bat->temperature, mc);

	return ret < 0 ? ret : 0;
}

/* 0: too cold to charge, num_limits + 1: too hot */
static int mt6357_battery_find_level(struct mt6357_battery *bat, int mc)
{
	int i;

	for (i = 0; i < bat->num_limits; i++)
		if (mc < bat->limits[i].from * 1000)
			return i;

	return mc < bat->limits[i - 1].to * 1000 ? i : i + 1;
}

static int mt6357_battery_get_level(struct mt6357_battery *bat, int mc)
{
	int level = mt6357_battery_find_level(bat, mc);

	if (bat->level == CHARGE_LEVEL_UNSET)
		return level;

	/* Tighten the limits at once, but relax them a bit later. */
	if (mc < CHARGE_NORMAL_MC && level > bat->level)
		return max(bat->level,
			   mt6357_battery_find_level(bat, mc - CHARGE_HYSTERESIS_MC));
	if (mc >= CHARGE_NORMAL_MC && level < bat->level)
		return min(bat->level,
			   mt6357_battery_find_level(bat, mc + CHARGE_HYSTERESIS_MC));

	return level;
}

static int mt6357_battery_set_charger(struct mt6357_battery *bat,
				      enum power_supply_property psp, int val)
{
	union power_supply_propval propval = { .intval = val };

	return power_supply_set_property(bat->charger, psp, &propval);
}

static int mt6357_battery_apply_level(struct mt6357_battery *bat, int level)
{
	const struct mt6357_battery_limits *limits;
	int ret;

	if (!level || level > bat->num_limits)
		return mt6357_battery_set_charger(bat, POWER_SUPPLY_PROP_CHARGE_TYPE,
						  POWER_SUPPLY_CHARGE_TYPE_NONE);

	limits = &bat->limits[level - 1];
	ret = mt6357_battery_set_charger(bat, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
					 limits->ua);
	if (!ret)
		ret = mt6357_battery_set_charger(bat, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
						 limits->uv);
	if (!ret)
		ret = mt6357_battery_set_charger(bat, POWER_SUPPLY_PROP_CHARGE_TYPE,
						 POWER_SUPPLY_CHARGE_TYPE_FAST);

	return ret;
}

static void mt6357_battery_charge_work(struct work_struct *work)
{
	struct mt6357_battery *bat = container_of(to_delayed_work(work),
						  struct mt6357_battery,
						  charge_work);
	int level, ret, mc;

	if (power_supply_am_i_supplied(bat->helper.psy) <= 0) {
		bat->level = CHARGE_LEVEL_UNSET;
		return;
	}

	ret = mt6357_battery_read_temp(bat, &mc);
	if (!ret) {
		bat->read_errors = 0;
		level = mt6357_battery_get_level(bat, mc);
	} else if (++bat->read_errors < CHARGE_READ_TRIES) {
		goto out;
	} else {
		/* Do not charge blindly. */
		level = 0;
	}

	if (level == bat->level)
		goto out;

	if (ret)
		dev_err(bat->dev, "no temperature (%d), charging stopped\n", ret);
	else if (!level || level > bat->num_limits)
		dev_warn(bat->dev, "charging stopped at %d degrees\n", mc / 1000);

	ret = mt6357_battery_apply_level(bat, level);
	if (ret)
		dev_err(bat->dev, "failed to limit the charger: %d\n", ret);
	else
		bat->level = level;

	power_supply_changed(bat->helper.psy);
out:
	queue_delayed_work(system_power_efficient_wq, &bat->charge_work,
			   CHARGE_POLL_TIME);
}

/* The charger goes on while the system sleeps: look at it from time to time. */
static void mt6357_battery_alarm(struct alarm *alarm, ktime_t now)
{
	struct mt6357_battery *bat = container_of(alarm, struct mt6357_battery,
						  alarm);

	pm_wakeup_event(bat->dev, CHARGE_WAKE_MS);
}

static void mt6357_battery_cancel_alarm(void *data)
{
	alarm_cancel(data);
}

static const enum power_supply_property mt6357_battery_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_HEALTH,
};

static int mt6357_battery_get_health(struct mt6357_battery *bat, int mc)
{
	int level;

	if (!bat->num_limits)
		return POWER_SUPPLY_HEALTH_UNKNOWN;

	level = mt6357_battery_find_level(bat, mc);
	if (!level)
		return POWER_SUPPLY_HEALTH_COLD;
	if (level > bat->num_limits)
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	if (level == mt6357_battery_find_level(bat, CHARGE_NORMAL_MC))
		return POWER_SUPPLY_HEALTH_GOOD;

	return mc < CHARGE_NORMAL_MC ? POWER_SUPPLY_HEALTH_COOL :
				       POWER_SUPPLY_HEALTH_WARM;
}

static int mt6357_battery_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct mt6357_battery *bat = power_supply_get_drvdata(psy);
	int ret, mc;

	if (psp != POWER_SUPPLY_PROP_TEMP && psp != POWER_SUPPLY_PROP_HEALTH)
		return adc_battery_helper_get_property(psy, psp, val);

	if (!bat->temperature)
		return -ENODATA;

	ret = mt6357_battery_read_temp(bat, &mc);
	if (ret)
		return ret;

	if (psp == POWER_SUPPLY_PROP_TEMP)
		val->intval = mc / 100;
	else
		val->intval = mt6357_battery_get_health(bat, mc);

	return 0;
}

static void mt6357_battery_external_power_changed(struct power_supply *psy)
{
	struct mt6357_battery *bat = power_supply_get_drvdata(psy);

	adc_battery_helper_external_power_changed(psy);
	if (bat->ready)
		mod_delayed_work(system_power_efficient_wq, &bat->charge_work, 0);
}

static const struct power_supply_desc mt6357_battery_desc = {
	.name = "mt6357-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6357_battery_properties,
	.num_properties = ARRAY_SIZE(mt6357_battery_properties),
	.get_property = mt6357_battery_get_property,
	.external_power_changed = mt6357_battery_external_power_changed,
};

static int mt6357_battery_parse_limits(struct mt6357_battery *bat)
{
	const char *prop = "mediatek,charge-limits";
	struct device *dev = bat->dev;
	int i, ret, num;

	num = device_property_count_u32(dev, prop);
	if (num == -EINVAL)
		return 0;
	if (num <= 0 || num % 4)
		return dev_err_probe(dev, -EINVAL, "invalid %s\n", prop);
	if (!bat->temperature)
		return dev_err_probe(dev, -EINVAL, "%s without temperature\n", prop);

	bat->limits = devm_kcalloc(dev, num / 4, sizeof(*bat->limits), GFP_KERNEL);
	if (!bat->limits)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, prop, (u32 *)bat->limits, num);
	if (ret)
		return ret;

	num /= 4;
	for (i = 0; i < num; i++)
		if (bat->limits[i].from >= bat->limits[i].to ||
		    (i && bat->limits[i].from != bat->limits[i - 1].to))
			return dev_err_probe(dev, -EINVAL, "gaps in %s\n", prop);

	bat->charger = devm_power_supply_get_by_reference(dev, "power-supplies");
	if (IS_ERR(bat->charger))
		return dev_err_probe(dev, PTR_ERR(bat->charger),
				     "failed to get the charger\n");
	if (!bat->charger)
		return dev_err_probe(dev, -EPROBE_DEFER, "no charger yet\n");

	bat->num_limits = num;

	return 0;
}

static int mt6357_battery_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config psy_cfg = {};
	struct device *dev = &pdev->dev;
	struct mt6357_battery *bat;
	struct power_supply *psy;
	int ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->dev = dev;
	bat->level = CHARGE_LEVEL_UNSET;
	bat->regmap = chip->regmap;
	bat->voltage = devm_iio_channel_get(dev, "voltage");
	if (IS_ERR(bat->voltage))
		return dev_err_probe(dev, PTR_ERR(bat->voltage),
				     "failed to get the voltage channel\n");

	bat->temperature = devm_iio_channel_get(dev, "temperature");
	if (PTR_ERR(bat->temperature) == -ENODEV)
		bat->temperature = NULL;
	if (IS_ERR(bat->temperature))
		return dev_err_probe(dev, PTR_ERR(bat->temperature),
				     "failed to get the temperature channel\n");

	ret = device_property_read_u32(dev, "shunt-resistor-micro-ohms",
				       &bat->sense_uohm);
	if (ret || !bat->sense_uohm)
		return dev_err_probe(dev, ret ?: -EINVAL,
				     "invalid shunt-resistor-micro-ohms\n");

	ret = mt6357_battery_parse_limits(bat);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, bat);

	alarm_init(&bat->alarm, ALARM_BOOTTIME, mt6357_battery_alarm);
	ret = devm_add_action_or_reset(dev, mt6357_battery_cancel_alarm,
				       &bat->alarm);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	psy_cfg.drv_data = bat;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy = devm_power_supply_register(dev, &mt6357_battery_desc, &psy_cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "failed to register the power supply\n");

	ret = adc_battery_helper_init(&bat->helper, psy, mt6357_battery_read, NULL);
	if (ret)
		return ret;

	if (!bat->num_limits)
		return 0;

	ret = devm_delayed_work_autocancel(dev, &bat->charge_work,
					   mt6357_battery_charge_work);
	if (ret)
		return ret;

	bat->ready = true;
	mod_delayed_work(system_power_efficient_wq, &bat->charge_work, 0);

	return 0;
}

/* Before the alarm timers set the clock that wakes the system */
static int mt6357_battery_prepare(struct device *dev)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);

	if (!bat->ready)
		return 0;

	cancel_delayed_work_sync(&bat->charge_work);
	if (bat->level != CHARGE_LEVEL_UNSET)
		alarm_start_timer(&bat->alarm, ms_to_ktime(CHARGE_SLEEP_MS), true);

	return 0;
}

static void mt6357_battery_complete(struct device *dev)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);

	if (!bat->ready)
		return;

	alarm_cancel(&bat->alarm);
	mod_delayed_work(system_power_efficient_wq, &bat->charge_work, 0);
}

static const struct dev_pm_ops mt6357_battery_pm_ops = {
	.prepare = pm_sleep_ptr(mt6357_battery_prepare),
	.complete = pm_sleep_ptr(mt6357_battery_complete),
	SYSTEM_SLEEP_PM_OPS(adc_battery_helper_suspend, adc_battery_helper_resume)
};

static const struct of_device_id mt6357_battery_of_match[] = {
	{ .compatible = "mediatek,mt6357-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_battery_of_match);

static struct platform_driver mt6357_battery_driver = {
	.driver = {
		.name = "mt6357-battery",
		.of_match_table = mt6357_battery_of_match,
		.pm = pm_sleep_ptr(&mt6357_battery_pm_ops),
	},
	.probe = mt6357_battery_probe,
};
module_platform_driver(mt6357_battery_driver);

MODULE_DESCRIPTION("MediaTek MT6357 battery monitor");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
