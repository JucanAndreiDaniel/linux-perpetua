// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery monitor of the MediaTek MT6357 PMIC
 *
 * The FGADC measures the current through a sense resistor, the AUXADC the
 * voltage. The ADC battery helper gets a capacity from both, which wanders with
 * the load. The FGADC also counts the charge that flows, which is exact but says
 * nothing about the start, and errors add up. So follow the counter, and let the
 * other capacity correct it slowly.
 *
 * With a thermistor and a table of limits, the driver also keeps the charger
 * within what the battery takes at its temperature.
 *
 * The voltage of a cold, old or nearly empty battery drops under load, down to
 * where the PMIC turns the system off. The AUXADC watches for that by itself:
 * slow the CPUs down until the battery has recovered.
 */

#include <linux/alarmtimer.h>
#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/cpufreq.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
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

/* The counter adds the steps of the current up, so many times a second. */
#define FGADC_COUNT_HZ		16

/* How long the capacity from the voltage takes to correct the counted one */
#define GAUGE_PERIOD_S		10
#define GAUGE_SETTLED_POLLS	8
#define GAUGE_REST_UA		50000
#define GAUGE_REST_S		(20 * 60)
#define GAUGE_LOAD_S		(4 * 3600)
#define GAUGE_EMPTY_S		(3 * 60)
#define GAUGE_EMPTY_PERCENT	5

#define CHARGE_POLL_TIME	(10 * HZ)
/* The temperature changes slowly while the rest of the device sleeps. */
#define CHARGE_SLEEP_MS		(2 * 60 * 1000)
#define CHARGE_WAKE_MS		3000
#define CHARGE_HYSTERESIS_MC	1000
#define CHARGE_NORMAL_MC	25000
#define CHARGE_READ_TRIES	3
/* The table has one row more, without current, on both sides. */
#define CHARGE_LEVEL_UNSET	-1

#define LBAT_DEBOUNCE_MAX	GENMASK(7, 0)
#define LBAT_DEBOUNCE_MIN	GENMASK(15, 8)
#define LBAT_PERIOD_HIGH	GENMASK(3, 0)
#define LBAT_VOLT		GENMASK(11, 0)
#define LBAT_ENABLE		(BIT(13) | BIT(12))	/* and its interrupt */

#define LBAT_PERIOD_MS		15
#define LBAT_RECOVERED_MS	150
#define LBAT_LOW_MV		3250
#define LBAT_RECOVERED_MV	3400
#define LBAT_FULL_SCALE_MV	5400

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

	/* The lock of the helper protects the gauge and the latch of the FGADC. */
	bool settled;
	u32 counter;
	u32 correct_counter;
	time64_t correct_time;
	s64 full;		/* in steps of the counter, as the charge */
	s64 charge;
	int percent;

	/* Protects the state of the voltage monitor */
	struct mutex lbat_lock;
	struct notifier_block cpufreq_nb;
	struct freq_qos_request *cpu_max;	/* one for each policy */
	u32 cpu_khz;
	bool volt_low;
};

static int mt6357_battery_steps_to_ua(struct mt6357_battery *bat, s64 steps)
{
	return div_s64(steps * FGADC_NV_PER_STEP * 1000, bat->sense_uohm);
}

static int mt6357_battery_read_fgadc(struct mt6357_battery *bat, int *ua,
				     u32 *counter)
{
	struct regmap *regmap = bat->regmap;
	unsigned int val, raw, low, high;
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
	if (!ret)
		ret = regmap_read(regmap, MT6357_FGADC_CAR_CON0, &low);
	if (!ret)
		ret = regmap_read(regmap, MT6357_FGADC_CAR_CON1, &high);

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

	*ua = mt6357_battery_steps_to_ua(bat, (s16)raw);
	*counter = high << 16 | low;
	return 0;
}

/* Pull the counted charge towards the one from the voltage */
static void mt6357_battery_correct_charge(struct mt6357_battery *bat, u32 counter)
{
	struct adc_battery_helper *help = &bat->helper;
	time64_t now = ktime_get_boottime_seconds();
	s64 target = div_s64(bat->full * help->capacity, 100);
	int elapsed, ua, seconds;

	/* It takes a few measurements after a start or a resume. */
	if (help->poll_count < GAUGE_SETTLED_POLLS) {
		if (!bat->settled)
			bat->charge = target;
		return;
	}

	elapsed = min_t(time64_t, now - bat->correct_time, INT_MAX);
	if (bat->settled && elapsed < GAUGE_PERIOD_S)
		return;

	ua = mt6357_battery_steps_to_ua(bat, (s32)(counter - bat->correct_counter)) /
	     FGADC_COUNT_HZ / max(elapsed, 1);
	if (!bat->settled || help->status == POWER_SUPPLY_STATUS_FULL)
		seconds = 0;
	else if (help->capacity <= GAUGE_EMPTY_PERCENT)
		/* The system must be off before the voltage is too low. */
		seconds = GAUGE_EMPTY_S;
	else if (abs(ua) < GAUGE_REST_UA)
		seconds = GAUGE_REST_S;
	else
		seconds = GAUGE_LOAD_S;

	if (elapsed >= seconds)
		bat->charge = target;
	else
		bat->charge += div_s64((target - bat->charge) * elapsed, seconds);

	bat->settled = true;
	bat->correct_time = now;
	bat->correct_counter = counter;
}

static void mt6357_battery_update_gauge(struct mt6357_battery *bat, u32 counter)
{
	s32 steps = counter - bat->counter;
	bool settled = bat->settled;
	int percent;

	bat->counter = counter;
	bat->charge += steps;
	mt6357_battery_correct_charge(bat, counter);
	bat->charge = clamp(bat->charge, 0, bat->full);

	percent = div64_s64(bat->charge * 100 + bat->full / 2, bat->full);
	/* A correction should not look like charging while there is none. */
	if (settled && bat->helper.status != POWER_SUPPLY_STATUS_FULL)
		percent = steps < 0 ? min(percent, bat->percent) :
				      max(percent, bat->percent);
	if (percent == bat->percent)
		return;

	bat->percent = percent;
	power_supply_changed(bat->helper.psy);
}

static int mt6357_battery_read(struct power_supply *psy, int *volt, int *curr)
{
	struct mt6357_battery *bat = power_supply_get_drvdata(psy);
	u32 counter;
	int ret;

	ret = iio_read_channel_processed_scale(bat->voltage, volt, 1000);
	if (ret < 0)
		return ret;

	ret = mt6357_battery_read_fgadc(bat, curr, &counter);
	if (ret)
		return ret;

	if (bat->full)
		mt6357_battery_update_gauge(bat, counter);

	return 0;
}

static int mt6357_battery_get_charge(struct mt6357_battery *bat,
				     enum power_supply_property psp, int *val)
{
	int full_uah = bat->helper.psy->battery_info->charge_full_design_uah;

	if (!bat->full)
		return -ENODATA;

	guard(mutex)(&bat->helper.lock);

	if (psp == POWER_SUPPLY_PROP_CHARGE_NOW)
		*val = div64_s64(bat->charge * full_uah, bat->full);
	else
		*val = full_uah;

	return 0;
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

static s32 mt6357_battery_cpu_max(struct mt6357_battery *bat)
{
	return bat->volt_low ? bat->cpu_khz : FREQ_QOS_MAX_DEFAULT_VALUE;
}

/* Watch for the one voltage that changes something */
static int mt6357_battery_watch_volt(struct mt6357_battery *bat, bool on)
{
	unsigned int reg = bat->volt_low ? MT6357_AUXADC_LBAT3 : MT6357_AUXADC_LBAT4;
	unsigned int mv = bat->volt_low ? LBAT_RECOVERED_MV : LBAT_LOW_MV;
	int ret;

	ret = regmap_clear_bits(bat->regmap, MT6357_AUXADC_LBAT3, LBAT_ENABLE);
	if (!ret)
		ret = regmap_clear_bits(bat->regmap, MT6357_AUXADC_LBAT4, LBAT_ENABLE);
	if (ret || !on)
		return ret;

	return regmap_update_bits(bat->regmap, reg, LBAT_ENABLE | LBAT_VOLT,
				  LBAT_ENABLE | (mv << 12) / LBAT_FULL_SCALE_MV);
}

static irqreturn_t mt6357_battery_volt_irq(struct mt6357_battery *bat, bool low)
{
	int cpu;

	guard(mutex)(&bat->lbat_lock);

	if (bat->volt_low == low)
		return IRQ_HANDLED;

	bat->volt_low = low;
	for_each_possible_cpu(cpu)
		if (freq_qos_request_active(&bat->cpu_max[cpu]))
			freq_qos_update_request(&bat->cpu_max[cpu],
						mt6357_battery_cpu_max(bat));

	dev_info_ratelimited(bat->dev, "battery voltage %s\n",
			     low ? "low, slowing down" : "recovered");
	mt6357_battery_watch_volt(bat, true);

	return IRQ_HANDLED;
}

static irqreturn_t mt6357_battery_low_irq(int irq, void *data)
{
	return mt6357_battery_volt_irq(data, true);
}

static irqreturn_t mt6357_battery_high_irq(int irq, void *data)
{
	return mt6357_battery_volt_irq(data, false);
}

static int mt6357_battery_add_policy(struct mt6357_battery *bat,
				     struct cpufreq_policy *policy)
{
	struct freq_qos_request *req = &bat->cpu_max[policy->cpu];
	int ret;

	guard(mutex)(&bat->lbat_lock);

	if (freq_qos_request_active(req))
		return 0;

	ret = freq_qos_add_request(&policy->constraints, req, FREQ_QOS_MAX,
				   mt6357_battery_cpu_max(bat));

	return min(ret, 0);
}

static int mt6357_battery_cpufreq_notify(struct notifier_block *nb,
					 unsigned long event, void *data)
{
	struct mt6357_battery *bat = container_of(nb, struct mt6357_battery,
						  cpufreq_nb);
	struct cpufreq_policy *policy = data;
	int cpu;

	if (event == CPUFREQ_CREATE_POLICY) {
		if (mt6357_battery_add_policy(bat, policy))
			dev_warn(bat->dev, "no limit for CPU %u\n", policy->cpu);
	} else if (event == CPUFREQ_REMOVE_POLICY) {
		guard(mutex)(&bat->lbat_lock);
		for_each_cpu(cpu, policy->related_cpus)
			if (freq_qos_request_active(&bat->cpu_max[cpu]))
				freq_qos_remove_request(&bat->cpu_max[cpu]);
	}

	return NOTIFY_OK;
}

static void mt6357_battery_stop_volt(void *data)
{
	struct mt6357_battery *bat = data;
	int cpu;

	cpufreq_unregister_notifier(&bat->cpufreq_nb, CPUFREQ_POLICY_NOTIFIER);

	guard(mutex)(&bat->lbat_lock);
	mt6357_battery_watch_volt(bat, false);
	for_each_possible_cpu(cpu)
		if (freq_qos_request_active(&bat->cpu_max[cpu]))
			freq_qos_remove_request(&bat->cpu_max[cpu]);
}

static int mt6357_battery_init_volt(struct platform_device *pdev,
				    struct mt6357_battery *bat)
{
	struct device *dev = &pdev->dev;
	int cpu, low, high, ret;

	if (device_property_read_u32(dev, "mediatek,low-voltage-cpu-khz",
				     &bat->cpu_khz))
		return 0;

	low = platform_get_irq_byname(pdev, "low");
	if (low < 0)
		return low;
	high = platform_get_irq_byname(pdev, "high");
	if (high < 0)
		return high;

	bat->cpu_max = devm_kcalloc(dev, nr_cpu_ids, sizeof(*bat->cpu_max),
				    GFP_KERNEL);
	if (!bat->cpu_max)
		return -ENOMEM;

	ret = mt6357_battery_watch_volt(bat, false);
	if (!ret)
		ret = regmap_write(bat->regmap, MT6357_AUXADC_LBAT0,
				   FIELD_PREP(LBAT_DEBOUNCE_MAX,
					      LBAT_RECOVERED_MS / LBAT_PERIOD_MS) |
				   FIELD_PREP(LBAT_DEBOUNCE_MIN, 0));
	if (!ret)
		ret = regmap_write(bat->regmap, MT6357_AUXADC_LBAT1, LBAT_PERIOD_MS);
	if (!ret)
		ret = regmap_clear_bits(bat->regmap, MT6357_AUXADC_LBAT2,
					LBAT_PERIOD_HIGH);
	if (ret)
		return ret;

	bat->cpufreq_nb.notifier_call = mt6357_battery_cpufreq_notify;
	ret = cpufreq_register_notifier(&bat->cpufreq_nb, CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, mt6357_battery_stop_volt, bat);
	if (ret)
		return ret;

	/* The notifier tells only about new ones. */
	for_each_online_cpu(cpu) {
		struct cpufreq_policy *policy __free(put_cpufreq_policy) =
			cpufreq_cpu_get(cpu);

		if (!policy)
			continue;
		ret = mt6357_battery_add_policy(bat, policy);
		if (ret)
			return ret;
	}

	ret = devm_request_threaded_irq(dev, low, NULL, mt6357_battery_low_irq,
					IRQF_ONESHOT, "battery-low", bat);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, high, NULL, mt6357_battery_high_irq,
					IRQF_ONESHOT, "battery-recovered", bat);
	if (ret)
		return ret;

	guard(mutex)(&bat->lbat_lock);
	return mt6357_battery_watch_volt(bat, true);
}

static const enum power_supply_property mt6357_battery_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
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

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_NOW:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		return mt6357_battery_get_charge(bat, psp, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		if (!bat->full)
			return adc_battery_helper_get_property(psy, psp, val);
		scoped_guard(mutex, &bat->helper.lock)
			val->intval = bat->percent;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
	case POWER_SUPPLY_PROP_HEALTH:
		break;
	default:
		return adc_battery_helper_get_property(psy, psp, val);
	}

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

	ret = devm_mutex_init(dev, &bat->lbat_lock);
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

	/* Without the size of the battery there is only the voltage to go by. */
	if (psy->battery_info->charge_full_design_uah > 0) {
		scoped_guard(mutex, &bat->helper.lock) {
			bat->percent = bat->helper.capacity;
			bat->full = div_s64((s64)psy->battery_info->charge_full_design_uah *
					    bat->sense_uohm * 3600 * FGADC_COUNT_HZ,
					    FGADC_NV_PER_STEP * 1000);
			bat->charge = div_s64(bat->full * bat->percent, 100);
		}
	}

	ret = mt6357_battery_init_volt(pdev, bat);
	if (ret)
		return dev_err_probe(dev, ret, "failed to watch the voltage\n");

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

/* A sleeping system takes little, and measuring takes some of it. */
static int mt6357_battery_suspend(struct device *dev)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	int ret;

	if (bat->cpu_khz) {
		guard(mutex)(&bat->lbat_lock);
		ret = mt6357_battery_watch_volt(bat, false);
		if (ret)
			return ret;
	}

	return adc_battery_helper_suspend(dev);
}

static int mt6357_battery_resume(struct device *dev)
{
	struct mt6357_battery *bat = dev_get_drvdata(dev);
	int ret;

	if (bat->cpu_khz) {
		guard(mutex)(&bat->lbat_lock);
		ret = mt6357_battery_watch_volt(bat, true);
		if (ret)
			dev_err(dev, "failed to watch the voltage: %d\n", ret);
	}

	return adc_battery_helper_resume(dev);
}

static const struct dev_pm_ops mt6357_battery_pm_ops = {
	.prepare = pm_sleep_ptr(mt6357_battery_prepare),
	.complete = pm_sleep_ptr(mt6357_battery_complete),
	SYSTEM_SLEEP_PM_OPS(mt6357_battery_suspend, mt6357_battery_resume)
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
