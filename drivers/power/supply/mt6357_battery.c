// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery monitor of the MediaTek MT6357 PMIC
 *
 * The FGADC measures the current through a sense resistor, the AUXADC the
 * voltage. The capacity comes from both, through the ADC battery helper.
 */

#include <linux/cleanup.h>
#include <linux/iio/consumer.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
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

struct mt6357_battery {
	/* Must be the first member, see the ADC battery helper */
	struct adc_battery_helper helper;
	struct regmap *regmap;
	struct iio_channel *voltage;
	u32 sense_uohm;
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

static const struct power_supply_desc mt6357_battery_desc = {
	.name = "mt6357-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = adc_battery_helper_properties,
	.num_properties = ADC_HELPER_NUM_PROPERTIES,
	.get_property = adc_battery_helper_get_property,
	.external_power_changed = adc_battery_helper_external_power_changed,
};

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

	bat->regmap = chip->regmap;
	bat->voltage = devm_iio_channel_get(dev, "voltage");
	if (IS_ERR(bat->voltage))
		return dev_err_probe(dev, PTR_ERR(bat->voltage),
				     "failed to get the voltage channel\n");

	ret = device_property_read_u32(dev, "shunt-resistor-micro-ohms",
				       &bat->sense_uohm);
	if (ret || !bat->sense_uohm)
		return dev_err_probe(dev, ret ?: -EINVAL,
				     "invalid shunt-resistor-micro-ohms\n");

	platform_set_drvdata(pdev, bat);

	psy_cfg.drv_data = bat;
	psy_cfg.fwnode = dev_fwnode(dev);
	psy = devm_power_supply_register(dev, &mt6357_battery_desc, &psy_cfg);
	if (IS_ERR(psy))
		return dev_err_probe(dev, PTR_ERR(psy),
				     "failed to register the power supply\n");

	return adc_battery_helper_init(&bat->helper, psy, mt6357_battery_read, NULL);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6357_battery_pm_ops, adc_battery_helper_suspend,
				adc_battery_helper_resume);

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
