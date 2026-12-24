// SPDX-License-Identifier: GPL-2.0-only
/*
 * USB charger detection of the MediaTek MT6357 PMIC
 *
 * The PMIC senses VBUS. With its sources, sinks and a comparator on the data
 * lines, the driver finds out how much current the other side allows, as in the
 * USB Battery Charging Specification 1.2. The charger itself is another chip.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-mtk-tphy.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define CHR_TOP_CON0_CHRDET	BIT(4)

/* MT6357_CHR_CON8. The fields with two bits have one for each data line. */
#define BC11_VREF		GENMASK(1, 0)
#define BC11_CMP_EN		GENMASK(3, 2)
#define BC11_IPD_EN		GENMASK(5, 4)
#define BC11_IPU_EN		GENMASK(7, 6)
#define BC11_BIAS_EN		BIT(8)
#define BC11_BB_CTRL		BIT(9)
#define BC11_RST		BIT(10)
#define BC11_VSRC_EN		GENMASK(12, 11)
#define BC11_CMP_OUT		BIT(14)
#define BC11_STEP		(BC11_VREF | BC11_CMP_EN | BC11_IPD_EN | \
				 BC11_IPU_EN | BC11_VSRC_EN)

#define BC11_DM			1
#define BC11_DP			2

#define BC11_VREF_0V325		0
#define BC11_VREF_1V2		1

/* The plug makes contact with VBUS first. */
#define PLUG_MS			200
#define BIAS_MS			50
#define STEP_MS			80
/* Go on without contact of the data lines after 900 ms. */
#define CONTACT_TRIES		11

struct mt6357_charger_type {
	struct device *dev;
	struct regmap *regmap;
	struct phy *phy;
	struct power_supply *psy;
	enum power_supply_usb_type type;
	bool online;
	struct work_struct work;
};

/* What the comparator says about one setting of the data lines, or an error */
static int mt6357_charger_type_step(struct mt6357_charger_type *ct, u32 setting)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(ct->regmap, MT6357_CHR_CON8, BC11_STEP, setting);
	if (ret)
		return ret;

	msleep(STEP_MS);

	ret = regmap_read(ct->regmap, MT6357_CHR_CON8, &val);
	if (ret)
		return ret;

	ret = regmap_clear_bits(ct->regmap, MT6357_CHR_CON8, BC11_STEP);

	return ret ?: !!(val & BC11_CMP_OUT);
}

static int mt6357_charger_type_detect(struct mt6357_charger_type *ct)
{
	int i, ret;

	ret = regmap_update_bits(ct->regmap, MT6357_CHR_CON8,
				 BC11_STEP | BC11_BIAS_EN | BC11_RST | BC11_BB_CTRL,
				 BC11_BIAS_EN | BC11_RST | BC11_BB_CTRL |
				 FIELD_PREP(BC11_IPD_EN, BC11_DM));
	if (ret)
		return ret;
	msleep(BIAS_MS);

	/* Contact: the other side pulls D+ down against our source. */
	for (i = 0; i < CONTACT_TRIES; i++) {
		ret = mt6357_charger_type_step(ct,
					       FIELD_PREP(BC11_IPU_EN, BC11_DP) |
					       FIELD_PREP(BC11_IPD_EN, BC11_DM) |
					       FIELD_PREP(BC11_VREF, BC11_VREF_1V2) |
					       FIELD_PREP(BC11_CMP_EN, BC11_DP));
		if (ret <= 0)
			break;
	}
	if (ret < 0)
		return ret;

	/* A charging port answers a voltage on D+ with one on D-. */
	ret = mt6357_charger_type_step(ct,
				       FIELD_PREP(BC11_VSRC_EN, BC11_DP) |
				       FIELD_PREP(BC11_IPD_EN, BC11_DM) |
				       FIELD_PREP(BC11_VREF, BC11_VREF_0V325) |
				       FIELD_PREP(BC11_CMP_EN, BC11_DM));
	if (ret <= 0)
		return ret ?: POWER_SUPPLY_USB_TYPE_SDP;

	/* One without data has the lines shorted: it also works backwards. */
	ret = mt6357_charger_type_step(ct,
				       FIELD_PREP(BC11_VSRC_EN, BC11_DM) |
				       FIELD_PREP(BC11_IPD_EN, BC11_DP) |
				       FIELD_PREP(BC11_VREF, BC11_VREF_0V325) |
				       FIELD_PREP(BC11_CMP_EN, BC11_DP));
	if (ret < 0)
		return ret;

	return ret ? POWER_SUPPLY_USB_TYPE_DCP : POWER_SUPPLY_USB_TYPE_CDP;
}

static int mt6357_charger_type_get(struct mt6357_charger_type *ct)
{
	int ret, type;

	ret = phy_set_mode_ext(ct->phy, PHY_MODE_USB_DEVICE, PHY_MTK_BC11_ON);
	if (ret)
		return ret;

	type = mt6357_charger_type_detect(ct);

	ret = regmap_clear_bits(ct->regmap, MT6357_CHR_CON8,
				BC11_STEP | BC11_BIAS_EN);
	if (ret)
		dev_err(ct->dev, "failed to release the data lines: %d\n", ret);

	phy_set_mode_ext(ct->phy, PHY_MODE_USB_DEVICE, PHY_MTK_BC11_OFF);

	return type;
}

static void mt6357_charger_type_work(struct work_struct *work)
{
	struct mt6357_charger_type *ct = container_of(work, struct mt6357_charger_type,
						      work);
	enum power_supply_usb_type type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	unsigned int val;
	bool online;
	int ret;

	ret = regmap_read(ct->regmap, MT6357_CHR_TOP_CON0, &val);
	if (ret) {
		dev_err(ct->dev, "failed to read VBUS: %d\n", ret);
		return;
	}

	/* A host senses the VBUS it makes itself. */
	online = (val & CHR_TOP_CON0_CHRDET) &&
		 phy_get_mode(ct->phy) != PHY_MODE_USB_HOST;
	if (online == ct->online)
		return;

	if (online) {
		msleep(PLUG_MS);
		ret = mt6357_charger_type_get(ct);
		if (ret < 0)
			dev_err(ct->dev, "failed to find the type: %d\n", ret);
		else
			type = ret;

		/* Pulled out meanwhile? Its interrupt comes again. */
		ret = regmap_read(ct->regmap, MT6357_CHR_TOP_CON0, &val);
		if (!ret && !(val & CHR_TOP_CON0_CHRDET))
			return;
	}

	WRITE_ONCE(ct->type, type);
	WRITE_ONCE(ct->online, online);
	power_supply_changed(ct->psy);
}

/* The detection takes long, and the thread is that of all PMIC interrupts. */
static irqreturn_t mt6357_charger_type_irq(int irq, void *data)
{
	struct mt6357_charger_type *ct = data;

	queue_work(system_freezable_wq, &ct->work);

	return IRQ_HANDLED;
}

static const enum power_supply_property mt6357_charger_type_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int mt6357_charger_type_get_property(struct power_supply *psy,
					    enum power_supply_property psp,
					    union power_supply_propval *val)
{
	struct mt6357_charger_type *ct = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = READ_ONCE(ct->online);
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = READ_ONCE(ct->type);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		switch (READ_ONCE(ct->type)) {
		case POWER_SUPPLY_USB_TYPE_DCP:
			/* More than it has makes the voltage drop; the charger
			 * then takes less.
			 */
			val->intval = 2100000;
			break;
		case POWER_SUPPLY_USB_TYPE_CDP:
			val->intval = 1500000;
			break;
		default:
			val->intval = 500000;
			break;
		}
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc mt6357_charger_type_desc = {
	.name = "mt6357-charger-type",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
		     BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP),
	.properties = mt6357_charger_type_properties,
	.num_properties = ARRAY_SIZE(mt6357_charger_type_properties),
	.get_property = mt6357_charger_type_get_property,
};

static void mt6357_charger_type_phy_exit(void *phy)
{
	phy_exit(phy);
}

static int mt6357_charger_type_probe(struct platform_device *pdev)
{
	struct mt6397_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct power_supply_config psy_cfg = {};
	struct device *dev = &pdev->dev;
	struct mt6357_charger_type *ct;
	int irq, ret;

	ct = devm_kzalloc(dev, sizeof(*ct), GFP_KERNEL);
	if (!ct)
		return -ENOMEM;

	ct->dev = dev;
	ct->regmap = chip->regmap;
	ct->type = POWER_SUPPLY_USB_TYPE_UNKNOWN;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ct->phy = devm_phy_get(dev, NULL);
	if (IS_ERR(ct->phy))
		return dev_err_probe(dev, PTR_ERR(ct->phy), "no USB PHY\n");

	/* Its registers need the clock. */
	ret = phy_init(ct->phy);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start the USB PHY\n");
	ret = devm_add_action_or_reset(dev, mt6357_charger_type_phy_exit, ct->phy);
	if (ret)
		return ret;

	psy_cfg.drv_data = ct;
	psy_cfg.fwnode = dev_fwnode(dev);
	ct->psy = devm_power_supply_register(dev, &mt6357_charger_type_desc, &psy_cfg);
	if (IS_ERR(ct->psy))
		return dev_err_probe(dev, PTR_ERR(ct->psy),
				     "failed to register the power supply\n");

	ret = devm_work_autocancel(dev, &ct->work, mt6357_charger_type_work);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, mt6357_charger_type_irq,
					IRQF_ONESHOT, "charger-type", ct);
	if (ret)
		return ret;

	/* It may be there already. */
	queue_work(system_freezable_wq, &ct->work);

	return 0;
}

static const struct of_device_id mt6357_charger_type_of_match[] = {
	{ .compatible = "mediatek,mt6357-charger-type" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_charger_type_of_match);

static struct platform_driver mt6357_charger_type_driver = {
	.driver = {
		.name = "mt6357-charger-type",
		.of_match_table = mt6357_charger_type_of_match,
	},
	.probe = mt6357_charger_type_probe,
};
module_platform_driver(mt6357_charger_type_driver);

MODULE_DESCRIPTION("MediaTek MT6357 USB charger detection");
MODULE_LICENSE("GPL");
