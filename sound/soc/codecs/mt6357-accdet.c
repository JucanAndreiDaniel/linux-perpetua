// SPDX-License-Identifier: GPL-2.0-only
/*
 * Headset jack detection of the MediaTek MT6357 PMIC
 *
 * A switch in the jack drives EINT0. While something is plugged in, the
 * detection unit pulses the microphone bias and compares the microphone pin
 * with two thresholds, which gives two bits: 0 for a short to ground, 1 for a
 * microphone and 3 for an open pin. Headphones without a microphone short the
 * pin, and so does a pressed headset button, through a resistor that tells the
 * buttons apart.
 *
 * Copyright (c) 2026 Jucan Andrei Daniel
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include <sound/jack.h>
#include <sound/soc.h>

/* MT6357_AUD_TOP_RST_CON0 */
#define ACCDET_RST			BIT(1)

/* MT6357_AUDENC_ANA_CON6: the fast discharge of the microphone pin */
#define ACCDET_FAST_DISCHARGE_ANA	(BIT(7) | BIT(5))

/* MT6357_AUDENC_ANA_CON10: an AC coupled microphone */
#define ACCDET_MODE_ACC			0x0807

/* MT6357_ACCDET_CON1 */
#define ACCDET_EN			BIT(0)
#define ACCDET_SEQ_INIT			BIT(1)
#define ACCDET_EINT0_EN			BIT(2)

/* MT6357_ACCDET_CON2: the comparator, threshold and bias pulses */
#define ACCDET_PWM_EN			GENMASK(2, 0)
#define ACCDET_EINT0_PWM_EN		BIT(3)
#define ACCDET_PWM_IDLE			GENMASK(10, 8)
#define ACCDET_EINT0_PWM_IDLE		BIT(11)

/* MT6357_ACCDET_CON3 to 5, in periods of the 32 kHz clock */
#define ACCDET_PWM_WIDTH		0x500
#define ACCDET_PWM_THRESH		0x500
#define ACCDET_PWM_DELAY		(BIT(15) | 0x1f0)

/* MT6357_ACCDET_CON6 to 10: how long a state must last, same unit */
#define ACCDET_DEB_SHORT		0x800
#define ACCDET_DEB_BUTTON		0x400
#define ACCDET_DEB_MIC			0x800
#define ACCDET_DEB_OPEN			0x20
#define ACCDET_DEB_OPEN_HEADSET		(30 * ACCDET_DEB_OPEN)
#define ACCDET_DEB_AUXADC		0x44

/* MT6357_ACCDET_CON12 */
#define ACCDET_IRQ			BIT(0)
#define ACCDET_EINT0_IRQ		BIT(2)
#define ACCDET_IRQ_CLR			BIT(8)
#define ACCDET_EINT0_IRQ_CLR		BIT(10)
#define ACCDET_EINT0_RISING		BIT(14)

/* MT6357_ACCDET_CON14 */
#define ACCDET_STATE			GENMASK(7, 6)
#define ACCDET_STATE_SHORT		0
#define ACCDET_STATE_MIC		1

/* MT6357_ACCDET_CON15 */
#define ACCDET_EINT0_DEB		GENMASK(6, 3)
#define ACCDET_EINT0_DEB_120US		1
#define ACCDET_EINT0_DEB_256MS		14
#define ACCDET_EINT0_PWM_THRESH		GENMASK(10, 8)
#define ACCDET_EINT0_PWM_WIDTH		GENMASK(13, 12)

/* MT6357_ACCDET_CON24 */
#define ACCDET_HW_MODE			BIT(2)
#define ACCDET_FAST_DISCHARGE		BIT(4)

/* Headphones need no bias; a slow insertion may still turn into a headset */
#define ACCDET_SETTLE_MS		6000

#define ACCDET_BUTTONS			(SND_JACK_BTN_0 | SND_JACK_BTN_1 | SND_JACK_BTN_2)

struct mt6357_accdet {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *adc;
	struct snd_soc_jack *jack;
	struct delayed_work settled;
	struct mutex lock;	/* the state below and the unit */
	bool plugged;
	int type;
	int button;
};

static void mt6357_accdet_report(struct mt6357_accdet *priv)
{
	if (priv->jack)
		snd_soc_jack_report(priv->jack, priv->type | priv->button,
				    SND_JACK_HEADSET | ACCDET_BUTTONS);
}

/* The unit raises its interrupts until told to clear them, and then some */
static void mt6357_accdet_clear(struct mt6357_accdet *priv, u32 irq, u32 clear)
{
	u32 val;

	regmap_set_bits(priv->regmap, MT6357_ACCDET_CON12, clear);
	if (regmap_read_poll_timeout(priv->regmap, MT6357_ACCDET_CON12, val,
				     !(val & irq), 100, 10000))
		dev_warn(priv->dev, "interrupt %#x does not clear\n", irq);
	regmap_clear_bits(priv->regmap, MT6357_ACCDET_CON12, clear);
}

static void mt6357_accdet_start(struct mt6357_accdet *priv)
{
	struct regmap *map = priv->regmap;

	regmap_set_bits(map, MT6357_ACCDET_CON1, ACCDET_SEQ_INIT);
	usleep_range(2000, 2500);
	regmap_clear_bits(map, MT6357_ACCDET_CON1, ACCDET_SEQ_INIT);
	usleep_range(1000, 1500);

	regmap_write(map, MT6357_ACCDET_CON6, ACCDET_DEB_SHORT);
	regmap_write(map, MT6357_ACCDET_CON7, ACCDET_DEB_MIC);
	regmap_write(map, MT6357_ACCDET_CON9, ACCDET_DEB_OPEN);
	regmap_write(map, MT6357_ACCDET_CON10, ACCDET_DEB_AUXADC);

	regmap_set_bits(map, MT6357_ACCDET_CON2, ACCDET_PWM_IDLE | ACCDET_PWM_EN);
	regmap_set_bits(map, MT6357_ACCDET_CON1, ACCDET_EN);
}

static void mt6357_accdet_stop(struct mt6357_accdet *priv)
{
	regmap_clear_bits(priv->regmap, MT6357_ACCDET_CON2, ACCDET_PWM_IDLE);
	mt6357_accdet_clear(priv, ACCDET_IRQ, ACCDET_IRQ_CLR);
	regmap_clear_bits(priv->regmap, MT6357_ACCDET_CON1, ACCDET_EN);
	regmap_clear_bits(priv->regmap, MT6357_ACCDET_CON2, ACCDET_PWM_EN);
}

static void mt6357_accdet_settled(struct work_struct *work)
{
	struct mt6357_accdet *priv = container_of(to_delayed_work(work),
						  struct mt6357_accdet, settled);

	guard(mutex)(&priv->lock);

	if (priv->plugged && priv->type != SND_JACK_HEADSET)
		mt6357_accdet_stop(priv);
}

static irqreturn_t mt6357_accdet_plug_irq(int irq, void *data)
{
	struct mt6357_accdet *priv = data;
	struct regmap *map = priv->regmap;

	guard(mutex)(&priv->lock);

	if (!regmap_test_bits(map, MT6357_ACCDET_CON12, ACCDET_EINT0_IRQ))
		return IRQ_NONE;

	/* The line is low while something is plugged in. Wait for the opposite. */
	priv->plugged = !priv->plugged;
	regmap_assign_bits(map, MT6357_ACCDET_CON12, ACCDET_EINT0_RISING, priv->plugged);
	mt6357_accdet_clear(priv, ACCDET_EINT0_IRQ, ACCDET_EINT0_IRQ_CLR);
	regmap_update_bits(map, MT6357_ACCDET_CON15, ACCDET_EINT0_DEB,
			   FIELD_PREP(ACCDET_EINT0_DEB, priv->plugged ?
				      ACCDET_EINT0_DEB_120US : ACCDET_EINT0_DEB_256MS));

	if (priv->plugged) {
		mt6357_accdet_start(priv);
		mod_delayed_work(system_dfl_wq, &priv->settled,
				 msecs_to_jiffies(ACCDET_SETTLE_MS));
	} else {
		mt6357_accdet_stop(priv);
		priv->type = 0;
		priv->button = 0;
		mt6357_accdet_report(priv);
	}

	return IRQ_HANDLED;
}

static int mt6357_accdet_read_button(struct mt6357_accdet *priv)
{
	int mv, ret;

	ret = iio_read_channel_processed(priv->adc, &mv);
	if (ret < 0) {
		dev_err(priv->dev, "failed to read the button: %d\n", ret);
		return 0;
	}

	/* Unplugging also shorts the pin for a moment. Let that show up. */
	usleep_range(10000, 11000);
	if (regmap_test_bits(priv->regmap, MT6357_ACCDET_CON12, ACCDET_EINT0_IRQ))
		return 0;

	if (mv < 80)
		return SND_JACK_BTN_0;
	if (mv < 220)
		return SND_JACK_BTN_1;
	if (mv < 400)
		return SND_JACK_BTN_2;

	return 0;
}

static irqreturn_t mt6357_accdet_state_irq(int irq, void *data)
{
	struct mt6357_accdet *priv = data;
	struct regmap *map = priv->regmap;
	u32 val;
	int ret;

	guard(mutex)(&priv->lock);

	if (!regmap_test_bits(map, MT6357_ACCDET_CON12, ACCDET_IRQ))
		return IRQ_NONE;

	ret = regmap_read(map, MT6357_ACCDET_CON14, &val);
	mt6357_accdet_clear(priv, ACCDET_IRQ, ACCDET_IRQ_CLR);
	if (ret || !priv->plugged)
		return IRQ_HANDLED;

	switch (FIELD_GET(ACCDET_STATE, val)) {
	case ACCDET_STATE_SHORT:
		if (priv->type == SND_JACK_HEADSET) {
			regmap_write(map, MT6357_ACCDET_CON6, ACCDET_DEB_SHORT);
			priv->button = mt6357_accdet_read_button(priv);
		} else {
			priv->type = SND_JACK_HEADPHONE;
		}
		break;
	case ACCDET_STATE_MIC:
		regmap_write(map, MT6357_ACCDET_CON6, ACCDET_DEB_BUTTON);
		regmap_write(map, MT6357_ACCDET_CON9, ACCDET_DEB_OPEN_HEADSET);
		priv->type = SND_JACK_HEADSET;
		priv->button = 0;
		break;
	default:
		priv->button = 0;
		break;
	}
	mt6357_accdet_report(priv);

	return IRQ_HANDLED;
}

static int mt6357_accdet_set_jack(struct snd_soc_component *component,
				  struct snd_soc_jack *jack, void *data)
{
	struct mt6357_accdet *priv = snd_soc_component_get_drvdata(component);

	if (jack) {
		snd_jack_set_key(jack->jack, SND_JACK_BTN_0, KEY_PLAYPAUSE);
		snd_jack_set_key(jack->jack, SND_JACK_BTN_1, KEY_VOLUMEUP);
		snd_jack_set_key(jack->jack, SND_JACK_BTN_2, KEY_VOLUMEDOWN);
	}

	guard(mutex)(&priv->lock);
	priv->jack = jack;
	mt6357_accdet_report(priv);

	return 0;
}

static void mt6357_accdet_component_remove(struct snd_soc_component *component)
{
	struct mt6357_accdet *priv = snd_soc_component_get_drvdata(component);

	guard(mutex)(&priv->lock);
	priv->jack = NULL;
}

static const struct snd_soc_component_driver mt6357_accdet_component = {
	.set_jack = mt6357_accdet_set_jack,
	.remove = mt6357_accdet_component_remove,
};

static void mt6357_accdet_disable(void *data)
{
	struct mt6357_accdet *priv = data;

	cancel_delayed_work_sync(&priv->settled);
	regmap_write(priv->regmap, MT6357_ACCDET_CON1, 0);
	regmap_write(priv->regmap, MT6357_ACCDET_CON2, 0);
}

static void mt6357_accdet_init(struct mt6357_accdet *priv)
{
	struct regmap *map = priv->regmap;

	regmap_set_bits(map, MT6357_AUD_TOP_RST_CON0, ACCDET_RST);
	regmap_clear_bits(map, MT6357_AUD_TOP_RST_CON0, ACCDET_RST);

	/* The reset keeps the polarity */
	regmap_clear_bits(map, MT6357_ACCDET_CON12, ACCDET_EINT0_RISING);

	/* The width and the threshold count from zero */
	regmap_write(map, MT6357_ACCDET_CON3, ACCDET_PWM_WIDTH - 1);
	regmap_write(map, MT6357_ACCDET_CON4, ACCDET_PWM_THRESH - 1);
	regmap_write(map, MT6357_ACCDET_CON5, ACCDET_PWM_DELAY);

	regmap_set_bits(map, MT6357_AUDENC_ANA_CON10, ACCDET_MODE_ACC);
	regmap_set_bits(map, MT6357_AUDENC_ANA_CON6, ACCDET_FAST_DISCHARGE_ANA);
	regmap_update_bits(map, MT6357_ACCDET_CON24,
			   ACCDET_HW_MODE | ACCDET_FAST_DISCHARGE, ACCDET_FAST_DISCHARGE);

	/* Pulses of 16 ms */
	regmap_update_bits(map, MT6357_ACCDET_CON15,
			   ACCDET_EINT0_PWM_THRESH | ACCDET_EINT0_PWM_WIDTH | ACCDET_EINT0_DEB,
			   FIELD_PREP(ACCDET_EINT0_PWM_THRESH, 6) |
			   FIELD_PREP(ACCDET_EINT0_PWM_WIDTH, 2) |
			   FIELD_PREP(ACCDET_EINT0_DEB, ACCDET_EINT0_DEB_256MS));
	regmap_set_bits(map, MT6357_ACCDET_CON2, ACCDET_EINT0_PWM_EN | ACCDET_EINT0_PWM_IDLE);
}

static int mt6357_accdet_probe(struct platform_device *pdev)
{
	struct mt6397_chip *pmic = dev_get_drvdata(pdev->dev.parent);
	struct device *dev = &pdev->dev;
	struct mt6357_accdet *priv;
	int plug_irq, state_irq, ret;

	/* The PMIC driver creates the device on boards without a jack too */
	if (!dev->of_node)
		return -ENODEV;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->regmap = pmic->regmap;
	INIT_DELAYED_WORK(&priv->settled, mt6357_accdet_settled);
	platform_set_drvdata(pdev, priv);

	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	priv->adc = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(priv->adc))
		return dev_err_probe(dev, PTR_ERR(priv->adc), "failed to get the ADC\n");

	state_irq = platform_get_irq_byname(pdev, "accdet");
	if (state_irq < 0)
		return state_irq;

	plug_irq = platform_get_irq_byname(pdev, "eint0");
	if (plug_irq < 0)
		return plug_irq;

	mt6357_accdet_init(priv);
	ret = devm_add_action_or_reset(dev, mt6357_accdet_disable, priv);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, state_irq, NULL, mt6357_accdet_state_irq,
					IRQF_ONESHOT, "mt6357-accdet", priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the state interrupt\n");

	ret = devm_request_threaded_irq(dev, plug_irq, NULL, mt6357_accdet_plug_irq,
					IRQF_ONESHOT, "mt6357-accdet-plug", priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the plug interrupt\n");

	/* Something already plugged in raises the plug interrupt now */
	regmap_set_bits(priv->regmap, MT6357_ACCDET_CON1, ACCDET_EINT0_EN);

	return devm_snd_soc_register_component(dev, &mt6357_accdet_component, NULL, 0);
}

static const struct of_device_id mt6357_accdet_of_match[] = {
	{ .compatible = "mediatek,mt6357-accdet" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6357_accdet_of_match);

static struct platform_driver mt6357_accdet_driver = {
	.driver = {
		.name = "mt6357-accdet",
		.of_match_table = mt6357_accdet_of_match,
	},
	.probe = mt6357_accdet_probe,
};
module_platform_driver(mt6357_accdet_driver);

MODULE_DESCRIPTION("MediaTek MT6357 headset jack detection");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
