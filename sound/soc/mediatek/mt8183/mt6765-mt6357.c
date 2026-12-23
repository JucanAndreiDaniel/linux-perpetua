// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6765 sound card with the MT6357 PMIC codec
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/soc.h>

#include "../common/mtk-soc-card.h"

SND_SOC_DAILINK_DEFS(playback,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture,
		     DAILINK_COMP_ARRAY(COMP_CPU("UL2")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(adda,
		     DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
		     DAILINK_COMP_ARRAY(COMP_CODEC("mt6357-sound",
						   "mt6357-snd-codec-aif1")),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(call,
		     DAILINK_COMP_ARRAY(COMP_CPU("Hostless Speech DAI")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(modem,
		     DAILINK_COMP_ARRAY(COMP_CPU("PCM 2")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

/* The modem takes and gives the speech at 32 kHz, whatever the network does. */
static int mt6765_mt6357_call_startup(struct snd_pcm_substream *substream)
{
	return snd_pcm_hw_constraint_single(substream->runtime,
					    SNDRV_PCM_HW_PARAM_RATE, 32000);
}

static const struct snd_soc_ops mt6765_mt6357_call_ops = {
	.startup = mt6765_mt6357_call_startup,
};

static struct snd_soc_dai_link mt6765_mt6357_dai_links[] = {
	{
		.name = "Playback",
		.stream_name = "Playback",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE, SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback),
	},
	{
		.name = "Capture",
		.stream_name = "Capture",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE, SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture),
	},
	{
		/* Moves no data: it holds the link of modem and codec. */
		.name = "Call",
		.stream_name = "Call",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE, SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.ignore_suspend = 1,
		.ops = &mt6765_mt6357_call_ops,
		SND_SOC_DAILINK_REG(call),
	},
	{
		.name = "Modem",
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(modem),
	},
	{
		.name = "Codec",
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(adda),
	},
};

static const struct snd_soc_dapm_widget mt6765_mt6357_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_MIC("Internal Mic", NULL),
	SND_SOC_DAPM_MIC("Secondary Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_SPK("Modem Uplink", NULL),
	SND_SOC_DAPM_MIC("Modem Downlink", NULL),
};

static const struct snd_soc_dapm_route mt6765_mt6357_routes[] = {
	{ "Modem Uplink", NULL, "AFE_TO_MD1" },
	{ "MD1_TO_AFE", NULL, "Modem Downlink" },
};

static const struct snd_kcontrol_new mt6765_mt6357_controls[] = {
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Earpiece"),
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Internal Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

static struct snd_soc_jack_pin mt6765_mt6357_jack_pins[] = {
	{ .pin = "Headphone", .mask = SND_JACK_HEADPHONE },
	{ .pin = "Headset Mic", .mask = SND_JACK_MICROPHONE },
};

static int mt6765_mt6357_late_probe(struct snd_soc_card *card)
{
	struct snd_soc_jack *jack = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *component;
	int ret;

	for_each_card_components(card, component)
		if (component->driver->set_jack)
			break;
	if (list_entry_is_head(component, &card->component_dev_list, card_list))
		return 0;

	ret = snd_soc_card_jack_new_pins(card, "Headset Jack",
					 SND_JACK_HEADSET | SND_JACK_BTN_0 |
					 SND_JACK_BTN_1 | SND_JACK_BTN_2,
					 jack, mt6765_mt6357_jack_pins,
					 ARRAY_SIZE(mt6765_mt6357_jack_pins));
	if (ret)
		return ret;

	return snd_soc_component_set_jack(component, jack, NULL);
}

static struct snd_soc_card mt6765_mt6357_card = {
	.name = "mt6765_mt6357",
	.driver_name = "mt6765_mt6357",
	.owner = THIS_MODULE,
	.dai_link = mt6765_mt6357_dai_links,
	.num_links = ARRAY_SIZE(mt6765_mt6357_dai_links),
	.dapm_widgets = mt6765_mt6357_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6765_mt6357_widgets),
	.dapm_routes = mt6765_mt6357_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6765_mt6357_routes),
	.controls = mt6765_mt6357_controls,
	.num_controls = ARRAY_SIZE(mt6765_mt6357_controls),
	.fully_routed = true,
	.late_probe = mt6765_mt6357_late_probe,
};

static int mt6765_mt6357_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &mt6765_mt6357_card;
	struct device *dev = &pdev->dev;
	struct device_node *platform;
	struct snd_soc_dai_link *link;
	struct snd_soc_jack *jack;
	int i, ret;

	jack = devm_kzalloc(dev, sizeof(*jack), GFP_KERNEL);
	if (!jack)
		return -ENOMEM;

	card->dev = dev;
	snd_soc_card_set_drvdata(card, jack);

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return ret;

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret)
		return ret;

	ret = snd_soc_of_parse_aux_devs(card, "aux-devs");
	if (ret)
		return ret;

	platform = of_parse_phandle(dev->of_node, "mediatek,platform", 0);
	if (!platform)
		return dev_err_probe(dev, -EINVAL, "missing mediatek,platform\n");

	for_each_card_prelinks(card, i, link)
		link->platforms->of_node = platform;

	ret = devm_snd_soc_register_card(dev, card);
	of_node_put(platform);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the card\n");

	return 0;
}

static const struct of_device_id mt6765_mt6357_of_match[] = {
	{ .compatible = "mediatek,mt6765-mt6357-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6765_mt6357_of_match);

static struct platform_driver mt6765_mt6357_driver = {
	.driver = {
		.name = "mt6765-mt6357",
		.of_match_table = mt6765_mt6357_of_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = mt6765_mt6357_probe,
};
module_platform_driver(mt6765_mt6357_driver);

MODULE_DESCRIPTION("MediaTek MT6765 sound card with the MT6357 codec");
MODULE_LICENSE("GPL");
