// SPDX-License-Identifier: GPL-2.0-only
/*
 * Handshake with the CPU power-down firmware of the MediaTek MT6765
 *
 * A processor of its own, the SSPM, switches idle CPUs and clusters off and on
 * for the PSCI firmware. The bootloader starts it. It ignores the CPUs until
 * the kernel reports ready: a CPU that enters a power-down state before that
 * never wakes up.
 *
 * Copyright (c) 2026 Jucan Andrei Daniel
 */

#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>

#define MCDI_CPUS		0x1c
#define MCDI_STATE		0x24
#define MCDI_STATE_WAIT		2
#define MCDI_READY		0x44

static int mcdi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *base;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base) || readl(base + MCDI_STATE) < MCDI_STATE_WAIT) {
		/* Power-down states would hang the CPUs. */
		disable_cpuidle();
		return dev_err_probe(dev, IS_ERR(base) ? PTR_ERR(base) : -ENODEV,
				     "no CPU power-down firmware, idle states are off\n");
	}

	writel(cpumask_bits(cpu_online_mask)[0], base + MCDI_CPUS);
	writel(1, base + MCDI_READY);

	return 0;
}

static const struct of_device_id mcdi_of_match[] = {
	{ .compatible = "mediatek,mt6765-mcdi" },
	{ }
};

static struct platform_driver mcdi_driver = {
	.driver = {
		.name = "mtk-mcdi",
		.of_match_table = mcdi_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = mcdi_probe,
};

/* Before the device tree is populated, and so before cpuidle starts */
static int __init mcdi_init(void)
{
	return platform_driver_register(&mcdi_driver);
}
core_initcall(mcdi_init);
