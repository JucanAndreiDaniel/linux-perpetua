// SPDX-License-Identifier: GPL-2.0-only
/*
 * Handshake with the CPU power-down firmware of the MediaTek MT6765
 *
 * A processor of its own, the SSPM, switches idle CPUs and clusters off and on
 * for the PSCI firmware. The bootloader starts it. It ignores the CPUs until
 * the kernel reports ready: a CPU that enters a power-down state before that
 * never wakes up.
 *
 * A CPU that goes offline is another matter: PSCI only stops it, and then needs
 * a call from another CPU to switch it off. It doesn't start again without.
 *
 * Copyright (c) 2026 Jucan Andrei Daniel
 */

#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#include <asm/smp_plat.h>

#define MCDI_CPUS		0x1c
#define MCDI_STATE		0x24
#define MCDI_STATE_WAIT		2
#define MCDI_READY		0x44

static void __iomem *mcdi_base;

/*
 * The firmware must not see a CPU go into a power-down state while its list of
 * CPUs is out of date. The system sleep code has paused cpuidle already.
 */
static int mcdi_cpu_change(unsigned int cpu)
{
	if (!cpuhp_tasks_frozen)
		cpuidle_pause();

	return 0;
}

static int mcdi_cpu_changed(unsigned int cpu)
{
	writel(cpumask_bits(cpu_online_mask)[0], mcdi_base + MCDI_CPUS);

	if (!cpuhp_tasks_frozen)
		cpuidle_resume();

	return 0;
}

static unsigned int mcdi_cluster(unsigned int cpu)
{
	return MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1);
}

/* Also after a CPU failed to start */
static int mcdi_cpu_dead(unsigned int cpu)
{
	struct arm_smccc_res res;
	unsigned int other;

	arm_smccc_smc(MTK_SIP_POWER_DOWN_CORE, cpu, 0, 0, 0, 0, 0, 0, &res);

	for_each_online_cpu(other)
		if (mcdi_cluster(other) == mcdi_cluster(cpu))
			goto out;
	arm_smccc_smc(MTK_SIP_POWER_DOWN_CLUSTER, mcdi_cluster(cpu),
		      0, 0, 0, 0, 0, 0, &res);
out:
	return mcdi_cpu_changed(cpu);
}

static int mcdi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *base;
	int prepare, online;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base) || readl(base + MCDI_STATE) < MCDI_STATE_WAIT) {
		/* Power-down states would hang the CPUs. */
		disable_cpuidle();
		return dev_err_probe(dev, IS_ERR(base) ? PTR_ERR(base) : -ENODEV,
				     "no CPU power-down firmware, idle states are off\n");
	}

	mcdi_base = base;

	/* Coming up starts with the first state, going down with the second. */
	prepare = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN,
					    "soc/mediatek/mcdi:prepare",
					    mcdi_cpu_change, mcdi_cpu_dead);
	if (prepare < 0)
		return prepare;

	online = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					   "soc/mediatek/mcdi:online",
					   mcdi_cpu_changed, mcdi_cpu_change);
	if (online < 0) {
		cpuhp_remove_state_nocalls(prepare);
		return online;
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
