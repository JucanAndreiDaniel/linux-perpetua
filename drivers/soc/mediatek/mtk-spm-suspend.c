// SPDX-License-Identifier: GPL-2.0-only
/*
 * System sleep of the MediaTek MT6765
 *
 * The SPM, a processor of its own, switches off the oscillator and the PLLs,
 * puts the memory into self-refresh and lowers the core voltage. The secure
 * firmware loads the program of the SPM, but only starts it on request. PSCI
 * offers SYSTEM_SUSPEND too, but that does none of this.
 *
 * Copyright (c) 2026 Jucan Andrei Daniel
 */

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/cpumask.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irqflags.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/regmap.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/suspend.h>

/* The program: loaded by the bootloader, and running */
#define SPM_FW_LOADED		1
#define SPM_FW_RUNNING		2

/* MTK_SIP_SPM_ARGS */
#define SPM_ARGS_FIRMWARE	0
#define SPM_ARGS_WATCHDOG	8

/* MTK_SIP_SPM_VCOREFS_ARGS: how the program starts */
#define SPM_VCOREFS_INIT	0
#define SPM_VCOREFS_START	1
#define SPM_START_NO_VCORE_DVS	BIT(3)
#define SPM_START_NO_VCORE_DFS	BIT(4)
#define SPM_START_RUN		BIT(10)

/* MTK_SIP_SPM_PWR_CTRL_ARGS: settings of one kind of sleep */
#define SPM_PWR_CTRL_SUSPEND	17
#define SPM_PW_WAKE_EVENTS	12

/* MTK_SIP_SPM_SUSPEND_ARGS */
#define SPM_FLAG_KEEP_INFRA	BIT(1)
#define SPM_FLAG_NO_VCORE_DVS	BIT(3)
#define SPM_FLAG_NO_VCORE_DFS	BIT(4)
#define SPM_FLAG_NO_ATF_ABORT	BIT(7)
#define SPM_FLAG_SUSPEND	BIT(19)

/* A power-down state of the cluster that stands for the whole system */
#define SPM_PSCI_STATE		0x01010005

/* Left by the program when it wakes the system up */
#define SPM_SLEEP_TIME		0x420
#define SPM_WAKE_EVENT		0x608
#define SPM_OSC_OFF_TIME	0x630

#define SPM_HZ			32768
/* Every sleep ends after this. If not, the watchdog resets the system. */
#define SPM_MAX_SECONDS		600
#define SPM_WATCHDOG_SECONDS	30

#define SPM_WAKE_TIMER		BIT(0)
#define SPM_WAKE_SSPM_WDT	BIT(1)
#define SPM_WAKE_AP_WDT		BIT(3)
#define SPM_WAKE_CONN		BIT(5)
#define SPM_WAKE_EINT		BIT(6)
#define SPM_WAKE_CONN_WDT	BIT(7)
#define SPM_WAKE_CCIF0		BIT(8)
#define SPM_WAKE_SSPM		BIT(10)
#define SPM_WAKE_SCP_WDT	BIT(12)
#define SPM_WAKE_USB_CDSC	BIT(14)
#define SPM_WAKE_USB_POWERDWN	BIT(15)
#define SPM_WAKE_SYS_TIMER	BIT(16)
#define SPM_WAKE_EINT_SECURE	BIT(17)
#define SPM_WAKE_CCIF1		BIT(18)
#define SPM_WAKE_MD		BIT(23)
#define SPM_WAKE_MD_WDT		BIT(25)
#define SPM_WAKE_CLDMA		BIT(26)

/*
 * The external interrupts cover the PMIC with the power key and the clock.
 * The volume keys do not wake the system up, and the sensors are off.
 */
#define SPM_WAKE_EVENTS		(SPM_WAKE_TIMER | SPM_WAKE_SSPM_WDT |	\
				 SPM_WAKE_AP_WDT | SPM_WAKE_CONN |	\
				 SPM_WAKE_EINT | SPM_WAKE_CONN_WDT |	\
				 SPM_WAKE_CCIF0 | SPM_WAKE_SSPM |	\
				 SPM_WAKE_SCP_WDT | SPM_WAKE_USB_CDSC |	\
				 SPM_WAKE_USB_POWERDWN |		\
				 SPM_WAKE_SYS_TIMER |			\
				 SPM_WAKE_EINT_SECURE | SPM_WAKE_CCIF1 | \
				 SPM_WAKE_MD | SPM_WAKE_MD_WDT |	\
				 SPM_WAKE_CLDMA)

/* The mailbox of the SSPM, which has to agree to the sleep */
#define SSPM_MBOX_DATA		0x08
#define SSPM_MBOX_DATA_SIZE	0x20
#define SSPM_MBOX_SEND		0x0
#define SSPM_MBOX_ANSWER	0x4
#define SSPM_MBOX_SLEEP		BIT(1)
#define SSPM_CMD_SUSPEND	0
#define SSPM_CMD_RESUME		1

struct spm_suspend {
	struct device *dev;
	void __iomem *mbox;
	void __iomem *mbox_ctrl;
	struct regmap *spm;
	int modem_wdt_irq;

	/* The last sleep */
	u32 wake_event;
	u64 sleep_time;
	u64 osc_off_time;
	int sspm_ret;
};

/* The suspend operations have no context. */
static struct spm_suspend *spm_suspend;

static unsigned long spm_smc(unsigned long function, unsigned long arg0,
			     unsigned long arg1, unsigned long arg2,
			     unsigned long arg3)
{
	struct arm_smccc_res res;

	arm_smccc_smc(function, arg0, arg1, arg2, arg3, 0, 0, 0, &res);

	return res.a0;
}

static int spm_sspm_command(struct spm_suspend *sleep, u32 command)
{
	unsigned int i;
	u32 val;
	int ret;

	/* A late answer to an earlier command */
	if (readl(sleep->mbox_ctrl + SSPM_MBOX_ANSWER) & SSPM_MBOX_SLEEP)
		writel(SSPM_MBOX_SLEEP, sleep->mbox_ctrl + SSPM_MBOX_ANSWER);

	writel(command, sleep->mbox + SSPM_MBOX_DATA);
	for (i = 4; i < SSPM_MBOX_DATA_SIZE; i += 4)
		writel(0, sleep->mbox + SSPM_MBOX_DATA + i);
	writel(SSPM_MBOX_SLEEP, sleep->mbox_ctrl + SSPM_MBOX_SEND);

	ret = readl_poll_timeout_atomic(sleep->mbox_ctrl + SSPM_MBOX_ANSWER,
					val, val & SSPM_MBOX_SLEEP, 1, 200000);
	if (ret)
		return ret;
	writel(SSPM_MBOX_SLEEP, sleep->mbox_ctrl + SSPM_MBOX_ANSWER);

	return readl(sleep->mbox + SSPM_MBOX_DATA) ? -EIO : 0;
}

static u32 spm_read(struct spm_suspend *sleep, unsigned int reg)
{
	u32 val = 0;

	regmap_read(sleep->spm, reg, &val);

	return val;
}

static int spm_suspend_enter(suspend_state_t state)
{
	struct spm_suspend *sleep = spm_suspend;
	int ret;

	sleep->wake_event = 0;
	sleep->sleep_time = 0;
	sleep->osc_off_time = 0;

	spm_smc(MTK_SIP_SPM_PWR_CTRL_ARGS, SPM_PWR_CTRL_SUSPEND,
		SPM_PW_WAKE_EVENTS, SPM_WAKE_EVENTS, 0);

	do {
		spm_smc(MTK_SIP_SPM_ARGS, SPM_ARGS_WATCHDOG, 1,
			SPM_WATCHDOG_SECONDS, 0);

		sleep->sspm_ret = spm_sspm_command(sleep, SSPM_CMD_SUSPEND);

		spm_smc(MTK_SIP_SPM_SUSPEND_ARGS,
			SPM_FLAG_KEEP_INFRA | SPM_FLAG_NO_VCORE_DVS |
			SPM_FLAG_NO_VCORE_DFS | SPM_FLAG_NO_ATF_ABORT |
			SPM_FLAG_SUSPEND, 0, SPM_MAX_SECONDS * SPM_HZ, 0);

		ret = psci_cpu_suspend_enter(SPM_PSCI_STATE);

		sleep->wake_event = spm_read(sleep, SPM_WAKE_EVENT);
		sleep->sleep_time += spm_read(sleep, SPM_SLEEP_TIME);
		sleep->osc_off_time += spm_read(sleep, SPM_OSC_OFF_TIME);

		spm_sspm_command(sleep, SSPM_CMD_RESUME);

		/* Nobody asked for the system when only the time is over. */
	} while (!ret && sleep->wake_event == SPM_WAKE_TIMER);

	spm_smc(MTK_SIP_SPM_ARGS, SPM_ARGS_WATCHDOG, 0, 0, 0);

	/* The interrupt controller has missed this edge. */
	if (sleep->wake_event & SPM_WAKE_MD_WDT)
		irq_set_irqchip_state(sleep->modem_wdt_irq,
				      IRQCHIP_STATE_PENDING, true);

	return ret;
}

static void spm_suspend_finish(void)
{
	struct spm_suspend *sleep = spm_suspend;

	if (!sleep->sleep_time)
		return;

	if (sleep->sspm_ret)
		dev_warn(sleep->dev, "the SSPM did not agree: %d\n",
			 sleep->sspm_ret);

	dev_info(sleep->dev,
		 "slept for %llu ms, oscillator off for %llu%%, woken up by %#x\n",
		 div_u64(sleep->sleep_time * 1000, SPM_HZ),
		 div64_u64(sleep->osc_off_time * 100, sleep->sleep_time),
		 sleep->wake_event);
	sleep->sleep_time = 0;
}

static const struct platform_suspend_ops spm_suspend_ops = {
	.valid = suspend_valid_only_mem,
	.enter = spm_suspend_enter,
	.finish = spm_suspend_finish,
};

/*
 * The program also scales the core voltage and the memory clock. Leave both as
 * the bootloader set them.
 */
static int spm_start(struct device *dev)
{
	unsigned long status, flags;
	u32 fw[2];
	int ret;

	status = spm_smc(MTK_SIP_SPM_FIRMWARE_STATUS, 0, 0, 0, 0);
	if (status == SPM_FW_RUNNING)
		return 0;
	if (status != SPM_FW_LOADED)
		return dev_err_probe(dev, -ENODEV, "no firmware: %ld\n",
				     (long)status);

	ret = of_property_read_u32_array(dev->of_node, "mediatek,spm-firmware",
					 fw, ARRAY_SIZE(fw));
	if (ret)
		return dev_err_probe(dev, ret, "missing mediatek,spm-firmware\n");

	local_irq_save(flags);
	spm_smc(MTK_SIP_SPM_ARGS, SPM_ARGS_FIRMWARE, fw[0], fw[1], 0);
	spm_smc(MTK_SIP_SPM_VCOREFS_ARGS, SPM_VCOREFS_INIT, 0, 0, 0);
	spm_smc(MTK_SIP_SPM_VCOREFS_ARGS, SPM_VCOREFS_START,
		SPM_START_RUN | SPM_START_NO_VCORE_DVS | SPM_START_NO_VCORE_DFS,
		0, 0);
	local_irq_restore(flags);

	return read_poll_timeout(spm_smc, status, status == SPM_FW_RUNNING,
				 100, 10000, false,
				 MTK_SIP_SPM_FIRMWARE_STATUS, 0, 0, 0, 0);
}

static int spm_suspend_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spm_suspend *sleep;
	int ret;

	sleep = devm_kzalloc(dev, sizeof(*sleep), GFP_KERNEL);
	if (!sleep)
		return -ENOMEM;

	sleep->dev = dev;
	sleep->mbox = devm_platform_ioremap_resource_byname(pdev, "data");
	if (IS_ERR(sleep->mbox))
		return PTR_ERR(sleep->mbox);
	sleep->mbox_ctrl = devm_platform_ioremap_resource_byname(pdev, "ctrl");
	if (IS_ERR(sleep->mbox_ctrl))
		return PTR_ERR(sleep->mbox_ctrl);

	sleep->modem_wdt_irq = platform_get_irq(pdev, 0);
	if (sleep->modem_wdt_irq < 0)
		return sleep->modem_wdt_irq;

	sleep->spm = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "mediatek,scpsys");
	if (IS_ERR(sleep->spm))
		return dev_err_probe(dev, PTR_ERR(sleep->spm),
				     "failed to get mediatek,scpsys\n");

	ret = spm_start(dev);
	if (ret)
		return dev_err_probe(dev, ret, "the SPM did not start\n");

	spm_suspend = sleep;
	suspend_set_ops(&spm_suspend_ops);

	return 0;
}

static const struct of_device_id spm_suspend_of_match[] = {
	{ .compatible = "mediatek,mt6765-spm-suspend" },
	{ }
};

static struct platform_driver spm_suspend_driver = {
	.driver = {
		.name = "mtk-spm-suspend",
		.of_match_table = spm_suspend_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = spm_suspend_probe,
};
builtin_platform_driver(spm_suspend_driver);
