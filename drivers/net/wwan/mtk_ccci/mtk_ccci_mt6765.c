// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6765 (MD6293) modem power, clocks and start
 *
 * The secure monitor does not know this modem. Once its power domain is on,
 * the kernel sets up its PLLs and opens the gate of its boot vector.
 */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>

#include "mtk_ccci.h"

/* TOPCKGEN */
#define TOP_CLK_MODE			0x0
#define TOP_CLK_MODE_MD			(BIT(8) | BIT(9))	/* 32 kHz, 26 MHz */

/* APMIXEDSYS */
#define AP_PLL_CON0			0x0
#define AP_PLL_CON0_CLKSQ1_LPF_EN	BIT(1)

/* INFRACFG */
#define INFRA_RST_AO_SET		0x140
#define INFRA_RST_AO_CLR		0x144
#define INFRA_RST_AO_CLDMA		BIT(6)
#define INFRA_RST_PD_SET		0x150
#define INFRA_RST_PD_CLR		0x154
#define INFRA_RST_PD_CLDMA		BIT(2)
#define INFRA_PERI2MD_PROT_STA		0x228
#define INFRA_PERI2MD_PROT_SET		0x2a0
#define INFRA_PERI2MD_PROT		BIT(7)
#define INFRA_MD2PERI_PROT_STA		0x258
#define INFRA_MD2PERI_PROT_SET		0x2a8
#define INFRA_MD2PERI_PROT_CLR		0x2ac
#define INFRA_MD2PERI_PROT		BIT(6)
#define INFRA_AP2MD_DUMMY		0x370
#define INFRA_AP2MD_DUMMY_FLAG		BIT(0)
#define INFRA_CLDMA_CTRL		0xc00
#define INFRA_CLDMA_CTRL_IP_BUSY	BIT(1)
#define INFRA_MD_SRCCLKENA		0xf0c
#define INFRA_MD_SRCCLKENA_MASK		GENMASK(7, 0)
#define INFRA_MD_SRCCLKENA_ON		0x21

/* Modem: boot vector gate, watchdog, PLLs and clock switches */
#define MD_BOOT_VECTOR_EN		0x24
#define MD_RGU_WDT_MODE			0x100
#define MD_RGU_WDT_MODE_OFF		0x55000030
#define MD_PLL_VERSION			0x0
#define MD_PLL_SRCLKENA_SETTLE		0x4
#define MD_PLL_REQ			0x10
#define MD_PLL_REQ_ON			0x100010
#define MD_PLL_CON(n)			(0x40 + (n) * 8)
#define MD_PLL_CON4_HI			0x64
#define MD_PLL_CON4_HI_GATE		BIT(7)
#define MD_PLL_AUX			0x104
#define MD_PLL_IRQ_CLR0			0x314
#define MD_PLL_IRQ_CLR1			0x318
#define MD_PLL_STATUS			0xc00
#define MD_PLL_STATUS_BUSY		BIT(14)
#define MD_PLL_RECORD			0xf00
#define MD_PLL_RECORD_DONE		0x62930000
#define MD_CLKSW_LOAD			0x20
#define MD_CLKSW_SEL0			0x24
#define MD_CLKSW_SEL1			0x28
#define MD_CLKSW_STATUS			0x84
#define MD_CLKSW_STATUS_READY		BIT(15)

#define MD_VMODEM_UV			800000
#define MD_POLL_US			1000
#define MD_POLL_TIMEOUT_US		1000000

#define DBM_SIZE			176

struct mt6765_ccci {
	void __iomem *boot;
	void __iomem *rgu;
	void __iomem *pll;
	void __iomem *clksw;
	struct regmap *apmixed;
	struct regulator *vmodem;
};

static const struct ccci_smem_template md6293_nc_smem[] = {
	{ SMEM_USER_RAW_MDCCCI_DBG,	2 * SZ_1K,		0 },
	{ SMEM_USER_RAW_MDSS_DBG,	10 * SZ_1K,		0 },
	{ SMEM_USER_RAW_RESERVED,	46 * SZ_1K,		0 },
	{ SMEM_USER_RAW_RUNTIME_DATA,	4 * SZ_1K,		0 },
	{ SMEM_USER_RAW_FORCE_ASSERT,	1 * SZ_1K,		0 },
	{ SMEM_USER_ALIGN_PADDING,	SZ_1K - DBM_SIZE,	0 },
	{ SMEM_USER_RAW_DBM,		DBM_SIZE,		0 },
	{ SMEM_USER_CCISM_SCP,		32 * SZ_1K,		0 },
	{ SMEM_USER_RAW_CCB_CTRL,	4 * SZ_1K,		SMF_NCLR_FIRST },
	{ SMEM_USER_RAW_NETD,		4 * SZ_1K,		0 },
	{ SMEM_USER_RAW_USB,		4 * SZ_1K,		0 },
	{ SMEM_USER_RAW_AUDIO,		52 * SZ_1K,		SMF_NCLR_FIRST },
	{ SMEM_USER_CCISM_MCU,		(720 + 1) * SZ_1K,	0 },
	{ SMEM_USER_CCISM_MCU_EXP,	(120 + 1) * SZ_1K,	0 },
};

static const struct ccci_smem_template md6293_c_smem[] = {
	{ SMEM_USER_CCB_DHL,		0, 0 },
	{ SMEM_USER_CCB_MD_MONITOR,	0, 0 },
	{ SMEM_USER_CCB_META,		0, 0 },
	{ SMEM_USER_RAW_DHL,		0, 0 },
	{ SMEM_USER_RAW_MDM,		0, 0 },
};

static int mt6765_init(struct mtk_ccci *md)
{
	struct platform_device *pdev = to_platform_device(md->dev);
	struct device *dev = md->dev;
	struct mt6765_ccci *priv;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->boot = devm_platform_ioremap_resource_byname(pdev, "md_boot");
	if (IS_ERR(priv->boot))
		return PTR_ERR(priv->boot);
	priv->rgu = devm_platform_ioremap_resource_byname(pdev, "md_rgu");
	if (IS_ERR(priv->rgu))
		return PTR_ERR(priv->rgu);
	priv->pll = devm_platform_ioremap_resource_byname(pdev, "md_pll");
	if (IS_ERR(priv->pll))
		return PTR_ERR(priv->pll);
	priv->clksw = devm_platform_ioremap_resource_byname(pdev, "md_clksw");
	if (IS_ERR(priv->clksw))
		return PTR_ERR(priv->clksw);

	priv->apmixed = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,apmixedsys");
	if (IS_ERR(priv->apmixed))
		return dev_err_probe(dev, PTR_ERR(priv->apmixed),
				     "missing apmixedsys\n");

	priv->vmodem = devm_regulator_get(dev, "vmodem");
	if (IS_ERR(priv->vmodem))
		return dev_err_probe(dev, PTR_ERR(priv->vmodem),
				     "failed to get vmodem\n");

	md->soc_priv = priv;

	return mtk_ccci_cldma_init(md);
}

static int mt6765_poll(void __iomem *reg, u32 mask, u32 want)
{
	u32 val;

	return readl_poll_timeout(reg, val, (val & mask) == want, MD_POLL_US,
				  MD_POLL_TIMEOUT_US);
}

static int mt6765_pll_init(struct mtk_ccci *md)
{
	static const u32 pll_con[] = {
		0x80213c00, 0x80204e00, 0x80229e00, 0x80171400, 0x801713b1,
	};
	struct mt6765_ccci *priv = md->soc_priv;
	void __iomem *pll = priv->pll, *clksw = priv->clksw;
	int i, ret;
	u32 val;

	ret = readl_poll_timeout(pll + MD_PLL_VERSION, val, val, MD_POLL_US,
				 MD_POLL_TIMEOUT_US);
	if (ret)
		return ret;

	regmap_set_bits(priv->apmixed, AP_PLL_CON0, AP_PLL_CON0_CLKSQ1_LPF_EN);
	usleep_range(100, 200);

	writel(0x02020e88, pll + MD_PLL_SRCLKENA_SETTLE);
	for (i = ARRAY_SIZE(pll_con) - 1; i >= 0; i--)
		writel(pll_con[i], pll + MD_PLL_CON(i));

	ret = mt6765_poll(pll + MD_PLL_STATUS, MD_PLL_STATUS_BUSY, 0);
	if (ret)
		return ret;

	val = readl(pll + MD_PLL_CON4_HI);
	writel(val & ~MD_PLL_CON4_HI_GATE, pll + MD_PLL_CON4_HI);
	writel(0x4c43100, pll + MD_PLL_AUX);

	/* The request does not always stick at once. */
	for (i = 0; i < 10; i++) {
		writel(MD_PLL_REQ_ON, pll + MD_PLL_REQ);
		msleep(20);
		if (readl(pll + MD_PLL_REQ) == MD_PLL_REQ_ON)
			break;
	}
	if (i == 10)
		return -ETIMEDOUT;

	ret = mt6765_poll(clksw + MD_CLKSW_STATUS, MD_CLKSW_STATUS_READY,
			  MD_CLKSW_STATUS_READY);
	if (ret)
		return ret;

	writel(readl(clksw + MD_CLKSW_SEL0) | 0x3, clksw + MD_CLKSW_SEL0);
	writel(readl(clksw + MD_CLKSW_SEL0) | 0x58103fc, clksw + MD_CLKSW_SEL0);
	writel(readl(clksw + MD_CLKSW_SEL1) | 0x10, clksw + MD_CLKSW_SEL1);
	writel(1, clksw + MD_CLKSW_LOAD);

	writel(0xffff, pll + MD_PLL_IRQ_CLR0);
	writel(0xffff, pll + MD_PLL_IRQ_CLR1);
	writel(MD_PLL_RECORD_DONE, pll + MD_PLL_RECORD);

	return 0;
}

static void mt6765_power_off(struct mtk_ccci *md)
{
	struct mt6765_ccci *priv = md->soc_priv;

	mtk_ccci_cldma_stop(md);
	pm_runtime_put_sync(md->dev);
	regmap_clear_bits(md->infracfg_ao, INFRA_MD_SRCCLKENA,
			  INFRA_MD_SRCCLKENA_MASK);
	regulator_disable(priv->vmodem);
	regmap_set_bits(md->topckgen, TOP_CLK_MODE, TOP_CLK_MODE_MD);
}

static int mt6765_power_on(struct mtk_ccci *md)
{
	struct mt6765_ccci *priv = md->soc_priv;
	int ret;
	u32 val;

	/* The data path shares its reset with the modem side. */
	regmap_write(md->infracfg_ao, INFRA_RST_AO_SET, INFRA_RST_AO_CLDMA);
	regmap_write(md->infracfg_ao, INFRA_RST_AO_CLR, INFRA_RST_AO_CLDMA);
	regmap_write(md->infracfg_ao, INFRA_RST_PD_SET, INFRA_RST_PD_CLDMA);
	regmap_write(md->infracfg_ao, INFRA_RST_PD_CLR, INFRA_RST_PD_CLDMA);
	regmap_set_bits(md->infracfg_ao, INFRA_CLDMA_CTRL,
			INFRA_CLDMA_CTRL_IP_BUSY);

	regmap_clear_bits(md->topckgen, TOP_CLK_MODE, TOP_CLK_MODE_MD);

	ret = regulator_set_voltage(priv->vmodem, MD_VMODEM_UV, MD_VMODEM_UV);
	if (!ret)
		ret = regulator_enable(priv->vmodem);
	if (ret)
		goto err_clk;

	ret = pm_runtime_resume_and_get(md->dev);
	if (ret)
		goto err_vmodem;

	/* The modem must not reach the AP while the AP programs it. */
	regmap_clear_bits(md->infracfg_ao, INFRA_AP2MD_DUMMY,
			  INFRA_AP2MD_DUMMY_FLAG);
	regmap_write(md->infracfg_ao, INFRA_MD2PERI_PROT_SET,
		     INFRA_MD2PERI_PROT);
	ret = regmap_read_poll_timeout(md->infracfg_ao, INFRA_MD2PERI_PROT_STA,
				       val, val & INFRA_MD2PERI_PROT, 10, 100000);
	if (ret)
		goto err_domain;

	regmap_update_bits(md->infracfg_ao, INFRA_MD_SRCCLKENA,
			   INFRA_MD_SRCCLKENA_MASK, INFRA_MD_SRCCLKENA_ON);

	ret = mt6765_pll_init(md);
	if (ret)
		goto err_domain;

	writel(MD_RGU_WDT_MODE_OFF, priv->rgu + MD_RGU_WDT_MODE);

	return 0;

err_domain:
	dev_err(md->dev, "failed to set up the modem: %d\n", ret);
	mt6765_power_off(md);
	return ret;
err_vmodem:
	regulator_disable(priv->vmodem);
err_clk:
	regmap_set_bits(md->topckgen, TOP_CLK_MODE, TOP_CLK_MODE_MD);
	return ret;
}

static int mt6765_release(struct mtk_ccci *md)
{
	struct mt6765_ccci *priv = md->soc_priv;
	int ret;
	u32 val;

	writel(1, priv->boot + MD_BOOT_VECTOR_EN);
	readl(priv->boot + MD_BOOT_VECTOR_EN);

	/* From here on the modem reaches the AP, but not the other way. */
	regmap_write(md->infracfg_ao, INFRA_PERI2MD_PROT_SET,
		     INFRA_PERI2MD_PROT);
	ret = regmap_read_poll_timeout(md->infracfg_ao, INFRA_PERI2MD_PROT_STA,
				       val, val & INFRA_PERI2MD_PROT, 10, 100000);
	if (ret)
		return ret;

	regmap_write(md->infracfg_ao, INFRA_MD2PERI_PROT_CLR,
		     INFRA_MD2PERI_PROT);
	ret = regmap_read_poll_timeout(md->infracfg_ao, INFRA_MD2PERI_PROT_STA,
				       val, !(val & INFRA_MD2PERI_PROT), 10,
				       100000);
	if (ret)
		return ret;

	regmap_set_bits(md->infracfg_ao, INFRA_AP2MD_DUMMY,
			INFRA_AP2MD_DUMMY_FLAG);

	return mtk_ccci_cldma_start(md);
}

const struct mtk_ccci_soc mt6765_ccci_soc = {
	.nc_smem = md6293_nc_smem,
	.num_nc_smem = ARRAY_SIZE(md6293_nc_smem),
	.c_smem = md6293_c_smem,
	.num_c_smem = ARRAY_SIZE(md6293_c_smem),
	.cache_offset = 224 * SZ_1M,
	.num_queues = 8,
	.ccif_rst = INFRA_CCIF0_RST_BIT,
	/* LTE + WCDMA + GSM */
	.rat_bitmap = BIT(5) | BIT(4) | BIT(3) | BIT(0),
	.dbm_guard = true,
	.init = mt6765_init,
	.power_on = mt6765_power_on,
	.power_off = mt6765_power_off,
	.release = mt6765_release,
};
