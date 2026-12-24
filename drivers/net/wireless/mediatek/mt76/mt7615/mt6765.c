// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Wi-Fi of the MediaTek MT6765
 *
 * The connectivity subsystem of the SoC holds a one-stream sibling of the
 * MT7663. The driver of the subsystem powers it and loads the ROM patch. Most
 * of the Wi-Fi firmware runs from the memory they share.
 */

#include <linux/dma-mapping.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/reset.h>
#include "mt7615.h"
#include "regs.h"

/* The subsystem stays on while Bluetooth is in use. */
static int mt6765_wmac_reset_dma(struct mt7615_dev *dev)
{
	mt76_set(dev, MT_PDMA_SLP_PROT, MT_PDMA_AXI_SLPPROT_ENABLE);
	if (!mt76_poll_msec(dev, MT_PDMA_SLP_PROT, MT_PDMA_AXI_SLPPROT_RDY,
			    MT_PDMA_AXI_SLPPROT_RDY, 1000)) {
		dev_err(dev->mt76.dev, "PDMA sleep protection failed\n");
		return -EIO;
	}

	mt76_wr(dev, MT_HIF_RST, 0);
	mt76_wr(dev, MT_HIF_RST, MT_HIF_DMASHDL_RST_N | MT_HIF_LOGIC_RST_N);

	mt76_clear(dev, MT_PDMA_SLP_PROT, MT_PDMA_AXI_SLPPROT_ENABLE);

	return 0;
}

int mt6765_wmac_init(struct mt7615_dev *dev)
{
	struct device *mdev = dev->mt76.dev;
	struct reserved_mem *rmem;
	struct device_node *np;

	if (!is_mt6765(&dev->mt76))
		return 0;

	np = of_parse_phandle(mdev->of_node, "memory-region", 0);
	rmem = np ? of_reserved_mem_lookup(np) : NULL;
	of_node_put(np);
	if (!rmem) {
		dev_err(mdev, "missing memory-region\n");
		return -EINVAL;
	}

	dev->emi = devm_memremap(mdev, rmem->base, rmem->size, MEMREMAP_WC);
	if (IS_ERR(dev->emi))
		return PTR_ERR(dev->emi);
	dev->emi_size = rmem->size;

	dev->reset = devm_reset_control_get_optional_exclusive(mdev, NULL);
	if (IS_ERR(dev->reset))
		return PTR_ERR(dev->reset);

	return mt6765_wmac_reset_dma(dev);
}

static int mt6765_wmac_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	void __iomem *mem_base;
	struct resource *res;
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	/* The driver of the subsystem uses the same registers. */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	mem_base = devm_ioremap(dev, res->start, resource_size(res));
	if (!mem_base)
		return -ENOMEM;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = mt7615_mmio_probe(dev, mem_base, irq, mt7663e_reg_map);
	if (ret)
		pm_runtime_put_sync(dev);

	return ret;
}

static void mt6765_wmac_remove(struct platform_device *pdev)
{
	mt7615_unregister_device(platform_get_drvdata(pdev));
	pm_runtime_put_sync(&pdev->dev);
}

/*
 * mac80211 has stopped the device; its firmware needs power to survive. The
 * firmware lets the subsystem sleep once the hardware is its own.
 */
static int mt6765_wmac_suspend(struct device *pdev)
{
	struct mt76_dev *mdev = dev_get_drvdata(pdev);
	struct mt7615_dev *dev = container_of(mdev, struct mt7615_dev, mt76);

	device_set_awake_path(pdev);

	return mt7615_mcu_set_fw_ctrl(dev);
}

static int mt6765_wmac_resume(struct device *pdev)
{
	struct mt76_dev *mdev = dev_get_drvdata(pdev);
	struct mt7615_dev *dev = container_of(mdev, struct mt7615_dev, mt76);

	return mt7615_mcu_set_drv_ctrl(dev);
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6765_wmac_pm_ops, mt6765_wmac_suspend,
				mt6765_wmac_resume);

static const struct of_device_id mt6765_wmac_of_match[] = {
	{ .compatible = "mediatek,mt6765-wifi" },
	{},
};
MODULE_DEVICE_TABLE(of, mt6765_wmac_of_match);

struct platform_driver mt6765_wmac_driver = {
	.driver = {
		.name = "mt6765-wifi",
		.of_match_table = mt6765_wmac_of_match,
		.pm = pm_sleep_ptr(&mt6765_wmac_pm_ops),
	},
	.probe = mt6765_wmac_probe,
	.remove = mt6765_wmac_remove,
};

MODULE_FIRMWARE(MT6765_FIRMWARE_N9);
