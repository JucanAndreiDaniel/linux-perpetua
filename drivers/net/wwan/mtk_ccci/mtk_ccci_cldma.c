// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek CLDMA data plane of the MD6293 modems, with the CCMNI netdevs
 *
 * CLDMA walks rings of descriptors in memory. Only IP packets use it on this
 * generation; everything else goes through CCIF.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ip.h>
#include <linux/netdevice.h>
#include <linux/platform_device.h>

#include "mtk_ccci.h"

/* Registers that keep their value while the modem sleeps */
#define AO_UL_START_BK(q)		(0x004 + (q) * 4)
#define AO_UL_START_BK_HI		0x014
#define AO_DL_CFG			0x400
#define AO_DL_CFG_EN			BIT(0)
#define AO_DL_START			0x404
#define AO_DL_START_HI			0x40c
#define AO_DL_STATUS			0x414
#define AO_DL_MTU			0x418
#define AO_DL_MASK			0x800
#define AO_DL_MASK_CLR			0x804
#define AO_DL_MASK_SET			0x808

/* Registers that do not */
#define PD_UL_START(q)			(0x000 + (q) * 4)
#define PD_UL_START_HI			0x010
#define PD_UL_STATUS			0x028
#define PD_UL_START_CMD			0x030
#define PD_UL_RESUME_CMD		0x034
#define PD_UL_STOP_CMD			0x038
#define PD_DL_START_CMD			0x404
#define PD_DL_RESUME_CMD		0x408
#define PD_DL_STOP_CMD			0x40c
#define PD_UL_INT_STATUS		0x800
#define PD_UL_INT_MASK			0x804
#define PD_UL_INT_MASK_CLR		0x808
#define PD_UL_INT_MASK_SET		0x80c
#define PD_UL_ERR_MASK_CLR0		0x820
#define PD_UL_ERR_MASK_CLR1		0x824
#define PD_DL_INT_STATUS		0x830
#define PD_UL_ERR_STATUS0		0x810
#define PD_DL_ERR_STATUS0		0x838
#define PD_DL_ERR_STATUS1		0x83c
#define PD_DL_ERR_MASK_CLR0		0x848
#define PD_DL_ERR_MASK_CLR1		0x84c
#define PD_IP_BUSY			0x860

/* One transmit queue of the four is enough. */
#define CLDMA_TXQ			0
#define CLDMA_QUEUE			BIT(CLDMA_TXQ)

#define UL_INT_DONE			BIT(0)
#define UL_INT_EMPTY			BIT(4)
#define UL_INT_ERROR			BIT(8)
#define UL_INT_ALL			(UL_INT_DONE | UL_INT_EMPTY | UL_INT_ERROR)

/* The mask has a bit for each kind of interrupt, the status a byte. */
#define DL_INT_DONE			BIT(0)
#define DL_INT_EMPTY			BIT(8)
#define DL_INT_ERROR			BIT(16)
#define DL_INT_ALL			(DL_INT_DONE | DL_INT_EMPTY | DL_INT_ERROR)
#define DL_MASK_ALL			GENMASK(2, 0)

#define CLDMA_TX_RING			256
#define CLDMA_RX_RING			256
#define CLDMA_RX_BUF			CCCI_NET_RX_BUF
#define CLDMA_NETDEVS			8

#define GPD_HWO				BIT(0)	/* the hardware owns it */
#define GPD_IOC				BIT(7)

struct cldma_tx_gpd {
	u8 flags;
	u8 reserved;
	u8 addr_hi;
	u8 netif;
	__le32 next;
	__le32 data;
	__le16 len;
	__le16 psn;
} __packed __aligned(4);

struct cldma_rx_gpd {
	u8 flags;
	u8 reserved0;
	__le16 max_len;
	__le32 next;
	__le32 data;
	__le16 len;
	u8 addr_hi;
	u8 reserved1;
} __packed __aligned(4);

/* What the modem puts before a packet */
struct lhif_header {
	__le16 pdcp_count;
	u8 flow;
	u8 netif;
} __packed;

#define LHIF_NETIF			GENMASK(4, 0)

struct cldma_buf {
	struct sk_buff *skb;
	dma_addr_t dma;
};

struct mtk_ccci_cldma {
	struct mtk_ccci *md;
	struct device *dev;
	void __iomem *ao;
	void __iomem *pd;
	int irq;
	bool started;

	struct cldma_tx_gpd *tx_ring;
	dma_addr_t tx_dma;
	struct cldma_buf tx_buf[CLDMA_TX_RING];
	unsigned int tx_head, tx_tail;
	bool tx_running;
	spinlock_t tx_lock; /* the transmit ring and started */

	struct cldma_rx_gpd *rx_ring;
	dma_addr_t rx_dma;
	struct cldma_buf rx_buf[CLDMA_RX_RING];
	unsigned int rx_next;

	struct net_device *napi_dev;
	struct napi_struct napi;
	struct net_device *netdevs[CLDMA_NETDEVS];
};

struct ccmni {
	struct mtk_ccci_cldma *cldma;
	u8 id;
};

/*
 * The set and the clear register of this mask both hold what was written to
 * them, so take a bit out of one before it goes into the other.
 */
static void cldma_dl_mask(struct mtk_ccci_cldma *cldma, u32 bits, bool mask)
{
	u32 to = mask ? AO_DL_MASK_SET : AO_DL_MASK_CLR;
	u32 from = mask ? AO_DL_MASK_CLR : AO_DL_MASK_SET;

	writel(readl(cldma->ao + from) & ~bits, cldma->ao + from);
	writel(bits, cldma->ao + to);
}

static void cldma_irqs(struct mtk_ccci_cldma *cldma, bool on)
{
	writel(UL_INT_ALL, cldma->pd + (on ? PD_UL_INT_MASK_CLR :
					     PD_UL_INT_MASK_SET));
	cldma_dl_mask(cldma, DL_MASK_ALL, !on);
	readl(cldma->pd + PD_UL_INT_MASK);
}

static unsigned int cldma_tx_free(struct mtk_ccci_cldma *cldma)
{
	return CLDMA_TX_RING - 1 - (cldma->tx_head - cldma->tx_tail);
}

static void cldma_tx_kick(struct mtk_ccci_cldma *cldma)
{
	if (!cldma->tx_running) {
		writel(CLDMA_QUEUE, cldma->pd + PD_UL_START_CMD);
		cldma->tx_running = true;
	} else if (!(readl(cldma->pd + PD_UL_STATUS) & CLDMA_QUEUE)) {
		writel(CLDMA_QUEUE, cldma->pd + PD_UL_RESUME_CMD);
	}
}

static void cldma_tx_reclaim(struct mtk_ccci_cldma *cldma)
{
	unsigned int i, id;

	guard(spinlock_bh)(&cldma->tx_lock);

	while (cldma->tx_tail != cldma->tx_head) {
		struct cldma_buf *buf;

		i = cldma->tx_tail % CLDMA_TX_RING;
		if (READ_ONCE(cldma->tx_ring[i].flags) & GPD_HWO)
			break;

		buf = &cldma->tx_buf[i];
		dma_unmap_single(cldma->dev, buf->dma, buf->skb->len,
				 DMA_TO_DEVICE);
		dev_consume_skb_any(buf->skb);
		buf->skb = NULL;
		cldma->tx_tail++;
	}

	/* It stops at a descriptor that was not ready yet. */
	if (cldma->tx_tail != cldma->tx_head)
		cldma_tx_kick(cldma);

	if (cldma_tx_free(cldma) < CLDMA_TX_RING / 4)
		return;

	for (id = 0; id < CLDMA_NETDEVS; id++)
		if (netif_queue_stopped(cldma->netdevs[id]) &&
		    netif_running(cldma->netdevs[id]))
			netif_wake_queue(cldma->netdevs[id]);
}

static int cldma_rx_refill(struct mtk_ccci_cldma *cldma, unsigned int i,
			   gfp_t gfp)
{
	struct cldma_rx_gpd *gpd = &cldma->rx_ring[i];
	struct sk_buff *skb;
	dma_addr_t dma;

	skb = __netdev_alloc_skb(cldma->napi_dev, CLDMA_RX_BUF, gfp);
	if (!skb)
		return -ENOMEM;

	dma = dma_map_single(cldma->dev, skb->data, CLDMA_RX_BUF,
			     DMA_FROM_DEVICE);
	if (dma_mapping_error(cldma->dev, dma)) {
		dev_kfree_skb_any(skb);
		return -ENOMEM;
	}

	cldma->rx_buf[i].skb = skb;
	cldma->rx_buf[i].dma = dma;
	gpd->data = cpu_to_le32(dma);
	gpd->len = 0;
	dma_wmb();
	WRITE_ONCE(gpd->flags, GPD_IOC | GPD_HWO);

	return 0;
}

static void cldma_rx_packet(struct mtk_ccci_cldma *cldma, struct sk_buff *skb)
{
	const struct lhif_header *hdr = (const void *)skb->data;
	struct net_device *ndev;
	unsigned int id;

	if (skb->len <= sizeof(*hdr))
		goto drop;

	id = FIELD_GET(LHIF_NETIF, hdr->netif);
	if (id >= CLDMA_NETDEVS)
		goto drop;
	ndev = cldma->netdevs[id];
	skb_pull(skb, sizeof(*hdr));

	switch (skb->data[0] >> 4) {
	case 4:
		skb->protocol = htons(ETH_P_IP);
		break;
	case 6:
		skb->protocol = htons(ETH_P_IPV6);
		break;
	default:
		ndev->stats.rx_errors++;
		goto drop;
	}

	skb->dev = ndev;
	skb_reset_mac_header(skb);
	skb_reset_network_header(skb);
	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += skb->len;
	napi_gro_receive(&cldma->napi, skb);
	pm_wakeup_event(cldma->dev, MD_WAKE_MS);
	return;

drop:
	dev_kfree_skb_any(skb);
}

static int cldma_poll(struct napi_struct *napi, int budget)
{
	struct mtk_ccci_cldma *cldma = container_of(napi, struct mtk_ccci_cldma,
						    napi);
	int done = 0;

	cldma_tx_reclaim(cldma);

	while (done < budget) {
		unsigned int i = cldma->rx_next;
		struct cldma_rx_gpd *gpd = &cldma->rx_ring[i];
		struct cldma_buf buf = cldma->rx_buf[i];
		unsigned int len;

		if (READ_ONCE(gpd->flags) & GPD_HWO)
			break;
		dma_rmb();
		len = min_t(unsigned int, le16_to_cpu(gpd->len), CLDMA_RX_BUF);

		/* Without a new buffer the old one goes around again. */
		if (cldma_rx_refill(cldma, i, GFP_ATOMIC)) {
			gpd->len = 0;
			dma_wmb();
			WRITE_ONCE(gpd->flags, GPD_IOC | GPD_HWO);
		} else {
			dma_unmap_single(cldma->dev, buf.dma, CLDMA_RX_BUF,
					 DMA_FROM_DEVICE);
			skb_put(buf.skb, len);
			cldma_rx_packet(cldma, buf.skb);
		}

		cldma->rx_next = (i + 1) % CLDMA_RX_RING;
		done++;
	}

	if (!(readl(cldma->ao + AO_DL_STATUS) & CLDMA_QUEUE))
		writel(CLDMA_QUEUE, cldma->pd + PD_DL_RESUME_CMD);

	/* The modem cannot sleep while this is set. */
	writel(readl(cldma->pd + PD_IP_BUSY), cldma->pd + PD_IP_BUSY);

	if (done < budget && napi_complete_done(napi, done))
		cldma_irqs(cldma, true);

	return done;
}

static irqreturn_t cldma_irq(int irq, void *data)
{
	struct mtk_ccci_cldma *cldma = data;
	u32 ul = readl(cldma->pd + PD_UL_INT_STATUS) & UL_INT_ALL;
	u32 dl = readl(cldma->pd + PD_DL_INT_STATUS) & DL_INT_ALL;

	if (!ul && !dl)
		return IRQ_NONE;

	if ((ul & UL_INT_ERROR) || (dl & DL_INT_ERROR))
		dev_err_ratelimited(cldma->dev,
				    "CLDMA error: tx %#x %#x, rx %#x %#x %#x\n",
				    ul, readl(cldma->pd + PD_UL_ERR_STATUS0), dl,
				    readl(cldma->pd + PD_DL_ERR_STATUS0),
				    readl(cldma->pd + PD_DL_ERR_STATUS1));

	cldma_irqs(cldma, false);
	writel(ul, cldma->pd + PD_UL_INT_STATUS);
	writel(dl, cldma->pd + PD_DL_INT_STATUS);
	napi_schedule(&cldma->napi);

	return IRQ_HANDLED;
}

static netdev_tx_t ccmni_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct ccmni *ccmni = netdev_priv(ndev);
	struct mtk_ccci_cldma *cldma = ccmni->cldma;
	struct cldma_tx_gpd *gpd;
	dma_addr_t dma;
	unsigned int i;

	if (skb_linearize(skb))
		goto drop;

	spin_lock_bh(&cldma->tx_lock);

	if (!cldma->started)
		goto unlock;

	if (!cldma_tx_free(cldma)) {
		netif_stop_queue(ndev);
		spin_unlock_bh(&cldma->tx_lock);
		return NETDEV_TX_BUSY;
	}

	dma = dma_map_single(cldma->dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(cldma->dev, dma))
		goto unlock;

	i = cldma->tx_head % CLDMA_TX_RING;
	cldma->tx_buf[i].skb = skb;
	cldma->tx_buf[i].dma = dma;
	gpd = &cldma->tx_ring[i];
	gpd->data = cpu_to_le32(dma);
	gpd->len = cpu_to_le16(skb->len);
	gpd->netif = ccmni->id;
	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += skb->len;
	dma_wmb();
	WRITE_ONCE(gpd->flags, GPD_IOC | GPD_HWO);
	cldma->tx_head++;
	cldma_tx_kick(cldma);

	if (!cldma_tx_free(cldma))
		netif_stop_queue(ndev);

	spin_unlock_bh(&cldma->tx_lock);
	return NETDEV_TX_OK;

unlock:
	spin_unlock_bh(&cldma->tx_lock);
drop:
	ndev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops ccmni_netdev_ops = {
	.ndo_start_xmit = ccmni_xmit,
};

static void ccmni_setup(struct net_device *ndev)
{
	ndev->netdev_ops = &ccmni_netdev_ops;
	ndev->type = ARPHRD_NONE;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->mtu = ETH_DATA_LEN;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = CLDMA_RX_BUF - sizeof(struct lhif_header);
	ndev->tx_queue_len = 1000;
}

static void cldma_free_buffers(struct mtk_ccci_cldma *cldma)
{
	struct cldma_buf *buf;
	int i;

	for (i = 0; i < CLDMA_RX_RING; i++) {
		buf = &cldma->rx_buf[i];
		if (!buf->skb)
			continue;
		dma_unmap_single(cldma->dev, buf->dma, CLDMA_RX_BUF,
				 DMA_FROM_DEVICE);
		dev_kfree_skb_any(buf->skb);
		buf->skb = NULL;
	}

	for (i = 0; i < CLDMA_TX_RING; i++) {
		buf = &cldma->tx_buf[i];
		if (!buf->skb)
			continue;
		dma_unmap_single(cldma->dev, buf->dma, buf->skb->len,
				 DMA_TO_DEVICE);
		dev_kfree_skb_any(buf->skb);
		buf->skb = NULL;
	}
}

/* Call once the modem runs, after a reset of the block. */
int mtk_ccci_cldma_start(struct mtk_ccci *md)
{
	struct mtk_ccci_cldma *cldma = md->cldma;
	int i, ret;

	memset(cldma->tx_ring, 0, CLDMA_TX_RING * sizeof(*cldma->tx_ring));
	memset(cldma->rx_ring, 0, CLDMA_RX_RING * sizeof(*cldma->rx_ring));
	for (i = 0; i < CLDMA_TX_RING; i++)
		cldma->tx_ring[i].next =
			cpu_to_le32(cldma->tx_dma + (i + 1) % CLDMA_TX_RING *
				    sizeof(*cldma->tx_ring));
	for (i = 0; i < CLDMA_RX_RING; i++) {
		cldma->rx_ring[i].next =
			cpu_to_le32(cldma->rx_dma + (i + 1) % CLDMA_RX_RING *
				    sizeof(*cldma->rx_ring));
		cldma->rx_ring[i].max_len = cpu_to_le16(CLDMA_RX_BUF);
		ret = cldma_rx_refill(cldma, i, GFP_KERNEL);
		if (ret) {
			cldma_free_buffers(cldma);
			return ret;
		}
	}
	cldma->tx_head = 0;
	cldma->tx_tail = 0;
	cldma->rx_next = 0;
	cldma->tx_running = false;

	writel(CLDMA_RX_BUF, cldma->ao + AO_DL_MTU);
	writel(readl(cldma->ao + AO_DL_CFG) | AO_DL_CFG_EN,
	       cldma->ao + AO_DL_CFG);

	for (i = 0; i < 4; i++) {
		writel(cldma->tx_dma, cldma->pd + PD_UL_START(i));
		writel(cldma->tx_dma, cldma->ao + AO_UL_START_BK(i));
	}
	writel(0, cldma->pd + PD_UL_START_HI);
	writel(0, cldma->ao + AO_UL_START_BK_HI);
	writel(cldma->rx_dma, cldma->ao + AO_DL_START);
	writel(0, cldma->ao + AO_DL_START_HI);
	wmb(); /* the rings must be complete */
	writel(CLDMA_QUEUE, cldma->pd + PD_DL_START_CMD);
	readl(cldma->pd + PD_DL_START_CMD);

	writel(~0, cldma->pd + PD_UL_ERR_MASK_CLR0);
	writel(~0, cldma->pd + PD_UL_ERR_MASK_CLR1);
	writel(~0, cldma->pd + PD_DL_ERR_MASK_CLR0);
	writel(~0, cldma->pd + PD_DL_ERR_MASK_CLR1);

	napi_enable(&cldma->napi);
	enable_irq(cldma->irq);
	cldma_irqs(cldma, true);

	scoped_guard(spinlock_bh, &cldma->tx_lock)
		cldma->started = true;
	for (i = 0; i < CLDMA_NETDEVS; i++) {
		netif_carrier_on(cldma->netdevs[i]);
		if (netif_running(cldma->netdevs[i]))
			netif_wake_queue(cldma->netdevs[i]);
	}

	return 0;
}

void mtk_ccci_cldma_stop(struct mtk_ccci *md)
{
	struct mtk_ccci_cldma *cldma = md->cldma;
	int i;

	if (!cldma || !cldma->started)
		return;

	for (i = 0; i < CLDMA_NETDEVS; i++)
		netif_carrier_off(cldma->netdevs[i]);
	scoped_guard(spinlock_bh, &cldma->tx_lock)
		cldma->started = false;

	writel(CLDMA_QUEUE, cldma->pd + PD_UL_STOP_CMD);
	writel(CLDMA_QUEUE, cldma->pd + PD_DL_STOP_CMD);
	disable_irq(cldma->irq);
	napi_disable(&cldma->napi);
	cldma_irqs(cldma, false);
	writel(~0, cldma->pd + PD_UL_INT_STATUS);
	writel(~0, cldma->pd + PD_DL_INT_STATUS);
	/* A transfer in flight ends before its buffer goes away. */
	usleep_range(1000, 2000);
	cldma_free_buffers(cldma);
}

static void cldma_cleanup(void *data)
{
	struct mtk_ccci_cldma *cldma = data;
	int i;

	for (i = 0; i < CLDMA_NETDEVS; i++) {
		if (!cldma->netdevs[i])
			break;
		unregister_netdev(cldma->netdevs[i]);
		free_netdev(cldma->netdevs[i]);
	}
	netif_napi_del(&cldma->napi);
	free_netdev(cldma->napi_dev);
}

int mtk_ccci_cldma_init(struct mtk_ccci *md)
{
	struct platform_device *pdev = to_platform_device(md->dev);
	struct device *dev = md->dev;
	struct mtk_ccci_cldma *cldma;
	int i, ret;

	/* The descriptors have room for more, but the rings are simpler. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	cldma = devm_kzalloc(dev, sizeof(*cldma), GFP_KERNEL);
	if (!cldma)
		return -ENOMEM;

	cldma->md = md;
	cldma->dev = dev;
	spin_lock_init(&cldma->tx_lock);

	cldma->ao = devm_platform_ioremap_resource_byname(pdev, "cldma_ao");
	if (IS_ERR(cldma->ao))
		return PTR_ERR(cldma->ao);
	cldma->pd = devm_platform_ioremap_resource_byname(pdev, "cldma_pd");
	if (IS_ERR(cldma->pd))
		return PTR_ERR(cldma->pd);

	cldma->tx_ring = dmam_alloc_coherent(dev, CLDMA_TX_RING *
					     sizeof(*cldma->tx_ring),
					     &cldma->tx_dma, GFP_KERNEL);
	cldma->rx_ring = dmam_alloc_coherent(dev, CLDMA_RX_RING *
					     sizeof(*cldma->rx_ring),
					     &cldma->rx_dma, GFP_KERNEL);
	if (!cldma->tx_ring || !cldma->rx_ring)
		return -ENOMEM;

	cldma->napi_dev = alloc_netdev_dummy(0);
	if (!cldma->napi_dev)
		return -ENOMEM;
	netif_napi_add(cldma->napi_dev, &cldma->napi, cldma_poll);
	ret = devm_add_action_or_reset(dev, cldma_cleanup, cldma);
	if (ret)
		return ret;

	for (i = 0; i < CLDMA_NETDEVS; i++) {
		struct net_device *ndev;
		struct ccmni *ccmni;

		ndev = alloc_netdev(sizeof(*ccmni), "ccmni%d", NET_NAME_ENUM,
				    ccmni_setup);
		if (!ndev)
			return -ENOMEM;
		SET_NETDEV_DEV(ndev, dev);
		ccmni = netdev_priv(ndev);
		ccmni->cldma = cldma;
		ccmni->id = i;
		netif_carrier_off(ndev);
		ret = register_netdev(ndev);
		if (ret) {
			free_netdev(ndev);
			return ret;
		}
		cldma->netdevs[i] = ndev;
	}

	cldma->irq = platform_get_irq_byname(pdev, "cldma");
	if (cldma->irq < 0)
		return cldma->irq;
	ret = devm_request_irq(dev, cldma->irq, cldma_irq, IRQF_NO_AUTOEN,
			       "ccci-cldma", cldma);
	if (ret)
		return ret;

	md->cldma = cldma;
	md->data_irq = cldma->irq;

	return 0;
}
