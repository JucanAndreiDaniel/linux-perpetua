// SPDX-License-Identifier: GPL-2.0-only
/*
 * Voice packets (SCO) of the MediaTek MT6765 connectivity subsystem
 *
 * The firmware takes voice packets over HCI but doesn't send them, and never
 * delivers received ones. The host has to exchange them with the baseband
 * through its memory instead, at an interrupt every 22.5 ms. The packets are as
 * on the air: frames of the codec in the headset, or CVSD bits, which the
 * baseband neither codes nor decodes.
 *
 * The Bluetooth core gets to see ordinary voice packets. One link at a time.
 *
 * Based on the driver for the MT6785 in https://github.com/masterxq/linux.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btmt6765.h"

/* Registers of the subsystem */
#define PKV_RX_ADDR		0x50140
#define PKV_TX_ADDR		0x50144
#define PKV_ADDR		GENMASK(15, 0)
#define PKV_ADDR_ASLEEP		0xdeadfeed
#define PKV_CTRL		0x50148
#define PKV_CTRL_VALID		GENMASK(17, 0)
#define PKV_CTRL_TYPE		GENMASK(20, 18)
#define PKV_CTRL_EVENTS		GENMASK(24, 21)
#define PKV_CTRL_IRQ		BIT(31)
#define BT_SRAM			0x80000
#define BT_SRAM_SIZE		0x10000

#define INFRA_MISC		0xf00
#define INFRA_MISC_SCO_MASK	BIT(11)

#define AIR_MODE_CVSD		0x02
#define AIR_MODE_TRANSPARENT	0x03

/* In bytes: the voice data of an interrupt, of a packet for the core, and queued */
#define SCO_PERIOD		180
#define SCO_HCI_MAX		120
#define SCO_TX_MAX		(4 * SCO_PERIOD)

/* Packets by type: their length, and how many come at a time */
static const struct {
	u8 len, num;
} sco_types[] = {
	{ 30, 6 }, { 60, 3 }, { 90, 2 }, { 120, 1 }, { 10, 18 }, { 20, 9 },
};

/* A frame of silence for mSBC, between its header and a byte of padding */
static const u8 msbc_silence[57] = {
	0xad, 0x00, 0x00, 0xc5, 0x00, 0x00, 0x00, 0x00, 0x77, 0x6d,
	0xb6, 0xdd, 0xdb, 0x6d, 0xb7, 0x76, 0xdb, 0x6d, 0xdd, 0xb6,
	0xdb, 0x77, 0x6d, 0xb6, 0xdd, 0xdb, 0x6d, 0xb7, 0x76, 0xdb,
	0x6d, 0xdd, 0xb6, 0xdb, 0x77, 0x6d, 0xb6, 0xdd, 0xdb, 0x6d,
	0xb7, 0x76, 0xdb, 0x6d, 0xdd, 0xb6, 0xdb, 0x77, 0x6d, 0xb6,
	0xdd, 0xdb, 0x6d, 0xb7, 0x76, 0xdb, 0x6c,
};

static const u8 msbc_sequence[] = { 0x08, 0x38, 0xc8, 0xf8 };

struct btmt6765_sco {
	struct hci_dev *hdev;
	void __iomem *base;
	struct regmap *infracfg;
	int irq;

	/* Switches the interrupt after the link */
	struct work_struct work;
	struct mutex irq_lock;
	bool irq_on;

	/* Protects the link and what is to be sent on it */
	spinlock_t lock;
	bool active;
	u16 handle;
	u8 air_mode;
	unsigned int links;
	unsigned int silence;
	u8 tx[SCO_TX_MAX];
	unsigned int tx_len;
	struct cvsd_encoder enc;

	/* Only for the interrupt */
	struct cvsd_decoder dec;
	unsigned int dec_link;
};

/* Packets start at multiples of 4. */
static unsigned int sco_stride(unsigned int len)
{
	return round_up(len, 4);
}

static void __iomem *sco_buffer(struct btmt6765_sco *sco, u32 reg,
				unsigned int size)
{
	u32 addr = readl(sco->base + reg);

	if (addr == PKV_ADDR_ASLEEP || (addr & PKV_ADDR) + size > BT_SRAM_SIZE)
		return NULL;

	return sco->base + BT_SRAM + (addr & PKV_ADDR);
}

/* The memory takes accesses of 16 bits only. */
static void sco_copy_from(u8 *to, void __iomem *from, unsigned int len)
{
	unsigned int i;

	for (i = 0; i < len; i += 2)
		put_unaligned(__raw_readw(from + i), (u16 *)(to + i));
}

static void sco_copy_to(void __iomem *to, const u8 *from, unsigned int len)
{
	unsigned int i;

	for (i = 0; i < len; i += 2)
		__raw_writew(get_unaligned((const u16 *)(from + i)), to + i);
}

static void sco_ack(struct btmt6765_sco *sco)
{
	u32 ctrl = readl(sco->base + PKV_CTRL);

	writel(ctrl & ~(PKV_CTRL_EVENTS | PKV_CTRL_IRQ), sco->base + PKV_CTRL);
}

static void sco_deliver(struct btmt6765_sco *sco, u16 handle, bool valid,
			const void *data, unsigned int len)
{
	struct hci_sco_hdr *hdr;
	struct sk_buff *skb;

	skb = bt_skb_alloc(HCI_SCO_HDR_SIZE + len, GFP_KERNEL);
	if (!skb)
		return;

	hci_skb_pkt_type(skb) = HCI_SCODATA_PKT;
	hdr = skb_put(skb, HCI_SCO_HDR_SIZE);
	/* The status above the handle: 2 is no data received */
	hdr->handle = cpu_to_le16(handle | (valid ? 0 : 2) << 12);
	hdr->dlen = len;
	skb_put_data(skb, data, len);
	sco->hdev->stat.byte_rx += skb->len;
	hci_recv_frame(sco->hdev, skb);
}

static void sco_receive(struct btmt6765_sco *sco, u16 handle, u8 air_mode,
			u8 *data, unsigned int len, bool valid)
{
	s16 pcm[SCO_HCI_MAX];
	unsigned int samples;

	if (!valid)
		sco->hdev->stat.err_rx++;

	if (air_mode == AIR_MODE_TRANSPARENT) {
		sco_deliver(sco, handle, valid, data, len);
		return;
	}

	/* Alternating bits let the decoder fall silent. */
	if (!valid)
		memset(data, 0x55, len);
	cvsd_decode(&sco->dec, data, len, pcm);

	samples = len * sizeof(*pcm) > SCO_HCI_MAX ? len / 2 : len;
	sco_deliver(sco, handle, valid, pcm, samples * sizeof(*pcm));
	if (samples < len)
		sco_deliver(sco, handle, valid, pcm + samples,
			    samples * sizeof(*pcm));
}

/* Fill a packet with what is queued, or with silence. The caller holds the lock. */
static void sco_next_packet(struct btmt6765_sco *sco, u8 *data, unsigned int len)
{
	static const s16 zero[SCO_HCI_MAX];

	if (sco->tx_len >= len) {
		memcpy(data, sco->tx, len);
		sco->tx_len -= len;
		memmove(sco->tx, sco->tx + len, sco->tx_len);
		return;
	}

	if (sco->air_mode == AIR_MODE_CVSD) {
		cvsd_encode(&sco->enc, zero, len, data);
		return;
	}

	memset(data, 0, len);
	if (len >= 2 + sizeof(msbc_silence)) {
		data[0] = 0x01;
		data[1] = msbc_sequence[sco->silence++ % ARRAY_SIZE(msbc_sequence)];
		memcpy(data + 2, msbc_silence, sizeof(msbc_silence));
	}
}

static irqreturn_t btmt6765_sco_irq(int irq, void *data)
{
	struct btmt6765_sco *sco = data;
	unsigned int type, len, num, stride, link, i;
	void __iomem *rx_buf, *tx_buf;
	u8 rx[SCO_PERIOD], tx[SCO_PERIOD];
	u8 air_mode;
	u16 handle;
	u32 ctrl;

	ctrl = readl(sco->base + PKV_CTRL);
	type = FIELD_GET(PKV_CTRL_TYPE, ctrl);
	if (!(ctrl & PKV_CTRL_IRQ) || type >= ARRAY_SIZE(sco_types))
		goto ack;

	len = sco_types[type].len;
	num = sco_types[type].num;
	stride = sco_stride(len);
	rx_buf = sco_buffer(sco, PKV_RX_ADDR, stride * num);
	tx_buf = sco_buffer(sco, PKV_TX_ADDR, stride * num);
	if (!rx_buf || !tx_buf)
		goto ack;

	scoped_guard(spinlock, &sco->lock) {
		if (!sco->active)
			goto ack;
		handle = sco->handle;
		air_mode = sco->air_mode;
		link = sco->links;
		for (i = 0; i < num; i++)
			sco_next_packet(sco, tx + i * len, len);
	}

	for (i = 0; i < num; i++) {
		sco_copy_from(rx + i * len, rx_buf + i * stride, len);
		sco_copy_to(tx_buf + i * stride, tx + i * len, len);
	}
	sco_ack(sco);

	/* The core forgets a link before the controller says that it ended. */
	if (!hci_conn_hash_lookup_handle(sco->hdev, handle))
		return IRQ_HANDLED;

	if (link != sco->dec_link) {
		cvsd_decoder_init(&sco->dec);
		sco->dec_link = link;
	}
	for (i = 0; i < num; i++)
		sco_receive(sco, handle, air_mode, rx + i * len, len,
			    FIELD_GET(PKV_CTRL_VALID, ctrl) & BIT(i));

	return IRQ_HANDLED;

ack:
	sco_ack(sco);
	return IRQ_HANDLED;
}

/* Return: false for a packet that is not for the link, and still the caller's */
bool btmt6765_sco_send(struct btmt6765_sco *sco, struct sk_buff *skb)
{
	s16 pcm[SCO_HCI_MAX / 2];
	const u8 *data;
	unsigned int len, n;

	if (!sco || skb->len < HCI_SCO_HDR_SIZE)
		return false;

	data = skb->data + HCI_SCO_HDR_SIZE;
	len = min(hci_sco_hdr(skb)->dlen, skb->len - HCI_SCO_HDR_SIZE);

	scoped_guard(spinlock, &sco->lock) {
		if (!sco->active ||
		    hci_handle(le16_to_cpu(hci_sco_hdr(skb)->handle)) != sco->handle)
			return false;

		if (sco->air_mode == AIR_MODE_CVSD) {
			/* A sample of 16 bits becomes 8 bits. */
			for (; len >= sizeof(*pcm); len -= n * sizeof(*pcm)) {
				n = min(len / sizeof(*pcm), ARRAY_SIZE(pcm));
				if (sco->tx_len + n > SCO_TX_MAX) {
					sco->hdev->stat.err_tx++;
					break;
				}
				memcpy(pcm, data, n * sizeof(*pcm));
				cvsd_encode(&sco->enc, pcm, n, sco->tx + sco->tx_len);
				sco->tx_len += n;
				data += n * sizeof(*pcm);
			}
		} else if (sco->tx_len + len <= SCO_TX_MAX) {
			memcpy(sco->tx + sco->tx_len, data, len);
			sco->tx_len += len;
		} else {
			sco->hdev->stat.err_tx++;
		}
	}

	sco->hdev->stat.byte_tx += skb->len;
	kfree_skb(skb);

	return true;
}

static void sco_switch_irq(struct btmt6765_sco *sco, bool on)
{
	guard(mutex)(&sco->irq_lock);

	if (on == sco->irq_on)
		return;
	sco->irq_on = on;

	if (on) {
		sco_ack(sco);
		regmap_clear_bits(sco->infracfg, INFRA_MISC, INFRA_MISC_SCO_MASK);
		enable_irq(sco->irq);
	} else {
		regmap_set_bits(sco->infracfg, INFRA_MISC, INFRA_MISC_SCO_MASK);
		disable_irq(sco->irq);
	}
}

static void btmt6765_sco_work(struct work_struct *work)
{
	struct btmt6765_sco *sco = container_of(work, struct btmt6765_sco, work);
	bool on;

	scoped_guard(spinlock, &sco->lock)
		on = sco->active;
	sco_switch_irq(sco, on);
}

static void sco_link_up(struct btmt6765_sco *sco, __le16 handle, u8 air_mode)
{
	if (air_mode != AIR_MODE_CVSD && air_mode != AIR_MODE_TRANSPARENT) {
		bt_dev_warn(sco->hdev, "no voice in air mode %u", air_mode);
		return;
	}

	scoped_guard(spinlock, &sco->lock) {
		if (sco->active) {
			bt_dev_warn(sco->hdev, "no voice on a second link");
			return;
		}
		sco->active = true;
		sco->handle = hci_handle(le16_to_cpu(handle));
		sco->air_mode = air_mode;
		sco->links++;
		sco->silence = 0;
		sco->tx_len = 0;
		cvsd_encoder_init(&sco->enc);
	}
	schedule_work(&sco->work);
}

static void sco_link_down(struct btmt6765_sco *sco)
{
	scoped_guard(spinlock, &sco->lock)
		sco->active = false;
	schedule_work(&sco->work);
}

/* Look at the events for the core: which link carries voice? */
void btmt6765_sco_event(struct btmt6765_sco *sco, const struct sk_buff *skb)
{
	const struct hci_event_hdr *hdr = (const void *)skb->data;
	const void *data = skb->data + HCI_EVENT_HDR_SIZE;
	const struct hci_ev_sync_conn_complete *sync = data;
	const struct hci_ev_disconn_complete *disconn = data;
	const struct hci_ev_conn_complete *conn = data;
	const struct hci_ev_cmd_complete *cmd = data;

	if (!sco || skb->len < HCI_EVENT_HDR_SIZE ||
	    skb->len < HCI_EVENT_HDR_SIZE + hdr->plen)
		return;

	switch (hdr->evt) {
	case HCI_EV_SYNC_CONN_COMPLETE:
		if (hdr->plen >= sizeof(*sync) && !sync->status)
			sco_link_up(sco, sync->handle, sync->air_mode);
		break;
	case HCI_EV_CONN_COMPLETE:
		if (hdr->plen >= sizeof(*conn) && !conn->status &&
		    conn->link_type == SCO_LINK)
			sco_link_up(sco, conn->handle, AIR_MODE_CVSD);
		break;
	case HCI_EV_DISCONN_COMPLETE:
		if (hdr->plen >= sizeof(*disconn) && !disconn->status &&
		    hci_handle(le16_to_cpu(disconn->handle)) == sco->handle)
			sco_link_down(sco);
		break;
	case HCI_EV_CMD_COMPLETE:
		/* All links are gone, without an event for each. */
		if (hdr->plen >= sizeof(*cmd) &&
		    le16_to_cpu(cmd->opcode) == HCI_OP_RESET)
			sco_link_down(sco);
		break;
	}
}

/* Before the subsystem loses its power */
void btmt6765_sco_stop(struct btmt6765_sco *sco)
{
	if (!sco)
		return;

	scoped_guard(spinlock, &sco->lock)
		sco->active = false;
	cancel_work_sync(&sco->work);
	sco_switch_irq(sco, false);
}

/* Return: NULL without an interrupt in the device tree, there is no voice then */
struct btmt6765_sco *btmt6765_sco_init(struct device *dev, struct hci_dev *hdev,
				       void __iomem *base,
				       struct regmap *infracfg)
{
	struct btmt6765_sco *sco;
	int ret;

	if (!of_property_present(dev->of_node, "interrupts"))
		return NULL;

	sco = devm_kzalloc(dev, sizeof(*sco), GFP_KERNEL);
	if (!sco)
		return ERR_PTR(-ENOMEM);

	sco->hdev = hdev;
	sco->base = base;
	sco->infracfg = infracfg;
	spin_lock_init(&sco->lock);
	INIT_WORK(&sco->work, btmt6765_sco_work);
	ret = devm_mutex_init(dev, &sco->irq_lock);
	if (ret)
		return ERR_PTR(ret);

	sco->irq = of_irq_get(dev->of_node, 0);
	if (sco->irq <= 0)
		return ERR_PTR(sco->irq ?: -ENXIO);

	ret = regmap_set_bits(infracfg, INFRA_MISC, INFRA_MISC_SCO_MASK);
	if (ret)
		return ERR_PTR(ret);

	ret = devm_request_threaded_irq(dev, sco->irq, NULL, btmt6765_sco_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"btmt6765-sco", sco);

	return ret ? ERR_PTR(ret) : sco;
}
