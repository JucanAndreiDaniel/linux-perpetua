// SPDX-License-Identifier: GPL-2.0-only
/*
 * Connectivity subsystem of the MediaTek MT6765
 *
 * The subsystem has a processor of its own, which runs from memory shared
 * with it and serves all radios. The driver powers it up and loads its
 * firmware. BTIF, a serial port, then carries packets of the STP link layer:
 * the commands to the processor (WMT), Bluetooth and GNSS. Voice packets have
 * a path of their own, see btmt6765_sco.c.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gnss.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/reset-controller.h>
#include <linux/serdev.h>
#include <linux/skbuff.h>
#include <linux/suspend.h>
#include <linux/unaligned.h>
#include <linux/usb.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btmt6765.h"
#include "btmtk.h"
#include "hci_uart.h"

#define FIRMWARE_PATCH		"mediatek/mt6765/soc1_0_patch_mcu_1_1_hdr.bin"
#define FIRMWARE_BT		"mediatek/mt6765/soc1_0_ram_bt_1_1_hdr.bin"
#define FIRMWARE_MCU		"mediatek/mt6765/soc1_0_ram_mcu_1_1_hdr.bin"
#define FIRMWARE_WIFI		"mediatek/mt6765/soc1_0_ram_wifi_1_1_hdr.bin"

/* Registers of the subsystem */
#define CONN_MCU_ROM_DELSEL	0x02114
#define CONN_MCU_ROM_DELSEL_VAL	0x17
#define CONN_MCU_SW_IRQ		0x02150
#define CONN_MCU_SW_IRQ_EMI	(BIT(0) | BIT(15) | BIT(21))
#define CONN_MCU_STATE		0x02600
#define CONN_MCU_STATE_READY	0x1d1e
#define CONN_MCU_PC		0x07104
#define CONN_IP_VERSION		0xb1010
#define CONN_IP_VERSION_MT6765	0x10020300
#define CONN_COCLOCK_ACK	0xc1204
#define CONN_COCLOCK_ACK_EN	BIT(0)

/* Where the subsystem sees the shared memory, in INFRACFG */
#define INFRA_CONN_EMI_MAP	0x380
#define INFRA_CONN_EMI_MAP_MASK	GENMASK(11, 0)
#define INFRA_CONN_PERI_MAP	0x388
#define INFRA_CONN_PERI_MASK	GENMASK(27, 16)

/* BTIF has more registers than an 8250. */
#define BTIF_MODE		0x0c
#define BTIF_MODE_NORMAL	0
#define BTIF_WAKE		0x64

/* STP */
#define STP_HEADER		0x80
#define STP_TYPE		GENMASK(7, 4)
#define STP_LEN_HI		GENMASK(3, 0)
#define STP_TYPE_BT		0
#define STP_TYPE_GNSS		2
#define STP_TYPE_WMT		4
#define STP_HEADER_SIZE		4
#define STP_CRC_SIZE		2
#define STP_MAX_PAYLOAD		4095
#define STP_TIMEOUT		msecs_to_jiffies(3000)

/* WMT */
#define WMT_MAX_EVENT		64
#define WMT_PATCH_HEADER	30
#define WMT_RAM_HEADER		48
#define WMT_RAM_ADDR		24
#define WMT_RAM_ADDR_MASK	0x00ffff00
#define WMT_PATCH_ADDR_MASK	0xffffff00
#define WMT_PDA_HEADER		12

/* A restart takes the radios away for seconds. */
#define RESTART_INTERVAL	(60 * HZ)
#define RESTART_FORGET		(3600 * HZ)

struct btmt6765 {
	struct serdev_device *serdev;
	struct device *dev;
	struct hci_uart hu;
	struct hci_dev *hdev;
	struct btmt6765_sco *sco;

	void __iomem *base;
	void __iomem *btif;
	struct regmap *infracfg;
	struct reset_control *mcu_reset;
	struct regulator_bulk_data supplies[4];
	struct pinctrl_state *pins_on, *pins_off;
	struct pinctrl *pinctrl;
	struct reserved_mem *emi;

	/* Bluetooth and Wi-Fi share the processor. */
	struct mutex power_lock;
	unsigned int users;
	bool up;
	struct generic_pm_domain wifi_pd;
	struct device *wifi;

	/* The way back when the processor or a part of its firmware hangs */
	struct reset_controller_dev rcdev;
	struct delayed_work restart_work;
	unsigned long restart_time;
	unsigned int restarts;
	bool bt_on;

	/* What to start again, after a hang or system sleep */
	struct notifier_block pm_nb;
	struct device *stopped_wifi;
	bool stopped;
	bool stopped_bt;
	bool stopped_gnss;

	struct gnss_device *gnss;
	bool gnss_registered;
	struct regulator *lna;
	/* Protects gnss_open, for the receive path */
	spinlock_t gnss_lock;
	bool gnss_open;

	/* Sending, one packet at a time */
	struct mutex tx_lock;
	struct work_struct tx_work;
	struct sk_buff_head txq;
	u8 *tx_buf;

	/* Receiving */
	u8 rx_buf[STP_HEADER_SIZE + STP_MAX_PAYLOAD + STP_CRC_SIZE];
	unsigned int rx_len;
	struct sk_buff *rx_skb;

	u8 evt[WMT_MAX_EVENT];
	unsigned int evt_len;
	struct completion evt_done;
	struct mutex wmt_lock;
	bool asleep;
};

/* The processor sleeps when it has nothing to do. */
static void btmt6765_wake(struct btmt6765 *bdev)
{
	writel(0, bdev->btif + BTIF_WAKE);
	udelay(64);
	writel(1, bdev->btif + BTIF_WAKE);
}

/* Send one STP packet. The caller holds the lock. */
static int btmt6765_stp_send(struct btmt6765 *bdev, u8 type, const void *data,
			     size_t len)
{
	u8 *p = bdev->tx_buf;
	int ret;

	if (len > STP_MAX_PAYLOAD)
		return -EMSGSIZE;

	/* The firmware does not use sequence numbers and checksums here. */
	p[0] = STP_HEADER;
	p[1] = FIELD_PREP(STP_TYPE, type) | FIELD_PREP(STP_LEN_HI, len >> 8);
	p[2] = len;
	p[3] = 0;
	memcpy(p + STP_HEADER_SIZE, data, len);
	put_unaligned_le16(0, p + STP_HEADER_SIZE + len);
	len += STP_HEADER_SIZE + STP_CRC_SIZE;

	/* A wake pulse within a transfer would disturb it. */
	serdev_device_wait_until_sent(bdev->serdev, STP_TIMEOUT);
	btmt6765_wake(bdev);
	ret = serdev_device_write(bdev->serdev, p, len, STP_TIMEOUT);
	if (ret < 0)
		return ret;

	return ret == len ? 0 : -ETIMEDOUT;
}

static void btmt6765_tx_work(struct work_struct *work)
{
	struct btmt6765 *bdev = container_of(work, struct btmt6765, tx_work);
	struct hci_dev *hdev = bdev->hdev;
	struct sk_buff *skb;
	int ret;

	guard(mutex)(&bdev->tx_lock);

	while ((skb = skb_dequeue(&bdev->txq))) {
		if (!bdev->up) {
			kfree_skb(skb);
			continue;
		}
		ret = btmt6765_stp_send(bdev, STP_TYPE_BT, skb->data, skb->len);
		if (ret)
			bt_dev_err(hdev, "failed to send a packet: %d", ret);
		else
			hdev->stat.byte_tx += skb->len;
		kfree_skb(skb);
	}
}

static int btmt6765_recv_event(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmt6765 *bdev = hci_get_drvdata(hdev);

	btmt6765_sco_event(bdev->sco, skb);

	return hci_recv_frame(hdev, skb);
}

static const struct h4_recv_pkt btmt6765_recv_pkts[] = {
	{ H4_RECV_ACL,   .recv = hci_recv_frame },
	{ H4_RECV_SCO,   .recv = hci_recv_frame },
	{ H4_RECV_EVENT, .recv = btmt6765_recv_event },
};

static void btmt6765_stp_packet(struct btmt6765 *bdev, const u8 *p,
				unsigned int len)
{
	const u8 *data = p + STP_HEADER_SIZE;

	switch (FIELD_GET(STP_TYPE, p[1])) {
	case STP_TYPE_BT:
		bdev->hdev->stat.byte_rx += len;
		bdev->rx_skb = h4_recv_buf(&bdev->hu, bdev->rx_skb, data, len,
					   btmt6765_recv_pkts,
					   ARRAY_SIZE(btmt6765_recv_pkts));
		if (IS_ERR(bdev->rx_skb)) {
			bt_dev_err(bdev->hdev, "frame reassembly failed: %ld",
				   PTR_ERR(bdev->rx_skb));
			bdev->rx_skb = NULL;
		}
		break;
	case STP_TYPE_GNSS:
		scoped_guard(spinlock_bh, &bdev->gnss_lock)
			if (bdev->gnss_open)
				gnss_insert_raw(bdev->gnss, data, len);
		break;
	case STP_TYPE_WMT:
		bdev->evt_len = min_t(unsigned int, len, sizeof(bdev->evt));
		memcpy(bdev->evt, data, bdev->evt_len);
		complete(&bdev->evt_done);
		break;
	}
}

static size_t btmt6765_receive_buf(struct serdev_device *serdev, const u8 *data,
				   size_t count)
{
	struct btmt6765 *bdev = serdev_device_get_drvdata(serdev);
	unsigned int len, want;
	size_t i;

	for (i = 0; i < count; i++) {
		/* Delimiters and resynchronization are not headers. */
		if (!bdev->rx_len && (data[i] & 0xc0) != STP_HEADER)
			continue;

		bdev->rx_buf[bdev->rx_len++] = data[i];
		if (bdev->rx_len < STP_HEADER_SIZE)
			continue;

		len = FIELD_GET(STP_LEN_HI, bdev->rx_buf[1]) << 8 | bdev->rx_buf[2];
		want = STP_HEADER_SIZE + len + (len ? STP_CRC_SIZE : 0);
		if (bdev->rx_len < want)
			continue;

		btmt6765_stp_packet(bdev, bdev->rx_buf, len);
		bdev->rx_len = 0;
	}

	return count;
}

static const struct serdev_device_ops btmt6765_serdev_ops = {
	.receive_buf = btmt6765_receive_buf,
	.write_wakeup = serdev_device_write_wakeup,
};

/* Send a command to the processor. Events have the opcode of their command. */
static int btmt6765_wmt(struct btmt6765 *bdev, const char *name, const u8 *cmd,
			size_t len)
{
	int ret;

	guard(mutex)(&bdev->wmt_lock);

	reinit_completion(&bdev->evt_done);

	scoped_guard(mutex, &bdev->tx_lock)
		ret = btmt6765_stp_send(bdev, STP_TYPE_WMT, cmd, len);
	if (!ret && !wait_for_completion_timeout(&bdev->evt_done, STP_TIMEOUT))
		ret = -ETIMEDOUT;
	if (ret) {
		dev_err(bdev->dev, "%s failed: %d, processor at %#x\n", name, ret,
			readl(bdev->base + CONN_MCU_PC));
		return ret;
	}

	if (bdev->evt_len < 5 || bdev->evt[0] != 2 || bdev->evt[1] != cmd[1] ||
	    bdev->evt[4]) {
		dev_err(bdev->dev, "%s refused: %*ph\n", name,
			(int)bdev->evt_len, bdev->evt);
		return -EIO;
	}

	return 0;
}

#define WMT(bdev, name, ...) \
	btmt6765_wmt(bdev, name, (const u8[]){ __VA_ARGS__ }, \
		     sizeof((const u8[]){ __VA_ARGS__ }))

static int btmt6765_load_ram(struct btmt6765 *bdev, void *emi, const char *name)
{
	const struct firmware *fw;
	u32 offset;
	int ret;

	ret = request_firmware(&fw, name, bdev->dev);
	if (ret)
		return ret;

	if (fw->size <= WMT_RAM_HEADER) {
		ret = -EINVAL;
		goto out;
	}

	offset = get_unaligned_le32(fw->data + WMT_RAM_ADDR) & WMT_RAM_ADDR_MASK;
	if (offset + fw->size - WMT_RAM_HEADER > bdev->emi->size) {
		ret = -E2BIG;
		goto out;
	}

	memcpy(emi + offset, fw->data + WMT_RAM_HEADER, fw->size - WMT_RAM_HEADER);
	dev_dbg(bdev->dev, "%s at %#x\n", name, offset);
out:
	release_firmware(fw);
	return ret;
}

/* The boot ROM takes the patch as one raw transfer after a command. */
static int btmt6765_load_patch(struct btmt6765 *bdev)
{
	u8 cmd[21] = { 0x01, 0x01, 0x11, 0x00, 0x00 };
	u8 header[WMT_PDA_HEADER] = {};
	const struct firmware *fw;
	size_t size;
	int ret;

	ret = request_firmware(&fw, FIRMWARE_PATCH, bdev->dev);
	if (ret)
		return ret;

	if (fw->size <= WMT_PATCH_HEADER) {
		ret = -EINVAL;
		goto out;
	}
	size = fw->size - WMT_PATCH_HEADER;

	put_unaligned_le32(get_unaligned_le32(fw->data + WMT_RAM_ADDR) &
			   WMT_PATCH_ADDR_MASK, cmd + 5);
	put_unaligned_le32(size, cmd + 9);
	put_unaligned_le32(0x0002022f, cmd + 17);
	ret = btmt6765_wmt(bdev, "patch setup", cmd, sizeof(cmd));
	if (ret)
		goto out;

	put_unaligned_le32(size + WMT_PDA_HEADER, header);

	scoped_guard(mutex, &bdev->tx_lock) {
		ret = serdev_device_write(bdev->serdev, header, sizeof(header),
					  STP_TIMEOUT);
		if (ret == sizeof(header))
			ret = serdev_device_write(bdev->serdev,
						  fw->data + WMT_PATCH_HEADER,
						  size, STP_TIMEOUT);
		serdev_device_wait_until_sent(bdev->serdev, STP_TIMEOUT);
	}
	/* The boot ROM installs it. */
	msleep(20);
	if (ret >= 0)
		ret = ret == size ? 0 : -ETIMEDOUT;
	if (ret)
		dev_err(bdev->dev, "failed to send the patch: %d\n", ret);
out:
	release_firmware(fw);
	return ret;
}

static int btmt6765_power_on(struct btmt6765 *bdev)
{
	u32 val;
	void *emi;
	int ret;

	emi = memremap(bdev->emi->base, bdev->emi->size, MEMREMAP_WC);
	if (!emi)
		return -ENOMEM;

	memset(emi, 0, bdev->emi->size);
	ret = btmt6765_load_ram(bdev, emi, FIRMWARE_MCU);
	if (!ret)
		ret = btmt6765_load_ram(bdev, emi, FIRMWARE_BT);
	if (!ret)
		ret = btmt6765_load_ram(bdev, emi, FIRMWARE_WIFI);
	wmb(); /* the processor must see all of it */
	memunmap(emi);
	if (ret)
		return ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(bdev->supplies), bdev->supplies);
	if (ret)
		return ret;

	pinctrl_select_state(bdev->pinctrl, bdev->pins_on);
	usleep_range(150, 300);

	reset_control_assert(bdev->mcu_reset);

	ret = pm_runtime_resume_and_get(bdev->dev);
	if (ret)
		goto err_supplies;

	regmap_update_bits(bdev->infracfg, INFRA_CONN_EMI_MAP,
			   INFRA_CONN_EMI_MAP_MASK, bdev->emi->base >> 24);
	regmap_update_bits(bdev->infracfg, INFRA_CONN_PERI_MAP,
			   INFRA_CONN_PERI_MASK,
			   FIELD_PREP(INFRA_CONN_PERI_MASK, 0x10));

	ret = readl_poll_timeout(bdev->base + CONN_IP_VERSION, val,
				 val == CONN_IP_VERSION_MT6765, 1000, 200000);
	if (ret) {
		dev_err(bdev->dev, "unknown version %#x\n", val);
		goto err_domain;
	}

	val = readl(bdev->base + CONN_MCU_ROM_DELSEL) & GENMASK(31, 16);
	writel(val | CONN_MCU_ROM_DELSEL_VAL, bdev->base + CONN_MCU_ROM_DELSEL);
	val = readl(bdev->base + CONN_COCLOCK_ACK);
	writel(val & ~CONN_COCLOCK_ACK_EN, bdev->base + CONN_COCLOCK_ACK);
	val = readl(bdev->base + CONN_MCU_SW_IRQ);
	writel(val | CONN_MCU_SW_IRQ_EMI, bdev->base + CONN_MCU_SW_IRQ);

	reset_control_deassert(bdev->mcu_reset);

	ret = readl_poll_timeout(bdev->base + CONN_MCU_STATE, val,
				 val == CONN_MCU_STATE_READY, 1000, 500000);
	if (ret) {
		dev_err(bdev->dev, "the processor did not start: %#x at %#x\n",
			val, readl(bdev->base + CONN_MCU_PC));
		goto err_reset;
	}
	msleep(20);

	return 0;

err_reset:
	reset_control_assert(bdev->mcu_reset);
err_domain:
	pm_runtime_put_sync(bdev->dev);
err_supplies:
	pinctrl_select_state(bdev->pinctrl, bdev->pins_off);
	regulator_bulk_disable(ARRAY_SIZE(bdev->supplies), bdev->supplies);
	return ret;
}

static void btmt6765_power_off(struct btmt6765 *bdev)
{
	reset_control_assert(bdev->mcu_reset);
	pm_runtime_put_sync(bdev->dev);
	pinctrl_select_state(bdev->pinctrl, bdev->pins_off);
	regulator_bulk_disable(ARRAY_SIZE(bdev->supplies), bdev->supplies);
}

static int btmt6765_start(struct btmt6765 *bdev)
{
	int ret;

	bdev->rx_len = 0;

	ret = btmt6765_load_patch(bdev);
	if (!ret)
		ret = WMT(bdev, "reset", 0x01, 0x07, 0x01, 0x00, 0x04);
	if (ret)
		return ret;

	ret = WMT(bdev, "chip id", 0x01, 0x02, 0x05, 0x00, 0x11, 0x65, 0x67,
		  0x00, 0x00);
	if (ret)
		return ret;

	/* Wi-Fi does not start without it. */
	ret = WMT(bdev, "calibration", 0x01, 0x14, 0x01, 0x00, 0x01);
	if (ret)
		return ret;

	/* The oscillator is shared with the SoC: release it when asleep. */
	return WMT(bdev, "oscillator", 0x01, 0x0a, 0x02, 0x00, 0x08, 0x03);
}

static int btmt6765_up(struct btmt6765 *bdev)
{
	int ret;

	ret = btmt6765_power_on(bdev);
	if (ret)
		return ret;

	ret = serdev_device_open(bdev->serdev);
	if (ret)
		goto err_power;

	/* There are no modem signals: with flow control nothing is sent. */
	serdev_device_set_flow_control(bdev->serdev, false);

	/* The 8250 driver took this register for the line settings. */
	writel(BTIF_MODE_NORMAL, bdev->btif + BTIF_MODE);

	ret = btmt6765_start(bdev);
	if (ret)
		goto err_close;

	bdev->up = true;

	return 0;

err_close:
	serdev_device_close(bdev->serdev);
err_power:
	btmt6765_power_off(bdev);
	return ret;
}

static void btmt6765_down(struct btmt6765 *bdev)
{
	if (!bdev->up)
		return;

	scoped_guard(mutex, &bdev->tx_lock)
		bdev->up = false;
	serdev_device_close(bdev->serdev);
	btmt6765_power_off(bdev);
	kfree_skb(bdev->rx_skb);
	bdev->rx_skb = NULL;
}

static int btmt6765_get(struct btmt6765 *bdev)
{
	int ret;

	guard(mutex)(&bdev->power_lock);

	if (!bdev->up) {
		ret = btmt6765_up(bdev);
		if (ret)
			return ret;
	}
	bdev->users++;

	return 0;
}

static void btmt6765_put(struct btmt6765 *bdev)
{
	guard(mutex)(&bdev->power_lock);

	if (!--bdev->users)
		btmt6765_down(bdev);
}

static void btmt6765_restart(struct btmt6765 *bdev)
{
	unsigned long next = bdev->restart_time +
			     bdev->restarts * RESTART_INTERVAL;
	unsigned long delay = 0;

	/* Wait longer each time if it doesn't help. */
	if (bdev->restarts && time_before(jiffies, next))
		delay = next - jiffies;

	queue_delayed_work(system_freezable_wq, &bdev->restart_work, delay);
}

static int btmt6765_wifi_attach(struct generic_pm_domain *pd,
				struct device *dev)
{
	struct btmt6765 *bdev = container_of(pd, struct btmt6765, wifi_pd);

	guard(mutex)(&bdev->power_lock);
	bdev->wifi = dev;

	return 0;
}

static void btmt6765_wifi_detach(struct generic_pm_domain *pd,
				 struct device *dev)
{
	struct btmt6765 *bdev = container_of(pd, struct btmt6765, wifi_pd);

	guard(mutex)(&bdev->power_lock);
	bdev->wifi = NULL;
}

static int btmt6765_wifi_on(struct generic_pm_domain *pd)
{
	return btmt6765_get(container_of(pd, struct btmt6765, wifi_pd));
}

static int btmt6765_wifi_off(struct generic_pm_domain *pd)
{
	btmt6765_put(container_of(pd, struct btmt6765, wifi_pd));

	return 0;
}

/*
 * The GNSS core is a processor of its own. Its firmware and commands come from
 * user space; the driver only carries them.
 */
static void btmt6765_gnss_set_open(struct btmt6765 *bdev, bool open)
{
	guard(spinlock_bh)(&bdev->gnss_lock);
	bdev->gnss_open = open;
}

static int btmt6765_gnss_open(struct gnss_device *gdev)
{
	struct btmt6765 *bdev = gnss_get_drvdata(gdev);
	int ret;

	ret = btmt6765_get(bdev);
	if (ret)
		return ret;

	ret = regulator_enable(bdev->lna);
	if (ret)
		goto err_put;

	btmt6765_gnss_set_open(bdev, true);

	ret = WMT(bdev, "GNSS on", 0x01, 0x06, 0x02, 0x00, 0x02, 0x01);
	if (ret)
		goto err_lna;

	return 0;

err_lna:
	btmt6765_gnss_set_open(bdev, false);
	regulator_disable(bdev->lna);
err_put:
	btmt6765_put(bdev);
	return ret;
}

static void btmt6765_gnss_close(struct gnss_device *gdev)
{
	struct btmt6765 *bdev = gnss_get_drvdata(gdev);

	WMT(bdev, "GNSS off", 0x01, 0x06, 0x02, 0x00, 0x02, 0x00);
	btmt6765_gnss_set_open(bdev, false);
	regulator_disable(bdev->lna);
	btmt6765_put(bdev);
}

static int btmt6765_gnss_write(struct gnss_device *gdev,
			       const unsigned char *buf, size_t count)
{
	struct btmt6765 *bdev = gnss_get_drvdata(gdev);
	int ret;

	guard(mutex)(&bdev->tx_lock);

	if (!bdev->up)
		return -EIO;

	ret = btmt6765_stp_send(bdev, STP_TYPE_GNSS, buf, count);

	return ret ?: count;
}

static const struct gnss_operations btmt6765_gnss_ops = {
	.open = btmt6765_gnss_open,
	.close = btmt6765_gnss_close,
	.write_raw = btmt6765_gnss_write,
};

static int btmt6765_open(struct hci_dev *hdev)
{
	return btmt6765_get(hci_get_drvdata(hdev));
}

static int btmt6765_close(struct hci_dev *hdev)
{
	struct btmt6765 *bdev = hci_get_drvdata(hdev);

	cancel_work_sync(&bdev->tx_work);
	btmt6765_sco_stop(bdev->sco);
	btmt6765_put(bdev);

	return 0;
}

static int btmt6765_flush(struct hci_dev *hdev)
{
	struct btmt6765 *bdev = hci_get_drvdata(hdev);

	skb_queue_purge(&bdev->txq);
	return 0;
}

static int btmt6765_setup(struct hci_dev *hdev)
{
	struct btmt6765 *bdev = hci_get_drvdata(hdev);
	struct btmtk_tci_sleep sleep = {
		.mode = 5,
		.duration = cpu_to_le16(0x640),
		.host_duration = cpu_to_le16(0x640),
	};
	struct sk_buff *skb;
	int ret;

	ret = WMT(bdev, "Bluetooth on", 0x01, 0x06, 0x02, 0x00, 0x00, 0x01);
	WRITE_ONCE(bdev->bt_on, !ret);
	if (ret)
		return ret;

	/* Without this Bluetooth never lets the processor sleep. */
	skb = __hci_cmd_sync(hdev, 0xfc7a, sizeof(sleep), &sleep,
			     HCI_CMD_TIMEOUT);
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	kfree_skb(skb);

	return 0;
}

static int btmt6765_shutdown(struct hci_dev *hdev)
{
	struct btmt6765 *bdev = hci_get_drvdata(hdev);

	WRITE_ONCE(bdev->bt_on, false);
	btmt6765_sco_stop(bdev->sco);

	return WMT(bdev, "Bluetooth off", 0x01, 0x06, 0x02, 0x00, 0x00, 0x00);
}

static int btmt6765_send(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmt6765 *bdev = hci_get_drvdata(hdev);

	switch (hci_skb_pkt_type(skb)) {
	case HCI_COMMAND_PKT:
		hdev->stat.cmd_tx++;
		break;
	case HCI_ACLDATA_PKT:
		hdev->stat.acl_tx++;
		break;
	case HCI_SCODATA_PKT:
		hdev->stat.sco_tx++;
		if (btmt6765_sco_send(bdev->sco, skb))
			return 0;
		break;
	}

	memcpy(skb_push(skb, 1), &hci_skb_pkt_type(skb), 1);
	skb_queue_tail(&bdev->txq, skb);
	schedule_work(&bdev->tx_work);

	return 0;
}

/* The core calls it when a command got no answer. */
static void btmt6765_hci_reset(struct hci_dev *hdev)
{
	struct btmt6765 *bdev = hci_get_drvdata(hdev);

	if (READ_ONCE(bdev->bt_on))
		btmt6765_restart(bdev);
}

static int btmt6765_gnss_register(struct btmt6765 *bdev)
{
	int ret;

	bdev->gnss = gnss_allocate_device(bdev->dev);
	if (!bdev->gnss)
		return -ENOMEM;

	bdev->gnss->type = GNSS_TYPE_MTK;
	bdev->gnss->ops = &btmt6765_gnss_ops;
	gnss_set_drvdata(bdev->gnss, bdev);
	ret = gnss_register_device(bdev->gnss);
	if (ret)
		gnss_put_device(bdev->gnss);
	bdev->gnss_registered = !ret;

	return ret;
}

static void btmt6765_gnss_unregister(struct btmt6765 *bdev)
{
	if (!bdev->gnss_registered)
		return;

	gnss_deregister_device(bdev->gnss);
	gnss_put_device(bdev->gnss);
	bdev->gnss_registered = false;
}

/*
 * All radios depend on one processor, and only a power cycle brings it back
 * for sure. Wi-Fi uses its registers and must be gone before.
 */
static void btmt6765_stop_radios(struct btmt6765 *bdev)
{
	struct device *wifi;

	scoped_guard(mutex, &bdev->power_lock)
		wifi = get_device(bdev->wifi);
	if (wifi)
		device_release_driver(wifi);

	bdev->stopped_wifi = wifi;
	bdev->stopped_gnss = bdev->gnss_open;
	bdev->stopped_bt = xchg(&bdev->bt_on, false);
	btmt6765_sco_stop(bdev->sco);

	scoped_guard(mutex, &bdev->power_lock)
		btmt6765_down(bdev);
	bdev->stopped = true;
}

static void btmt6765_start_radios(struct btmt6765 *bdev)
{
	int ret = 0;

	bdev->stopped = false;

	scoped_guard(mutex, &bdev->power_lock)
		if (bdev->users && !bdev->up)
			ret = btmt6765_up(bdev);
	if (ret)
		dev_err(bdev->dev, "restart failed: %d\n", ret);

	/* User space loads the firmware of the GNSS core after an open. */
	if (bdev->stopped_gnss) {
		btmt6765_gnss_unregister(bdev);
		ret = btmt6765_gnss_register(bdev);
		if (ret)
			dev_err(bdev->dev, "no GNSS after restart: %d\n", ret);
	}

	if (bdev->stopped_bt)
		hci_reset_dev(bdev->hdev);

	if (bdev->stopped_wifi) {
		ret = device_attach(bdev->stopped_wifi);
		if (ret < 0)
			dev_err(bdev->dev, "no Wi-Fi after restart: %d\n", ret);
		put_device(bdev->stopped_wifi);
		bdev->stopped_wifi = NULL;
	}
}

static void btmt6765_restart_work(struct work_struct *work)
{
	struct btmt6765 *bdev = container_of(to_delayed_work(work),
					     struct btmt6765, restart_work);

	if (!bdev->stopped) {
		if (time_after(jiffies, bdev->restart_time + RESTART_FORGET))
			bdev->restarts = 0;
		bdev->restarts++;
		bdev->restart_time = jiffies;
		dev_warn(bdev->dev, "restarting all radios\n");

		btmt6765_stop_radios(bdev);
	}

	btmt6765_start_radios(bdev);
}

/*
 * The subsystem keeps the oscillator of the SoC running, also when its
 * processor sleeps. Switch it off for system sleep unless a Bluetooth device
 * is connected or GNSS is in use. Wi-Fi disconnects in either case. Loading
 * the firmware takes a second: don't let the resume wait for it.
 */
static int btmt6765_pm_notify(struct notifier_block *nb, unsigned long event,
			      void *data)
{
	struct btmt6765 *bdev = container_of(nb, struct btmt6765, pm_nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
		cancel_delayed_work_sync(&bdev->restart_work);
		if (bdev->stopped)
			break;
		if (READ_ONCE(bdev->gnss_open) || hci_conn_count(bdev->hdev))
			hci_suspend_dev(bdev->hdev);
		else
			btmt6765_stop_radios(bdev);
		break;
	case PM_POST_SUSPEND:
		if (bdev->stopped)
			queue_delayed_work(system_freezable_wq,
					   &bdev->restart_work, 0);
		else
			hci_resume_dev(bdev->hdev);
		break;
	}

	return NOTIFY_DONE;
}

/* Wi-Fi asks for it from places that must not wait for their own removal. */
static int btmt6765_rcdev_reset(struct reset_controller_dev *rcdev,
				unsigned long id)
{
	btmt6765_restart(container_of(rcdev, struct btmt6765, rcdev));

	return 0;
}

static const struct reset_control_ops btmt6765_reset_ops = {
	.reset = btmt6765_rcdev_reset,
};

static int btmt6765_rcdev_xlate(struct reset_controller_dev *rcdev,
				const struct of_phandle_args *args)
{
	return 0;
}

static int btmt6765_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct device_node *np;
	struct btmt6765 *bdev;
	struct hci_dev *hdev;
	struct resource res;
	int ret;

	bdev = devm_kzalloc(dev, sizeof(*bdev), GFP_KERNEL);
	if (!bdev)
		return -ENOMEM;

	bdev->tx_buf = devm_kmalloc(dev, sizeof(bdev->rx_buf), GFP_KERNEL);
	if (!bdev->tx_buf)
		return -ENOMEM;

	bdev->dev = dev;
	bdev->serdev = serdev;
	serdev_device_set_drvdata(serdev, bdev);
	serdev_device_set_client_ops(serdev, &btmt6765_serdev_ops);

	np = of_parse_phandle(dev->of_node, "mediatek,consys", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "missing mediatek,consys\n");
	bdev->base = devm_of_iomap(dev, np, 0, NULL);
	of_node_put(np);
	if (IS_ERR(bdev->base))
		return PTR_ERR(bdev->base);

	/* Shared with the 8250 driver, which has claimed the region. */
	ret = of_address_to_resource(dev->of_node->parent, 0, &res);
	if (ret)
		return ret;
	bdev->btif = devm_ioremap(dev, res.start, resource_size(&res));
	if (!bdev->btif)
		return -ENOMEM;

	bdev->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "mediatek,infracfg");
	if (IS_ERR(bdev->infracfg))
		return dev_err_probe(dev, PTR_ERR(bdev->infracfg),
				     "failed to get infracfg\n");

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	bdev->emi = np ? of_reserved_mem_lookup(np) : NULL;
	of_node_put(np);
	if (!bdev->emi || !IS_ALIGNED(bdev->emi->base, SZ_16M))
		return dev_err_probe(dev, -EINVAL, "invalid memory-region\n");

	bdev->mcu_reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(bdev->mcu_reset))
		return dev_err_probe(dev, PTR_ERR(bdev->mcu_reset),
				     "failed to get the reset\n");

	bdev->supplies[0].supply = "vcn18";
	bdev->supplies[1].supply = "vcn28";
	bdev->supplies[2].supply = "vcn33-bt";
	bdev->supplies[3].supply = "vcn33-wifi";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(bdev->supplies),
				      bdev->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the supplies\n");

	bdev->lna = devm_regulator_get(dev, "lna");
	if (IS_ERR(bdev->lna))
		return dev_err_probe(dev, PTR_ERR(bdev->lna),
				     "failed to get the GNSS amplifier supply\n");

	bdev->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(bdev->pinctrl))
		return PTR_ERR(bdev->pinctrl);
	bdev->pins_off = pinctrl_lookup_state(bdev->pinctrl, "default");
	bdev->pins_on = pinctrl_lookup_state(bdev->pinctrl, "active");
	if (IS_ERR(bdev->pins_off) || IS_ERR(bdev->pins_on))
		return dev_err_probe(dev, -EINVAL, "missing pin states\n");

	ret = devm_mutex_init(dev, &bdev->tx_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &bdev->wmt_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &bdev->power_lock);
	if (ret)
		return ret;
	INIT_WORK(&bdev->tx_work, btmt6765_tx_work);
	INIT_DELAYED_WORK(&bdev->restart_work, btmt6765_restart_work);
	skb_queue_head_init(&bdev->txq);
	init_completion(&bdev->evt_done);
	spin_lock_init(&bdev->gnss_lock);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	hdev = hci_alloc_dev();
	if (!hdev)
		return -ENOMEM;

	bdev->hdev = hdev;
	bdev->hu.hdev = hdev;
	hci_set_drvdata(hdev, bdev);
	hdev->bus = HCI_UART;
	hdev->manufacturer = 70;
	hdev->open = btmt6765_open;
	hdev->close = btmt6765_close;
	hdev->flush = btmt6765_flush;
	hdev->setup = btmt6765_setup;
	hdev->shutdown = btmt6765_shutdown;
	hdev->send = btmt6765_send;
	hdev->reset = btmt6765_hci_reset;
	hdev->set_bdaddr = btmtk_set_bdaddr;
	SET_HCIDEV_DEV(hdev, dev);
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);
	/* The driver decides what happens to it: see btmt6765_pm_notify(). */
	hci_set_quirk(hdev, HCI_QUIRK_NO_SUSPEND_NOTIFIER);
	/* All chips have the same address. */
	hci_set_quirk(hdev, HCI_QUIRK_INVALID_BDADDR);
	/* It announces a synchronization train, but has no command for it. */
	hci_set_quirk(hdev, HCI_QUIRK_BROKEN_LOCAL_EXT_FEATURES_PAGE_2);

	bdev->sco = btmt6765_sco_init(dev, hdev, bdev->base, bdev->infracfg);
	if (IS_ERR(bdev->sco)) {
		hci_free_dev(hdev);
		return dev_err_probe(dev, PTR_ERR(bdev->sco),
				     "failed to set up voice packets\n");
	}
	/* Frames of any codec get through. */
	if (bdev->sco)
		hci_set_quirk(hdev, HCI_QUIRK_WIDEBAND_SPEECH_SUPPORTED);

	ret = hci_register_dev(hdev);
	if (ret < 0) {
		hci_free_dev(hdev);
		return dev_err_probe(dev, ret, "failed to register the HCI device\n");
	}

	bdev->wifi_pd.name = "mt6765-wifi";
	bdev->wifi_pd.attach_dev = btmt6765_wifi_attach;
	bdev->wifi_pd.detach_dev = btmt6765_wifi_detach;
	bdev->wifi_pd.power_on = btmt6765_wifi_on;
	bdev->wifi_pd.power_off = btmt6765_wifi_off;
	bdev->wifi_pd.flags = GENPD_FLAG_ACTIVE_WAKEUP;
	ret = pm_genpd_init(&bdev->wifi_pd, NULL, true);
	if (ret)
		goto err_hdev;

	ret = btmt6765_gnss_register(bdev);
	if (ret)
		goto err_genpd;

	bdev->rcdev.owner = THIS_MODULE;
	bdev->rcdev.dev = dev;
	bdev->rcdev.of_node = dev->of_node;
	bdev->rcdev.ops = &btmt6765_reset_ops;
	bdev->rcdev.of_xlate = btmt6765_rcdev_xlate;
	bdev->rcdev.nr_resets = 1;
	ret = devm_reset_controller_register(dev, &bdev->rcdev);
	if (ret)
		goto err_gnss;

	bdev->pm_nb.notifier_call = btmt6765_pm_notify;
	ret = register_pm_notifier(&bdev->pm_nb);
	if (ret)
		goto err_gnss;

	/* Wi-Fi can start from here on. */
	ret = of_genpd_add_provider_simple(dev->of_node, &bdev->wifi_pd);
	if (ret)
		goto err_notifier;

	return 0;

err_notifier:
	unregister_pm_notifier(&bdev->pm_nb);
err_gnss:
	btmt6765_gnss_unregister(bdev);
err_genpd:
	pm_genpd_remove(&bdev->wifi_pd);
err_hdev:
	hci_unregister_dev(hdev);
	hci_free_dev(hdev);
	return ret;
}

static void btmt6765_remove(struct serdev_device *serdev)
{
	struct btmt6765 *bdev = serdev_device_get_drvdata(serdev);

	unregister_pm_notifier(&bdev->pm_nb);
	disable_delayed_work_sync(&bdev->restart_work);
	put_device(bdev->stopped_wifi);
	btmt6765_gnss_unregister(bdev);
	of_genpd_del_provider(serdev->dev.of_node);
	pm_genpd_remove(&bdev->wifi_pd);
	hci_unregister_dev(bdev->hdev);
	hci_free_dev(bdev->hdev);
}

/* Still in use, for a connection: let its processor sleep in between. */
static int btmt6765_suspend(struct device *dev)
{
	struct btmt6765 *bdev = dev_get_drvdata(dev);

	guard(mutex)(&bdev->power_lock);
	if (!bdev->up)
		return 0;

	device_set_awake_path(dev);

	/* The GNSS core works through the processor. */
	if (READ_ONCE(bdev->gnss_open))
		return 0;

	flush_work(&bdev->tx_work);
	bdev->asleep = !WMT(bdev, "sleep", 0x01, 0x03, 0x01, 0x00, 0x01);

	return 0;
}

static int btmt6765_resume(struct device *dev)
{
	struct btmt6765 *bdev = dev_get_drvdata(dev);

	guard(mutex)(&bdev->power_lock);
	if (!bdev->asleep)
		return 0;

	bdev->asleep = false;

	guard(mutex)(&bdev->wmt_lock);
	reinit_completion(&bdev->evt_done);
	scoped_guard(mutex, &bdev->tx_lock)
		btmt6765_wake(bdev);
	if (!wait_for_completion_timeout(&bdev->evt_done, STP_TIMEOUT))
		dev_err(dev, "no answer after sleep, processor at %#x\n",
			readl(bdev->base + CONN_MCU_PC));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(btmt6765_pm_ops, btmt6765_suspend,
				btmt6765_resume);

static const struct of_device_id btmt6765_of_match[] = {
	{ .compatible = "mediatek,mt6765-connectivity" },
	{ }
};
MODULE_DEVICE_TABLE(of, btmt6765_of_match);

static struct serdev_device_driver btmt6765_driver = {
	.probe = btmt6765_probe,
	.remove = btmt6765_remove,
	.driver = {
		.name = "btmt6765",
		.of_match_table = btmt6765_of_match,
		.pm = pm_sleep_ptr(&btmt6765_pm_ops),
	},
};
module_serdev_device_driver(btmt6765_driver);

MODULE_DESCRIPTION("MediaTek MT6765 connectivity subsystem");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(FIRMWARE_PATCH);
MODULE_FIRMWARE(FIRMWARE_BT);
MODULE_FIRMWARE(FIRMWARE_MCU);
MODULE_FIRMWARE(FIRMWARE_WIFI);
