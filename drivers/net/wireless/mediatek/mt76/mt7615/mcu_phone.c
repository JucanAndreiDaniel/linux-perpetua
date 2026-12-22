// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Connections with the firmware MediaTek builds for phones
 *
 * It ignores the extended commands for interfaces, connections and stations.
 * It has a command for each of them instead.
 */

#include <linux/etherdevice.h>
#include "mt7615.h"
#include "mac.h"
#include "mcu.h"
#include "../mt76_connac_mcu.h"

/* The firmware's rate set: 1, 2, 5.5, 11, 22, 33, 6, 9, ..., 54 Mbps */
static u16 mt7615_mcu_phone_rates(struct ieee80211_supported_band *sband,
				  unsigned long mask)
{
	static const u16 bitrates[] = {
		10, 20, 55, 110, 220, 330, 60, 90, 120, 180, 240, 360, 480, 540
	};
	u16 rates = 0;
	int i, j;

	for_each_set_bit(i, &mask, sband->n_bitrates)
		for (j = 0; j < ARRAY_SIZE(bitrates); j++)
			if (sband->bitrates[i].bitrate == bitrates[j])
				rates |= BIT(j);

	return rates;
}

static u8 mt7615_mcu_phone_phy_types(struct ieee80211_sta *sta,
				     enum nl80211_band band, u16 rates)
{
	u8 types = 0;

	if (rates & GENMASK(5, 0))
		types |= MT76_LEGACY_PHY_HR_DSSS;
	if (rates & GENMASK(13, 6))
		types |= band == NL80211_BAND_2GHZ ? MT76_LEGACY_PHY_ERP :
						     MT76_LEGACY_PHY_OFDM;
	if (sta->deflink.ht_cap.ht_supported)
		types |= MT76_LEGACY_PHY_HT;
	if (sta->deflink.vht_cap.vht_supported)
		types |= MT76_LEGACY_PHY_VHT;

	return types;
}

static int
mt7615_mcu_phone_add_dev(struct mt7615_phy *phy, struct ieee80211_vif *vif,
			 bool enable)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;

	return mt76_connac_mcu_bss_activate(phy->mt76, &vif->bss_conf,
					    &mvif->mt76, &mvif->sta.wcid,
					    enable);
}

static int
mt7615_mcu_phone_set_bss(struct mt7615_phy *phy, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta, bool connected)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct cfg80211_chan_def *chandef = &phy->mt76->chandef;
	struct ieee80211_bss_conf *conf = &vif->bss_conf;
	struct ieee80211_channel *chan = chandef->chan;
	struct ieee80211_supported_band *sband;
	u8 nss = hweight8(phy->mt76->antenna_mask);
	bool is_2ghz = chan->band == NL80211_BAND_2GHZ;
	struct mt76_legacy_bss_info req = {
		.bss_idx = mvif->mt76.idx,
		.conn_state = connected ? MT76_LEGACY_CONNECTED :
					  MT76_LEGACY_DISCONNECTED,
		.ssid_len = vif->cfg.ssid_len,
		.qos = conf->qos,
		.ap_sta_idx = MT76_LEGACY_STA_REC_NONE,
		.bmc_wlan_idx = mvif->sta.wcid.idx,
		.wmm_idx = mvif->mt76.wmm_idx,
		.nss = nss,
		.rlm = {
			.bss_idx = mvif->mt76.idx,
			.band = is_2ghz ? 1 : 2,
			.primary_chan = chan->hw_value,
			.erp_protect = conf->use_cts_prot,
			.ht_protect = conf->ht_operation_mode &
				      IEEE80211_HT_OP_MODE_PROTECTION,
			.short_preamble = conf->use_short_preamble,
			.short_slot = conf->use_short_slot,
			.tx_nss = nss,
			.rx_nss = nss,
		},
		.fixed_rate = cpu_to_le16(is_2ghz ?
					  MT76_LEGACY_RATE_CCK_1M :
					  MT76_LEGACY_RATE_OFDM_6M),
		.nonht_basic_phy = ilog2(is_2ghz ? MT76_LEGACY_PHY_ERP :
						   MT76_LEGACY_PHY_OFDM),
	};

	sband = phy->mt76->hw->wiphy->bands[chan->band];
	memcpy(req.ssid, vif->cfg.ssid, vif->cfg.ssid_len);
	if (conf->bssid)
		ether_addr_copy(req.bssid, conf->bssid);
	req.basic_rates = cpu_to_le16(mt7615_mcu_phone_rates(sband,
							     conf->basic_rates));

	if (sta) {
		struct mt7615_sta *msta = (struct mt7615_sta *)sta->drv_priv;
		u16 rates;

		rates = mt7615_mcu_phone_rates(sband,
					       sta->deflink.supp_rates[chan->band]);
		req.op_rates = cpu_to_le16(rates);
		req.phy_types = mt7615_mcu_phone_phy_types(sta, chan->band,
							   rates);
		if (connected)
			req.ap_sta_idx = msta->wcid.idx;
	}

	if (chandef->width != NL80211_CHAN_WIDTH_20_NOHT &&
	    chandef->width != NL80211_CHAN_WIDTH_20) {
		int center = cfg80211_chandef_primary(chandef,
						      NL80211_CHAN_WIDTH_40,
						      NULL);

		/* 1: secondary above, 3: secondary below */
		req.rlm.sco = chan->center_freq < center ? 1 : 3;
	}

	if (chandef->width == NL80211_CHAN_WIDTH_80) {
		req.rlm.vht_width = 1;
		req.rlm.vht_center1 =
			ieee80211_frequency_to_channel(chandef->center_freq1);
	}

	return mt76_mcu_send_msg(phy->mt76->dev, MCU_CE_CMD(SET_BSS_INFO),
				 &req, sizeof(req), false);
}

static int
mt7615_mcu_phone_add_bss(struct mt7615_phy *phy, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta, bool enable)
{
	/* The connection follows the association. */
	return mt7615_mcu_phone_set_bss(phy, vif, sta, false);
}

static int
mt7615_mcu_phone_update_sta(struct mt7615_phy *phy, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta, u8 state)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_sta *msta = (struct mt7615_sta *)sta->drv_priv;
	enum nl80211_band band = phy->mt76->chandef.chan->band;
	struct ieee80211_sta_vht_cap *vht = &sta->deflink.vht_cap;
	struct ieee80211_sta_ht_cap *ht = &sta->deflink.ht_cap;
	bool wait_resp = state == MT76_LEGACY_STA_STATE_3;
	struct ieee80211_supported_band *sband;
	struct mt76_legacy_sta_rec req = {};
	u16 rates;

	sband = phy->mt76->hw->wiphy->bands[band];
	rates = mt7615_mcu_phone_rates(sband, sta->deflink.supp_rates[band]);

	req.sta_idx = msta->wcid.idx;
	req.sta_type = MT76_LEGACY_STA_TYPE_AP;
	ether_addr_copy(req.addr, sta->addr);
	req.aid = cpu_to_le16(vif->cfg.aid);
	req.listen_interval = cpu_to_le16(phy->mt76->hw->conf.listen_interval);
	req.bss_idx = mvif->mt76.idx;
	req.phy_types = mt7615_mcu_phone_phy_types(sta, band, rates);
	req.rates = cpu_to_le16(rates);
	req.basic_rates =
		cpu_to_le16(mt7615_mcu_phone_rates(sband,
						   vif->bss_conf.basic_rates));
	req.qos = sta->wme;
	req.state = state;
	req.version = 1;
	req.need_resp = wait_resp;
	req.wlan_idx = msta->wcid.idx;
	req.bmc_wlan_idx = MT76_LEGACY_WTBL_NONE;
	req.fixed_rate = cpu_to_le16(band == NL80211_BAND_2GHZ ?
				     MT76_LEGACY_RATE_CCK_1M :
				     MT76_LEGACY_RATE_OFDM_6M);
	req.pfmu_id = cpu_to_le16(0xffff);

	if (ht->ht_supported) {
		req.mcs = ht->mcs.rx_mask[0];
		req.mcs32 = ht->mcs.rx_mask[4] & BIT(0);
		memcpy(req.rx_mcs_mask, ht->mcs.rx_mask,
		       sizeof(req.rx_mcs_mask));
		req.rx_highest = ht->mcs.rx_highest;
		req.ht_cap = cpu_to_le16(ht->cap);
		req.ampdu_param = ht->ampdu_factor | ht->ampdu_density << 2;
	}

	if (vht->vht_supported) {
		req.vht_cap = cpu_to_le32(vht->cap);
		req.vht_rx_mcs = vht->vht_mcs.rx_mcs_map;
		req.vht_rx_highest = vht->vht_mcs.rx_highest;
		req.vht_tx_mcs = vht->vht_mcs.tx_mcs_map;
		req.vht_tx_highest = vht->vht_mcs.tx_highest;
	}

	/* The firmware has set up the table entry when it answers. */
	return mt76_mcu_send_msg(phy->mt76->dev, MCU_CE_CMD(UPDATE_STA_RECORD),
				 &req, sizeof(req), wait_resp);
}

static int
mt7615_mcu_phone_sta_add(struct mt7615_phy *phy, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta, bool enable)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt76_legacy_sta_remove req = {
		.bss_idx = mvif->mt76.idx,
	};

	/* The interface itself has no record. */
	if (!sta)
		return 0;

	if (enable)
		return mt7615_mcu_phone_update_sta(phy, vif, sta,
						   MT76_LEGACY_STA_STATE_1);

	req.sta_idx = ((struct mt7615_sta *)sta->drv_priv)->wcid.idx;
	return mt76_mcu_send_msg(phy->mt76->dev, MCU_CE_CMD(REMOVE_STA_RECORD),
				 &req, sizeof(req), false);
}

/* The firmware shares the channel out. It sends an event with the grant. */
int mt7615_mcu_phone_join_roc(struct mt7615_phy *phy, struct ieee80211_vif *vif,
			      unsigned int duration)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct ieee80211_channel *chan = phy->mt76->chandef.chan;
	struct mt76_legacy_roc req = {
		.bss_idx = mvif->mt76.idx,
		.token = 1,
		.action = duration ? MT76_LEGACY_ROC_ACQUIRE :
				     MT76_LEGACY_ROC_ABORT,
		.primary_chan = duration ? chan->hw_value : 0,
		.band = chan->band == NL80211_BAND_2GHZ ? 1 : 2,
		.max_interval = cpu_to_le32(duration),
	};
	int ret;

	phy->roc_grant = false;
	ret = mt76_mcu_send_msg(phy->mt76->dev, MCU_CE_CMD(SET_ROC), &req,
				sizeof(req), false);
	if (ret || !duration)
		return ret;

	if (!wait_event_timeout(phy->roc_wait, phy->roc_grant, HZ))
		return -ETIMEDOUT;

	return 0;
}

int mt7615_mcu_phone_sta_assoc(struct mt7615_phy *phy,
			       struct ieee80211_vif *vif,
			       struct ieee80211_sta *sta)
{
	int ret;

	ret = mt7615_mcu_phone_update_sta(phy, vif, sta,
					  MT76_LEGACY_STA_STATE_3);
	if (ret)
		return ret;

	return mt7615_mcu_phone_set_bss(phy, vif, sta, true);
}

static int
mt7615_mcu_phone_beacon(struct mt7615_dev *dev, struct ieee80211_hw *hw,
			struct ieee80211_vif *vif, bool enable)
{
	return -EOPNOTSUPP;
}

static int mt7615_mcu_phone_pm_state(struct mt7615_dev *dev, int band, int state)
{
	/* Otherwise the firmware switches the radio off when idle. */
	return mt76_connac_mcu_set_deep_sleep(&dev->mt76, state);
}

static int
mt7615_mcu_phone_decap(struct mt7615_dev *dev, struct ieee80211_vif *vif,
		       struct ieee80211_sta *sta)
{
	return 0;
}

const struct mt7615_mcu_ops mt7615_mcu_phone_ops = {
	.add_beacon_offload = mt7615_mcu_phone_beacon,
	.set_pm_state = mt7615_mcu_phone_pm_state,
	.add_dev_info = mt7615_mcu_phone_add_dev,
	.add_bss_info = mt7615_mcu_phone_add_bss,
	.add_tx_ba = mt7615_mcu_sta_tx_ba,
	.add_rx_ba = mt7615_mcu_sta_rx_ba,
	.sta_add = mt7615_mcu_phone_sta_add,
	.set_drv_ctrl = mt7615_mcu_drv_pmctrl,
	.set_fw_ctrl = mt7615_mcu_fw_pmctrl,
	.set_sta_decap_offload = mt7615_mcu_phone_decap,
};
