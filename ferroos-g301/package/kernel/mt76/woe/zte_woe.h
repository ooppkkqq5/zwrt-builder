/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT7996_ZTE_WOE_H
#define __MT7996_ZTE_WOE_H

struct mt76_wcid;
struct mt7996_dev;
struct mt7996_phy;
struct mt7996_sta;
struct mt7996_sta_link;
struct ieee80211_vif;
struct ieee80211_sta;
struct napi_struct;
struct rate_info;
struct seq_file;

#ifdef CONFIG_MT7996_ZTE_WOE

const char *mt7996_zte_woe_status(struct mt7996_dev *dev, struct ieee80211_sta *sta,
				   u8 *id, u16 *wcid);
bool mt7996_zte_tcf_active(struct mt7996_dev *dev);
void mt7996_zte_woe_ps_event(struct mt7996_dev *dev,
			     struct mt7996_sta_link *link, bool asleep, bool from_mcu);

void mt7996_zte_woe_reconcile(struct mt7996_dev *dev,
			      struct ieee80211_vif *vif, struct ieee80211_sta *sta);
void mt7996_zte_woe_init(struct mt7996_dev *dev);
void mt7996_zte_woe_get_red_tokens(struct mt7996_dev *dev, u16 pools[4]);
void mt7996_zte_woe_attach_queues(struct mt7996_dev *dev,
				  struct mt7996_phy *phy2);
void mt7996_zte_woe_quiesce(struct mt7996_dev *dev, bool probe_failed);
void mt7996_zte_woe_exit(struct mt7996_dev *dev);

bool mt7996_zte_woe_tx_free_collect(struct mt7996_dev *dev, u16 token_id,
				   struct mt76_wcid *wcid);
void mt7996_zte_woe_check_tx_ba(struct mt7996_dev *dev,
				struct mt76_wcid *wcid, u8 tid);
bool mt7996_zte_woe_should_poll_sta(struct mt7996_dev *dev, u16 wcid);
bool mt7996_zte_woe_rx_rate_cached(struct mt7996_dev *dev, u16 wcid,
				   struct rate_info *rate, bool store);

void mt7996_zte_mld5_unpin(struct ieee80211_vif *vif, const u8 *bssid,
			    u8 bss_idx);
void mt7996_zte_woe_vif_update(struct mt7996_dev *dev,
			       struct ieee80211_vif *vif,
			       u8 bss_idx, u8 band_idx,
			       const u8 *bssid, bool valid);
void mt7996_zte_woe_vif_remove(struct mt7996_dev *dev,
			       struct ieee80211_vif *vif, u8 band_idx);
int mt7996_zte_woe_sta_update(struct mt7996_dev *dev,
			       struct ieee80211_vif *vif,
			       struct ieee80211_sta *sta, bool valid);
void mt7996_zte_woe_ba_start(struct mt7996_dev *dev,
			     struct ieee80211_vif *vif,
			     u16 wcid, u8 tid, u16 buf_size, u16 ssn);
void mt7996_zte_woe_ba_stop(struct mt7996_dev *dev,
			    struct ieee80211_vif *vif,
			    u16 wcid, u8 tid);
void mt7996_zte_woe_ba_bar(struct mt7996_dev *dev,
			   struct mt7996_sta *msta,
			   u16 wcid, u8 tid, u16 ssn);

void mt7996_zte_woe_ser_enter(struct mt7996_dev *dev);
void mt7996_zte_woe_ser_begin(struct mt7996_dev *dev);
bool mt7996_zte_woe_ser_reset(struct mt7996_dev *dev);
void mt7996_zte_woe_ser_resume(struct mt7996_dev *dev, bool recovered);

bool mt7996_zte_woe_rx_use_emi(struct mt7996_dev *dev);
bool mt7996_zte_woe_rx_enabled(struct mt7996_dev *dev);
bool mt7996_zte_woe_rx_start(struct mt7996_dev *dev);
int mt7996_zte_woe_rxdmad_c_poll(struct napi_struct *napi, int budget);
void mt7996_zte_woe_rx_ser_drain(struct mt7996_dev *dev, bool force);
void mt7996_zte_woe_rx_ser_part2(struct mt7996_dev *dev);
void mt7996_zte_woe_rx_cleanup(struct mt7996_dev *dev);
void mt7996_zte_woe_sta_ta_clear(struct mt7996_dev *dev,
				 struct ieee80211_sta *sta);
bool mt7996_zte_woe_sta_hw_active(struct mt7996_dev *dev, const u8 *mac,
				  unsigned long max_age_jiffies);
bool mt7996_zte_woe_sta_get_hw_stats(struct mt7996_dev *dev, const u8 *mac,
				     u64 *rx_pkts, u64 *rx_bytes,
				     u64 *tx_pkts, u64 *tx_bytes);
void mt7996_zte_woe_rx_debugfs_show(struct mt7996_dev *dev,
				    struct seq_file *s);

#else

static inline const char *mt7996_zte_woe_status(struct mt7996_dev *dev,
					       struct ieee80211_sta *sta, u8 *id, u16 *wcid)
{
	return "disabled";
}

static inline void mt7996_zte_woe_ps_event(struct mt7996_dev *dev,
					   struct mt7996_sta_link *link,
					   bool asleep, bool from_mcu)
{
}

static inline void mt7996_zte_woe_reconcile(struct mt7996_dev *dev,
			      struct ieee80211_vif *vif, struct ieee80211_sta *sta)
{
}
static inline void mt7996_zte_woe_init(struct mt7996_dev *dev) { (void)dev; }
static inline void mt7996_zte_woe_get_red_tokens(struct mt7996_dev *dev,
						 u16 pools[4])
{
	pools[0] = 16384;
	pools[1] = 16384;
	pools[2] = 16384;
	pools[3] = min_t(u16, dev->mt76.token_size, 16384);
}
static inline void mt7996_zte_woe_attach_queues(struct mt7996_dev *dev,
						struct mt7996_phy *phy2)
{
	(void)dev;
	(void)phy2;
}
static inline void mt7996_zte_woe_quiesce(struct mt7996_dev *dev, bool probe_failed) { }
static inline void mt7996_zte_woe_exit(struct mt7996_dev *dev) { (void)dev; }
static inline bool
mt7996_zte_woe_tx_free_collect(struct mt7996_dev *dev, u16 token_id,
				   struct mt76_wcid *wcid)
{
	(void)dev;
	(void)token_id;
	(void)wcid;
	return false;
}
static inline void
mt7996_zte_woe_check_tx_ba(struct mt7996_dev *dev,
			   struct mt76_wcid *wcid, u8 tid)
{
	(void)dev;
	(void)wcid;
	(void)tid;
}
static inline bool
mt7996_zte_woe_should_poll_sta(struct mt7996_dev *dev, u16 wcid)
{
	(void)dev;
	(void)wcid;
	return true;
}
static inline bool
mt7996_zte_woe_rx_rate_cached(struct mt7996_dev *dev, u16 wcid,
			      struct rate_info *rate, bool store)
{
	(void)dev;
	(void)wcid;
	(void)rate;
	(void)store;
	return false;
}
static inline void mt7996_zte_mld5_unpin(struct ieee80211_vif *vif,
					  const u8 *bssid, u8 bss_idx)
{
}
static inline void mt7996_zte_woe_vif_update(struct mt7996_dev *dev,
					     struct ieee80211_vif *vif,
					     u8 bss_idx, u8 band_idx,
					     const u8 *bssid, bool valid)
{
	(void)dev;
	(void)vif;
	(void)bss_idx;
	(void)band_idx;
	(void)bssid;
	(void)valid;
}
static inline void mt7996_zte_woe_vif_remove(struct mt7996_dev *dev,
					     struct ieee80211_vif *vif,
					     u8 band_idx)
{
	(void)dev;
	(void)vif;
	(void)band_idx;
}
static inline int mt7996_zte_woe_sta_update(struct mt7996_dev *dev,
					     struct ieee80211_vif *vif,
					     struct ieee80211_sta *sta, bool valid)
{
	return -EOPNOTSUPP;
}
static inline void mt7996_zte_woe_ba_start(struct mt7996_dev *dev,
					   struct ieee80211_vif *vif,
					   u16 wcid, u8 tid,
					   u16 buf_size, u16 ssn)
{
	(void)dev;
	(void)vif;
	(void)wcid;
	(void)tid;
	(void)buf_size;
	(void)ssn;
}
static inline void mt7996_zte_woe_ba_stop(struct mt7996_dev *dev,
					  struct ieee80211_vif *vif,
					  u16 wcid, u8 tid)
{
	(void)dev;
	(void)vif;
	(void)wcid;
	(void)tid;
}
static inline void mt7996_zte_woe_ba_bar(struct mt7996_dev *dev,
					 struct mt7996_sta *msta,
					 u16 wcid, u8 tid, u16 ssn)
{
	(void)dev;
	(void)msta;
	(void)wcid;
	(void)tid;
	(void)ssn;
}
static inline void mt7996_zte_woe_ser_enter(struct mt7996_dev *dev) { (void)dev; }
static inline void mt7996_zte_woe_ser_begin(struct mt7996_dev *dev) { (void)dev; }
static inline bool mt7996_zte_woe_ser_reset(struct mt7996_dev *dev)
{
	(void)dev;
	return false;
}
static inline void mt7996_zte_woe_ser_resume(struct mt7996_dev *dev,
					     bool recovered)
{
	(void)dev;
	(void)recovered;
}
static inline bool mt7996_zte_woe_rx_use_emi(struct mt7996_dev *dev)
{
	(void)dev;
	return false;
}
static inline bool mt7996_zte_woe_rx_enabled(struct mt7996_dev *dev)
{
	(void)dev;
	return false;
}
static inline bool mt7996_zte_woe_rx_start(struct mt7996_dev *dev)
{
	(void)dev;
	return false;
}
static inline int mt7996_zte_woe_rxdmad_c_poll(struct napi_struct *napi,
					       int budget)
{
	(void)napi;
	(void)budget;
	return 0;
}
static inline void mt7996_zte_woe_rx_ser_drain(struct mt7996_dev *dev,
					       bool force)
{
	(void)dev;
	(void)force;
}
static inline void mt7996_zte_woe_rx_ser_part2(struct mt7996_dev *dev)
{
	(void)dev;
}
static inline void mt7996_zte_woe_rx_cleanup(struct mt7996_dev *dev)
{
	(void)dev;
}
static inline void mt7996_zte_woe_sta_ta_clear(struct mt7996_dev *dev,
					       struct ieee80211_sta *sta)
{
	(void)dev;
	(void)sta;
}
static inline bool mt7996_zte_woe_sta_hw_active(struct mt7996_dev *dev,
						const u8 *mac,
						unsigned long max_age_jiffies)
{
	(void)dev;
	(void)mac;
	(void)max_age_jiffies;
	return false;
}
static inline bool mt7996_zte_woe_sta_get_hw_stats(struct mt7996_dev *dev,
						   const u8 *mac,
						   u64 *rx_pkts, u64 *rx_bytes,
						   u64 *tx_pkts, u64 *tx_bytes)
{
	(void)dev;
	(void)mac;
	(void)rx_pkts;
	(void)rx_bytes;
	(void)tx_pkts;
	(void)tx_bytes;
	return false;
}
static inline void mt7996_zte_woe_rx_debugfs_show(struct mt7996_dev *dev,
						  struct seq_file *s)
{
	(void)dev;
	(void)s;
}

#endif /* CONFIG_MT7996_ZTE_WOE */
#endif /* __MT7996_ZTE_WOE_H */
