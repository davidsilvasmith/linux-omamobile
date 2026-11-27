// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2022 Broadcom Corporation
 */
#include <linux/errno.h>
#include <linux/types.h>
#include <linux/etherdevice.h>
#include <net/cfg80211.h>
#include <core.h>
#include <bus.h>
#include <fwvid.h>
#include <fwil.h>
#include <fweh.h>
#include <feature.h>
#include <cfg80211.h>
#include <brcmu_wifi.h>
#include <brcmu_d11.h>

#include "vops.h"

/* event definitions */
#define BRCMF_WCC_E_AUTH_START		194
#define BRCMF_WCC_E_LAST		213

/* "assoc_mgr_cmd": the firmware's control of a join in progress */
#define BRCMF_ASSOC_MGR_VERSION_0		0
#define BRCMF_ASSOC_MGR_CMD_PAUSE_ON_EVT	0
#define BRCMF_ASSOC_MGR_CMD_SEND_AUTH		3
#define BRCMF_ASSOC_MGR_PARAMS_EVENT_NONE	0
#define BRCMF_ASSOC_MGR_PARAMS_PAUSE_AUTH_RESP	1

#define BRCMF_DOT11_AUTH_SAE		3

struct brcmf_assoc_mgr_cmd_le {
	__le16 version;
	__le16 length;
	__le16 cmd;
	union {
		__le16 params;
		DECLARE_FLEX_ARRAY(u8, data);
	};
};

struct brcmf_auth_start_evt_le {
	__le16 version;
	__le16 len;
	__le32 ssid_len;
	u8 ssid[IEEE80211_MAX_SSID_LEN];
	u8 bssid[ETH_ALEN];
	u8 pad[2];
	__le32 key_mgmt_suite;
};

static int brcmf_wcc_set_sae_pwd(struct brcmf_if *ifp,
				 struct cfg80211_crypto_settings *crypto)
{
	return brcmf_set_wsec(ifp, crypto->sae_pwd, crypto->sae_pwd_len,
			      BRCMF_WSEC_PASSPHRASE);
}

static const struct brcmf_fweh_event_map brcmf_wcc_event_map = {
	.items = {
		{ BRCMF_E_EXT_AUTH_REQ, BRCMF_WCC_E_AUTH_START },
	},
	.n_items = 1
};

static int brcmf_wcc_alloc_fweh_info(struct brcmf_pub *drvr)
{
	struct brcmf_fweh_info *fweh;

	fweh = kzalloc_flex(*fweh, evt_handler, BRCMF_WCC_E_LAST);
	if (!fweh)
		return -ENOMEM;

	fweh->num_event_codes = BRCMF_WCC_E_LAST;
	drvr->fweh = fweh;
	return 0;
}

static int brcmf_wcc_assoc_pause(struct brcmf_if *ifp, u16 params)
{
	struct brcmf_assoc_mgr_cmd_le cmd = {
		.version = cpu_to_le16(BRCMF_ASSOC_MGR_VERSION_0),
		.length = cpu_to_le16(sizeof(cmd)),
		.cmd = cpu_to_le16(BRCMF_ASSOC_MGR_CMD_PAUSE_ON_EVT),
		.params = cpu_to_le16(params),
	};

	return brcmf_fil_iovar_data_set(ifp, "assoc_mgr_cmd", &cmd, sizeof(cmd));
}

static int brcmf_wcc_mgmt_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
			     struct cfg80211_mgmt_tx_params *params, u64 cookie)
{
	const struct ieee80211_mgmt *mgmt = (const void *)params->buf;
	struct brcmf_cfg80211_vif *vif;
	struct brcmf_assoc_mgr_cmd_le *cmd;
	size_t len = params->len;
	bool ack = true;
	int err;

	vif = container_of(wdev, struct brcmf_cfg80211_vif, wdev);
	if (!brcmf_feat_is_enabled(vif->ifp, BRCMF_FEAT_SAE_EXT) ||
	    len < offsetof(struct ieee80211_mgmt, u) ||
	    !ieee80211_is_auth(mgmt->frame_control))
		return brcmf_cfg80211_mgmt_tx(wiphy, wdev, params, cookie);

	/* The whole frame, its 802.11 header included, follows the command */
	cmd = kzalloc(sizeof(*cmd) + len, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;
	cmd->version = cpu_to_le16(BRCMF_ASSOC_MGR_VERSION_0);
	cmd->length = cpu_to_le16(len);
	cmd->cmd = cpu_to_le16(BRCMF_ASSOC_MGR_CMD_SEND_AUTH);
	memcpy(cmd->data, params->buf, len);

	err = brcmf_fil_iovar_data_set(vif->ifp, "assoc_mgr_cmd", cmd,
				       sizeof(*cmd) + len);
	if (err) {
		bphy_err(vif->ifp->drvr, "auth frame tx failed (%d)\n", err);
		ack = false;
	}
	brcmf_dbg(CONN, "auth frame tx, len %zu, err %d\n", len, err);
	kfree(cmd);

	cfg80211_mgmt_tx_status(wdev, cookie, params->buf, len, ack, GFP_KERNEL);
	return 0;
}

static int brcmf_wcc_external_auth(struct wiphy *wiphy, struct net_device *dev,
				   struct cfg80211_external_auth_params *params)
{
	struct brcmf_if *ifp = netdev_priv(dev);
	struct brcmf_pub *drvr = ifp->drvr;
	int err;

	if (!brcmf_feat_is_enabled(ifp, BRCMF_FEAT_SAE_EXT))
		return -EOPNOTSUPP;

	brcmf_dbg(CONN, "external auth done, status %u\n", params->status);

	if (params->status != WLAN_STATUS_SUCCESS &&
	    params->status != WLAN_STATUS_SAE_HASH_TO_ELEMENT &&
	    params->status != WLAN_STATUS_SAE_PK) {
		bphy_err(drvr, "external auth failed: status %u\n",
			 params->status);
		brcmf_fil_cmd_data_set(ifp, BRCMF_C_DISASSOC, NULL, 0);
		return 0;
	}

	if (params->pmkid && drvr->ops->set_pmksa) {
		struct cfg80211_pmksa pmksa = {
			.bssid = params->bssid,
			.pmkid = params->pmkid,
		};

		err = drvr->ops->set_pmksa(wiphy, dev, &pmksa);
		if (err)
			bphy_err(drvr, "PMKSA from external auth: %d\n", err);
	}

	/* Let the join go on to association */
	err = brcmf_wcc_assoc_pause(ifp, BRCMF_ASSOC_MGR_PARAMS_EVENT_NONE);
	if (err)
		bphy_err(drvr, "resuming the join failed (%d)\n", err);
	return err;
}

static void brcmf_wcc_get_cfg80211_ops(struct brcmf_pub *drvr)
{
	drvr->ops->mgmt_tx = brcmf_wcc_mgmt_tx;
	drvr->ops->external_auth = brcmf_wcc_external_auth;
}

static s32 brcmf_wcc_notify_auth_start(struct brcmf_if *ifp,
				       const struct brcmf_event_msg *e,
				       void *data)
{
	struct brcmf_pub *drvr = ifp->drvr;
	struct brcmf_auth_start_evt_le *evt = data;
	struct cfg80211_external_auth_params params = {};
	s32 err;

	if (!brcmf_feat_is_enabled(ifp, BRCMF_FEAT_SAE_EXT))
		return 0;

	if (e->datalen < offsetof(struct brcmf_auth_start_evt_le,
				  key_mgmt_suite)) {
		bphy_err(drvr, "AUTH_START event too short (%u)\n", e->datalen);
		return -EINVAL;
	}

	params.action = NL80211_EXTERNAL_AUTH_START;
	params.key_mgmt_suite = WLAN_AKM_SUITE_SAE;
	params.status = WLAN_STATUS_SUCCESS;
	params.ssid.ssid_len = min_t(u32, le32_to_cpu(evt->ssid_len),
				     IEEE80211_MAX_SSID_LEN);
	memcpy(params.ssid.ssid, evt->ssid, params.ssid.ssid_len);
	memcpy(params.bssid, is_zero_ether_addr(e->addr) ? evt->bssid : e->addr,
	       ETH_ALEN);

	brcmf_dbg(CONN, "AUTH_START for %pM\n", params.bssid);

	err = cfg80211_external_auth_request(ifp->ndev, &params, GFP_KERNEL);
	if (err) {
		bphy_err(drvr, "external auth request failed (%d)\n", err);
		brcmf_fil_cmd_data_set(ifp, BRCMF_C_DISASSOC, NULL, 0);
		return err;
	}

	/* Hold the join at each of the AP's auth frames until the host is done */
	err = brcmf_wcc_assoc_pause(ifp, BRCMF_ASSOC_MGR_PARAMS_PAUSE_AUTH_RESP);
	if (err)
		bphy_err(drvr, "pausing the join failed (%d)\n", err);
	return 0;
}

static s32 brcmf_wcc_notify_auth(struct brcmf_if *ifp,
				 const struct brcmf_event_msg *e, void *data)
{
	struct brcmf_cfg80211_info *cfg = ifp->drvr->config;
	struct ieee80211_mgmt *frame;
	struct brcmu_chan ch = {};
	u32 hdrlen = offsetof(struct ieee80211_mgmt, u);
	u32 chanspec;
	s32 freq;

	brcmf_dbg(CONN, "AUTH event: auth_type %d status %u len %u\n",
		  e->auth_type, e->status, e->datalen);

	/* The AP's SAE frames come as the body of an auth event */
	if (!brcmf_feat_is_enabled(ifp, BRCMF_FEAT_SAE_EXT) ||
	    e->auth_type != BRCMF_DOT11_AUTH_SAE || !e->datalen)
		return 0;

	if (brcmf_fil_iovar_int_get(ifp, "chanspec", &chanspec))
		return -EIO;
	ch.chspec = chanspec;
	cfg->d11inf.decchspec(&ch);
	freq = ieee80211_channel_to_frequency(ch.control_ch_num,
			ch.band == BRCMU_CHAN_BAND_2G ? NL80211_BAND_2GHZ :
			ch.band == BRCMU_CHAN_BAND_6G ? NL80211_BAND_6GHZ :
							NL80211_BAND_5GHZ);

	frame = kzalloc(hdrlen + e->datalen, GFP_KERNEL);
	if (!frame)
		return -ENOMEM;
	frame->frame_control = cpu_to_le16(IEEE80211_FTYPE_MGMT |
					   IEEE80211_STYPE_AUTH);
	memcpy(frame->da, ifp->mac_addr, ETH_ALEN);
	memcpy(frame->sa, e->addr, ETH_ALEN);
	memcpy(frame->bssid, e->addr, ETH_ALEN);
	memcpy(&frame->u, data, e->datalen);

	cfg80211_rx_mgmt(&ifp->vif->wdev, freq, 0, (u8 *)frame,
			 hdrlen + e->datalen, NL80211_RXMGMT_FLAG_EXTERNAL_AUTH);
	kfree(frame);
	return 0;
}

static void brcmf_wcc_register_event_handlers(struct brcmf_pub *drvr)
{
	/*
	 * External SAE has run on one board only, as its BCM4383's "extsae"
	 * feature: other boards get neither the event map nor the handlers,
	 * so the event mask their firmware is given stays as it was. The map
	 * is set here rather than with the event info, because a PCIe bus
	 * learns its chip only from the firmware's revision info, after the
	 * event info exists.
	 */
	if (!brcmf_feat_6g_sae_board(drvr))
		return;

	drvr->fweh->event_map = &brcmf_wcc_event_map;
	brcmf_fweh_register(drvr, BRCMF_E_EXT_AUTH_REQ,
			    brcmf_wcc_notify_auth_start);
	brcmf_fweh_register(drvr, BRCMF_E_AUTH, brcmf_wcc_notify_auth);
}

const struct brcmf_fwvid_ops brcmf_wcc_ops = {
	.set_sae_password = brcmf_wcc_set_sae_pwd,
	.alloc_fweh_info = brcmf_wcc_alloc_fweh_info,
	.get_cfg80211_ops = brcmf_wcc_get_cfg80211_ops,
	.register_event_handlers = brcmf_wcc_register_event_handlers,
};
