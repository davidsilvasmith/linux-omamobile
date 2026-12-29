// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021, MediaTek Inc.
 * Copyright (c) 2021-2022, Intel Corporation.
 *
 * Authors:
 *  Haijun Liu <haijun.liu@mediatek.com>
 *  Ricardo Martinez <ricardo.martinez@linux.intel.com>
 *  Moises Veleta <moises.veleta@intel.com>
 *
 * Contributors:
 *  Amir Hanania <amir.hanania@intel.com>
 *  Chiranjeevi Rapolu <chiranjeevi.rapolu@intel.com>
 *  Eliot Lee <eliot.lee@intel.com>
 *  Sreehari Kancharla <sreehari.kancharla@intel.com>
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>

#include "t7xx_hif_cldma.h"
#include "t7xx_pci.h"
#include "t7xx_port.h"
#include "t7xx_port_proxy.h"
#include "t7xx_state_monitor.h"

#define PORT_MSG_VERSION	GENMASK(31, 16)
#define PORT_MSG_PRT_CNT	GENMASK(15, 0)

struct port_msg {
	__le32	head_pattern;
	__le32	info;
	__le32	tail_pattern;
	__le32	data[];
};

static int port_ctl_send_msg_to_md(struct t7xx_port *port, unsigned int msg, unsigned int ex_msg)
{
	struct sk_buff *skb;
	int ret;

	skb = t7xx_ctrl_alloc_skb(0);
	if (!skb)
		return -ENOMEM;

	ret = t7xx_port_send_ctl_skb(port, skb, msg, ex_msg);
	if (ret)
		dev_kfree_skb_any(skb);

	return ret;
}

static int fsm_ee_message_handler(struct t7xx_port *port, struct t7xx_fsm_ctl *ctl,
				  struct sk_buff *skb)
{
	struct ctrl_msg_header *ctrl_msg_h = (struct ctrl_msg_header *)skb->data;
	struct device *dev = &ctl->md->t7xx_dev->pdev->dev;
	enum md_state md_state;
	int ret = -EINVAL;

	md_state = t7xx_fsm_get_md_state(ctl);
	if (md_state != MD_STATE_EXCEPTION) {
		dev_err(dev, "Receive invalid MD_EX %x when MD state is %d\n",
			ctrl_msg_h->ex_msg, md_state);
		return -EINVAL;
	}

	switch (le32_to_cpu(ctrl_msg_h->ctrl_msg_id)) {
	case CTL_ID_MD_EX:
		if (le32_to_cpu(ctrl_msg_h->ex_msg) != MD_EX_CHK_ID) {
			dev_err(dev, "Receive invalid MD_EX %x\n", ctrl_msg_h->ex_msg);
			break;
		}

		if (skb->len > sizeof(*ctrl_msg_h) && !skb_linearize(skb)) {
			u32 payload_len = le32_to_cpu(ctrl_msg_h->data_length);
			size_t avail = skb->len - sizeof(*ctrl_msg_h);

			t7xx_port_capture_ex_summary(ctl->md->t7xx_dev,
						     "excp_ctrl",
						     skb->data + sizeof(*ctrl_msg_h),
						     min_t(size_t, payload_len ?
							   payload_len : avail, avail));
		}

		ret = port_ctl_send_msg_to_md(port, CTL_ID_MD_EX, MD_EX_CHK_ID);
		if (ret) {
			dev_err(dev, "Failed to send exception message to modem\n");
			break;
		}

		ret = t7xx_fsm_append_event(ctl, FSM_EVENT_MD_EX, NULL, 0);
		if (ret)
			dev_err(dev, "Failed to append Modem Exception event");

		break;

	case CTL_ID_MD_EX_ACK:
		if (le32_to_cpu(ctrl_msg_h->ex_msg) != MD_EX_CHK_ACK_ID) {
			dev_err(dev, "Receive invalid MD_EX_ACK %x\n", ctrl_msg_h->ex_msg);
			break;
		}

		if (skb->len > sizeof(*ctrl_msg_h)) {
			u32 payload_len = le32_to_cpu(ctrl_msg_h->data_length);

			if (!skb_linearize(skb)) {
				size_t avail = skb->len - sizeof(*ctrl_msg_h);

				t7xx_port_capture_ex_summary(ctl->md->t7xx_dev,
							     port->port_conf->name,
							     skb->data + sizeof(*ctrl_msg_h),
							     min_t(size_t, payload_len ?
								   payload_len : avail, avail));
			}
		}

		ret = t7xx_fsm_append_event(ctl, FSM_EVENT_MD_EX_REC_OK, NULL, 0);
		if (ret)
			dev_err(dev, "Failed to append Modem Exception Received event");

		break;

	case CTL_ID_MD_EX_PASS:
		ret = t7xx_fsm_append_event(ctl, FSM_EVENT_MD_EX_PASS, NULL, 0);
		if (ret)
			dev_err(dev, "Failed to append Modem Exception Passed event");

		break;

	case CTL_ID_DRV_VER_ERROR:
		dev_err(dev, "AP/MD driver version mismatch\n");
	}

	return ret;
}

/**
 * t7xx_port_enum_msg_handler() - Parse the port enumeration message to create/remove nodes.
 * @md: Modem context.
 * @msg: Message.
 * @msg_len:	Length of @msg in bytes.
 *
 * Used to control create/remove device node.
 *
 * Return:
 * * 0		- Success.
 * * -EFAULT	- Message check failure.
 */
int t7xx_port_enum_msg_handler(struct t7xx_modem *md, void *msg, size_t msg_len)
{
	struct device *dev = &md->t7xx_dev->pdev->dev;
	unsigned int version, port_count, i;
	unsigned int ok_ports = 0, miss_ports = 0;
	struct port_msg *port_msg = msg;
	u64 ts_ns = ktime_get_ns();

	char ch_list[384];
	size_t pos = 0;

	if (msg_len < sizeof(*port_msg)) {
		dev_err(dev, "Port enum msg too short for header: need %zu, have %zu\n",
			sizeof(*port_msg), msg_len);
		dev_info(dev,
			 "a900a_hs_trace port_enum t_ns=%llu msg_len=%zu ret=-EINVAL\n",
			 (unsigned long long)ts_ns, msg_len);
		return -EINVAL;
	}

	version = FIELD_GET(PORT_MSG_VERSION, le32_to_cpu(port_msg->info));
	if (version != PORT_ENUM_VER ||
	    le32_to_cpu(port_msg->head_pattern) != PORT_ENUM_HEAD_PATTERN ||
	    le32_to_cpu(port_msg->tail_pattern) != PORT_ENUM_TAIL_PATTERN) {
		dev_err(dev, "Invalid port control message %x:%x:%x\n",
			version, le32_to_cpu(port_msg->head_pattern),
			le32_to_cpu(port_msg->tail_pattern));
		dev_info(dev,
			 "a900a_hs_trace port_enum t_ns=%llu ver=0x%x head=0x%x tail=0x%x ret=-EFAULT\n",
			 (unsigned long long)ts_ns, version,
			 le32_to_cpu(port_msg->head_pattern),
			 le32_to_cpu(port_msg->tail_pattern));
		return -EFAULT;
	}

	port_count = FIELD_GET(PORT_MSG_PRT_CNT, le32_to_cpu(port_msg->info));

	if (msg_len < struct_size(port_msg, data, port_count)) {
		dev_err(dev, "Port enum msg too short: need %zu, have %zu\n",
			struct_size(port_msg, data, port_count), msg_len);
		dev_info(dev,
			 "a900a_hs_trace port_enum t_ns=%llu port_count=%u msg_len=%zu ret=-EINVAL\n",
			 (unsigned long long)ts_ns, port_count, msg_len);
		return -EINVAL;
	}

	ch_list[0] = '\0';
	for (i = 0; i < port_count; i++) {
		u32 port_info = le32_to_cpu(port_msg->data[i]);
		unsigned int ch_id;
		bool en_flag;
		bool matched;

		ch_id = FIELD_GET(PORT_INFO_CH_ID, port_info);
		en_flag = port_info & PORT_INFO_ENFLG;
		matched = !t7xx_port_proxy_chl_enable_disable(md->port_prox, ch_id, en_flag);
		if (!matched) {
			miss_ports++;
			dev_dbg(dev, "Port:%x not found\n", ch_id);
		} else {
			ok_ports++;
		}
		if (md->t7xx_dev->chip && md->t7xx_dev->chip->is_a900a &&
		    pos < sizeof(ch_list) - 1)
			pos += scnprintf(ch_list + pos, sizeof(ch_list) - pos,
					 "%s0x%x:%d:%c", pos ? "," : "",
					 ch_id, en_flag, matched ? 'y' : 'n');
	}

	dev_info(dev,
		 "a900a_hs_trace port_enum t_ns=%llu msg_len=%zu ver=0x%x port_count=%u ok=%u miss=%u ret=0\n",
		 (unsigned long long)ts_ns, msg_len, version, port_count,
		 ok_ports, miss_ports);
	if (md->t7xx_dev->chip && md->t7xx_dev->chip->is_a900a)
		dev_info(dev,
			 "a900a_hs_trace port_enum_chs t_ns=%llu list=%s\n",
			 (unsigned long long)ts_ns, ch_list);
	return 0;
}

static bool t7xx_ctrl_hs34_active(struct t7xx_port *port)
{
	struct t7xx_pci_dev *t7xx_dev = port->t7xx_dev;

	return t7xx_dev && t7xx_dev->chip && t7xx_dev->chip->is_a900a &&
	       t7xx_a900a_hs34_enabled();
}

/**
 * t7xx_port_hs4_msg_handler() - Record the MD handshake 4 notification.
 * @port: Control port the message arrived on.
 *
 * HS4 has no payload. Only the MD control channel takes part in HS4; the
 * notification is ignored on the sAP control channel.
 */
static void t7xx_port_hs4_msg_handler(struct t7xx_port *port)
{
	struct t7xx_modem *md = port->t7xx_dev->md;

	if (port->port_conf->rx_ch != PORT_CH_CONTROL_RX || !t7xx_ctrl_hs34_active(port))
		return;

	WRITE_ONCE(md->core_md.hs4_done, true);
	wake_up(&md->fsm_ctl->async_hk_wq);
}

/**
 * t7xx_port_unified_cfg_handler() - Answer a unified port configuration request.
 * @port: Control port the request arrived on.
 * @ex_msg: ex_msg field of the request, echoed back.
 * @data: Payload following the control message header.
 * @len: Payload length in bytes.
 *
 * The request carries a port_cfg_header followed by channel or HIF queue
 * descriptions. The static port table already describes every channel the
 * driver serves, so channel and HIF descriptions are accepted and answered
 * with msg_type RESPONSE while recording advertised CLDMA1 queue 4 and queue 7
 * MTUs. RPC, FS and SYSMSG descriptions are declined by clearing is_enable.
 * The payload is echoed back to the modem with the same control message ID.
 *
 * Return: 0 on success or a negative error code.
 */
static int t7xx_port_unified_cfg_handler(struct t7xx_port *port, u32 ex_msg,
					 const u8 *data, size_t len)
{
	struct t7xx_pci_dev *t7xx_dev = port->t7xx_dev;
	struct port_cfg_header *hdr;
	size_t cfg_len, off;
	struct sk_buff *skb;
	int ret = 0;

	if (len < sizeof(*hdr))
		return -EPROTO;

	skb = t7xx_ctrl_alloc_skb(len);
	if (!skb)
		return -ENOMEM;

	hdr = skb_put_data(skb, data, len);
	cfg_len = min_t(size_t, le16_to_cpu(hdr->cfg_len), len - sizeof(*hdr));

	if (hdr->msg_type != PORT_CFG_MSG_REQUEST || hdr->is_enable != 1) {
		ret = -EPROTO;
	} else {
		switch (hdr->cfg_type) {
		case PORT_CFG_TYPE_CH_INFO:
			hdr->msg_type = PORT_CFG_MSG_RESPONSE;
			break;

		case PORT_CFG_TYPE_HIF_INFO:
			for (off = 0; off + sizeof(struct port_cfg_hif_info) <= cfg_len;
			     off += sizeof(struct port_cfg_hif_info)) {
				const struct port_cfg_hif_info *hif =
					(const void *)(hdr->data + off);
				u32 dl_mtu = le32_to_cpu(hif->dl_hw_queue_mtu);
				u32 ul_mtu = le32_to_cpu(hif->ul_hw_queue_mtu);

				if (hif->peer_id == PORT_CFG_HIF_PEER_CLDMA1) {
					if (hif->dl_hw_queue == CLDMA_Q_IDX_MDRFS)
						WRITE_ONCE(t7xx_dev->hif_q4_dl_mtu, dl_mtu);
					if (hif->ul_hw_queue == CLDMA_Q_IDX_MDRFS)
						WRITE_ONCE(t7xx_dev->hif_q4_ul_mtu, ul_mtu);
					if (hif->dl_hw_queue == 7)
						WRITE_ONCE(t7xx_dev->hif_q7_dl_mtu, dl_mtu);
					if (hif->ul_hw_queue == 7)
						WRITE_ONCE(t7xx_dev->hif_q7_ul_mtu, ul_mtu);
					if ((hif->dl_hw_queue == CLDMA_Q_IDX_MDRFS ||
					     hif->ul_hw_queue == CLDMA_Q_IDX_MDRFS) &&
					    t7xx_a900a_q4_63k_enabled() &&
					    (dl_mtu < CLDMA_MDRFS_63K_BUFF_SZ ||
					     ul_mtu < CLDMA_MDRFS_63K_BUFF_SZ))
						dev_warn_once(port->dev,
							      "a900a_hs_trace q4_jumbo_blocked dl_mtu=%u ul_mtu=%u min=%u\n",
							      dl_mtu, ul_mtu,
							      CLDMA_MDRFS_63K_BUFF_SZ);
				}

				dev_info(port->dev,
					 "a900a_hs_trace unified_port_cfg hif dlq=%u ulq=%u peer=%u dl_mtu=%u ul_mtu=%u\n",
					 hif->dl_hw_queue, hif->ul_hw_queue, hif->peer_id,
					 dl_mtu, ul_mtu);
			}
			hdr->msg_type = PORT_CFG_MSG_RESPONSE;
			break;

		case PORT_CFG_TYPE_RPC:
		case PORT_CFG_TYPE_FS:
		case PORT_CFG_TYPE_SYSMSG:
			hdr->is_enable = 0;
			break;

		default:
			hdr->is_enable = 0;
			ret = -EPROTO;
			break;
		}
	}

	atomic_inc(&t7xx_dev->unified_port_cfg_cnt);
	dev_info(port->dev,
		 "a900a_hs_trace unified_port_cfg type=%u msg=%u en=%u cfg_len=%zu len=%zu ret=%d\n",
		 hdr->cfg_type, hdr->msg_type, hdr->is_enable, cfg_len, len, ret);

	if (t7xx_port_send_ctl_skb(port, skb, CTL_ID_UNIFIED_PORT_CFG, ex_msg)) {
		dev_kfree_skb_any(skb);
		return -EIO;
	}

	return ret;
}

static int control_msg_handler(struct t7xx_port *port, struct sk_buff *skb)
{
	const struct t7xx_port_conf *port_conf = port->port_conf;
	struct t7xx_fsm_ctl *ctl = port->t7xx_dev->md->fsm_ctl;
	struct ctrl_msg_header *ctrl_msg_h;
	u32 msg_id, ex_msg, data_len;
	u64 ts_ns = ktime_get_ns();
	int ret = 0;

	ctrl_msg_h = (struct ctrl_msg_header *)skb->data;
	msg_id = le32_to_cpu(ctrl_msg_h->ctrl_msg_id);
	ex_msg = le32_to_cpu(ctrl_msg_h->ex_msg);
	data_len = le32_to_cpu(ctrl_msg_h->data_length);
	switch (msg_id) {
	case CTL_ID_HS2_MSG:
		skb_pull(skb, sizeof(*ctrl_msg_h));

		if (port_conf->rx_ch == PORT_CH_CONTROL_RX ||
		    port_conf->rx_ch == PORT_CH_AP_CONTROL_RX) {
			int event = port_conf->rx_ch == PORT_CH_CONTROL_RX ?
				    FSM_EVENT_MD_HS2 : FSM_EVENT_AP_HS2;

			ret = t7xx_fsm_append_event(ctl, event, skb->data,
						    le32_to_cpu(ctrl_msg_h->data_length));
			if (ret)
				dev_err(port->dev, "Failed to append Handshake 2 event");
		}

		dev_kfree_skb_any(skb);
		break;

	case CTL_ID_HS3_MSG:
		dev_kfree_skb_any(skb);
		break;

	case CTL_ID_HS4_MSG:
		t7xx_port_hs4_msg_handler(port);
		dev_kfree_skb_any(skb);
		break;

	case CTL_ID_UNIFIED_PORT_CFG:
		if (!t7xx_ctrl_hs34_active(port)) {
			ret = -EINVAL;
			dev_err(port->dev, "Unknown control message ID to FSM %x\n", msg_id);
		} else {
			skb_pull(skb, sizeof(*ctrl_msg_h));
			ret = t7xx_port_unified_cfg_handler(port, ex_msg, skb->data, skb->len);
		}
		dev_kfree_skb_any(skb);
		break;

	case CTL_ID_MD_EX:
	case CTL_ID_MD_EX_ACK:
	case CTL_ID_MD_EX_PASS:
	case CTL_ID_DRV_VER_ERROR:
		ret = fsm_ee_message_handler(port, ctl, skb);
		dev_kfree_skb_any(skb);
		break;

	case CTL_ID_PORT_ENUM:
		skb_pull(skb, sizeof(*ctrl_msg_h));
		ret = t7xx_port_enum_msg_handler(ctl->md, (struct port_msg *)skb->data, skb->len);
		if (!ret)
			ret = port_ctl_send_msg_to_md(port, CTL_ID_PORT_ENUM, 0);
		else
			ret = port_ctl_send_msg_to_md(port, CTL_ID_PORT_ENUM,
						      PORT_ENUM_VER_MISMATCH);

		break;

	default:
		ret = -EINVAL;
		dev_err(port->dev, "Unknown control message ID to FSM %x\n",
			le32_to_cpu(ctrl_msg_h->ctrl_msg_id));
		break;
	}

	dev_info(port->dev,
		 "a900a_hs_trace ctrl_msg t_ns=%llu port=%s rx_ch=0x%x msg_id=0x%x ex_msg=0x%x data_len=%u ret=%d\n",
		 (unsigned long long)ts_ns, port_conf->name, port_conf->rx_ch,
		 msg_id, ex_msg, data_len, ret);

	if (ret)
		dev_err(port->dev, "%s control message handle error: %d\n", port_conf->name, ret);

	return ret;
}

static int port_ctl_rx_thread(void *arg)
{
	while (!kthread_should_stop()) {
		struct t7xx_port *port = arg;
		struct sk_buff *skb;
		unsigned long flags;

		spin_lock_irqsave(&port->rx_wq.lock, flags);
		if (skb_queue_empty(&port->rx_skb_list) &&
		    wait_event_interruptible_locked_irq(port->rx_wq,
							!skb_queue_empty(&port->rx_skb_list) ||
							kthread_should_stop())) {
			spin_unlock_irqrestore(&port->rx_wq.lock, flags);
			continue;
		}
		if (kthread_should_stop()) {
			spin_unlock_irqrestore(&port->rx_wq.lock, flags);
			break;
		}
		skb = __skb_dequeue(&port->rx_skb_list);
		spin_unlock_irqrestore(&port->rx_wq.lock, flags);

		control_msg_handler(port, skb);
	}

	return 0;
}

static int port_ctl_init(struct t7xx_port *port)
{
	const struct t7xx_port_conf *port_conf = port->port_conf;

	port->thread = kthread_run(port_ctl_rx_thread, port, "%s", port_conf->name);
	if (IS_ERR(port->thread)) {
		dev_err(port->dev, "Failed to start port control thread\n");
		return PTR_ERR(port->thread);
	}

	port->rx_length_th = CTRL_QUEUE_MAXLEN;
	return 0;
}

static void port_ctl_uninit(struct t7xx_port *port)
{
	unsigned long flags;
	struct sk_buff *skb;

	if (port->thread)
		kthread_stop(port->thread);

	spin_lock_irqsave(&port->rx_wq.lock, flags);
	port->rx_length_th = 0;
	while ((skb = __skb_dequeue(&port->rx_skb_list)) != NULL)
		dev_kfree_skb_any(skb);
	spin_unlock_irqrestore(&port->rx_wq.lock, flags);
}

struct port_ops ctl_port_ops = {
	.init = port_ctl_init,
	.recv_skb = t7xx_port_enqueue_skb,
	.uninit = port_ctl_uninit,
};
