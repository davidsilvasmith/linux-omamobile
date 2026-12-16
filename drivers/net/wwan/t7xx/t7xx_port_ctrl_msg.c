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

				t7xx_port_log_erec_summary(dev,
							   port->port_conf->name,
							   skb->data + sizeof(*ctrl_msg_h),
							   min_t(size_t, payload_len, avail));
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
	bool is_a900a = md->t7xx_dev->chip && md->t7xx_dev->chip->is_a900a;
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
	if ((version != PORT_ENUM_VER &&
	     !(is_a900a && version == PORT_ENUM_VER_A900A_REQ)) ||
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

static bool t7xx_gnss_is_tbl_msg(const u8 *payload, size_t len)
{
	const struct gnss_port_tbl_hdr *hdr;

	BUILD_BUG_ON(sizeof(struct gnss_port_tbl_hdr) != 8);
	BUILD_BUG_ON(sizeof(struct gnss_port_tbl_entry) != 32);

	if (len < sizeof(*hdr))
		return false;

	hdr = (const struct gnss_port_tbl_hdr *)payload;
	return hdr->version == PORT_ENUM_VER_A900A_REQ &&
	       hdr->valid == 1 &&
	       (hdr->cfg_type == GNSS_TBL_CFG_TYPE_ADD ||
		hdr->cfg_type == GNSS_TBL_CFG_TYPE_DEL);
}

static bool t7xx_gnss_is_port_msg(const u8 *payload, size_t len)
{
	const struct port_msg *pmsg = (const struct port_msg *)payload;

	if (len < sizeof(*pmsg))
		return false;

	return le32_to_cpu(pmsg->head_pattern) == PORT_ENUM_HEAD_PATTERN &&
	       le32_to_cpu(pmsg->tail_pattern) == PORT_ENUM_TAIL_PATTERN;
}

static int t7xx_gnss_port_tbl_handler(struct t7xx_modem *md, const u8 *payload,
				      size_t payload_len)
{
	const struct gnss_port_tbl_hdr *hdr =
		(const struct gnss_port_tbl_hdr *)payload;
	struct device *dev = &md->t7xx_dev->pdev->dev;
	size_t tbl_bytes, off;
	unsigned int ok_cnt = 0, miss_cnt = 0;
	char ch_list[256];
	size_t pos = 0;

	tbl_bytes = min_t(size_t, le16_to_cpu(hdr->payload_len),
			  payload_len - sizeof(*hdr));
	ch_list[0] = '\0';

	for (off = sizeof(*hdr);
	     off + sizeof(struct gnss_port_tbl_entry) <= sizeof(*hdr) + tbl_bytes;
	     off += sizeof(struct gnss_port_tbl_entry)) {
		const struct gnss_port_tbl_entry *ent =
			(const struct gnss_port_tbl_entry *)(payload + off);
		bool en_flag = hdr->cfg_type == GNSS_TBL_CFG_TYPE_ADD;
		u16 rx_ch = le16_to_cpu(ent->rx_ch);
		u16 tx_ch = le16_to_cpu(ent->tx_ch);
		bool matched;

		matched = !t7xx_port_proxy_chl_cfg_gnss(md->port_prox,
							rx_ch, tx_ch,
							ent->rxq, ent->txq,
							en_flag);
		if (matched)
			ok_cnt++;
		else
			miss_cnt++;

		if (pos < sizeof(ch_list) - 1)
			pos += scnprintf(ch_list + pos, sizeof(ch_list) - pos,
					 "%s0x%x/0x%x(q%u/%u):%c",
					 pos ? "," : "",
					 rx_ch, tx_ch, ent->rxq, ent->txq,
					 matched ? 'y' : 'n');
	}

	dev_info(dev,
		 "a900a_hs_trace gnss_port_tbl type=%u len=%zu ok=%u miss=%u list=%s\n",
		 hdr->cfg_type, tbl_bytes, ok_cnt, miss_cnt, ch_list);
	return 0;
}

static int t7xx_gnss_ctrl_rx_skb(struct t7xx_port *port, struct t7xx_fsm_ctl *ctl,
				 struct sk_buff *skb)
{
	struct sk_buff *ack_skb = NULL;
	struct ctrl_msg_header *ctrl_msg_h;
	bool send_ack = false;
	u32 msg_id = 0;
	int ret = 0;

	dev_info(port->dev,
		 "a900a_hs_trace gnss_ctrl_rx rx_ch=0x%x len=%u head=%*phN\n",
		 port->port_conf->rx_ch, skb->len,
		 min_t(int, skb->len, 16), skb->data);

	if (skb->len >= sizeof(*ctrl_msg_h)) {
		ctrl_msg_h = (struct ctrl_msg_header *)skb->data;
		msg_id = le32_to_cpu(ctrl_msg_h->ctrl_msg_id);
		if (msg_id == CTL_ID_GNSS_CTRL)
			skb_pull(skb, sizeof(*ctrl_msg_h));
	}

	if (t7xx_gnss_is_tbl_msg(skb->data, skb->len)) {
		ack_skb = skb->len > 0 ? t7xx_port_alloc_skb(skb->len) : NULL;
		if (ack_skb)
			skb_put_data(ack_skb, skb->data, skb->len);

		ret = t7xx_gnss_port_tbl_handler(ctl->md, skb->data, skb->len);
		if (ack_skb && ack_skb->len >= sizeof(struct gnss_port_tbl_hdr)) {
			struct gnss_port_tbl_hdr *ack_hdr =
				(struct gnss_port_tbl_hdr *)ack_skb->data;

			ack_hdr->version = PORT_ENUM_VER_A900A_ACK;
			if (ret)
				ack_hdr->valid = 0;
		}
		send_ack = true;
	} else if (t7xx_gnss_is_port_msg(skb->data, skb->len)) {
		struct port_msg *pmsg = (struct port_msg *)skb->data;
		u32 ver = FIELD_GET(PORT_MSG_VERSION, le32_to_cpu(pmsg->info));

		ack_skb = skb->len > 0 ? t7xx_port_alloc_skb(skb->len) : NULL;
		if (ack_skb)
			skb_put_data(ack_skb, skb->data, skb->len);

		ret = t7xx_port_enum_msg_handler(ctl->md, skb->data, skb->len);
		if (!ret && ack_skb && ver == PORT_ENUM_VER_A900A_REQ) {
			struct port_msg *ack_pmsg = (struct port_msg *)ack_skb->data;
			u32 info = le32_to_cpu(ack_pmsg->info);

			info &= ~PORT_MSG_VERSION;
			info |= FIELD_PREP(PORT_MSG_VERSION,
					   PORT_ENUM_VER_A900A_ACK);
			ack_pmsg->info = cpu_to_le32(info);
		}
		send_ack = true;
	} else if (skb->len >= sizeof(struct t7xx_gnss_ctrl_msg)) {
		ret = t7xx_fsm_gnss_ctrl_msg_handler(ctl->md,
						     skb->data, skb->len);
	}

	if (send_ack && ack_skb) {
		if (t7xx_port_send_skb(port, ack_skb, 0, 0))
			dev_kfree_skb_any(ack_skb);
	} else if (ack_skb) {
		dev_kfree_skb_any(ack_skb);
	}

	dev_kfree_skb_any(skb);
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

	if (port_conf->rx_ch == PORT_CH_GNSS_CTRL_RX)
		return t7xx_gnss_ctrl_rx_skb(port, ctl, skb);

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
	case CTL_ID_HS3_ACK:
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

	case CTL_ID_GNSS_CTRL:
		if (skb->len > 0) {
			struct sk_buff *ack_skb;

			ack_skb = t7xx_ctrl_alloc_skb(skb->len);
			if (ack_skb) {
				skb_put_data(ack_skb, skb->data, skb->len);
				if (t7xx_port_send_skb(port, ack_skb, 0, ex_msg))
					dev_kfree_skb_any(ack_skb);
			}
		}
		skb_pull(skb, sizeof(*ctrl_msg_h));
		if (skb->len >= sizeof(struct t7xx_gnss_ctrl_msg))
			ret = t7xx_fsm_gnss_ctrl_msg_handler(ctl->md, skb->data, skb->len);
		else
			ret = 0;
		dev_kfree_skb_any(skb);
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

int t7xx_fsm_gnss_port_enum_act(struct t7xx_modem *md, bool enable)
{
	static const u16 gnss_user_chs[] = {
		PORT_CH_GNSS_MNLD_RX,
		PORT_CH_GNSS_LBS_RX,
		PORT_CH_GNSS_RAWMEA_RX,
		PORT_CH_GNSS_MPVT_RX,
		PORT_CH_GNSS_META_RX,
		PORT_CH_GNSS_LOG_RX,
	};
	int ret_ctrl;
	size_t i;

	if (!md || !md->port_prox)
		return -ENODEV;

	ret_ctrl = t7xx_port_proxy_chl_enable_disable(md->port_prox,
						      PORT_CH_GNSS_CTRL_RX,
						      enable);
	if (!enable) {
		for (i = 0; i < ARRAY_SIZE(gnss_user_chs); i++)
			t7xx_port_proxy_chl_enable_disable(md->port_prox,
							   gnss_user_chs[i],
							   false);
	}
	return ret_ctrl;
}

#define T7XX_GNSSCTRL_WAKE_FRAME_LEN	12

int t7xx_port_gnss_ctrl_send(struct t7xx_modem *md, u32 cmd)
{
	struct t7xx_gnss_ctrl_msg *msg;
	struct t7xx_port *port;
	struct sk_buff *skb;
	int ret;

	if (!md)
		return -ENODEV;

	port = t7xx_port_proxy_get_gnss_ctrl_port(md->port_prox);
	if (port) {
		/* Match Stock-D1 mtk_common.ko GNSSCTRL 12-zero-byte wake frame */
		skb = t7xx_ctrl_alloc_skb(T7XX_GNSSCTRL_WAKE_FRAME_LEN);
		if (!skb)
			return -ENOMEM;

		skb_put_zero(skb, T7XX_GNSSCTRL_WAKE_FRAME_LEN);
		if (cmd != T7XX_GNSS_CMD_PWR_ON)
			*(__le32 *)skb->data = cpu_to_le32(cmd);

		ret = t7xx_port_send_skb(port, skb, 0, 0);
		if (ret)
			dev_kfree_skb_any(skb);

		return ret;
	}

	port = md->core_ap.ctl_port ? md->core_ap.ctl_port : md->core_md.ctl_port;
	if (!port)
		return -ENODEV;

	skb = t7xx_ctrl_alloc_skb(sizeof(*msg));
	if (!skb)
		return -ENOMEM;

	msg = skb_put(skb, sizeof(*msg));
	msg->cmd = cpu_to_le32(cmd);
	msg->status = 0;

	ret = t7xx_port_send_ctl_skb(port, skb, CTL_ID_GNSS_CTRL, cmd);
	if (ret)
		dev_kfree_skb_any(skb);

	return ret;
}

int t7xx_fsm_gnss_ctrl_msg_handler(struct t7xx_modem *md, void *msg, size_t msg_len)
{
	const struct t7xx_gnss_ctrl_msg *ctrl_msg = msg;
	struct device *dev;
	u32 cmd;

	if (!md || !md->t7xx_dev)
		return -ENODEV;

	if (!msg || msg_len < sizeof(*ctrl_msg))
		return -EINVAL;

	dev = &md->t7xx_dev->pdev->dev;
	cmd = le32_to_cpu(ctrl_msg->cmd);

	switch (cmd) {
	case T7XX_GNSS_CMD_PWR_ON:
		return t7xx_fsm_gnss_enable_act(md);

	case T7XX_GNSS_CMD_PWR_OFF:
		t7xx_fsm_gnss_disable_act(md);
		return 0;

	case T7XX_GNSS_CMD_ENUM_PORTS:
		return t7xx_fsm_gnss_port_enum_act(md, READ_ONCE(md->gnss_enabled));

	default:
		dev_warn(dev, "Unknown GNSS control command: 0x%x\n", cmd);
		return -EINVAL;
	}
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
