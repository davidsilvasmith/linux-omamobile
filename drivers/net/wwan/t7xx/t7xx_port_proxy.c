// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021, MediaTek Inc.
 * Copyright (c) 2021-2022, Intel Corporation.
 *
 * Authors:
 *  Amir Hanania <amir.hanania@intel.com>
 *  Haijun Liu <haijun.liu@mediatek.com>
 *  Moises Veleta <moises.veleta@intel.com>
 *  Ricardo Martinez <ricardo.martinez@linux.intel.com>
 *
 * Contributors:
 *  Andy Shevchenko <andriy.shevchenko@linux.intel.com>
 *  Chandrashekar Devegowda <chandrashekar.devegowda@intel.com>
 *  Chiranjeevi Rapolu <chiranjeevi.rapolu@intel.com>
 *  Eliot Lee <eliot.lee@intel.com>
 *  Sreehari Kancharla <sreehari.kancharla@intel.com>
 */

#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gfp.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/poll.h>
#include <linux/pm_runtime.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/wwan.h>

#include "t7xx_hif_cldma.h"
#include "t7xx_modem_ops.h"
#include "t7xx_port.h"
#include "t7xx_port_proxy.h"
#include "t7xx_state_monitor.h"

#define Q_IDX_CTRL			0
#define Q_IDX_MBIM_MIPC		2
#define Q_IDX_ADB			3
#define Q_IDX_MD_RFS			4
#define Q_IDX_AT_CMD			5
#define Q_IDX_GCCI0			6
#define Q_IDX_AP_RFS			7
#define Q_IDX_GNSS_CTRL			0

#define INVALID_SEQ_NUM			GENMASK(15, 0)

#define for_each_proxy_port(i, p, proxy)	\
	for (i = 0, (p) = &(proxy)->ports[i];	\
	     i < (proxy)->port_count;		\
	     i++, (p) = &(proxy)->ports[i])

#define T7XX_MAX_POSSIBLE_PORTS_NUM	\
	(max(ARRAY_SIZE(t7xx_port_conf), ARRAY_SIZE(t7xx_early_port_conf)))

#define T7XX_SAPRFS_TLV_MAGIC		0x12345678U
#define T7XX_SAPRFS_TLV_TYPE_NESTED	0x0010U
#define T7XX_SAPRFS_MAX_FRAME_LEN	(2048U * 1024U)
#define T7XX_SAPRFS_TX_CHUNK_MAX	3456U
#define T7XX_MDRFS_OP_MIN		0x00001000U
#define T7XX_MDRFS_OP_MAX		0x000010ffU
#define T7XX_MDRFS_MAX_IOVS		64U
#define T7XX_RFS_RX_QUEUE_MAXLEN	256

static bool t7xx_saprfs_expected_len(const u8 *data, unsigned int len, u32 *out_len)
{
	u32 magic, cnt, off, i;

	if (len < 12)
		return false;

	magic = get_unaligned_le32(data);
	cnt = get_unaligned_le32(data + 4);
	if (magic != T7XX_SAPRFS_TLV_MAGIC)
		return false;

	if (!cnt) {
		*out_len = 12;
		return true;
	}

	off = 12;
	for (i = 0; i < cnt; i++) {
		u32 item_len;

		if (off + 8 > len)
			return false;

		item_len = get_unaligned_le32(data + off + 4);
		if (off + 8 > T7XX_SAPRFS_MAX_FRAME_LEN ||
		    item_len > T7XX_SAPRFS_MAX_FRAME_LEN - off - 8)
			return false;

		off += 8 + item_len;
		if (i + 1 < cnt && off >= len)
			return false;
	}

	*out_len = off;
	return true;
}

static bool t7xx_saprfs_is_outer_frame_hdr(const u8 *data, unsigned int len)
{
	if (len < 20)
		return false;

	return get_unaligned_le32(data) == T7XX_SAPRFS_TLV_MAGIC &&
	       get_unaligned_le32(data + 4) == 1 &&
	       get_unaligned_le32(data + 8) == 1 &&
	       get_unaligned_le16(data + 14) == T7XX_SAPRFS_TLV_TYPE_NESTED;
}

/*
 * MDRFS RX frame layout from Stock D1 md_rfs:
 *   <II op (0x1000..0x10ff), iov_cnt>, followed by iov_cnt * (<I len> + align4(len)).
 * Continuation fragments over >3456B data repeat the 4-byte op prefix.
 */
static bool t7xx_mdrfs_expected_len(const u8 *data, unsigned int len, u32 *out_len)
{
	u32 op, iov_cnt, off, i;

	if (len < 8)
		return false;

	op = get_unaligned_le32(data);
	iov_cnt = get_unaligned_le32(data + 4);
	if (op < T7XX_MDRFS_OP_MIN || op > T7XX_MDRFS_OP_MAX ||
	    iov_cnt > T7XX_MDRFS_MAX_IOVS)
		return false;

	if (!iov_cnt) {
		*out_len = 8;
		return len == 8;
	}

	off = 8;
	for (i = 0; i < iov_cnt; i++) {
		u32 item_len, padded_len;

		if (off + 4 > len)
			return false;

		item_len = get_unaligned_le32(data + off);
		if (item_len > T7XX_SAPRFS_MAX_FRAME_LEN - 3)
			return false;
		padded_len = ALIGN(item_len, 4);
		if (off + 4 > T7XX_SAPRFS_MAX_FRAME_LEN ||
		    padded_len > T7XX_SAPRFS_MAX_FRAME_LEN - off - 4)
			return false;

		off += 4 + padded_len;
		if (i + 1 < iov_cnt && off >= len)
			return false;
	}

	*out_len = off;
	return true;
}

static int t7xx_rfs_copy_skb_to_user(char __user *buf, const struct sk_buff *skb)
{
	unsigned int headlen = skb_headlen(skb);
	struct sk_buff *frag;
	size_t off = 0;

	if (headlen) {
		if (copy_to_user(buf, skb->data, headlen))
			return -EFAULT;
		off += headlen;
	}

	skb_walk_frags(skb, frag) {
		if (!frag->len)
			continue;

		if (copy_to_user(buf + off, frag->data, frag->len))
			return -EFAULT;
		off += frag->len;
	}

	return 0;
}

static bool t7xx_port_needs_rpm(const struct t7xx_port_conf *port_conf)
{
	return port_conf->path_id == CLDMA_ID_GNSS ||
	       port_conf->rx_ch == PORT_CH_AP_GCCI0_RX;
}

static int t7xx_port_rfs_open(struct inode *inode, struct file *file)
{
	struct miscdevice *mdev = file->private_data;
	struct t7xx_rfs_node *node = container_of(mdev, struct t7xx_rfs_node, miscdev);
	struct t7xx_port *port = READ_ONCE(node->port);
	int ret;

	if (!port || !READ_ONCE(node->registered))
		return -ENODEV;

	if (t7xx_port_needs_rpm(port->port_conf)) {
		ret = pm_runtime_resume_and_get(port->dev);
		if (ret < 0)
			return ret;
	}

	ret = nonseekable_open(inode, file);
	if (ret) {
		if (t7xx_port_needs_rpm(port->port_conf))
			pm_runtime_put_autosuspend(port->dev);
		return ret;
	}

	file->private_data = port;
	atomic_inc(&port->usage_cnt);
	return 0;
}

static int t7xx_port_rfs_release(struct inode *inode, struct file *file)
{
	struct t7xx_port *port = file->private_data;

	if (port) {
		atomic_dec(&port->usage_cnt);
		if (t7xx_port_needs_rpm(port->port_conf))
			pm_runtime_put_autosuspend(port->dev);
	}

	return 0;
}

static ssize_t t7xx_port_rfs_read(struct file *file, char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct t7xx_port *port = file->private_data;
	struct sk_buff *skb;
	ssize_t total;
	int ret;

	if (!port || !READ_ONCE(port->rfs.primary.registered))
		return -ENODEV;

	while (skb_queue_empty(&port->rx_skb_list)) {
		if (!READ_ONCE(port->rfs.primary.registered))
			return -ENODEV;

		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;

		ret = wait_event_interruptible(port->rx_wq,
					       !skb_queue_empty(&port->rx_skb_list) ||
					       !READ_ONCE(port->rfs.primary.registered));
		if (ret)
			return ret;
	}

	skb = skb_dequeue(&port->rx_skb_list);
	if (!skb)
		return -EAGAIN;

	if (count < skb->len) {
		skb_queue_head(&port->rx_skb_list, skb);
		return -EMSGSIZE;
	}

	ret = t7xx_rfs_copy_skb_to_user(buf, skb);
	if (ret < 0) {
		dev_kfree_skb(skb);
		return ret;
	}

	total = skb->len;
	consume_skb(skb);
	return total;
}

static ssize_t t7xx_port_rfs_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	struct t7xx_port *port = file->private_data;
	const struct t7xx_port_conf *port_conf;
	struct t7xx_pci_dev *t7xx_dev;
	unsigned int mtu, max_payload, chunk_max, idx;
	bool is_saprfs, is_mdrfs;
	__le32 md_op = 0;
	size_t offset = 0;
	int ret;

	if (!port || !READ_ONCE(port->rfs.primary.registered))
		return -ENODEV;

	port_conf = port->port_conf;
	t7xx_dev = port->t7xx_dev;
	mtu = t7xx_get_port_mtu(port);
	max_payload = mtu > sizeof(struct ccci_header) ?
		      mtu - sizeof(struct ccci_header) : 0;
	if (!count || !max_payload || count > T7XX_SAPRFS_MAX_FRAME_LEN)
		return -EMSGSIZE;

	is_saprfs = port_conf->tx_ch == PORT_CH_AP_RFS_TX;
	is_mdrfs = port_conf->tx_ch == PORT_CH_MD_RFS_TX;
	chunk_max = max_payload;
	if ((is_saprfs || is_mdrfs) && chunk_max > T7XX_SAPRFS_TX_CHUNK_MAX)
		chunk_max = T7XX_SAPRFS_TX_CHUNK_MAX;
	if (is_mdrfs && count > sizeof(md_op) && max_payload <= sizeof(md_op))
		return -EMSGSIZE;

	idx = port_conf->path_id == CLDMA_ID_MD ? 0 : 1;

	while (offset < count) {
		size_t data_chunk, prefix_len = 0;
		unsigned int pkt_header = 0;
		struct sk_buff *skb;
		u32 word0 = 0;

		if (is_mdrfs && count > sizeof(md_op)) {
			if (!offset) {
				size_t first_cap = min_t(size_t, max_payload,
							 sizeof(md_op) + chunk_max);

				data_chunk = min_t(size_t, count, first_cap);
			} else {
				prefix_len = sizeof(md_op);
				data_chunk = min_t(size_t, count - offset,
						   min_t(size_t,
							 max_payload - sizeof(md_op),
							 chunk_max));
			}
			if (offset + data_chunk < count)
				pkt_header = BIT(31);
		} else {
			data_chunk = min_t(size_t, count - offset, chunk_max);
		}

		skb = t7xx_port_alloc_skb(prefix_len + data_chunk);
		if (!skb)
			return offset ? (ssize_t)offset : -ENOMEM;

		if (prefix_len)
			memcpy(skb_put(skb, prefix_len), &md_op, prefix_len);

		if (copy_from_user(skb_put(skb, data_chunk), buf + offset, data_chunk)) {
			dev_kfree_skb(skb);
			return offset ? (ssize_t)offset : -EFAULT;
		}

		if (!offset) {
			if (skb->len >= sizeof(md_op)) {
				memcpy(&md_op, skb->data, sizeof(md_op));
				word0 = le32_to_cpu(md_op);
			}

			atomic_inc(&t7xx_dev->rfs_tx_cnt[idx]);
			t7xx_dev->rfs_last_tx_op[idx] = word0;
			if (atomic_read(&t7xx_dev->rfs_tx_cnt[idx]) <= 8)
				dev_info(port->dev,
					 "a900a_hs_trace rfs_tx port=%s tx_ch=0x%x len=%zu op=0x%08x cnt=%d head=%*ph\n",
					 port_conf->name, port_conf->tx_ch,
					 count, word0,
					 atomic_read(&t7xx_dev->rfs_tx_cnt[idx]),
					 min_t(int, skb->len, 48), skb->data);
		}

		ret = t7xx_port_send_skb(port, skb, pkt_header, 0);
		if (ret) {
			dev_err_ratelimited(port->dev,
					    "a900a_hs_trace rfs_tx err port=%s len=%zu off=%zu ret=%d\n",
					    port_conf->name, count, offset, ret);
			dev_kfree_skb(skb);
			return offset ? (ssize_t)offset : ret;
		}

		offset += data_chunk;
	}

	return count;
}

static __poll_t t7xx_port_rfs_poll(struct file *file, poll_table *wait)
{
	struct t7xx_port *port = file->private_data;
	__poll_t mask = 0;

	if (!port)
		return EPOLLERR;

	poll_wait(file, &port->rx_wq, wait);
	if (!READ_ONCE(port->rfs.primary.registered))
		return EPOLLERR | EPOLLHUP;

	if (!skb_queue_empty(&port->rx_skb_list))
		mask |= EPOLLIN | EPOLLRDNORM;

	mask |= EPOLLOUT | EPOLLWRNORM;
	return mask;
}

static const struct file_operations t7xx_rfs_fops = {
	.owner = THIS_MODULE,
	.open = t7xx_port_rfs_open,
	.release = t7xx_port_rfs_release,
	.read = t7xx_port_rfs_read,
	.write = t7xx_port_rfs_write,
	.poll = t7xx_port_rfs_poll,
	.llseek = noop_llseek,
};

static int t7xx_rfs_register_node(struct t7xx_port *port,
				  struct t7xx_rfs_node *node, char *name)
{
	int ret;

	if (!name)
		return -ENOMEM;

	node->port = port;
	node->miscdev.minor = MISC_DYNAMIC_MINOR;
	node->miscdev.name = name;
	node->miscdev.fops = &t7xx_rfs_fops;
	node->miscdev.mode = 0600;
	ret = misc_register(&node->miscdev);
	if (ret) {
		dev_err(port->dev, "Failed to register %s miscdev: %d\n",
			name, ret);
		kfree(name);
		node->miscdev.name = NULL;
		node->port = NULL;
		return ret;
	}

	WRITE_ONCE(node->registered, true);
	return 0;
}

static void t7xx_rfs_unregister_node(struct t7xx_rfs_node *node)
{
	if (!node->miscdev.name)
		return;

	WRITE_ONCE(node->registered, false);
	misc_deregister(&node->miscdev);
	kfree(node->miscdev.name);
	node->miscdev.name = NULL;
	node->port = NULL;
}

static int t7xx_port_rfs_init(struct t7xx_port *port)
{
	const struct t7xx_port_conf *port_conf = port->port_conf;
	char *name;
	int ret;

	if (READ_ONCE(port->rfs.primary.registered))
		return 0;

	port->rx_length_th = T7XX_RFS_RX_QUEUE_MAXLEN;
	name = port_conf->dev_name ?
	       kstrdup(port_conf->dev_name, GFP_KERNEL) :
	       kasprintf(GFP_KERNEL, "t7xx_%s", port_conf->name);
	ret = t7xx_rfs_register_node(port, &port->rfs.primary, name);
	if (ret)
		return ret;

	if (port_conf->alias_dev_name) {
		name = kstrdup(port_conf->alias_dev_name, GFP_KERNEL);
		if (t7xx_rfs_register_node(port, &port->rfs.alias, name))
			dev_warn(port->dev,
				 "GNSS alias /dev/%s unavailable; primary /dev/%s active\n",
				 port_conf->alias_dev_name,
				 port->rfs.primary.miscdev.name);
	}

	dev_info(port->dev, "a900a_hs_trace rfs_init dev=/dev/%s rx_ch=0x%x tx_ch=0x%x\n",
		 port->rfs.primary.miscdev.name, port_conf->rx_ch,
		 port_conf->tx_ch);
	return 0;
}

static void t7xx_port_rfs_uninit(struct t7xx_port *port)
{
	struct sk_buff *reasm;
	unsigned long flags;

	if (!READ_ONCE(port->rfs.primary.registered) &&
	    !READ_ONCE(port->rfs.alias.registered))
		return;

	WRITE_ONCE(port->rfs.alias.registered, false);
	WRITE_ONCE(port->rfs.primary.registered, false);
	wake_up_interruptible_all(&port->rx_wq);
	t7xx_rfs_unregister_node(&port->rfs.alias);
	t7xx_rfs_unregister_node(&port->rfs.primary);

	spin_lock_irqsave(&port->port_update_lock, flags);
	reasm = port->rfs.rx_reasm_head;
	port->rfs.rx_reasm_head = NULL;
	port->rfs.rx_reasm_tail = NULL;
	port->rfs.rx_reasm_expected = 0;
	spin_unlock_irqrestore(&port->port_update_lock, flags);
	if (reasm)
		dev_kfree_skb_any(reasm);

	skb_queue_purge(&port->rx_skb_list);
}

static struct sk_buff *t7xx_port_rfs_reasm_rx(struct t7xx_port *port,
					      struct sk_buff *skb)
{
	const struct t7xx_port_conf *port_conf = port->port_conf;
	struct sk_buff *head, *stale = NULL;
	bool is_saprfs = port_conf->rx_ch == PORT_CH_AP_RFS_RX;
	bool is_mdrfs = port_conf->rx_ch == PORT_CH_MD_RFS_RX;
	unsigned long flags;
	u32 expected = 0;
	bool has_hdr;

	if (!is_saprfs && !is_mdrfs)
		return skb;

	has_hdr = is_saprfs ?
		  t7xx_saprfs_expected_len(skb->data, skb->len, &expected) :
		  t7xx_mdrfs_expected_len(skb->data, skb->len, &expected);

	spin_lock_irqsave(&port->port_update_lock, flags);
	head = port->rfs.rx_reasm_head;
	if (head && has_hdr) {
		bool new_frame = false;

		if (is_saprfs) {
			new_frame = t7xx_saprfs_is_outer_frame_hdr(skb->data, skb->len);
		} else if (skb_headlen(head) >= sizeof(u32) &&
			   skb_headlen(skb) >= sizeof(u32)) {
			u32 head_op = get_unaligned_le32(head->data);
			u32 cur_op = get_unaligned_le32(skb->data);

			new_frame = cur_op != head_op;
		}

		if (new_frame) {
			dev_warn_ratelimited(port->dev,
					     "%s truncated frame %u/%u, starting new frame\n",
					     port_conf->name, head->len,
					     port->rfs.rx_reasm_expected);
			stale = head;
			head = NULL;
			port->rfs.rx_reasm_head = NULL;
			port->rfs.rx_reasm_tail = NULL;
			port->rfs.rx_reasm_expected = 0;
		}
	}

	if (!head) {
		if (!has_hdr) {
			spin_unlock_irqrestore(&port->port_update_lock, flags);
			if (stale)
				dev_kfree_skb_any(stale);
			dev_warn_ratelimited(port->dev,
					     "Drop orphan %s RFS continuation len=%u head=%*ph\n",
					     port_conf->name, skb->len,
					     min_t(int, skb_headlen(skb), 64),
					     skb->data);
			dev_kfree_skb_any(skb);
			return NULL;
		}

		if (expected <= skb->len) {
			spin_unlock_irqrestore(&port->port_update_lock, flags);
			if (stale)
				dev_kfree_skb_any(stale);
			return skb;
		}

		skb->next = NULL;
		port->rfs.rx_reasm_head = skb;
		port->rfs.rx_reasm_tail = NULL;
		port->rfs.rx_reasm_expected = expected;
		spin_unlock_irqrestore(&port->port_update_lock, flags);
		if (stale)
			dev_kfree_skb_any(stale);
		return NULL;
	}

	/* Stock D1 md_rfs repeats the 4-byte op header on continuation fragments. */
	if (is_mdrfs && skb_headlen(head) >= sizeof(u32) &&
	    skb_headlen(skb) > sizeof(u32)) {
		u32 head_op = get_unaligned_le32(head->data);
		u32 cur_op = get_unaligned_le32(skb->data);

		if (cur_op == head_op)
			skb_pull(skb, sizeof(u32));
	}

	skb->next = NULL;
	if (!port->rfs.rx_reasm_tail)
		skb_shinfo(head)->frag_list = skb;
	else
		port->rfs.rx_reasm_tail->next = skb;
	port->rfs.rx_reasm_tail = skb;
	head->len += skb->len;
	head->data_len += skb->len;

	if (head->len < port->rfs.rx_reasm_expected) {
		spin_unlock_irqrestore(&port->port_update_lock, flags);
		return NULL;
	}

	port->rfs.rx_reasm_head = NULL;
	port->rfs.rx_reasm_tail = NULL;
	port->rfs.rx_reasm_expected = 0;
	spin_unlock_irqrestore(&port->port_update_lock, flags);
	return head;
}

static int t7xx_port_rfs_recv_skb(struct t7xx_port *port, struct sk_buff *skb)
{
	const struct t7xx_port_conf *port_conf = port->port_conf;
	struct t7xx_pci_dev *t7xx_dev = port->t7xx_dev;
	unsigned int idx = port_conf->path_id == CLDMA_ID_MD ? 0 : 1;
	u32 word0 = 0;

	if (!READ_ONCE(port->rfs.primary.registered)) {
		dev_kfree_skb_any(skb);
		return 0;
	}

	if (port_conf->sink_when_closed && !atomic_read(&port->usage_cnt)) {
		dev_kfree_skb_any(skb);
		return 0;
	}

	skb = t7xx_port_rfs_reasm_rx(port, skb);
	if (!skb)
		return 0;

	if (skb_headlen(skb) >= sizeof(u32))
		word0 = le32_to_cpu(*(__le32 *)skb->data);

	atomic_inc(&t7xx_dev->rfs_rx_cnt[idx]);
	t7xx_dev->rfs_last_len[idx] = skb->len;
	t7xx_dev->rfs_last_op[idx] = word0;
	if (atomic_read(&t7xx_dev->rfs_rx_cnt[idx]) <= 8)
		dev_info(port->dev,
			 "a900a_hs_trace rfs_rx port=%s rx_ch=0x%x len=%u op=0x%08x cnt=%d head=%*ph\n",
			 port_conf->name, port_conf->rx_ch, skb->len, word0,
			 atomic_read(&t7xx_dev->rfs_rx_cnt[idx]),
			 min_t(int, skb_headlen(skb), 64), skb->data);
	else
		dev_info_ratelimited(port->dev,
				     "a900a_hs_trace rfs_rx port=%s rx_ch=0x%x len=%u op=0x%08x cnt=%d\n",
				     port_conf->name, port_conf->rx_ch, skb->len, word0,
				     atomic_read(&t7xx_dev->rfs_rx_cnt[idx]));

	if (!READ_ONCE(port->rfs.primary.registered) ||
	    skb_queue_len(&port->rx_skb_list) >= port->rx_length_th) {
		dev_warn_ratelimited(port->dev,
				     "Drop %s RFS packet len=%u (reg=%d qlen=%u)\n",
				     port_conf->name, skb->len,
				     READ_ONCE(port->rfs.primary.registered),
				     skb_queue_len(&port->rx_skb_list));
		dev_kfree_skb_any(skb);
		return 0;
	}

	skb_queue_tail(&port->rx_skb_list, skb);
	wake_up_interruptible(&port->rx_wq);
	return 0;
}

static int t7xx_port_rfs_enable_chl(struct t7xx_port *port)
{
	unsigned long flags;
	int ret;

	if (port->port_conf->defer_init) {
		ret = t7xx_port_rfs_init(port);
		if (ret)
			return ret;
	}

	spin_lock_irqsave(&port->port_update_lock, flags);
	port->chan_enable = true;
	spin_unlock_irqrestore(&port->port_update_lock, flags);
	return 0;
}

static int t7xx_port_rfs_disable_chl(struct t7xx_port *port)
{
	unsigned long flags;

	spin_lock_irqsave(&port->port_update_lock, flags);
	port->chan_enable = false;
	spin_unlock_irqrestore(&port->port_update_lock, flags);

	if (port->port_conf->defer_init)
		t7xx_port_rfs_uninit(port);

	return 0;
}

static int t7xx_port_sink_recv_skb(struct t7xx_port *port, struct sk_buff *skb)
{
	dev_kfree_skb_any(skb);
	return 0;
}

static struct port_ops t7xx_sink_port_ops = {
	.recv_skb = t7xx_port_sink_recv_skb,
};

static struct port_ops t7xx_rfs_port_ops = {
	.init = t7xx_port_rfs_init,
	.uninit = t7xx_port_rfs_uninit,
	.recv_skb = t7xx_port_rfs_recv_skb,
	.enable_chl = t7xx_port_rfs_enable_chl,
	.disable_chl = t7xx_port_rfs_disable_chl,
};

static const struct t7xx_port_conf t7xx_port_conf[] = {
	{
		.tx_ch = PORT_CH_UART2_TX,
		.rx_ch = PORT_CH_UART2_RX,
		.txq_index = Q_IDX_AT_CMD,
		.rxq_index = Q_IDX_AT_CMD,
		.txq_exp_index = 0xff,
		.rxq_exp_index = 0xff,
		.path_id = CLDMA_ID_MD,
		.ops = &wwan_sub_port_ops,
		.name = "AT",
		.port_type = WWAN_PORT_AT,
	}, {
		.tx_ch = PORT_CH_MBIM_TX,
		.rx_ch = PORT_CH_MBIM_RX,
		.txq_index = Q_IDX_MBIM_MIPC,
		.rxq_index = Q_IDX_MBIM_MIPC,
		.path_id = CLDMA_ID_MD,
		.ops = &wwan_sub_port_ops,
		.name = "MBIM",
		.port_type = WWAN_PORT_MBIM,
	}, {
#ifdef CONFIG_WWAN_DEBUGFS
		.tx_ch = PORT_CH_MD_LOG_TX,
		.rx_ch = PORT_CH_MD_LOG_RX,
		.txq_index = 7,
		.rxq_index = 7,
		.txq_exp_index = 7,
		.rxq_exp_index = 7,
		.path_id = CLDMA_ID_MD,
		.ops = &t7xx_trace_port_ops,
		.name = "mdlog",
	}, {
#endif
		.tx_ch = PORT_CH_CONTROL_TX,
		.rx_ch = PORT_CH_CONTROL_RX,
		.txq_index = Q_IDX_CTRL,
		.rxq_index = Q_IDX_CTRL,
		.path_id = CLDMA_ID_MD,
		.ops = &ctl_port_ops,
		.name = "t7xx_ctrl",
	}, {
		.tx_ch = PORT_CH_AP_CONTROL_TX,
		.rx_ch = PORT_CH_AP_CONTROL_RX,
		.txq_index = Q_IDX_CTRL,
		.rxq_index = Q_IDX_CTRL,
		.path_id = CLDMA_ID_AP,
		.ops = &ctl_port_ops,
		.name = "t7xx_ap_ctrl",
	}, {
		.tx_ch = PORT_CH_AP_ADB_TX,
		.rx_ch = PORT_CH_AP_ADB_RX,
		.txq_index = Q_IDX_ADB,
		.rxq_index = Q_IDX_ADB,
		.path_id = CLDMA_ID_AP,
		.ops = &wwan_sub_port_ops,
		.name = "adb",
		.port_type = WWAN_PORT_ADB,
		.debug = true,
	}, {
		.tx_ch = PORT_CH_MIPC_TX,
		.rx_ch = PORT_CH_MIPC_RX,
		.txq_index = Q_IDX_MBIM_MIPC,
		.rxq_index = Q_IDX_MBIM_MIPC,
		.path_id = CLDMA_ID_MD,
		.ops = &wwan_sub_port_ops,
		.name = "mipc",
		.port_type = WWAN_PORT_MIPC,
	}, {
		.tx_ch = PORT_CH_MD_RFS_TX,
		.rx_ch = PORT_CH_MD_RFS_RX,
		.txq_index = Q_IDX_MD_RFS,
		.rxq_index = Q_IDX_MD_RFS,
		.txq_exp_index = Q_IDX_MD_RFS,
		.rxq_exp_index = Q_IDX_MD_RFS,
		.path_id = CLDMA_ID_MD,
		.ops = &t7xx_rfs_port_ops,
		.name = "mdrfs",
	}, {
		.tx_ch = PORT_CH_MD_LOG_NTFY_TX,
		.rx_ch = PORT_CH_MD_LOG_NTFY_RX,
		.txq_index = Q_IDX_AT_CMD,
		.rxq_index = Q_IDX_AT_CMD,
		.path_id = CLDMA_ID_MD,
		.ops = &t7xx_sink_port_ops,
		.name = "mdlogntfy",
	}, {
		.tx_ch = PORT_CH_AP_RFS_TX,
		.rx_ch = PORT_CH_AP_RFS_RX,
		.txq_index = Q_IDX_AP_RFS,
		.rxq_index = Q_IDX_AP_RFS,
		.txq_exp_index = Q_IDX_AP_RFS,
		.rxq_exp_index = Q_IDX_AP_RFS,
		.path_id = CLDMA_ID_AP,
		.ops = &t7xx_rfs_port_ops,
		.name = "saprfs",
	}, {
		.tx_ch = PORT_CH_AP_GCCI0_TX,
		.rx_ch = PORT_CH_AP_GCCI0_RX,
		.txq_index = Q_IDX_GCCI0,
		.rxq_index = Q_IDX_GCCI0,
		.path_id = CLDMA_ID_AP,
		.ops = &t7xx_rfs_port_ops,
		.name = "gcci0",
		.dev_name = "wwanD0GCCI0",
		.sink_when_closed = true,
	}, {
		.tx_ch = PORT_CH_AP_GCCI1_TX,
		.rx_ch = PORT_CH_AP_GCCI1_RX,
		.txq_index = Q_IDX_GCCI0,
		.rxq_index = Q_IDX_GCCI0,
		.path_id = CLDMA_ID_AP,
		.ops = &t7xx_rfs_port_ops,
		.name = "gcci1",
		.dev_name = "wwanD0GCCI1",
		.sink_when_closed = true,
	}, {
		.tx_ch = PORT_CH_AP_GCCI2_TX,
		.rx_ch = PORT_CH_AP_GCCI2_RX,
		.txq_index = Q_IDX_GCCI0,
		.rxq_index = Q_IDX_GCCI0,
		.path_id = CLDMA_ID_AP,
		.ops = &t7xx_rfs_port_ops,
		.name = "gcci2",
		.dev_name = "wwanD0GCCI2",
		.sink_when_closed = true,
	}, {
		.tx_ch = PORT_CH_AP_GCCI3_TX,
		.rx_ch = PORT_CH_AP_GCCI3_RX,
		.txq_index = Q_IDX_GCCI0,
		.rxq_index = Q_IDX_GCCI0,
		.path_id = CLDMA_ID_AP,
		.ops = &t7xx_rfs_port_ops,
		.name = "gcci3",
		.dev_name = "wwanD0GCCI3",
		.sink_when_closed = true,
	}, {
		.tx_ch = PORT_CH_AP_TIMESYNC_TX,
		.rx_ch = PORT_CH_AP_TIMESYNC_RX,
		.txq_index = Q_IDX_GCCI0,
		.rxq_index = Q_IDX_GCCI0,
		.path_id = CLDMA_ID_AP,
		.ops = &t7xx_rfs_port_ops,
		.name = "timesync",
		.dev_name = "wwanD0TimeSync",
		.sink_when_closed = true,
	}, {
		.tx_ch = PORT_CH_AP_AGNSS_TX,
		.rx_ch = PORT_CH_AP_AGNSS_RX,
		.txq_index = Q_IDX_GCCI0,
		.rxq_index = Q_IDX_GCCI0,
		.path_id = CLDMA_ID_AP,
		.ops = &t7xx_rfs_port_ops,
		.name = "agnss",
		.dev_name = "wwanD0AGNSS",
		.sink_when_closed = true,
	}, {
		.tx_ch = PORT_CH_AP_LPM_TX,
		.rx_ch = PORT_CH_AP_LPM_RX,
		.txq_index = Q_IDX_AT_CMD,
		.rxq_index = Q_IDX_AT_CMD,
		.path_id = CLDMA_ID_AP,
		.ops = &t7xx_rfs_port_ops,
		.name = "lpm",
		.dev_name = "wwanD0LPM",
		.sink_when_closed = true,
	}, {
		.tx_ch = PORT_CH_GNSS_CTRL_TX,
		.rx_ch = PORT_CH_GNSS_CTRL_RX,
		.txq_index = Q_IDX_GNSS_CTRL,
		.rxq_index = Q_IDX_GNSS_CTRL,
		.path_id = CLDMA_ID_GNSS,
		.ops = &ctl_port_ops,
		.name = "gnss_ctrl",
	}, {
		.tx_ch = PORT_CH_GNSS_MNLD_TX,
		.rx_ch = PORT_CH_GNSS_MNLD_RX,
		.txq_index = Q_IDX_GNSS_CTRL,
		.rxq_index = Q_IDX_GNSS_CTRL,
		.path_id = CLDMA_ID_GNSS,
		.ops = &t7xx_rfs_port_ops,
		.name = "gnss_mnld",
		.dev_name = "wwanD0GC4_0",
		.alias_dev_name = "gnss0",
		.sink_when_closed = true,
		.defer_init = true,
	}, {
		.tx_ch = PORT_CH_GNSS_LBS_TX,
		.rx_ch = PORT_CH_GNSS_LBS_RX,
		.txq_index = Q_IDX_GNSS_CTRL,
		.rxq_index = Q_IDX_GNSS_CTRL,
		.path_id = CLDMA_ID_GNSS,
		.ops = &t7xx_rfs_port_ops,
		.name = "gnss_lbs",
		.dev_name = "wwanD0GC4_1",
		.sink_when_closed = true,
		.defer_init = true,
	}, {
		.tx_ch = PORT_CH_GNSS_RAWMEA_TX,
		.rx_ch = PORT_CH_GNSS_RAWMEA_RX,
		.txq_index = Q_IDX_GNSS_CTRL,
		.rxq_index = Q_IDX_GNSS_CTRL,
		.path_id = CLDMA_ID_GNSS,
		.ops = &t7xx_rfs_port_ops,
		.name = "gnss_rawmea",
		.dev_name = "wwanD0GC4_2",
		.sink_when_closed = true,
		.defer_init = true,
	}, {
		.tx_ch = PORT_CH_GNSS_MPVT_TX,
		.rx_ch = PORT_CH_GNSS_MPVT_RX,
		.txq_index = Q_IDX_GNSS_CTRL,
		.rxq_index = Q_IDX_GNSS_CTRL,
		.path_id = CLDMA_ID_GNSS,
		.ops = &t7xx_rfs_port_ops,
		.name = "gnss_mpvt",
		.dev_name = "wwanD0GC4_3",
		.sink_when_closed = true,
		.defer_init = true,
	}, {
		.tx_ch = PORT_CH_GNSS_META_TX,
		.rx_ch = PORT_CH_GNSS_META_RX,
		.txq_index = Q_IDX_GNSS_CTRL,
		.rxq_index = Q_IDX_GNSS_CTRL,
		.path_id = CLDMA_ID_GNSS,
		.ops = &t7xx_rfs_port_ops,
		.name = "gnss_meta",
		.dev_name = "wwanD0GC4_4",
		.sink_when_closed = true,
		.defer_init = true,
	}, {
		.tx_ch = PORT_CH_GNSS_LOG_TX,
		.rx_ch = PORT_CH_GNSS_LOG_RX,
		.txq_index = Q_IDX_GNSS_CTRL,
		.rxq_index = Q_IDX_GNSS_CTRL,
		.path_id = CLDMA_ID_GNSS,
		.ops = &t7xx_rfs_port_ops,
		.name = "gnss_log",
		.dev_name = "wwanD0GC4_5",
		.sink_when_closed = true,
		.defer_init = true,
	}
};

static const struct t7xx_port_conf t7xx_early_port_conf[] = {
	{
		.tx_ch = PORT_CH_UNIMPORTANT,
		.rx_ch = PORT_CH_UNIMPORTANT,
		.txq_index = CLDMA_Q_IDX_DUMP,
		.rxq_index = CLDMA_Q_IDX_DUMP,
		.txq_exp_index = CLDMA_Q_IDX_DUMP,
		.rxq_exp_index = CLDMA_Q_IDX_DUMP,
		.path_id = CLDMA_ID_AP,
		.ops = &wwan_sub_port_ops,
		.name = "fastboot",
		.port_type = WWAN_PORT_FASTBOOT,
	},
};

static struct t7xx_port *t7xx_proxy_get_port_by_ch(struct port_proxy *port_prox, enum port_ch ch)
{
	const struct t7xx_port_conf *port_conf;
	struct t7xx_port *port;
	int i;

	for_each_proxy_port(i, port, port_prox) {
		port_conf = port->port_conf;
		if (port_conf->rx_ch == ch || port_conf->tx_ch == ch)
			return port;
	}

	return NULL;
}

static u16 t7xx_port_next_rx_seq_num(struct t7xx_port *port, struct ccci_header *ccci_h)
{
	u32 status = le32_to_cpu(ccci_h->status);
	u16 seq_num, next_seq_num;
	bool assert_bit;

	seq_num = FIELD_GET(CCCI_H_SEQ_FLD, status);
	next_seq_num = (seq_num + 1) & FIELD_MAX(CCCI_H_SEQ_FLD);
	assert_bit = status & CCCI_H_AST_BIT;
	if (!assert_bit || port->seq_nums[MTK_RX] == INVALID_SEQ_NUM)
		return next_seq_num;

	if (seq_num != port->seq_nums[MTK_RX])
		dev_warn_ratelimited(port->dev,
				     "seq num out-of-order %u != %u (header %X, len %X)\n",
				     seq_num, port->seq_nums[MTK_RX],
				     le32_to_cpu(ccci_h->packet_header),
				     le32_to_cpu(ccci_h->packet_len));

	return next_seq_num;
}

void t7xx_port_proxy_reset(struct port_proxy *port_prox)
{
	struct t7xx_port *port;
	int i;

	for_each_proxy_port(i, port, port_prox) {
		port->seq_nums[MTK_RX] = INVALID_SEQ_NUM;
		port->seq_nums[MTK_TX] = 0;
	}
}

static int t7xx_port_get_queue_no(struct t7xx_port *port)
{
	const struct t7xx_port_conf *port_conf = port->port_conf;
	struct t7xx_fsm_ctl *ctl = port->t7xx_dev->md->fsm_ctl;

	return t7xx_fsm_get_md_state(ctl) == MD_STATE_EXCEPTION ?
		port_conf->txq_exp_index : port->txq_index;
}

static void t7xx_port_struct_init(struct t7xx_port *port)
{
	INIT_LIST_HEAD(&port->entry);
	INIT_LIST_HEAD(&port->queue_entry);
	skb_queue_head_init(&port->rx_skb_list);
	init_waitqueue_head(&port->rx_wq);
	port->seq_nums[MTK_RX] = INVALID_SEQ_NUM;
	port->seq_nums[MTK_TX] = 0;
	atomic_set(&port->usage_cnt, 0);
}

struct sk_buff *t7xx_port_alloc_skb(int payload)
{
	struct sk_buff *skb = __dev_alloc_skb(payload + sizeof(struct ccci_header), GFP_KERNEL);

	if (skb)
		skb_reserve(skb, sizeof(struct ccci_header));

	return skb;
}

struct sk_buff *t7xx_ctrl_alloc_skb(int payload)
{
	struct sk_buff *skb = t7xx_port_alloc_skb(payload + sizeof(struct ctrl_msg_header));

	if (skb)
		skb_reserve(skb, sizeof(struct ctrl_msg_header));

	return skb;
}

/**
 * t7xx_port_enqueue_skb() - Enqueue the received skb into the port's rx_skb_list.
 * @port: port context.
 * @skb: received skb.
 *
 * Return:
 * * 0		- Success.
 * * -ENOBUFS	- Not enough buffer space. Caller will try again later, skb is not consumed.
 */
int t7xx_port_enqueue_skb(struct t7xx_port *port, struct sk_buff *skb)
{
	unsigned long flags;

	spin_lock_irqsave(&port->rx_wq.lock, flags);
	if (port->rx_skb_list.qlen >= port->rx_length_th) {
		spin_unlock_irqrestore(&port->rx_wq.lock, flags);

		return -ENOBUFS;
	}
	__skb_queue_tail(&port->rx_skb_list, skb);
	spin_unlock_irqrestore(&port->rx_wq.lock, flags);

	wake_up_all(&port->rx_wq);
	return 0;
}

int t7xx_get_port_mtu(struct t7xx_port *port)
{
	enum cldma_id path_id = port->port_conf->path_id;
	int tx_qno = t7xx_port_get_queue_no(port);
	struct cldma_ctrl *md_ctrl;

	md_ctrl = port->t7xx_dev->md->md_ctrl[path_id];
	return md_ctrl->tx_ring[tx_qno].pkt_size;
}

int t7xx_port_send_raw_skb(struct t7xx_port *port, struct sk_buff *skb)
{
	enum cldma_id path_id = port->port_conf->path_id;
	struct cldma_ctrl *md_ctrl;
	int ret, tx_qno;

	md_ctrl = port->t7xx_dev->md->md_ctrl[path_id];
	tx_qno = t7xx_port_get_queue_no(port);
	ret = t7xx_cldma_send_skb(md_ctrl, tx_qno, skb);
	if (ret)
		dev_err(port->dev, "Failed to send skb: %d\n", ret);

	return ret;
}

static int t7xx_port_send_ccci_skb(struct t7xx_port *port, struct sk_buff *skb,
				   unsigned int pkt_header, unsigned int ex_msg)
{
	const struct t7xx_port_conf *port_conf = port->port_conf;
	struct ccci_header *ccci_h;
	u32 status;
	int ret;

	ccci_h = skb_push(skb, sizeof(*ccci_h));
	status = FIELD_PREP(CCCI_H_CHN_FLD, port_conf->tx_ch) |
		 FIELD_PREP(CCCI_H_SEQ_FLD, port->seq_nums[MTK_TX]) | CCCI_H_AST_BIT;
	ccci_h->status = cpu_to_le32(status);
	ccci_h->packet_header = cpu_to_le32(pkt_header);
	ccci_h->packet_len = cpu_to_le32(skb->len);
	ccci_h->ex_msg = cpu_to_le32(ex_msg);

	ret = t7xx_port_send_raw_skb(port, skb);
	if (ret)
		return ret;

	port->seq_nums[MTK_TX]++;
	return 0;
}

int t7xx_port_send_ctl_skb(struct t7xx_port *port, struct sk_buff *skb, unsigned int msg,
			   unsigned int ex_msg)
{
	struct ctrl_msg_header *ctrl_msg_h;
	unsigned int msg_len = skb->len;
	u32 pkt_header = 0;

	ctrl_msg_h = skb_push(skb, sizeof(*ctrl_msg_h));
	ctrl_msg_h->ctrl_msg_id = cpu_to_le32(msg);
	ctrl_msg_h->ex_msg = cpu_to_le32(ex_msg);
	ctrl_msg_h->data_length = cpu_to_le32(msg_len);

	if (!msg_len)
		pkt_header = CCCI_HEADER_NO_DATA;

	return t7xx_port_send_ccci_skb(port, skb, pkt_header, ex_msg);
}

int t7xx_port_send_skb(struct t7xx_port *port, struct sk_buff *skb, unsigned int pkt_header,
		       unsigned int ex_msg)
{
	struct t7xx_fsm_ctl *ctl = port->t7xx_dev->md->fsm_ctl;
	unsigned int fsm_state;

	fsm_state = t7xx_fsm_get_ctl_state(ctl);
	if (fsm_state != FSM_STATE_PRE_START) {
		const struct t7xx_port_conf *port_conf = port->port_conf;
		enum md_state md_state = t7xx_fsm_get_md_state(ctl);

		switch (md_state) {
		case MD_STATE_EXCEPTION:
			if (port_conf->tx_ch != PORT_CH_MD_LOG_TX &&
			    port_conf->tx_ch != PORT_CH_MD_RFS_TX &&
			    port_conf->tx_ch != PORT_CH_AP_RFS_TX)
				return -EBUSY;
			break;

		case MD_STATE_WAITING_FOR_HS1:
		case MD_STATE_WAITING_FOR_HS2:
		case MD_STATE_STOPPED:
		case MD_STATE_WAITING_TO_STOP:
		case MD_STATE_INVALID:
			return -ENODEV;

		default:
			break;
		}
	}

	return t7xx_port_send_ccci_skb(port, skb, pkt_header, ex_msg);
}

static void t7xx_proxy_setup_ch_mapping(struct port_proxy *port_prox)
{
	struct t7xx_port *port;

	int i, j;

	for (i = 0; i < ARRAY_SIZE(port_prox->rx_ch_ports); i++)
		INIT_LIST_HEAD(&port_prox->rx_ch_ports[i]);

	for (j = 0; j < ARRAY_SIZE(port_prox->queue_ports); j++) {
		for (i = 0; i < ARRAY_SIZE(port_prox->queue_ports[j]); i++)
			INIT_LIST_HEAD(&port_prox->queue_ports[j][i]);
	}

	for_each_proxy_port(i, port, port_prox) {
		const struct t7xx_port_conf *port_conf = port->port_conf;
		enum cldma_id path_id = port_conf->path_id;
		u8 ch_id;

		ch_id = FIELD_GET(PORT_CH_ID_MASK, port_conf->rx_ch);
		list_add_tail(&port->entry, &port_prox->rx_ch_ports[ch_id]);
		list_add_tail(&port->queue_entry,
			      &port_prox->queue_ports[path_id][port->rxq_index]);
	}
}

/**
 * t7xx_port_proxy_recv_skb_from_dedicated_queue() - Dispatch early port received skb.
 * @queue: CLDMA queue.
 * @skb: Socket buffer.
 *
 * Return:
 ** 0		- Packet consumed.
 ** -ERROR	- Failed to process skb.
 */
int t7xx_port_proxy_recv_skb_from_dedicated_queue(struct cldma_queue *queue, struct sk_buff *skb)
{
	struct t7xx_pci_dev *t7xx_dev = queue->md_ctrl->t7xx_dev;
	struct port_proxy *port_prox = t7xx_dev->md->port_prox;
	const struct t7xx_port_conf *port_conf;
	struct t7xx_port *port;
	int ret;

	port = &port_prox->ports[0];
	if (WARN_ON_ONCE(port->rxq_index != queue->index)) {
		dev_kfree_skb_any(skb);
		return -EINVAL;
	}

	port_conf = port->port_conf;
	ret = port_conf->ops->recv_skb(port, skb);
	if (ret < 0 && ret != -ENOBUFS) {
		dev_err(port->dev, "drop on RX ch %d, %d\n", port_conf->rx_ch, ret);
		dev_kfree_skb_any(skb);
	}

	return ret;
}

static struct t7xx_port *t7xx_port_proxy_find_port(struct t7xx_pci_dev *t7xx_dev,
						   struct cldma_queue *queue, u16 channel)
{
	struct port_proxy *port_prox = t7xx_dev->md->port_prox;
	struct list_head *port_list;
	struct t7xx_port *port;
	u8 ch_id;

	ch_id = FIELD_GET(PORT_CH_ID_MASK, channel);
	port_list = &port_prox->rx_ch_ports[ch_id];
	list_for_each_entry(port, port_list, entry) {
		const struct t7xx_port_conf *port_conf = port->port_conf;

		if (queue->md_ctrl->hif_id == port_conf->path_id &&
		    channel == port_conf->rx_ch)
			return port;
	}

	return NULL;
}

void t7xx_port_log_erec_summary(struct device *dev, const char *tag,
				const u8 *buf, size_t len)
{
	char ascii[384];
	size_t i = 0, pos = 0;

	if (!buf || !len)
		return;

	dev_info(dev, "a900a_hs_trace erec_hdr tag=%s len=%zu head=%*ph\n",
		 tag, len, (int)min_t(size_t, len, 64), buf);

	while (i < len && pos + 2 < sizeof(ascii)) {
		size_t run_start;
		size_t run_len;
		size_t copy_len;

		while (i < len && (buf[i] < 0x20 || buf[i] > 0x7e))
			i++;
		run_start = i;
		while (i < len && buf[i] >= 0x20 && buf[i] <= 0x7e)
			i++;
		run_len = i - run_start;
		if (run_len < 3)
			continue;
		if (pos)
			ascii[pos++] = ' ';
		copy_len = min(run_len, sizeof(ascii) - 1 - pos);
		memcpy(ascii + pos, buf + run_start, copy_len);
		pos += copy_len;
	}
	ascii[pos] = '\0';
	if (pos)
		dev_info(dev, "a900a_hs_trace erec_ascii tag=%s len=%zu text=%s\n",
			 tag, len, ascii);
}

/**
 * t7xx_port_proxy_recv_skb() - Dispatch received skb.
 * @queue: CLDMA queue.
 * @skb: Socket buffer.
 *
 * Return:
 ** 0		- Packet consumed.
 ** -ERROR	- Failed to process skb.
 */
int t7xx_port_proxy_recv_skb(struct cldma_queue *queue, struct sk_buff *skb)
{
	struct ccci_header *ccci_h = (struct ccci_header *)skb->data;
	struct t7xx_pci_dev *t7xx_dev = queue->md_ctrl->t7xx_dev;
	struct t7xx_fsm_ctl *ctl = t7xx_dev->md->fsm_ctl;
	struct device *dev = queue->md_ctrl->dev;
	const struct t7xx_port_conf *port_conf;
	struct t7xx_port *port;
	u16 seq_num, channel;
	u64 ts_ns = ktime_get_ns();
	unsigned int skb_len = skb->len;
	int md_st, ret;

	channel = FIELD_GET(CCCI_H_CHN_FLD, le32_to_cpu(ccci_h->status));
	md_st = t7xx_fsm_get_md_state(ctl);
	if (md_st == MD_STATE_INVALID) {
		dev_err_ratelimited(dev, "Packet drop on channel 0x%x, modem not ready\n", channel);
		dev_info_ratelimited(dev,
				     "a900a_hs_trace rx_skb t_ns=%llu hif=%d q=%u ch=0x%x len=%u md_st=%d found=0 ret=-EINVAL\n",
				     (unsigned long long)ts_ns,
				     queue->md_ctrl->hif_id, queue->index,
				     channel, skb_len, md_st);
		goto drop_skb;
	}

	port = t7xx_port_proxy_find_port(t7xx_dev, queue, channel);
	if (!port) {
		dev_err_ratelimited(dev, "Packet drop on channel 0x%x, port not found\n", channel);
		dev_info_ratelimited(dev,
				     "a900a_hs_trace rx_skb t_ns=%llu hif=%d q=%u ch=0x%x len=%u md_st=%d found=0 pkt_hdr=0x%08x ex_msg=0x%08x ret=-ENOENT\n",
				     (unsigned long long)ts_ns,
				     queue->md_ctrl->hif_id, queue->index,
				     channel, skb_len, md_st,
				     le32_to_cpu(ccci_h->packet_header),
				     le32_to_cpu(ccci_h->ex_msg));
		if (le32_to_cpu(ccci_h->ex_msg) == MD_EX_CHK_ACK_ID &&
		    skb_len > sizeof(*ccci_h) && !skb_linearize(skb))
			t7xx_port_log_erec_summary(dev, "rx_unmapped",
						   skb->data + sizeof(*ccci_h),
						   skb->len - sizeof(*ccci_h));
		goto drop_skb;
	}

	seq_num = t7xx_port_next_rx_seq_num(port, ccci_h);
	port_conf = port->port_conf;
	skb_pull(skb, sizeof(*ccci_h));

	ret = port_conf->ops->recv_skb(port, skb);
	dev_info_ratelimited(dev,
			     "a900a_hs_trace rx_skb t_ns=%llu hif=%d q=%u ch=0x%x len=%u md_st=%d found=1 ret=%d\n",
			     (unsigned long long)ts_ns,
			     queue->md_ctrl->hif_id, queue->index,
			     channel, skb_len, md_st, ret);
	/* Error indicates to try again later */
	if (ret) {
		skb_push(skb, sizeof(*ccci_h));
		return ret;
	}

	port->seq_nums[MTK_RX] = seq_num;
	return 0;

drop_skb:
	dev_kfree_skb_any(skb);
	return 0;
}

/**
 * t7xx_port_proxy_md_status_notify() - Notify all ports of state.
 *@port_prox: The port_proxy pointer.
 *@state: State.
 *
 * Called by t7xx_fsm. Used to dispatch modem status for all ports,
 * which want to know MD state transition.
 */
void t7xx_port_proxy_md_status_notify(struct port_proxy *port_prox, unsigned int state)
{
	struct t7xx_port *port;
	int i;

	for_each_proxy_port(i, port, port_prox) {
		const struct t7xx_port_conf *port_conf = port->port_conf;

		if (port_conf->ops->md_state_notify)
			port_conf->ops->md_state_notify(port, state);
	}
}

static void t7xx_proxy_init_all_ports(struct t7xx_modem *md)
{
	struct port_proxy *port_prox = md->port_prox;
	struct t7xx_port *port;
	int i;

	for_each_proxy_port(i, port, port_prox) {
		const struct t7xx_port_conf *port_conf = port->port_conf;

		t7xx_port_struct_init(port);

		if (port_conf->tx_ch == PORT_CH_CONTROL_TX)
			md->core_md.ctl_port = port;

		if (port_conf->tx_ch == PORT_CH_AP_CONTROL_TX)
			md->core_ap.ctl_port = port;

		port->t7xx_dev = md->t7xx_dev;
		port->dev = &md->t7xx_dev->pdev->dev;
		port->txq_index = port_conf->txq_index;
		port->rxq_index = port_conf->rxq_index;
		spin_lock_init(&port->port_update_lock);
		port->chan_enable = false;

		if (!port_conf->debug &&
		    !port_conf->defer_init &&
		    port_conf->ops &&
		    port_conf->ops->init)
			port_conf->ops->init(port);
	}

	t7xx_proxy_setup_ch_mapping(port_prox);
}

void t7xx_proxy_debug_ports_show(struct t7xx_pci_dev *t7xx_dev, bool show)
{
	struct port_proxy *port_prox = t7xx_dev->md->port_prox;
	struct t7xx_port *port;
	int i;

	for_each_proxy_port(i, port, port_prox) {
		const struct t7xx_port_conf *port_conf = port->port_conf;

		if (port_conf->debug && port_conf->ops) {
			if (show && port_conf->ops->init)
				port_conf->ops->init(port);
			else if (!show && port_conf->ops->uninit)
				port_conf->ops->uninit(port);
		}
	}
}

void t7xx_port_proxy_set_cfg(struct t7xx_modem *md, enum port_cfg_id cfg_id)
{
	struct port_proxy *port_prox = md->port_prox;
	const struct t7xx_port_conf *port_conf;
	u32 port_count;
	int i;

	t7xx_port_proxy_uninit(port_prox);

	if (cfg_id == PORT_CFG_ID_EARLY) {
		port_conf = t7xx_early_port_conf;
		port_count = ARRAY_SIZE(t7xx_early_port_conf);
	} else {
		port_conf = t7xx_port_conf;
		port_count = ARRAY_SIZE(t7xx_port_conf);
	}

	for (i = 0; i < port_count; i++)
		port_prox->ports[i].port_conf = &port_conf[i];

	port_prox->cfg_id = cfg_id;
	port_prox->port_count = port_count;

	t7xx_proxy_init_all_ports(md);
}

static int t7xx_proxy_alloc(struct t7xx_modem *md)
{
	struct device *dev = &md->t7xx_dev->pdev->dev;
	struct port_proxy *port_prox;

	port_prox = devm_kzalloc(dev,
				 struct_size(port_prox,
					     ports,
					     T7XX_MAX_POSSIBLE_PORTS_NUM),
				 GFP_KERNEL);
	if (!port_prox)
		return -ENOMEM;

	md->port_prox = port_prox;
	port_prox->dev = dev;

	return 0;
}

/**
 * t7xx_port_proxy_init() - Initialize ports.
 * @md: Modem.
 *
 * Create all port instances.
 *
 * Return:
 * * 0		- Success.
 * * -ERROR	- Error code from failure sub-initializations.
 */
int t7xx_port_proxy_init(struct t7xx_modem *md)
{
	int ret;

	ret = t7xx_proxy_alloc(md);
	if (ret)
		return ret;

	return 0;
}

void t7xx_port_proxy_uninit(struct port_proxy *port_prox)
{
	struct t7xx_port *port;
	int i;

	for_each_proxy_port(i, port, port_prox) {
		const struct t7xx_port_conf *port_conf = port->port_conf;

		if (port_conf->ops && port_conf->ops->uninit)
			port_conf->ops->uninit(port);
	}
}

struct t7xx_port *t7xx_port_proxy_get_gnss_ctrl_port(struct port_proxy *port_prox)
{
	if (!port_prox)
		return NULL;

	return t7xx_proxy_get_port_by_ch(port_prox, PORT_CH_GNSS_CTRL_RX);
}

int t7xx_port_proxy_chl_enable_disable(struct port_proxy *port_prox, unsigned int ch_id,
				       bool en_flag)
{
	struct t7xx_port *port = t7xx_proxy_get_port_by_ch(port_prox, ch_id);
	const struct t7xx_port_conf *port_conf;

	if (!port)
		return -EINVAL;

	port_conf = port->port_conf;

	if (en_flag) {
		if (port_conf->ops->enable_chl)
			return port_conf->ops->enable_chl(port);
	} else {
		if (port_conf->ops->disable_chl)
			return port_conf->ops->disable_chl(port);
	}

	return 0;
}

int t7xx_port_proxy_chl_cfg_gnss(struct port_proxy *port_prox, u16 rx_ch, u16 tx_ch,
				 u8 rxq, u8 txq, bool en_flag)
{
	const struct t7xx_port_conf *port_conf;
	struct t7xx_port *port;

	if (!port_prox)
		return -ENODEV;

	port = rx_ch ? t7xx_proxy_get_port_by_ch(port_prox, rx_ch) : NULL;
	if (!port && tx_ch)
		port = t7xx_proxy_get_port_by_ch(port_prox, tx_ch);
	if (!port)
		return -EINVAL;

	port_conf = port->port_conf;
	if (port_conf->path_id != CLDMA_ID_GNSS)
		return -EINVAL;

	if (en_flag) {
		if (rxq < CLDMA_RXQ_NUM)
			port->rxq_index = rxq;
		else
			dev_warn_ratelimited(port->dev,
					     "gnss port 0x%x invalid rxq %u, keeping %u\n",
					     rx_ch, rxq, port->rxq_index);

		if (txq < CLDMA_TXQ_NUM)
			port->txq_index = txq;
		else
			dev_warn_ratelimited(port->dev,
					     "gnss port 0x%x invalid txq %u, keeping %u\n",
					     tx_ch, txq, port->txq_index);

		list_move_tail(&port->queue_entry,
			       &port_prox->queue_ports[port_conf->path_id][port->rxq_index]);
		if (port_conf->ops && port_conf->ops->enable_chl)
			return port_conf->ops->enable_chl(port);
	} else {
		if (port_conf->ops && port_conf->ops->disable_chl)
			port_conf->ops->disable_chl(port);

		port->rxq_index = port_conf->rxq_index;
		port->txq_index = port_conf->txq_index;
		list_move_tail(&port->queue_entry,
			       &port_prox->queue_ports[port_conf->path_id][port->rxq_index]);
	}

	return 0;
}
