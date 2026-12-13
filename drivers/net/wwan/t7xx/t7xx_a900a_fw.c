// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek A900A (M9xx, 14c3:0900) BROM -> Preloader -> LK -> Linux
 * flashless firmware downloader over CLDMA0 Q0.
 *
 * Copyright (c) 2026, Omamobile Project
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/minmax.h>
#include <linux/netdevice.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/types.h>
#include <linux/wait.h>

#include "t7xx_a900a_fw.h"
#include "t7xx_cldma.h"
#include "t7xx_hif_cldma.h"
#include "t7xx_mhccif.h"
#include "t7xx_modem_ops.h"
#include "t7xx_pci.h"
#include "t7xx_pcie_mac.h"
#include "t7xx_reg.h"

#define A900A_FW_PRELOADER		"mediatek/a900a/preloader.bin"
#define A900A_FW_AUTH_BUNDLE		"mediatek/a900a/auth-bundle.img"
#define A900A_FW_BOOT_BUNDLE		"mediatek/a900a/boot-bundle.img"
#define A900A_FW_SYS_BUNDLE		"mediatek/a900a/sys-bundle.img"
#define A900A_FW_MODEM_BUNDLE		"mediatek/a900a/modem-bundle.img"

/* FLB (Flashless Boot) and Preloader protocol constants (decoded from D1 stock) */
#define A900A_FLB_MAGIC			0x464c4254U	/* "TBLF" LE */
#define A900A_BUNDLE_MAGIC		0x524c4248U	/* "HBLR" LE */
#define A900A_FLB_GFH_HDR_LEN		512U
#define A900A_FLB_VERSION		0U
#define A900A_FLB_PUBK_HASH_LEN		0xd0U
#define A900A_MODEM_BUNDLE_HDR_LEN	SZ_2K
#define A900A_MODEM_RSP_MAX_SEGS	11U

#define A900A_BROM_SYNC_TRAILER_LEN	4U

/* BROM FLB command bytes (note: 0x60 is PL_CMD_SEND_CTP_IMAGE, not FLB_LOAD_BL) */
#define A900A_BROM_CMD_FLB_LOAD_BL	0xc0
#define A900A_BROM_CMD_SET_IO_TIMEOUT	0xc1
#define A900A_BROM_CMD_GET_EFUSE_PUBLIC	0xc2
#define A900A_BROM_CMD_GET_DEVICE_INFO	0xc3
#define A900A_BROM_CMD_SET_WDT		0xc4

/* Preloader command bytes */
#define A900A_PL_CMD_SEND_CTP_IMAGE	0x60
#define A900A_PL_CMD_SEND_BUNDLE_IMG	0x72
#define A900A_PL_CMD_RECV_BOOT_INFO	0x73
#define A900A_PL_CMD_SEND_DEVCFG	0x74
#define A900A_PL_CMD_RECV_MODEM_CAP	0x75
#define A900A_PL_CMD_SEND_MODEM_BIN	0x76
#define A900A_PL_CMD_SEND_AUTH_BUNDLE	0x78
#define A900A_PL_CMD_RECV_DEVINFO	0x7a

#define A900A_FLB_MSG_LOAD_BIN_HEADER	0xc000U
#define A900A_FLB_MSG_ACK_BIN_HEADER	0xc001U
#define A900A_FLB_MSG_BIN_HEADER_STATUS	0xc003U
#define A900A_FLB_MSG_LOAD_BIN_BODY	0xc004U
#define A900A_FLB_MSG_ACK_BIN_BODY	0xc005U
#define A900A_FLB_MSG_BIN_BODY_STATUS	0xc007U
#define A900A_FLB_MSG_GET_PUBK_HASH	0xc203U
#define A900A_FLB_MSG_ACK_PUBK_HASH	0xc204U
#define A900A_FLB_MSG_PUBK_INFO_STATUS	0xc2ffU

#define A900A_FW_RX_TIMEOUT_MS		2000U
#define A900A_FW_PL_STATUS_TIMEOUT_MS	10000U
#define A900A_FW_CHUNK_SZ		SZ_16K
#define A900A_STAGE_POLL_STEP_US	50000U
#define A900A_STAGE_POLL_TIMEOUT_US	15000000U

struct a900a_flb_msg_header {
	__le32 magic;
	__le32 version;
	__le32 msg_id;
	__le32 length;
} __packed;

struct a900a_flb_bin_hdr_info {
	struct a900a_flb_msg_header hdr;
	__le32 hdr_len;
	__le32 reserved;
} __packed;

struct a900a_flb_bin_body_info {
	struct a900a_flb_msg_header hdr;
	__le32 reserved;
} __packed;

/* 32-byte FLBMsgStatus verified against D1 CheckStatusInfo() */
struct a900a_flb_status_rsp {
	__le32 magic;
	__le32 version;
	__le32 msg_id;
	__le32 status;
	__le16 csum_or_len_lo;
	__le16 ext[4];
	u8 reserved[6];
} __packed;

struct a900a_pl_devcfg {
	__le32 size;
	__le32 tz;
	__le32 dst;
	__le32 utc_sec;
	__le32 utc_usec;
	u8 reserved[16];
} __packed;

struct a900a_pl_modem_hdr_rsp {
	__le32 status;
	__le32 hdr_total_len;
	u8 reserved[88];
} __packed;

struct a900a_pl_modem_seg {
	__le32 offset;
	__le32 length;
} __packed;

struct a900a_pl_modem_seg_rsp {
	__le32 status;
	__le32 num_segs;
	struct a900a_pl_modem_seg segs[A900A_MODEM_RSP_MAX_SEGS];
} __packed;

struct a900a_brom_sync_step {
	u8 tx;
	u8 rx_ack;
};

static const struct a900a_brom_sync_step a900a_brom_sync_seq[] = {
	{ 0xa0, 0x5f },
	{ 0x0a, 0xf5 },
	{ 0x50, 0xaf },
	{ 0x05, 0xfa },
	{ 0xd6, 0xd6 },
};

static const char * const a900a_fw_state_names[] = {
	[A900A_FW_IDLE] = "idle",
	[A900A_FW_LOADING] = "loading",
	[A900A_FW_NO_FIRMWARE] = "no_firmware",
	[A900A_FW_READY] = "ready",
	[A900A_FW_FAILED] = "failed",
};

const char *t7xx_a900a_fw_state_name(enum t7xx_a900a_fw_state state)
{
	if ((unsigned int)state < ARRAY_SIZE(a900a_fw_state_names))
		return a900a_fw_state_names[state];

	return "unknown";
}

int t7xx_a900a_fw_init(struct t7xx_pci_dev *t7xx_dev)
{
	struct t7xx_a900a_fw_ctx *ctx;

	ctx = devm_kzalloc(&t7xx_dev->pdev->dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	skb_queue_head_init(&ctx->rx_queue);
	init_waitqueue_head(&ctx->rx_wq);
	ctx->state = A900A_FW_IDLE;
	ctx->last_step = "init";
	t7xx_dev->a900a_fw = ctx;
	return 0;
}

void t7xx_a900a_fw_exit(struct t7xx_pci_dev *t7xx_dev)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;

	if (!ctx)
		return;

	skb_queue_purge(&ctx->rx_queue);
	t7xx_dev->a900a_fw = NULL;
}

static int t7xx_a900a_raw_rx_skb(struct cldma_queue *queue, struct sk_buff *skb)
{
	struct t7xx_pci_dev *t7xx_dev = queue->md_ctrl->t7xx_dev;
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;

	if (!ctx) {
		dev_kfree_skb_any(skb);
		return 0;
	}

	ctx->rx_skbs++;
	ctx->rx_bytes += skb->len;
	ctx->last_rx_len = skb->len;
	memset(ctx->last_rx_preview, 0, sizeof(ctx->last_rx_preview));
	if (skb->len > 0)
		memcpy(ctx->last_rx_preview, skb->data,
		       min_t(size_t, skb->len, sizeof(ctx->last_rx_preview)));

	skb_queue_tail(&ctx->rx_queue, skb);
	wake_up_all(&ctx->rx_wq);
	return 0;
}

static u16 a900a_xor16_csum(const u8 *buf, size_t len)
{
	u16 csum = 0;
	size_t i;

	for (i = 0; i + 1 < len; i += 2)
		csum ^= (u16)buf[i] | ((u16)buf[i + 1] << 8);

	if (len & 1)
		csum ^= buf[len - 1];

	return csum;
}

static bool a900a_poll_mode(struct t7xx_a900a_fw_ctx *ctx)
{
	return ctx->poll_active || t7xx_a900a_brom_poll_enabled();
}

static void a900a_log_diag(struct t7xx_pci_dev *t7xx_dev,
			   struct cldma_ctrl *ap_ctrl,
			   const char *step, int err)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	u32 l2risar0 = 0, l2rimr0 = 0, l2tisar0 = 0, l2timr0 = 0;
	u32 ul_sts = 0, dl_sts = 0;
	u32 dev_sts, istat_ctrl, msix_istat, cfg_msix;
	u32 mhccif_ep2rc_sts, mhccif_ep2rc_mask;
	u32 mhccif_rc2ep_bsy = 0, mhccif_rc2ep_tchnum = 0;

	t7xx_cldma_diag_dump(ap_ctrl, &l2risar0, &l2rimr0, &l2tisar0,
			     &l2timr0, &ul_sts, &dl_sts);
	dev_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	istat_ctrl = ioread32(IREG_BASE(t7xx_dev) +
			      t7xx_dev->chip->istat_hst_ctrl_reg);
	msix_istat = ioread32(IREG_BASE(t7xx_dev) + MSIX_ISTAT_HST_GRP0_0);
	cfg_msix = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_CFG_MSIX);

	mhccif_ep2rc_sts = t7xx_mhccif_read_sw_int_sts(t7xx_dev);
	mhccif_ep2rc_mask = t7xx_mhccif_mask_get(t7xx_dev);
	if (t7xx_dev->base_addr.mhccif_rc_base) {
		mhccif_rc2ep_bsy = ioread32(t7xx_dev->base_addr.mhccif_rc_base +
					    REG_RC2EP_SW_BSY);
		mhccif_rc2ep_tchnum = ioread32(t7xx_dev->base_addr.mhccif_rc_base +
					       REG_RC2EP_SW_TCHNUM);
	}

	dev_err(dev,
		"a900a stage4: step=%s err=%d dev_sts=0x%08x(stage=%u) L2RISAR0=0x%08x L2RIMR0=0x%08x L2TISAR0=0x%08x L2TIMR0=0x%08x UL_STS=0x%08x DL_STS=0x%08x tx_budget=%d rx_qlen=%u\n",
		step ? step : "none", err, dev_sts,
		(u32)FIELD_GET(MISC_STAGE_MASK, dev_sts),
		l2risar0, l2rimr0, l2tisar0, l2timr0, ul_sts, dl_sts,
		READ_ONCE(ap_ctrl->txq[0].budget),
		ctx ? skb_queue_len(&ctx->rx_queue) : 0);

	dev_err(dev,
		"a900a stage4 diag: istat_ctrl=0x%08x msix_istat=0x%08x cfg_msix=0x%08x mhccif_ep2rc=0x%08x mask=0x%08x rc2ep_bsy=0x%08x rc2ep_tch=0x%08x irq_mode=%s nvec=%d poll=%d spurious=%d irqs=[%d,%d,%d,%d,%d,%d,%d,%d]\n",
		istat_ctrl, msix_istat, cfg_msix,
		mhccif_ep2rc_sts, mhccif_ep2rc_mask,
		mhccif_rc2ep_bsy, mhccif_rc2ep_tchnum,
		t7xx_dev->irq_mode_used ? t7xx_dev->irq_mode_used : "none",
		t7xx_dev->nvec_alloc,
		ctx ? a900a_poll_mode(ctx) : 0,
		atomic_read(&t7xx_dev->spurious_shared_irqs),
		atomic_read(&t7xx_dev->irq_counts[0]),
		atomic_read(&t7xx_dev->irq_counts[1]),
		atomic_read(&t7xx_dev->irq_counts[2]),
		atomic_read(&t7xx_dev->irq_counts[3]),
		atomic_read(&t7xx_dev->irq_counts[4]),
		atomic_read(&t7xx_dev->irq_counts[5]),
		atomic_read(&t7xx_dev->irq_counts[6]),
		atomic_read(&t7xx_dev->irq_counts[7]));
}

static int a900a_cldma_send_buf(struct t7xx_a900a_fw_ctx *ctx,
				struct cldma_ctrl *md_ctrl,
				const void *buf, size_t len)
{
	const u8 *p = buf;
	size_t off = 0;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off, A900A_FW_CHUNK_SZ);
		struct sk_buff *skb;
		int ret;

		if (a900a_poll_mode(ctx) &&
		    READ_ONCE(md_ctrl->txq[0].budget) <= 0) {
			unsigned long tx_deadline =
				jiffies + msecs_to_jiffies(A900A_FW_RX_TIMEOUT_MS);

			while (READ_ONCE(md_ctrl->txq[0].budget) <= 0) {
				t7xx_cldma_poll_q0(md_ctrl);
				if (READ_ONCE(md_ctrl->txq[0].budget) > 0)
					break;
				if (time_after_eq(jiffies, tx_deadline))
					return -ETIMEDOUT;
				usleep_range(900, 1100);
			}
		}

		skb = __dev_alloc_skb(chunk, GFP_KERNEL);
		if (!skb)
			return -ENOMEM;

		skb_put_data(skb, p + off, chunk);
		ret = t7xx_cldma_send_skb(md_ctrl, 0, skb);
		if (ret) {
			dev_kfree_skb(skb);
			return ret;
		}
		off += chunk;
	}

	return 0;
}

static int a900a_cldma_recv_buf(struct cldma_ctrl *ap_ctrl,
				struct t7xx_a900a_fw_ctx *ctx, void *buf,
				size_t expected, unsigned int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	u8 *out = buf;
	size_t got = 0;

	while (got < expected) {
		long rem = (long)(deadline - jiffies);
		struct sk_buff *skb;
		size_t copy_len;

		if (rem <= 0)
			return -ETIMEDOUT;

		if (a900a_poll_mode(ctx)) {
			while (skb_queue_empty(&ctx->rx_queue)) {
				t7xx_cldma_poll_q0(ap_ctrl);
				if (!skb_queue_empty(&ctx->rx_queue))
					break;
				if (time_after_eq(jiffies, deadline))
					return -ETIMEDOUT;
				usleep_range(900, 1100);
			}
		} else if (wait_event_interruptible_timeout(ctx->rx_wq,
							    !skb_queue_empty(&ctx->rx_queue),
							    rem) <= 0 &&
			   skb_queue_empty(&ctx->rx_queue)) {
			return -ETIMEDOUT;
		}

		skb = skb_dequeue(&ctx->rx_queue);
		if (!skb)
			continue;

		copy_len = min_t(size_t, expected - got, skb->len);
		memcpy(out + got, skb->data, copy_len);
		got += copy_len;
		skb_pull(skb, copy_len);
		if (skb->len > 0)
			skb_queue_head(&ctx->rx_queue, skb);
		else
			dev_kfree_skb_any(skb);
	}

	return 0;
}

static void a900a_log_rx_mismatch(struct device *dev, struct t7xx_a900a_fw_ctx *ctx,
				  const char *label, u32 expected, u32 got)
{
	size_t preview_len = min_t(size_t, ctx->last_rx_len,
				   sizeof(ctx->last_rx_preview));

	dev_err(dev,
		"a900a stage4: %s step=%s expected=0x%02x got=0x%02x rx_skbs=%u rx_bytes=%u last_rx_len=%u rx_qlen=%u preview=%*ph\n",
		label, ctx->last_step ? ctx->last_step : "none",
		expected, got, ctx->rx_skbs, ctx->rx_bytes,
		ctx->last_rx_len, skb_queue_len(&ctx->rx_queue),
		(int)preview_len, ctx->last_rx_preview);
}

static int a900a_send_cmd_echo(struct t7xx_a900a_fw_ctx *ctx,
			       struct cldma_ctrl *md_ctrl, u8 cmd)
{
	struct device *dev = &md_ctrl->t7xx_dev->pdev->dev;
	u8 ack = 0;
	int ret;

	skb_queue_purge(&ctx->rx_queue);
	ret = a900a_cldma_send_buf(ctx, md_ctrl, &cmd, sizeof(cmd));
	if (ret)
		return ret;

	ret = a900a_cldma_recv_buf(md_ctrl, ctx, &ack, sizeof(ack),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	if (ack != cmd) {
		a900a_log_rx_mismatch(dev, ctx, "echo mismatch", cmd, ack);
		return -EPROTO;
	}

	return 0;
}

static int a900a_brom_handshake(struct cldma_ctrl *ap_ctrl,
				struct t7xx_a900a_fw_ctx *ctx)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	u8 trailer[A900A_BROM_SYNC_TRAILER_LEN];
	size_t i;
	int ret;

	ctx->last_step = "brom_handshake";
	skb_queue_purge(&ctx->rx_queue);

	for (i = 0; i < ARRAY_SIZE(a900a_brom_sync_seq); i++) {
		const struct a900a_brom_sync_step *step = &a900a_brom_sync_seq[i];
		u8 ack = 0;

		ret = a900a_cldma_send_buf(ctx, ap_ctrl, &step->tx, 1);
		if (ret)
			return ret;

		ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &ack, 1,
					   A900A_FW_RX_TIMEOUT_MS);
		if (ret)
			return ret;

		if (ack != step->rx_ack) {
			a900a_log_rx_mismatch(dev, ctx, "brom sync mismatch",
					      step->rx_ack, ack);
			return -EPROTO;
		}
	}

	memset(trailer, 0xff, sizeof(trailer));
	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, trailer, sizeof(trailer),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	for (i = 0; i < sizeof(trailer); i++) {
		if (trailer[i] != 0) {
			a900a_log_rx_mismatch(dev, ctx, "brom trailer mismatch",
					      0, trailer[i]);
			return -EPROTO;
		}
	}

	return 0;
}

static int a900a_wait_flb_rsp(struct cldma_ctrl *ap_ctrl,
			      struct t7xx_a900a_fw_ctx *ctx, u32 expected_id,
			      u16 *out_csum, u32 *out_arg32)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	struct a900a_flb_status_rsp rsp;
	u32 magic, msg_id, status;
	int ret;

	BUILD_BUG_ON(sizeof(rsp) != 32);
	memset(&rsp, 0, sizeof(rsp));
	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &rsp, sizeof(rsp),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	magic = le32_to_cpu(rsp.magic);
	msg_id = le32_to_cpu(rsp.msg_id);
	if (magic != A900A_FLB_MAGIC || msg_id != expected_id) {
		dev_err(dev,
			"a900a stage4: flb hdr mismatch step=%s magic=0x%08x msg_id=0x%08x expected=0x%08x err=0x%08x\n",
			ctx->last_step ? ctx->last_step : "none", magic,
			msg_id, expected_id, le32_to_cpu(rsp.status));
		return -EPROTO;
	}

	status = le32_to_cpu(rsp.status);
	if (status) {
		dev_err(dev,
			"a900a stage4: flb status error step=%s msg_id=0x%08x status=0x%08x\n",
			ctx->last_step ? ctx->last_step : "none",
			msg_id, status);
		return -EIO;
	}

	if (expected_id == A900A_FLB_MSG_BIN_BODY_STATUS) {
		int i;

		for (i = 0; i < ARRAY_SIZE(rsp.ext); i++) {
			if (rsp.ext[i]) {
				dev_err(dev,
					"a900a stage4: flb body ext[%d]=0x%04x nonzero\n",
					i, le16_to_cpu(rsp.ext[i]));
				return -EPROTO;
			}
		}
	}

	if (out_csum)
		*out_csum = le16_to_cpu(rsp.csum_or_len_lo);

	if (out_arg32)
		*out_arg32 = le16_to_cpu(rsp.csum_or_len_lo) |
			     ((u32)le16_to_cpu(rsp.ext[0]) << 16);

	return 0;
}

static int a900a_brom_get_pubk_hash(struct cldma_ctrl *ap_ctrl,
				    struct t7xx_a900a_fw_ctx *ctx)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	struct a900a_flb_msg_header req;
	u32 data_len = 0;
	u8 *hash_buf;
	bool enabled = false;
	u32 i;
	int ret;

	ctx->last_step = "brom_pubk_hash";
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_BROM_CMD_GET_EFUSE_PUBLIC);
	if (ret)
		return ret;

	memset(&req, 0, sizeof(req));
	req.magic = cpu_to_le32(A900A_FLB_MAGIC);
	req.version = cpu_to_le32(A900A_FLB_VERSION);
	req.msg_id = cpu_to_le32(A900A_FLB_MSG_GET_PUBK_HASH);

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, &req, sizeof(req));
	if (ret)
		return ret;

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_ACK_PUBK_HASH,
				 NULL, &data_len);
	if (ret)
		return ret;

	if (data_len != A900A_FLB_PUBK_HASH_LEN) {
		dev_err(dev,
			"a900a stage4: unexpected pubk hash len=0x%x expected=0x%x\n",
			data_len, A900A_FLB_PUBK_HASH_LEN);
		return -EPROTO;
	}

	hash_buf = kmalloc(data_len, GFP_KERNEL);
	if (!hash_buf)
		return -ENOMEM;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, hash_buf, data_len,
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret) {
		kfree(hash_buf);
		return ret;
	}

	for (i = 0; i < data_len; i++) {
		if (hash_buf[i]) {
			enabled = true;
			break;
		}
	}
	kfree(hash_buf);

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_PUBK_INFO_STATUS,
				 NULL, NULL);
	if (ret)
		return ret;

	ctx->pubk_checked = true;
	ctx->efuse_pubk_enabled = enabled;
	dev_info(dev, "a900a stage4: BROM efuse_pubk_enabled=%d\n", enabled);
	return 0;
}

static int a900a_load_preloader_brom(struct t7xx_pci_dev *t7xx_dev,
				     struct cldma_ctrl *ap_ctrl)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	struct a900a_flb_bin_body_info body_info;
	struct a900a_flb_bin_hdr_info hdr_info;
	const struct firmware *fw = NULL;
	u16 local_csum, dev_csum = 0;
	int ret;

	ctx->last_step = "request_preloader";
	ret = firmware_request_nowarn(&fw, A900A_FW_PRELOADER, dev);
	if (ret) {
		dev_info(dev, "a900a stage4: firmware %s unavailable (%d); skipping download\n",
			 A900A_FW_PRELOADER, ret);
		ctx->state = A900A_FW_NO_FIRMWARE;
		return ret;
	}

	if (fw->size <= A900A_FLB_GFH_HDR_LEN ||
	    memcmp(fw->data, "MMM", 3) != 0) {
		dev_err(dev, "a900a stage4: invalid preloader image (size=%zu)\n",
			fw->size);
		ret = -EINVAL;
		goto out_release;
	}

	ret = a900a_brom_handshake(ap_ctrl, ctx);
	if (ret)
		goto out_release;

	ret = a900a_brom_get_pubk_hash(ap_ctrl, ctx);
	if (ret)
		goto out_release;

	ctx->last_step = "brom_load_bl_cmd";
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_BROM_CMD_FLB_LOAD_BL);
	if (ret)
		goto out_release;

	ctx->last_step = "brom_bin_hdr";
	memset(&hdr_info, 0, sizeof(hdr_info));
	hdr_info.hdr.magic = cpu_to_le32(A900A_FLB_MAGIC);
	hdr_info.hdr.version = cpu_to_le32(A900A_FLB_VERSION);
	hdr_info.hdr.msg_id = cpu_to_le32(A900A_FLB_MSG_LOAD_BIN_HEADER);
	hdr_info.hdr.length = cpu_to_le32(fw->size);
	hdr_info.hdr_len = cpu_to_le32(A900A_FLB_GFH_HDR_LEN);

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, &hdr_info, sizeof(hdr_info));
	if (ret)
		goto out_release;

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_ACK_BIN_HEADER,
				 NULL, NULL);
	if (ret)
		goto out_release;

	local_csum = a900a_xor16_csum(fw->data, A900A_FLB_GFH_HDR_LEN);
	ret = a900a_cldma_send_buf(ctx, ap_ctrl, fw->data, A900A_FLB_GFH_HDR_LEN);
	if (ret)
		goto out_release;

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_BIN_HEADER_STATUS,
				 &dev_csum, NULL);
	if (ret)
		goto out_release;

	if (dev_csum && dev_csum != local_csum) {
		dev_err(dev, "a900a stage4: GFH checksum mismatch host=0x%04x dev=0x%04x\n",
			local_csum, dev_csum);
		ret = -EPROTO;
		goto out_release;
	}

	ctx->last_step = "brom_bin_body";
	memset(&body_info, 0, sizeof(body_info));
	body_info.hdr.magic = cpu_to_le32(A900A_FLB_MAGIC);
	body_info.hdr.version = cpu_to_le32(A900A_FLB_VERSION);
	body_info.hdr.msg_id = cpu_to_le32(A900A_FLB_MSG_LOAD_BIN_BODY);
	body_info.hdr.length = cpu_to_le32(fw->size - A900A_FLB_GFH_HDR_LEN);

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, &body_info, sizeof(body_info));
	if (ret)
		goto out_release;

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_ACK_BIN_BODY,
				 NULL, NULL);
	if (ret)
		goto out_release;

	local_csum = a900a_xor16_csum(fw->data + A900A_FLB_GFH_HDR_LEN,
				      fw->size - A900A_FLB_GFH_HDR_LEN);
	ret = a900a_cldma_send_buf(ctx, ap_ctrl,
				   fw->data + A900A_FLB_GFH_HDR_LEN,
				   fw->size - A900A_FLB_GFH_HDR_LEN);
	if (ret)
		goto out_release;

	dev_csum = 0;
	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_BIN_BODY_STATUS,
				 &dev_csum, NULL);
	if (ret)
		goto out_release;

	if (dev_csum && dev_csum != local_csum) {
		dev_err(dev, "a900a stage4: PL body checksum mismatch host=0x%04x dev=0x%04x\n",
			local_csum, dev_csum);
		ret = -EPROTO;
		goto out_release;
	}

	dev_info(dev, "a900a stage4: preloader download complete (%zu bytes, poll=%d)\n",
		 fw->size, a900a_poll_mode(ctx));

out_release:
	release_firmware(fw);
	return ret;
}

static int a900a_check_pl_status(struct cldma_ctrl *ap_ctrl,
				 struct t7xx_a900a_fw_ctx *ctx, u8 cmd,
				 unsigned int timeout_ms)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	__le32 raw_status = 0;
	u32 status;
	int ret;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &raw_status,
				   sizeof(raw_status), timeout_ms);
	if (ret)
		return ret;

	status = le32_to_cpu(raw_status);
	if (status) {
		dev_err(dev,
			"a900a stage4: pl cmd 0x%02x status error step=%s status=0x%08x\n",
			cmd, ctx->last_step ? ctx->last_step : "none", status);
		return -EIO;
	}

	return 0;
}

static int a900a_send_pl_devcfg(struct cldma_ctrl *ap_ctrl,
				struct t7xx_a900a_fw_ctx *ctx)
{
	struct a900a_pl_devcfg cfg;
	struct timespec64 ts;
	u64 utc_sec;
	int ret;

	BUILD_BUG_ON(sizeof(cfg) != 36);
	ktime_get_real_ts64(&ts);
	utc_sec = (u64)ts.tv_sec;

	memset(&cfg, 0, sizeof(cfg));
	cfg.size = cpu_to_le32(sizeof(cfg));
	cfg.tz = 0;
	cfg.dst = 0;
	cfg.utc_sec = cpu_to_le32((u32)utc_sec);
	cfg.utc_usec = cpu_to_le32((u32)(utc_sec >> 32));

	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_SEND_DEVCFG);
	if (ret)
		return ret;

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, &cfg, sizeof(cfg));
	if (ret)
		return ret;

	return a900a_check_pl_status(ap_ctrl, ctx, A900A_PL_CMD_SEND_DEVCFG,
				     A900A_FW_RX_TIMEOUT_MS);
}

static int a900a_recv_pl_boot_info(struct cldma_ctrl *ap_ctrl,
				   struct t7xx_a900a_fw_ctx *ctx)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	u8 info = 0;
	int ret;

	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_RECV_BOOT_INFO);
	if (ret)
		return ret;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &info, sizeof(info),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	dev_info(dev, "a900a stage4: PL boot_info=0x%02x (mode=%u exp_type=%u)\n",
		 info, info >> 6, (info >> 3) & 0x7);
	return 0;
}

static int a900a_recv_pl_devinfo(struct cldma_ctrl *ap_ctrl,
				 struct t7xx_a900a_fw_ctx *ctx)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	__le32 devinfo[9];
	int ret;

	memset(devinfo, 0, sizeof(devinfo));
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_RECV_DEVINFO);
	if (ret)
		return ret;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, devinfo, sizeof(devinfo),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	dev_info(dev, "a900a stage4: PL devinfo=[0x%08x 0x%08x 0x%08x 0x%08x]\n",
		 le32_to_cpu(devinfo[0]), le32_to_cpu(devinfo[1]),
		 le32_to_cpu(devinfo[2]), le32_to_cpu(devinfo[3]));
	return 0;
}

static int a900a_recv_pl_modem_cap(struct cldma_ctrl *ap_ctrl,
				   struct t7xx_a900a_fw_ctx *ctx)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	u8 cap[24];
	int ret;

	memset(cap, 0, sizeof(cap));
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_RECV_MODEM_CAP);
	if (ret)
		return ret;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, cap, sizeof(cap),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	dev_info(dev, "a900a stage4: PL modem_cap preloaded_nvram=%u ver=%u\n",
		 cap[4], cap[5]);
	return 0;
}

static int a900a_send_pl_image(struct t7xx_pci_dev *t7xx_dev,
			       struct cldma_ctrl *ap_ctrl,
			       const char *fw_name, u8 pl_cmd,
			       bool required, bool *sent)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	const struct firmware *fw = NULL;
	int ret;

	ret = firmware_request_nowarn(&fw, fw_name, dev);
	if (ret) {
		if (!required) {
			dev_info(dev, "a900a stage4: optional firmware %s not present (%d)\n",
				 fw_name, ret);
			return 0;
		}
		dev_info(dev, "a900a stage4: firmware %s unavailable (%d)\n",
			 fw_name, ret);
		ctx->state = A900A_FW_NO_FIRMWARE;
		return ret;
	}

	ret = a900a_send_cmd_echo(ctx, ap_ctrl, pl_cmd);
	if (ret)
		goto out_release;

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, fw->data, fw->size);
	if (ret)
		goto out_release;

	ret = a900a_check_pl_status(ap_ctrl, ctx, pl_cmd,
				    A900A_FW_PL_STATUS_TIMEOUT_MS);
	if (ret)
		goto out_release;

	if (sent)
		*sent = true;

	dev_info(dev, "a900a stage4: sent %s (%zu bytes, cmd=0x%02x)\n",
		 fw_name, fw->size, pl_cmd);

out_release:
	release_firmware(fw);
	return ret;
}

static int a900a_send_pl_modem_bundle(struct t7xx_pci_dev *t7xx_dev,
				      struct cldma_ctrl *ap_ctrl,
				      const char *fw_name, bool *sent)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	struct a900a_pl_modem_hdr_rsp *hdr_rsp;
	struct a900a_pl_modem_seg_rsp *seg_rsp;
	const struct firmware *fw = NULL;
	u32 hdr_total_len, num_segs, status, i;
	int ret;

	BUILD_BUG_ON(sizeof(*hdr_rsp) != 96);
	BUILD_BUG_ON(sizeof(*seg_rsp) != 96);

	ret = firmware_request_nowarn(&fw, fw_name, dev);
	if (ret) {
		dev_info(dev, "a900a stage4: firmware %s unavailable (%d)\n",
			 fw_name, ret);
		ctx->state = A900A_FW_NO_FIRMWARE;
		return ret;
	}

	if (fw->size <= A900A_MODEM_BUNDLE_HDR_LEN) {
		dev_err(dev, "a900a stage4: invalid modem bundle size=%zu\n",
			fw->size);
		ret = -EINVAL;
		goto out_release;
	}

	hdr_rsp = kzalloc_obj(*hdr_rsp, GFP_KERNEL);
	seg_rsp = kzalloc_obj(*seg_rsp, GFP_KERNEL);
	if (!hdr_rsp || !seg_rsp) {
		ret = -ENOMEM;
		goto out_free;
	}

	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_SEND_MODEM_BIN);
	if (ret)
		goto out_free;

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, fw->data,
				   A900A_MODEM_BUNDLE_HDR_LEN);
	if (ret)
		goto out_free;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, hdr_rsp, sizeof(*hdr_rsp),
				   A900A_FW_PL_STATUS_TIMEOUT_MS);
	if (ret)
		goto out_free;

	status = le32_to_cpu(hdr_rsp->status);
	if (status) {
		dev_err(dev, "a900a stage4: modem hdr rsp error status=0x%08x\n",
			status);
		ret = -EIO;
		goto out_free;
	}

	hdr_total_len = le32_to_cpu(hdr_rsp->hdr_total_len);
	if (hdr_total_len <= A900A_MODEM_BUNDLE_HDR_LEN ||
	    hdr_total_len > fw->size) {
		dev_err(dev, "a900a stage4: invalid modem hdr_total_len=%u (fw=%zu)\n",
			hdr_total_len, fw->size);
		ret = -EPROTO;
		goto out_free;
	}

	ret = a900a_cldma_send_buf(ctx, ap_ctrl,
				   fw->data + A900A_MODEM_BUNDLE_HDR_LEN,
				   hdr_total_len - A900A_MODEM_BUNDLE_HDR_LEN);
	if (ret)
		goto out_free;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, seg_rsp, sizeof(*seg_rsp),
				   A900A_FW_PL_STATUS_TIMEOUT_MS);
	if (ret)
		goto out_free;

	status = le32_to_cpu(seg_rsp->status);
	if (status) {
		dev_err(dev, "a900a stage4: modem seg rsp error status=0x%08x\n",
			status);
		ret = -EIO;
		goto out_free;
	}

	num_segs = le32_to_cpu(seg_rsp->num_segs);
	if (!num_segs || num_segs > A900A_MODEM_RSP_MAX_SEGS) {
		dev_err(dev, "a900a stage4: invalid modem num_segs=%u\n", num_segs);
		ret = -EPROTO;
		goto out_free;
	}

	for (i = 0; i < num_segs; i++) {
		u32 off = le32_to_cpu(seg_rsp->segs[i].offset);
		u32 len = le32_to_cpu(seg_rsp->segs[i].length);

		if (!len || off > fw->size || len > fw->size - off) {
			dev_err(dev,
				"a900a stage4: invalid modem seg[%u] off=0x%x len=0x%x (fw=%zu)\n",
				i, off, len, fw->size);
			ret = -EPROTO;
			goto out_free;
		}

		ret = a900a_cldma_send_buf(ctx, ap_ctrl, fw->data + off, len);
		if (ret)
			goto out_free;
	}

	ret = a900a_check_pl_status(ap_ctrl, ctx, A900A_PL_CMD_SEND_MODEM_BIN,
				    A900A_FW_PL_STATUS_TIMEOUT_MS);
	if (ret)
		goto out_free;

	if (sent)
		*sent = true;

	dev_info(dev, "a900a stage4: sent %s (%zu bytes, %u segs, cmd=0x%02x)\n",
		 fw_name, fw->size, num_segs, A900A_PL_CMD_SEND_MODEM_BIN);

out_free:
	kfree(seg_rsp);
	kfree(hdr_rsp);
out_release:
	release_firmware(fw);
	return ret;
}

static int a900a_start_raw_cldma(struct cldma_ctrl *ap_ctrl)
{
	int ret;

	t7xx_cldma_stop(ap_ctrl);
	t7xx_cldma_hif_hw_init(ap_ctrl);
	ret = t7xx_cldma_switch_cfg(ap_ctrl, CLDMA_BROM_FW_CFG);
	if (ret)
		return ret;

	t7xx_cldma_set_raw_rx(ap_ctrl, 0, t7xx_a900a_raw_rx_skb);
	t7xx_cldma_start(ap_ctrl);
	return 0;
}

static bool a900a_should_fallback_poll(struct t7xx_a900a_fw_ctx *ctx)
{
	if (!ctx->last_step)
		return false;

	return strcmp(ctx->last_step, "brom_handshake") == 0 ||
	       strcmp(ctx->last_step, "brom_pubk_hash") == 0 ||
	       strcmp(ctx->last_step, "brom_load_bl_cmd") == 0;
}

/**
 * t7xx_a900a_boot_firmware() - Execute Stage-4 A900A BROM -> PL -> LK -> Linux boot.
 * @md: Modem context structure.
 * @out_status: Optional pointer receiving final T7XX_PCIE_MISC_DEV_STATUS value.
 *
 * Configures CLDMA0 (CLDMA_ID_AP) in raw BROM/FW download mode, completes the
 * BROM serial handshake and FLB Preloader load, streams Preloader bundle images
 * via 0x78/0x74/0x73/0x7a/0x76/0x72, and tears down raw download queues cleanly
 * on completion or failure.
 *
 * Return: 0 on reaching Linux/LK stage (or non-fatal firmware absence reported via
 * ctx->state), negative errno on transport/protocol errors.
 */
int t7xx_a900a_boot_firmware(struct t7xx_modem *md, u32 *out_status)
{
	struct t7xx_pci_dev *t7xx_dev = md->t7xx_dev;
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct cldma_ctrl *ap_ctrl = md->md_ctrl[CLDMA_ID_AP];
	struct device *dev = &t7xx_dev->pdev->dev;
	u32 status, stage;
	int ret;

	if (!ctx || !ap_ctrl)
		return -EINVAL;

	status = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	ctx->dev_sts = status;
	stage = FIELD_GET(MISC_STAGE_MASK, status);
	if (out_status)
		*out_status = status;

	if (stage == T7XX_DEV_STAGE_LINUX) {
		ctx->state = A900A_FW_READY;
		ctx->last_err = 0;
		ctx->last_step = "linux_already";
		return 0;
	}

	ctx->state = A900A_FW_LOADING;
	ctx->last_err = 0;
	ctx->rx_skbs = 0;
	ctx->rx_bytes = 0;
	ctx->last_rx_len = 0;
	memset(ctx->last_rx_preview, 0, sizeof(ctx->last_rx_preview));
	ctx->poll_active = t7xx_a900a_brom_poll_enabled();
	skb_queue_purge(&ctx->rx_queue);

	ret = a900a_start_raw_cldma(ap_ctrl);
	if (ret)
		goto err_stop_cldma;

	if (stage == T7XX_DEV_STAGE_BROM_PRE || stage == T7XX_DEV_STAGE_INIT) {
		ret = a900a_load_preloader_brom(t7xx_dev, ap_ctrl);
		if (ret == -ETIMEDOUT) {
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
			if (!ctx->poll_active &&
			    t7xx_a900a_auto_fallback_enabled() &&
			    a900a_should_fallback_poll(ctx)) {
				dev_warn(dev,
					 "a900a stage4: retrying BROM load with 1 ms CLDMA0 polling fallback\n");
				t7xx_cldma_set_raw_rx(ap_ctrl, 0, NULL);
				t7xx_cldma_stop(ap_ctrl);
				t7xx_cldma_late_release(ap_ctrl);
				skb_queue_purge(&ctx->rx_queue);
				ctx->poll_active = true;
				ret = a900a_start_raw_cldma(ap_ctrl);
				if (ret)
					goto err_stop_cldma;
				ret = a900a_load_preloader_brom(t7xx_dev, ap_ctrl);
				if (ret && ret != -ENOENT)
					a900a_log_diag(t7xx_dev, ap_ctrl,
						       ctx->last_step, ret);
			}
		} else if (ret && ret != -ENOENT) {
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		}
		if (ret)
			goto err_stop_cldma;

		ctx->last_step = "wait_pl_stage";
		ret = read_poll_timeout(ioread32, status,
					FIELD_GET(MISC_STAGE_MASK, status) >=
					T7XX_DEV_STAGE_BROM_POST,
					A900A_STAGE_POLL_STEP_US,
					A900A_STAGE_POLL_TIMEOUT_US, false,
					IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
		ctx->dev_sts = status;
		if (ret)
			dev_warn(dev, "a900a stage4: PL stage poll timeout (dev_sts=0x%08x)\n",
				 status);
	}

	ctx->last_step = "pl_auth_bundle";
	ret = a900a_send_pl_image(t7xx_dev, ap_ctrl, A900A_FW_AUTH_BUNDLE,
				  A900A_PL_CMD_SEND_AUTH_BUNDLE, false,
				  &ctx->auth_sent);
	if (ret) {
		if (ret != -ENOENT)
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_devcfg";
	ret = a900a_send_pl_devcfg(ap_ctrl, ctx);
	if (ret) {
		a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_boot_info";
	ret = a900a_recv_pl_boot_info(ap_ctrl, ctx);
	if (ret) {
		a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_devinfo";
	ret = a900a_recv_pl_devinfo(ap_ctrl, ctx);
	if (ret) {
		a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_modem_bundle";
	ret = a900a_send_pl_modem_bundle(t7xx_dev, ap_ctrl,
					 A900A_FW_MODEM_BUNDLE,
					 &ctx->modem_sent);
	if (ret) {
		if (ret != -ENOENT)
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_modem_cap";
	ret = a900a_recv_pl_modem_cap(ap_ctrl, ctx);
	if (ret) {
		a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_sys_bundle";
	ret = a900a_send_pl_image(t7xx_dev, ap_ctrl, A900A_FW_SYS_BUNDLE,
				  A900A_PL_CMD_SEND_BUNDLE_IMG, true,
				  &ctx->sys_sent);
	if (ret) {
		if (ret != -ENOENT)
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_boot_bundle";
	ret = a900a_send_pl_image(t7xx_dev, ap_ctrl, A900A_FW_BOOT_BUNDLE,
				  A900A_PL_CMD_SEND_BUNDLE_IMG, true,
				  &ctx->boot_sent);
	if (ret) {
		if (ret != -ENOENT)
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "wait_linux_stage";
	ret = read_poll_timeout(ioread32, status,
				FIELD_GET(MISC_STAGE_MASK, status) == T7XX_DEV_STAGE_LINUX,
				A900A_STAGE_POLL_STEP_US,
				A900A_STAGE_POLL_TIMEOUT_US, false,
				IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	ctx->dev_sts = status;
	if (out_status)
		*out_status = status;

	t7xx_cldma_set_raw_rx(ap_ctrl, 0, NULL);
	t7xx_cldma_stop(ap_ctrl);

	if (ret) {
		a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		ctx->state = A900A_FW_FAILED;
		ctx->last_err = ret;
		return ret;
	}

	ctx->state = A900A_FW_READY;
	ctx->last_err = 0;
	ctx->last_step = "linux_stage_reached";
	return 0;

err_stop_cldma:
	t7xx_cldma_set_raw_rx(ap_ctrl, 0, NULL);
	t7xx_cldma_stop(ap_ctrl);
	/* Drop rings (and any still-queued TX skb) so a retry starts clean */
	t7xx_cldma_late_release(ap_ctrl);
	ctx->last_err = ret;
	if (ctx->state != A900A_FW_NO_FIRMWARE)
		ctx->state = A900A_FW_FAILED;
	return ret;
}
