// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek A900A (M9xx, 14c3:0900) BROM -> Preloader -> LK -> Linux
 * flashless firmware downloader over CLDMA0 Q0.
 *
 * Copyright (c) 2026, Omamobile Project
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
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
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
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
#define A900A_FW_PRELOADER_CUST		"mediatek/a900a/preloader_cust.bin"
#define A900A_FW_AUTH_BUNDLE		"mediatek/a900a/auth-bundle.img"
#define A900A_FW_BOOT_BUNDLE		"mediatek/a900a/boot-bundle.img"
#define A900A_FW_SYS_BUNDLE		"mediatek/a900a/sys-bundle.img"
#define A900A_FW_MODEM_BUNDLE		"mediatek/a900a/modem-bundle.img"
#define A900A_FW_NV_IMPT		"mediatek/a900a/nv_impt.bin"
#define A900A_FW_NV_CALI		"mediatek/a900a/nv_cali.bin"
#define A900A_FW_NV_IML4		"mediatek/a900a/nv_iml4.bin"
#define A900A_FW_NV_USER		"mediatek/a900a/nv_user.bin"
#define A900A_FW_NV_BITMAP		"mediatek/a900a/nv_bitmap.bin"
#define A900A_HBLR_MAGIC		"HBLR"
#define A900A_HBLR_HDR_MIN_LEN		64U

/* FLB (Flashless Boot) protocol constants */
#define A900A_FLB_MAGIC			0x464c4254U	/* "TBLF" LE */
#define A900A_FLB_GFH_HDR_LEN		512U
#define A900A_FLB_VERSION		0U

#define A900A_BROM_CMD_FLB_HANDSHAKE	0xc0
#define A900A_BROM_CMD_SET_IO_TIMEOUT	0xc1
#define A900A_BROM_CMD_GET_EFUSE_PUBLIC	0xc2
#define A900A_BROM_CMD_GET_DEVICE_INFO	0xc3
#define A900A_BROM_CMD_SET_WDT		0xc4

#define A900A_PL_CMD_SEND_DYNAMIC_IMG	0x71
#define A900A_PL_CMD_SEND_BUNDLE_IMG	0x72
#define A900A_PL_CMD_RECV_BOOT_INFO	0x73
#define A900A_PL_CMD_SEND_DEVCFG	0x74
#define A900A_PL_CMD_RECV_MODEM_CAP	0x75
#define A900A_PL_CMD_SEND_MODEM_BIN	0x76
#define A900A_PL_CMD_SEND_AUTH_BUNDLE	0x78
#define A900A_PL_CMD_RECV_DEVINFO	0x7a
#define A900A_PL_CMD_SEND_DDR		0x7e
#define A900A_PL_CMD_RECV_LOG		0x90
#define A900A_PL_CMD_SEND_CDT_HANDOVER	0xa0

#define A900A_PL_ERR_ZERO_DDR_LEN	0x80000009U
#define A900A_PL_ERR_NO_DDR_K		0x80000024U

#define A900A_PL_CDT_LEN		161U
#define A900A_PL_MAX_DBG_LOG_LEN	SZ_64K
#define A900A_PL_LOG_TAIL_LINES		120U
#define A900A_PL_DEVCFG_WORDS		8U
#define A900A_PL_MODEM_CAP_LEN		24U
#define A900A_PL_DYNAMIC_NVRAM_SLOTS	5U
#define A900A_PL_DEVINFO_LEN		36U
#define A900A_PL_MODEM_HDR_LEN		2048U
#define A900A_PL_MODEM_MAX_SEGS		11U

#define A900A_FLB_MSG_LOAD_BIN_HEADER	0xc000U
#define A900A_FLB_MSG_ACK_BIN_HEADER	0xc001U
#define A900A_FLB_MSG_BIN_HEADER_STATUS	0xc003U
#define A900A_FLB_MSG_LOAD_BIN_BODY	0xc004U
#define A900A_FLB_MSG_ACK_BIN_BODY	0xc005U
#define A900A_FLB_MSG_BIN_BODY_STATUS	0xc007U
#define A900A_FLB_MSG_GET_PUBK_HASH	0xc203U
#define A900A_FLB_MSG_ACK_PUBK_HASH	0xc204U
#define A900A_FLB_MSG_PUBK_INFO_STATUS	0xc2ffU

#define A900A_FLB_MAX_PUBK_LEN		512U

#define A900A_FW_RX_TIMEOUT_MS		5000U
#define A900A_PL_DYNAMIC_TIMEOUT_MS	15000U
#define A900A_FW_CHUNK_SZ		SZ_2K
#define A900A_STAGE_POLL_STEP_US	50000U
#define A900A_STAGE_POLL_TIMEOUT_US	5000000U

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

struct a900a_flb_status_rsp {
	struct a900a_flb_msg_header hdr;
	union {
		struct {
			__le16 status_or_csum;
			__le16 codes[4];
			__le16 reserved[3];
		} __packed flb;
		struct {
			__le32 data_len;
			__le32 reserved[3];
		} __packed pubk;
	} u;
} __packed;

struct a900a_pl_devcfg {
	__le32 size;
	__le32 words[A900A_PL_DEVCFG_WORDS];
} __packed;

struct a900a_pl_modem_hdr_rsp {
	__le32 status;
	__le32 main_len;
	__le32 reserved;
} __packed;

struct a900a_pl_modem_seg {
	__le32 off;
	__le32 len;
} __packed;

struct a900a_pl_modem_seg_rsp {
	__le32 status;
	__le32 seg_cnt;
	struct a900a_pl_modem_seg segs[A900A_PL_MODEM_MAX_SEGS];
} __packed;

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

		if (READ_ONCE(md_ctrl->txq[0].budget) <= 0) {
			unsigned long tx_deadline =
				jiffies + msecs_to_jiffies(A900A_FW_RX_TIMEOUT_MS);

			if (a900a_poll_mode(ctx)) {
				while (READ_ONCE(md_ctrl->txq[0].budget) <= 0) {
					t7xx_cldma_poll_q0(md_ctrl);
					if (READ_ONCE(md_ctrl->txq[0].budget) > 0)
						break;
					if (time_after_eq(jiffies, tx_deadline))
						return -ETIMEDOUT;
					usleep_range(900, 1100);
				}
			} else {
				long tmo = msecs_to_jiffies(A900A_FW_RX_TIMEOUT_MS);
				struct cldma_queue *txq = &md_ctrl->txq[0];

				if (wait_event_interruptible_timeout(txq->req_wq,
								     READ_ONCE(txq->budget) > 0,
								     tmo) <= 0 &&
				    READ_ONCE(txq->budget) <= 0)
					return -ETIMEDOUT;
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

static int a900a_send_cmd_echo(struct t7xx_a900a_fw_ctx *ctx,
			       struct cldma_ctrl *md_ctrl, u8 cmd)
{
	struct device *dev = &md_ctrl->t7xx_dev->pdev->dev;
	u8 ack = 0;
	int ret;

	ret = a900a_cldma_send_buf(ctx, md_ctrl, &cmd, sizeof(cmd));
	if (ret)
		return ret;

	ret = a900a_cldma_recv_buf(md_ctrl, ctx, &ack, sizeof(ack),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	if (ack != cmd) {
		size_t preview_len = min_t(size_t, ctx->last_rx_len,
					   sizeof(ctx->last_rx_preview));

		dev_err(dev,
			"a900a stage4: echo mismatch step=%s sent=0x%02x got=0x%02x rx_skbs=%u rx_bytes=%u last_rx_len=%u rx_qlen=%u preview=%*ph\n",
			ctx->last_step ? ctx->last_step : "none", cmd, ack,
			ctx->rx_skbs, ctx->rx_bytes, ctx->last_rx_len,
			skb_queue_len(&ctx->rx_queue),
			(int)preview_len, ctx->last_rx_preview);
		return -EPROTO;
	}

	return 0;
}

static int a900a_wait_flb_rsp(struct cldma_ctrl *ap_ctrl,
			      struct t7xx_a900a_fw_ctx *ctx, u32 expected_id,
			      struct a900a_flb_status_rsp *rsp)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	u32 magic, msg_id;
	int ret;

	memset(rsp, 0, sizeof(*rsp));
	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, rsp, sizeof(*rsp),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	magic = le32_to_cpu(rsp->hdr.magic);
	msg_id = le32_to_cpu(rsp->hdr.msg_id);
	if (magic != A900A_FLB_MAGIC || msg_id != expected_id) {
		dev_err(dev,
			"a900a stage4: flb hdr mismatch step=%s magic=0x%08x msg_id=0x%08x expected=0x%08x len=%u raw=%*ph\n",
			ctx->last_step ? ctx->last_step : "none", magic,
			msg_id, expected_id, le32_to_cpu(rsp->hdr.length),
			(int)sizeof(*rsp), rsp);
		return -EPROTO;
	}

	return 0;
}

static int a900a_check_flb_status_u16(struct device *dev,
				      struct t7xx_a900a_fw_ctx *ctx,
				      const struct a900a_flb_status_rsp *rsp,
				      u16 expected_val, bool check_codes)
{
	u16 val = le16_to_cpu(rsp->u.flb.status_or_csum);
	u16 c0 = le16_to_cpu(rsp->u.flb.codes[0]);
	u16 c1 = le16_to_cpu(rsp->u.flb.codes[1]);
	u16 c2 = le16_to_cpu(rsp->u.flb.codes[2]);
	u16 c3 = le16_to_cpu(rsp->u.flb.codes[3]);

	if (val != expected_val) {
		dev_err(dev,
			"a900a stage4: flb rsp mismatch step=%s msg_id=0x%08x got=0x%04x expected=0x%04x codes=%u:%u:%u:%u raw=%*ph\n",
			ctx->last_step ? ctx->last_step : "none",
			le32_to_cpu(rsp->hdr.msg_id), val, expected_val,
			c0, c1, c2, c3, (int)sizeof(*rsp), rsp);
		return -EIO;
	}

	if (check_codes && (c0 || c1 || c2 || c3)) {
		dev_err(dev,
			"a900a stage4: flb rsp codes error step=%s msg_id=0x%08x codes=%u:%u:%u:%u\n",
			ctx->last_step ? ctx->last_step : "none",
			le32_to_cpu(rsp->hdr.msg_id), c0, c1, c2, c3);
		return -EIO;
	}

	return 0;
}

static int a900a_brom_connect(struct t7xx_pci_dev *t7xx_dev,
			      struct cldma_ctrl *ap_ctrl, bool *pubk_enabled)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	struct a900a_flb_msg_header req;
	struct a900a_flb_status_rsp rsp;
	bool non_zero = false;
	u32 pubk_len, i;
	u8 *pubk_buf;
	int ret;

	ctx->last_step = "brom_connect_cmd";
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_BROM_CMD_GET_EFUSE_PUBLIC);
	if (ret)
		return ret;

	ctx->last_step = "brom_pubk_req";
	memset(&req, 0, sizeof(req));
	req.magic = cpu_to_le32(A900A_FLB_MAGIC);
	req.version = cpu_to_le32(A900A_FLB_VERSION);
	req.msg_id = cpu_to_le32(A900A_FLB_MSG_GET_PUBK_HASH);
	req.length = cpu_to_le32(0);

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, &req, sizeof(req));
	if (ret)
		return ret;

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_ACK_PUBK_HASH, &rsp);
	if (ret)
		return ret;

	pubk_len = le32_to_cpu(rsp.u.pubk.data_len);
	if (!pubk_len || pubk_len > A900A_FLB_MAX_PUBK_LEN || (pubk_len % 4)) {
		dev_err(dev, "a900a stage4: invalid BROM pubk len=%u\n",
			pubk_len);
		return -EPROTO;
	}

	pubk_buf = kmalloc(pubk_len, GFP_KERNEL);
	if (!pubk_buf)
		return -ENOMEM;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, pubk_buf, pubk_len,
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret) {
		kfree(pubk_buf);
		return ret;
	}

	for (i = 0; i < pubk_len; i += 4) {
		if (pubk_buf[i] || pubk_buf[i + 1] ||
		    pubk_buf[i + 2] || pubk_buf[i + 3]) {
			non_zero = true;
			break;
		}
	}
	kfree(pubk_buf);

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_PUBK_INFO_STATUS,
				 &rsp);
	if (ret)
		return ret;

	ret = a900a_check_flb_status_u16(dev, ctx, &rsp, 0, false);
	if (ret)
		return ret;

	if (pubk_enabled)
		*pubk_enabled = non_zero;
	dev_info(dev, "a900a stage4: BROM connect ok (pubk_len=%u, enabled=%d)\n",
		 pubk_len, non_zero);
	return 0;
}

static int a900a_load_preloader_brom(struct t7xx_pci_dev *t7xx_dev,
				     struct cldma_ctrl *ap_ctrl)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	struct a900a_flb_bin_body_info body_info;
	struct a900a_flb_bin_hdr_info hdr_info;
	struct a900a_flb_status_rsp rsp;
	const struct firmware *fw = NULL;
	bool pubk_enabled = false;
	const char *fw_name;
	u16 local_csum;
	int ret;

	/* Stock D1 mtk_thinmd queries BROM efuse public key BEFORE selecting preloader */
	ret = a900a_brom_connect(t7xx_dev, ap_ctrl, &pubk_enabled);
	if (ret)
		return ret;

	ctx->last_step = "request_preloader";
	fw_name = pubk_enabled ? A900A_FW_PRELOADER_CUST : A900A_FW_PRELOADER;
	ret = firmware_request_nowarn(&fw, fw_name, dev);
	if (ret == -ENOENT && pubk_enabled) {
		dev_warn(dev,
			 "a900a stage4: %s absent, falling back to %s\n",
			 fw_name, A900A_FW_PRELOADER);
		fw_name = A900A_FW_PRELOADER;
		ret = firmware_request_nowarn(&fw, fw_name, dev);
	}
	if (ret) {
		dev_info(dev, "a900a stage4: firmware %s unavailable (%d); skipping download\n",
			 fw_name, ret);
		ctx->state = A900A_FW_NO_FIRMWARE;
		return ret;
	}

	if (fw->size <= A900A_FLB_GFH_HDR_LEN ||
	    memcmp(fw->data, "MMM", 3) != 0) {
		dev_err(dev, "a900a stage4: invalid preloader image %s (size=%zu)\n",
			fw_name, fw->size);
		ret = -EINVAL;
		goto out_release;
	}

	dev_info(dev, "a900a stage4: using %s (%zu bytes, pubk=%d)\n",
		 fw_name, fw->size, pubk_enabled);

	ctx->last_step = "brom_handshake_cmd";
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_BROM_CMD_FLB_HANDSHAKE);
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

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_ACK_BIN_HEADER, &rsp);
	if (ret)
		goto out_release;

	ret = a900a_check_flb_status_u16(dev, ctx, &rsp, 0, false);
	if (ret)
		goto out_release;

	local_csum = a900a_xor16_csum(fw->data, A900A_FLB_GFH_HDR_LEN);
	ret = a900a_cldma_send_buf(ctx, ap_ctrl, fw->data, A900A_FLB_GFH_HDR_LEN);
	if (ret)
		goto out_release;

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_BIN_HEADER_STATUS,
				 &rsp);
	if (ret)
		goto out_release;

	ret = a900a_check_flb_status_u16(dev, ctx, &rsp, local_csum, false);
	if (ret)
		goto out_release;

	ctx->last_step = "brom_bin_body";
	memset(&body_info, 0, sizeof(body_info));
	body_info.hdr.magic = cpu_to_le32(A900A_FLB_MAGIC);
	body_info.hdr.version = cpu_to_le32(A900A_FLB_VERSION);
	body_info.hdr.msg_id = cpu_to_le32(A900A_FLB_MSG_LOAD_BIN_BODY);
	body_info.hdr.length = cpu_to_le32(fw->size - A900A_FLB_GFH_HDR_LEN);

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, &body_info, sizeof(body_info));
	if (ret)
		goto out_release;

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_ACK_BIN_BODY, &rsp);
	if (ret)
		goto out_release;

	ret = a900a_check_flb_status_u16(dev, ctx, &rsp, 0, false);
	if (ret)
		goto out_release;

	local_csum = a900a_xor16_csum(fw->data + A900A_FLB_GFH_HDR_LEN,
				      fw->size - A900A_FLB_GFH_HDR_LEN);
	ret = a900a_cldma_send_buf(ctx, ap_ctrl,
				   fw->data + A900A_FLB_GFH_HDR_LEN,
				   fw->size - A900A_FLB_GFH_HDR_LEN);
	if (ret)
		goto out_release;

	ret = a900a_wait_flb_rsp(ap_ctrl, ctx, A900A_FLB_MSG_BIN_BODY_STATUS,
				 &rsp);
	if (ret)
		goto out_release;

	ret = a900a_check_flb_status_u16(dev, ctx, &rsp, local_csum, true);
	if (ret)
		goto out_release;

	dev_info(dev, "a900a stage4: preloader download complete (%zu bytes, poll=%d)\n",
		 fw->size, a900a_poll_mode(ctx));

out_release:
	release_firmware(fw);
	return ret;
}

static int a900a_pl_recv_status_timeout(struct t7xx_a900a_fw_ctx *ctx,
					struct cldma_ctrl *ap_ctrl, u8 cmd,
					unsigned int timeout_ms)
{
	struct device *dev = &ap_ctrl->t7xx_dev->pdev->dev;
	__le32 pl_rsp = 0;
	u32 pl_status;
	int ret;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &pl_rsp, sizeof(pl_rsp),
				   timeout_ms);
	if (ret)
		return ret;

	pl_status = le32_to_cpu(pl_rsp);
	if (pl_status) {
		dev_err(dev,
			"a900a stage4: PL status error step=%s cmd=0x%02x status=0x%08x\n",
			ctx->last_step ? ctx->last_step : "none", cmd, pl_status);
		return -EIO;
	}

	return 0;
}

static int a900a_pl_recv_status(struct t7xx_a900a_fw_ctx *ctx,
				struct cldma_ctrl *ap_ctrl, u8 cmd)
{
	return a900a_pl_recv_status_timeout(ctx, ap_ctrl, cmd,
					    A900A_FW_RX_TIMEOUT_MS);
}

static int a900a_send_pl_image(struct t7xx_pci_dev *t7xx_dev,
			       struct cldma_ctrl *ap_ctrl,
			       const char *fw_name, u8 pl_cmd,
			       bool check_pl_status, bool required, bool *sent)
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

	if (check_pl_status) {
		ret = a900a_pl_recv_status(ctx, ap_ctrl, pl_cmd);
		if (ret)
			goto out_release;
	}

	if (sent)
		*sent = true;

	dev_info(dev, "a900a stage4: sent %s (%zu bytes, cmd=0x%02x)\n",
		 fw_name, fw->size, pl_cmd);

out_release:
	release_firmware(fw);
	return ret;
}

static int a900a_pl_init_session(struct t7xx_pci_dev *t7xx_dev,
				 struct cldma_ctrl *ap_ctrl)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	__le32 devinfo[A900A_PL_DEVINFO_LEN / 4];
	struct a900a_pl_devcfg devcfg;
	u8 boot_info = 0;
	int ret;

	ctx->last_step = "pl_send_devcfg";
	memset(&devcfg, 0, sizeof(devcfg));
	devcfg.size = cpu_to_le32(sizeof(devcfg));
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_SEND_DEVCFG);
	if (ret)
		return ret;
	ret = a900a_cldma_send_buf(ctx, ap_ctrl, &devcfg, sizeof(devcfg));
	if (ret)
		return ret;
	ret = a900a_pl_recv_status(ctx, ap_ctrl, A900A_PL_CMD_SEND_DEVCFG);
	if (ret)
		return ret;

	ctx->last_step = "pl_recv_boot_info";
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_RECV_BOOT_INFO);
	if (ret)
		return ret;
	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &boot_info, sizeof(boot_info),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;
	dev_info(dev, "a900a stage4: PL boot_info=0x%02x\n", boot_info);

	/*
	 * PL_CMD_SEND_DDR (0x7e) exits PH1_MID, initializes DRAM (setting bit 17
	 * in dev_sts), and enters PH2 even with ddr_len=0, where preloader_cust
	 * reports 0x80000009 (zero DDR payload) or 0x80000024 (no cached DDR-K).
	 */
	ctx->last_step = "pl_send_ddr";
	{
		__le32 ddr_len = 0, ddr_rsp = 0;
		u32 ddr_status;

		ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_SEND_DDR);
		if (ret)
			return ret;
		ret = a900a_cldma_send_buf(ctx, ap_ctrl, &ddr_len,
					   sizeof(ddr_len));
		if (ret)
			return ret;
		ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &ddr_rsp,
					   sizeof(ddr_rsp),
					   A900A_FW_RX_TIMEOUT_MS);
		if (ret)
			return ret;
		ddr_status = le32_to_cpu(ddr_rsp);
		if (ddr_status && ddr_status != A900A_PL_ERR_ZERO_DDR_LEN &&
		    ddr_status != A900A_PL_ERR_NO_DDR_K) {
			dev_err(dev, "a900a stage4: PL send_ddr error status=0x%08x\n",
				ddr_status);
			return -EIO;
		}
		dev_info(dev, "a900a stage4: PL PH2 entered (ddr_status=0x%08x)\n",
			 ddr_status);
	}

	ctx->last_step = "pl_recv_devinfo";
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_RECV_DEVINFO);
	if (ret)
		return ret;
	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, devinfo, sizeof(devinfo),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	dev_info(dev, "a900a stage4: PL init session complete (devinfo0=0x%08x)\n",
		 le32_to_cpu(devinfo[0]));
	return 0;
}

static bool a900a_pl_log_is_sensitive(const char *line)
{
	static const char *const keys[] = {
		"imei", "serial", "dsn", "psn", "bt_addr", "wlan_mac", "mddata",
	};
	size_t i, pos, klen, len = strlen(line);

	for (i = 0; i < ARRAY_SIZE(keys); i++) {
		klen = strlen(keys[i]);
		if (len < klen)
			continue;
		for (pos = 0; pos <= len - klen; pos++) {
			if (!strncasecmp(line + pos, keys[i], klen))
				return true;
		}
	}

	return false;
}

static unsigned int a900a_pl_log_walk(struct device *dev, const char *buf,
				      u32 log_len, unsigned int skip)
{
	unsigned int idx = 0;
	u32 pos = 0;

	while (pos < log_len) {
		const char *cur;
		size_t len;

		if (!buf[pos]) {
			pos++;
			continue;
		}
		cur = &buf[pos];
		len = strlen(cur);
		pos += len + 1;
		if (a900a_pl_log_is_sensitive(cur))
			continue;
		if (dev && idx >= skip)
			dev_info(dev, "a900a pl_log: %s\n", cur);
		idx++;
	}

	return idx;
}

static void a900a_pl_dump_dbg_log(struct t7xx_pci_dev *t7xx_dev,
				  struct cldma_ctrl *ap_ctrl, bool tail_only)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	unsigned int total, skip;
	char *buf;
	__le32 le_len = 0;
	u32 log_len, pos;
	int ret;

	if (!ctx || ctx->dev_sts == 0xffffffffU)
		return;

	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_RECV_LOG);
	if (ret)
		return;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &le_len, sizeof(le_len),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return;

	log_len = le32_to_cpu(le_len);
	dev_info(dev, "a900a pl_log: len=%u\n", log_len);
	if (!log_len || log_len > A900A_PL_MAX_DBG_LOG_LEN)
		return;

	buf = kvmalloc(log_len + 1, GFP_KERNEL);
	if (!buf)
		return;

	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, buf, log_len,
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret) {
		kvfree(buf);
		return;
	}

	for (pos = 0; pos < log_len; pos++) {
		if (buf[pos] == '\n' || buf[pos] == '\r')
			buf[pos] = '\0';
	}
	buf[log_len] = '\0';

	total = a900a_pl_log_walk(NULL, buf, log_len, 0);
	skip = (tail_only && total > A900A_PL_LOG_TAIL_LINES) ?
		total - A900A_PL_LOG_TAIL_LINES : 0;
	a900a_pl_log_walk(dev, buf, log_len, skip);
	kvfree(buf);
}

static int a900a_pl_send_dynamic_nvram(struct t7xx_pci_dev *t7xx_dev,
				       struct cldma_ctrl *ap_ctrl)
{
	static const char *const nv_fws[A900A_PL_DYNAMIC_NVRAM_SLOTS] = {
		A900A_FW_NV_IMPT,
		A900A_FW_NV_CALI,
		A900A_FW_NV_IML4,
		A900A_FW_NV_USER,
		A900A_FW_NV_BITMAP,
	};
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	u8 cap[A900A_PL_MODEM_CAP_LEN] = {};
	size_t total_bytes = 0;
	unsigned int loaded = 0;
	unsigned int i;
	int ret;

	ctx->last_step = "pl_modem_cap";
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_RECV_MODEM_CAP);
	if (ret)
		return ret;
	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, cap, sizeof(cap),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		return ret;

	dev_info(dev, "a900a stage4: PL modem_cap pre_nvram=%u nvram_mode=%u\n",
		 cap[4], cap[5]);
	if (!cap[4])
		return 0;

	/*
	 * preloader_cust enables pre-nvram=1, deferring ccci_md_post_init()
	 * and AP-preloaded NVRAM checksum verification (ram_compare_checksum_data)
	 * until all five 0x71 PL_CMD_SEND_DYNAMIC_IMG slots finish. Send the
	 * 5 HBLR bundles in Stock D1 mtk_thinmd order when staged, falling back
	 * to size=0 zero-init per absent/unaligned slot.
	 */
	ctx->last_step = "pl_dynamic_nvram";
	for (i = 0; i < A900A_PL_DYNAMIC_NVRAM_SLOTS; i++) {
		const struct firmware *fw = NULL;
		__le32 img_size = 0;

		ret = firmware_request_nowarn(&fw, nv_fws[i], dev);
		if (!ret) {
			u32 hblr_sz = fw->size >= A900A_HBLR_HDR_MIN_LEN ?
				      get_unaligned_le32(fw->data + 4) : 0;

			if (fw->size < A900A_HBLR_HDR_MIN_LEN ||
			    (fw->size & 0xf) || fw->size > U32_MAX ||
			    memcmp(fw->data, A900A_HBLR_MAGIC, 4) != 0 ||
			    hblr_sz != fw->size) {
				dev_warn(dev,
					 "a900a stage4: dynamic NVRAM %s invalid/unaligned (size=%zu hblr=%u); zero-init slot %u\n",
					 nv_fws[i], fw->size, hblr_sz, i);
				release_firmware(fw);
				fw = NULL;
			} else {
				img_size = cpu_to_le32((u32)fw->size);
			}
		} else {
			dev_info(dev,
				 "a900a stage4: dynamic NVRAM %s absent (%d); zero-init slot %u\n",
				 nv_fws[i], ret, i);
		}

		ret = a900a_send_cmd_echo(ctx, ap_ctrl,
					  A900A_PL_CMD_SEND_DYNAMIC_IMG);
		if (ret) {
			release_firmware(fw);
			return ret;
		}
		ret = a900a_cldma_send_buf(ctx, ap_ctrl, &img_size,
					   sizeof(img_size));
		if (ret) {
			release_firmware(fw);
			return ret;
		}
		if (fw) {
			ret = a900a_cldma_send_buf(ctx, ap_ctrl, fw->data,
						   fw->size);
			if (!ret) {
				loaded++;
				total_bytes += fw->size;
			}
			release_firmware(fw);
			if (ret)
				return ret;
		}
		ret = a900a_pl_recv_status_timeout(ctx, ap_ctrl,
						   A900A_PL_CMD_SEND_DYNAMIC_IMG,
						   A900A_PL_DYNAMIC_TIMEOUT_MS);
		if (ret)
			return ret;
	}

	dev_info(dev, "a900a stage4: PL dynamic NVRAM acked (%u slots, preloaded=%u bytes=%zu)\n",
		 A900A_PL_DYNAMIC_NVRAM_SLOTS, loaded, total_bytes);
	a900a_pl_dump_dbg_log(t7xx_dev, ap_ctrl, true);
	return 0;
}

static int a900a_pl_send_cdt_handover(struct t7xx_pci_dev *t7xx_dev,
				      struct cldma_ctrl *ap_ctrl)
{
	static const char *const plat_props[] = {
		"platform", "product", "stage", "major", "minor",
		"variant", "modem_sku", "modem_hw", "rf_sub", "rfid",
	};
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	struct device_node *plat_np, *cfg_np;
	const char *cfg_str;
	__le32 le_len;
	u32 vals[ARRAY_SIZE(plat_props)] = { };
	u8 *cdt;
	__le32 *words;
	int i, ret;

	plat_np = of_find_node_by_path("/chosen/plat");
	if (!plat_np)
		return 0;

	for (i = 0; i < ARRAY_SIZE(plat_props); i++)
		of_property_read_u32(plat_np, plat_props[i], &vals[i]);
	of_node_put(plat_np);

	cdt = kzalloc(A900A_PL_CDT_LEN, GFP_KERNEL);
	if (!cdt)
		return -ENOMEM;

	words = (__le32 *)cdt;
	words[0] = cpu_to_le32(1);
	for (i = 0; i < ARRAY_SIZE(plat_props); i++)
		words[i + 1] = cpu_to_le32(vals[i]);

	/* Pass DT /chosen/config identity fields solely in-RAM without logging */
	cfg_np = of_find_node_by_path("/chosen/config");
	if (cfg_np) {
		if (!of_property_read_string(cfg_np, "imei1", &cfg_str))
			strscpy(cdt + 0x40, cfg_str, 16);
		if (!of_property_read_string(cfg_np, "imei2", &cfg_str))
			strscpy(cdt + 0x50, cfg_str, 16);
		if (!of_property_read_string(cfg_np, "mddata", &cfg_str))
			strscpy(cdt + 0x60, cfg_str, 65);
		of_node_put(cfg_np);
	}

	ctx->last_step = "pl_cdt_handover";
	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_SEND_CDT_HANDOVER);
	if (ret)
		goto out_free;

	le_len = cpu_to_le32(A900A_PL_CDT_LEN);
	ret = a900a_cldma_send_buf(ctx, ap_ctrl, &le_len, sizeof(le_len));
	if (ret)
		goto out_free;

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, cdt, A900A_PL_CDT_LEN);
	if (ret)
		goto out_free;

	ret = a900a_pl_recv_status(ctx, ap_ctrl,
				   A900A_PL_CMD_SEND_CDT_HANDOVER);
	if (!ret)
		dev_info(dev,
			 "a900a stage4: PL CDT handover ok (platform=%u product=%u stage=%u)\n",
			 vals[0], vals[1], vals[2]);

out_free:
	memzero_explicit(cdt, A900A_PL_CDT_LEN);
	kfree(cdt);
	return ret;
}

static int a900a_send_modem_bundle(struct t7xx_pci_dev *t7xx_dev,
				   struct cldma_ctrl *ap_ctrl,
				   const char *fw_name, bool *sent)
{
	struct t7xx_a900a_fw_ctx *ctx = t7xx_dev->a900a_fw;
	struct device *dev = &t7xx_dev->pdev->dev;
	struct a900a_pl_modem_hdr_rsp hdr_rsp;
	struct a900a_pl_modem_seg_rsp seg_rsp;
	const struct firmware *fw = NULL;
	u32 status, main_len, seg_cnt, i;
	int ret;

	ret = firmware_request_nowarn(&fw, fw_name, dev);
	if (ret) {
		dev_info(dev, "a900a stage4: firmware %s unavailable (%d)\n",
			 fw_name, ret);
		ctx->state = A900A_FW_NO_FIRMWARE;
		return ret;
	}

	if (fw->size <= A900A_PL_MODEM_HDR_LEN) {
		ret = -EINVAL;
		goto out_release;
	}

	ret = a900a_send_cmd_echo(ctx, ap_ctrl, A900A_PL_CMD_SEND_MODEM_BIN);
	if (ret)
		goto out_release;

	ret = a900a_cldma_send_buf(ctx, ap_ctrl, fw->data,
				   A900A_PL_MODEM_HDR_LEN);
	if (ret)
		goto out_release;

	memset(&hdr_rsp, 0, sizeof(hdr_rsp));
	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &hdr_rsp, sizeof(hdr_rsp),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		goto out_release;

	status = le32_to_cpu(hdr_rsp.status);
	main_len = le32_to_cpu(hdr_rsp.main_len);
	if (status) {
		dev_err(dev, "a900a stage4: modem hdr error status=0x%08x\n",
			status);
		ret = -EIO;
		goto out_release;
	}
	if (main_len <= A900A_PL_MODEM_HDR_LEN || main_len > fw->size) {
		dev_err(dev, "a900a stage4: invalid modem main_len=%u (size=%zu)\n",
			main_len, fw->size);
		ret = -EPROTO;
		goto out_release;
	}

	ret = a900a_cldma_send_buf(ctx, ap_ctrl,
				   fw->data + A900A_PL_MODEM_HDR_LEN,
				   main_len - A900A_PL_MODEM_HDR_LEN);
	if (ret)
		goto out_release;

	memset(&seg_rsp, 0, sizeof(seg_rsp));
	ret = a900a_cldma_recv_buf(ap_ctrl, ctx, &seg_rsp, sizeof(seg_rsp),
				   A900A_FW_RX_TIMEOUT_MS);
	if (ret)
		goto out_release;

	status = le32_to_cpu(seg_rsp.status);
	seg_cnt = le32_to_cpu(seg_rsp.seg_cnt);
	if (status) {
		dev_err(dev, "a900a stage4: modem seg hdr error status=0x%08x\n",
			status);
		ret = -EIO;
		goto out_release;
	}
	if (seg_cnt > A900A_PL_MODEM_MAX_SEGS) {
		dev_err(dev, "a900a stage4: invalid modem seg_cnt=%u\n",
			seg_cnt);
		ret = -EPROTO;
		goto out_release;
	}

	for (i = 0; i < seg_cnt; i++) {
		u32 seg_off = le32_to_cpu(seg_rsp.segs[i].off);
		u32 seg_len = le32_to_cpu(seg_rsp.segs[i].len);
		u32 total_off;

		if (!seg_len)
			continue;
		if (check_add_overflow(main_len, seg_off, &total_off) ||
		    (size_t)total_off + seg_len > fw->size ||
		    (size_t)total_off + seg_len < total_off) {
			dev_err(dev,
				"a900a stage4: invalid modem seg[%u] off=%u len=%u size=%zu\n",
				i, seg_off, seg_len, fw->size);
			ret = -EPROTO;
			goto out_release;
		}
		ret = a900a_cldma_send_buf(ctx, ap_ctrl, fw->data + total_off,
					   seg_len);
		if (ret)
			goto out_release;
	}

	ret = a900a_pl_recv_status(ctx, ap_ctrl, A900A_PL_CMD_SEND_MODEM_BIN);
	if (ret)
		goto out_release;

	if (sent)
		*sent = true;

	dev_info(dev, "a900a stage4: sent %s (main=%u segs=%u cmd=0x%02x)\n",
		 fw_name, main_len, seg_cnt, A900A_PL_CMD_SEND_MODEM_BIN);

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

/**
 * t7xx_a900a_boot_firmware() - Execute Stage-4 A900A BROM -> PL -> LK -> Linux boot.
 * @md: Modem context structure.
 * @out_status: Optional pointer receiving final T7XX_PCIE_MISC_DEV_STATUS value.
 *
 * Configures CLDMA0 (CLDMA_ID_AP) in raw BROM/FW download mode, streams preloader
 * and Preloader bundle images when present via firmware_request_nowarn(), and tears
 * down raw download queues cleanly on completion or failure.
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

	if (stage == T7XX_DEV_STAGE_BROM_PRE || stage == T7XX_DEV_STAGE_BROM_POST ||
	    stage == T7XX_DEV_STAGE_INIT) {
		ret = a900a_load_preloader_brom(t7xx_dev, ap_ctrl);
		if (ret == -ETIMEDOUT) {
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
			if (!ctx->poll_active &&
			    t7xx_a900a_auto_fallback_enabled() &&
			    ctx->last_step &&
			    !strncmp(ctx->last_step, "brom_", 5)) {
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

	ret = a900a_pl_send_cdt_handover(t7xx_dev, ap_ctrl);
	if (ret) {
		a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_auth_bundle";
	ret = a900a_send_pl_image(t7xx_dev, ap_ctrl, A900A_FW_AUTH_BUNDLE,
				  A900A_PL_CMD_SEND_AUTH_BUNDLE, true, false,
				  &ctx->auth_sent);
	if (ret) {
		if (ret != -ENOENT)
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ret = a900a_pl_init_session(t7xx_dev, ap_ctrl);
	if (ret) {
		a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	/* Stock D1 order: md/modem-bundle -> sap/sys-bundle -> sap/boot-bundle (jumps to LK) */
	ctx->last_step = "pl_modem_bundle";
	ret = a900a_send_modem_bundle(t7xx_dev, ap_ctrl, A900A_FW_MODEM_BUNDLE,
				      &ctx->modem_sent);
	if (ret) {
		if (ret != -ENOENT)
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_sys_bundle";
	ret = a900a_send_pl_image(t7xx_dev, ap_ctrl, A900A_FW_SYS_BUNDLE,
				  A900A_PL_CMD_SEND_BUNDLE_IMG, true, true,
				  &ctx->sys_sent);
	if (ret) {
		if (ret != -ENOENT)
			a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ret = a900a_pl_send_dynamic_nvram(t7xx_dev, ap_ctrl);
	if (ret) {
		a900a_log_diag(t7xx_dev, ap_ctrl, ctx->last_step, ret);
		goto err_stop_cldma;
	}

	ctx->last_step = "pl_boot_bundle";
	ret = a900a_send_pl_image(t7xx_dev, ap_ctrl, A900A_FW_BOOT_BUNDLE,
				  A900A_PL_CMD_SEND_BUNDLE_IMG, true, true,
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
		ctx->state = A900A_FW_FAILED;
		ctx->last_err = ret;
		return ret;
	}

	ctx->state = A900A_FW_READY;
	ctx->last_err = 0;
	ctx->last_step = "linux_stage_reached";
	return 0;

err_stop_cldma:
	if (ret && ret != -ENOENT && ret != -ETIMEDOUT &&
	    ctx->last_step && !strncmp(ctx->last_step, "pl_", 3))
		a900a_pl_dump_dbg_log(t7xx_dev, ap_ctrl, true);
	t7xx_cldma_set_raw_rx(ap_ctrl, 0, NULL);
	t7xx_cldma_stop(ap_ctrl);
	/* Drop rings (and any still-queued TX skb) so a retry starts clean */
	t7xx_cldma_late_release(ap_ctrl);
	ctx->last_err = ret;
	if (ctx->state != A900A_FW_NO_FIRMWARE)
		ctx->state = A900A_FW_FAILED;
	return ret;
}
