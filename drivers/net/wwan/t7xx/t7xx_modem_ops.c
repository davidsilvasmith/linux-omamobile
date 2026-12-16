// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021, MediaTek Inc.
 * Copyright (c) 2021-2022, Intel Corporation.
 *
 * Authors:
 *  Haijun Liu <haijun.liu@mediatek.com>
 *  Eliot Lee <eliot.lee@intel.com>
 *  Moises Veleta <moises.veleta@intel.com>
 *  Ricardo Martinez <ricardo.martinez@linux.intel.com>
 *
 * Contributors:
 *  Amir Hanania <amir.hanania@intel.com>
 *  Chiranjeevi Rapolu <chiranjeevi.rapolu@intel.com>
 *  Sreehari Kancharla <sreehari.kancharla@intel.com>
 */

#include <linux/acpi.h>
#include <linux/bits.h>
#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/irqreturn.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/pm_runtime.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "t7xx_cldma.h"
#include "t7xx_hif_cldma.h"
#include "t7xx_mhccif.h"
#include "t7xx_modem_ops.h"
#include "t7xx_netdev.h"
#include "t7xx_pci.h"
#include "t7xx_pcie_mac.h"
#include "t7xx_port.h"
#include "t7xx_port_proxy.h"
#include "t7xx_reg.h"
#include "t7xx_state_monitor.h"
#include "t7xx_timesync.h"

#define RT_ID_MD_PORT_ENUM	0
#define RT_ID_AP_PORT_ENUM	1
/* A900A MD->AP HS2 runtime feature query indices (from Stock D1 support_rtft_action) */
#define RT_ID_MD_SBP_ID		0
#define RT_ID_MD_TIMESYNC	2
#define RT_ID_MD_SKIP_MDEE_HS	3
#define RT_TIMESYNC_PAYLOAD_LEN	32
/* Modem feature query identification code - "ICCC" */
#define MD_FEATURE_QUERY_ID	0x49434343

#define FEATURE_VER		GENMASK(7, 4)
#define FEATURE_MSK		GENMASK(3, 0)

#define RGU_RESET_DELAY_MS	10
#define PORT_RESET_DELAY_MS	2000
#define FASTBOOT_RESET_DELAY_MS	2000
#define EX_HS_TIMEOUT_MS	5000
#define EX_HS_POLL_DELAY_MS	10

enum mtk_feature_support_type {
	MTK_FEATURE_DOES_NOT_EXIST,
	MTK_FEATURE_NOT_SUPPORTED,
	MTK_FEATURE_MUST_BE_SUPPORTED,
	MTK_FEATURE_OPTIONAL_SUPPORT,
	MTK_FEATURE_SUPPORT_W_OPTIONAL,
};

static unsigned int t7xx_get_interrupt_status(struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_read_sw_int_sts(t7xx_dev) & t7xx_mhccif_d2h_sw_int_mask(t7xx_dev);
}

static int t7xx_md_queue_pending_gnss(struct t7xx_modem *md)
{
	u32 gnss_mask = t7xx_mhccif_d2h_gnss_mask(md->t7xx_dev);
	u32 gnss_bits;

	if (!gnss_mask)
		return 0;

	gnss_bits = md->exp_id & gnss_mask;
	if (!gnss_bits)
		return 0;

	md->exp_id &= ~gnss_bits;
	atomic_set(&md->gnss_pending_cmd,
		   (gnss_bits & M9XX_D2H_INT_GNSS_DISABLE) ? 2 : 1);
	if (queue_work(md->handshake_wq, &md->gnss_work))
		atomic_inc(&md->t7xx_dev->mhccif_queued_events);

	return (gnss_bits & M9XX_D2H_INT_GNSS_DISABLE) ? 2 : 1;
}

/**
 * t7xx_pci_mhccif_isr() - Process MHCCIF interrupts.
 * @t7xx_dev: MTK device.
 *
 * Check the interrupt status and queue commands accordingly.
 *
 * Returns:
 ** 0		- Success.
 ** -EINVAL	- Failure to get FSM control.
 */
int t7xx_pci_mhccif_isr(struct t7xx_pci_dev *t7xx_dev)
{
	struct t7xx_modem *md = t7xx_dev->md;
	struct t7xx_fsm_ctl *ctl;
	const char *action = "none";
	unsigned int int_sta;
	u32 raw_sts, raw_mask;
	u64 ts_ns;
	int ret = 0;
	u32 mask;

	u32 ex_init = t7xx_mhccif_d2h_ex_init_bit(t7xx_dev);

	ctl = md->fsm_ctl;
	if (!ctl) {
		dev_err_ratelimited(&t7xx_dev->pdev->dev,
				    "MHCCIF interrupt received before initializing MD monitor\n");
		return -EINVAL;
	}

	ts_ns = ktime_get_ns();
	raw_sts = t7xx_mhccif_read_raw_int_sts(t7xx_dev);
	raw_mask = t7xx_mhccif_raw_mask_get(t7xx_dev);

	spin_lock_bh(&md->exp_lock);
	int_sta = t7xx_get_interrupt_status(t7xx_dev);
	md->exp_id |= int_sta;
	if (int_sta)
		atomic_inc(&t7xx_dev->mhccif_consumed_events);

	if (md->exp_id & ex_init) {
		if (ctl->md_state == MD_STATE_INVALID ||
		    ctl->md_state == MD_STATE_WAITING_FOR_HS1 ||
		    ctl->md_state == MD_STATE_WAITING_FOR_HS2 ||
		    ctl->md_state == MD_STATE_READY) {
			md->exp_id &= ~ex_init;
			ret = t7xx_fsm_recv_md_intr(ctl, MD_IRQ_CCIF_EX);
			if (!ret)
				atomic_inc(&t7xx_dev->mhccif_queued_events);
			action = "ccif_ex";
		}
	} else if (t7xx_mhccif_d2h_port_enum_bit(t7xx_dev) &&
		   (md->exp_id & t7xx_mhccif_d2h_port_enum_bit(t7xx_dev))) {
		md->exp_id &= ~t7xx_mhccif_d2h_port_enum_bit(t7xx_dev);

		if (ctl->curr_state == FSM_STATE_INIT || ctl->curr_state == FSM_STATE_PRE_START ||
		    ctl->curr_state == FSM_STATE_STOPPED) {
			ret = t7xx_fsm_recv_md_intr(ctl, MD_IRQ_PORT_ENUM);
			if (!ret)
				atomic_inc(&t7xx_dev->mhccif_queued_events);
			action = "port_enum";
		} else {
			action = "port_enum_ignored_state";
		}
	} else if (ctl->md_state == MD_STATE_WAITING_FOR_HS1 ||
		   (t7xx_mhccif_is_a900a(t7xx_dev) &&
		    ctl->md_state == MD_STATE_WAITING_FOR_HS2)) {
		u32 md_hk = t7xx_mhccif_d2h_async_md_hk_bit(t7xx_dev);
		u32 ap_hk = t7xx_mhccif_d2h_async_ap_hk_bit(t7xx_dev);
		bool handled_md = false, handled_ap = false;

		mask = t7xx_mhccif_mask_get(t7xx_dev);
		if ((md->exp_id & md_hk) && !(mask & md_hk)) {
			md->exp_id &= ~md_hk;
			if (queue_work(md->handshake_wq, &md->handshake_work))
				atomic_inc(&t7xx_dev->mhccif_queued_events);
			t7xx_mhccif_mask_set(t7xx_dev, md_hk);
			handled_md = true;
		}

		if (t7xx_mhccif_is_a900a(t7xx_dev) &&
		    (md->exp_id & ap_hk) && !(mask & ap_hk)) {
			md->exp_id &= ~ap_hk;
			if (queue_work(md->handshake_wq, &md->ap_handshake_work))
				atomic_inc(&t7xx_dev->mhccif_queued_events);
			t7xx_mhccif_mask_set(t7xx_dev, ap_hk);
			handled_ap = true;
		}

		if (handled_md && handled_ap)
			action = "async_md_ap_hk";
		else if (handled_md)
			action = "async_md_hk";
		else if (handled_ap)
			action = "async_ap_hk";
	}

	if (ctl->md_state == MD_STATE_READY) {
		int gnss_cmd = t7xx_md_queue_pending_gnss(md);

		if (gnss_cmd == 2)
			action = "gnss_disable";
		else if (gnss_cmd == 1)
			action = "gnss_enable";
	}
	spin_unlock_bh(&md->exp_lock);

	dev_info_ratelimited(&t7xx_dev->pdev->dev,
			     "a900a_hs_trace pci_mhccif_isr t_ns=%llu raw_sts=0x%08x raw_mask=0x%08x sw_sta=0x%08x exp_id=0x%x md_st=%d fsm=%u action=%s ret=%d\n",
			     (unsigned long long)ts_ns, raw_sts, raw_mask,
			     int_sta, md->exp_id, (int)ctl->md_state,
			     ctl->curr_state, action, ret);

	return ret;
}

static void t7xx_clr_device_irq_via_pcie(struct t7xx_pci_dev *t7xx_dev)
{
	struct t7xx_addr_base *pbase_addr = &t7xx_dev->base_addr;
	void __iomem *reset_pcie_reg;
	u32 val;

	reset_pcie_reg = pbase_addr->pcie_ext_reg_base + TOPRGU_CH_PCIE_IRQ_STA -
			  pbase_addr->pcie_dev_reg_trsl_addr;
	val = ioread32(reset_pcie_reg);
	iowrite32(val, reset_pcie_reg);
}

void t7xx_clear_rgu_irq(struct t7xx_pci_dev *t7xx_dev)
{
	/* Clear L2 (TOPRGU_CH_PCIE_IRQ_STA 0x1000790c is unmapped on A900A) */
	if (!t7xx_mhccif_is_a900a(t7xx_dev))
		t7xx_clr_device_irq_via_pcie(t7xx_dev);
	/* Clear L1 */
	t7xx_pcie_mac_clear_int_status(t7xx_dev, SAP_RGU_INT);
}

static int t7xx_acpi_reset(struct t7xx_pci_dev *t7xx_dev, char *fn_name)
{
	struct device *dev = &t7xx_dev->pdev->dev;
	int ret;

#ifdef CONFIG_ACPI
	acpi_handle handle = ACPI_HANDLE(dev);

	if (handle) {
		struct acpi_buffer buffer = { ACPI_ALLOCATE_BUFFER, NULL };
		acpi_status acpi_ret;

		if (acpi_has_method(handle, fn_name)) {
			acpi_ret = acpi_evaluate_object(handle, fn_name, NULL, &buffer);
			if (ACPI_FAILURE(acpi_ret)) {
				dev_err(dev, "%s method fail: %s\n", fn_name,
					acpi_format_exception(acpi_ret));
				return -EFAULT;
			}
			kfree(buffer.pointer);
			return 0;
		}
		dev_dbg(dev, "%s ACPI method not found, falling back to FLR\n", fn_name);
	}
#endif
	ret = pci_reset_function(t7xx_dev->pdev);
	if (ret) {
		dev_err(dev, "Failed to reset device, error:%d\n", ret);
		return ret;
	}

	return 0;
}

static void t7xx_host_event_notify(struct t7xx_pci_dev *t7xx_dev, unsigned int event_id)
{
	u32 value;

	value = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	value &= ~HOST_EVENT_MASK;
	value |= FIELD_PREP(HOST_EVENT_MASK, event_id);
	iowrite32(value, IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
}

int t7xx_reset_device(struct t7xx_pci_dev *t7xx_dev, enum reset_type type)
{
	int ret = 0;

	pci_save_state(t7xx_dev->pdev);
	t7xx_pci_reprobe_early(t7xx_dev);
	t7xx_mode_update(t7xx_dev, T7XX_RESET);
	WRITE_ONCE(t7xx_dev->debug_ports_show, false);

	if (type == FLDR) {
		ret = t7xx_acpi_reset(t7xx_dev, "_RST");
	} else if (type == PLDR) {
		ret = t7xx_acpi_reset(t7xx_dev, "MRST._RST");
	} else if (type == FASTBOOT) {
		t7xx_host_event_notify(t7xx_dev, FASTBOOT_DL_NOTIFY);
		t7xx_mhccif_h2d_swint_trigger(t7xx_dev, H2D_CH_DEVICE_RESET);
		msleep(FASTBOOT_RESET_DELAY_MS);
	}

	pci_restore_state(t7xx_dev->pdev);
	if (ret)
		return ret;

	return t7xx_pci_reprobe(t7xx_dev, true);
}

static void t7xx_reset_device_via_pmic(struct t7xx_pci_dev *t7xx_dev)
{
	u32 val;

	val = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	if (val & MISC_RESET_TYPE_PLDR)
		t7xx_reset_device(t7xx_dev, PLDR);
	else if (val & MISC_RESET_TYPE_FLDR)
		t7xx_reset_device(t7xx_dev, FLDR);
}

static irqreturn_t t7xx_rgu_isr_thread(int irq, void *data)
{
	struct t7xx_pci_dev *t7xx_dev = data;

	msleep(RGU_RESET_DELAY_MS);
	t7xx_reset_device_via_pmic(t7xx_dev);
	return IRQ_HANDLED;
}

static irqreturn_t t7xx_rgu_isr_handler(int irq, void *data)
{
	struct t7xx_pci_dev *t7xx_dev = data;
	struct t7xx_modem *modem;

	t7xx_clear_rgu_irq(t7xx_dev);
	if (!t7xx_dev->rgu_pci_irq_en)
		return IRQ_HANDLED;

	modem = t7xx_dev->md;
	modem->rgu_irq_asserted = true;
	t7xx_pcie_mac_clear_int(t7xx_dev, SAP_RGU_INT);
	return IRQ_WAKE_THREAD;
}

static void t7xx_pcie_register_rgu_isr(struct t7xx_pci_dev *t7xx_dev)
{
	/* Registers RGU callback ISR with PCIe driver */
	t7xx_pcie_mac_clear_int(t7xx_dev, SAP_RGU_INT);
	t7xx_pcie_mac_clear_int_status(t7xx_dev, SAP_RGU_INT);

	t7xx_dev->intr_handler[SAP_RGU_INT] = t7xx_rgu_isr_handler;
	t7xx_dev->intr_thread[SAP_RGU_INT] = t7xx_rgu_isr_thread;
	t7xx_dev->callback_param[SAP_RGU_INT] = t7xx_dev;
	t7xx_pcie_mac_set_int(t7xx_dev, SAP_RGU_INT);
}

/**
 * t7xx_cldma_exception() - CLDMA exception handler.
 * @md_ctrl: modem control struct.
 * @stage: exception stage.
 *
 * Part of the modem exception recovery.
 * Stages are one after the other as describe below:
 * HIF_EX_INIT:		Disable and clear TXQ.
 * HIF_EX_CLEARQ_DONE:	Disable RX, flush TX/RX workqueues and clear RX.
 * HIF_EX_ALLQ_RESET:	HW is back in safe mode for re-initialization and restart.
 */

/* Modem Exception Handshake Flow
 *
 * Modem HW Exception interrupt received
 *           (MD_IRQ_CCIF_EX)
 *                   |
 *         +---------v--------+
 *         |   HIF_EX_INIT    | : Disable and clear TXQ
 *         +------------------+
 *                   |
 *         +---------v--------+
 *         | HIF_EX_INIT_DONE | : Wait for the init to be done
 *         +------------------+
 *                   |
 *         +---------v--------+
 *         |HIF_EX_CLEARQ_DONE| : Disable and clear RXQ
 *         +------------------+ : Flush TX/RX workqueues
 *                   |
 *         +---------v--------+
 *         |HIF_EX_ALLQ_RESET | : Restart HW and CLDMA
 *         +------------------+
 */
static void t7xx_cldma_exception(struct cldma_ctrl *md_ctrl, enum hif_ex_stage stage)
{
	switch (stage) {
	case HIF_EX_INIT:
		t7xx_cldma_stop_all_qs(md_ctrl, MTK_TX);
		t7xx_cldma_clear_all_qs(md_ctrl, MTK_TX);
		break;

	case HIF_EX_CLEARQ_DONE:
		/* We do not want to get CLDMA IRQ when MD is
		 * resetting CLDMA after it got clearq_ack.
		 */
		t7xx_cldma_stop_all_qs(md_ctrl, MTK_RX);
		t7xx_cldma_stop(md_ctrl);

		if (md_ctrl->hif_id == CLDMA_ID_MD) {
			if (md_ctrl->hw_info.is_m9xx)
				t7xx_cldma_hw_reset_m9xx(&md_ctrl->hw_info);
			else
				t7xx_cldma_hw_reset(md_ctrl->t7xx_dev->base_addr.infracfg_ao_base);
		}

		t7xx_cldma_clear_all_qs(md_ctrl, MTK_RX);
		break;

	case HIF_EX_ALLQ_RESET:
		t7xx_cldma_hw_init(&md_ctrl->hw_info);
		t7xx_cldma_start(md_ctrl);
		break;

	default:
		break;
	}
}

static void t7xx_md_exception(struct t7xx_modem *md, enum hif_ex_stage stage)
{
	struct t7xx_pci_dev *t7xx_dev = md->t7xx_dev;

	if (stage == HIF_EX_CLEARQ_DONE) {
		/* Give DHL time to flush data */
		msleep(PORT_RESET_DELAY_MS);
		t7xx_port_proxy_reset(md->port_prox);
	}

	t7xx_cldma_exception(md->md_ctrl[CLDMA_ID_MD], stage);
	t7xx_cldma_exception(md->md_ctrl[CLDMA_ID_AP], stage);

	if (stage == HIF_EX_INIT)
		t7xx_mhccif_h2d_swint_trigger(t7xx_dev, H2D_CH_EXCEPTION_ACK);
	else if (stage == HIF_EX_CLEARQ_DONE)
		t7xx_mhccif_h2d_swint_trigger(t7xx_dev, H2D_CH_EXCEPTION_CLEARQ_ACK);
}

static int t7xx_wait_hif_ex_hk_event(struct t7xx_modem *md, int event_id)
{
	unsigned int waited_time_ms = 0;

	do {
		if (md->exp_id & event_id)
			return 0;

		waited_time_ms += EX_HS_POLL_DELAY_MS;
		msleep(EX_HS_POLL_DELAY_MS);
	} while (waited_time_ms < EX_HS_TIMEOUT_MS);

	return -EFAULT;
}

static void t7xx_md_sys_sw_init(struct t7xx_pci_dev *t7xx_dev)
{
	u32 port_enum_bit = t7xx_mhccif_d2h_port_enum_bit(t7xx_dev);

	/* Register the MHCCIF ISR for MD exception, port enum and
	 * async handshake notifications.
	 */
	t7xx_mhccif_mask_set(t7xx_dev, t7xx_mhccif_d2h_sw_int_mask(t7xx_dev));
	if (port_enum_bit)
		t7xx_mhccif_mask_clr(t7xx_dev, port_enum_bit);

	/* Register RGU IRQ handler for sAP exception notification */
	t7xx_dev->rgu_pci_irq_en = true;
	t7xx_pcie_register_rgu_isr(t7xx_dev);
}

struct feature_query {
	__le32 head_pattern;
	u8 feature_set[FEATURE_COUNT];
	__le32 tail_pattern;
};

static void t7xx_prepare_host_rt_data_query(struct t7xx_sys_info *core)
{
	struct feature_query *ft_query;
	struct sk_buff *skb;
	u64 ts_ns = ktime_get_ns();
	int ret;

	skb = t7xx_ctrl_alloc_skb(sizeof(*ft_query));
	if (!skb)
		return;

	ft_query = skb_put(skb, sizeof(*ft_query));
	ft_query->head_pattern = cpu_to_le32(MD_FEATURE_QUERY_ID);
	memcpy(ft_query->feature_set, core->feature_set, FEATURE_COUNT);
	ft_query->tail_pattern = cpu_to_le32(MD_FEATURE_QUERY_ID);

	/* Send HS1 message to device */
	ret = t7xx_port_send_ctl_skb(core->ctl_port, skb, CTL_ID_HS1_MSG, 0);
	dev_info(core->ctl_port->dev,
		 "a900a_hs_trace hs1_request t_ns=%llu port=%s ret=%d\n",
		 (unsigned long long)ts_ns, core->ctl_port->port_conf->name, ret);
	if (ret)
		dev_kfree_skb_any(skb);
}

static u8 t7xx_a900a_rtft_resolve(u8 md_ft, unsigned int ft_id)
{
	u8 md_type = FIELD_GET(FEATURE_MSK, md_ft);

	if (md_type < MTK_FEATURE_OPTIONAL_SUPPORT)
		return md_ft;

	/* Stock D1 mtk_fsm_init enables host_rt_data_cfg[0..3] = MUST_BE_SUPPORTED */
	if (md_type == MTK_FEATURE_OPTIONAL_SUPPORT ||
	    md_type == MTK_FEATURE_SUPPORT_W_OPTIONAL)
		return ft_id <= RT_ID_MD_SKIP_MDEE_HS ?
		       FIELD_PREP(FEATURE_MSK, MTK_FEATURE_MUST_BE_SUPPORTED) :
		       FIELD_PREP(FEATURE_MSK, MTK_FEATURE_NOT_SUPPORTED);

	return FIELD_PREP(FEATURE_MSK, MTK_FEATURE_DOES_NOT_EXIST);
}

static unsigned int t7xx_a900a_rtft_data_len(unsigned int ft_id, u8 resolved)
{
	if (FIELD_GET(FEATURE_MSK, resolved) != MTK_FEATURE_MUST_BE_SUPPORTED)
		return 0;

	switch (ft_id) {
	case RT_ID_MD_SBP_ID:
		return 1;
	case RT_ID_MD_TIMESYNC:
		return RT_TIMESYNC_PAYLOAD_LEN;
	case RT_ID_MD_SKIP_MDEE_HS:
		return sizeof(u32);
	default:
		return 0;
	}
}

static int t7xx_prepare_device_rt_data(struct t7xx_sys_info *core, struct device *dev,
				       void *data)
{
	struct t7xx_pci_dev *t7xx_dev = core->ctl_port ? core->ctl_port->t7xx_dev : NULL;
	bool is_a900a_md = t7xx_dev && t7xx_dev->chip && t7xx_dev->chip->is_a900a &&
			   t7xx_dev->md && core == &t7xx_dev->md->core_md;
	struct feature_query *md_feature = data;
	struct mtk_runtime_feature *rt_feature;
	unsigned int i, rt_data_len = 0;
	struct sk_buff *skb;
	u8 *cursor;

	/* Parse MD runtime data query */
	if (le32_to_cpu(md_feature->head_pattern) != MD_FEATURE_QUERY_ID ||
	    le32_to_cpu(md_feature->tail_pattern) != MD_FEATURE_QUERY_ID) {
		dev_err(dev, "Invalid feature pattern: head 0x%x, tail 0x%x\n",
			le32_to_cpu(md_feature->head_pattern),
			le32_to_cpu(md_feature->tail_pattern));
		return -EINVAL;
	}

	if (is_a900a_md)
		dev_info(dev, "a900a_hs_trace hs2_md_query f0_15=%16ph\n",
			 md_feature->feature_set);

	for (i = 0; i < FEATURE_COUNT; i++) {
		u8 md_ft = md_feature->feature_set[i];

		if (is_a900a_md) {
			u8 resolved = t7xx_a900a_rtft_resolve(md_ft, i);

			rt_data_len += sizeof(*rt_feature) +
				       t7xx_a900a_rtft_data_len(i, resolved);
		} else if (FIELD_GET(FEATURE_MSK, md_ft) != MTK_FEATURE_MUST_BE_SUPPORTED) {
			rt_data_len += sizeof(*rt_feature);
		}
	}

	skb = t7xx_ctrl_alloc_skb(rt_data_len);
	if (!skb)
		return -ENOMEM;

	cursor = skb_put(skb, rt_data_len);
	memset(cursor, 0, rt_data_len);

	/* Fill runtime feature */
	for (i = 0; i < FEATURE_COUNT; i++) {
		u8 md_ft = md_feature->feature_set[i];
		u8 md_feature_mask = FIELD_GET(FEATURE_MSK, md_ft);

		if (is_a900a_md) {
			u8 resolved = t7xx_a900a_rtft_resolve(md_ft, i);
			unsigned int payload_len = t7xx_a900a_rtft_data_len(i, resolved);
			struct mtk_runtime_feature entry = {
				.feature_id = i,
				.support_info = resolved,
				.data_len = cpu_to_le32(payload_len),
			};

			memcpy(cursor, &entry, sizeof(entry));
			if (payload_len && i == RT_ID_MD_TIMESYNC)
				t7xx_timesync_fill_payload(cursor + sizeof(entry),
							   payload_len);
			cursor += sizeof(entry) + payload_len;
			continue;
		}

		if (md_feature_mask == MTK_FEATURE_MUST_BE_SUPPORTED)
			continue;

		rt_feature = (struct mtk_runtime_feature *)cursor;
		rt_feature->feature_id = i;
		if (md_feature_mask == MTK_FEATURE_DOES_NOT_EXIST)
			rt_feature->support_info = md_feature->feature_set[i];

		cursor += sizeof(*rt_feature);
	}

	/* Send HS3 message to device */
	{
		u64 ts_ns = ktime_get_ns();
		int send_ret = t7xx_port_send_ctl_skb(core->ctl_port, skb,
						      CTL_ID_HS3_MSG, 0);

		dev_info(dev,
			 "a900a_hs_trace hs2_response_sent t_ns=%llu port=%s rt_len=%u ret=%d\n",
			 (unsigned long long)ts_ns,
			 core->ctl_port ? core->ctl_port->port_conf->name : "unknown",
			 rt_data_len, send_ret);
		if (send_ret)
			dev_kfree_skb_any(skb);
	}
	return 0;
}

static int t7xx_parse_host_rt_data(struct t7xx_fsm_ctl *ctl, struct t7xx_sys_info *core,
				   struct device *dev, void *data, int data_length)
{
	enum mtk_feature_support_type ft_spt_st, ft_spt_cfg;
	struct mtk_runtime_feature *rt_feature;
	int i, offset;

	offset = sizeof(struct feature_query);
	for (i = 0; i < FEATURE_COUNT && offset < data_length; i++) {
		size_t remaining = data_length - offset;
		size_t feat_data_len, feat_total;

		if (remaining < sizeof(*rt_feature))
			break;

		rt_feature = data + offset;
		feat_data_len = le32_to_cpu(rt_feature->data_len);

		if (feat_data_len > remaining - sizeof(*rt_feature))
			break;

		feat_total = sizeof(*rt_feature) + feat_data_len;
		offset += feat_total;

		ft_spt_cfg = FIELD_GET(FEATURE_MSK, core->feature_set[i]);
		if (ft_spt_cfg != MTK_FEATURE_MUST_BE_SUPPORTED)
			continue;

		ft_spt_st = FIELD_GET(FEATURE_MSK, rt_feature->support_info);
		if (ft_spt_st != MTK_FEATURE_MUST_BE_SUPPORTED)
			return -EINVAL;

		if (i == RT_ID_MD_PORT_ENUM || i == RT_ID_AP_PORT_ENUM) {
			t7xx_port_enum_msg_handler(ctl->md, rt_feature->data,
						   feat_data_len);
		}
	}

	return 0;
}

static bool t7xx_hk_should_stop(struct t7xx_fsm_ctl *ctl)
{
	return ((current->flags & PF_KTHREAD) && kthread_should_stop()) ||
	       READ_ONCE(ctl->stopping) ||
	       READ_ONCE(ctl->curr_state) == FSM_STATE_STOPPED;
}

static int t7xx_core_info_reset(struct t7xx_fsm_ctl *ctl,
				struct t7xx_sys_info *core,
				enum t7xx_fsm_event_state exit_event)
{
	bool ongoing = core->handshake_ongoing;

	core->ready = false;
	core->handshake_ongoing = false;
	if (!ongoing || !ctl)
		return 0;

	return t7xx_fsm_append_event(ctl, exit_event, NULL, 0);
}

static int t7xx_core_reset(struct t7xx_modem *md)
{
	struct device *dev = &md->t7xx_dev->pdev->dev;
	struct t7xx_fsm_ctl *ctl = md->fsm_ctl;
	int ret_md, ret_ap;

	ret_md = t7xx_core_info_reset(ctl, &md->core_md, FSM_EVENT_MD_HS2_EXIT);
	ret_ap = t7xx_core_info_reset(ctl, &md->core_ap, FSM_EVENT_AP_HS2_EXIT);

	if (!ctl) {
		dev_err(dev, "FSM is not initialized\n");
		return -EINVAL;
	}

	return ret_md ? ret_md : ret_ap;
}

static void t7xx_core_hk_handler(struct t7xx_modem *md, struct t7xx_sys_info *core_info,
				 struct t7xx_fsm_ctl *ctl,
				 enum t7xx_fsm_event_state event_id,
				 enum t7xx_fsm_event_state err_detect)
{
	struct t7xx_fsm_event *event = NULL, *event_next;
	struct device *dev = &md->t7xx_dev->pdev->dev;
	unsigned long flags;
	int ret;

	t7xx_prepare_host_rt_data_query(core_info);

	while (!t7xx_hk_should_stop(ctl)) {
		bool event_received = false;

		spin_lock_irqsave(&ctl->event_lock, flags);
		list_for_each_entry_safe(event, event_next, &ctl->event_queue, entry) {
			if (event->event_id == err_detect) {
				list_del(&event->entry);
				spin_unlock_irqrestore(&ctl->event_lock, flags);
				dev_err(dev, "Core handshake error event received\n");
				goto err_free_event;
			} else if (event->event_id == event_id) {
				list_del(&event->entry);
				event_received = true;
				break;
			}
		}
		spin_unlock_irqrestore(&ctl->event_lock, flags);

		if (event_received)
			break;

		wait_event_interruptible(ctl->event_wq, !list_empty(&ctl->event_queue) ||
					 t7xx_hk_should_stop(ctl));
		if (t7xx_hk_should_stop(ctl))
			goto err_free_event;
	}

	if (!event || ctl->exp_flg) {
		dev_err(dev,
			"a900a_hs_trace hs2_error t_ns=%llu port=%s exp_flg=%d has_evt=%d\n",
			(unsigned long long)ktime_get_ns(),
			core_info->ctl_port->port_conf->name,
			ctl->exp_flg, !!event);
		goto err_free_event;
	}

	{
		u32 head = 0, tail = 0;

		if (event->length >= sizeof(struct feature_query)) {
			struct feature_query *fq = (struct feature_query *)event->data;

			head = le32_to_cpu(fq->head_pattern);
			tail = le32_to_cpu(fq->tail_pattern);
		}
		dev_info(dev,
			 "a900a_hs_trace hs2_feature_query_received t_ns=%llu port=%s len=%u head=0x%08x tail=0x%08x\n",
			 (unsigned long long)ktime_get_ns(),
			 core_info->ctl_port->port_conf->name,
			 event->length, head, tail);
	}

	ret = t7xx_parse_host_rt_data(ctl, core_info, dev, event->data, event->length);
	dev_info(dev,
		 "a900a_hs_trace hs2_feature_query_validated t_ns=%llu port=%s ret=%d\n",
		 (unsigned long long)ktime_get_ns(),
		 core_info->ctl_port->port_conf->name, ret);
	if (ret) {
		dev_err(dev, "Host failure parsing runtime data: %d\n", ret);
		goto err_free_event;
	}

	if (ctl->exp_flg)
		goto err_free_event;

	ret = t7xx_prepare_device_rt_data(core_info, dev, event->data);
	if (ret) {
		dev_err(dev, "Device failure parsing runtime data: %d", ret);
		goto err_free_event;
	}

	core_info->ready = true;
	core_info->handshake_ongoing = false;
	dev_info(dev,
		 "a900a_hs_trace hs_complete t_ns=%llu port=%s\n",
		 (unsigned long long)ktime_get_ns(),
		 core_info->ctl_port->port_conf->name);
	wake_up(&ctl->async_hk_wq);
err_free_event:
	kfree(event);
}

static void t7xx_md_hk_wq(struct work_struct *work)
{
	struct t7xx_modem *md = container_of(work, struct t7xx_modem, handshake_work);
	struct t7xx_fsm_ctl *ctl = md->fsm_ctl;

	dev_info(&md->t7xx_dev->pdev->dev,
		 "a900a_hs_trace hk_wq_start t_ns=%llu core=md\n",
		 (unsigned long long)ktime_get_ns());
	/* Clear the HS2 EXIT event appended in core_reset() */
	t7xx_fsm_clr_event(ctl, FSM_EVENT_MD_HS2_EXIT);
	t7xx_cldma_switch_cfg(md->md_ctrl[CLDMA_ID_MD], CLDMA_SHARED_Q_CFG);
	t7xx_cldma_start(md->md_ctrl[CLDMA_ID_MD]);
	t7xx_a900a_log_hs_snapshot(md->t7xx_dev, "md_hk_wq_started");
	t7xx_fsm_broadcast_state(ctl, MD_STATE_WAITING_FOR_HS2);
	md->core_md.handshake_ongoing = true;
	t7xx_core_hk_handler(md, &md->core_md, ctl, FSM_EVENT_MD_HS2, FSM_EVENT_MD_HS2_EXIT);
}

static void t7xx_ap_hk_wq(struct work_struct *work)
{
	struct t7xx_modem *md = container_of(work, struct t7xx_modem, ap_handshake_work);
	struct t7xx_fsm_ctl *ctl = md->fsm_ctl;

	dev_info(&md->t7xx_dev->pdev->dev,
		 "a900a_hs_trace hk_wq_start t_ns=%llu core=ap\n",
		 (unsigned long long)ktime_get_ns());
	 /* Clear the HS2 EXIT event appended in t7xx_core_reset(). */
	t7xx_fsm_clr_event(ctl, FSM_EVENT_AP_HS2_EXIT);
	t7xx_cldma_stop(md->md_ctrl[CLDMA_ID_AP]);
	t7xx_cldma_switch_cfg(md->md_ctrl[CLDMA_ID_AP], CLDMA_SHARED_Q_CFG);
	t7xx_cldma_start(md->md_ctrl[CLDMA_ID_AP]);
	t7xx_a900a_log_hs_snapshot(md->t7xx_dev, "ap_hk_wq_started");
	md->core_ap.handshake_ongoing = true;
	t7xx_core_hk_handler(md, &md->core_ap, ctl, FSM_EVENT_AP_HS2, FSM_EVENT_AP_HS2_EXIT);
}

void t7xx_md_event_notify(struct t7xx_modem *md, enum md_event_id evt_id)
{
	struct t7xx_fsm_ctl *ctl = md->fsm_ctl;
	u32 raw_sts, raw_mask, sw_sts, sw_mask;
	unsigned int int_sta;
	unsigned long flags;
	bool q_md = false, q_ap = false;
	u64 ts_ns = ktime_get_ns();

	u32 port_enum_bit = t7xx_mhccif_d2h_port_enum_bit(md->t7xx_dev);
	u32 async_md_bit = t7xx_mhccif_d2h_async_md_hk_bit(md->t7xx_dev);
	u32 async_ap_bit = t7xx_mhccif_d2h_async_ap_hk_bit(md->t7xx_dev);

	raw_sts = t7xx_mhccif_read_raw_int_sts(md->t7xx_dev);
	raw_mask = t7xx_mhccif_raw_mask_get(md->t7xx_dev);
	sw_sts = t7xx_mhccif_read_sw_int_sts(md->t7xx_dev);
	sw_mask = t7xx_mhccif_mask_get(md->t7xx_dev);

	switch (evt_id) {
	case FSM_PRE_START:
		t7xx_mhccif_mask_clr(md->t7xx_dev,
				     port_enum_bit | async_md_bit |
				     async_ap_bit |
				     t7xx_mhccif_d2h_gnss_mask(md->t7xx_dev));
		break;

	case FSM_START:
		u32 ex_init = t7xx_mhccif_d2h_ex_init_bit(md->t7xx_dev);

		if (port_enum_bit)
			t7xx_mhccif_mask_set(md->t7xx_dev, port_enum_bit);

		spin_lock_irqsave(&md->exp_lock, flags);
		int_sta = t7xx_get_interrupt_status(md->t7xx_dev);
		md->exp_id |= int_sta;
		if (int_sta)
			atomic_inc(&md->t7xx_dev->mhccif_consumed_events);
		if (md->exp_id & ex_init) {
			ctl->exp_flg = true;
			md->exp_id &= ~ex_init;
			md->exp_id &= ~async_md_bit;
			md->exp_id &= ~async_ap_bit;
		} else if (ctl->exp_flg) {
			md->exp_id &= ~async_md_bit;
			md->exp_id &= ~async_ap_bit;
		} else {
			if (md->exp_id & async_md_bit) {
				if (queue_work(md->handshake_wq, &md->handshake_work)) {
					atomic_inc(&md->t7xx_dev->mhccif_queued_events);
					q_md = true;
				}
				md->exp_id &= ~async_md_bit;
				t7xx_mhccif_ack_sw_int(md->t7xx_dev, async_md_bit);
				t7xx_mhccif_mask_set(md->t7xx_dev, async_md_bit);
			}

			if (md->exp_id & async_ap_bit) {
				if (queue_work(md->handshake_wq, &md->ap_handshake_work)) {
					atomic_inc(&md->t7xx_dev->mhccif_queued_events);
					q_ap = true;
				}
				md->exp_id &= ~async_ap_bit;
				t7xx_mhccif_ack_sw_int(md->t7xx_dev, async_ap_bit);
				t7xx_mhccif_mask_set(md->t7xx_dev, async_ap_bit);
			}
		}
		spin_unlock_irqrestore(&md->exp_lock, flags);

		t7xx_mhccif_mask_clr(md->t7xx_dev,
				     t7xx_mhccif_d2h_ex_mask(md->t7xx_dev));
		t7xx_a900a_log_hs_snapshot(md->t7xx_dev, "md_event_fsm_start");
		break;

	case FSM_READY:
		t7xx_mhccif_mask_set(md->t7xx_dev, async_md_bit);
		t7xx_mhccif_mask_set(md->t7xx_dev, async_ap_bit);
		t7xx_mhccif_mask_clr(md->t7xx_dev,
				     t7xx_mhccif_d2h_gnss_mask(md->t7xx_dev));
		t7xx_cldma_unmask_if_accessible(md->md_ctrl[CLDMA_ID_MD]);
		t7xx_cldma_unmask_if_accessible(md->md_ctrl[CLDMA_ID_AP]);
		spin_lock_irqsave(&md->exp_lock, flags);
		t7xx_md_queue_pending_gnss(md);
		spin_unlock_irqrestore(&md->exp_lock, flags);
		t7xx_a900a_log_hs_snapshot(md->t7xx_dev, "md_event_fsm_ready");
		break;

	default:
		break;
	}

	dev_info(&md->t7xx_dev->pdev->dev,
		 "a900a_hs_trace md_event_notify t_ns=%llu evt=%d raw_sts=0x%08x raw_mask=0x%08x sw_sts=0x%08x sw_mask=0x%08x post_raw_sts=0x%08x post_raw_mask=0x%08x exp_id=0x%x q_md=%d q_ap=%d\n",
		 (unsigned long long)ts_ns, evt_id, raw_sts, raw_mask,
		 sw_sts, sw_mask,
		 t7xx_mhccif_read_raw_int_sts(md->t7xx_dev),
		 t7xx_mhccif_raw_mask_get(md->t7xx_dev),
		 md->exp_id, q_md, q_ap);
}

void t7xx_md_exception_handshake(struct t7xx_modem *md)
{
	struct device *dev = &md->t7xx_dev->pdev->dev;
	u32 init_done = t7xx_mhccif_d2h_ex_init_done_bit(md->t7xx_dev);
	u32 clearq_done = t7xx_mhccif_d2h_ex_clearq_done_bit(md->t7xx_dev);
	u32 allq_reset = t7xx_mhccif_d2h_ex_allq_reset_bit(md->t7xx_dev);
	int ret;

	t7xx_md_exception(md, HIF_EX_INIT);
	ret = t7xx_wait_hif_ex_hk_event(md, init_done);
	if (ret)
		dev_err(dev, "EX CCIF HS timeout, RCH 0x%x\n", init_done);

	t7xx_md_exception(md, HIF_EX_INIT_DONE);
	ret = t7xx_wait_hif_ex_hk_event(md, clearq_done);
	if (ret)
		dev_err(dev, "EX CCIF HS timeout, RCH 0x%x\n", clearq_done);

	t7xx_md_exception(md, HIF_EX_CLEARQ_DONE);
	ret = t7xx_wait_hif_ex_hk_event(md, allq_reset);
	if (ret)
		dev_err(dev, "EX CCIF HS timeout, RCH 0x%x\n", allq_reset);

	t7xx_md_exception(md, HIF_EX_ALLQ_RESET);
}

static void t7xx_md_gnss_wq(struct work_struct *work)
{
	struct t7xx_modem *md = container_of(work, struct t7xx_modem, gnss_work);
	int cmd = atomic_xchg(&md->gnss_pending_cmd, 0);

	if (cmd == 1)
		t7xx_fsm_gnss_enable_act(md);
	else if (cmd == 2)
		t7xx_fsm_gnss_disable_act(md);
}

static struct t7xx_modem *t7xx_md_alloc(struct t7xx_pci_dev *t7xx_dev)
{
	struct device *dev = &t7xx_dev->pdev->dev;
	struct t7xx_modem *md;

	md = devm_kzalloc(dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return NULL;

	md->t7xx_dev = t7xx_dev;
	t7xx_dev->md = md;
	spin_lock_init(&md->exp_lock);
	mutex_init(&md->gnss_lock);
	md->handshake_wq = alloc_workqueue("%s", WQ_UNBOUND | WQ_MEM_RECLAIM | WQ_HIGHPRI,
					   0, "md_hk_wq");
	if (!md->handshake_wq)
		return NULL;

	INIT_WORK(&md->handshake_work, t7xx_md_hk_wq);
	md->core_md.feature_set[RT_ID_MD_PORT_ENUM] &= ~FEATURE_MSK;
	md->core_md.feature_set[RT_ID_MD_PORT_ENUM] |=
		FIELD_PREP(FEATURE_MSK, MTK_FEATURE_MUST_BE_SUPPORTED);

	INIT_WORK(&md->ap_handshake_work, t7xx_ap_hk_wq);
	INIT_WORK(&md->gnss_work, t7xx_md_gnss_wq);
	atomic_set(&md->gnss_pending_cmd, 0);
	md->core_ap.feature_set[RT_ID_AP_PORT_ENUM] &= ~FEATURE_MSK;
	md->core_ap.feature_set[RT_ID_AP_PORT_ENUM] |=
		FIELD_PREP(FEATURE_MSK, MTK_FEATURE_MUST_BE_SUPPORTED);

	return md;
}

int t7xx_md_reset(struct t7xx_pci_dev *t7xx_dev)
{
	struct t7xx_modem *md = t7xx_dev->md;
	int ret;

	md->md_init_finish = false;
	t7xx_fsm_reset(md);
	ret = t7xx_core_reset(md);
	if (md->fsm_ctl)
		wake_up_all(&md->fsm_ctl->event_wq);
	cancel_work_sync(&md->handshake_work);
	cancel_work_sync(&md->ap_handshake_work);
	md->exp_id = 0;
	t7xx_fsm_gnss_disable_act(md);
	t7xx_cldma_reset(md->md_ctrl[CLDMA_ID_MD]);
	t7xx_cldma_reset(md->md_ctrl[CLDMA_ID_AP]);
	t7xx_port_proxy_reset(md->port_prox);
	md->md_init_finish = true;
	return ret;
}

int t7xx_fsm_gnss_enable_act(struct t7xx_modem *md)
{
	struct cldma_ctrl *gnss_ctrl;
	struct device *dev;
	bool rpm_held = false;
	u32 peer_dl_sts;
	int ret, tx_ret;

	if (!md || !md->t7xx_dev || !md->t7xx_dev->chip ||
	    !md->t7xx_dev->chip->is_a900a)
		return -EOPNOTSUPP;

	gnss_ctrl = md->md_ctrl[CLDMA_ID_GNSS];
	if (!gnss_ctrl)
		return -ENODEV;

	dev = &md->t7xx_dev->pdev->dev;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;
	rpm_held = true;

	mutex_lock(&md->gnss_lock);
	if (READ_ONCE(md->gnss_enabled)) {
		mutex_unlock(&md->gnss_lock);
		pm_runtime_put_autosuspend(dev);
		return 0;
	}

	if (!t7xx_cldma_is_stage_accessible(gnss_ctrl)) {
		mutex_unlock(&md->gnss_lock);
		pm_runtime_put_autosuspend(dev);
		return -ENODEV;
	}

	/*
	 * Peer-side CLDMA4 DL queue 0 (0x102254f8) must be active before
	 * pushing host UL TGPDs, otherwise TGPD[0] stalls with HWO=1.
	 */
	peer_dl_sts = t7xx_cldma_hw_peer_dl_status(&gnss_ctrl->hw_info);
	if (!(peer_dl_sts & BIT(0))) {
		mutex_unlock(&md->gnss_lock);
		pm_runtime_put_autosuspend(dev);
		dev_info_ratelimited(dev,
				     "a900a_gnss_cldma4 peer RX q0 inactive (peer_dl_sts=0x%08x)\n",
				     peer_dl_sts);
		return -ENOTCONN;
	}

	WRITE_ONCE(md->gnss_enabled, true);
	t7xx_cldma_hif_hw_init(gnss_ctrl);
	ret = t7xx_cldma_switch_cfg(gnss_ctrl, CLDMA_SHARED_Q_CFG);
	if (ret) {
		WRITE_ONCE(md->gnss_enabled, false);
		mutex_unlock(&md->gnss_lock);
		pm_runtime_put_autosuspend(dev);
		return ret;
	}

	md->gnss_pm_active = rpm_held;
	t7xx_cldma_start(gnss_ctrl);
	t7xx_fsm_gnss_port_enum_act(md, true);
	tx_ret = t7xx_port_gnss_ctrl_send(md, T7XX_GNSS_CMD_PWR_ON);
	mutex_unlock(&md->gnss_lock);

	dev_info(dev,
		 "a900a_gnss_cldma4 enabled CLDMA2_M9XX (phy_id=%u int=%u gnssctrl_tx=%d)\n",
		 gnss_ctrl->hw_info.hw_id, gnss_ctrl->hw_info.phy_interrupt_id,
		 tx_ret);
	return 0;
}

void t7xx_fsm_gnss_disable_act(struct t7xx_modem *md)
{
	struct cldma_ctrl *gnss_ctrl;
	bool put_rpm;

	if (!md)
		return;

	gnss_ctrl = md->md_ctrl[CLDMA_ID_GNSS];
	mutex_lock(&md->gnss_lock);
	if (!READ_ONCE(md->gnss_enabled)) {
		mutex_unlock(&md->gnss_lock);
		return;
	}

	t7xx_fsm_gnss_port_enum_act(md, false);
	if (gnss_ctrl) {
		t7xx_cldma_stop(gnss_ctrl);
		t7xx_cldma_reset(gnss_ctrl);
	}
	WRITE_ONCE(md->gnss_enabled, false);
	put_rpm = md->gnss_pm_active;
	md->gnss_pm_active = false;
	mutex_unlock(&md->gnss_lock);

	if (put_rpm && md->t7xx_dev)
		pm_runtime_put_autosuspend(&md->t7xx_dev->pdev->dev);
}

/**
 * t7xx_md_init() - Initialize modem.
 * @t7xx_dev: MTK device.
 *
 * Allocate and initialize MD control block, and initialize data path.
 * Register MHCCIF ISR and RGU ISR, and start the state machine.
 *
 * Return:
 ** 0		- Success.
 ** -ENOMEM	- Allocation failure.
 */
int t7xx_md_init(struct t7xx_pci_dev *t7xx_dev)
{
	struct t7xx_modem *md;
	int ret;

	md = t7xx_md_alloc(t7xx_dev);
	if (!md)
		return -ENOMEM;

	ret = t7xx_cldma_alloc(CLDMA_ID_MD, t7xx_dev);
	if (ret)
		goto err_destroy_hswq;

	ret = t7xx_cldma_alloc(CLDMA_ID_AP, t7xx_dev);
	if (ret)
		goto err_destroy_hswq;

	if (t7xx_dev->chip && t7xx_dev->chip->is_a900a) {
		ret = t7xx_cldma_alloc(CLDMA_ID_GNSS, t7xx_dev);
		if (ret)
			goto err_destroy_hswq;
	}

	ret = t7xx_fsm_init(md);
	if (ret)
		goto err_destroy_hswq;

	ret = t7xx_ccmni_init(t7xx_dev);
	if (ret)
		goto err_uninit_fsm;

	ret = t7xx_cldma_init(md->md_ctrl[CLDMA_ID_MD]);
	if (ret)
		goto err_uninit_ccmni;

	ret = t7xx_cldma_init(md->md_ctrl[CLDMA_ID_AP]);
	if (ret)
		goto err_uninit_md_cldma;

	if (md->md_ctrl[CLDMA_ID_GNSS]) {
		ret = t7xx_cldma_init(md->md_ctrl[CLDMA_ID_GNSS]);
		if (ret)
			goto err_uninit_ap_cldma;
	}

	ret = t7xx_port_proxy_init(md);
	if (ret)
		goto err_uninit_gnss_cldma;

	/* FSM_CMD_START is queued later by t7xx_md_start(), once the MSI-X
	 * interrupts are requested and enabled: the a900a start path polls
	 * for CLDMA RX interrupts from BROM.
	 */
	t7xx_md_sys_sw_init(t7xx_dev);
	md->md_init_finish = true;
	return 0;

err_uninit_gnss_cldma:
	if (md->md_ctrl[CLDMA_ID_GNSS])
		t7xx_cldma_exit(md->md_ctrl[CLDMA_ID_GNSS]);

err_uninit_ap_cldma:
	t7xx_cldma_exit(md->md_ctrl[CLDMA_ID_AP]);

err_uninit_md_cldma:
	t7xx_cldma_exit(md->md_ctrl[CLDMA_ID_MD]);

err_uninit_ccmni:
	t7xx_ccmni_exit(t7xx_dev);

err_uninit_fsm:
	t7xx_fsm_uninit(md);

err_destroy_hswq:
	destroy_workqueue(md->handshake_wq);
	dev_err(&t7xx_dev->pdev->dev, "Modem init failed\n");
	return ret;
}

/**
 * t7xx_md_start() - Start the modem state machine.
 * @t7xx_dev: MTK device.
 *
 * Must be called after t7xx_md_init() and after the PCIe interrupts have been
 * initialized and enabled.
 *
 * Return: 0 on success or a negative errno from queueing FSM_CMD_START.
 */
int t7xx_md_start(struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_fsm_append_cmd(t7xx_dev->md->fsm_ctl, FSM_CMD_START, 0);
}

void t7xx_md_exit(struct t7xx_pci_dev *t7xx_dev)
{
	enum t7xx_mode mode = READ_ONCE(t7xx_dev->mode);
	struct t7xx_modem *md = t7xx_dev->md;

	t7xx_pcie_mac_clear_int(t7xx_dev, SAP_RGU_INT);

	if (!md->md_init_finish) {
		if (md->fsm_ctl)
			t7xx_fsm_uninit(md);
		if (md->handshake_wq)
			destroy_workqueue(md->handshake_wq);
		return;
	}

	t7xx_fsm_prepare_exit(md);
	if (mode != T7XX_RESET && mode != T7XX_UNKNOWN &&
	    t7xx_fsm_get_ctl_state(md->fsm_ctl) != FSM_STATE_STOPPED)
		t7xx_fsm_append_cmd(md->fsm_ctl, FSM_CMD_PRE_STOP,
				    FSM_CMD_FLAG_WAIT_FOR_COMPLETION);
	/* Stop FSM thread and HS workqueue before tearing down notifiers. */
	cancel_work_sync(&md->gnss_work);
	t7xx_fsm_uninit(md);
	destroy_workqueue(md->handshake_wq);
	t7xx_port_proxy_uninit(md->port_prox);
	if (md->md_ctrl[CLDMA_ID_GNSS]) {
		t7xx_fsm_gnss_disable_act(md);
		t7xx_cldma_exit(md->md_ctrl[CLDMA_ID_GNSS]);
	}
	t7xx_cldma_exit(md->md_ctrl[CLDMA_ID_AP]);
	t7xx_cldma_exit(md->md_ctrl[CLDMA_ID_MD]);
	t7xx_ccmni_exit(t7xx_dev);
}
