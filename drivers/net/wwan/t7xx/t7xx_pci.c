// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021, MediaTek Inc.
 * Copyright (c) 2021-2022, Intel Corporation.
 *
 * Authors:
 *  Haijun Liu <haijun.liu@mediatek.com>
 *  Ricardo Martinez <ricardo.martinez@linux.intel.com>
 *  Sreehari Kancharla <sreehari.kancharla@intel.com>
 *
 * Contributors:
 *  Amir Hanania <amir.hanania@intel.com>
 *  Andy Shevchenko <andriy.shevchenko@linux.intel.com>
 *  Chiranjeevi Rapolu <chiranjeevi.rapolu@intel.com>
 *  Eliot Lee <eliot.lee@intel.com>
 *  Moises Veleta <moises.veleta@intel.com>
 */

#include <linux/aer.h>
#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/io-64-nonatomic-lo-hi.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "t7xx_a900a_fw.h"
#include "t7xx_dpmaif.h"
#include "t7xx_hif_cldma.h"
#include "t7xx_hif_dpmaif_tx.h"
#include "t7xx_mhccif.h"
#include "t7xx_modem_ops.h"
#include "t7xx_netdev.h"
#include "t7xx_pci.h"
#include "t7xx_pcie_mac.h"
#include "t7xx_reg.h"
#include "t7xx_state_monitor.h"
#include "t7xx_port_proxy.h"

#define DRIVER_NAME "mtk_t7xx"

#define T7XX_PCI_IREG_BASE		0
#define T7XX_PCI_EREG_BASE		2

#define T7XX_INIT_TIMEOUT		20
#define PM_SLEEP_DIS_TIMEOUT_MS		100
#define PM_ACK_TIMEOUT_MS		1500
#define PM_AUTOSUSPEND_MS		5000
#define PM_RESOURCE_POLL_TIMEOUT_US	10000
#define PM_RESOURCE_POLL_STEP_US	100

static char *a900a_irq_mode = "msix";
module_param(a900a_irq_mode, charp, 0444);
MODULE_PARM_DESC(a900a_irq_mode,
		 "A900A IRQ allocation mode: msix (default), msix1, msi, intx, or auto");

static int a900a_brom_poll;
module_param(a900a_brom_poll, int, 0644);
MODULE_PARM_DESC(a900a_brom_poll,
		 "Poll CLDMA0 L2RISAR0/L2TISAR0 every 1 ms during A900A BROM/PL download (0=off, 1=on)");

static bool a900a_auto_fallback;
module_param(a900a_auto_fallback, bool, 0644);
MODULE_PARM_DESC(a900a_auto_fallback,
		 "Automatically retry A900A BROM load with 1 ms CLDMA0 polling on IRQ timeout");

static bool a900a_pm_hold;
module_param(a900a_pm_hold, bool, 0644);
MODULE_PARM_DESC(a900a_pm_hold,
		 "Keep A900A PCI runtime PM forbidden (power/control=on) after the handshake instead of enabling autosuspend; write 'auto' to power/control to release (default: off)");

static bool a900a_skip_mdee_hs;
module_param(a900a_skip_mdee_hs, bool, 0644);
MODULE_PARM_DESC(a900a_skip_mdee_hs,
		 "Negotiate RT_ID_MD_SKIP_MDEE_HS as MUST_BE_SUPPORTED on A900A (default: off so MD runs full CCIF + CLDMA1 EXCP/EREC exception handshake)");

static bool a900a_hs34_enable = true;
module_param(a900a_hs34_enable, bool, 0644);
MODULE_PARM_DESC(a900a_hs34_enable,
		 "A900A: answer HS2 runtime features with HS3 payloads, advertise and acknowledge CTL_ID_UNIFIED_PORT_CFG, and gate MD_STATE_READY on CTL_ID_HS4_MSG when DEV_STATUS FIRMWARE_CFG is set (default: on; takes effect on the next modem handshake)");

bool t7xx_a900a_hs34_enabled(void)
{
	return READ_ONCE(a900a_hs34_enable);
}

static bool a900a_q4_63k_enable;
module_param(a900a_q4_63k_enable, bool, 0644);
MODULE_PARM_DESC(a900a_q4_63k_enable,
		 "A900A: allow 0xfc00-byte single-packet CLDMA1 queue 4 (MDRFS) mode only when advertised by UNIFIED_PORT_CFG HIF MTU >= 0xfc00 (default: off; fail-closed to 3584B shared ring on 3840B modems)");

bool t7xx_a900a_q4_63k_enabled(void)
{
	return READ_ONCE(a900a_q4_63k_enable);
}

static bool a900a_mdrfs_slots_enable = true;
module_param(a900a_mdrfs_slots_enable, bool, 0644);
MODULE_PARM_DESC(a900a_mdrfs_slots_enable,
		 "A900A: preserve CCCI ex_msg (0..6) and packet_header metadata across 7-slot MDRFS RX reassembly and TX replies (default: on)");

bool t7xx_a900a_mdrfs_slots_enabled(void)
{
	return READ_ONCE(a900a_mdrfs_slots_enable);
}

bool t7xx_a900a_brom_poll_enabled(void)
{
	return READ_ONCE(a900a_brom_poll) > 0;
}

bool t7xx_a900a_auto_fallback_enabled(void)
{
	return READ_ONCE(a900a_auto_fallback) ||
	       strcmp(a900a_irq_mode, "auto") == 0;
}

bool t7xx_a900a_skip_mdee_hs_enabled(void)
{
	return READ_ONCE(a900a_skip_mdee_hs);
}

bool t7xx_pci_link_accessible(struct t7xx_pci_dev *t7xx_dev)
{
	if (!t7xx_dev || !t7xx_dev->pdev)
		return false;

	if (atomic_read(&t7xx_dev->link_down) ||
	    pci_channel_offline(t7xx_dev->pdev)) {
		atomic_inc(&t7xx_dev->link_down_mmio_skips);
		return false;
	}

	return true;
}

void t7xx_pci_mark_link_up(struct t7xx_pci_dev *t7xx_dev)
{
	if (t7xx_dev)
		atomic_set(&t7xx_dev->link_down, 0);
}

void t7xx_pci_mark_link_down(struct t7xx_pci_dev *t7xx_dev)
{
	if (t7xx_dev && atomic_cmpxchg(&t7xx_dev->link_down, 0, 1) == 0 &&
	    t7xx_dev->pdev)
		dev_warn_ratelimited(&t7xx_dev->pdev->dev,
				     "PCIe link down detected; guarding MMIO accesses\n");
}

bool t7xx_pci_check_mmio_u32(struct t7xx_pci_dev *t7xx_dev, u32 val)
{
	if (likely(val != U32_MAX))
		return true;

	if (t7xx_dev && t7xx_dev->pdev &&
	    !pci_device_is_present(t7xx_dev->pdev)) {
		t7xx_pci_mark_link_down(t7xx_dev);
		atomic_inc(&t7xx_dev->link_down_mmio_skips);
		return false;
	}

	return true;
}

void t7xx_a900a_clear_ex_summary(struct t7xx_pci_dev *t7xx_dev)
{
	unsigned long flags;

	if (!t7xx_dev)
		return;

	atomic_set(&t7xx_dev->ex_rec_ready, 0);
	atomic_set(&t7xx_dev->ex_q7_frames, 0);
	spin_lock_irqsave(&t7xx_dev->ex_rec_lock, flags);
	t7xx_dev->ex_type = 0;
	t7xx_dev->ex_core = 0;
	t7xx_dev->ex_line = 0;
	t7xx_dev->ex_task[0] = '\0';
	t7xx_dev->ex_file[0] = '\0';
	spin_unlock_irqrestore(&t7xx_dev->ex_rec_lock, flags);
}

static const char * const t7xx_mode_names[] = {
	[T7XX_UNKNOWN] = "unknown",
	[T7XX_READY] = "ready",
	[T7XX_RESET] = "reset",
	[T7XX_FASTBOOT_SWITCHING] = "fastboot_switching",
	[T7XX_FASTBOOT_DOWNLOAD] = "fastboot_download",
	[T7XX_FASTBOOT_DUMP] = "fastboot_dump",
};

static_assert(ARRAY_SIZE(t7xx_mode_names) == T7XX_MODE_LAST);

static ssize_t t7xx_mode_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct t7xx_pci_dev *t7xx_dev;
	struct pci_dev *pdev;
	enum t7xx_mode mode;
	int index = 0;

	pdev = to_pci_dev(dev);
	t7xx_dev = pci_get_drvdata(pdev);
	if (!t7xx_dev)
		return -ENODEV;

	mode = READ_ONCE(t7xx_dev->mode);

	index = sysfs_match_string(t7xx_mode_names, buf);
	if (index == mode)
		return -EBUSY;

	if (index == T7XX_FASTBOOT_SWITCHING) {
		if (mode == T7XX_FASTBOOT_DOWNLOAD)
			return count;

		WRITE_ONCE(t7xx_dev->mode, T7XX_FASTBOOT_SWITCHING);
		pm_runtime_resume(dev);
		t7xx_reset_device(t7xx_dev, FASTBOOT);
	} else if (index == T7XX_RESET) {
		pm_runtime_resume(dev);
		t7xx_reset_device(t7xx_dev, PLDR);
	}

	return count;
};

static ssize_t t7xx_mode_show(struct device *dev,
			      struct device_attribute *attr,
			      char *buf)
{
	enum t7xx_mode mode = T7XX_UNKNOWN;
	struct t7xx_pci_dev *t7xx_dev;
	struct pci_dev *pdev;

	pdev = to_pci_dev(dev);
	t7xx_dev = pci_get_drvdata(pdev);
	if (!t7xx_dev)
		return -ENODEV;

	mode = READ_ONCE(t7xx_dev->mode);
	if (mode < T7XX_MODE_LAST)
		return sysfs_emit(buf, "%s\n", t7xx_mode_names[mode]);

	return sysfs_emit(buf, "%s\n", t7xx_mode_names[T7XX_UNKNOWN]);
}

static DEVICE_ATTR_RW(t7xx_mode);

static ssize_t t7xx_debug_ports_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct t7xx_pci_dev *t7xx_dev;
	struct pci_dev *pdev;
	bool show;
	int ret;

	pdev = to_pci_dev(dev);
	t7xx_dev = pci_get_drvdata(pdev);
	if (!t7xx_dev)
		return -ENODEV;

	ret = kstrtobool(buf, &show);
	if (ret < 0)
		return ret;

	t7xx_proxy_debug_ports_show(t7xx_dev, show);
	WRITE_ONCE(t7xx_dev->debug_ports_show, show);

	return count;
};

static ssize_t t7xx_debug_ports_show(struct device *dev,
				     struct device_attribute *attr,
				     char *buf)
{
	struct t7xx_pci_dev *t7xx_dev;
	struct pci_dev *pdev;
	bool show;

	pdev = to_pci_dev(dev);
	t7xx_dev = pci_get_drvdata(pdev);
	if (!t7xx_dev)
		return -ENODEV;

	show = READ_ONCE(t7xx_dev->debug_ports_show);

	return sysfs_emit(buf, "%d\n", show);
}

static DEVICE_ATTR_RW(t7xx_debug_ports);

enum t7xx_pm_state {
	MTK_PM_EXCEPTION,
	MTK_PM_INIT,		/* Device initialized, but handshake not completed */
	MTK_PM_SUSPENDED,
	MTK_PM_RESUMED,
};

static bool t7xx_a900a_mmio_suspended(const struct t7xx_pci_dev *t7xx_dev)
{
	struct pci_dev *pdev = t7xx_dev->pdev;

	if (!pdev || !pci_device_is_present(pdev))
		return true;

	return pm_runtime_status_suspended(&pdev->dev) ||
	       READ_ONCE(pdev->current_state) != PCI_D0 ||
	       atomic_read(&t7xx_dev->md_pm_state) == MTK_PM_SUSPENDED;
}

/*
 * Pin runtime-PM usage_count without waking a suspended endpoint so concurrent
 * autosuspend cannot transition the EP to D3hot mid-MMIO read.
 */
static bool t7xx_a900a_mmio_try_get(struct t7xx_pci_dev *t7xx_dev)
{
	struct pci_dev *pdev = t7xx_dev ? t7xx_dev->pdev : NULL;

	if (!pdev || !pci_device_is_present(pdev))
		return false;

	if (pm_runtime_get_if_active(&pdev->dev) <= 0)
		return false;

	if (READ_ONCE(pdev->current_state) != PCI_D0 ||
	    atomic_read(&t7xx_dev->md_pm_state) == MTK_PM_SUSPENDED) {
		pm_runtime_put(&pdev->dev);
		return false;
	}

	return true;
}

static void t7xx_a900a_mmio_put(struct t7xx_pci_dev *t7xx_dev)
{
	if (t7xx_dev && t7xx_dev->pdev)
		pm_runtime_put(&t7xx_dev->pdev->dev);
}

static ssize_t a900a_stage3_show(struct device *dev,
				 struct device_attribute *attr,
				 char *buf)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);
	u32 atr_off, dev_sts, res_sts, mhccif_sts, mhccif_mask;
	u64 atr_src, atr_trsl;

	if (!t7xx_dev)
		return -ENODEV;

	if (!t7xx_dev->chip || !t7xx_dev->chip->is_a900a)
		return sysfs_emit(buf, "unsupported\n");

	if (!t7xx_a900a_mmio_try_get(t7xx_dev))
		return sysfs_emit(buf,
			"bus_bar2=0x%llx pm_suspended=1 pstate=%s md_pm=%d aer=%d irq_mode=%s nvec=%d poll=%d cldma0_irq=%d mhccif_irq=%d spurious_irq=%d\n",
			(u64)pci_bus_address(pdev, 2),
			pci_power_name(pdev->current_state),
			atomic_read(&t7xx_dev->md_pm_state),
			atomic_read(&t7xx_dev->aer_errors),
			t7xx_dev->irq_mode_used ? t7xx_dev->irq_mode_used : "none",
			t7xx_dev->nvec_alloc,
			t7xx_a900a_brom_poll_enabled(),
			atomic_read(&t7xx_dev->irq_counts[CLDMA0_INT]),
			atomic_read(&t7xx_dev->irq_counts[MHCCIF_INT]),
			atomic_read(&t7xx_dev->spurious_shared_irqs));

	atr_off = ATR_TABLE_OFFSET * t7xx_dev->chip->reg_atr_table;
	atr_src = ioread64_lo_hi(IREG_BASE(t7xx_dev) +
				 ATR_PCIE_WIN0_T0_ATR_PARAM_SRC_ADDR + atr_off);
	atr_trsl = ioread64_lo_hi(IREG_BASE(t7xx_dev) +
				  ATR_PCIE_WIN0_T0_TRSL_ADDR + atr_off);
	dev_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	res_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_RESOURCE_STATUS);
	mhccif_sts = t7xx_mhccif_read_sw_int_sts(t7xx_dev);
	mhccif_mask = t7xx_mhccif_mask_get(t7xx_dev);
	t7xx_a900a_mmio_put(t7xx_dev);

	return sysfs_emit(buf,
			"bus_bar2=0x%llx atr_src=0x%llx atr_trsl=0x%llx dev_sts=0x%08x stage=%u res_sts=0x%08x mhccif_sts=0x%08x mhccif_mask=0x%08x aer=%d irq_mode=%s nvec=%d poll=%d cldma0_irq=%d mhccif_irq=%d spurious_irq=%d\n",
			(u64)pci_bus_address(pdev, 2), atr_src, atr_trsl,
			dev_sts, (u32)FIELD_GET(MISC_STAGE_MASK, dev_sts),
			res_sts, mhccif_sts, mhccif_mask,
			atomic_read(&t7xx_dev->aer_errors),
			t7xx_dev->irq_mode_used ? t7xx_dev->irq_mode_used : "none",
			t7xx_dev->nvec_alloc,
			t7xx_a900a_brom_poll_enabled(),
			atomic_read(&t7xx_dev->irq_counts[CLDMA0_INT]),
			atomic_read(&t7xx_dev->irq_counts[MHCCIF_INT]),
			atomic_read(&t7xx_dev->spurious_shared_irqs));
}

static DEVICE_ATTR_RO(a900a_stage3);

static ssize_t a900a_stage4_show(struct device *dev,
				 struct device_attribute *attr,
				 char *buf)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);
	struct t7xx_a900a_fw_ctx *ctx;
	u32 dev_sts;

	if (!t7xx_dev)
		return -ENODEV;

	if (!t7xx_dev->chip || !t7xx_dev->chip->is_a900a || !t7xx_dev->a900a_fw)
		return sysfs_emit(buf, "unsupported\n");

	ctx = t7xx_dev->a900a_fw;
	if (!t7xx_a900a_mmio_try_get(t7xx_dev))
		return sysfs_emit(buf,
			"state=%s last_step=%s last_err=%d pm_suspended=1 pstate=%s md_pm=%d auth=%d boot=%d sys=%d modem=%d irq_mode=%s nvec=%d poll=%d cldma0_irq=%d mhccif_irq=%d\n",
			t7xx_a900a_fw_state_name(ctx->state),
			ctx->last_step ? ctx->last_step : "none",
			ctx->last_err,
			pci_power_name(pdev->current_state),
			atomic_read(&t7xx_dev->md_pm_state),
			ctx->auth_sent, ctx->boot_sent, ctx->sys_sent,
			ctx->modem_sent,
			t7xx_dev->irq_mode_used ? t7xx_dev->irq_mode_used : "none",
			t7xx_dev->nvec_alloc,
			ctx->poll_active || t7xx_a900a_brom_poll_enabled(),
			atomic_read(&t7xx_dev->irq_counts[CLDMA0_INT]),
			atomic_read(&t7xx_dev->irq_counts[MHCCIF_INT]));

	dev_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	t7xx_a900a_mmio_put(t7xx_dev);

	return sysfs_emit(buf,
			"state=%s last_step=%s last_err=%d dev_sts=0x%08x stage=%u auth=%d boot=%d sys=%d modem=%d irq_mode=%s nvec=%d poll=%d cldma0_irq=%d mhccif_irq=%d\n",
			t7xx_a900a_fw_state_name(ctx->state),
			ctx->last_step ? ctx->last_step : "none",
			ctx->last_err, dev_sts,
			(u32)FIELD_GET(MISC_STAGE_MASK, dev_sts),
			ctx->auth_sent, ctx->boot_sent, ctx->sys_sent,
			ctx->modem_sent,
			t7xx_dev->irq_mode_used ? t7xx_dev->irq_mode_used : "none",
			t7xx_dev->nvec_alloc,
			ctx->poll_active || t7xx_a900a_brom_poll_enabled(),
			atomic_read(&t7xx_dev->irq_counts[CLDMA0_INT]),
			atomic_read(&t7xx_dev->irq_counts[MHCCIF_INT]));
}

static ssize_t a900a_stage4_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);
	int ret;

	if (!t7xx_dev || !t7xx_dev->md || !t7xx_dev->md->fsm_ctl)
		return -ENODEV;

	if (!t7xx_dev->chip || !t7xx_dev->chip->is_a900a)
		return -EOPNOTSUPP;

	if (!sysfs_streq(buf, "load") && !sysfs_streq(buf, "1"))
		return -EINVAL;

	if (t7xx_a900a_mmio_suspended(t7xx_dev))
		return -EBUSY;

	/* The probe-time start may still be downloading; do not queue a second one */
	if (t7xx_dev->a900a_fw && t7xx_dev->a900a_fw->state == A900A_FW_LOADING)
		return -EBUSY;

	ret = t7xx_fsm_append_cmd(t7xx_dev->md->fsm_ctl, FSM_CMD_START, 0);
	return ret ? ret : count;
}

static void t7xx_a900a_format_cldma(struct t7xx_pci_dev *t7xx_dev,
				    enum cldma_id hif_id, bool mmio_suspended,
				    char *buf, size_t sz)
{
	struct cldma_ctrl *ctrl = t7xx_dev->md ? t7xx_dev->md->md_ctrl[hif_id] : NULL;
	u32 l2risar0 = 0, l2rimr0 = 0, l2tisar0 = 0, l2timr0 = 0;
	u32 ul_sts = 0, dl_sts = 0;
	u32 base_addr = (hif_id == CLDMA_ID_MD) ? CLDMA1_M9XX_BASE : CLDMA0_M9XX_BASE;
	struct t7xx_cldma_q_diag q2d;
	struct cldma_queue *txq, *rxq;
	bool acc;
	int n;

	if (!ctrl) {
		snprintf(buf, sz, "cldma%d=null", hif_id == CLDMA_ID_MD ? 1 : 0);
		return;
	}

	acc = !mmio_suspended && t7xx_cldma_is_accessible(ctrl);
	if (acc)
		t7xx_cldma_diag_dump(ctrl, &l2risar0, &l2rimr0,
				     &l2tisar0, &l2timr0, &ul_sts, &dl_sts);

	txq = &ctrl->txq[0];
	rxq = &ctrl->rxq[0];
	n = scnprintf(buf, sz,
		      "cldma%d base=0x%08x acc=%d late=%d irq_id=%u irq=%d tx_act=0x%x rx_act=0x%x tx_st=0x%x ul_sts=0x%08x dl_sts=0x%08x l2tisar=0x%08x l2timr=0x%08x l2risar=0x%08x l2rimr=0x%08x q0(txp=%d txc=%d rxp=%d rxc=%d db=%d cmp=%d) q2(txp=%d txc=%d rxp=%d rxc=%d db=%d cmp=%d) q4(txp=%d txc=%d rxp=%d rxc=%d)",
		      hif_id == CLDMA_ID_MD ? 1 : 0, base_addr, acc,
		      ctrl->is_late_init, ctrl->hw_info.phy_interrupt_id,
		      atomic_read(&t7xx_dev->irq_counts[ctrl->hw_info.phy_interrupt_id]),
		      ctrl->txq_active, ctrl->rxq_active, ctrl->txq_started,
		      ul_sts, dl_sts, l2tisar0, l2timr0, l2risar0, l2rimr0,
		      atomic_read(&txq->tx_prod_cnt),
		      atomic_read(&txq->tx_cons_cnt),
		      atomic_read(&rxq->rx_prod_cnt),
		      atomic_read(&rxq->rx_cons_cnt),
		      atomic_read(&txq->doorbell_cnt) + atomic_read(&rxq->doorbell_cnt),
		      atomic_read(&txq->completion_cnt) + atomic_read(&rxq->completion_cnt),
		      atomic_read(&ctrl->txq[2].tx_prod_cnt),
		      atomic_read(&ctrl->txq[2].tx_cons_cnt),
		      atomic_read(&ctrl->rxq[2].rx_prod_cnt),
		      atomic_read(&ctrl->rxq[2].rx_cons_cnt),
		      atomic_read(&ctrl->txq[2].doorbell_cnt) +
		      atomic_read(&ctrl->rxq[2].doorbell_cnt),
		      atomic_read(&ctrl->txq[2].completion_cnt) +
		      atomic_read(&ctrl->rxq[2].completion_cnt),
		      atomic_read(&ctrl->txq[4].tx_prod_cnt),
		      atomic_read(&ctrl->txq[4].tx_cons_cnt),
		      atomic_read(&ctrl->rxq[4].rx_prod_cnt),
		      atomic_read(&ctrl->rxq[4].rx_cons_cnt));

	if (hif_id == CLDMA_ID_MD && (size_t)n < sz) {
		t7xx_cldma_q_diag_dump(ctrl, 2, acc, &q2d);
		scnprintf(buf + n, sz - (size_t)n,
			  " ul_err=0x%08x l3t=0x%08x l3r=0x%08x arb0=0x%08x q2_cred(b=%d tx_hwo=%u rx_hwo=%u txd_hwo=%u rxd_hwo=%u txi=%d/%d/%d rxi=%d/%d/%d)",
			  q2d.ul_err, q2d.l3tisar0, q2d.l3risar0, q2d.arb0,
			  q2d.budget, q2d.tx_hwo, q2d.rx_hwo,
			  q2d.txd_hwo, q2d.rxd_hwo,
			  q2d.tx_done_idx, q2d.tx_next_idx, q2d.ul_hw_idx,
			  q2d.rx_done_idx, q2d.rx_refill_idx, q2d.dl_hw_idx);
	}
}

static void t7xx_a900a_format_mipc_ex(struct t7xx_pci_dev *t7xx_dev,
				      char *buf, size_t sz)
{
	struct t7xx_mipc_port_diag mdg;
	char ex_task[16], ex_file[48];
	u8 ex_type, ex_core;
	unsigned long flags;
	u32 ex_line;

	t7xx_port_proxy_get_mipc_diag(t7xx_dev, &mdg);

	spin_lock_irqsave(&t7xx_dev->ex_rec_lock, flags);
	ex_type = t7xx_dev->ex_type;
	ex_core = t7xx_dev->ex_core;
	ex_line = t7xx_dev->ex_line;
	strscpy(ex_task, t7xx_dev->ex_task[0] ? t7xx_dev->ex_task : "none",
		sizeof(ex_task));
	strscpy(ex_file, t7xx_dev->ex_file[0] ? t7xx_dev->ex_file : "none",
		sizeof(ex_file));
	spin_unlock_irqrestore(&t7xx_dev->ex_rec_lock, flags);

	struct cldma_ctrl *md_cldma = t7xx_dev->md ?
				      t7xx_dev->md->md_ctrl[CLDMA_ID_MD] : NULL;
	bool q4_63k_active = md_cldma &&
			     md_cldma->rx_ring[CLDMA_Q_IDX_MDRFS].pkt_size ==
			     CLDMA_MDRFS_63K_BUFF_SZ;

	scnprintf(buf, sz,
		  "mipc(en=%d open=%d txs=%u rxs=0x%x ok=%d drop=%d) skip_mdee_hs=%d hs34=%d hs4(req=%d done=%d) upcfg=%d q4_63k=%d rfs_eagain=%d ex_rec=%d ex_q7=%d ex_type=0x%02x ex_core=%u ex_line=%u ex_task=%s ex_file=%s hif_q4=%u/%u hif_q7=%u/%u rfs_ap_eagain=%d atr_retry=%d atr_fail=%d link_skips=%d mdrfs_slots=%d(rx_nz=%d tx_nz=%d smask=0x%x ilv=%d bad=%d udf=%d)",
		  mdg.chan_enable, mdg.usage_cnt, mdg.tx_seq, mdg.rx_seq,
		  atomic_read(&t7xx_dev->mipc_rx_ok),
		  atomic_read(&t7xx_dev->mipc_rx_drop),
		  t7xx_a900a_skip_mdee_hs_enabled(),
		  t7xx_a900a_hs34_enabled(),
		  t7xx_dev->md ? READ_ONCE(t7xx_dev->md->core_md.hs4_required) : 0,
		  t7xx_dev->md ? READ_ONCE(t7xx_dev->md->core_md.hs4_done) : 0,
		  atomic_read(&t7xx_dev->unified_port_cfg_cnt),
		  q4_63k_active,
		  atomic_read(&t7xx_dev->rfs_rx_eagain[0]),
		  atomic_read(&t7xx_dev->ex_rec_ready),
		  atomic_read(&t7xx_dev->ex_q7_frames),
		  ex_type, ex_core, ex_line, ex_task, ex_file,
		  READ_ONCE(t7xx_dev->hif_q4_dl_mtu),
		  READ_ONCE(t7xx_dev->hif_q4_ul_mtu),
		  READ_ONCE(t7xx_dev->hif_q7_dl_mtu),
		  READ_ONCE(t7xx_dev->hif_q7_ul_mtu),
		  atomic_read(&t7xx_dev->rfs_rx_eagain[1]),
		  atomic_read(&t7xx_dev->atr_write_retries),
		  atomic_read(&t7xx_dev->atr_write_failures),
		  atomic_read(&t7xx_dev->link_down_mmio_skips),
		  t7xx_a900a_mdrfs_slots_enabled(),
		  atomic_read(&t7xx_dev->mdrfs_rx_nonzero_ex_msg),
		  atomic_read(&t7xx_dev->mdrfs_tx_nonzero_ex_msg),
		  atomic_read(&t7xx_dev->mdrfs_rx_slot_mask),
		  atomic_read(&t7xx_dev->mdrfs_rx_interleaved_slots),
		  atomic_read(&t7xx_dev->mdrfs_rx_bad_slot),
		  atomic_read(&t7xx_dev->mdrfs_tx_meta_underflow));
}

struct t7xx_dpmaif_mmio_snap {
	bool mmio_ok;
	u32 ul_busy;
	u32 dl_busy;
	u32 ul_imr;
	u32 dl_imr;
	u32 ul_ridx;
	u32 ul_tisar;
	u32 ul_arb0;
	u32 ul_con1;
};

static void t7xx_a900a_sample_dpmaif_mmio(struct t7xx_pci_dev *t7xx_dev,
					  bool mmio_suspended,
					  struct t7xx_dpmaif_mmio_snap *snap)
{
	struct t7xx_ccmni_ctrl *ctlb = t7xx_dev->ccmni_ctlb;
	struct dpmaif_ctrl *dpmaif = ctlb ? ctlb->hif_ctrl : NULL;
	void __iomem *pbase, *ao;
	u32 ul_busy;

	memset(snap, 0, sizeof(*snap));
	if (mmio_suspended || !dpmaif ||
	    READ_ONCE(dpmaif->state) != DPMAIF_STATE_PWRON ||
	    !dpmaif->hw_info.pcie_base ||
	    !t7xx_pci_link_accessible(t7xx_dev))
		return;

	pbase = dpmaif->hw_info.pcie_base;
	ao = pbase + dpmaif->hw_info.ao_base;
	ul_busy = ioread32(pbase + DPMAIF_UL_CHK_BUSY);
	if (!t7xx_pci_check_mmio_u32(t7xx_dev, ul_busy))
		return;

	snap->ul_busy = ul_busy;
	snap->dl_busy = ioread32(pbase + DPMAIF_DL_CHK_BUSY);
	snap->dl_imr = ioread32(ao + (DPMAIF_AO_UL_APDL_L2TIMR0 - DPMAIF_AO_BASE));
	snap->ul_imr = ioread32(dpmaif->hw_info.is_m9xx ?
				pbase + M9XX_DPMAIF_PD_UL_AP_L2TIMR0 :
				ao + (DPMAIF_AO_UL_AP_L2TIMR0 - DPMAIF_AO_BASE));
	snap->ul_ridx = FIELD_GET(DPMAIF_UL_DRB_RIDX_MSK,
				  ioread32(pbase + (dpmaif->hw_info.is_m9xx ?
						    M9XX_DPMAIF_ULQ_STA0_n(0) :
						    DPMAIF_ULQ_STA0_n(0)))) /
			DPMAIF_UL_DRB_SIZE_WORD;
	snap->ul_tisar = ioread32(pbase + DPMAIF_AP_L2TISAR0);
	snap->ul_arb0 = ioread32(ao + (DPMAIF_AO_UL_CHNL_ARB0 - DPMAIF_AO_BASE));
	snap->ul_con1 = ioread32(pbase + DPMAIF_UL_DRBSIZE_ADDRH_n(0));
	snap->mmio_ok = true;
}

static void t7xx_a900a_format_dpmaif(struct t7xx_pci_dev *t7xx_dev,
				     const struct t7xx_dpmaif_mmio_snap *snap,
				     char *buf, size_t sz)
{
	struct t7xx_ccmni_ctrl *ctlb = t7xx_dev->ccmni_ctlb;
	struct dpmaif_ctrl *dpmaif = ctlb ? ctlb->hif_ctrl : NULL;
	unsigned int netdev_cnt = 0, i;

	if (!ctlb || !dpmaif) {
		scnprintf(buf, sz,
			  "dpmaif(state=-1 sw_init=0 isr_num=0 wwan_reg=0 netdev=0 up=0 napi=0 ul_irqs=0 dl_irqs=0 mmio=0 ul_busy=0x00000000 dl_busy=0x00000000 ul_imr=0x00000000 dl_imr=0x00000000)");
		return;
	}

	for (i = 0; i < NIC_DEV_MAX; i++) {
		if (READ_ONCE(ctlb->ccmni_inst[i]))
			netdev_cnt++;
	}

	scnprintf(buf, sz,
		  "dpmaif(state=%d sw_init=%d isr_num=%u wwan_reg=%d netdev=%u up=%d napi=%d ul_irqs=%d dl_irqs=%d mmio=%d ul_busy=0x%08x dl_busy=0x%08x ul_imr=0x%08x dl_imr=0x%08x)",
		  (int)READ_ONCE(dpmaif->state),
		  READ_ONCE(dpmaif->dpmaif_sw_init_done),
		  READ_ONCE(dpmaif->isr_num),
		  READ_ONCE(ctlb->wwan_is_registered),
		  netdev_cnt,
		  atomic_read(&ctlb->napi_usr_refcnt),
		  READ_ONCE(ctlb->is_napi_en),
		  atomic_read(&dpmaif->ul_irq_cnt),
		  atomic_read(&dpmaif->dl_irq_cnt),
		  snap->mmio_ok, snap->ul_busy, snap->dl_busy,
		  snap->ul_imr, snap->dl_imr);
}

void t7xx_a900a_log_hs_snapshot(struct t7xx_pci_dev *t7xx_dev, const char *tag)
{
	u32 raw_sts = 0, raw_mask = 0, sw_sts = 0, sw_mask = 0, dev_sts = 0;
	struct t7xx_dpmaif_mmio_snap dp_snap;
	char c0[512], c1[512], mx[512];
	bool suspended;
	u64 ts_ns;

	if (!t7xx_dev || !t7xx_dev->chip || !t7xx_dev->chip->is_a900a)
		return;

	ts_ns = ktime_get_ns();
	suspended = !t7xx_a900a_mmio_try_get(t7xx_dev);
	if (!suspended) {
		dev_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
		raw_sts = t7xx_mhccif_read_raw_int_sts(t7xx_dev);
		raw_mask = t7xx_mhccif_raw_mask_get(t7xx_dev);
		sw_sts = t7xx_mhccif_read_sw_int_sts(t7xx_dev);
		sw_mask = t7xx_mhccif_mask_get(t7xx_dev);
	}
	t7xx_a900a_format_cldma(t7xx_dev, CLDMA_ID_AP, suspended, c0, sizeof(c0));
	t7xx_a900a_format_cldma(t7xx_dev, CLDMA_ID_MD, suspended, c1, sizeof(c1));
	t7xx_a900a_sample_dpmaif_mmio(t7xx_dev, suspended, &dp_snap);
	if (!suspended)
		t7xx_a900a_mmio_put(t7xx_dev);
	t7xx_a900a_format_mipc_ex(t7xx_dev, mx, sizeof(mx));

	dev_info(&t7xx_dev->pdev->dev,
		 "a900a_hs_trace snap[%s] t_ns=%llu pm_suspended=%d dev_sts=0x%08x raw_sts=0x%08x raw_mask=0x%08x sw_sts=0x%08x sw_mask=0x%08x fsm=%u md_st=%d md_rdy=%d ap_rdy=%d exp_id=0x%x mh_q=%d mh_c=%d msix=%d,%d,%d,%d,%d,%d,%d,%d\n",
		 tag ? tag : "snap", (unsigned long long)ts_ns, suspended, dev_sts,
		 raw_sts, raw_mask, sw_sts, sw_mask,
		 t7xx_dev->md && t7xx_dev->md->fsm_ctl ?
		 t7xx_dev->md->fsm_ctl->curr_state : 99,
		 t7xx_dev->md && t7xx_dev->md->fsm_ctl ?
		 (int)t7xx_dev->md->fsm_ctl->md_state : -1,
		 t7xx_dev->md ? t7xx_dev->md->core_md.ready : 0,
		 t7xx_dev->md ? t7xx_dev->md->core_ap.ready : 0,
		 t7xx_dev->md ? t7xx_dev->md->exp_id : 0,
		 atomic_read(&t7xx_dev->mhccif_queued_events),
		 atomic_read(&t7xx_dev->mhccif_consumed_events),
		 atomic_read(&t7xx_dev->irq_counts[0]),
		 atomic_read(&t7xx_dev->irq_counts[1]),
		 atomic_read(&t7xx_dev->irq_counts[2]),
		 atomic_read(&t7xx_dev->irq_counts[3]),
		 atomic_read(&t7xx_dev->irq_counts[4]),
		 atomic_read(&t7xx_dev->irq_counts[5]),
		 atomic_read(&t7xx_dev->irq_counts[6]),
		 atomic_read(&t7xx_dev->irq_counts[7]));
	dev_info(&t7xx_dev->pdev->dev,
		 "a900a_hs_trace snap[%s] t_ns=%llu %s\n",
		 tag ? tag : "snap", (unsigned long long)ts_ns, c0);
	dev_info(&t7xx_dev->pdev->dev,
		 "a900a_hs_trace snap[%s] t_ns=%llu %s\n",
		 tag ? tag : "snap", (unsigned long long)ts_ns, c1);
	dev_info(&t7xx_dev->pdev->dev,
		 "a900a_hs_trace snap[%s] t_ns=%llu %s\n",
		 tag ? tag : "snap", (unsigned long long)ts_ns, mx);
	t7xx_a900a_format_dpmaif(t7xx_dev, &dp_snap, mx, sizeof(mx));
	dev_info(&t7xx_dev->pdev->dev,
		 "a900a_hs_trace snap[%s] t_ns=%llu %s\n",
		 tag ? tag : "snap", (unsigned long long)ts_ns, mx);
}

static ssize_t a900a_hs_diag_show(struct device *dev,
				  struct device_attribute *attr,
				  char *buf)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);
	u32 raw_sts = 0, raw_mask = 0, sw_sts = 0, sw_mask = 0, dev_sts = 0;
	struct t7xx_dpmaif_mmio_snap dp_snap;
	char c0[512], c1[512], mx[512];
	bool suspended;
	u64 ts_ns;
	int len = 0;

	if (!t7xx_dev)
		return -ENODEV;

	if (!t7xx_dev->chip || !t7xx_dev->chip->is_a900a)
		return sysfs_emit(buf, "unsupported\n");

	ts_ns = ktime_get_ns();
	suspended = !t7xx_a900a_mmio_try_get(t7xx_dev);
	if (!suspended) {
		dev_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
		raw_sts = t7xx_mhccif_read_raw_int_sts(t7xx_dev);
		raw_mask = t7xx_mhccif_raw_mask_get(t7xx_dev);
		sw_sts = t7xx_mhccif_read_sw_int_sts(t7xx_dev);
		sw_mask = t7xx_mhccif_mask_get(t7xx_dev);
	}
	t7xx_a900a_format_cldma(t7xx_dev, CLDMA_ID_AP, suspended, c0, sizeof(c0));
	t7xx_a900a_format_cldma(t7xx_dev, CLDMA_ID_MD, suspended, c1, sizeof(c1));
	t7xx_a900a_sample_dpmaif_mmio(t7xx_dev, suspended, &dp_snap);
	if (!suspended)
		t7xx_a900a_mmio_put(t7xx_dev);
	t7xx_a900a_format_mipc_ex(t7xx_dev, mx, sizeof(mx));

	if (suspended)
		len += sysfs_emit_at(buf, len,
				     "t_ns=%llu pm_suspended=1 pstate=%s md_pm=%d fsm=%u md_st=%d md_rdy=%d ap_rdy=%d exp_id=0x%x mh_q=%d mh_c=%d rfs_md=%d:%u:0x%08x rfs_ap=%d:%u:0x%08x rfs_tx=%d:%d msix=%d,%d,%d,%d,%d,%d,%d,%d\n",
				     (unsigned long long)ts_ns,
				     pci_power_name(pdev->current_state),
				     atomic_read(&t7xx_dev->md_pm_state),
				     t7xx_dev->md && t7xx_dev->md->fsm_ctl ?
				     t7xx_dev->md->fsm_ctl->curr_state : 99,
				     t7xx_dev->md && t7xx_dev->md->fsm_ctl ?
				     (int)t7xx_dev->md->fsm_ctl->md_state : -1,
				     t7xx_dev->md ? t7xx_dev->md->core_md.ready : 0,
				     t7xx_dev->md ? t7xx_dev->md->core_ap.ready : 0,
				     t7xx_dev->md ? t7xx_dev->md->exp_id : 0,
				     atomic_read(&t7xx_dev->mhccif_queued_events),
				     atomic_read(&t7xx_dev->mhccif_consumed_events),
				     atomic_read(&t7xx_dev->rfs_rx_cnt[0]),
				     t7xx_dev->rfs_last_len[0],
				     t7xx_dev->rfs_last_op[0],
				     atomic_read(&t7xx_dev->rfs_rx_cnt[1]),
				     t7xx_dev->rfs_last_len[1],
				     t7xx_dev->rfs_last_op[1],
				     atomic_read(&t7xx_dev->rfs_tx_cnt[0]),
				     atomic_read(&t7xx_dev->rfs_tx_cnt[1]),
				     atomic_read(&t7xx_dev->irq_counts[0]),
				     atomic_read(&t7xx_dev->irq_counts[1]),
				     atomic_read(&t7xx_dev->irq_counts[2]),
				     atomic_read(&t7xx_dev->irq_counts[3]),
				     atomic_read(&t7xx_dev->irq_counts[4]),
				     atomic_read(&t7xx_dev->irq_counts[5]),
				     atomic_read(&t7xx_dev->irq_counts[6]),
				     atomic_read(&t7xx_dev->irq_counts[7]));
	else
		len += sysfs_emit_at(buf, len,
				     "t_ns=%llu dev_sts=0x%08x stage=%u raw_sts=0x%08x raw_mask=0x%08x sw_sts=0x%08x sw_mask=0x%08x fsm=%u md_st=%d md_rdy=%d ap_rdy=%d exp_id=0x%x mh_q=%d mh_c=%d rfs_md=%d:%u:0x%08x rfs_ap=%d:%u:0x%08x rfs_tx=%d:%d msix=%d,%d,%d,%d,%d,%d,%d,%d\n",
				     (unsigned long long)ts_ns, dev_sts,
				     (u32)FIELD_GET(MISC_STAGE_MASK, dev_sts),
				     raw_sts, raw_mask, sw_sts, sw_mask,
				     t7xx_dev->md && t7xx_dev->md->fsm_ctl ?
				     t7xx_dev->md->fsm_ctl->curr_state : 99,
				     t7xx_dev->md && t7xx_dev->md->fsm_ctl ?
				     (int)t7xx_dev->md->fsm_ctl->md_state : -1,
				     t7xx_dev->md ? t7xx_dev->md->core_md.ready : 0,
				     t7xx_dev->md ? t7xx_dev->md->core_ap.ready : 0,
				     t7xx_dev->md ? t7xx_dev->md->exp_id : 0,
				     atomic_read(&t7xx_dev->mhccif_queued_events),
				     atomic_read(&t7xx_dev->mhccif_consumed_events),
				     atomic_read(&t7xx_dev->rfs_rx_cnt[0]),
				     t7xx_dev->rfs_last_len[0],
				     t7xx_dev->rfs_last_op[0],
				     atomic_read(&t7xx_dev->rfs_rx_cnt[1]),
				     t7xx_dev->rfs_last_len[1],
				     t7xx_dev->rfs_last_op[1],
				     atomic_read(&t7xx_dev->rfs_tx_cnt[0]),
				     atomic_read(&t7xx_dev->rfs_tx_cnt[1]),
				     atomic_read(&t7xx_dev->irq_counts[0]),
				     atomic_read(&t7xx_dev->irq_counts[1]),
				     atomic_read(&t7xx_dev->irq_counts[2]),
				     atomic_read(&t7xx_dev->irq_counts[3]),
				     atomic_read(&t7xx_dev->irq_counts[4]),
				     atomic_read(&t7xx_dev->irq_counts[5]),
				     atomic_read(&t7xx_dev->irq_counts[6]),
				     atomic_read(&t7xx_dev->irq_counts[7]));
	len += sysfs_emit_at(buf, len, "%s\n%s\n%s\n", c0, c1, mx);
	t7xx_a900a_format_dpmaif(t7xx_dev, &dp_snap, mx, sizeof(mx));
	len += sysfs_emit_at(buf, len, "%s\n", mx);
	if (t7xx_dev->ccmni_ctlb && t7xx_dev->ccmni_ctlb->hif_ctrl) {
		struct dpmaif_ctrl *dp = t7xx_dev->ccmni_ctlb->hif_ctrl;
		u32 tisar = dp_snap.ul_tisar;

		len += sysfs_emit_at(buf, len,
				     "dpmaif_ul(db=%d db_cnt=%u ridx=%u tisar=0x%08x len_err=0x%02x md_nrdy=0x%02x pwr_nrdy=0x%02x empty=0x%02x done=0x%02x last_len=%u hdr=0x%08x msg=0x%08x drb0=%08x:%08x:%08x:%08x drb1=%08x:%08x:%08x:%08x start_st=%d start_cnt=%d arb0=0x%08x con1=0x%08x pm=%d/%d/%d)\n",
				     atomic_read(&dp->ul_db_cnt),
				     READ_ONCE(dp->ul_last_db_cnt),
				     dp_snap.ul_ridx,
				     tisar,
				     (u32)FIELD_GET(DP_UL_INT_ERR_MSK, tisar),
				     (u32)FIELD_GET(DP_UL_INT_MD_NOTREADY_MSK, tisar),
				     (u32)FIELD_GET(DP_UL_INT_MD_PWR_NOTREADY_MSK, tisar),
				     (u32)FIELD_GET(DP_UL_INT_EMPTY_MSK, tisar),
				     (u32)FIELD_GET(DP_UL_INT_QDONE_MSK, tisar),
				     READ_ONCE(dp->ul_last_len),
				     READ_ONCE(dp->ul_last_msg_hdr0),
				     READ_ONCE(dp->ul_last_msg_hdr1),
				     READ_ONCE(dp->ul_last_drb0[0]),
				     READ_ONCE(dp->ul_last_drb0[1]),
				     READ_ONCE(dp->ul_last_drb0[2]),
				     READ_ONCE(dp->ul_last_drb0[3]),
				     READ_ONCE(dp->ul_last_drb1[0]),
				     READ_ONCE(dp->ul_last_drb1[1]),
				     READ_ONCE(dp->ul_last_drb1[2]),
				     READ_ONCE(dp->ul_last_drb1[3]),
				     READ_ONCE(dp->start_md_st),
				     atomic_read(&dp->start_cnt),
				     dp_snap.ul_arb0,
				     dp_snap.ul_con1,
				     atomic_read(&t7xx_dev->pm_sw_lock_tx),
				     atomic_read(&t7xx_dev->pm_sw_lock_ack),
				     atomic_read(&t7xx_dev->ds_lock_timeouts));
		{
			struct dpmaif_tx_queue *txq0 = &dp->txq[DPMAIF_TX_DEFAULT_QUEUE];
			unsigned int rel_idx, wr_idx, sw_ridx, drb_sz;
			unsigned long flags;

			spin_lock_irqsave(&txq0->tx_lock, flags);
			rel_idx = txq0->drb_release_rd_idx;
			wr_idx = txq0->drb_wr_idx;
			sw_ridx = txq0->drb_rd_idx;
			drb_sz = txq0->drb_size_cnt;
			spin_unlock_irqrestore(&txq0->tx_lock, flags);

			len += sysfs_emit_at(buf, len,
					     "dpmaif_ul_q0(rel_idx=%u wr_idx=%u sw_ridx=%u drb_sz=%u)\n",
					     rel_idx, wr_idx, sw_ridx, drb_sz);
		}
	}
	return len;
}

static DEVICE_ATTR_RO(a900a_hs_diag);

static DEVICE_ATTR_RW(a900a_stage4);

static struct attribute *t7xx_attr[] = {
	&dev_attr_t7xx_mode.attr,
	&dev_attr_t7xx_debug_ports.attr,
	&dev_attr_a900a_stage3.attr,
	&dev_attr_a900a_stage4.attr,
	&dev_attr_a900a_hs_diag.attr,
	NULL
};

static const struct attribute_group t7xx_attribute_group = {
	.attrs = t7xx_attr,
};

void t7xx_mode_update(struct t7xx_pci_dev *t7xx_dev, enum t7xx_mode mode)
{
	if (!t7xx_dev)
		return;

	WRITE_ONCE(t7xx_dev->mode, mode);
	sysfs_notify(&t7xx_dev->pdev->dev.kobj, NULL, "t7xx_mode");
}

static u32 t7xx_pcie_resource_sts_msk(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_PCIE_RESOURCE_STS_MSK :
						T7XX_PCIE_RESOURCE_STS_MSK;
}

static void t7xx_pcie_aspm_l1_ctrl(struct t7xx_pci_dev *t7xx_dev, bool enable)
{
	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	if (t7xx_mhccif_is_a900a(t7xx_dev)) {
		void __iomem *ctrl_reg = IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_CTRL;
		u32 value = ioread32(ctrl_reg);

		if (!t7xx_pci_check_mmio_u32(t7xx_dev, value))
			return;

		if (enable)
			value &= ~T7XX_PCIE_MISC_M9XX_MAC_ACTIVE_DIS;
		else
			value |= T7XX_PCIE_MISC_M9XX_MAC_ACTIVE_DIS;
		iowrite32(value, ctrl_reg);
	}

	iowrite32(T7XX_L1_BIT(0),
		  IREG_BASE(t7xx_dev) + (enable ? ENABLE_ASPM_LOWPWR : DISABLE_ASPM_LOWPWR));
}

static void t7xx_dev_set_sleep_capability(struct t7xx_pci_dev *t7xx_dev, bool enable)
{
	void __iomem *ctrl_reg = IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_CTRL;
	u32 value;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	if (t7xx_mhccif_is_a900a(t7xx_dev)) {
		u32 mac_val = enable ? M9XX_MAC_CTRL_UNLOCK : M9XX_MAC_CTRL_LOCK;

		iowrite32(mac_val, IREG_BASE(t7xx_dev) + T7XX_PCIE_M9XX_MAC_SLEEP_CTRL);
		iowrite32(mac_val, IREG_BASE(t7xx_dev) + T7XX_PCIE_M9XX_MAC_ACTIVE_CTRL);
		ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_M9XX_MAC_ACTIVE_CTRL);
		return;
	}

	value = ioread32(ctrl_reg);
	if (!t7xx_pci_check_mmio_u32(t7xx_dev, value))
		return;

	if (enable)
		value &= ~T7XX_PCIE_MISC_MAC_SLEEP_DIS;
	else
		value |= T7XX_PCIE_MISC_MAC_SLEEP_DIS;

	iowrite32(value, ctrl_reg);
}

static int t7xx_wait_pm_config(struct t7xx_pci_dev *t7xx_dev)
{
	u32 msk = t7xx_pcie_resource_sts_msk(t7xx_dev);
	u32 val = 0;
	int ret;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return -ENODEV;

	ret = read_poll_timeout(ioread32, val,
				(val & msk) == msk ||
				!t7xx_pci_check_mmio_u32(t7xx_dev, val),
				PM_RESOURCE_POLL_STEP_US, PM_RESOURCE_POLL_TIMEOUT_US, true,
				IREG_BASE(t7xx_dev) + T7XX_PCIE_RESOURCE_STATUS);
	if (!t7xx_pci_link_accessible(t7xx_dev))
		return -ENODEV;
	if (ret == -ETIMEDOUT)
		dev_err(&t7xx_dev->pdev->dev,
			"PM configuration timed out (res_sts=0x%08x msk=0x%08x)\n",
			val, msk);

	return ret;
}

#define T7XX_A900A_DS_UNLOCK_DELAY_MS	100

static void t7xx_a900a_ds_unlock_work_fn(struct work_struct *work)
{
	struct t7xx_pci_dev *t7xx_dev =
		container_of(work, struct t7xx_pci_dev, ds_unlock_work.work);
	unsigned long flags;

	spin_lock_irqsave(&t7xx_dev->md_pm_lock, flags);
	if (t7xx_dev->sleep_disable_count == 0 &&
	    atomic_read(&t7xx_dev->md_pm_state) >= MTK_PM_RESUMED)
		t7xx_dev_set_sleep_capability(t7xx_dev, true);
	spin_unlock_irqrestore(&t7xx_dev->md_pm_lock, flags);
}

static int t7xx_pci_pm_init(struct t7xx_pci_dev *t7xx_dev)
{
	struct pci_dev *pdev = t7xx_dev->pdev;

	INIT_LIST_HEAD(&t7xx_dev->md_pm_entities);
	mutex_init(&t7xx_dev->md_pm_entity_mtx);
	spin_lock_init(&t7xx_dev->md_pm_lock);
	spin_lock_init(&t7xx_dev->ex_rec_lock);
	INIT_DELAYED_WORK(&t7xx_dev->ds_unlock_work, t7xx_a900a_ds_unlock_work_fn);
	init_completion(&t7xx_dev->sleep_lock_acquire);
	init_completion(&t7xx_dev->pm_sr_ack);
	init_completion(&t7xx_dev->init_done);
	atomic_set(&t7xx_dev->md_pm_state, MTK_PM_INIT);

	if (!t7xx_mhccif_is_a900a(t7xx_dev))
		device_init_wakeup(&pdev->dev, true);
	dev_pm_set_driver_flags(&pdev->dev, pdev->dev.power.driver_flags |
				DPM_FLAG_NO_DIRECT_COMPLETE);

	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, false);
	atomic_set(&t7xx_dev->rpm_probe_ref, 1);
	pm_runtime_set_autosuspend_delay(&pdev->dev, PM_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(&pdev->dev);

	return 0;
}

static void t7xx_a900a_enable_pm_lock_irq(struct t7xx_pci_dev *t7xx_dev)
{
	if (!t7xx_mhccif_is_a900a(t7xx_dev) || !t7xx_pci_link_accessible(t7xx_dev))
		return;

	iowrite32(M9XX_PCIE_SW_TRIG_PM_LOCK_BIT,
		  IREG_BASE(t7xx_dev) + M9XX_PCIE_SW_TRIG_INTR_CLR);
	t7xx_pcie_mac_clear_raw_int_status(t7xx_dev, M9XX_PCIE_SW_TRIG_PM_LOCK_BIT);
	t7xx_pcie_mac_set_raw_int(t7xx_dev, M9XX_PCIE_SW_TRIG_PM_LOCK_BIT);
}

void t7xx_pci_pm_init_late(struct t7xx_pci_dev *t7xx_dev)
{
	u32 sr_ack = t7xx_mhccif_is_a900a(t7xx_dev) ?
		     M9XX_D2H_INT_SR_ACK :
		     (D2H_INT_SUSPEND_ACK | D2H_INT_RESUME_ACK |
		      D2H_INT_SUSPEND_ACK_AP | D2H_INT_RESUME_ACK_AP);

	/* Enable the PCIe resource lock only after MD deep sleep is done */
	t7xx_mhccif_mask_clr(t7xx_dev,
			     t7xx_mhccif_d2h_ds_lock_ack_bit(t7xx_dev) | sr_ack);
	t7xx_a900a_enable_pm_lock_irq(t7xx_dev);
	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, true);
	atomic_set(&t7xx_dev->md_pm_state, MTK_PM_RESUMED);

	pm_runtime_mark_last_busy(&t7xx_dev->pdev->dev);
	if (READ_ONCE(a900a_pm_hold) && t7xx_mhccif_is_a900a(t7xx_dev)) {
		/* Stay in power/control=on; userspace may write "auto" later. */
		pm_runtime_forbid(&t7xx_dev->pdev->dev);
		dev_info(&t7xx_dev->pdev->dev,
			 "a900a_pm_hold: runtime PM held on after handshake\n");
	} else {
		pm_runtime_allow(&t7xx_dev->pdev->dev);
	}
	if (atomic_cmpxchg(&t7xx_dev->rpm_probe_ref, 1, 0) == 1)
		pm_runtime_put_noidle(&t7xx_dev->pdev->dev);
	complete_all(&t7xx_dev->init_done);
}

static int t7xx_pci_pm_reinit(struct t7xx_pci_dev *t7xx_dev)
{
	unsigned long flags;

	/* The device is kept in FSM re-init flow
	 * so just roll back PM setting to the init setting.
	 */
	atomic_set(&t7xx_dev->md_pm_state, MTK_PM_INIT);
	cancel_delayed_work_sync(&t7xx_dev->ds_unlock_work);
	reinit_completion(&t7xx_dev->init_done);
	spin_lock_irqsave(&t7xx_dev->md_pm_lock, flags);
	t7xx_dev->sleep_disable_count = 0;
	spin_unlock_irqrestore(&t7xx_dev->md_pm_lock, flags);
	complete_all(&t7xx_dev->sleep_lock_acquire);

	if (atomic_cmpxchg(&t7xx_dev->rpm_probe_ref, 0, 1) == 0)
		pm_runtime_get_noresume(&t7xx_dev->pdev->dev);

	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, false);
	return t7xx_wait_pm_config(t7xx_dev);
}

void t7xx_pci_pm_exp_detected(struct t7xx_pci_dev *t7xx_dev)
{
	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, false);
	t7xx_wait_pm_config(t7xx_dev);
	atomic_set(&t7xx_dev->md_pm_state, MTK_PM_EXCEPTION);
}

int t7xx_pci_pm_entity_register(struct t7xx_pci_dev *t7xx_dev, struct md_pm_entity *pm_entity)
{
	struct md_pm_entity *entity;

	mutex_lock(&t7xx_dev->md_pm_entity_mtx);
	list_for_each_entry(entity, &t7xx_dev->md_pm_entities, entity) {
		if (entity->id == pm_entity->id) {
			mutex_unlock(&t7xx_dev->md_pm_entity_mtx);
			return -EEXIST;
		}
	}

	list_add_tail(&pm_entity->entity, &t7xx_dev->md_pm_entities);
	mutex_unlock(&t7xx_dev->md_pm_entity_mtx);
	return 0;
}

int t7xx_pci_pm_entity_unregister(struct t7xx_pci_dev *t7xx_dev, struct md_pm_entity *pm_entity)
{
	struct md_pm_entity *entity, *tmp_entity;

	mutex_lock(&t7xx_dev->md_pm_entity_mtx);
	list_for_each_entry_safe(entity, tmp_entity, &t7xx_dev->md_pm_entities, entity) {
		if (entity->id == pm_entity->id) {
			list_del(&pm_entity->entity);
			mutex_unlock(&t7xx_dev->md_pm_entity_mtx);
			return 0;
		}
	}

	mutex_unlock(&t7xx_dev->md_pm_entity_mtx);

	return -ENXIO;
}

int t7xx_pci_sleep_disable_complete(struct t7xx_pci_dev *t7xx_dev)
{
	struct device *dev = &t7xx_dev->pdev->dev;
	int ret;

	ret = wait_for_completion_timeout(&t7xx_dev->sleep_lock_acquire,
					  msecs_to_jiffies(PM_SLEEP_DIS_TIMEOUT_MS));
	if (!ret) {
		atomic_inc(&t7xx_dev->ds_lock_timeouts);
		dev_err_ratelimited(dev, "Resource wait complete timed out\n");
	}

	return ret;
}

/**
 * t7xx_pci_disable_sleep() - Disable deep sleep capability.
 * @t7xx_dev: MTK device.
 *
 * Lock the deep sleep capability, note that the device can still go into deep sleep
 * state while device is in D0 state, from the host's point-of-view.
 *
 * If device is in deep sleep state, wake up the device and disable deep sleep capability.
 */
void t7xx_pci_disable_sleep(struct t7xx_pci_dev *t7xx_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&t7xx_dev->md_pm_lock, flags);
	t7xx_dev->sleep_disable_count++;
	if (atomic_read(&t7xx_dev->md_pm_state) < MTK_PM_RESUMED)
		goto unlock_and_complete;

	if (t7xx_dev->sleep_disable_count == 1) {
		u32 msk = t7xx_pcie_resource_sts_msk(t7xx_dev);
		u32 status;

		if (t7xx_mhccif_is_a900a(t7xx_dev))
			cancel_delayed_work(&t7xx_dev->ds_unlock_work);

		if (!t7xx_pci_link_accessible(t7xx_dev))
			goto unlock_and_complete;

		reinit_completion(&t7xx_dev->sleep_lock_acquire);
		t7xx_dev_set_sleep_capability(t7xx_dev, false);

		status = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_RESOURCE_STATUS);
		if (!t7xx_pci_check_mmio_u32(t7xx_dev, status) ||
		    (t7xx_mhccif_is_a900a(t7xx_dev) ? ((status & msk) == msk) : (status & msk)))
			goto unlock_and_complete;

		if (t7xx_mhccif_is_a900a(t7xx_dev)) {
			iowrite32(M9XX_PCIE_SW_TRIG_PM_LOCK_BIT,
				  IREG_BASE(t7xx_dev) + M9XX_PCIE_RC2EP_SW_TRIG_INTR_SET);
			ioread32(IREG_BASE(t7xx_dev) + M9XX_PCIE_RC2EP_SW_TRIG_INTR_STAT);
			atomic_inc(&t7xx_dev->pm_sw_lock_tx);
		} else {
			t7xx_mhccif_h2d_swint_trigger(t7xx_dev, H2D_CH_DS_LOCK);
		}
	}
	spin_unlock_irqrestore(&t7xx_dev->md_pm_lock, flags);
	return;

unlock_and_complete:
	spin_unlock_irqrestore(&t7xx_dev->md_pm_lock, flags);
	complete_all(&t7xx_dev->sleep_lock_acquire);
}

/**
 * t7xx_pci_enable_sleep() - Enable deep sleep capability.
 * @t7xx_dev: MTK device.
 *
 * After enabling deep sleep, device can enter into deep sleep state.
 */
void t7xx_pci_enable_sleep(struct t7xx_pci_dev *t7xx_dev)
{
	unsigned long flags;

	spin_lock_irqsave(&t7xx_dev->md_pm_lock, flags);
	if (WARN_ON_ONCE(!t7xx_dev->sleep_disable_count))
		goto unlock;
	t7xx_dev->sleep_disable_count--;
	if (atomic_read(&t7xx_dev->md_pm_state) < MTK_PM_RESUMED)
		goto unlock;

	if (t7xx_dev->sleep_disable_count == 0) {
		if (t7xx_mhccif_is_a900a(t7xx_dev))
			mod_delayed_work(system_wq, &t7xx_dev->ds_unlock_work,
					 msecs_to_jiffies(T7XX_A900A_DS_UNLOCK_DELAY_MS));
		else
			t7xx_dev_set_sleep_capability(t7xx_dev, true);
	}

unlock:
	spin_unlock_irqrestore(&t7xx_dev->md_pm_lock, flags);
}

static int t7xx_send_pm_request(struct t7xx_pci_dev *t7xx_dev, u32 request)
{
	unsigned long wait_ret;

	reinit_completion(&t7xx_dev->pm_sr_ack);
	t7xx_mhccif_h2d_swint_trigger(t7xx_dev, request);
	wait_ret = wait_for_completion_timeout(&t7xx_dev->pm_sr_ack,
					       msecs_to_jiffies(PM_ACK_TIMEOUT_MS));
	if (!wait_ret)
		return -ETIMEDOUT;

	return 0;
}

static int __t7xx_pci_pm_suspend(struct pci_dev *pdev)
{
	enum t7xx_pm_id entity_id = PM_ENTITY_ID_INVALID;
	struct t7xx_pci_dev *t7xx_dev;
	struct md_pm_entity *entity;
	int ret;

	t7xx_dev = pci_get_drvdata(pdev);
	if (!t7xx_dev->md)
		return -EBUSY;

	if (atomic_read(&t7xx_dev->md_pm_state) <= MTK_PM_INIT ||
	    READ_ONCE(t7xx_dev->mode) != T7XX_READY) {
		dev_warn_ratelimited(&pdev->dev,
				     "[PM] Skipping suspend, modem in state pm=%d mode=%d\n",
				     atomic_read(&t7xx_dev->md_pm_state),
				     READ_ONCE(t7xx_dev->mode));
		return -EBUSY;
	}

	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, false);
	ret = t7xx_wait_pm_config(t7xx_dev);
	if (ret) {
		t7xx_pcie_aspm_l1_ctrl(t7xx_dev, true);
		return ret;
	}

	atomic_set(&t7xx_dev->md_pm_state, MTK_PM_SUSPENDED);
	t7xx_mode_update(t7xx_dev, T7XX_RESET);
	t7xx_pcie_mac_clear_int(t7xx_dev, SAP_RGU_INT);
	t7xx_dev->rgu_pci_irq_en = false;

	list_for_each_entry(entity, &t7xx_dev->md_pm_entities, entity) {
		if (!entity->suspend)
			continue;

		ret = entity->suspend(t7xx_dev, entity->entity_param);
		if (ret) {
			entity_id = entity->id;
			dev_err(&pdev->dev, "[PM] Suspend error: %d, id: %d\n", ret, entity_id);
			goto abort_suspend;
		}
	}

	ret = t7xx_send_pm_request(t7xx_dev, H2D_CH_SUSPEND_REQ);
	if (ret) {
		dev_err(&pdev->dev, "[PM] MD suspend error: %d\n", ret);
		goto abort_suspend;
	}

	/* Delay to prevent SAP suspend timeout */
	msleep(50);

	ret = t7xx_send_pm_request(t7xx_dev, H2D_CH_SUSPEND_REQ_AP);
	if (ret) {
		t7xx_send_pm_request(t7xx_dev, H2D_CH_RESUME_REQ);
		dev_err(&pdev->dev, "[PM] SAP suspend error: %d\n", ret);
		goto abort_suspend;
	}

	list_for_each_entry(entity, &t7xx_dev->md_pm_entities, entity) {
		if (entity->suspend_late)
			entity->suspend_late(t7xx_dev, entity->entity_param);
	}

	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, true);
	return 0;

abort_suspend:
	list_for_each_entry(entity, &t7xx_dev->md_pm_entities, entity) {
		if (entity_id == entity->id)
			break;

		if (entity->resume)
			entity->resume(t7xx_dev, entity->entity_param);
	}

	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, true);
	atomic_set(&t7xx_dev->md_pm_state, MTK_PM_RESUMED);
	t7xx_mode_update(t7xx_dev, T7XX_READY);
	t7xx_pcie_mac_set_int(t7xx_dev, SAP_RGU_INT);
	return ret;
}

static void t7xx_pcie_interrupt_reinit(struct t7xx_pci_dev *t7xx_dev)
{
	u32 clr_mask = MSIX_MSK_SET_ALL;

	if (t7xx_dev->pdev->msix_enabled)
		t7xx_pcie_set_mac_msix_cfg(t7xx_dev,
					   t7xx_dev->nvec_alloc > 0 ?
					   t7xx_dev->nvec_alloc : EXT_INT_NUM);

	if (t7xx_dev->chip && t7xx_dev->chip->is_a900a)
		clr_mask |= M9XX_DPMAIF_UL_MSIX_BIT | M9XX_PCIE_SW_TRIG_PM_LOCK_BIT;

	/* Disable interrupt first and let the IPs enable them */
	iowrite32(clr_mask, IREG_BASE(t7xx_dev) + IMASK_HOST_MSIX_CLR_GRP0_0);

	/* Device disables PCIe interrupts during resume and
	 * following function will re-enable PCIe interrupts.
	 */
	t7xx_pcie_mac_interrupts_en(t7xx_dev);
	t7xx_pcie_mac_set_int(t7xx_dev, MHCCIF_INT);
}

static int t7xx_pcie_reinit(struct t7xx_pci_dev *t7xx_dev, bool is_d3)
{
	int ret;

	ret = pcim_enable_device(t7xx_dev->pdev);
	if (ret)
		return ret;

	t7xx_pci_mark_link_up(t7xx_dev);
	t7xx_pcie_mac_atr_init(t7xx_dev);
	t7xx_pcie_interrupt_reinit(t7xx_dev);

	if (is_d3) {
		t7xx_mhccif_init(t7xx_dev);
		t7xx_pci_pm_reinit(t7xx_dev);
	}

	return 0;
}

static int t7xx_send_fsm_command(struct t7xx_pci_dev *t7xx_dev, u32 event)
{
	struct t7xx_fsm_ctl *fsm_ctl = t7xx_dev->md->fsm_ctl;
	struct device *dev = &t7xx_dev->pdev->dev;
	int ret = -EINVAL;

	switch (event) {
	case FSM_CMD_STOP:
		ret = t7xx_fsm_append_cmd(fsm_ctl, FSM_CMD_STOP, FSM_CMD_FLAG_WAIT_FOR_COMPLETION);
		break;

	case FSM_CMD_START:
		t7xx_pcie_mac_clear_int(t7xx_dev, SAP_RGU_INT);
		t7xx_pcie_mac_clear_int_status(t7xx_dev, SAP_RGU_INT);
		t7xx_dev->rgu_pci_irq_en = true;
		t7xx_pcie_mac_set_int(t7xx_dev, SAP_RGU_INT);
		ret = t7xx_fsm_append_cmd(fsm_ctl, FSM_CMD_START, 0);
		break;

	default:
		break;
	}

	if (ret)
		dev_err(dev, "Failure handling FSM command %u, %d\n", event, ret);

	return ret;
}

int t7xx_pci_reprobe_early(struct t7xx_pci_dev *t7xx_dev)
{
	enum t7xx_mode mode = READ_ONCE(t7xx_dev->mode);
	int ret;

	if (mode == T7XX_FASTBOOT_DOWNLOAD &&
	    atomic_cmpxchg(&t7xx_dev->rpm_probe_ref, 1, 0) == 1)
		pm_runtime_put_noidle(&t7xx_dev->pdev->dev);

	if (mode != T7XX_FASTBOOT_DOWNLOAD && mode != T7XX_FASTBOOT_DUMP)
		t7xx_mode_update(t7xx_dev, T7XX_RESET);

	if (t7xx_dev->md && t7xx_dev->md->fsm_ctl &&
	    t7xx_fsm_get_ctl_state(t7xx_dev->md->fsm_ctl) == FSM_STATE_STOPPED)
		return 0;

	ret = t7xx_send_fsm_command(t7xx_dev, FSM_CMD_STOP);
	if (ret)
		return ret;

	return 0;
}

int t7xx_pci_reprobe(struct t7xx_pci_dev *t7xx_dev, bool boot)
{
	int ret;

	ret = t7xx_pcie_reinit(t7xx_dev, boot);
	if (ret)
		return ret;

	t7xx_clear_rgu_irq(t7xx_dev);
	return t7xx_send_fsm_command(t7xx_dev, FSM_CMD_START);
}

static int __t7xx_pci_pm_resume(struct pci_dev *pdev, bool state_check)
{
	struct t7xx_pci_dev *t7xx_dev;
	struct md_pm_entity *entity;
	u32 prev_state;
	int ret = 0;

	t7xx_dev = pci_get_drvdata(pdev);
	if (!t7xx_dev->md)
		return 0;

	if (atomic_read(&t7xx_dev->md_pm_state) <= MTK_PM_INIT) {
		t7xx_pcie_aspm_l1_ctrl(t7xx_dev, true);
		return 0;
	}

	t7xx_pcie_mac_interrupts_en(t7xx_dev);
	prev_state = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_PM_RESUME_STATE);

	if (state_check) {
		/* For D3/L3 resume, the device could boot so quickly that the
		 * initial value of the dummy register might be overwritten.
		 * Identify new boots if the ATR source address register is not initialized.
		 */
		u32 atr_off = t7xx_dev->chip ?
			      ATR_TABLE_OFFSET * t7xx_dev->chip->reg_atr_table : 0;
		u32 atr_reg_val = ioread32(IREG_BASE(t7xx_dev) +
					   ATR_PCIE_WIN0_T0_ATR_PARAM_SRC_ADDR +
					   atr_off);
		if (prev_state == PM_RESUME_REG_STATE_L3 ||
		    (prev_state == PM_RESUME_REG_STATE_INIT &&
		     atr_reg_val == ATR_SRC_ADDR_INVALID)) {
			ret = t7xx_pci_reprobe_early(t7xx_dev);
			if (ret)
				return ret;

			return t7xx_pci_reprobe(t7xx_dev, true);
		}

		if (prev_state == PM_RESUME_REG_STATE_EXP ||
		    prev_state == PM_RESUME_REG_STATE_L2_EXP) {
			if (prev_state == PM_RESUME_REG_STATE_L2_EXP) {
				ret = t7xx_pcie_reinit(t7xx_dev, false);
				if (ret)
					return ret;
			}

			atomic_set(&t7xx_dev->md_pm_state, MTK_PM_SUSPENDED);
			t7xx_dev->rgu_pci_irq_en = true;
			t7xx_pcie_mac_set_int(t7xx_dev, SAP_RGU_INT);

			t7xx_mhccif_mask_clr(t7xx_dev,
					     t7xx_mhccif_d2h_ex_mask(t7xx_dev) |
					     t7xx_mhccif_d2h_port_enum_bit(t7xx_dev));

			return ret;
		}

		if (prev_state == PM_RESUME_REG_STATE_L2) {
			ret = t7xx_pcie_reinit(t7xx_dev, false);
			if (ret)
				return ret;

		} else if (prev_state != PM_RESUME_REG_STATE_L1 &&
			   prev_state != PM_RESUME_REG_STATE_INIT) {
			ret = t7xx_send_fsm_command(t7xx_dev, FSM_CMD_STOP);
			if (ret)
				return ret;

			t7xx_clear_rgu_irq(t7xx_dev);
			atomic_set(&t7xx_dev->md_pm_state, MTK_PM_SUSPENDED);
			return 0;
		}
	}

	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, false);
	t7xx_wait_pm_config(t7xx_dev);

	list_for_each_entry(entity, &t7xx_dev->md_pm_entities, entity) {
		if (entity->resume_early)
			entity->resume_early(t7xx_dev, entity->entity_param);
	}

	ret = t7xx_send_pm_request(t7xx_dev, H2D_CH_RESUME_REQ);
	if (ret)
		dev_err(&pdev->dev, "[PM] MD resume error: %d\n", ret);

	ret = t7xx_send_pm_request(t7xx_dev, H2D_CH_RESUME_REQ_AP);
	if (ret)
		dev_err(&pdev->dev, "[PM] SAP resume error: %d\n", ret);

	list_for_each_entry(entity, &t7xx_dev->md_pm_entities, entity) {
		if (entity->resume) {
			ret = entity->resume(t7xx_dev, entity->entity_param);
			if (ret)
				dev_err(&pdev->dev, "[PM] Resume entry ID: %d error: %d\n",
					entity->id, ret);
		}
	}

	t7xx_dev->rgu_pci_irq_en = true;
	t7xx_pcie_mac_set_int(t7xx_dev, SAP_RGU_INT);
	t7xx_a900a_enable_pm_lock_irq(t7xx_dev);
	t7xx_pcie_aspm_l1_ctrl(t7xx_dev, true);
	pm_runtime_mark_last_busy(&pdev->dev);
	atomic_set(&t7xx_dev->md_pm_state, MTK_PM_RESUMED);
	if (READ_ONCE(t7xx_dev->mode) == T7XX_RESET)
		t7xx_mode_update(t7xx_dev, T7XX_READY);

	return ret;
}

static int t7xx_pci_pm_resume_noirq(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct t7xx_pci_dev *t7xx_dev;

	t7xx_dev = pci_get_drvdata(pdev);
	t7xx_pcie_mac_interrupts_dis(t7xx_dev);

	return 0;
}

static void t7xx_pci_shutdown(struct pci_dev *pdev)
{
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);

	if (!t7xx_dev || !t7xx_dev->md) {
		if (t7xx_dev)
			t7xx_pcie_mac_interrupts_dis(t7xx_dev);
		return;
	}

	__t7xx_pci_pm_suspend(pdev);
}

static int t7xx_pci_pm_prepare(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct t7xx_pci_dev *t7xx_dev;

	t7xx_dev = pci_get_drvdata(pdev);
	if (!t7xx_dev->md)
		return -EBUSY;

	if (!wait_for_completion_timeout(&t7xx_dev->init_done, T7XX_INIT_TIMEOUT * HZ)) {
		dev_warn(dev, "Not ready for system sleep.\n");
		return -ETIMEDOUT;
	}

	return 0;
}

static int t7xx_pci_pm_suspend(struct device *dev)
{
	return __t7xx_pci_pm_suspend(to_pci_dev(dev));
}

static int t7xx_pci_pm_resume(struct device *dev)
{
	return __t7xx_pci_pm_resume(to_pci_dev(dev), true);
}

static int t7xx_pci_pm_thaw(struct device *dev)
{
	return __t7xx_pci_pm_resume(to_pci_dev(dev), false);
}

static int t7xx_pci_pm_runtime_suspend(struct device *dev)
{
	struct pci_dev *pdev = to_pci_dev(dev);
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);
	unsigned long flags;
	bool busy;
	int ret;

	if (t7xx_dev && t7xx_mhccif_is_a900a(t7xx_dev)) {
		spin_lock_irqsave(&t7xx_dev->md_pm_lock, flags);
		busy = t7xx_dev->sleep_disable_count > 0 ||
		       delayed_work_pending(&t7xx_dev->ds_unlock_work);
		spin_unlock_irqrestore(&t7xx_dev->md_pm_lock, flags);
		if (busy)
			return -EBUSY;
	}

	ret = __t7xx_pci_pm_suspend(pdev);
	/* Keep Linux runtime PM out of 'error' state on transient modem timeouts */
	if (ret && t7xx_dev && t7xx_mhccif_is_a900a(t7xx_dev))
		return -EBUSY;

	return ret;
}

static int t7xx_pci_pm_runtime_resume(struct device *dev)
{
	return __t7xx_pci_pm_resume(to_pci_dev(dev), true);
}

static const struct dev_pm_ops t7xx_pci_pm_ops = {
	.prepare = t7xx_pci_pm_prepare,
	.suspend = t7xx_pci_pm_suspend,
	.resume = t7xx_pci_pm_resume,
	.resume_noirq = t7xx_pci_pm_resume_noirq,
	.freeze = t7xx_pci_pm_suspend,
	.thaw = t7xx_pci_pm_thaw,
	.poweroff = t7xx_pci_pm_suspend,
	.restore = t7xx_pci_pm_resume,
	.restore_noirq = t7xx_pci_pm_resume_noirq,
	.runtime_suspend = t7xx_pci_pm_runtime_suspend,
	.runtime_resume = t7xx_pci_pm_runtime_resume
};

static bool t7xx_a900a_handle_pm_lock_irq(struct t7xx_pci_dev *t7xx_dev, u32 istat)
{
	if (!(istat & M9XX_PCIE_SW_TRIG_PM_LOCK_BIT))
		return false;

	iowrite32(M9XX_PCIE_SW_TRIG_PM_LOCK_BIT,
		  IREG_BASE(t7xx_dev) + M9XX_PCIE_SW_TRIG_INTR_CLR);
	t7xx_pcie_mac_clear_raw_int_status(t7xx_dev, M9XX_PCIE_SW_TRIG_PM_LOCK_BIT);
	atomic_inc(&t7xx_dev->pm_sw_lock_ack);
	complete_all(&t7xx_dev->sleep_lock_acquire);
	t7xx_pcie_mac_set_raw_int(t7xx_dev, M9XX_PCIE_SW_TRIG_PM_LOCK_BIT);
	return true;
}

static irqreturn_t t7xx_vec_isr_handler(int irq, void *data)
{
	struct t7xx_irq_vec *vec = data;
	struct t7xx_pci_dev *t7xx_dev = vec->t7xx_dev;
	u8 idx = vec->idx;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return IRQ_HANDLED;

	atomic_inc(&t7xx_dev->irq_counts[idx]);
	if (idx == DPMAIF_INT && t7xx_dev->chip && t7xx_dev->chip->is_a900a) {
		u32 istat = ioread32(IREG_BASE(t7xx_dev) + MSIX_ISTAT_HST_GRP0_0);

		if (!t7xx_pci_check_mmio_u32(t7xx_dev, istat))
			return IRQ_HANDLED;

		if (t7xx_a900a_handle_pm_lock_irq(t7xx_dev, istat) &&
		    !(istat & BIT(EXT_INT_START + DPMAIF_INT)))
			return IRQ_HANDLED;
	}
	if (!t7xx_dev->intr_handler[idx]) {
		u32 istat = ioread32(IREG_BASE(t7xx_dev) +
				     MSIX_ISTAT_HST_GRP0_0);

		if (!t7xx_pci_check_mmio_u32(t7xx_dev, istat))
			return IRQ_HANDLED;

		atomic_inc(&t7xx_dev->spurious_shared_irqs);
		if (t7xx_dev->chip && t7xx_dev->chip->is_a900a) {
			u32 vec_mask = istat & (0x01010101U << idx);

			dev_warn_ratelimited(&t7xx_dev->pdev->dev,
					     "a900a: unhandled MSI-X vector %u (msix_istat=0x%08x)\n",
					     idx, istat);
			if (vec_mask) {
				t7xx_pcie_mac_clear_raw_int_status(t7xx_dev, vec_mask);
				return IRQ_HANDLED;
			}
		}
		t7xx_pcie_mac_clear_int_status(t7xx_dev, idx);
		return IRQ_HANDLED;
	}

	return t7xx_dev->intr_handler[idx](irq, t7xx_dev->callback_param[idx]);
}

static irqreturn_t t7xx_vec_isr_thread(int irq, void *data)
{
	struct t7xx_irq_vec *vec = data;
	struct t7xx_pci_dev *t7xx_dev = vec->t7xx_dev;
	u8 idx = vec->idx;

	if (!t7xx_dev->intr_thread[idx])
		return IRQ_HANDLED;

	return t7xx_dev->intr_thread[idx](irq, t7xx_dev->callback_param[idx]);
}

static irqreturn_t t7xx_shared_isr_handler(int irq, void *data)
{
	struct t7xx_pci_dev *t7xx_dev = data;
	bool wake_thread = false;
	bool handled = false;
	u32 istat;
	int i;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return IRQ_NONE;

	istat = ioread32(IREG_BASE(t7xx_dev) + MSIX_ISTAT_HST_GRP0_0);
	if (!t7xx_pci_check_mmio_u32(t7xx_dev, istat))
		return IRQ_NONE;
	if (t7xx_dev->chip && t7xx_dev->chip->is_a900a &&
	    t7xx_a900a_handle_pm_lock_irq(t7xx_dev, istat))
		handled = true;
	for (i = 0; i < EXT_INT_NUM; i++) {
		u32 mask = BIT(EXT_INT_START + i);
		irqreturn_t ret;

		if (!t7xx_dev->intr_handler[i])
			continue;

		if (i == CLDMA3_INT && t7xx_dev->chip && t7xx_dev->chip->is_a900a)
			mask |= M9XX_DPMAIF_UL_MSIX_BIT;

		if (!(istat & mask))
			continue;

		atomic_inc(&t7xx_dev->irq_counts[i]);
		ret = t7xx_dev->intr_handler[i](irq, t7xx_dev->callback_param[i]);
		if (ret == IRQ_WAKE_THREAD && t7xx_dev->intr_thread[i]) {
			set_bit(i, &t7xx_dev->shared_wake_mask);
			wake_thread = true;
		}
		handled = true;
	}

	/*
	 * In single-vector MSI-X/MSI/INTx mode on A900A, check AP CLDMA
	 * (CLDMA2_INT or CLDMA0_INT) and MHCCIF if MSIX_ISTAT_HST_GRP0_0
	 * had no status bits latched yet.
	 */
	if (!handled && t7xx_dev->chip && t7xx_dev->chip->is_a900a) {
		static const enum t7xx_int ap_cldma_ints[] = {
			CLDMA2_INT,
			CLDMA0_INT,
		};
		int c;

		atomic_inc(&t7xx_dev->spurious_shared_irqs);
		for (c = 0; c < ARRAY_SIZE(ap_cldma_ints); c++) {
			enum t7xx_int cid = ap_cldma_ints[c];

			if (!t7xx_dev->intr_handler[cid])
				continue;

			atomic_inc(&t7xx_dev->irq_counts[cid]);
			t7xx_dev->intr_handler[cid](irq,
				t7xx_dev->callback_param[cid]);
			handled = true;
		}
		if (t7xx_dev->intr_handler[MHCCIF_INT] &&
		    t7xx_mhccif_read_sw_int_sts(t7xx_dev)) {
			irqreturn_t mret;

			atomic_inc(&t7xx_dev->irq_counts[MHCCIF_INT]);
			mret = t7xx_dev->intr_handler[MHCCIF_INT](irq,
					t7xx_dev->callback_param[MHCCIF_INT]);
			if (mret == IRQ_WAKE_THREAD &&
			    t7xx_dev->intr_thread[MHCCIF_INT]) {
				set_bit(MHCCIF_INT, &t7xx_dev->shared_wake_mask);
				wake_thread = true;
			}
			handled = true;
		}
	}

	if (wake_thread)
		return IRQ_WAKE_THREAD;

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static irqreturn_t t7xx_shared_isr_thread(int irq, void *data)
{
	struct t7xx_pci_dev *t7xx_dev = data;
	int i;

	for (i = 0; i < EXT_INT_NUM; i++) {
		if (!test_and_clear_bit(i, &t7xx_dev->shared_wake_mask))
			continue;

		if (t7xx_dev->intr_thread[i])
			t7xx_dev->intr_thread[i](irq, t7xx_dev->callback_param[i]);
	}

	return IRQ_HANDLED;
}

static int t7xx_request_irq(struct pci_dev *pdev)
{
	struct t7xx_pci_dev *t7xx_dev;
	int ret = 0, i;

	t7xx_dev = pci_get_drvdata(pdev);

	if (t7xx_dev->nvec_alloc == 1) {
		unsigned long irq_flags = pdev->msi_enabled ? 0 : IRQF_SHARED;

		t7xx_dev->shared_wake_mask = 0;
		ret = request_threaded_irq(pci_irq_vector(pdev, 0),
					   t7xx_shared_isr_handler,
					   t7xx_shared_isr_thread,
					   irq_flags,
					   dev_driver_string(&pdev->dev),
					   t7xx_dev);
		if (ret)
			dev_err(&pdev->dev, "Failed to request shared IRQ (%s): %d\n",
				t7xx_dev->irq_mode_used ? t7xx_dev->irq_mode_used : "single",
				ret);
		return ret;
	}

	for (i = 0; i < EXT_INT_NUM; i++) {
		const char *irq_descr;
		int irq_vec;

		/*
		 * Request all EXT_INT_NUM MSI-X vectors even when intr_handler[i]
		 * is initially NULL: PCI MSI-X keeps unrequested table entries
		 * masked at the endpoint, silently suppressing shifted vectors.
		 */
		if (!t7xx_dev->intr_handler[i] &&
		    !(t7xx_dev->chip && t7xx_dev->chip->is_a900a))
			continue;

		t7xx_dev->irq_vecs[i].t7xx_dev = t7xx_dev;
		t7xx_dev->irq_vecs[i].idx = i;

		irq_descr = devm_kasprintf(&pdev->dev, GFP_KERNEL, "%s_%d",
					   dev_driver_string(&pdev->dev), i);
		if (!irq_descr) {
			ret = -ENOMEM;
			break;
		}

		irq_vec = pci_irq_vector(pdev, i);
		ret = request_threaded_irq(irq_vec, t7xx_vec_isr_handler,
					   t7xx_dev->intr_thread[i] ? t7xx_vec_isr_thread : NULL,
					   0, irq_descr, &t7xx_dev->irq_vecs[i]);
		if (ret) {
			dev_err(&pdev->dev, "Failed to request IRQ: %d\n", ret);
			break;
		}
	}

	if (ret) {
		while (i--) {
			if (!t7xx_dev->intr_handler[i] &&
			    !(t7xx_dev->chip && t7xx_dev->chip->is_a900a))
				continue;

			free_irq(pci_irq_vector(pdev, i), &t7xx_dev->irq_vecs[i]);
		}
	}

	return ret;
}

static void t7xx_free_irqs(struct t7xx_pci_dev *t7xx_dev)
{
	struct pci_dev *pdev = t7xx_dev->pdev;
	int i;

	if (t7xx_dev->nvec_alloc == 1) {
		free_irq(pci_irq_vector(pdev, 0), t7xx_dev);
	} else if (t7xx_dev->nvec_alloc > 0) {
		for (i = 0; i < EXT_INT_NUM; i++) {
			if (!t7xx_dev->intr_handler[i] &&
			    !(t7xx_dev->chip && t7xx_dev->chip->is_a900a))
				continue;

			free_irq(pci_irq_vector(pdev, i), &t7xx_dev->irq_vecs[i]);
		}
	}

	pci_free_irq_vectors(pdev);
	t7xx_dev->nvec_alloc = 0;
}

static int t7xx_alloc_irq_mode(struct t7xx_pci_dev *t7xx_dev, const char *mode)
{
	struct pci_dev *pdev = t7xx_dev->pdev;
	int ret;

	if (strcmp(mode, "msix") == 0) {
		if (!pdev->msix_cap)
			return -EINVAL;
		ret = pci_alloc_irq_vectors(pdev, EXT_INT_NUM, EXT_INT_NUM,
					    PCI_IRQ_MSIX);
		if (ret > 0) {
			t7xx_dev->nvec_alloc = ret;
			t7xx_dev->irq_mode_used = "msix";
		}
		return ret;
	}

	if (strcmp(mode, "msix1") == 0) {
		if (!pdev->msix_cap)
			return -EINVAL;
		ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSIX);
		if (ret > 0) {
			t7xx_dev->nvec_alloc = ret;
			t7xx_dev->irq_mode_used = "msix1";
		}
		return ret;
	}

	if (strcmp(mode, "msi") == 0) {
		if (!pdev->msi_cap)
			return -EINVAL;
		ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_MSI);
		if (ret > 0) {
			t7xx_dev->nvec_alloc = ret;
			t7xx_dev->irq_mode_used = "msi";
		}
		return ret;
	}

	if (strcmp(mode, "intx") == 0) {
		ret = pci_alloc_irq_vectors(pdev, 1, 1, PCI_IRQ_INTX);
		if (ret > 0) {
			t7xx_dev->nvec_alloc = ret;
			t7xx_dev->irq_mode_used = "intx";
		}
		return ret;
	}

	return -EINVAL;
}

static int t7xx_setup_irq(struct t7xx_pci_dev *t7xx_dev)
{
	struct pci_dev *pdev = t7xx_dev->pdev;
	const char *req_mode = "msix";
	int ret;

	if (t7xx_dev->chip && t7xx_dev->chip->is_a900a)
		req_mode = a900a_irq_mode ? a900a_irq_mode : "msix";

	if (strcmp(req_mode, "auto") == 0) {
		static const char * const try_modes[] = {
			"msix", "msix1", "msi", "intx",
		};
		int m;

		ret = -EINVAL;
		for (m = 0; m < ARRAY_SIZE(try_modes); m++) {
			ret = t7xx_alloc_irq_mode(t7xx_dev, try_modes[m]);
			if (ret > 0)
				break;
			dev_info(&pdev->dev, "a900a irq mode %s unavailable (%d)\n",
				 try_modes[m], ret);
		}
	} else {
		if (strcmp(req_mode, "msix") != 0 &&
		    strcmp(req_mode, "msix1") != 0 &&
		    strcmp(req_mode, "msi") != 0 &&
		    strcmp(req_mode, "intx") != 0) {
			dev_warn(&pdev->dev,
				 "unknown a900a_irq_mode '%s', falling back to msix\n",
				 req_mode);
			req_mode = "msix";
		}
		ret = t7xx_alloc_irq_mode(t7xx_dev, req_mode);
	}

	if (ret < 0) {
		dev_err(&pdev->dev, "Failed to allocate IRQ vectors (%s): %d\n",
			req_mode, ret);
		return ret;
	}

	ret = t7xx_request_irq(pdev);
	if (ret) {
		pci_free_irq_vectors(pdev);
		t7xx_dev->nvec_alloc = 0;
		return ret;
	}

	if (pdev->msix_enabled)
		t7xx_pcie_set_mac_msix_cfg(t7xx_dev, t7xx_dev->nvec_alloc);

	if (t7xx_dev->chip && t7xx_dev->chip->is_a900a)
		dev_info(&pdev->dev,
			 "a900a irq init: mode=%s nvec=%d msix_cap=%u msi_cap=%u brom_poll=%d auto_fallback=%d\n",
			 t7xx_dev->irq_mode_used, t7xx_dev->nvec_alloc,
			 pdev->msix_cap, pdev->msi_cap,
			 t7xx_a900a_brom_poll_enabled(),
			 t7xx_a900a_auto_fallback_enabled());

	return 0;
}

static int t7xx_interrupt_init(struct t7xx_pci_dev *t7xx_dev)
{
	int ret, i;

	ret = t7xx_setup_irq(t7xx_dev);
	if (ret)
		return ret;

	/* IPs enable interrupts when ready */
	for (i = 0; i < EXT_INT_NUM; i++) {
		if (t7xx_dev->chip && t7xx_dev->chip->is_a900a &&
		    (i == DPMAIF_INT || i == DPMAIF2_INT || i == CLDMA3_INT))
			continue;

		t7xx_pcie_mac_set_int(t7xx_dev, i);
	}

	return 0;
}

static void t7xx_pci_infracfg_ao_calc(struct t7xx_pci_dev *t7xx_dev)
{
	t7xx_dev->base_addr.infracfg_ao_base = t7xx_dev->base_addr.pcie_ext_reg_base +
					      INFRACFG_AO_DEV_CHIP -
					      t7xx_dev->base_addr.pcie_dev_reg_trsl_addr;
}

static const struct t7xx_chip_cfg t7xx_chip_t700 = {
	.is_a900a = false,
	.reg_atr_table = 0,
	.mhccif_rc_dev_base = MHCCIF_RC_DEV_BASE,
	.istat_hst_ctrl_reg = ISTAT_HST_CTRL,
};

static const struct t7xx_chip_cfg t7xx_chip_a900a = {
	.is_a900a = true,
	.reg_atr_table = M9XX_ATR_REG_TABLE_NUM,
	.mhccif_rc_dev_base = MHCCIF_RC_DEV_BASE_M9XX,
	.istat_hst_ctrl_reg = ISTAT_HST_CTRL_M9XX,
};

static int t7xx_a900a_stage3_probe(struct t7xx_pci_dev *t7xx_dev)
{
	struct pci_dev *pdev = t7xx_dev->pdev;
	u32 atr_off, dev_sts, res_sts, pm_sts, mhccif_sts, mhccif_mask;
	u64 atr_src, atr_trsl;
	void __iomem *iomem;

	if (pci_resource_len(pdev, 4) > 0) {
		iomem = pcim_iomap_region(pdev, 4, DRIVER_NAME);
		if (!IS_ERR(iomem))
			t7xx_dev->base_addr.bar4_base = iomem;
		else
			dev_warn(&pdev->dev,
				 "a900a BAR4 iomap skipped: %ld\n",
				 PTR_ERR(iomem));
	}

	atr_off = ATR_TABLE_OFFSET * t7xx_dev->chip->reg_atr_table;
	atr_src = ioread64_lo_hi(IREG_BASE(t7xx_dev) +
				 ATR_PCIE_WIN0_T0_ATR_PARAM_SRC_ADDR + atr_off);
	atr_trsl = ioread64_lo_hi(IREG_BASE(t7xx_dev) +
				  ATR_PCIE_WIN0_T0_TRSL_ADDR + atr_off);
	dev_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_DEV_STATUS);
	res_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_RESOURCE_STATUS);
	pm_sts = ioread32(IREG_BASE(t7xx_dev) + T7XX_PCIE_PM_RESUME_STATE);
	mhccif_sts = t7xx_mhccif_read_sw_int_sts(t7xx_dev);
	mhccif_mask = t7xx_mhccif_mask_get(t7xx_dev);

	dev_info(&pdev->dev,
		 "a900a stage3 probe: bus_bar2=0x%llx atr_win0_t1=0x%llx->0x%llx dev_sts=0x%08x(stage=%u) pm=0x%08x res=0x%08x mhccif_sts=0x%08x mask=0x%08x aer=%d\n",
		 (u64)pci_bus_address(pdev, 2), atr_src, atr_trsl, dev_sts,
		 (u32)FIELD_GET(MISC_STAGE_MASK, dev_sts), pm_sts, res_sts,
		 mhccif_sts, mhccif_mask, atomic_read(&t7xx_dev->aer_errors));

	return 0;
}

static pci_ers_result_t t7xx_pci_error_detected(struct pci_dev *pdev,
						pci_channel_state_t state)
{
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);

	if (t7xx_dev) {
		atomic_inc(&t7xx_dev->aer_errors);
		if (state != pci_channel_io_normal)
			t7xx_pci_mark_link_down(t7xx_dev);
		if (t7xx_dev->md)
			t7xx_pci_pm_exp_detected(t7xx_dev);
	}

	dev_warn(&pdev->dev, "PCIe AER error detected (state=%d)\n", state);

	if (state == pci_channel_io_perm_failure)
		return PCI_ERS_RESULT_DISCONNECT;

	pci_aer_clear_nonfatal_status(pdev);

	if (state == pci_channel_io_frozen)
		return PCI_ERS_RESULT_NEED_RESET;

	return PCI_ERS_RESULT_RECOVERED;
}

static pci_ers_result_t t7xx_pci_slot_reset(struct pci_dev *pdev)
{
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);

	if (pci_enable_device(pdev)) {
		dev_err(&pdev->dev, "Cannot re-enable PCI device after reset\n");
		return PCI_ERS_RESULT_DISCONNECT;
	}

	pci_set_master(pdev);
	if (t7xx_dev) {
		t7xx_pci_mark_link_up(t7xx_dev);
		t7xx_pcie_mac_atr_init(t7xx_dev);
	}

	return PCI_ERS_RESULT_RECOVERED;
}

static void t7xx_pci_error_resume(struct pci_dev *pdev)
{
	struct t7xx_pci_dev *t7xx_dev = pci_get_drvdata(pdev);

	pci_aer_clear_nonfatal_status(pdev);
	if (t7xx_dev && t7xx_dev->chip && t7xx_dev->chip->is_a900a)
		t7xx_pcie_mac_set_int(t7xx_dev, MHCCIF_INT);
}

static const struct pci_error_handlers t7xx_pci_err_handler = {
	.error_detected = t7xx_pci_error_detected,
	.slot_reset = t7xx_pci_slot_reset,
	.resume = t7xx_pci_error_resume,
};

static int t7xx_pci_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct t7xx_pci_dev *t7xx_dev;
	void __iomem *iomem;
	int ret;

	t7xx_dev = devm_kzalloc(&pdev->dev, sizeof(*t7xx_dev), GFP_KERNEL);
	if (!t7xx_dev)
		return -ENOMEM;

	pci_set_drvdata(pdev, t7xx_dev);
	t7xx_dev->pdev = pdev;
	t7xx_dev->chip = id->driver_data ?
			 (const struct t7xx_chip_cfg *)id->driver_data :
			 &t7xx_chip_t700;
	atomic_set(&t7xx_dev->aer_errors, 0);
	atomic_set(&t7xx_dev->link_down, 0);
	atomic_set(&t7xx_dev->atr_write_retries, 0);
	atomic_set(&t7xx_dev->atr_write_failures, 0);
	atomic_set(&t7xx_dev->link_down_mmio_skips, 0);
	atomic_set(&t7xx_dev->mdrfs_rx_nonzero_ex_msg, 0);
	atomic_set(&t7xx_dev->mdrfs_rx_slot_mask, 0);
	atomic_set(&t7xx_dev->mdrfs_rx_interleaved_slots, 0);
	atomic_set(&t7xx_dev->mdrfs_tx_nonzero_ex_msg, 0);
	atomic_set(&t7xx_dev->mdrfs_rx_bad_slot, 0);
	atomic_set(&t7xx_dev->mdrfs_tx_meta_underflow, 0);

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	pci_set_master(pdev);

	iomem = pcim_iomap_region(pdev, T7XX_PCI_IREG_BASE, DRIVER_NAME);
	ret = PTR_ERR_OR_ZERO(iomem);
	if (ret) {
		dev_err(&pdev->dev, "Could not request IREG BAR: %d\n", ret);
		return -ENOMEM;
	}
	IREG_BASE(t7xx_dev) = iomem;

	iomem = pcim_iomap_region(pdev, T7XX_PCI_EREG_BASE, DRIVER_NAME);
	ret = PTR_ERR_OR_ZERO(iomem);
	if (ret) {
		dev_err(&pdev->dev, "Could not request EREG BAR: %d\n", ret);
		return -ENOMEM;
	}
	t7xx_dev->base_addr.pcie_ext_reg_base = iomem;

	ret = dma_set_mask(&pdev->dev, DMA_BIT_MASK(64));
	if (ret) {
		dev_err(&pdev->dev, "Could not set PCI DMA mask: %d\n", ret);
		return ret;
	}

	ret = dma_set_coherent_mask(&pdev->dev, DMA_BIT_MASK(64));
	if (ret) {
		dev_err(&pdev->dev, "Could not set consistent PCI DMA mask: %d\n", ret);
		return ret;
	}

	ret = t7xx_pci_pm_init(t7xx_dev);
	if (ret)
		return ret;

	t7xx_pcie_mac_atr_init(t7xx_dev);
	t7xx_pci_infracfg_ao_calc(t7xx_dev);
	t7xx_mhccif_init(t7xx_dev);

	if (t7xx_dev->chip->is_a900a) {
		ret = t7xx_a900a_stage3_probe(t7xx_dev);
		if (ret)
			goto err_pm_exit;

		ret = t7xx_a900a_fw_init(t7xx_dev);
		if (ret)
			goto err_pm_exit;
	}

	ret = t7xx_md_init(t7xx_dev);
	if (ret)
		goto err_fw_exit;

	t7xx_pcie_mac_interrupts_dis(t7xx_dev);

	ret = sysfs_create_group(&t7xx_dev->pdev->dev.kobj,
				 &t7xx_attribute_group);
	if (ret)
		goto err_md_exit;

	ret = t7xx_interrupt_init(t7xx_dev);
	if (ret)
		goto err_remove_group;

	t7xx_pcie_mac_set_int(t7xx_dev, MHCCIF_INT);
	t7xx_pcie_mac_interrupts_en(t7xx_dev);

	/* Only now may the modem FSM (a900a BROM download) run */
	ret = t7xx_md_start(t7xx_dev);
	if (ret)
		goto err_free_irqs;

	return 0;

err_free_irqs:
	t7xx_pcie_mac_interrupts_dis(t7xx_dev);
	t7xx_free_irqs(t7xx_dev);

err_remove_group:
	sysfs_remove_group(&t7xx_dev->pdev->dev.kobj,
			   &t7xx_attribute_group);

err_md_exit:
	if (t7xx_dev->md)
		t7xx_md_exit(t7xx_dev);
err_fw_exit:
	t7xx_a900a_fw_exit(t7xx_dev);
err_pm_exit:
	cancel_delayed_work_sync(&t7xx_dev->ds_unlock_work);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	if (atomic_cmpxchg(&t7xx_dev->rpm_probe_ref, 0, 1) == 0) {
		pm_runtime_forbid(&pdev->dev);
		pm_runtime_get_noresume(&pdev->dev);
	}
	return ret;
}

static void t7xx_pci_remove(struct pci_dev *pdev)
{
	struct t7xx_pci_dev *t7xx_dev;

	t7xx_dev = pci_get_drvdata(pdev);

	pm_runtime_forbid(&pdev->dev);
	pm_runtime_dont_use_autosuspend(&pdev->dev);

	sysfs_remove_group(&t7xx_dev->pdev->dev.kobj,
			   &t7xx_attribute_group);
	t7xx_pcie_mac_interrupts_dis(t7xx_dev);
	t7xx_dev->rgu_pci_irq_en = false;
	t7xx_free_irqs(t7xx_dev);
	if (t7xx_dev->md)
		t7xx_md_exit(t7xx_dev);
	t7xx_a900a_fw_exit(t7xx_dev);
	cancel_delayed_work_sync(&t7xx_dev->ds_unlock_work);

	/* Balance the single pm_runtime_put_noidle() performed by
	 * t7xx_pci_pm_init_late() before pci_device_remove() drops the
	 * local_pci_probe() reference.
	 */
	if (atomic_cmpxchg(&t7xx_dev->rpm_probe_ref, 0, 1) == 0)
		pm_runtime_get_noresume(&pdev->dev);
}

static const struct pci_device_id t7xx_pci_table[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_MEDIATEK, 0x4d75),
	  .driver_data = (kernel_ulong_t)&t7xx_chip_t700 },
	{ PCI_DEVICE(PCI_VENDOR_ID_MEDIATEK, 0x0900),
	  .driver_data = (kernel_ulong_t)&t7xx_chip_a900a }, /* MediaTek A900A */
	{ PCI_DEVICE(0x03f0, 0x09c8),
	  .driver_data = (kernel_ulong_t)&t7xx_chip_t700 }, /* HP DRMR-H01 */
	{ PCI_DEVICE(0x14c0, 0x4d75),
	  .driver_data = (kernel_ulong_t)&t7xx_chip_t700 }, /* Dell DW5933e */
	{ }
};
MODULE_DEVICE_TABLE(pci, t7xx_pci_table);

static struct pci_driver t7xx_pci_driver = {
	.name = DRIVER_NAME,
	.id_table = t7xx_pci_table,
	.probe = t7xx_pci_probe,
	.remove = t7xx_pci_remove,
	.driver.pm = &t7xx_pci_pm_ops,
	.err_handler = &t7xx_pci_err_handler,
	.shutdown = t7xx_pci_shutdown,
};

module_pci_driver(t7xx_pci_driver);

MODULE_AUTHOR("MediaTek Inc");
MODULE_DESCRIPTION("MediaTek PCIe 5G WWAN modem T7xx driver");
MODULE_LICENSE("GPL");
