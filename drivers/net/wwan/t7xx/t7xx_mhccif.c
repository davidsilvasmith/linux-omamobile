// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021, MediaTek Inc.
 * Copyright (c) 2021-2022, Intel Corporation.
 *
 * Authors:
 *  Haijun Liu <haijun.liu@mediatek.com>
 *  Sreehari Kancharla <sreehari.kancharla@intel.com>
 *
 * Contributors:
 *  Amir Hanania <amir.hanania@intel.com>
 *  Ricardo Martinez <ricardo.martinez@linux.intel.com>
 */

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/dev_printk.h>
#include <linux/io.h>
#include <linux/irqreturn.h>
#include <linux/ktime.h>

#include "t7xx_mhccif.h"
#include "t7xx_modem_ops.h"
#include "t7xx_pci.h"
#include "t7xx_pcie_mac.h"
#include "t7xx_reg.h"

#define D2H_INT_SR_ACK		(D2H_INT_SUSPEND_ACK |		\
				 D2H_INT_RESUME_ACK |		\
				 D2H_INT_SUSPEND_ACK_AP |	\
				 D2H_INT_RESUME_ACK_AP)

static u32 t7xx_a900a_ep2rc_sw_to_hw(u32 sw)
{
	u32 hw;

	hw = ((sw << 10) & 0x18000) | ((sw & 0x1f) << 1) |
	     (((sw >> 7) & 0xf) << 19) | ((sw >> 11) & 1);
	hw |= ((sw >> 6) & 0x7fc0) | ((sw >> 4) & 0x20000);
	hw |= (((sw >> 22) & 1) << 24) | ((sw >> 23) << 30);
	return hw;
}

static u32 t7xx_a900a_ep2rc_hw_to_sw(u32 hw)
{
	u32 sw;

	sw = ((hw >> 10) & 0x60) | ((hw >> 1) & 0x1f) | ((hw >> 12) & 0x780);
	sw |= (hw & 1) << 11;
	sw |= ((hw >> 6) & 0x1ff) << 12;
	sw |= ((hw >> 17) & 1) << 21;
	sw |= (hw >> 2) & 0x400000;
	sw |= (hw >> 30) << 23;
	return sw;
}

static u32 t7xx_a900a_rc2ep_sw_to_hw(u32 sw)
{
	u32 hw;

	hw = ((sw << 11) & 0x2000) | ((sw & 0x3) << 1) |
	     (((sw >> 3) & 1) << 19) | (((sw >> 4) & 1) << 21);
	hw |= ((sw >> 2) & 0x1ff8) | ((sw >> 1) & 0x4000);
	hw |= ((sw >> 16) & 1) << 31;
	return hw;
}

static bool t7xx_is_a900a(struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_dev->chip && t7xx_dev->chip->is_a900a;
}

static void t7xx_mhccif_clear_interrupts(struct t7xx_pci_dev *t7xx_dev, u32 mask)
{
	void __iomem *mhccif_pbase = t7xx_dev->base_addr.mhccif_rc_base;
	u32 hw_mask = t7xx_is_a900a(t7xx_dev) ?
		      t7xx_a900a_ep2rc_sw_to_hw(mask) : mask;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	/* Clear level 2 interrupt */
	iowrite32(hw_mask, mhccif_pbase + REG_EP2RC_SW_INT_ACK);
	/* Ensure write is complete */
	t7xx_mhccif_read_sw_int_sts(t7xx_dev);
	/* Clear level 1 interrupt */
	t7xx_pcie_mac_clear_int_status(t7xx_dev, MHCCIF_INT);
}

static u32 t7xx_a900a_h2d_sw_bit(u32 channel)
{
	/* Match Stock D1 mtk_pm_* / mtk_pci_dev_reset_m9xx SW bit assignments */
	switch (channel) {
	case H2D_CH_EXCEPTION_ACK:
		return BIT(0);
	case H2D_CH_EXCEPTION_CLEARQ_ACK:
		return BIT(1);
	case H2D_CH_DS_LOCK:
		return BIT(5);
	case H2D_CH_SUSPEND_REQ:
		return BIT(11);
	case H2D_CH_RESUME_REQ:
		return BIT(12);
	case H2D_CH_SUSPEND_REQ_AP:
		return BIT(13);
	case H2D_CH_RESUME_REQ_AP:
		return BIT(14);
	case H2D_CH_DEVICE_RESET:
		return BIT(2);
	case H2D_CH_DRM_DISABLE_AP:
		return BIT(15);
	default:
		return BIT(channel - 1);
	}
}

static void t7xx_a900a_mac_active_ctrl(struct t7xx_pci_dev *t7xx_dev, bool disable)
{
	void __iomem *ctrl_reg = IREG_BASE(t7xx_dev) + T7XX_PCIE_MISC_CTRL;
	u32 val;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	val = ioread32(ctrl_reg);
	if (!t7xx_pci_check_mmio_u32(t7xx_dev, val))
		return;

	if (disable)
		val |= T7XX_PCIE_MISC_M9XX_MAC_ACTIVE_DIS;
	else
		val &= ~T7XX_PCIE_MISC_M9XX_MAC_ACTIVE_DIS;
	iowrite32(val, ctrl_reg);
}

static irqreturn_t t7xx_mhccif_isr_thread(int irq, void *data)
{
	struct t7xx_pci_dev *t7xx_dev = data;
	u32 raw_sts, raw_mask, sw_mask, post_raw_sts;
	int pre_q, pre_c, post_q, post_c;
	u32 int_status, val, sr_ack;
	u64 ts_ns;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return IRQ_HANDLED;

	if (t7xx_is_a900a(t7xx_dev))
		t7xx_a900a_mac_active_ctrl(t7xx_dev, true);
	if (!t7xx_pci_link_accessible(t7xx_dev))
		return IRQ_HANDLED;
	val = T7XX_L1_1_BIT(1) | T7XX_L1_2_BIT(1);
	iowrite32(val, IREG_BASE(t7xx_dev) + DISABLE_ASPM_LOWPWR);

	ts_ns = ktime_get_ns();
	raw_sts = t7xx_mhccif_read_raw_int_sts(t7xx_dev);
	if (!t7xx_pci_link_accessible(t7xx_dev))
		return IRQ_HANDLED;
	raw_mask = t7xx_mhccif_raw_mask_get(t7xx_dev);
	int_status = t7xx_is_a900a(t7xx_dev) ?
		     t7xx_a900a_ep2rc_hw_to_sw(raw_sts) : raw_sts;
	sw_mask = t7xx_is_a900a(t7xx_dev) ?
		  t7xx_a900a_ep2rc_hw_to_sw(raw_mask) : raw_mask;
	pre_q = atomic_read(&t7xx_dev->mhccif_queued_events);
	pre_c = atomic_read(&t7xx_dev->mhccif_consumed_events);

	if (!t7xx_dev->md) {
		dev_info_ratelimited(&t7xx_dev->pdev->dev,
				     "a900a stage3 mhccif irq sts=0x%08x\n",
				     int_status);
		t7xx_mhccif_clear_interrupts(t7xx_dev, int_status);
		post_raw_sts = t7xx_mhccif_read_raw_int_sts(t7xx_dev);
		dev_info_ratelimited(&t7xx_dev->pdev->dev,
				     "a900a_hs_trace mhccif_isr t_ns=%llu raw_sts=0x%08x raw_mask=0x%08x sw_sts=0x%08x sw_mask=0x%08x md=0 q_delta=0 c_delta=0 post_raw_sts=0x%08x irq_cnt=%d\n",
				     (unsigned long long)ts_ns, raw_sts, raw_mask,
				     int_status, sw_mask, post_raw_sts,
				     atomic_read(&t7xx_dev->irq_counts[MHCCIF_INT]));
		t7xx_pcie_mac_set_int(t7xx_dev, MHCCIF_INT);
		return IRQ_HANDLED;
	}

	if (int_status & t7xx_mhccif_d2h_sw_int_mask(t7xx_dev)) {
		int ret = t7xx_pci_mhccif_isr(t7xx_dev);

		if (ret)
			dev_err(&t7xx_dev->pdev->dev, "PCI MHCCIF ISR failure: %d", ret);
	}

	t7xx_mhccif_clear_interrupts(t7xx_dev, int_status);
	post_raw_sts = t7xx_mhccif_read_raw_int_sts(t7xx_dev);
	post_q = atomic_read(&t7xx_dev->mhccif_queued_events);
	post_c = atomic_read(&t7xx_dev->mhccif_consumed_events);

	dev_info_ratelimited(&t7xx_dev->pdev->dev,
			     "a900a_hs_trace mhccif_isr t_ns=%llu raw_sts=0x%08x raw_mask=0x%08x sw_sts=0x%08x sw_mask=0x%08x md=1 q_delta=%d c_delta=%d post_raw_sts=0x%08x irq_cnt=%d\n",
			     (unsigned long long)ts_ns, raw_sts, raw_mask,
			     int_status, sw_mask, post_q - pre_q, post_c - pre_c,
			     post_raw_sts,
			     atomic_read(&t7xx_dev->irq_counts[MHCCIF_INT]));

	if (int_status & t7xx_mhccif_d2h_ds_lock_ack_bit(t7xx_dev))
		complete_all(&t7xx_dev->sleep_lock_acquire);

	sr_ack = t7xx_is_a900a(t7xx_dev) ? M9XX_D2H_INT_SR_ACK : D2H_INT_SR_ACK;
	if (int_status & sr_ack)
		complete(&t7xx_dev->pm_sr_ack);

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return IRQ_HANDLED;

	if (t7xx_is_a900a(t7xx_dev))
		t7xx_a900a_mac_active_ctrl(t7xx_dev, false);
	if (t7xx_pci_link_accessible(t7xx_dev))
		iowrite32(T7XX_L1_BIT(1), IREG_BASE(t7xx_dev) + ENABLE_ASPM_LOWPWR);

	int_status = t7xx_mhccif_read_sw_int_sts(t7xx_dev);
	if (!int_status && t7xx_pci_link_accessible(t7xx_dev)) {
		if (t7xx_is_a900a(t7xx_dev))
			t7xx_a900a_mac_active_ctrl(t7xx_dev, false);
		val = T7XX_L1_1_BIT(1) | T7XX_L1_2_BIT(1);
		if (t7xx_pci_link_accessible(t7xx_dev))
			iowrite32(val, IREG_BASE(t7xx_dev) + ENABLE_ASPM_LOWPWR);
	}

	t7xx_pcie_mac_set_int(t7xx_dev, MHCCIF_INT);
	return IRQ_HANDLED;
}

u32 t7xx_mhccif_read_raw_int_sts(struct t7xx_pci_dev *t7xx_dev)
{
	u32 val;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return 0;

	val = ioread32(t7xx_dev->base_addr.mhccif_rc_base + REG_EP2RC_SW_INT_STS);
	if (!t7xx_pci_check_mmio_u32(t7xx_dev, val))
		return 0;

	return val;
}

u32 t7xx_mhccif_read_sw_int_sts(struct t7xx_pci_dev *t7xx_dev)
{
	u32 val = t7xx_mhccif_read_raw_int_sts(t7xx_dev);

	return t7xx_is_a900a(t7xx_dev) ? t7xx_a900a_ep2rc_hw_to_sw(val) : val;
}

void t7xx_mhccif_ack_sw_int(struct t7xx_pci_dev *t7xx_dev, u32 mask)
{
	u32 hw_mask = t7xx_is_a900a(t7xx_dev) ?
		      t7xx_a900a_ep2rc_sw_to_hw(mask) : mask;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	iowrite32(hw_mask, t7xx_dev->base_addr.mhccif_rc_base + REG_EP2RC_SW_INT_ACK);
}

void t7xx_mhccif_mask_set(struct t7xx_pci_dev *t7xx_dev, u32 val)
{
	u32 hw_val = t7xx_is_a900a(t7xx_dev) ?
		     t7xx_a900a_ep2rc_sw_to_hw(val) : val;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	iowrite32(hw_val, t7xx_dev->base_addr.mhccif_rc_base + REG_EP2RC_SW_INT_EAP_MASK_SET);
}

void t7xx_mhccif_mask_clr(struct t7xx_pci_dev *t7xx_dev, u32 val)
{
	u32 hw_val = t7xx_is_a900a(t7xx_dev) ?
		     t7xx_a900a_ep2rc_sw_to_hw(val) : val;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	iowrite32(hw_val, t7xx_dev->base_addr.mhccif_rc_base + REG_EP2RC_SW_INT_EAP_MASK_CLR);
}

u32 t7xx_mhccif_raw_mask_get(struct t7xx_pci_dev *t7xx_dev)
{
	u32 val;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return 0;

	val = ioread32(t7xx_dev->base_addr.mhccif_rc_base + REG_EP2RC_SW_INT_EAP_MASK);
	if (!t7xx_pci_check_mmio_u32(t7xx_dev, val))
		return 0;

	return val;
}

u32 t7xx_mhccif_mask_get(struct t7xx_pci_dev *t7xx_dev)
{
	u32 val = t7xx_mhccif_raw_mask_get(t7xx_dev);

	return t7xx_is_a900a(t7xx_dev) ? t7xx_a900a_ep2rc_hw_to_sw(val) : val;
}

static irqreturn_t t7xx_mhccif_isr_handler(int irq, void *data)
{
	return IRQ_WAKE_THREAD;
}

void t7xx_mhccif_init(struct t7xx_pci_dev *t7xx_dev)
{
	u32 dev_base = t7xx_dev->chip ? t7xx_dev->chip->mhccif_rc_dev_base :
					MHCCIF_RC_DEV_BASE;

	t7xx_dev->base_addr.mhccif_rc_base = t7xx_dev->base_addr.pcie_ext_reg_base +
					    dev_base -
					    t7xx_dev->base_addr.pcie_dev_reg_trsl_addr;

	t7xx_dev->intr_handler[MHCCIF_INT] = t7xx_mhccif_isr_handler;
	t7xx_dev->intr_thread[MHCCIF_INT] = t7xx_mhccif_isr_thread;
	t7xx_dev->callback_param[MHCCIF_INT] = t7xx_dev;
}

void t7xx_mhccif_h2d_swint_trigger(struct t7xx_pci_dev *t7xx_dev, u32 channel)
{
	void __iomem *mhccif_pbase = t7xx_dev->base_addr.mhccif_rc_base;
	u32 hw_bit;

	if (!t7xx_pci_link_accessible(t7xx_dev))
		return;

	if (t7xx_is_a900a(t7xx_dev)) {
		hw_bit = t7xx_a900a_rc2ep_sw_to_hw(t7xx_a900a_h2d_sw_bit(channel));
		iowrite32(hw_bit, mhccif_pbase + REG_RC2EP_SW_BSY);
		iowrite32(hw_bit ? ffs(hw_bit) - 1 : channel,
			  mhccif_pbase + REG_RC2EP_SW_TCHNUM);
		return;
	}

	iowrite32(BIT(channel), mhccif_pbase + REG_RC2EP_SW_BSY);
	iowrite32(channel, mhccif_pbase + REG_RC2EP_SW_TCHNUM);
}
