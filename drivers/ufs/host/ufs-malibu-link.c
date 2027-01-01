// SPDX-License-Identifier: GPL-2.0-only

#include <linux/dma-mapping.h>
#include <linux/io.h>

#include <ufs/ufshcd.h>
#include "ufs-malibu.h"

#define MALIBU_UFS_HCI_LINK_CONFIG	0x0f8
#define MALIBU_UFS_TOP_LINK_CONFIG	0x200
#define MALIBU_MPHY_HIBERN8_GATING	0x8118
#define MALIBU_MPHY_CFG_UPDATE		0xd085

static int ufs_malibu_prepare_link_startup(struct ufs_hba *hba)
{
	struct ufs_malibu *ufs = ufshcd_get_variant(hba);

	if (!ufs || ufs->device.stage != MALIBU_DEVICE_ON || !ufs->phy.power_ready)
		return -EHOSTDOWN;

	ufshcd_writel(hba, 200, MALIBU_UFS_HCI_LINK_CONFIG);
	writel(0x1111, ufs->phy.top + MALIBU_UFS_TOP_LINK_CONFIG);
	return ufs_malibu_phy_init(hba, &ufs->phy);
}

static int ufs_malibu_link_startup_notify(struct ufs_hba *hba,
					  enum ufs_notify_change_status status)
{
	int ret;

	if (status != POST_CHANGE)
		return 0;

	/* Enable local M-PHY Hibern8 gating and commit the attribute update. */
	ret = ufshcd_dme_set(hba, UIC_ARG_MIB(MALIBU_MPHY_HIBERN8_GATING), 1);
	if (ret)
		return ret;

	return ufshcd_dme_set(hba, UIC_ARG_MIB(MALIBU_MPHY_CFG_UPDATE), 1);
}

static int ufs_malibu_negotiate_pwr_mode(struct ufs_hba *hba,
					 const struct ufs_pa_layer_attr *desired_pwr_mode,
					 struct ufs_pa_layer_attr *final_params)
{
	/*
	 * Stay on the initial PWM-G1 link state until Malibu HS-Gear TX/RX EQ
	 * and PMC link training sequences are calibrated for Slot-B bring-up.
	 */
	*final_params = hba->pwr_info;
	return 0;
}

static int ufs_malibu_set_dma_mask(struct ufs_hba *hba)
{
	if (!(hba->capabilities & MASK_64_ADDRESSING_SUPPORT))
		return -EOPNOTSUPP;

	return dma_set_mask_and_coherent(hba->dev, DMA_BIT_MASK(MALIBU_UFS_DMA_BITS));
}

/* The device W-LUN can be resumed even if its parent failed to suspend. */
static int ufs_malibu_wl_resume(struct ufs_hba *hba, enum ufs_pm_op op)
{
	struct ufs_malibu *ufs = ufshcd_get_variant(hba);

	return ufs->recovery_failed || ufs->suspended ? -EHOSTDOWN : 0;
}

const struct ufs_hba_variant_ops ufs_malibu_vops = {
	.name = "malibu",
	.resume = ufs_malibu_wl_resume,
	.set_dma_mask = ufs_malibu_set_dma_mask,
	.prepare_link_startup = ufs_malibu_prepare_link_startup,
	.negotiate_pwr_mode = ufs_malibu_negotiate_pwr_mode,
	.link_startup_notify = ufs_malibu_link_startup_notify,
};
