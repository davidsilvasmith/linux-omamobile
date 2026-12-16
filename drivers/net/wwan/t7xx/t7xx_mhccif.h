/* SPDX-License-Identifier: GPL-2.0-only
 *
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

#ifndef __T7XX_MHCCIF_H__
#define __T7XX_MHCCIF_H__

#include <linux/types.h>

#include "t7xx_pci.h"
#include "t7xx_reg.h"

#define D2H_SW_INT_MASK (D2H_INT_EXCEPTION_INIT |		\
			 D2H_INT_EXCEPTION_INIT_DONE |		\
			 D2H_INT_EXCEPTION_CLEARQ_DONE |	\
			 D2H_INT_EXCEPTION_ALLQ_RESET |		\
			 D2H_INT_PORT_ENUM |			\
			 D2H_INT_ASYNC_AP_HK |			\
			 D2H_INT_ASYNC_MD_HK)

#define M9XX_D2H_INT_EX_MASK (M9XX_D2H_INT_EXCEPTION_INIT |		\
			      M9XX_D2H_INT_EXCEPTION_INIT_DONE |	\
			      M9XX_D2H_INT_EXCEPTION_CLEARQ_DONE |	\
			      M9XX_D2H_INT_EXCEPTION_ALLQ_RESET)

#define M9XX_D2H_INT_SR_ACK (M9XX_D2H_INT_SUSPEND_ACK |		\
			     M9XX_D2H_INT_RESUME_ACK |		\
			     M9XX_D2H_INT_SUSPEND_ACK_AP |	\
			     M9XX_D2H_INT_RESUME_ACK_AP)

#define M9XX_D2H_SW_INT_MASK (M9XX_D2H_INT_EX_MASK |		\
			      M9XX_D2H_INT_ASYNC_AP_HK |	\
			      M9XX_D2H_INT_ASYNC_MD_HK |	\
			      M9XX_D2H_INT_GNSS_ENABLE |	\
			      M9XX_D2H_INT_GNSS_DISABLE)

static inline bool t7xx_mhccif_is_a900a(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_dev->chip && t7xx_dev->chip->is_a900a;
}

static inline u32 t7xx_mhccif_d2h_ds_lock_ack_bit(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_INT_DS_LOCK_ACK : D2H_INT_DS_LOCK_ACK;
}

static inline u32 t7xx_mhccif_d2h_ex_init_bit(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_INT_EXCEPTION_INIT :
						D2H_INT_EXCEPTION_INIT;
}

static inline u32 t7xx_mhccif_d2h_ex_init_done_bit(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_INT_EXCEPTION_INIT_DONE :
						D2H_INT_EXCEPTION_INIT_DONE;
}

static inline u32 t7xx_mhccif_d2h_ex_clearq_done_bit(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_INT_EXCEPTION_CLEARQ_DONE :
						D2H_INT_EXCEPTION_CLEARQ_DONE;
}

static inline u32 t7xx_mhccif_d2h_ex_allq_reset_bit(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_INT_EXCEPTION_ALLQ_RESET :
						D2H_INT_EXCEPTION_ALLQ_RESET;
}

static inline u32 t7xx_mhccif_d2h_ex_mask(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_INT_EX_MASK :
		(D2H_INT_EXCEPTION_INIT | D2H_INT_EXCEPTION_INIT_DONE |
		 D2H_INT_EXCEPTION_CLEARQ_DONE | D2H_INT_EXCEPTION_ALLQ_RESET);
}

static inline u32 t7xx_mhccif_d2h_port_enum_bit(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? 0 : D2H_INT_PORT_ENUM;
}

static inline u32 t7xx_mhccif_d2h_async_ap_hk_bit(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_INT_ASYNC_AP_HK : D2H_INT_ASYNC_AP_HK;
}

static inline u32 t7xx_mhccif_d2h_async_md_hk_bit(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_INT_ASYNC_MD_HK : D2H_INT_ASYNC_MD_HK;
}

static inline u32 t7xx_mhccif_d2h_sw_int_mask(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ? M9XX_D2H_SW_INT_MASK : D2H_SW_INT_MASK;
}

static inline u32 t7xx_mhccif_d2h_gnss_mask(const struct t7xx_pci_dev *t7xx_dev)
{
	return t7xx_mhccif_is_a900a(t7xx_dev) ?
	       (M9XX_D2H_INT_GNSS_ENABLE | M9XX_D2H_INT_GNSS_DISABLE) : 0;
}

void t7xx_mhccif_mask_set(struct t7xx_pci_dev *t7xx_dev, u32 val);
void t7xx_mhccif_mask_clr(struct t7xx_pci_dev *t7xx_dev, u32 val);
u32 t7xx_mhccif_mask_get(struct t7xx_pci_dev *t7xx_dev);
void t7xx_mhccif_init(struct t7xx_pci_dev *t7xx_dev);
u32 t7xx_mhccif_read_raw_int_sts(struct t7xx_pci_dev *t7xx_dev);
u32 t7xx_mhccif_raw_mask_get(struct t7xx_pci_dev *t7xx_dev);
u32 t7xx_mhccif_read_sw_int_sts(struct t7xx_pci_dev *t7xx_dev);
void t7xx_mhccif_ack_sw_int(struct t7xx_pci_dev *t7xx_dev, u32 mask);
void t7xx_mhccif_h2d_swint_trigger(struct t7xx_pci_dev *t7xx_dev, u32 channel);

#endif /*__T7XX_MHCCIF_H__ */
