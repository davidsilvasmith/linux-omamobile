/* SPDX-License-Identifier: GPL-2.0-only
 *
 * Copyright (c) 2026, Omamobile Project
 */

#ifndef __T7XX_A900A_FW_H__
#define __T7XX_A900A_FW_H__

#include <linux/skbuff.h>
#include <linux/types.h>

#include "t7xx_modem_ops.h"
#include "t7xx_pci.h"

enum t7xx_a900a_fw_state {
	A900A_FW_IDLE = 0,
	A900A_FW_LOADING,
	A900A_FW_NO_FIRMWARE,
	A900A_FW_READY,
	A900A_FW_FAILED,
};

struct t7xx_a900a_fw_ctx {
	struct sk_buff_head	rx_queue;
	wait_queue_head_t	rx_wq;
	enum t7xx_a900a_fw_state state;
	int			last_err;
	const char		*last_step;
	u32			dev_sts;
	u32			rx_skbs;
	u32			rx_bytes;
	u32			last_rx_len;
	u8			last_rx_preview[16];
	bool			pubk_checked;
	bool			efuse_pubk_enabled;
	bool			auth_sent;
	bool			boot_sent;
	bool			sys_sent;
	bool			modem_sent;
	bool			poll_active;
};

int t7xx_a900a_fw_init(struct t7xx_pci_dev *t7xx_dev);
void t7xx_a900a_fw_exit(struct t7xx_pci_dev *t7xx_dev);
int t7xx_a900a_boot_firmware(struct t7xx_modem *md, u32 *out_status);
const char *t7xx_a900a_fw_state_name(enum t7xx_a900a_fw_state state);

#endif /* __T7XX_A900A_FW_H__ */
