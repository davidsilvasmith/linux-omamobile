/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _SOC_GOOGLE_MBU_GPU_PF_STATE_H
#define _SOC_GOOGLE_MBU_GPU_PF_STATE_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct device;

#if IS_REACHABLE(CONFIG_COMMON_CLK_GOOGLE_MALIBU_GPU_PF_STATE)
int mbu_gpu_pf_state_populate_opps(struct device *consumer_dev);
#else
static inline int mbu_gpu_pf_state_populate_opps(struct device *consumer_dev)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _SOC_GOOGLE_MBU_GPU_PF_STATE_H */
