/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MALIBU_CPM_H
#define _LINUX_MALIBU_CPM_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct device;

int malibu_cpm_ufs_decouple_enable(struct device *supplier);

#if IS_ENABLED(CONFIG_COMMON_CLK_GOOGLE_MALIBU_CPM)
int malibu_cpm_check_be_csr(struct device *supplier);
int malibu_cpm_read_thermal(struct device *supplier, u8 service, u8 sensor_id,
			    int *temp_mc);
#else
static inline int malibu_cpm_check_be_csr(struct device *supplier)
{
	return -EOPNOTSUPP;
}

static inline int malibu_cpm_read_thermal(struct device *supplier, u8 service,
					  u8 sensor_id, int *temp_mc)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _LINUX_MALIBU_CPM_H */
