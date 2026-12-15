/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __T7XX_TIMESYNC_H__
#define __T7XX_TIMESYNC_H__

#include <linux/types.h>

struct platform_driver;

struct t7xx_timesync_payload {
	__le64 tv_sec;
	__le64 tv_nsec;
	__le64 boottime_ns;
	__le32 seq;
	__le32 flags;
} __packed;

#define T7XX_TIMESYNC_FLAG_VALID	BIT(0)
#define T7XX_TIMESYNC_FLAG_DT_EAP	BIT(1)

extern struct platform_driver t7xx_timesync_driver;

void t7xx_timesync_fill_payload(void *buf, size_t len);
u32 t7xx_timesync_get_eint_count(void);
void t7xx_timesync_record_eint(void);

#endif /* __T7XX_TIMESYNC_H__ */
