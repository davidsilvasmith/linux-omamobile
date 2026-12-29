/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MALIBU_CPM_H
#define _LINUX_MALIBU_CPM_H

#include <linux/errno.h>
#include <linux/kconfig.h>
#include <linux/types.h>

struct device;
struct mbox_chan;
struct rtc_time;
struct rtc_wkalrm;

enum malibu_cpm_rtc_op {
	MALIBU_CPM_RTC_READ_TIME,
	MALIBU_CPM_RTC_SET_TIME,
	MALIBU_CPM_RTC_READ_ALARM,
	MALIBU_CPM_RTC_SET_ALARM,
	MALIBU_CPM_RTC_ALARM_IRQ_ENABLE,
};

enum malibu_cpm_gpio_op {
	MALIBU_CPM_GPIO_GET_DIR = 1,
	MALIBU_CPM_GPIO_SET_DIR = 2,
	MALIBU_CPM_GPIO_GET_VAL = 3,
	MALIBU_CPM_GPIO_SET_VAL = 4,
};

int malibu_cpm_ufs_decouple_enable(struct device *supplier);

#if IS_ENABLED(CONFIG_GOOGLE_MALIBU_MBA)
u32 malibu_mba_poll_and_outstanding(struct mbox_chan *chan);
#else
static inline u32 malibu_mba_poll_and_outstanding(struct mbox_chan *chan)
{
	return 0;
}
#endif

#if IS_ENABLED(CONFIG_COMMON_CLK_GOOGLE_MALIBU_CPM)
int malibu_cpm_check_be_csr(struct device *supplier);
int malibu_cpm_read_thermal(struct device *supplier, u8 service, u8 sensor_id,
			    int *temp_mc);
int malibu_cpm_rtc_xfer(struct device *supplier, enum malibu_cpm_rtc_op op,
			struct rtc_time *tm, struct rtc_wkalrm *alrm,
			unsigned int enabled);
int malibu_cpm_gpio_xfer(struct device *supplier, enum malibu_cpm_gpio_op op,
			 u16 pin, u32 arg, u32 *reply);
int malibu_cpm_pwrblk_xfer(struct device *supplier, u32 cmd, u32 *reply);
int malibu_cpm_odpm_xfer(struct device *supplier, u32 cmd, u32 arg0, u32 arg1,
			 u32 *reply);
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

static inline int malibu_cpm_rtc_xfer(struct device *supplier,
				      enum malibu_cpm_rtc_op op,
				      struct rtc_time *tm,
				      struct rtc_wkalrm *alrm,
				      unsigned int enabled)
{
	return -EOPNOTSUPP;
}

static inline int malibu_cpm_gpio_xfer(struct device *supplier,
				       enum malibu_cpm_gpio_op op, u16 pin,
				       u32 arg, u32 *reply)
{
	return -EOPNOTSUPP;
}

static inline int malibu_cpm_pwrblk_xfer(struct device *supplier, u32 cmd,
					 u32 *reply)
{
	return -EOPNOTSUPP;
}

static inline int malibu_cpm_odpm_xfer(struct device *supplier, u32 cmd,
				       u32 arg0, u32 arg1, u32 *reply)
{
	return -EOPNOTSUPP;
}
#endif

#endif /* _LINUX_MALIBU_CPM_H */
