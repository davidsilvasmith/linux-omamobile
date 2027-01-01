/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _UFS_MALIBU_H
#define _UFS_MALIBU_H

#include <linux/ktime.h>
#include <linux/notifier.h>

#include "ufs-malibu-phy.h"

struct clk;
struct device;
struct gpio_desc;
struct pinctrl;
struct pinctrl_state;
struct regulator;
struct ufs_hba;
struct ufs_hba_variant_ops;

#define MALIBU_UFS_DMA_BITS 36

enum malibu_device_stage {
	MALIBU_DEVICE_OFF,
	MALIBU_DEVICE_PINS,
	MALIBU_DEVICE_RESET,
	MALIBU_DEVICE_POWER,
	MALIBU_DEVICE_CLOCK,
	MALIBU_DEVICE_ON,
	MALIBU_DEVICE_FAULT,
};

struct ufs_malibu_device {
	struct device *dev;
	struct regulator *vdd075;
	struct regulator *vdd12;
	struct regulator *vcc;
	struct regulator *vccq;
	struct gpio_desc *reset;
	struct gpio_desc *power;
	struct gpio_desc *lss;
	struct clk *refclk;
	struct pinctrl *pinctrl;
	struct pinctrl_state *gpio_prepare;
	struct pinctrl_state *refclk_on;
	struct pinctrl_state *refclk_off;
	enum malibu_device_stage stage;
	ktime_t power_off_time;
	bool lss_active;
	bool gpios_prepared;
	bool prepared;
	bool refclk_enabled;
};

struct ufs_malibu {
	struct ufs_malibu_phy phy;
	struct ufs_malibu_device device;
	struct ufs_hba *hba;
	void __iomem *hci;
	struct device *cpm;
	struct clk *deep_h8;
	struct clk *core_clk;
	void __iomem *psm_hci;
	struct device *prep_pd;
	struct device *core_pd;
	struct notifier_block prep_nb;
	struct notifier_block core_nb;
	int prep_resume_err;
	bool prep_prepared;
	bool core_pd_active;
	bool suspended;
	bool recovery_failed;
	bool clks_suspended;
};

int ufs_malibu_device_init_gpios(struct ufs_malibu_device *device);
int ufs_malibu_device_prepare(struct ufs_malibu_device *device);
int ufs_malibu_device_on(struct ufs_malibu_device *device, bool hs_lss);
int ufs_malibu_device_suspend(struct ufs_malibu_device *device);
int ufs_malibu_device_off(struct ufs_malibu_device *device);

extern const struct ufs_hba_variant_ops ufs_malibu_vops;

#endif /* _UFS_MALIBU_H */
