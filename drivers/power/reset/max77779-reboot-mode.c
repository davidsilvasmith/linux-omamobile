// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77779 SPMI scratchpad reboot mode driver for Google Tensor G6.
 */

#include <asm/byteorder.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/panic_notifier.h>
#include <linux/property.h>
#include <linux/reboot.h>
#include <linux/reboot-mode.h>
#include <linux/spmi.h>
#include <linux/sysfs.h>

#define MAX77779_SP_PAGE_REG		0x70
#define MAX77779_SP_DATA_REG		0x80
#define MAX77779_SP_RSBM_VALID		BIT(31)
#define MAX77779_RSBM_BOOTLOADER	0xfc

static bool prearm_bootloader = true;
module_param(prearm_bootloader, bool, 0444);
MODULE_PARM_DESC(prearm_bootloader,
		 "Pre-arm bootloader reboot mode on probe for watchdog/panic recovery");

struct max77779_reboot_mode {
	struct spmi_device *sdev;
	struct reboot_mode_driver reboot;
	struct notifier_block panic_nb;
	u32 panic_magic;
	bool pending_normal_clear;
};

static int max77779_reboot_mode_read(struct max77779_reboot_mode *priv, u32 *val)
{
	static const u8 page_zero[2] = { 0x00, 0x00 };
	__le32 rsbm_val;
	int ret;

	ret = spmi_ext_register_write(priv->sdev, MAX77779_SP_PAGE_REG,
				      page_zero, sizeof(page_zero));
	if (ret)
		return ret;

	ret = spmi_ext_register_read(priv->sdev, MAX77779_SP_DATA_REG,
				     (u8 *)&rsbm_val, sizeof(rsbm_val));
	if (ret)
		return ret;

	*val = le32_to_cpu(rsbm_val);
	return 0;
}

static int max77779_reboot_mode_write_hw(struct max77779_reboot_mode *priv,
					 unsigned int magic)
{
	static const u8 page_zero[2] = { 0x00, 0x00 };
	__le32 rsbm_val;
	int ret;

	ret = spmi_ext_register_write(priv->sdev, MAX77779_SP_PAGE_REG,
				      page_zero, sizeof(page_zero));
	if (ret) {
		dev_err(priv->reboot.dev, "failed to select scratchpad page: %d\n",
			ret);
		return ret;
	}

	rsbm_val = cpu_to_le32(magic ? (magic | MAX77779_SP_RSBM_VALID) : 0);
	ret = spmi_ext_register_write(priv->sdev, MAX77779_SP_DATA_REG,
				      (const u8 *)&rsbm_val, sizeof(rsbm_val));
	if (ret)
		dev_err(priv->reboot.dev, "failed to write RSBM magic: %d\n", ret);

	return ret;
}

static int max77779_reboot_mode_write(struct reboot_mode_driver *reboot,
				      unsigned int magic)
{
	struct max77779_reboot_mode *priv =
		container_of(reboot, struct max77779_reboot_mode, reboot);

	if (prearm_bootloader && !magic) {
		WRITE_ONCE(priv->pending_normal_clear, true);
		return 0;
	}

	WRITE_ONCE(priv->pending_normal_clear, false);
	return max77779_reboot_mode_write_hw(priv, magic);
}

static int max77779_reboot_mode_clear_deferred(struct max77779_reboot_mode *priv,
					       const char *phase)
{
	int ret;

	if (!READ_ONCE(priv->pending_normal_clear))
		return NOTIFY_DONE;

	WRITE_ONCE(priv->pending_normal_clear, false);
	ret = max77779_reboot_mode_write_hw(priv, 0);
	if (ret)
		dev_err(priv->reboot.dev,
			"failed to clear pre-armed RSBM during %s: %d\n",
			phase, ret);

	return NOTIFY_DONE;
}

static int max77779_reboot_mode_restart_prepare(struct sys_off_data *data)
{
	return max77779_reboot_mode_clear_deferred(data->cb_data,
						   "restart_prepare");
}

static int max77779_reboot_mode_power_off_prepare(struct sys_off_data *data)
{
	return max77779_reboot_mode_clear_deferred(data->cb_data,
						   "power_off_prepare");
}

static int max77779_reboot_mode_panic(struct notifier_block *nb,
				      unsigned long action, void *data)
{
	struct max77779_reboot_mode *priv =
		container_of(nb, struct max77779_reboot_mode, panic_nb);

	WRITE_ONCE(priv->pending_normal_clear, false);
	max77779_reboot_mode_write_hw(priv, priv->panic_magic);
	return NOTIFY_DONE;
}

static void max77779_reboot_mode_unreg_panic(void *data)
{
	struct max77779_reboot_mode *priv = data;

	atomic_notifier_chain_unregister(&panic_notifier_list, &priv->panic_nb);
}

static ssize_t rsbm_raw_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct max77779_reboot_mode *priv = dev_get_drvdata(dev);
	u32 val;
	int ret;

	ret = max77779_reboot_mode_read(priv, &val);
	if (ret)
		return ret;

	return sysfs_emit(buf, "0x%08x\n", val);
}

static ssize_t rsbm_raw_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct max77779_reboot_mode *priv = dev_get_drvdata(dev);
	u32 val;
	int ret;

	ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;

	ret = max77779_reboot_mode_write_hw(priv,
					    val & ~MAX77779_SP_RSBM_VALID);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(rsbm_raw);

static ssize_t power_off_clears_rsbm_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	return sysfs_emit(buf, "1\n");
}
static DEVICE_ATTR_RO(power_off_clears_rsbm);

static struct attribute *max77779_reboot_mode_attrs[] = {
	&dev_attr_rsbm_raw.attr,
	&dev_attr_power_off_clears_rsbm.attr,
	NULL,
};

static const struct attribute_group max77779_reboot_mode_group = {
	.attrs = max77779_reboot_mode_attrs,
};

static int max77779_reboot_mode_probe(struct spmi_device *sdev)
{
	struct max77779_reboot_mode *priv;
	u8 page[2];
	int ret;

	ret = spmi_ext_register_read(sdev, MAX77779_SP_PAGE_REG, page,
				     sizeof(page));
	if (ret)
		return dev_err_probe(&sdev->dev, ret,
				     "failed to probe scratchpad page reg\n");

	priv = devm_kzalloc(&sdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->sdev = sdev;
	priv->reboot.dev = &sdev->dev;
	priv->reboot.write = max77779_reboot_mode_write;
	priv->panic_magic = MAX77779_RSBM_BOOTLOADER;
	device_property_read_u32(&sdev->dev, "mode-bootloader",
				 &priv->panic_magic);
	spmi_device_set_drvdata(sdev, priv);

	ret = devm_device_add_group(&sdev->dev, &max77779_reboot_mode_group);
	if (ret)
		return ret;

	priv->panic_nb.notifier_call = max77779_reboot_mode_panic;
	atomic_notifier_chain_register(&panic_notifier_list, &priv->panic_nb);
	ret = devm_add_action_or_reset(&sdev->dev,
				       max77779_reboot_mode_unreg_panic, priv);
	if (ret)
		return ret;

	ret = devm_register_sys_off_handler(&sdev->dev,
					    SYS_OFF_MODE_RESTART_PREPARE,
					    SYS_OFF_PRIO_DEFAULT,
					    max77779_reboot_mode_restart_prepare,
					    priv);
	if (ret)
		return ret;

	ret = devm_register_sys_off_handler(&sdev->dev,
					    SYS_OFF_MODE_POWER_OFF_PREPARE,
					    SYS_OFF_PRIO_DEFAULT,
					    max77779_reboot_mode_power_off_prepare,
					    priv);
	if (ret)
		return ret;

	if (prearm_bootloader) {
		ret = max77779_reboot_mode_write_hw(priv, priv->panic_magic);
		if (ret)
			dev_warn(&sdev->dev,
				 "failed to pre-arm bootloader mode: %d\n",
				 ret);
	}

	return devm_reboot_mode_register(&sdev->dev, &priv->reboot);
}

static const struct of_device_id max77779_reboot_mode_of_match[] = {
	{ .compatible = "maxim,max77779sp-reboot-mode" },
	{}
};
MODULE_DEVICE_TABLE(of, max77779_reboot_mode_of_match);

static struct spmi_driver max77779_reboot_mode_driver = {
	.probe = max77779_reboot_mode_probe,
	.driver = {
		.name = "max77779-reboot-mode",
		.of_match_table = max77779_reboot_mode_of_match,
	},
};
module_spmi_driver(max77779_reboot_mode_driver);

MODULE_DESCRIPTION("Maxim MAX77779 SPMI scratchpad reboot mode driver");
MODULE_LICENSE("GPL");
