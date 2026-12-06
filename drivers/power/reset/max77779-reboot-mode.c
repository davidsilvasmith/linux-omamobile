// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77779 SPMI scratchpad reboot mode driver for Google Tensor G6.
 */

#include <asm/byteorder.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/reboot-mode.h>
#include <linux/spmi.h>

#define MAX77779_SP_PAGE_REG		0x70
#define MAX77779_SP_DATA_REG		0x80
#define MAX77779_SP_RSBM_VALID		BIT(31)

struct max77779_reboot_mode {
	struct spmi_device *sdev;
	struct reboot_mode_driver reboot;
};

static int max77779_reboot_mode_write(struct reboot_mode_driver *reboot,
				      unsigned int magic)
{
	struct max77779_reboot_mode *priv =
		container_of(reboot, struct max77779_reboot_mode, reboot);
	static const u8 page_zero[2] = { 0x00, 0x00 };
	__le32 rsbm_val;
	int ret;

	ret = spmi_ext_register_write(priv->sdev, MAX77779_SP_PAGE_REG,
				      page_zero, sizeof(page_zero));
	if (ret) {
		dev_err(reboot->dev, "failed to select scratchpad page: %d\n",
			ret);
		return ret;
	}

	rsbm_val = cpu_to_le32(magic ? (magic | MAX77779_SP_RSBM_VALID) : 0);
	ret = spmi_ext_register_write(priv->sdev, MAX77779_SP_DATA_REG,
				      (const u8 *)&rsbm_val, sizeof(rsbm_val));
	if (ret)
		dev_err(reboot->dev, "failed to write RSBM magic: %d\n", ret);

	return ret;
}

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
