// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCI Power Control driver for MediaTek A900A cellular modems (pci14c3,0900).
 *
 * Sequences the endpoint PMIC enable and reset GPIOs prior to root-port
 * PERST# deassertion on Tensor G6 (Malibu) pcie0.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci-pwrctrl.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

struct mtk_a900a_pwrctrl {
	struct pci_pwrctrl pwrctrl;
	struct gpio_desc *pmic_en_gpio;
	struct gpio_desc *pmic_reset_gpio;
	struct gpio_desc *mddump_gpio;
	struct gpio_desc *aee_reboot_gpio;
	struct gpio_desc *mif_on_gpio;
	struct gpio_desc *apawake_gpio;
};

static int mtk_a900a_pwrctrl_power_on(struct pci_pwrctrl *pwrctrl)
{
	struct mtk_a900a_pwrctrl *ctx =
		container_of(pwrctrl, struct mtk_a900a_pwrctrl, pwrctrl);

	/* Ensure dump/reboot traps are low and MIF/AP-awake are high before reset release. */
	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->mddump_gpio, 0);
	gpiod_set_value_cansleep(ctx->aee_reboot_gpio, 0);
	gpiod_set_value_cansleep(ctx->mif_on_gpio, 1);
	gpiod_set_value_cansleep(ctx->apawake_gpio, 1);

	if (ctx->pmic_en_gpio) {
		gpiod_set_value_cansleep(ctx->pmic_en_gpio, 1);
		msleep(30);
	}
	if (ctx->pmic_reset_gpio) {
		gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 0);
		msleep(250);
	}

	return 0;
}

static int mtk_a900a_pwrctrl_power_off(struct pci_pwrctrl *pwrctrl)
{
	struct mtk_a900a_pwrctrl *ctx =
		container_of(pwrctrl, struct mtk_a900a_pwrctrl, pwrctrl);

	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->pmic_en_gpio, 0);
	gpiod_set_value_cansleep(ctx->mif_on_gpio, 0);
	gpiod_set_value_cansleep(ctx->apawake_gpio, 0);
	gpiod_set_value_cansleep(ctx->mddump_gpio, 0);
	gpiod_set_value_cansleep(ctx->aee_reboot_gpio, 0);

	return 0;
}

static int mtk_a900a_pwrctrl_probe(struct platform_device *pdev)
{
	struct mtk_a900a_pwrctrl *ctx;
	struct device *dev = &pdev->dev;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->pmic_en_gpio = devm_gpiod_get_optional(dev, "pmic-en",
						    GPIOD_OUT_LOW);
	if (IS_ERR(ctx->pmic_en_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->pmic_en_gpio),
				     "failed to get pmic-en GPIO\n");

	ctx->pmic_reset_gpio = devm_gpiod_get_optional(dev, "pmic-reset",
						       GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->pmic_reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->pmic_reset_gpio),
				     "failed to get pmic-reset GPIO\n");

	ctx->mddump_gpio = devm_gpiod_get_optional(dev, "mddump",
						   GPIOD_OUT_LOW);
	if (IS_ERR(ctx->mddump_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->mddump_gpio),
				     "failed to get mddump GPIO\n");

	ctx->aee_reboot_gpio = devm_gpiod_get_optional(dev, "aee-reboot-h",
						       GPIOD_OUT_LOW);
	if (IS_ERR(ctx->aee_reboot_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->aee_reboot_gpio),
				     "failed to get aee-reboot-h GPIO\n");

	ctx->mif_on_gpio = devm_gpiod_get_optional(dev, "mif-on",
						   GPIOD_OUT_LOW);
	if (IS_ERR(ctx->mif_on_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->mif_on_gpio),
				     "failed to get mif-on GPIO\n");

	ctx->apawake_gpio = devm_gpiod_get_optional(dev, "ap2cp-apawake",
						    GPIOD_OUT_LOW);
	if (IS_ERR(ctx->apawake_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->apawake_gpio),
				     "failed to get ap2cp-apawake GPIO\n");

	if (!ctx->pmic_en_gpio && !ctx->pmic_reset_gpio)
		return -ENODEV;

	ctx->pwrctrl.power_on = mtk_a900a_pwrctrl_power_on;
	ctx->pwrctrl.power_off = mtk_a900a_pwrctrl_power_off;

	pci_pwrctrl_init(&ctx->pwrctrl, dev);

	ret = devm_pci_pwrctrl_device_set_ready(dev, &ctx->pwrctrl);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register pwrctrl device\n");

	return 0;
}

static const struct of_device_id mtk_a900a_pwrctrl_of_match[] = {
	{ .compatible = "pci14c3,0900" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_a900a_pwrctrl_of_match);

static struct platform_driver mtk_a900a_pwrctrl_driver = {
	.driver = {
		.name = "pci-pwrctrl-mtk-a900a",
		.of_match_table = mtk_a900a_pwrctrl_of_match,
	},
	.probe = mtk_a900a_pwrctrl_probe,
};
module_platform_driver(mtk_a900a_pwrctrl_driver);

MODULE_DESCRIPTION("PCI Power Control driver for MediaTek A900A modems");
MODULE_LICENSE("GPL");
