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
};

static int mtk_a900a_pwrctrl_power_on(struct pci_pwrctrl *pwrctrl)
{
	struct mtk_a900a_pwrctrl *ctx =
		container_of(pwrctrl, struct mtk_a900a_pwrctrl, pwrctrl);

	/* Keep PMIC reset asserted while enabling PMIC rails. */
	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	if (ctx->pmic_en_gpio) {
		gpiod_set_value_cansleep(ctx->pmic_en_gpio, 1);
		msleep(20);
	}
	if (ctx->pmic_reset_gpio) {
		gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 0);
		msleep(50);
	}

	return 0;
}

static int mtk_a900a_pwrctrl_power_off(struct pci_pwrctrl *pwrctrl)
{
	struct mtk_a900a_pwrctrl *ctx =
		container_of(pwrctrl, struct mtk_a900a_pwrctrl, pwrctrl);

	gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);
	gpiod_set_value_cansleep(ctx->pmic_en_gpio, 0);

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

static void mtk_a900a_pwrctrl_shutdown(struct platform_device *pdev)
{
	struct pci_pwrctrl *pwrctrl = platform_get_drvdata(pdev);

	if (pwrctrl)
		mtk_a900a_pwrctrl_power_off(pwrctrl);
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
	.shutdown = mtk_a900a_pwrctrl_shutdown,
};
module_platform_driver(mtk_a900a_pwrctrl_driver);

MODULE_DESCRIPTION("PCI Power Control driver for MediaTek A900A modems");
MODULE_LICENSE("GPL");
