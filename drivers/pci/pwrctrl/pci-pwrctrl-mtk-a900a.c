// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCI Power Control driver for MediaTek A900A cellular modems (pci14c3,0900).
 *
 * Sequences the endpoint PMIC enable, active-low reset, and optional
 * AP-awake GPIOs around root-port PERST# deassertion and teardown on
 * Tensor G6 (Malibu) pcie0.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pci-pwrctrl.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define MTK_A900A_PMIC_EN_SETTLE_MS	50
#define MTK_A900A_PMIC_RESET_SETTLE_MS	50
#define MTK_A900A_PMIC_OFF_RESET_US_MIN	1000
#define MTK_A900A_PMIC_OFF_RESET_US_MAX	1100
#define MTK_A900A_PMIC_DISCHARGE_MS	100

static bool a900a_apawake_enable = true;
module_param(a900a_apawake_enable, bool, 0644);
MODULE_PARM_DESC(a900a_apawake_enable,
		 "Drive optional ap2cp-apawake GPIO high while A900A modem is powered on (default: Y)");

struct mtk_a900a_pwrctrl {
	struct pci_pwrctrl pwrctrl;
	struct device *dev;
	struct mutex power_lock; /* Serializes power_on/power_off transitions */
	bool powered_on;
	struct gpio_desc *pmic_en_gpio;
	struct gpio_desc *pmic_reset_gpio;
	struct gpio_desc *apawake_gpio;
};

static int mtk_a900a_pwrctrl_power_on(struct pci_pwrctrl *pwrctrl)
{
	struct mtk_a900a_pwrctrl *ctx =
		container_of(pwrctrl, struct mtk_a900a_pwrctrl, pwrctrl);
	bool drive_apawake = READ_ONCE(a900a_apawake_enable) && ctx->apawake_gpio;

	mutex_lock(&ctx->power_lock);
	if (ctx->powered_on) {
		mutex_unlock(&ctx->power_lock);
		return 0;
	}

	/*
	 * Keep PMIC reset asserted (logical 1 on GPIO_ACTIVE_LOW reset line)
	 * while PMIC rails come up, then release reset and allow rail/boot
	 * settle before root-port link training.
	 */
	if (ctx->pmic_reset_gpio)
		gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);

	if (ctx->pmic_en_gpio) {
		gpiod_set_value_cansleep(ctx->pmic_en_gpio, 1);
		msleep(MTK_A900A_PMIC_EN_SETTLE_MS);
	}

	if (ctx->pmic_reset_gpio) {
		gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 0);
		msleep(MTK_A900A_PMIC_RESET_SETTLE_MS);
	}

	if (ctx->apawake_gpio)
		gpiod_set_value_cansleep(ctx->apawake_gpio, drive_apawake ? 1 : 0);

	ctx->powered_on = true;
	mutex_unlock(&ctx->power_lock);

	dev_info(ctx->dev,
		 "a900a pwrctrl power_on done (en_ms=%u rst_ms=%u apawake=%d)\n",
		 MTK_A900A_PMIC_EN_SETTLE_MS, MTK_A900A_PMIC_RESET_SETTLE_MS,
		 drive_apawake ? 1 : 0);

	return 0;
}

static int mtk_a900a_pwrctrl_power_off(struct pci_pwrctrl *pwrctrl)
{
	struct mtk_a900a_pwrctrl *ctx =
		container_of(pwrctrl, struct mtk_a900a_pwrctrl, pwrctrl);

	mutex_lock(&ctx->power_lock);
	if (!ctx->powered_on) {
		mutex_unlock(&ctx->power_lock);
		return 0;
	}

	/*
	 * Drop AP-awake and PMIC enable first, wait 1 ms, then assert
	 * active-low PMIC reset and wait 100 ms for rail discharge so
	 * back-to-back power cycles start from a clean cold state.
	 */
	if (ctx->apawake_gpio)
		gpiod_set_value_cansleep(ctx->apawake_gpio, 0);

	if (ctx->pmic_en_gpio) {
		gpiod_set_value_cansleep(ctx->pmic_en_gpio, 0);
		usleep_range(MTK_A900A_PMIC_OFF_RESET_US_MIN,
			     MTK_A900A_PMIC_OFF_RESET_US_MAX);
	}

	if (ctx->pmic_reset_gpio)
		gpiod_set_value_cansleep(ctx->pmic_reset_gpio, 1);

	msleep(MTK_A900A_PMIC_DISCHARGE_MS);

	ctx->powered_on = false;
	mutex_unlock(&ctx->power_lock);

	dev_info(ctx->dev,
		 "a900a pwrctrl power_off done (discharge_ms=%u apawake=%d)\n",
		 MTK_A900A_PMIC_DISCHARGE_MS, ctx->apawake_gpio ? 0 : -1);

	return 0;
}

static void mtk_a900a_pwrctrl_devm_power_off(void *data)
{
	struct mtk_a900a_pwrctrl *ctx = data;

	mtk_a900a_pwrctrl_power_off(&ctx->pwrctrl);
}

static int mtk_a900a_pwrctrl_probe(struct platform_device *pdev)
{
	struct mtk_a900a_pwrctrl *ctx;
	struct device *dev = &pdev->dev;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	mutex_init(&ctx->power_lock);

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

	ret = devm_add_action_or_reset(dev, mtk_a900a_pwrctrl_devm_power_off,
				       ctx);
	if (ret)
		return ret;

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
