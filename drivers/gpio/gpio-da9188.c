// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO and virtual GPIO driver for the DA9188 PMIC on Google Tensor G6 (Malibu).
 *
 * Matches google,da9188-gpio and google,da9188-vgpio child nodes populated
 * under google,malibu-cpm-io and dispatches pin direction and level requests
 * over the CPM PMIC mailbox service.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/driver.h>
#include <linux/malibu-cpm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#define DA9188_NUM_GPIOS	19
#define DA9188_NUM_VGPIOS	31

struct da9188_gpio_variant {
	u16 ngpio;
	u16 pin_offset;
	bool is_vgpio;
};

struct da9188_gpio {
	struct device *dev;
	struct gpio_chip gc;
	const struct da9188_gpio_variant *variant;
};

static int da9188_gpio_xfer(struct da9188_gpio *priv, enum malibu_cpm_gpio_op op,
			    unsigned int offset, u32 arg, u32 *reply)
{
	u16 pin = priv->variant->pin_offset + offset;

	return malibu_cpm_gpio_xfer(priv->dev->parent, op, pin, arg, reply);
}

static int da9188_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct da9188_gpio *priv = gpiochip_get_data(gc);
	u32 val = 0;
	int ret;

	if (priv->variant->is_vgpio)
		return GPIO_LINE_DIRECTION_OUT;

	ret = da9188_gpio_xfer(priv, MALIBU_CPM_GPIO_GET_DIR, offset, 0, &val);
	if (ret)
		return ret;

	return val == 1 ? GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int da9188_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct da9188_gpio *priv = gpiochip_get_data(gc);

	return da9188_gpio_xfer(priv, MALIBU_CPM_GPIO_SET_DIR, offset, 0, NULL);
}

static int da9188_gpio_direction_output(struct gpio_chip *gc, unsigned int offset,
					int value)
{
	struct da9188_gpio *priv = gpiochip_get_data(gc);
	int ret;

	if (!priv->variant->is_vgpio) {
		ret = da9188_gpio_xfer(priv, MALIBU_CPM_GPIO_SET_DIR, offset,
				       1, NULL);
		if (ret)
			return ret;
	}

	return da9188_gpio_xfer(priv, MALIBU_CPM_GPIO_SET_VAL, offset, !!value,
				NULL);
}

static int da9188_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct da9188_gpio *priv = gpiochip_get_data(gc);
	u32 val = 0;
	int ret;

	ret = da9188_gpio_xfer(priv, MALIBU_CPM_GPIO_GET_VAL, offset, 0, &val);
	if (ret)
		return ret;

	return !!val;
}

static int da9188_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct da9188_gpio *priv = gpiochip_get_data(gc);

	return da9188_gpio_xfer(priv, MALIBU_CPM_GPIO_SET_VAL, offset, !!value,
				NULL);
}

static int da9188_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct da9188_gpio_variant *variant;
	struct da9188_gpio *priv;
	u32 ngpios;
	int ret;

	variant = of_device_get_match_data(dev);
	if (!variant)
		return -ENODEV;

	if (!dev->parent ||
	    !of_device_is_compatible(dev->parent->of_node, "google,malibu-cpm-io"))
		return dev_err_probe(dev, -ENODEV,
				     "missing parent CPM controller\n");

	ngpios = variant->ngpio;
	if (!device_property_read_u32(dev, "ngpios", &ngpios) &&
	    (!ngpios || ngpios > variant->ngpio))
		return dev_err_probe(dev, -EINVAL, "invalid ngpios %u\n", ngpios);

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->variant = variant;

	priv->gc.label = dev_name(dev);
	priv->gc.parent = dev;
	priv->gc.owner = THIS_MODULE;
	priv->gc.base = -1;
	priv->gc.ngpio = ngpios;
	priv->gc.can_sleep = true;
	priv->gc.get_direction = da9188_gpio_get_direction;
	if (!variant->is_vgpio)
		priv->gc.direction_input = da9188_gpio_direction_input;
	priv->gc.direction_output = da9188_gpio_direction_output;
	priv->gc.get = da9188_gpio_get;
	priv->gc.set = da9188_gpio_set;

	ret = devm_gpiochip_add_data(dev, &priv->gc, priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register gpiochip\n");

	return 0;
}

static const struct da9188_gpio_variant da9188_gpio_variant = {
	.ngpio = DA9188_NUM_GPIOS,
	.pin_offset = 0,
	.is_vgpio = false,
};

static const struct da9188_gpio_variant da9188_vgpio_variant = {
	.ngpio = DA9188_NUM_VGPIOS,
	.pin_offset = DA9188_NUM_GPIOS,
	.is_vgpio = true,
};

static const struct of_device_id da9188_gpio_of_match[] = {
	{ .compatible = "google,da9188-gpio", .data = &da9188_gpio_variant },
	{ .compatible = "google,da9188-vgpio", .data = &da9188_vgpio_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, da9188_gpio_of_match);

static struct platform_driver da9188_gpio_driver = {
	.probe = da9188_gpio_probe,
	.driver = {
		.name = "da9188-gpio",
		.of_match_table = da9188_gpio_of_match,
	},
};
module_platform_driver(da9188_gpio_driver);

MODULE_DESCRIPTION("Google Malibu DA9188 PMIC GPIO and vGPIO driver");
MODULE_LICENSE("GPL");
