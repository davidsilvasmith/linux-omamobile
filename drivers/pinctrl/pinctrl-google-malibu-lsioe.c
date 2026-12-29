// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/driver.h>
#include <linux/io.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>

#define MALIBU_LSIOE_PAD_STRIDE		0x1000
#define MALIBU_LSIOE_PARAM		0x00
#define MALIBU_LSIOE_DMUX		0x04
#define MALIBU_LSIOE_TXDATA		0x08
#define MALIBU_LSIOE_RXDATA		0x1c

#define MALIBU_LSIOE_PARAM_INPUT	BIT(8)
#define MALIBU_LSIOE_PARAM_DRIVE		GENMASK(3, 0)
#define MALIBU_LSIOE_DMUX_FUNCTION	GENMASK(8, 0)
#define MALIBU_LSIOE_TX_PULL		GENMASK(1, 0)
#define MALIBU_LSIOE_TX_PULL_UP		BIT(0)
#define MALIBU_LSIOE_TX_VALUE		BIT(2)
#define MALIBU_LSIOE_TX_OUTPUT		BIT(3)
#define MALIBU_LSIOE_RX_VALUE		BIT(0)

#define MALIBU_LSIOE_MAX_GPIOS		37
#define MALIBU_LSIOE_I2C0_SCL		0
#define MALIBU_LSIOE_I2C0_SDA		1
#define MALIBU_LSIOE_I3C1_SCL		2
#define MALIBU_LSIOE_I3C1_SDA		3
#define MALIBU_LSIOE_I3C2_SCL		8
#define MALIBU_LSIOE_I3C2_SDA		9
#define MALIBU_LSIOE_SCL		25
#define MALIBU_LSIOE_SDA		26
#define MALIBU_LSIOE_I2C4_SCL		28
#define MALIBU_LSIOE_I2C4_SDA		29
#define MALIBU_LSIOE_I2C0_SCL_NAME	"XLSIOE_I23C5_SCL"
#define MALIBU_LSIOE_I2C0_SDA_NAME	"XLSIOE_I23C5_SDA"
#define MALIBU_LSIOE_I3C1_SCL_NAME	"XLSIOE_I23C6_SCL"
#define MALIBU_LSIOE_I3C1_SDA_NAME	"XLSIOE_I23C6_SDA"
#define MALIBU_LSIOE_I3C2_SCL_NAME	"XLSIOE_I23C7_SCL"
#define MALIBU_LSIOE_I3C2_SDA_NAME	"XLSIOE_I23C7_SDA"
#define MALIBU_LSIOE_SCL_NAME		"XLSIOE_I23C8_SCL"
#define MALIBU_LSIOE_SDA_NAME		"XLSIOE_I23C8_SDA"
#define MALIBU_LSIOE_I2C4_SCL_NAME	"XLSIOE_I23C9_SCL"
#define MALIBU_LSIOE_I2C4_SDA_NAME	"XLSIOE_I23C9_SDA"
#define MALIBU_LSIOE_CSR_AUTOSUSPEND_MS	200

enum malibu_lsioe_function {
	MALIBU_LSIOE_GPIO,
	MALIBU_LSIOE_I2C,
	MALIBU_LSIOE_I3C,
};

struct malibu_lsioe_pad_state {
	u32 param;
	u32 dmux;
	u32 txdata;
	bool saved;
};

struct malibu_lsioe {
	struct device *dev;
	void __iomem *base;
	struct mutex lock; /* Serializes pad read-modify-write operations. */
	struct gpio_chip gc;
	unsigned int ngpios;
	DECLARE_BITMAP(active_mask, MALIBU_LSIOE_MAX_GPIOS);
	struct malibu_lsioe_pad_state saved[MALIBU_LSIOE_MAX_GPIOS];
};

static const struct pinctrl_pin_desc malibu_lsioe_pins[] = {
	PINCTRL_PIN(MALIBU_LSIOE_I2C0_SCL, MALIBU_LSIOE_I2C0_SCL_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_I2C0_SDA, MALIBU_LSIOE_I2C0_SDA_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_I3C1_SCL, MALIBU_LSIOE_I3C1_SCL_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_I3C1_SDA, MALIBU_LSIOE_I3C1_SDA_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_I3C2_SCL, MALIBU_LSIOE_I3C2_SCL_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_I3C2_SDA, MALIBU_LSIOE_I3C2_SDA_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_SCL, MALIBU_LSIOE_SCL_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_SDA, MALIBU_LSIOE_SDA_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_I2C4_SCL, MALIBU_LSIOE_I2C4_SCL_NAME),
	PINCTRL_PIN(MALIBU_LSIOE_I2C4_SDA, MALIBU_LSIOE_I2C4_SDA_NAME),
};

static const unsigned int malibu_lsioe_pad_ids[] = {
	MALIBU_LSIOE_I2C0_SCL,
	MALIBU_LSIOE_I2C0_SDA,
	MALIBU_LSIOE_I3C1_SCL,
	MALIBU_LSIOE_I3C1_SDA,
	MALIBU_LSIOE_I3C2_SCL,
	MALIBU_LSIOE_I3C2_SDA,
	MALIBU_LSIOE_SCL,
	MALIBU_LSIOE_SDA,
	MALIBU_LSIOE_I2C4_SCL,
	MALIBU_LSIOE_I2C4_SDA,
};

static const char * const malibu_lsioe_groups[] = {
	MALIBU_LSIOE_I2C0_SCL_NAME,
	MALIBU_LSIOE_I2C0_SDA_NAME,
	MALIBU_LSIOE_I3C1_SCL_NAME,
	MALIBU_LSIOE_I3C1_SDA_NAME,
	MALIBU_LSIOE_I3C2_SCL_NAME,
	MALIBU_LSIOE_I3C2_SDA_NAME,
	MALIBU_LSIOE_SCL_NAME,
	MALIBU_LSIOE_SDA_NAME,
	MALIBU_LSIOE_I2C4_SCL_NAME,
	MALIBU_LSIOE_I2C4_SDA_NAME,
};

static const char * const malibu_lsioe_functions[] = {
	[MALIBU_LSIOE_GPIO] = "lsioe_gpio",
	[MALIBU_LSIOE_I2C] = "lsioe_i2c",
	[MALIBU_LSIOE_I3C] = "lsioe_i3c",
};

static bool malibu_lsioe_is_bus_pin(unsigned int pin)
{
	switch (pin) {
	case MALIBU_LSIOE_I2C0_SCL:
	case MALIBU_LSIOE_I2C0_SDA:
	case MALIBU_LSIOE_I3C1_SCL:
	case MALIBU_LSIOE_I3C1_SDA:
	case MALIBU_LSIOE_I3C2_SCL:
	case MALIBU_LSIOE_I3C2_SDA:
	case MALIBU_LSIOE_SCL:
	case MALIBU_LSIOE_SDA:
	case MALIBU_LSIOE_I2C4_SCL:
	case MALIBU_LSIOE_I2C4_SDA:
		return true;
	default:
		return false;
	}
}

static int malibu_lsioe_get_groups_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(malibu_lsioe_groups);
}

static const char *malibu_lsioe_get_group_name(struct pinctrl_dev *pctldev,
					       unsigned int group)
{
	return malibu_lsioe_groups[group];
}

static int malibu_lsioe_get_group_pins(struct pinctrl_dev *pctldev, unsigned int group,
				       const unsigned int **pins, unsigned int *npins)
{
	*pins = &malibu_lsioe_pad_ids[group];
	*npins = 1;
	return 0;
}

static const struct pinctrl_ops malibu_lsioe_pinctrl_ops = {
	.get_groups_count = malibu_lsioe_get_groups_count,
	.get_group_name = malibu_lsioe_get_group_name,
	.get_group_pins = malibu_lsioe_get_group_pins,
	.dt_node_to_map = pinconf_generic_dt_node_to_map_pin,
	.dt_free_map = pinconf_generic_dt_free_map,
};

static int malibu_lsioe_get_functions_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(malibu_lsioe_functions);
}

static const char *malibu_lsioe_get_function_name(struct pinctrl_dev *pctldev,
						  unsigned int function)
{
	return malibu_lsioe_functions[function];
}

static int malibu_lsioe_get_function_groups(struct pinctrl_dev *pctldev, unsigned int function,
					    const char * const **groups,
					    unsigned int *num_groups)
{
	*groups = malibu_lsioe_groups;
	*num_groups = ARRAY_SIZE(malibu_lsioe_groups);
	return 0;
}

static int malibu_lsioe_set_mux(struct pinctrl_dev *pctldev, unsigned int function,
				unsigned int group)
{
	struct malibu_lsioe *lsioe = pinctrl_dev_get_drvdata(pctldev);
	void __iomem *pad;
	u32 dmux, param, tx, select;
	int ret;

	if (function >= ARRAY_SIZE(malibu_lsioe_functions) ||
	    group >= ARRAY_SIZE(malibu_lsioe_groups))
		return -EINVAL;
	pad = lsioe->base + malibu_lsioe_pad_ids[group] * MALIBU_LSIOE_PAD_STRIDE;
	select = BIT(function);

	ret = pm_runtime_resume_and_get(lsioe->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	set_bit(malibu_lsioe_pad_ids[group], lsioe->active_mask);
	dmux = readl(pad + MALIBU_LSIOE_DMUX);
	if ((dmux & MALIBU_LSIOE_DMUX_FUNCTION) != select) {
		/* Prevent a transient driven GPIO when selecting the sleep mux. */
		tx = readl(pad + MALIBU_LSIOE_TXDATA);
		writel(tx & ~MALIBU_LSIOE_TX_OUTPUT, pad + MALIBU_LSIOE_TXDATA);
		writel((dmux & ~MALIBU_LSIOE_DMUX_FUNCTION) | select,
		       pad + MALIBU_LSIOE_DMUX);
	}
	if (function == MALIBU_LSIOE_I2C || function == MALIBU_LSIOE_I3C) {
		/* Apply pad drive code matching I2C/I3C electrical configuration. */
		u32 drive = function == MALIBU_LSIOE_I3C ? 2 : 3;

		param = readl(pad + MALIBU_LSIOE_PARAM);
		param &= ~MALIBU_LSIOE_PARAM_DRIVE;
		param |= FIELD_PREP(MALIBU_LSIOE_PARAM_DRIVE, drive);
		writel(param, pad + MALIBU_LSIOE_PARAM);
	}
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
	return 0;
}

static const struct pinmux_ops malibu_lsioe_pinmux_ops = {
	.get_functions_count = malibu_lsioe_get_functions_count,
	.get_function_name = malibu_lsioe_get_function_name,
	.get_function_groups = malibu_lsioe_get_function_groups,
	.set_mux = malibu_lsioe_set_mux,
	.strict = true,
};

static int malibu_lsioe_pinconf_set(struct pinctrl_dev *pctldev, unsigned int pin,
				    unsigned long *configs, unsigned int num_configs)
{
	struct malibu_lsioe *lsioe = pinctrl_dev_get_drvdata(pctldev);
	u32 param_set = 0, tx_mask = 0, tx_set = 0;
	void __iomem *pad;
	unsigned int i;
	u32 tx;
	int ret;

	if (!malibu_lsioe_is_bus_pin(pin))
		return -EINVAL;
	for (i = 0; i < num_configs; i++) {
		u32 arg = pinconf_to_config_argument(configs[i]);

		switch (pinconf_to_config_param(configs[i])) {
		case PIN_CONFIG_BIAS_DISABLE:
			tx_mask |= MALIBU_LSIOE_TX_PULL;
			tx_set &= ~MALIBU_LSIOE_TX_PULL;
			break;
		case PIN_CONFIG_BIAS_PULL_UP:
			if (arg != 1)
				return -EINVAL;
			tx_mask |= MALIBU_LSIOE_TX_PULL;
			tx_set = (tx_set & ~MALIBU_LSIOE_TX_PULL) | MALIBU_LSIOE_TX_PULL_UP;
			break;
		case PIN_CONFIG_INPUT_ENABLE:
			if (arg != 1)
				return -EINVAL;
			param_set |= MALIBU_LSIOE_PARAM_INPUT;
			break;
		case PIN_CONFIG_OUTPUT_ENABLE:
			if (arg > 1)
				return -EINVAL;
			tx_mask |= MALIBU_LSIOE_TX_OUTPUT;
			tx_set = (tx_set & ~MALIBU_LSIOE_TX_OUTPUT) |
				 (arg ? MALIBU_LSIOE_TX_OUTPUT : 0);
			break;
		case PIN_CONFIG_LEVEL:
			if (arg != 1)
				return -EINVAL;
			tx_mask |= MALIBU_LSIOE_TX_OUTPUT | MALIBU_LSIOE_TX_VALUE;
			tx_set |= MALIBU_LSIOE_TX_OUTPUT | MALIBU_LSIOE_TX_VALUE;
			break;
		default:
			return -EOPNOTSUPP;
		}
	}

	pad = lsioe->base + pin * MALIBU_LSIOE_PAD_STRIDE;
	ret = pm_runtime_resume_and_get(lsioe->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	set_bit(pin, lsioe->active_mask);
	if (param_set)
		writel(readl(pad + MALIBU_LSIOE_PARAM) | param_set,
		       pad + MALIBU_LSIOE_PARAM);
	if (tx_mask) {
		tx = (readl(pad + MALIBU_LSIOE_TXDATA) & ~tx_mask) | tx_set;
		if (tx_set & MALIBU_LSIOE_TX_PULL_UP) {
			writel(tx & ~MALIBU_LSIOE_TX_PULL, pad + MALIBU_LSIOE_TXDATA);
			fsleep(10);
		}
		writel(tx, pad + MALIBU_LSIOE_TXDATA);
	}
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
	return 0;
}

static const struct pinconf_ops malibu_lsioe_pinconf_ops = {
	.is_generic = true,
	.pin_config_set = malibu_lsioe_pinconf_set,
};

static const struct pinctrl_desc malibu_lsioe_desc = {
	.name = "malibu-lsioe-i2c3",
	.owner = THIS_MODULE,
	.pins = malibu_lsioe_pins,
	.npins = ARRAY_SIZE(malibu_lsioe_pins),
	.pctlops = &malibu_lsioe_pinctrl_ops,
	.pmxops = &malibu_lsioe_pinmux_ops,
	.confops = &malibu_lsioe_pinconf_ops,
};

static int malibu_lsioe_gpio_request(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_lsioe *lsioe = gpiochip_get_data(gc);
	void __iomem *pad;
	u32 dmux;
	int ret;

	if (offset >= lsioe->ngpios)
		return -EINVAL;
	if (malibu_lsioe_is_bus_pin(offset))
		return -EBUSY;

	pad = lsioe->base + offset * MALIBU_LSIOE_PAD_STRIDE;
	ret = pm_runtime_resume_and_get(lsioe->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	set_bit(offset, lsioe->active_mask);
	dmux = readl(pad + MALIBU_LSIOE_DMUX);
	writel((dmux & ~MALIBU_LSIOE_DMUX_FUNCTION) | BIT(MALIBU_LSIOE_GPIO),
	       pad + MALIBU_LSIOE_DMUX);
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
	return 0;
}

static void malibu_lsioe_gpio_free(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_lsioe *lsioe = gpiochip_get_data(gc);
	void __iomem *pad = lsioe->base + offset * MALIBU_LSIOE_PAD_STRIDE;
	u32 tx;

	if (pm_runtime_resume_and_get(lsioe->dev) < 0)
		return;

	mutex_lock(&lsioe->lock);
	clear_bit(offset, lsioe->active_mask);
	lsioe->saved[offset].saved = false;
	tx = readl(pad + MALIBU_LSIOE_TXDATA);
	writel(tx & ~MALIBU_LSIOE_TX_OUTPUT, pad + MALIBU_LSIOE_TXDATA);
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
}

static int malibu_lsioe_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_lsioe *lsioe = gpiochip_get_data(gc);
	void __iomem *pad = lsioe->base + offset * MALIBU_LSIOE_PAD_STRIDE;
	bool output;
	int ret;

	ret = pm_runtime_resume_and_get(lsioe->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	output = readl(pad + MALIBU_LSIOE_TXDATA) & MALIBU_LSIOE_TX_OUTPUT;
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
	return output ? GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int malibu_lsioe_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_lsioe *lsioe = gpiochip_get_data(gc);
	void __iomem *pad = lsioe->base + offset * MALIBU_LSIOE_PAD_STRIDE;
	u32 dmux, tx, param;
	int ret;

	ret = pm_runtime_resume_and_get(lsioe->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	set_bit(offset, lsioe->active_mask);
	dmux = readl(pad + MALIBU_LSIOE_DMUX);
	writel((dmux & ~MALIBU_LSIOE_DMUX_FUNCTION) | BIT(MALIBU_LSIOE_GPIO),
	       pad + MALIBU_LSIOE_DMUX);
	tx = readl(pad + MALIBU_LSIOE_TXDATA);
	writel(tx & ~MALIBU_LSIOE_TX_OUTPUT, pad + MALIBU_LSIOE_TXDATA);
	param = readl(pad + MALIBU_LSIOE_PARAM);
	writel(param | MALIBU_LSIOE_PARAM_INPUT, pad + MALIBU_LSIOE_PARAM);
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
	return 0;
}

static int malibu_lsioe_gpio_direction_output(struct gpio_chip *gc,
					      unsigned int offset, int value)
{
	struct malibu_lsioe *lsioe = gpiochip_get_data(gc);
	void __iomem *pad = lsioe->base + offset * MALIBU_LSIOE_PAD_STRIDE;
	u32 dmux, tx;
	int ret;

	ret = pm_runtime_resume_and_get(lsioe->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	set_bit(offset, lsioe->active_mask);
	dmux = readl(pad + MALIBU_LSIOE_DMUX);
	writel((dmux & ~MALIBU_LSIOE_DMUX_FUNCTION) | BIT(MALIBU_LSIOE_GPIO),
	       pad + MALIBU_LSIOE_DMUX);
	tx = readl(pad + MALIBU_LSIOE_TXDATA);
	tx = (tx & ~MALIBU_LSIOE_TX_VALUE) | MALIBU_LSIOE_TX_OUTPUT;
	if (value)
		tx |= MALIBU_LSIOE_TX_VALUE;
	writel(tx, pad + MALIBU_LSIOE_TXDATA);
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
	return 0;
}

static int malibu_lsioe_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_lsioe *lsioe = gpiochip_get_data(gc);
	void __iomem *pad = lsioe->base + offset * MALIBU_LSIOE_PAD_STRIDE;
	u32 tx, val;
	int ret;

	ret = pm_runtime_resume_and_get(lsioe->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	clear_bit(offset, lsioe->active_mask);
	lsioe->saved[offset].saved = false;
	tx = readl(pad + MALIBU_LSIOE_TXDATA);
	if (tx & MALIBU_LSIOE_TX_OUTPUT)
		val = !!(tx & MALIBU_LSIOE_TX_VALUE);
	else
		val = !!(readl(pad + MALIBU_LSIOE_RXDATA) & MALIBU_LSIOE_RX_VALUE);
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
	return val;
}

static int malibu_lsioe_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct malibu_lsioe *lsioe = gpiochip_get_data(gc);
	void __iomem *pad = lsioe->base + offset * MALIBU_LSIOE_PAD_STRIDE;
	u32 tx;
	int ret;

	ret = pm_runtime_resume_and_get(lsioe->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	clear_bit(offset, lsioe->active_mask);
	lsioe->saved[offset].saved = false;
	tx = readl(pad + MALIBU_LSIOE_TXDATA);
	tx &= ~MALIBU_LSIOE_TX_VALUE;
	if (value)
		tx |= MALIBU_LSIOE_TX_VALUE;
	writel(tx, pad + MALIBU_LSIOE_TXDATA);
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(lsioe->dev);
	return 0;
}

static int malibu_lsioe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct malibu_lsioe *lsioe;
	struct pinctrl_dev *pctldev;
	struct resource *res;
	int ret;

	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "missing LSIOE CSR power domain\n");
	lsioe = devm_kzalloc(dev, sizeof(*lsioe), GFP_KERNEL);
	if (!lsioe)
		return -ENOMEM;
	lsioe->dev = dev;
	platform_set_drvdata(pdev, lsioe);
	mutex_init(&lsioe->lock);
	lsioe->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(lsioe->base))
		return PTR_ERR(lsioe->base);
	if (resource_size(res) < MALIBU_LSIOE_I2C4_SDA * MALIBU_LSIOE_PAD_STRIDE +
				 MALIBU_LSIOE_TXDATA + sizeof(u32))
		return dev_err_probe(dev, -EINVAL, "LSIOE pad range is too small\n");
	lsioe->ngpios = min_t(unsigned int,
			      resource_size(res) / MALIBU_LSIOE_PAD_STRIDE,
			      MALIBU_LSIOE_MAX_GPIOS);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	pm_runtime_set_autosuspend_delay(dev, MALIBU_LSIOE_CSR_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);

	pctldev = devm_pinctrl_register(dev, &malibu_lsioe_desc, lsioe);
	if (IS_ERR(pctldev))
		return PTR_ERR(pctldev);

	if (of_property_present(dev->of_node, "gpio-controller") && lsioe->ngpios) {
		lsioe->gc.label = dev_name(dev);
		lsioe->gc.parent = dev;
		lsioe->gc.owner = THIS_MODULE;
		lsioe->gc.base = -1;
		lsioe->gc.ngpio = lsioe->ngpios;
		lsioe->gc.can_sleep = true;
		lsioe->gc.request = malibu_lsioe_gpio_request;
		lsioe->gc.free = malibu_lsioe_gpio_free;
		lsioe->gc.get_direction = malibu_lsioe_gpio_get_direction;
		lsioe->gc.direction_input = malibu_lsioe_gpio_direction_input;
		lsioe->gc.direction_output = malibu_lsioe_gpio_direction_output;
		lsioe->gc.get = malibu_lsioe_gpio_get;
		lsioe->gc.set = malibu_lsioe_gpio_set;
		ret = devm_gpiochip_add_data(dev, &lsioe->gc, lsioe);
		if (ret)
			return ret;
	}

	pm_runtime_mark_last_busy(dev);
	pm_runtime_idle(dev);
	return 0;
}

static int malibu_lsioe_suspend_late(struct device *dev)
{
	struct malibu_lsioe *lsioe = dev_get_drvdata(dev);
	unsigned int pin;
	int ret;

	if (!lsioe || bitmap_empty(lsioe->active_mask, lsioe->ngpios))
		return 0;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	for_each_set_bit(pin, lsioe->active_mask, lsioe->ngpios) {
		void __iomem *pad = lsioe->base + pin * MALIBU_LSIOE_PAD_STRIDE;

		lsioe->saved[pin].param = readl(pad + MALIBU_LSIOE_PARAM);
		lsioe->saved[pin].dmux = readl(pad + MALIBU_LSIOE_DMUX);
		lsioe->saved[pin].txdata = readl(pad + MALIBU_LSIOE_TXDATA);
		lsioe->saved[pin].saved = true;
	}
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_sync_suspend(dev);
	return 0;
}

static int malibu_lsioe_resume_early(struct device *dev)
{
	struct malibu_lsioe *lsioe = dev_get_drvdata(dev);
	unsigned int pin;
	int ret;

	if (!lsioe || bitmap_empty(lsioe->active_mask, lsioe->ngpios))
		return 0;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	mutex_lock(&lsioe->lock);
	for_each_set_bit(pin, lsioe->active_mask, lsioe->ngpios) {
		void __iomem *pad = lsioe->base + pin * MALIBU_LSIOE_PAD_STRIDE;

		if (!lsioe->saved[pin].saved)
			continue;
		writel(lsioe->saved[pin].param, pad + MALIBU_LSIOE_PARAM);
		writel(lsioe->saved[pin].txdata, pad + MALIBU_LSIOE_TXDATA);
		writel(lsioe->saved[pin].dmux, pad + MALIBU_LSIOE_DMUX);
	}
	mutex_unlock(&lsioe->lock);
	pm_runtime_put_autosuspend(dev);
	return 0;
}

static const struct dev_pm_ops malibu_lsioe_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(malibu_lsioe_suspend_late, malibu_lsioe_resume_early)
};

static const struct of_device_id malibu_lsioe_of_match[] = {
	{ .compatible = "google,malibu-lsioe-i2c3-pinctrl" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_lsioe_of_match);

static struct platform_driver malibu_lsioe_driver = {
	.probe = malibu_lsioe_probe,
	.driver = {
		.name = "malibu-lsioe-i2c3",
		.of_match_table = malibu_lsioe_of_match,
		.pm = pm_sleep_ptr(&malibu_lsioe_pm_ops),
	},
};
module_platform_driver(malibu_lsioe_driver);

MODULE_DESCRIPTION("Google Malibu LSIOE I2C3 pad control");
MODULE_LICENSE("GPL");
