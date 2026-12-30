// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G6 (Malibu) pad, GPIO and interrupt controller
 *
 * Every pad has its own 4 KiB page with the same PARAM, DMUX, TXDATA, RXDATA
 * and interrupt registers.
 *
 * The register layout comes from Google's pinctrl driver for this SoC:
 * Copyright 2022-2023 Google LLC
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/driver.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdesc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>

#define MALIBU_PIN_PAD_STRIDE		0x1000
#define MALIBU_PIN_REG_WINDOW		0x30

#define MALIBU_PIN_PARAM		0x00
#define MALIBU_PIN_DMUX			0x04
#define MALIBU_PIN_TXDATA		0x08
#define MALIBU_PIN_RXDATA		0x1c
#define MALIBU_PIN_ISR			0x20
#define MALIBU_PIN_ISROVF		0x24
#define MALIBU_PIN_IER			0x28
#define MALIBU_PIN_IMR			0x2c

#define MALIBU_PIN_PARAM_DRIVE		GENMASK(3, 0)
#define MALIBU_PIN_PARAM_INPUT		BIT(8)
#define MALIBU_PIN_DMUX_FUNC		GENMASK(8, 0)
#define MALIBU_PIN_DMUX_GPIO		BIT(0)
#define MALIBU_PIN_TX_PULL		GENMASK(1, 0)
#define MALIBU_PIN_TX_PULL_DOWN		1
#define MALIBU_PIN_TX_PULL_UP		2
#define MALIBU_PIN_TX_VALUE		BIT(2)
#define MALIBU_PIN_TX_OUTPUT		BIT(3)
#define MALIBU_PIN_RX_VALUE		BIT(0)
#define MALIBU_PIN_RX_TRIGGER		GENMASK(3, 1)
#define MALIBU_PIN_TRIG_EDGE_RISING	1
#define MALIBU_PIN_TRIG_EDGE_FALLING	2
#define MALIBU_PIN_TRIG_EDGE_BOTH	3
#define MALIBU_PIN_TRIG_LEVEL_LOW	4
#define MALIBU_PIN_TRIG_LEVEL_HIGH	5

/* A pad has to float this long before a pull is turned on */
#define MALIBU_PIN_PULL_SETTLE_US	10

#define MALIBU_PIN_AUTOSUSPEND_MS	200

struct malibu_pinctrl {
	struct device *dev;
	void __iomem *base;
	raw_spinlock_t lock; /* Serializes pad register updates */
	struct pinctrl_desc desc;
	struct pinctrl_pin_desc *pins;
	const char **groups;
	unsigned int *pad_ids;
	unsigned int npins;
	u32 *irq_pads;
	unsigned int num_irq_pads;
	struct gpio_chip gc;
	bool has_pm_domain;
	bool has_gpio_ranges;
};

static const char * const malibu_pinctrl_functions[] = {
	"gpio",
	"func1",
	"func2",
	"func3",
};

static inline void __iomem *malibu_pin_reg(struct malibu_pinctrl *pctl,
					   unsigned int pin, unsigned int reg)
{
	return pctl->base + pin * MALIBU_PIN_PAD_STRIDE + reg;
}

static void malibu_pin_update(struct malibu_pinctrl *pctl, unsigned int pin,
			      unsigned int reg, u32 mask, u32 value)
{
	void __iomem *addr = malibu_pin_reg(pctl, pin, reg);
	u32 old = readl(addr);
	u32 next = (old & ~mask) | (value & mask);

	if (old != next)
		writel(next, addr);
}

static int malibu_pinctrl_pm_get(struct malibu_pinctrl *pctl)
{
	if (!pctl->has_pm_domain)
		return 0;
	return pm_runtime_resume_and_get(pctl->dev);
}

static void malibu_pinctrl_pm_put(struct malibu_pinctrl *pctl)
{
	if (pctl->has_pm_domain)
		pm_runtime_put_autosuspend(pctl->dev);
}

static int malibu_pinctrl_get_groups_count(struct pinctrl_dev *pctldev)
{
	struct malibu_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	return pctl->npins;
}

static const char *malibu_pinctrl_get_group_name(struct pinctrl_dev *pctldev,
						 unsigned int group)
{
	struct malibu_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	return pctl->groups[group];
}

static int malibu_pinctrl_get_group_pins(struct pinctrl_dev *pctldev,
					 unsigned int group,
					 const unsigned int **pins,
					 unsigned int *npins)
{
	struct malibu_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	*pins = &pctl->pad_ids[group];
	*npins = 1;
	return 0;
}

static const struct pinctrl_ops malibu_pinctrl_ops = {
	.get_groups_count = malibu_pinctrl_get_groups_count,
	.get_group_name = malibu_pinctrl_get_group_name,
	.get_group_pins = malibu_pinctrl_get_group_pins,
	.dt_node_to_map = pinconf_generic_dt_node_to_map_pin,
	.dt_free_map = pinconf_generic_dt_free_map,
};

static int malibu_pinctrl_get_functions_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(malibu_pinctrl_functions);
}

static const char *malibu_pinctrl_get_function_name(struct pinctrl_dev *pctldev,
						    unsigned int function)
{
	return malibu_pinctrl_functions[function];
}

static int malibu_pinctrl_get_function_groups(struct pinctrl_dev *pctldev,
					      unsigned int function,
					      const char * const **groups,
					      unsigned int *num_groups)
{
	struct malibu_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	*groups = pctl->groups;
	*num_groups = pctl->npins;
	return 0;
}

static bool malibu_pinctrl_function_is_gpio(struct pinctrl_dev *pctldev,
					    unsigned int function)
{
	return function == 0;
}

static int malibu_pinctrl_set_mux(struct pinctrl_dev *pctldev,
				  unsigned int function, unsigned int group)
{
	struct malibu_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	unsigned long flags;
	int ret;

	if (function >= ARRAY_SIZE(malibu_pinctrl_functions) ||
	    group >= pctl->npins)
		return -EINVAL;

	ret = malibu_pinctrl_pm_get(pctl);
	if (ret < 0)
		return ret;

	raw_spin_lock_irqsave(&pctl->lock, flags);
	malibu_pin_update(pctl, group, MALIBU_PIN_DMUX, MALIBU_PIN_DMUX_FUNC,
			  BIT(function));
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	malibu_pinctrl_pm_put(pctl);
	return 0;
}

static int malibu_pinctrl_gpio_request_enable(struct pinctrl_dev *pctldev,
					      struct pinctrl_gpio_range *range,
					      unsigned int pin)
{
	struct malibu_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	unsigned long flags;
	int ret;

	if (pin >= pctl->npins)
		return -EINVAL;

	ret = malibu_pinctrl_pm_get(pctl);
	if (ret < 0)
		return ret;

	raw_spin_lock_irqsave(&pctl->lock, flags);
	malibu_pin_update(pctl, pin, MALIBU_PIN_DMUX, MALIBU_PIN_DMUX_FUNC,
			  MALIBU_PIN_DMUX_GPIO);
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	malibu_pinctrl_pm_put(pctl);
	return 0;
}

static const struct pinmux_ops malibu_pinmux_ops = {
	.get_functions_count = malibu_pinctrl_get_functions_count,
	.get_function_name = malibu_pinctrl_get_function_name,
	.get_function_groups = malibu_pinctrl_get_function_groups,
	.function_is_gpio = malibu_pinctrl_function_is_gpio,
	.set_mux = malibu_pinctrl_set_mux,
	.gpio_request_enable = malibu_pinctrl_gpio_request_enable,
	.strict = true,
};

static int malibu_pinctrl_pinconf_set(struct pinctrl_dev *pctldev,
				      unsigned int pin, unsigned long *configs,
				      unsigned int num_configs)
{
	struct malibu_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	u32 param_mask = 0, param_val = 0, tx_mask = 0, tx_val = 0;
	unsigned long flags;
	unsigned int i;
	int ret;

	if (pin >= pctl->npins)
		return -EINVAL;

	for (i = 0; i < num_configs; i++) {
		u32 arg = pinconf_to_config_argument(configs[i]);

		switch (pinconf_to_config_param(configs[i])) {
		case PIN_CONFIG_BIAS_DISABLE:
			tx_mask |= MALIBU_PIN_TX_PULL;
			tx_val &= ~MALIBU_PIN_TX_PULL;
			break;
		case PIN_CONFIG_BIAS_PULL_UP:
			tx_mask |= MALIBU_PIN_TX_PULL;
			tx_val &= ~MALIBU_PIN_TX_PULL;
			tx_val |= FIELD_PREP(MALIBU_PIN_TX_PULL,
					     MALIBU_PIN_TX_PULL_UP);
			break;
		case PIN_CONFIG_BIAS_PULL_DOWN:
			tx_mask |= MALIBU_PIN_TX_PULL;
			tx_val &= ~MALIBU_PIN_TX_PULL;
			tx_val |= FIELD_PREP(MALIBU_PIN_TX_PULL,
					     MALIBU_PIN_TX_PULL_DOWN);
			break;
		case PIN_CONFIG_DRIVE_STRENGTH:
			if (arg > FIELD_MAX(MALIBU_PIN_PARAM_DRIVE))
				return -EINVAL;
			param_mask |= MALIBU_PIN_PARAM_DRIVE;
			param_val = (param_val & ~MALIBU_PIN_PARAM_DRIVE) |
				    FIELD_PREP(MALIBU_PIN_PARAM_DRIVE, arg);
			break;
		case PIN_CONFIG_INPUT_ENABLE:
			param_mask |= MALIBU_PIN_PARAM_INPUT;
			if (arg)
				param_val |= MALIBU_PIN_PARAM_INPUT;
			else
				param_val &= ~MALIBU_PIN_PARAM_INPUT;
			break;
		case PIN_CONFIG_OUTPUT_ENABLE:
			tx_mask |= MALIBU_PIN_TX_OUTPUT;
			if (arg)
				tx_val |= MALIBU_PIN_TX_OUTPUT;
			else
				tx_val &= ~MALIBU_PIN_TX_OUTPUT;
			break;
		case PIN_CONFIG_LEVEL:
			tx_mask |= MALIBU_PIN_TX_OUTPUT | MALIBU_PIN_TX_VALUE;
			tx_val |= MALIBU_PIN_TX_OUTPUT;
			if (arg)
				tx_val |= MALIBU_PIN_TX_VALUE;
			else
				tx_val &= ~MALIBU_PIN_TX_VALUE;
			break;
		default:
			return -EOPNOTSUPP;
		}
	}

	ret = malibu_pinctrl_pm_get(pctl);
	if (ret < 0)
		return ret;

	if (param_mask) {
		raw_spin_lock_irqsave(&pctl->lock, flags);
		malibu_pin_update(pctl, pin, MALIBU_PIN_PARAM, param_mask, param_val);
		raw_spin_unlock_irqrestore(&pctl->lock, flags);
	}
	if (tx_mask) {
		u32 pull = tx_val & MALIBU_PIN_TX_PULL;
		u32 tx = readl(malibu_pin_reg(pctl, pin, MALIBU_PIN_TXDATA));

		if (pull && (tx & MALIBU_PIN_TX_PULL) != pull) {
			raw_spin_lock_irqsave(&pctl->lock, flags);
			malibu_pin_update(pctl, pin, MALIBU_PIN_TXDATA,
					  MALIBU_PIN_TX_PULL, 0);
			raw_spin_unlock_irqrestore(&pctl->lock, flags);
			fsleep(MALIBU_PIN_PULL_SETTLE_US);
		}
		raw_spin_lock_irqsave(&pctl->lock, flags);
		malibu_pin_update(pctl, pin, MALIBU_PIN_TXDATA, tx_mask, tx_val);
		raw_spin_unlock_irqrestore(&pctl->lock, flags);
	}

	malibu_pinctrl_pm_put(pctl);
	return 0;
}

static const struct pinconf_ops malibu_pinconf_ops = {
	.is_generic = true,
	.pin_config_set = malibu_pinctrl_pinconf_set,
};

static int malibu_gpio_request(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);

	if (pctl->has_gpio_ranges)
		return gpiochip_generic_request(gc, offset);
	return 0;
}

static void malibu_gpio_free(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);

	if (pctl->has_gpio_ranges)
		gpiochip_generic_free(gc, offset);
}

static int malibu_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	bool output;
	int ret;

	ret = malibu_pinctrl_pm_get(pctl);
	if (ret < 0)
		return ret;

	output = readl(malibu_pin_reg(pctl, offset, MALIBU_PIN_TXDATA)) &
		 MALIBU_PIN_TX_OUTPUT;
	malibu_pinctrl_pm_put(pctl);

	return output ? GPIO_LINE_DIRECTION_OUT : GPIO_LINE_DIRECTION_IN;
}

static int malibu_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	unsigned long flags;
	int ret;

	ret = malibu_pinctrl_pm_get(pctl);
	if (ret < 0)
		return ret;

	raw_spin_lock_irqsave(&pctl->lock, flags);
	if (!pctl->has_gpio_ranges)
		malibu_pin_update(pctl, offset, MALIBU_PIN_DMUX,
				  MALIBU_PIN_DMUX_FUNC, MALIBU_PIN_DMUX_GPIO);
	malibu_pin_update(pctl, offset, MALIBU_PIN_TXDATA, MALIBU_PIN_TX_OUTPUT, 0);
	malibu_pin_update(pctl, offset, MALIBU_PIN_PARAM,
			  MALIBU_PIN_PARAM_INPUT, MALIBU_PIN_PARAM_INPUT);
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	malibu_pinctrl_pm_put(pctl);
	return 0;
}

static int malibu_gpio_direction_output(struct gpio_chip *gc,
					unsigned int offset, int value)
{
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	u32 tx = MALIBU_PIN_TX_OUTPUT | (value ? MALIBU_PIN_TX_VALUE : 0);
	unsigned long flags;
	int ret;

	ret = malibu_pinctrl_pm_get(pctl);
	if (ret < 0)
		return ret;

	raw_spin_lock_irqsave(&pctl->lock, flags);
	if (!pctl->has_gpio_ranges)
		malibu_pin_update(pctl, offset, MALIBU_PIN_DMUX,
				  MALIBU_PIN_DMUX_FUNC, MALIBU_PIN_DMUX_GPIO);
	malibu_pin_update(pctl, offset, MALIBU_PIN_TXDATA,
			  MALIBU_PIN_TX_OUTPUT | MALIBU_PIN_TX_VALUE, tx);
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	malibu_pinctrl_pm_put(pctl);
	return 0;
}

static int malibu_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	int ret;

	ret = malibu_pinctrl_pm_get(pctl);
	if (ret < 0)
		return ret;

	ret = !!(readl(malibu_pin_reg(pctl, offset, MALIBU_PIN_RXDATA)) &
		 MALIBU_PIN_RX_VALUE);
	malibu_pinctrl_pm_put(pctl);
	return ret;
}

static int malibu_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	unsigned long flags;
	int ret;

	ret = malibu_pinctrl_pm_get(pctl);
	if (ret < 0)
		return ret;

	raw_spin_lock_irqsave(&pctl->lock, flags);
	malibu_pin_update(pctl, offset, MALIBU_PIN_TXDATA, MALIBU_PIN_TX_VALUE,
			  value ? MALIBU_PIN_TX_VALUE : 0);
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	malibu_pinctrl_pm_put(pctl);
	return 0;
}

static int malibu_pinctrl_irq_set_type(struct irq_data *data, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	unsigned int hwirq = irqd_to_hwirq(data);
	unsigned long flags;
	u32 trig;

	switch (type & IRQ_TYPE_SENSE_MASK) {
	case IRQ_TYPE_EDGE_RISING:
		trig = MALIBU_PIN_TRIG_EDGE_RISING;
		break;
	case IRQ_TYPE_EDGE_FALLING:
		trig = MALIBU_PIN_TRIG_EDGE_FALLING;
		break;
	case IRQ_TYPE_EDGE_BOTH:
		trig = MALIBU_PIN_TRIG_EDGE_BOTH;
		break;
	case IRQ_TYPE_LEVEL_LOW:
		trig = MALIBU_PIN_TRIG_LEVEL_LOW;
		break;
	case IRQ_TYPE_LEVEL_HIGH:
		trig = MALIBU_PIN_TRIG_LEVEL_HIGH;
		break;
	default:
		return -EINVAL;
	}

	raw_spin_lock_irqsave(&pctl->lock, flags);
	if (!pctl->has_gpio_ranges) {
		malibu_pin_update(pctl, hwirq, MALIBU_PIN_DMUX,
				  MALIBU_PIN_DMUX_FUNC, MALIBU_PIN_DMUX_GPIO);
		malibu_pin_update(pctl, hwirq, MALIBU_PIN_TXDATA,
				  MALIBU_PIN_TX_OUTPUT, 0);
		malibu_pin_update(pctl, hwirq, MALIBU_PIN_PARAM,
				  MALIBU_PIN_PARAM_INPUT,
				  MALIBU_PIN_PARAM_INPUT);
	}
	malibu_pin_update(pctl, hwirq, MALIBU_PIN_RXDATA,
			  MALIBU_PIN_RX_TRIGGER,
			  FIELD_PREP(MALIBU_PIN_RX_TRIGGER, trig));
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	if (type & IRQ_TYPE_LEVEL_MASK)
		irq_set_handler_locked(data, handle_level_irq);
	else
		irq_set_handler_locked(data, handle_edge_irq);

	return 0;
}

/*
 * Some pads also interrupt another processor, which may turn on the interrupt
 * of a pad that Linux does not use. The pad has only one mask, so keep such an
 * interrupt away from Linux at the parent.
 */
static void malibu_pinctrl_set_parent(struct malibu_pinctrl *pctl,
				      unsigned int pin, bool enable)
{
	unsigned int i;

	for (i = 0; i < pctl->num_irq_pads; i++) {
		struct irq_data *parent;

		if (pctl->irq_pads[i] != pin)
			continue;

		parent = irq_get_irq_data(pctl->gc.irq.parents[i]);
		if (!parent)
			return;
		if (enable && parent->chip->irq_unmask)
			parent->chip->irq_unmask(parent);
		else if (!enable && parent->chip->irq_mask)
			parent->chip->irq_mask(parent);
		return;
	}
}

static void malibu_pinctrl_irq_clear(struct malibu_pinctrl *pctl,
				     unsigned int pin)
{
	writel(1, malibu_pin_reg(pctl, pin, MALIBU_PIN_ISR));
	writel(1, malibu_pin_reg(pctl, pin, MALIBU_PIN_ISROVF));
}

static void malibu_pinctrl_irq_off(struct malibu_pinctrl *pctl,
				   unsigned int pin)
{
	writel(0, malibu_pin_reg(pctl, pin, MALIBU_PIN_IMR));
	writel(0, malibu_pin_reg(pctl, pin, MALIBU_PIN_IER));
}

static void malibu_pinctrl_irq_enable(struct irq_data *data)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	unsigned int hwirq = irqd_to_hwirq(data);
	unsigned long flags;

	gpiochip_enable_irq(gc, hwirq);

	raw_spin_lock_irqsave(&pctl->lock, flags);
	malibu_pinctrl_irq_clear(pctl, hwirq);
	writel(1, malibu_pin_reg(pctl, hwirq, MALIBU_PIN_IER));
	writel(1, malibu_pin_reg(pctl, hwirq, MALIBU_PIN_IMR));
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	malibu_pinctrl_set_parent(pctl, hwirq, true);
}

static void malibu_pinctrl_irq_disable(struct irq_data *data)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	unsigned int hwirq = irqd_to_hwirq(data);
	unsigned long flags;

	malibu_pinctrl_set_parent(pctl, hwirq, false);

	raw_spin_lock_irqsave(&pctl->lock, flags);
	malibu_pinctrl_irq_off(pctl, hwirq);
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	gpiochip_disable_irq(gc, hwirq);
}

static void malibu_pinctrl_irq_mask(struct irq_data *data)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	unsigned int hwirq = irqd_to_hwirq(data);
	unsigned long flags;

	raw_spin_lock_irqsave(&pctl->lock, flags);
	writel(0, malibu_pin_reg(pctl, hwirq, MALIBU_PIN_IMR));
	raw_spin_unlock_irqrestore(&pctl->lock, flags);

	gpiochip_disable_irq(gc, hwirq);
}

static void malibu_pinctrl_irq_unmask(struct irq_data *data)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	unsigned int hwirq = irqd_to_hwirq(data);
	unsigned long flags;

	gpiochip_enable_irq(gc, hwirq);

	raw_spin_lock_irqsave(&pctl->lock, flags);
	/*
	 * A level that was still active when it was acked is latched again. Do
	 * not clear edges here: one that arrived while masked would be lost.
	 */
	if (irqd_is_level_type(data))
		malibu_pinctrl_irq_clear(pctl, hwirq);
	writel(1, malibu_pin_reg(pctl, hwirq, MALIBU_PIN_IMR));
	raw_spin_unlock_irqrestore(&pctl->lock, flags);
}

static void malibu_pinctrl_irq_ack(struct irq_data *data)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);

	malibu_pinctrl_irq_clear(pctl, irqd_to_hwirq(data));
}

static const struct irq_chip malibu_pinctrl_irqchip = {
	.name = "malibu-pinctrl",
	.irq_ack = malibu_pinctrl_irq_ack,
	.irq_enable = malibu_pinctrl_irq_enable,
	.irq_disable = malibu_pinctrl_irq_disable,
	.irq_mask = malibu_pinctrl_irq_mask,
	.irq_unmask = malibu_pinctrl_irq_unmask,
	.irq_set_type = malibu_pinctrl_irq_set_type,
	.flags = IRQCHIP_IMMUTABLE | IRQCHIP_MASK_ON_SUSPEND |
		 IRQCHIP_SKIP_SET_WAKE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static void malibu_pinctrl_handle_pin(struct malibu_pinctrl *pctl,
				      unsigned int pin)
{
	unsigned long flags;

	if (!generic_handle_domain_irq(pctl->gc.irq.domain, pin))
		return;

	/* Nothing in Linux uses this interrupt */
	malibu_pinctrl_set_parent(pctl, pin, false);

	raw_spin_lock_irqsave(&pctl->lock, flags);
	malibu_pinctrl_irq_off(pctl, pin);
	malibu_pinctrl_irq_clear(pctl, pin);
	raw_spin_unlock_irqrestore(&pctl->lock, flags);
}

static void malibu_pinctrl_irq_handler(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct malibu_pinctrl *pctl = gpiochip_get_data(gc);
	struct irq_chip *parent = irq_desc_get_chip(desc);
	unsigned int irq = irq_desc_get_irq(desc);
	unsigned int i;

	chained_irq_enter(parent, desc);

	if (pctl->num_irq_pads) {
		for (i = 0; i < pctl->num_irq_pads; i++) {
			if (gc->irq.parents[i] == irq) {
				malibu_pinctrl_handle_pin(pctl, pctl->irq_pads[i]);
				break;
			}
		}
	} else {
		for (i = 0; i < pctl->npins; i++) {
			if (!gpiochip_line_is_valid(gc, i))
				continue;
			if (readl(malibu_pin_reg(pctl, i, MALIBU_PIN_ISR)) &
			    readl(malibu_pin_reg(pctl, i, MALIBU_PIN_IMR)))
				malibu_pinctrl_handle_pin(pctl, i);
		}
	}

	chained_irq_exit(parent, desc);
}

static int malibu_pinctrl_init_pins(struct malibu_pinctrl *pctl)
{
	unsigned int i;

	pctl->pins = devm_kcalloc(pctl->dev, pctl->npins, sizeof(*pctl->pins),
				  GFP_KERNEL);
	pctl->groups = devm_kcalloc(pctl->dev, pctl->npins,
				    sizeof(*pctl->groups), GFP_KERNEL);
	pctl->pad_ids = devm_kcalloc(pctl->dev, pctl->npins,
				     sizeof(*pctl->pad_ids), GFP_KERNEL);
	if (!pctl->pins || !pctl->groups || !pctl->pad_ids)
		return -ENOMEM;

	for (i = 0; i < pctl->npins; i++) {
		char *name = devm_kasprintf(pctl->dev, GFP_KERNEL, "PAD%u", i);

		if (!name)
			return -ENOMEM;
		pctl->pins[i].number = i;
		pctl->pins[i].name = name;
		pctl->groups[i] = name;
		pctl->pad_ids[i] = i;
	}
	return 0;
}

static int malibu_pinctrl_init_irq(struct platform_device *pdev,
				   struct malibu_pinctrl *pctl)
{
	struct device *dev = &pdev->dev;
	struct gpio_irq_chip *girq = &pctl->gc.irq;
	int count, i, ret;

	if (!of_property_present(dev->of_node, "interrupt-controller"))
		return 0;

	if (of_property_present(dev->of_node, "google,irq-pad-mapping")) {
		/* The pads must be reachable from hard interrupt context */
		if (pctl->has_pm_domain)
			return dev_err_probe(dev, -EINVAL,
					     "interrupts need an always-on pad block\n");

		count = platform_irq_count(pdev);
		if (count <= 0)
			return count ?: -EINVAL;
		if (of_property_count_u32_elems(dev->of_node,
						"google,irq-pad-mapping") != count)
			return dev_err_probe(dev, -EINVAL,
					     "google,irq-pad-mapping count mismatch\n");

		pctl->irq_pads = devm_kcalloc(dev, count, sizeof(*pctl->irq_pads),
					      GFP_KERNEL);
		girq->parents = devm_kcalloc(dev, count, sizeof(*girq->parents),
					     GFP_KERNEL);
		if (!pctl->irq_pads || !girq->parents)
			return -ENOMEM;

		ret = of_property_read_u32_array(dev->of_node,
						 "google,irq-pad-mapping",
						 pctl->irq_pads, count);
		if (ret)
			return ret;

		for (i = 0; i < count; i++) {
			int irq;

			if (pctl->irq_pads[i] >= pctl->npins)
				return dev_err_probe(dev, -EINVAL,
						     "IRQ pad %u out of range\n",
						     pctl->irq_pads[i]);
			irq = platform_get_irq(pdev, i);
			if (irq < 0)
				return irq;
			girq->parents[i] = irq;
		}

		/*
		 * gpiolib unmasks the parents. Drop what the bootloader left
		 * behind first.
		 */
		for (i = 0; i < count; i++) {
			malibu_pinctrl_irq_off(pctl, pctl->irq_pads[i]);
			malibu_pinctrl_irq_clear(pctl, pctl->irq_pads[i]);
		}

		pctl->num_irq_pads = count;
		girq->num_parents = count;
	} else {
		int parent_irq = platform_get_irq_optional(pdev, 0);

		if (parent_irq < 0 && parent_irq != -ENXIO)
			return parent_irq;
		if (parent_irq <= 0)
			return 0;

		girq->parents = devm_kcalloc(dev, 1, sizeof(*girq->parents),
					     GFP_KERNEL);
		if (!girq->parents)
			return -ENOMEM;
		girq->parents[0] = parent_irq;
		girq->num_parents = 1;
	}

	gpio_irq_chip_set_chip(girq, &malibu_pinctrl_irqchip);
	girq->parent_handler = malibu_pinctrl_irq_handler;
	girq->default_type = IRQ_TYPE_NONE;
	girq->handler = handle_bad_irq;
	return 0;
}

static int malibu_pinctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct malibu_pinctrl *pctl;
	struct pinctrl_dev *pctldev;
	struct resource *res;
	unsigned int max_pins;
	int ret;

	pctl = devm_kzalloc(dev, sizeof(*pctl), GFP_KERNEL);
	if (!pctl)
		return -ENOMEM;

	pctl->dev = dev;
	raw_spin_lock_init(&pctl->lock);
	pctl->has_pm_domain = !!dev->pm_domain;
	pctl->has_gpio_ranges = of_property_present(dev->of_node, "gpio-ranges");

	pctl->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(pctl->base))
		return PTR_ERR(pctl->base);

	if (resource_size(res) < MALIBU_PIN_REG_WINDOW)
		return dev_err_probe(dev, -EINVAL, "pad register range too small\n");

	max_pins = resource_size(res) / MALIBU_PIN_PAD_STRIDE;
	if (!max_pins)
		max_pins = 1;
	pctl->npins = min_t(unsigned int, max_pins,
			    (uintptr_t)of_device_get_match_data(dev));

	ret = malibu_pinctrl_init_pins(pctl);
	if (ret)
		return ret;

	if (pctl->has_pm_domain) {
		ret = devm_pm_runtime_enable(dev);
		if (ret)
			return ret;
		pm_runtime_set_autosuspend_delay(dev, MALIBU_PIN_AUTOSUSPEND_MS);
		pm_runtime_use_autosuspend(dev);
	}

	pctl->desc.name = dev_name(dev);
	pctl->desc.pins = pctl->pins;
	pctl->desc.npins = pctl->npins;
	pctl->desc.pctlops = &malibu_pinctrl_ops;
	pctl->desc.pmxops = &malibu_pinmux_ops;
	pctl->desc.confops = &malibu_pinconf_ops;
	pctl->desc.owner = THIS_MODULE;
	pctl->desc.link_consumers = true;

	ret = devm_pinctrl_register_and_init(dev, &pctl->desc, pctl, &pctldev);
	if (ret)
		return ret;

	ret = pinctrl_enable(pctldev);
	if (ret)
		return ret;

	pctl->gc.label = dev_name(dev);
	pctl->gc.parent = dev;
	pctl->gc.owner = THIS_MODULE;
	pctl->gc.base = -1;
	pctl->gc.ngpio = pctl->npins;
	pctl->gc.can_sleep = pctl->has_pm_domain;
	pctl->gc.request = malibu_gpio_request;
	pctl->gc.free = malibu_gpio_free;
	pctl->gc.get_direction = malibu_gpio_get_direction;
	pctl->gc.direction_input = malibu_gpio_direction_input;
	pctl->gc.direction_output = malibu_gpio_direction_output;
	pctl->gc.get = malibu_gpio_get;
	pctl->gc.set = malibu_gpio_set;

	ret = malibu_pinctrl_init_irq(pdev, pctl);
	if (ret)
		return ret;

	ret = devm_gpiochip_add_data(dev, &pctl->gc, pctl);
	if (ret)
		return ret;

	if (pctl->has_pm_domain) {
		pm_runtime_mark_last_busy(dev);
		pm_runtime_idle(dev);
	}
	return 0;
}

/* The match data is the number of pads */
static const struct of_device_id malibu_pinctrl_of_match[] = {
	{ .compatible = "google,malibu-aoss-audio-pinctrl", .data = (void *)30 },
	{ .compatible = "google,malibu-aoss-pinctrl", .data = (void *)123 },
	{ .compatible = "google,malibu-gdmc-pinctrl", .data = (void *)21 },
	{ .compatible = "google,malibu-lsios-pinctrl", .data = (void *)68 },
	{ .compatible = "google,malibu-pcie-pinctrl", .data = (void *)5 },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_pinctrl_of_match);

static struct platform_driver malibu_pinctrl_driver = {
	.probe = malibu_pinctrl_probe,
	.driver = {
		.name = "malibu-pinctrl",
		.of_match_table = malibu_pinctrl_of_match,
	},
};
module_platform_driver(malibu_pinctrl_driver);

MODULE_DESCRIPTION("Google Tensor G6 (Malibu) pad and GPIO controller");
MODULE_LICENSE("GPL");
