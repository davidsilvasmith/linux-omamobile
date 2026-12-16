// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room driver for the SGMicro SGM38122 quad camera LDO PMIC.
 *
 * The SGM38122 exposes four I2C-programmable linear regulators (dvdd and
 * avdd1..avdd3) behind a shared reference enable bit (EN_REF) and a fast
 * active-discharge mask register.
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/sysfs.h>

#define SGM38122_REG_CHIP_ID		0x00
#define SGM38122_REG_ENABLE		0x01
#define SGM38122_REG_DISCHARGE		0x05
#define SGM38122_REG_DVDD_VOUT		0x06
#define SGM38122_REG_AVDD1_VOUT		0x07
#define SGM38122_REG_AVDD2_VOUT		0x08
#define SGM38122_REG_AVDD3_VOUT		0x09
#define SGM38122_MAX_REGISTER		0x0e

#define SGM38122_EN_REF_BIT		BIT(7)
#define SGM38122_DISCHARGE_ALL		0xff
#define SGM38122_ENABLE_TIME_US		150
#define SGM38122_SETTLE_MIN_US		1000
#define SGM38122_SETTLE_MAX_US		1100

enum sgm38122_reg_id {
	SGM38122_REG_ID_DVDD = 0,
	SGM38122_REG_ID_AVDD1,
	SGM38122_REG_ID_AVDD2,
	SGM38122_REG_ID_AVDD3,
	SGM38122_NUM_REGS,
};

struct sgm38122_priv {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;
	/* Serializes EN_REF refcounting and discharge register recovery. */
	struct mutex lock;
	unsigned long active_mask;
	bool enable_pin_can_restart;
	u8 chip_id;
};

static const struct regmap_config sgm38122_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM38122_MAX_REGISTER,
};

static const struct linear_range sgm38122_dvdd_range[] = {
	REGULATOR_LINEAR_RANGE(528000, 3, 162, 8000),
};

static const struct linear_range sgm38122_avdd_range[] = {
	REGULATOR_LINEAR_RANGE(1504000, 15, 255, 8000),
};

static int sgm38122_ensure_discharge_locked(struct sgm38122_priv *priv)
{
	unsigned int val = 0;
	int ret;

	ret = regmap_read(priv->regmap, SGM38122_REG_DISCHARGE, &val);
	if (ret)
		return ret;

	if (val == SGM38122_DISCHARGE_ALL)
		return 0;

	dev_warn(priv->dev, "discharge mask cleared (%#x); device reset detected\n",
		 val);
	if (!priv->enable_pin_can_restart)
		return 0;

	ret = regmap_write(priv->regmap, SGM38122_REG_DISCHARGE,
			   SGM38122_DISCHARGE_ALL);
	if (ret)
		dev_err(priv->dev, "failed to restore discharge mask: %d\n", ret);

	return ret;
}

static int sgm38122_enable(struct regulator_dev *rdev)
{
	struct sgm38122_priv *priv = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int ret;

	if (id < 0 || id >= SGM38122_NUM_REGS)
		return -EINVAL;

	guard(mutex)(&priv->lock);

	ret = sgm38122_ensure_discharge_locked(priv);
	if (ret)
		return ret;

	ret = regmap_set_bits(priv->regmap, SGM38122_REG_ENABLE,
			      SGM38122_EN_REF_BIT);
	if (ret)
		return ret;

	ret = regulator_enable_regmap(rdev);
	if (ret) {
		if (!priv->active_mask)
			regmap_clear_bits(priv->regmap, SGM38122_REG_ENABLE,
					  SGM38122_EN_REF_BIT);
		return ret;
	}

	__set_bit(id, &priv->active_mask);
	return 0;
}

static int sgm38122_disable(struct regulator_dev *rdev)
{
	struct sgm38122_priv *priv = rdev_get_drvdata(rdev);
	int id = rdev_get_id(rdev);
	int ret;

	if (id < 0 || id >= SGM38122_NUM_REGS)
		return -EINVAL;

	guard(mutex)(&priv->lock);

	ret = sgm38122_ensure_discharge_locked(priv);
	if (ret)
		return ret;

	ret = regulator_disable_regmap(rdev);
	if (ret)
		return ret;

	__clear_bit(id, &priv->active_mask);
	if (!priv->active_mask)
		ret = regmap_clear_bits(priv->regmap, SGM38122_REG_ENABLE,
					SGM38122_EN_REF_BIT);

	return ret;
}

static const struct regulator_ops sgm38122_ops = {
	.list_voltage = regulator_list_voltage_linear_range,
	.map_voltage = regulator_map_voltage_linear_range,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.enable = sgm38122_enable,
	.disable = sgm38122_disable,
	.is_enabled = regulator_is_enabled_regmap,
};

static const struct regulator_desc sgm38122_descs[SGM38122_NUM_REGS] = {
	[SGM38122_REG_ID_DVDD] = {
		.name = "dvdd",
		.supply_name = "in1",
		.of_match = of_match_ptr("dvdd"),
		.regulators_node = of_match_ptr("regulators"),
		.id = SGM38122_REG_ID_DVDD,
		.n_voltages = 163,
		.ops = &sgm38122_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.linear_ranges = sgm38122_dvdd_range,
		.n_linear_ranges = ARRAY_SIZE(sgm38122_dvdd_range),
		.vsel_reg = SGM38122_REG_DVDD_VOUT,
		.vsel_mask = 0xff,
		.enable_reg = SGM38122_REG_ENABLE,
		.enable_mask = BIT(SGM38122_REG_ID_DVDD),
		.enable_time = SGM38122_ENABLE_TIME_US,
	},
	[SGM38122_REG_ID_AVDD1] = {
		.name = "avdd1",
		.supply_name = "in2",
		.of_match = of_match_ptr("avdd1"),
		.regulators_node = of_match_ptr("regulators"),
		.id = SGM38122_REG_ID_AVDD1,
		.n_voltages = 256,
		.ops = &sgm38122_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.linear_ranges = sgm38122_avdd_range,
		.n_linear_ranges = ARRAY_SIZE(sgm38122_avdd_range),
		.vsel_reg = SGM38122_REG_AVDD1_VOUT,
		.vsel_mask = 0xff,
		.enable_reg = SGM38122_REG_ENABLE,
		.enable_mask = BIT(SGM38122_REG_ID_AVDD1),
		.enable_time = SGM38122_ENABLE_TIME_US,
	},
	[SGM38122_REG_ID_AVDD2] = {
		.name = "avdd2",
		.supply_name = "in2",
		.of_match = of_match_ptr("avdd2"),
		.regulators_node = of_match_ptr("regulators"),
		.id = SGM38122_REG_ID_AVDD2,
		.n_voltages = 256,
		.ops = &sgm38122_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.linear_ranges = sgm38122_avdd_range,
		.n_linear_ranges = ARRAY_SIZE(sgm38122_avdd_range),
		.vsel_reg = SGM38122_REG_AVDD2_VOUT,
		.vsel_mask = 0xff,
		.enable_reg = SGM38122_REG_ENABLE,
		.enable_mask = BIT(SGM38122_REG_ID_AVDD2),
		.enable_time = SGM38122_ENABLE_TIME_US,
	},
	[SGM38122_REG_ID_AVDD3] = {
		.name = "avdd3",
		.supply_name = "in3",
		.of_match = of_match_ptr("avdd3"),
		.regulators_node = of_match_ptr("regulators"),
		.id = SGM38122_REG_ID_AVDD3,
		.n_voltages = 256,
		.ops = &sgm38122_ops,
		.type = REGULATOR_VOLTAGE,
		.owner = THIS_MODULE,
		.linear_ranges = sgm38122_avdd_range,
		.n_linear_ranges = ARRAY_SIZE(sgm38122_avdd_range),
		.vsel_reg = SGM38122_REG_AVDD3_VOUT,
		.vsel_mask = 0xff,
		.enable_reg = SGM38122_REG_ENABLE,
		.enable_mask = BIT(SGM38122_REG_ID_AVDD3),
		.enable_time = SGM38122_ENABLE_TIME_US,
	},
};

static ssize_t chip_id_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct sgm38122_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%#x\n", priv->chip_id);
}
static DEVICE_ATTR_RO(chip_id);

static struct attribute *sgm38122_attrs[] = {
	&dev_attr_chip_id.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sgm38122);

static int sgm38122_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sgm38122_priv *priv;
	struct regulator *vio = NULL;
	unsigned int val = 0;
	int i, ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);
	i2c_set_clientdata(client, priv);

	priv->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(priv->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->enable_gpio),
				     "failed to request enable gpio\n");

	ret = devm_regulator_get_enable_optional(dev, "enable");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable supply\n");

	vio = devm_regulator_get_optional(dev, "vio");
	if (IS_ERR(vio)) {
		if (PTR_ERR(vio) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(vio),
					     "failed to get vio supply\n");
		vio = NULL;
	} else {
		ret = regulator_enable(vio);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to enable vio supply\n");
	}

	usleep_range(SGM38122_SETTLE_MIN_US, SGM38122_SETTLE_MAX_US);

	priv->regmap = devm_regmap_init_i2c(client, &sgm38122_regmap_config);
	if (IS_ERR(priv->regmap)) {
		ret = dev_err_probe(dev, PTR_ERR(priv->regmap),
				    "failed to init regmap\n");
		goto err_disable_vio;
	}

	ret = regmap_read(priv->regmap, SGM38122_REG_CHIP_ID, &val);
	if (ret) {
		dev_err_probe(dev, ret, "failed to read chip id\n");
		goto err_disable_vio;
	}

	priv->chip_id = val & 0xff;
	dev_info(dev, "SGM38122 chip ID %#x\n", priv->chip_id);

	priv->enable_pin_can_restart =
		device_property_present(dev, "google,enable-pin-can-restart");

	ret = regmap_write(priv->regmap, SGM38122_REG_DISCHARGE,
			   SGM38122_DISCHARGE_ALL);
	if (ret) {
		dev_err_probe(dev, ret, "failed to enable active discharge\n");
		goto err_disable_vio;
	}

	for (i = 0; i < SGM38122_NUM_REGS; i++) {
		struct regulator_config cfg = {
			.dev = dev,
			.driver_data = priv,
			.regmap = priv->regmap,
		};
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &sgm38122_descs[i], &cfg);
		if (IS_ERR(rdev)) {
			ret = dev_err_probe(dev, PTR_ERR(rdev),
					    "failed to register %s\n",
					    sgm38122_descs[i].name);
			goto err_disable_vio;
		}
	}

	if (vio) {
		ret = regulator_disable(vio);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to disable vio supply\n");
	}

	return 0;

err_disable_vio:
	if (vio)
		regulator_disable(vio);
	return ret;
}

static const struct of_device_id sgm38122_of_match[] = {
	{ .compatible = "sgmicro,sgm38122" },
	{ }
};
MODULE_DEVICE_TABLE(of, sgm38122_of_match);

static const struct i2c_device_id sgm38122_i2c_id[] = {
	{ "sgm38122" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sgm38122_i2c_id);

static struct i2c_driver sgm38122_driver = {
	.driver = {
		.name = "sgm38122",
		.of_match_table = sgm38122_of_match,
		.dev_groups = sgm38122_groups,
	},
	.probe = sgm38122_probe,
	.id_table = sgm38122_i2c_id,
};
module_i2c_driver(sgm38122_driver);

MODULE_DESCRIPTION("SGMicro SGM38122 quad camera LDO regulator driver");
MODULE_LICENSE("GPL");
