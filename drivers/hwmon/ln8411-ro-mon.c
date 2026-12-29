// SPDX-License-Identifier: GPL-2.0-only
/*
 * Cirrus Logic LN8411 strictly read-only Stage-1 I2C telemetry monitor
 *
 * Clean-room hwmon driver exposing chip identification, operating mode,
 * fault/status registers, and read-only ADC telemetry (when already enabled
 * by hardware/firmware) with zero register writes.
 *
 * Copyright (C) 2026 David Smith <dave@davidsilvasmith.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/hwmon.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/sysfs.h>
#include <linux/types.h>

/* Identification, control, status, and fault registers (read-only here) */
#define LN8411_REG_DEVICE_ID		0x00
#define LN8411_REG_CONVERTER		0x09
#define LN8411_REG_CTRL1		0x0a
#define LN8411_REG_CTRL2		0x0b
#define LN8411_REG_CTRL3		0x0c
#define LN8411_REG_CTRL4		0x0d
#define LN8411_REG_CTRL5		0x0e
#define LN8411_REG_INT_STAT		0x0f
#define LN8411_REG_INT_FLAG		0x10
#define LN8411_REG_INT_MASK		0x11
#define LN8411_REG_FLT_FLAG		0x12
#define LN8411_REG_FLT_MASK		0x13

/* ADC configuration and 16-bit big-endian telemetry registers */
#define LN8411_REG_ADC_CTRL		0x14
#define LN8411_ADC_CTRL_EN		BIT(7)
#define LN8411_ADC_CTRL_IBUS_DIS	BIT(0)

#define LN8411_REG_ADC_FN_DIS1		0x15
#define LN8411_ADC_DIS_VBUS		BIT(7)
#define LN8411_ADC_DIS_VUSB		BIT(6)
#define LN8411_ADC_DIS_VWPC		BIT(5)
#define LN8411_ADC_DIS_VOUT		BIT(4)
#define LN8411_ADC_DIS_VBAT		BIT(3)
#define LN8411_ADC_DIS_IBAT		BIT(2)
#define LN8411_ADC_DIS_TSBAT		BIT(1)
#define LN8411_ADC_DIS_TDIE		BIT(0)

#define LN8411_REG_IBUS_ADC_MSB		0x16
#define LN8411_REG_VBUS_ADC_MSB		0x18
#define LN8411_REG_VUSB_ADC_MSB		0x1a
#define LN8411_REG_VWPC_ADC_MSB		0x1c
#define LN8411_REG_VOUT_ADC_MSB		0x1e
#define LN8411_REG_VBAT_ADC_MSB		0x20
#define LN8411_REG_IBAT_ADC_MSB		0x22
#define LN8411_REG_TSBAT_ADC_MSB	0x24
#define LN8411_REG_TDIE_ADC_MSB		0x26
#define LN8411_REG_TDIE_ADC_LSB		0x27

#define LN8411_REG_COMP_FLAG0		0x2a
#define LN8411_REG_COMP_STAT1		0x2b
#define LN8411_REG_COMP_FLAG1		0x2c

#define LN8411_REG_BC_STS_C		0x62
#define LN8411_BC_STS_C_CHIP_REV_MASK	GENMASK(7, 4)

#define LN8411_REG_SYS_STS		0x98
#define LN8411_SYS_STS_SW41_ACTIVE	BIT(5)
#define LN8411_SYS_STS_SW31_ACTIVE	BIT(4)
#define LN8411_SYS_STS_SW21_ACTIVE	BIT(3)
#define LN8411_SYS_STS_BYPASS_ACTIVE	BIT(2)
#define LN8411_SYS_STS_STANDBY		BIT(1)
#define LN8411_SYS_STS_SHUTDOWN		BIT(0)

#define LN8411_REG_SAFETY_STS		0x99
#define LN8411_REG_FAULT1_STS		0x9a
#define LN8411_REG_FAULT2_STS		0x9b
#define LN8411_REG_FAULT3_STS		0x9c

/* Fixed ADC LSB scaling factors */
#define LN8411_IBUS_UA_PER_LSB		1563ULL
#define LN8411_VBUS_UV_PER_LSB		6250ULL
#define LN8411_VOUT_UV_PER_LSB		1250ULL
#define LN8411_VBAT_UV_PER_LSB		1250ULL
#define LN8411_IBAT_UA_PER_LSB		6250ULL
#define LN8411_TDIE_MC_PER_LSB		500L

#define LN8411_ADC_READ_RETRIES		3

struct ln8411_ro_mon {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock; /* Serializes multi-register read-only snapshots */
	u8 device_id;
	u8 chip_rev;
};

static bool ln8411_ro_readable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case LN8411_REG_DEVICE_ID:
	case LN8411_REG_CONVERTER ... LN8411_REG_TDIE_ADC_LSB:
	case LN8411_REG_COMP_FLAG0 ... LN8411_REG_COMP_FLAG1:
	case LN8411_REG_BC_STS_C:
	case LN8411_REG_SYS_STS ... LN8411_REG_FAULT3_STS:
		return true;
	default:
		return false;
	}
}

static bool ln8411_ro_writeable_reg(struct device *dev, unsigned int reg)
{
	/* Stage-1 monitor is strictly read-only: zero register writes allowed */
	return false;
}

static const struct regmap_config ln8411_ro_regmap_cfg = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = LN8411_REG_FAULT3_STS,
	.readable_reg = ln8411_ro_readable_reg,
	.writeable_reg = ln8411_ro_writeable_reg,
	.cache_type = REGCACHE_NONE,
};

static const char *ln8411_ro_mode_str(unsigned int sys_sts)
{
	if (sys_sts & LN8411_SYS_STS_SW41_ACTIVE)
		return "switching_4to1";
	if (sys_sts & LN8411_SYS_STS_SW31_ACTIVE)
		return "switching_3to1";
	if (sys_sts & LN8411_SYS_STS_SW21_ACTIVE)
		return "switching_2to1";
	if (sys_sts & LN8411_SYS_STS_BYPASS_ACTIVE)
		return "bypass";
	if (sys_sts & LN8411_SYS_STS_STANDBY)
		return "standby";
	if (sys_sts & LN8411_SYS_STS_SHUTDOWN)
		return "shutdown";
	return "unknown";
}

/*
 * Read a 16-bit big-endian ADC register pair without issuing any PAUSE or
 * LION_CTRL register writes: verify MSB stability across the LSB read.
 */
static int ln8411_ro_read_adc16(struct ln8411_ro_mon *data, unsigned int msb_reg,
				u16 *out)
{
	unsigned int msb1, lsb, msb2;
	unsigned int attempt;
	int ret;

	for (attempt = 0; attempt < LN8411_ADC_READ_RETRIES; attempt++) {
		ret = regmap_read(data->regmap, msb_reg, &msb1);
		if (ret)
			return ret;
		ret = regmap_read(data->regmap, msb_reg + 1, &lsb);
		if (ret)
			return ret;
		ret = regmap_read(data->regmap, msb_reg, &msb2);
		if (ret)
			return ret;
		if (msb1 == msb2) {
			*out = ((msb1 & 0xff) << 8) | (lsb & 0xff);
			return 0;
		}
	}

	return -EAGAIN;
}

static int ln8411_ro_adc_enabled(struct ln8411_ro_mon *data, bool is_ibus,
				 unsigned int dis_mask)
{
	unsigned int adc_ctrl, fn_dis1;
	int ret;

	ret = regmap_read(data->regmap, LN8411_REG_ADC_CTRL, &adc_ctrl);
	if (ret)
		return ret;
	if (!(adc_ctrl & LN8411_ADC_CTRL_EN))
		return -ENODATA;

	if (is_ibus)
		return (adc_ctrl & LN8411_ADC_CTRL_IBUS_DIS) ? -ENODATA : 0;

	ret = regmap_read(data->regmap, LN8411_REG_ADC_FN_DIS1, &fn_dis1);
	if (ret)
		return ret;
	return (fn_dis1 & dis_mask) ? -ENODATA : 0;
}

static const char * const ln8411_ro_in_labels[] = {
	"vbus",
	"vout",
	"vbat",
};

static const char * const ln8411_ro_curr_labels[] = {
	"ibus",
	"ibat",
};

static const char * const ln8411_ro_temp_labels[] = {
	"tdie",
};

static umode_t ln8411_ro_is_visible(const void *drvdata,
				    enum hwmon_sensor_types type,
				    u32 attr, int channel)
{
	switch (type) {
	case hwmon_in:
		if (attr == hwmon_in_input || attr == hwmon_in_label)
			return 0444;
		return 0;
	case hwmon_curr:
		if (attr == hwmon_curr_input || attr == hwmon_curr_label)
			return 0444;
		return 0;
	case hwmon_temp:
		if (attr == hwmon_temp_input || attr == hwmon_temp_label)
			return 0444;
		return 0;
	default:
		return 0;
	}
}

static int ln8411_ro_read_string(struct device *dev,
				 enum hwmon_sensor_types type,
				 u32 attr, int channel, const char **str)
{
	switch (type) {
	case hwmon_in:
		if (attr != hwmon_in_label ||
		    channel >= ARRAY_SIZE(ln8411_ro_in_labels))
			return -EOPNOTSUPP;
		*str = ln8411_ro_in_labels[channel];
		return 0;
	case hwmon_curr:
		if (attr != hwmon_curr_label ||
		    channel >= ARRAY_SIZE(ln8411_ro_curr_labels))
			return -EOPNOTSUPP;
		*str = ln8411_ro_curr_labels[channel];
		return 0;
	case hwmon_temp:
		if (attr != hwmon_temp_label ||
		    channel >= ARRAY_SIZE(ln8411_ro_temp_labels))
			return -EOPNOTSUPP;
		*str = ln8411_ro_temp_labels[channel];
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int ln8411_ro_hwmon_read(struct device *dev,
				enum hwmon_sensor_types type,
				u32 attr, int channel, long *val)
{
	struct ln8411_ro_mon *data = dev_get_drvdata(dev);
	unsigned int msb_reg, dis_mask = 0;
	bool is_ibus = false;
	u64 step = 0;
	u16 raw = 0;
	int ret;

	switch (type) {
	case hwmon_in:
		if (attr != hwmon_in_input)
			return -EOPNOTSUPP;
		if (channel == 0) {
			msb_reg = LN8411_REG_VBUS_ADC_MSB;
			dis_mask = LN8411_ADC_DIS_VBUS;
			step = LN8411_VBUS_UV_PER_LSB;
		} else if (channel == 1) {
			msb_reg = LN8411_REG_VOUT_ADC_MSB;
			dis_mask = LN8411_ADC_DIS_VOUT;
			step = LN8411_VOUT_UV_PER_LSB;
		} else if (channel == 2) {
			msb_reg = LN8411_REG_VBAT_ADC_MSB;
			dis_mask = LN8411_ADC_DIS_VBAT;
			step = LN8411_VBAT_UV_PER_LSB;
		} else {
			return -EOPNOTSUPP;
		}
		break;
	case hwmon_curr:
		if (attr != hwmon_curr_input)
			return -EOPNOTSUPP;
		if (channel == 0) {
			msb_reg = LN8411_REG_IBUS_ADC_MSB;
			is_ibus = true;
			step = LN8411_IBUS_UA_PER_LSB;
		} else if (channel == 1) {
			msb_reg = LN8411_REG_IBAT_ADC_MSB;
			dis_mask = LN8411_ADC_DIS_IBAT;
			step = LN8411_IBAT_UA_PER_LSB;
		} else {
			return -EOPNOTSUPP;
		}
		break;
	case hwmon_temp:
		if (attr != hwmon_temp_input || channel != 0)
			return -EOPNOTSUPP;
		msb_reg = LN8411_REG_TDIE_ADC_MSB;
		dis_mask = LN8411_ADC_DIS_TDIE;
		break;
	default:
		return -EOPNOTSUPP;
	}

	mutex_lock(&data->lock);
	ret = ln8411_ro_adc_enabled(data, is_ibus, dis_mask);
	if (!ret)
		ret = ln8411_ro_read_adc16(data, msb_reg, &raw);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	if (type == hwmon_temp)
		*val = (long)raw * LN8411_TDIE_MC_PER_LSB;
	else
		*val = (long)DIV_ROUND_CLOSEST_ULL((u64)raw * step, 1000ULL);

	return 0;
}

static const struct hwmon_channel_info * const ln8411_ro_info[] = {
	HWMON_CHANNEL_INFO(in,
			   HWMON_I_INPUT | HWMON_I_LABEL,
			   HWMON_I_INPUT | HWMON_I_LABEL,
			   HWMON_I_INPUT | HWMON_I_LABEL),
	HWMON_CHANNEL_INFO(curr,
			   HWMON_C_INPUT | HWMON_C_LABEL,
			   HWMON_C_INPUT | HWMON_C_LABEL),
	HWMON_CHANNEL_INFO(temp,
			   HWMON_T_INPUT | HWMON_T_LABEL),
	NULL
};

static const struct hwmon_ops ln8411_ro_hwmon_ops = {
	.is_visible = ln8411_ro_is_visible,
	.read = ln8411_ro_hwmon_read,
	.read_string = ln8411_ro_read_string,
};

static const struct hwmon_chip_info ln8411_ro_chip_info = {
	.ops = &ln8411_ro_hwmon_ops,
	.info = ln8411_ro_info,
};

static ssize_t chip_info_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ln8411_ro_mon *data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "device_id=0x%02x chip_rev=0x%x writes_attempted=0\n",
			  data->device_id, data->chip_rev);
}
static DEVICE_ATTR_RO(chip_info);

static ssize_t status_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct ln8411_ro_mon *data = dev_get_drvdata(dev);
	unsigned int conv, ctrl1, ctrl4, int_stat, flt_flag;
	unsigned int adc_ctrl, adc_dis1, sys_sts, safety_sts;
	unsigned int fault1, fault2, fault3;
	int len = 0;
	int ret;

	mutex_lock(&data->lock);
	ret = regmap_read(data->regmap, LN8411_REG_CONVERTER, &conv);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_CTRL1, &ctrl1);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_CTRL4, &ctrl4);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_INT_STAT, &int_stat);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_FLT_FLAG, &flt_flag);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_ADC_CTRL, &adc_ctrl);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_ADC_FN_DIS1,
				  &adc_dis1);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_SYS_STS, &sys_sts);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_SAFETY_STS,
				  &safety_sts);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_FAULT1_STS, &fault1);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_FAULT2_STS, &fault2);
	if (!ret)
		ret = regmap_read(data->regmap, LN8411_REG_FAULT3_STS, &fault3);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	len += sysfs_emit_at(buf, len,
			     "converter=0x%02x ctrl1=0x%02x ctrl4=0x%02x int_stat=0x%02x flt_flag=0x%02x\n",
			     conv, ctrl1, ctrl4, int_stat, flt_flag);
	len += sysfs_emit_at(buf, len,
			     "adc_ctrl=0x%02x adc_fn_dis1=0x%02x adc_en=%u\n",
			     adc_ctrl, adc_dis1,
			     !!(adc_ctrl & LN8411_ADC_CTRL_EN));
	len += sysfs_emit_at(buf, len,
			     "sys_sts=0x%02x safety_sts=0x%02x fault1=0x%02x fault2=0x%02x fault3=0x%02x\n",
			     sys_sts, safety_sts, fault1, fault2, fault3);
	len += sysfs_emit_at(buf, len, "mode=%s writes_attempted=0\n",
			     ln8411_ro_mode_str(sys_sts));

	return len;
}
static DEVICE_ATTR_RO(status);

static ssize_t registers_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ln8411_ro_mon *data = dev_get_drvdata(dev);
	static const u8 regs[] = {
		LN8411_REG_DEVICE_ID,
		LN8411_REG_CONVERTER, LN8411_REG_CTRL1, LN8411_REG_CTRL2,
		LN8411_REG_CTRL3, LN8411_REG_CTRL4, LN8411_REG_CTRL5,
		LN8411_REG_INT_STAT, LN8411_REG_INT_FLAG, LN8411_REG_INT_MASK,
		LN8411_REG_FLT_FLAG, LN8411_REG_FLT_MASK,
		LN8411_REG_ADC_CTRL, LN8411_REG_ADC_FN_DIS1,
		0x16, 0x17, 0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d,
		0x1e, 0x1f, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25,
		0x26, 0x27,
		LN8411_REG_COMP_FLAG0, LN8411_REG_COMP_STAT1,
		LN8411_REG_COMP_FLAG1,
		LN8411_REG_BC_STS_C,
		LN8411_REG_SYS_STS, LN8411_REG_SAFETY_STS,
		LN8411_REG_FAULT1_STS, LN8411_REG_FAULT2_STS,
		LN8411_REG_FAULT3_STS,
	};
	unsigned int i, val;
	int len = 0;
	int ret;

	mutex_lock(&data->lock);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read(data->regmap, regs[i], &val);
		if (ret) {
			mutex_unlock(&data->lock);
			return ret;
		}
		len += sysfs_emit_at(buf, len, "0x%02x=0x%02x\n", regs[i], val);
	}
	mutex_unlock(&data->lock);

	return len;
}
static DEVICE_ATTR_RO(registers);

static struct attribute *ln8411_ro_attrs[] = {
	&dev_attr_chip_info.attr,
	&dev_attr_status.attr,
	&dev_attr_registers.attr,
	NULL
};
ATTRIBUTE_GROUPS(ln8411_ro);

static int ln8411_ro_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ln8411_ro_mon *data;
	struct device *hwmon_dev;
	unsigned int dev_id, bc_sts_c, sys_sts;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->dev = dev;
	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	data->regmap = devm_regmap_init_i2c(client, &ln8411_ro_regmap_cfg);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to initialize I2C regmap\n");

	/* Strictly read-only probe: read ID, revision, and status only */
	ret = regmap_read(data->regmap, LN8411_REG_DEVICE_ID, &dev_id);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read LN8411 device ID\n");

	ret = regmap_read(data->regmap, LN8411_REG_BC_STS_C, &bc_sts_c);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read LN8411 revision\n");

	ret = regmap_read(data->regmap, LN8411_REG_SYS_STS, &sys_sts);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read LN8411 system status\n");

	data->device_id = dev_id & 0xff;
	data->chip_rev = FIELD_GET(LN8411_BC_STS_C_CHIP_REV_MASK, bc_sts_c);
	i2c_set_clientdata(client, data);

	hwmon_dev = devm_hwmon_device_register_with_info(dev, "ln8411_ro_mon",
							 data,
							 &ln8411_ro_chip_info,
							 ln8411_ro_groups);
	if (IS_ERR(hwmon_dev))
		return dev_err_probe(dev, PTR_ERR(hwmon_dev),
				     "failed to register hwmon device\n");

	dev_info(dev,
		 "LN8411 read-only monitor ready (id=0x%02x rev=0x%x sys_sts=0x%02x mode=%s)\n",
		 data->device_id, data->chip_rev, sys_sts,
		 ln8411_ro_mode_str(sys_sts));

	return 0;
}

static const struct i2c_device_id ln8411_ro_id[] = {
	{ "ln8411" },
	{ "ln8411-ro-mon" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ln8411_ro_id);

static const struct of_device_id ln8411_ro_of_match[] = {
	{ .compatible = "cirrus,ln8411" },
	{ }
};
MODULE_DEVICE_TABLE(of, ln8411_ro_of_match);

static struct i2c_driver ln8411_ro_driver = {
	.driver = {
		.name = "ln8411-ro-mon",
		.of_match_table = ln8411_ro_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = ln8411_ro_probe,
	.id_table = ln8411_ro_id,
};
module_i2c_driver(ln8411_ro_driver);

MODULE_AUTHOR("David Smith <dave@davidsilvasmith.com>");
MODULE_DESCRIPTION("Cirrus Logic LN8411 read-only Stage-1 telemetry monitor");
MODULE_LICENSE("GPL");
