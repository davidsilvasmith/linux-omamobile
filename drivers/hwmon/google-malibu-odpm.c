// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room Stage-1 read-only hwmon driver for the Google Tensor G6 (Malibu)
 * On-Device Power Monitor (ODPM) exposed via CPM MBA service 0x69.
 *
 * Stage-1 performs strictly non-mutating queries:
 *   - CMD_ADDR (0): retrieve shared SRAM physical address and verify version
 *   - CMD_DATA (7, ACC=1): poll for accumulator snapshot and read SRAM
 * Zero PMIC rail enable/disable, channel config, shunt-resistor, sampling-rate,
 * or telemetry-reset writes are ever issued.
 *
 * Copyright (C) 2026 David Smith
 */

#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/lockdep.h>
#include <linux/malibu-cpm.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/sysfs.h>
#include <linux/types.h>

#define MALIBU_ODPM_CMD_ADDR			0
#define MALIBU_ODPM_CMD_DATA			7

#define MALIBU_ODPM_DATA_ACC_MODE		1
#define MALIBU_ODPM_RES_NOT_READY		(-3)

#define MALIBU_ODPM_POLL_MIN_US			10000
#define MALIBU_ODPM_POLL_MAX_US			11000
#define MALIBU_ODPM_POLL_TIMEOUT_MS		100

#define MALIBU_ODPM_SHMEM_VERSION_OFF		0x000
#define MALIBU_ODPM_SHMEM_CHANNEL_OFF		0x008
#define MALIBU_ODPM_SHMEM_CHANNEL_STRIDE	8
#define MALIBU_ODPM_SHMEM_SAMPLE_M_INT_OFF	0x108
#define MALIBU_ODPM_SHMEM_SAMPLE_M_EXT_OFF	0x10c
#define MALIBU_ODPM_SHMEM_SAMPLE_S_INT_OFF	0x110
#define MALIBU_ODPM_SHMEM_SAMPLE_S_EXT_OFF	0x114
#define MALIBU_ODPM_SHMEM_MIN_SIZE		0x118
#define MALIBU_ODPM_SHMEM_DEFAULT_SIZE		0x400
#define MALIBU_ODPM_SHMEM_MAX_SIZE		0x10000

#define MALIBU_ODPM_DEFAULT_VERSION		1
#define MALIBU_ODPM_DEFAULT_INT_RATE_UHZ	31250000U
#define MALIBU_ODPM_DEFAULT_EXT_RATE_UHZ	125000000U

#define MALIBU_ODPM_CH_MAIN_MIN			0
#define MALIBU_ODPM_CH_MAIN_MAX			15
#define MALIBU_ODPM_CH_SUB_MIN			41
#define MALIBU_ODPM_CH_SUB_MAX			56
#define MALIBU_ODPM_SUB_SLOT_DELTA		25
#define MALIBU_ODPM_MAX_CHANNELS		32

#define MALIBU_ODPM_POWER_SHIFT			16
#define MALIBU_ODPM_POWER_FACTOR_BUCK		30000000U
#define MALIBU_ODPM_POWER_FACTOR_LDO		3750000U
#define MALIBU_ODPM_UHZ_PER_HZ			1000000U

struct malibu_odpm_channel {
	u32 hw_ch;
	u8 slot;
	bool external;
	bool ldo;
	const char *label;
};

struct malibu_odpm_data {
	struct device *dev;
	struct device *cpm_dev;
	struct mutex lock; /* Serializes CPM snapshots and cached reads */
	void __iomem *shmem_base;
	u32 shmem_pa;
	u32 shmem_size;
	u32 expected_version;
	u32 protocol_version;
	u32 int_rate_uhz;
	u32 ext_rate_uhz;
	u32 sample_m_int;
	u32 sample_m_ext;
	u32 sample_s_int;
	u32 sample_s_ext;
	u64 raw_channels[MALIBU_ODPM_MAX_CHANNELS];
	struct malibu_odpm_channel channels[MALIBU_ODPM_MAX_CHANNELS];
	unsigned int num_channels;
	struct hwmon_channel_info energy_info;
	const struct hwmon_channel_info *info[2];
	struct hwmon_chip_info chip;
};

static int malibu_odpm_hw_ch_to_slot(u32 hw_ch, u8 *slot)
{
	if (hw_ch <= MALIBU_ODPM_CH_MAIN_MAX) {
		*slot = hw_ch;
		return 0;
	}
	if (hw_ch >= MALIBU_ODPM_CH_SUB_MIN &&
	    hw_ch <= MALIBU_ODPM_CH_SUB_MAX) {
		*slot = hw_ch - MALIBU_ODPM_SUB_SLOT_DELTA;
		return 0;
	}
	return -EINVAL;
}

static u64 malibu_odpm_raw_to_uj(u64 raw, bool is_ldo, u32 rate_uhz)
{
	u32 factor = is_ldo ? MALIBU_ODPM_POWER_FACTOR_LDO :
			      MALIBU_ODPM_POWER_FACTOR_BUCK;
	u32 safe_rate = rate_uhz ? rate_uhz : MALIBU_ODPM_DEFAULT_INT_RATE_UHZ;
	u64 scaled_power;

	/*
	 * mul_u64_u32_shr avoids 64-bit multiplication overflow when raw
	 * accumulator counts grow large across long uptimes.
	 */
	scaled_power = mul_u64_u32_shr(raw, factor, MALIBU_ODPM_POWER_SHIFT);
	if (scaled_power > div_u64(U64_MAX, MALIBU_ODPM_UHZ_PER_HZ)) {
		if (safe_rate <= MALIBU_ODPM_UHZ_PER_HZ)
			return U64_MAX;
		return mul_u64_u32_div(scaled_power, MALIBU_ODPM_UHZ_PER_HZ,
				       safe_rate);
	}
	return div_u64(scaled_power * MALIBU_ODPM_UHZ_PER_HZ, safe_rate);
}

static int malibu_odpm_read_snapshot_locked(struct malibu_odpm_data *data)
{
	ktime_t deadline = ktime_add_ms(ktime_get(),
					MALIBU_ODPM_POLL_TIMEOUT_MS);
	u32 reply[3];
	int ret;
	int i;

	lockdep_assert_held(&data->lock);

	for (;;) {
		ret = malibu_cpm_odpm_xfer(data->cpm_dev, MALIBU_ODPM_CMD_DATA,
					   MALIBU_ODPM_DATA_ACC_MODE, 0, reply);
		if (ret)
			return ret;
		if (reply[0] != MALIBU_ODPM_CMD_DATA)
			return -EPROTO;
		if ((s32)reply[1] == 0)
			break;
		if ((s32)reply[1] != MALIBU_ODPM_RES_NOT_READY)
			return -EIO;
		if (ktime_after(ktime_get(), deadline))
			return -ETIMEDOUT;

		usleep_range(MALIBU_ODPM_POLL_MIN_US, MALIBU_ODPM_POLL_MAX_US);
	}

	for (i = 0; i < MALIBU_ODPM_MAX_CHANNELS; i++) {
		data->raw_channels[i] = readq(data->shmem_base +
					      MALIBU_ODPM_SHMEM_CHANNEL_OFF +
					      MALIBU_ODPM_SHMEM_CHANNEL_STRIDE * i);
	}

	data->sample_m_int = readl(data->shmem_base +
				   MALIBU_ODPM_SHMEM_SAMPLE_M_INT_OFF);
	data->sample_m_ext = readl(data->shmem_base +
				   MALIBU_ODPM_SHMEM_SAMPLE_M_EXT_OFF);
	data->sample_s_int = readl(data->shmem_base +
				   MALIBU_ODPM_SHMEM_SAMPLE_S_INT_OFF);
	data->sample_s_ext = readl(data->shmem_base +
				   MALIBU_ODPM_SHMEM_SAMPLE_S_EXT_OFF);
	return 0;
}

static umode_t malibu_odpm_is_visible(const void *drvdata,
				      enum hwmon_sensor_types type,
				      u32 attr, int channel)
{
	const struct malibu_odpm_data *data = drvdata;

	if (type != hwmon_energy || channel < 0 ||
	    (unsigned int)channel >= data->num_channels)
		return 0;

	switch (attr) {
	case hwmon_energy_input:
	case hwmon_energy_label:
		return 0444;
	default:
		return 0;
	}
}

static int malibu_odpm_read(struct device *dev, enum hwmon_sensor_types type,
			    u32 attr, int channel, long *val)
{
	struct malibu_odpm_data *data = dev_get_drvdata(dev);
	const struct malibu_odpm_channel *ch;
	u32 rate_uhz;
	u64 energy_uj;
	int ret;

	if (type != hwmon_energy || attr != hwmon_energy_input ||
	    channel < 0 || (unsigned int)channel >= data->num_channels)
		return -EOPNOTSUPP;

	guard(mutex)(&data->lock);
	ret = malibu_odpm_read_snapshot_locked(data);
	if (ret)
		return ret;

	ch = &data->channels[channel];
	rate_uhz = ch->external ? data->ext_rate_uhz : data->int_rate_uhz;
	energy_uj = malibu_odpm_raw_to_uj(data->raw_channels[ch->slot],
					  ch->ldo, rate_uhz);
	if (energy_uj > (u64)LONG_MAX)
		energy_uj = (u64)LONG_MAX;
	*val = (long)energy_uj;
	return 0;
}

static int malibu_odpm_read_string(struct device *dev,
				   enum hwmon_sensor_types type,
				   u32 attr, int channel, const char **str)
{
	struct malibu_odpm_data *data = dev_get_drvdata(dev);

	if (type != hwmon_energy || attr != hwmon_energy_label ||
	    channel < 0 || (unsigned int)channel >= data->num_channels)
		return -EOPNOTSUPP;

	*str = data->channels[channel].label;
	return 0;
}

static const struct hwmon_ops malibu_odpm_hwmon_ops = {
	.is_visible = malibu_odpm_is_visible,
	.read = malibu_odpm_read,
	.read_string = malibu_odpm_read_string,
};

static ssize_t protocol_version_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct malibu_odpm_data *data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", data->protocol_version);
}
static DEVICE_ATTR_RO(protocol_version);

static ssize_t shmem_pa_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct malibu_odpm_data *data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%08x\n", data->shmem_pa);
}
static DEVICE_ATTR_RO(shmem_pa);

static ssize_t sample_counts_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct malibu_odpm_data *data = dev_get_drvdata(dev);
	int ret;

	guard(mutex)(&data->lock);
	ret = malibu_odpm_read_snapshot_locked(data);
	if (ret)
		return ret;

	return sysfs_emit(buf, "m_int=%u m_ext=%u s_int=%u s_ext=%u\n",
			  data->sample_m_int, data->sample_m_ext,
			  data->sample_s_int, data->sample_s_ext);
}
static DEVICE_ATTR_RO(sample_counts);

static ssize_t readonly_mode_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1\n");
}
static DEVICE_ATTR_RO(readonly_mode);

static struct attribute *malibu_odpm_attrs[] = {
	&dev_attr_protocol_version.attr,
	&dev_attr_shmem_pa.attr,
	&dev_attr_sample_counts.attr,
	&dev_attr_readonly_mode.attr,
	NULL,
};
ATTRIBUTE_GROUPS(malibu_odpm);

static int malibu_odpm_parse_channels(struct malibu_odpm_data *data)
{
	struct device *dev = data->dev;
	struct device_node *channels_np __free(device_node) =
		of_get_child_by_name(dev->of_node, "channels");
	unsigned int idx = 0;

	if (channels_np) {
		for_each_child_of_node_scoped(channels_np, child) {
			u32 hw_ch;
			u8 slot;
			const char *label;
			int ret;

			if (idx >= MALIBU_ODPM_MAX_CHANNELS)
				return -EINVAL;
			ret = of_property_read_u32(child, "reg", &hw_ch);
			if (ret || malibu_odpm_hw_ch_to_slot(hw_ch, &slot))
				return dev_err_probe(dev, -EINVAL,
						     "invalid ODPM reg %u\n",
						     hw_ch);
			ret = of_property_read_string(child, "label", &label);
			if (ret)
				return dev_err_probe(dev, ret,
						     "missing label for ch %u\n",
						     hw_ch);
			data->channels[idx].hw_ch = hw_ch;
			data->channels[idx].slot = slot;
			data->channels[idx].label = label;
			data->channels[idx].external =
				of_property_read_bool(child,
						      "google,external-rail");
			data->channels[idx].ldo =
				of_property_read_bool(child, "google,ldo-rail");
			idx++;
		}
	}

	if (!idx) {
		for (idx = 0; idx < MALIBU_ODPM_MAX_CHANNELS; idx++) {
			u32 hw_ch = idx < 16 ? idx : idx + MALIBU_ODPM_SUB_SLOT_DELTA;

			data->channels[idx].hw_ch = hw_ch;
			data->channels[idx].slot = idx;
			data->channels[idx].external = (idx >= 12 && idx <= 15) ||
						       (idx >= 28);
			data->channels[idx].label = devm_kasprintf(dev, GFP_KERNEL,
								   "ch%u", hw_ch);
			if (!data->channels[idx].label)
				return -ENOMEM;
		}
	}

	data->num_channels = idx;
	return 0;
}

static int malibu_odpm_map_shmem(struct malibu_odpm_data *data)
{
	struct device *dev = data->dev;
	u32 reply[3];
	u64 end;
	int ret;

	ret = malibu_cpm_odpm_xfer(data->cpm_dev, MALIBU_ODPM_CMD_ADDR, 0, 0,
				   reply);
	if (ret)
		return dev_err_probe(dev, ret, "ODPM ADDR query failed\n");

	if (reply[0] != MALIBU_ODPM_CMD_ADDR || (s32)reply[1] != 0)
		return dev_err_probe(dev, -EPROTO,
				     "unexpected ODPM ADDR reply %u/%d\n",
				     reply[0], (s32)reply[1]);

	if (!reply[2] || !IS_ALIGNED(reply[2], 8) ||
	    check_add_overflow((u64)reply[2], (u64)data->shmem_size, &end))
		return dev_err_probe(dev, -EINVAL,
				     "invalid ODPM shmem PA 0x%08x size %u\n",
				     reply[2], data->shmem_size);

	data->shmem_pa = reply[2];
	data->shmem_base = devm_ioremap(dev, data->shmem_pa, data->shmem_size);
	if (!data->shmem_base)
		return dev_err_probe(dev, -ENOMEM,
				     "failed to map ODPM shmem 0x%08x\n",
				     data->shmem_pa);

	data->protocol_version = readl(data->shmem_base +
				       MALIBU_ODPM_SHMEM_VERSION_OFF);
	if (data->protocol_version != data->expected_version)
		return dev_err_probe(dev, -EPROTO,
				     "ODPM version mismatch: got %u expected %u\n",
				     data->protocol_version,
				     data->expected_version);

	return 0;
}

static int malibu_odpm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct malibu_odpm_data *data;
	struct device *hwmon_dev;
	u32 *config;
	unsigned int i;
	int ret;

	if (!dev->parent)
		return -ENODEV;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->dev = dev;
	data->cpm_dev = dev->parent;
	data->expected_version = MALIBU_ODPM_DEFAULT_VERSION;
	data->shmem_size = MALIBU_ODPM_SHMEM_DEFAULT_SIZE;
	data->int_rate_uhz = MALIBU_ODPM_DEFAULT_INT_RATE_UHZ;
	data->ext_rate_uhz = MALIBU_ODPM_DEFAULT_EXT_RATE_UHZ;

	of_property_read_u32(dev->of_node, "google,protocol-version",
			     &data->expected_version);
	of_property_read_u32(dev->of_node, "google,shared-memory-size",
			     &data->shmem_size);
	of_property_read_u32(dev->of_node, "google,int-sampling-rate-uhz",
			     &data->int_rate_uhz);
	of_property_read_u32(dev->of_node, "google,ext-sampling-rate-uhz",
			     &data->ext_rate_uhz);

	if (data->shmem_size < MALIBU_ODPM_SHMEM_MIN_SIZE ||
	    data->shmem_size > MALIBU_ODPM_SHMEM_MAX_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "invalid shared-memory-size %u\n",
				     data->shmem_size);

	if (!data->int_rate_uhz || !data->ext_rate_uhz)
		return dev_err_probe(dev, -EINVAL,
				     "sampling rates must be non-zero\n");

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	ret = malibu_odpm_parse_channels(data);
	if (ret)
		return ret;

	ret = malibu_odpm_map_shmem(data);
	if (ret)
		return ret;

	config = devm_kcalloc(dev, data->num_channels + 1, sizeof(*config),
			      GFP_KERNEL);
	if (!config)
		return -ENOMEM;

	for (i = 0; i < data->num_channels; i++)
		config[i] = HWMON_E_INPUT | HWMON_E_LABEL;

	data->energy_info.type = hwmon_energy;
	data->energy_info.config = config;
	data->info[0] = &data->energy_info;
	data->chip.ops = &malibu_odpm_hwmon_ops;
	data->chip.info = data->info;

	hwmon_dev = devm_hwmon_device_register_with_info(dev, "malibu_odpm",
							 data, &data->chip,
							 malibu_odpm_groups);
	if (IS_ERR(hwmon_dev))
		return dev_err_probe(dev, PTR_ERR(hwmon_dev),
				     "failed to register hwmon device\n");

	dev_info(dev, "Malibu ODPM Stage-1 read-only ready (v%u, %u ch, PA 0x%08x)\n",
		 data->protocol_version, data->num_channels, data->shmem_pa);
	return 0;
}

static const struct of_device_id malibu_odpm_of_match[] = {
	{ .compatible = "google,malibu-odpm" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_odpm_of_match);

static struct platform_driver malibu_odpm_driver = {
	.probe = malibu_odpm_probe,
	.driver = {
		.name = "google-malibu-odpm",
		.of_match_table = malibu_odpm_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(malibu_odpm_driver);

MODULE_AUTHOR("David Smith <dave@davidsilvasmith.com>");
MODULE_DESCRIPTION("Google Tensor G6 (Malibu) ODPM read-only hwmon driver");
MODULE_LICENSE("GPL");
