// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G6 (Malibu) CPM thermal sensors.
 *
 * The CPM firmware reads the on-die sensors (TMU) and the board thermistors
 * (NTC). The parent CPM I/O controller driver asks it for the temperatures.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/malibu-cpm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

/* Sensor types of malibu_cpm_read_thermal(). */
#define MALIBU_CPM_THERMAL_SVC_TMU	0
#define MALIBU_CPM_THERMAL_SVC_NTC	1

struct malibu_cpm_thermal_data {
	u8 service;
	u8 num_ids;
};

struct malibu_cpm_thermal_sensor {
	struct device *cpm;
	u8 service;
	u8 id;
};

static int malibu_cpm_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct malibu_cpm_thermal_sensor *sensor = thermal_zone_device_priv(tz);
	int ret;

	ret = malibu_cpm_read_thermal(sensor->cpm, sensor->service, sensor->id,
				      temp);
	/*
	 * A sensor has no data while its power domain is off or before its
	 * first conversion. An error would make the thermal core read it again
	 * every 250 ms or disable the zone. Keep the normal polling instead.
	 */
	if (ret == -ENODATA) {
		*temp = THERMAL_TEMP_INVALID;
		return 0;
	}

	return ret;
}

static const struct thermal_zone_device_ops malibu_cpm_thermal_ops = {
	.get_temp = malibu_cpm_thermal_get_temp,
};

static int malibu_cpm_thermal_probe(struct platform_device *pdev)
{
	const struct malibu_cpm_thermal_data *data;
	struct malibu_cpm_thermal_sensor *sensors;
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	unsigned int i;

	data = of_device_get_match_data(dev);
	if (!data)
		return -ENODEV;

	if (!dev->parent ||
	    !of_device_is_compatible(dev->parent->of_node, "google,malibu-cpm-io"))
		return dev_err_probe(dev, -ENODEV,
				     "missing parent CPM controller\n");

	sensors = devm_kcalloc(dev, data->num_ids, sizeof(*sensors), GFP_KERNEL);
	if (!sensors)
		return -ENOMEM;

	for (i = 0; i < data->num_ids; i++) {
		sensors[i].cpm = dev->parent;
		sensors[i].service = data->service;
		sensors[i].id = i;

		tz = devm_thermal_of_zone_register(dev, i, &sensors[i],
						   &malibu_cpm_thermal_ops);
		/* No thermal zone uses this sensor. */
		if (tz == ERR_PTR(-ENODEV))
			continue;
		if (IS_ERR(tz))
			return dev_err_probe(dev, PTR_ERR(tz),
					     "failed to register sensor %u\n", i);
	}

	return 0;
}

static const struct malibu_cpm_thermal_data malibu_tmu_data = {
	.service = MALIBU_CPM_THERMAL_SVC_TMU,
	.num_ids = 17,
};

static const struct malibu_cpm_thermal_data malibu_ntc_data = {
	.service = MALIBU_CPM_THERMAL_SVC_NTC,
	.num_ids = 8,
};

static const struct of_device_id malibu_cpm_thermal_of_match[] = {
	{ .compatible = "google,malibu-cpm-ntc", .data = &malibu_ntc_data },
	{ .compatible = "google,malibu-cpm-tmu", .data = &malibu_tmu_data },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_cpm_thermal_of_match);

static struct platform_driver malibu_cpm_thermal_driver = {
	.probe = malibu_cpm_thermal_probe,
	.driver = {
		.name = "malibu-cpm-thermal",
		.of_match_table = malibu_cpm_thermal_of_match,
	},
};
module_platform_driver(malibu_cpm_thermal_driver);

MODULE_DESCRIPTION("Google Tensor G6 (Malibu) CPM thermal sensor driver");
MODULE_LICENSE("GPL");
