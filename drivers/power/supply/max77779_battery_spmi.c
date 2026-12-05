// SPDX-License-Identifier: GPL-2.0-only
/*
 * SPMI transport driver for the MAX77779 fuel gauge.
 */

#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#include "max77779_battery.h"

static const struct max77779_battery_bus_ops max77779_battery_spmi_ops = {
	.rsense_required = false,
};

static int max77779_battery_spmi_probe(struct spmi_device *sdev)
{
	struct regmap *map;

	map = devm_regmap_init_spmi_ext(sdev, &max77779_spmi_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	return max77779_battery_probe(&sdev->dev, map,
				      &max77779_battery_spmi_ops);
}

static const struct of_device_id max77779_battery_spmi_of_match[] = {
	{ .compatible = "maxim,max77779-fg-spmi" },
	{ .compatible = "maxim,max77779fg-spmi" },
	{}
};
MODULE_DEVICE_TABLE(of, max77779_battery_spmi_of_match);

static struct spmi_driver max77779_battery_spmi_driver = {
	.driver = {
		.name = "max77779-battery-spmi",
		.of_match_table = max77779_battery_spmi_of_match,
	},
	.probe = max77779_battery_spmi_probe,
};
module_spmi_driver(max77779_battery_spmi_driver);

MODULE_DESCRIPTION("MAX77779 fuel gauge SPMI driver");
MODULE_LICENSE("GPL");
