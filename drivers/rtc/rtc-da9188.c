// SPDX-License-Identifier: GPL-2.0-only
/*
 * Real-time clock driver for the DA9188 PMIC on Google Tensor G6 (Malibu).
 *
 * Matches google,da9188-rtc populated under google,malibu-cpm-io in
 * malibu.dtsi, or behind a parent MFD/SPMI regmap when available.
 * CPM RTC mailbox operations use destination 0x0a service 2 with a
 * 2020-01-01 hardware epoch; direct MFD/SPMI regmap offsets remain gated.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/malibu-cpm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

#define DA9188_RTC_EPOCH_2020	1577836800ULL

struct da9188_rtc {
	struct device *dev;
	struct rtc_device *rtc;
	struct regmap *regmap;
	bool use_cpm;
	int alarm_irq;
};

static int da9188_rtc_xfer(struct da9188_rtc *priv, enum malibu_cpm_rtc_op op,
			   struct rtc_time *tm, struct rtc_wkalrm *alrm,
			   unsigned int enabled)
{
	if (priv->regmap)
		return -EOPNOTSUPP;

	if (priv->use_cpm)
		return malibu_cpm_rtc_xfer(priv->dev->parent, op, tm, alrm,
					   enabled);

	return -ENODEV;
}

static int da9188_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);

	return da9188_rtc_xfer(priv, MALIBU_CPM_RTC_READ_TIME, tm, NULL, 0);
}

static int da9188_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);

	return da9188_rtc_xfer(priv, MALIBU_CPM_RTC_SET_TIME, tm, NULL, 0);
}

static int da9188_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);

	return da9188_rtc_xfer(priv, MALIBU_CPM_RTC_READ_ALARM, NULL, alrm, 0);
}

static int da9188_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);

	return da9188_rtc_xfer(priv, MALIBU_CPM_RTC_SET_ALARM, NULL, alrm, 0);
}

static int da9188_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct da9188_rtc *priv = dev_get_drvdata(dev);

	return da9188_rtc_xfer(priv, MALIBU_CPM_RTC_ALARM_IRQ_ENABLE, NULL,
			       NULL, enabled);
}

static const struct rtc_class_ops da9188_rtc_ops = {
	.read_time = da9188_rtc_read_time,
	.set_time = da9188_rtc_set_time,
	.read_alarm = da9188_rtc_read_alarm,
	.set_alarm = da9188_rtc_set_alarm,
	.alarm_irq_enable = da9188_rtc_alarm_irq_enable,
};

static irqreturn_t da9188_rtc_alarm_irq(int irq, void *data)
{
	struct da9188_rtc *priv = data;

	rtc_update_irq(priv->rtc, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static int da9188_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct da9188_rtc *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	if (dev->parent) {
		priv->regmap = dev_get_regmap(dev->parent, NULL);
		priv->use_cpm = of_device_is_compatible(dev->parent->of_node,
							"google,malibu-cpm-io");
	}

	if (!priv->regmap && !priv->use_cpm)
		return dev_err_probe(dev, -ENODEV,
				     "no parent regmap or CPM controller\n");

	platform_set_drvdata(pdev, priv);

	priv->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(priv->rtc))
		return dev_err_probe(dev, PTR_ERR(priv->rtc),
				     "failed to allocate RTC device\n");

	priv->rtc->ops = &da9188_rtc_ops;
	priv->rtc->range_min = DA9188_RTC_EPOCH_2020;
	priv->rtc->range_max = U32_MAX;

	device_init_wakeup(dev, of_property_read_bool(dev->of_node,
						      "wakeup-source"));

	ret = platform_get_irq_optional(pdev, 0);
	if (ret < 0 && ret != -ENXIO)
		return dev_err_probe(dev, ret, "failed to parse alarm IRQ\n");
	if (ret > 0) {
		priv->alarm_irq = ret;
		ret = devm_request_threaded_irq(dev, priv->alarm_irq, NULL,
						da9188_rtc_alarm_irq,
						IRQF_ONESHOT,
						"da9188-rtc", priv);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request alarm IRQ\n");
		if (device_can_wakeup(dev)) {
			ret = devm_pm_set_wake_irq(dev, priv->alarm_irq);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to set wake IRQ\n");
		}
	}

	return devm_rtc_register_device(priv->rtc);
}

static const struct of_device_id da9188_rtc_of_match[] = {
	{ .compatible = "google,da9188-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, da9188_rtc_of_match);

static struct platform_driver da9188_rtc_driver = {
	.probe = da9188_rtc_probe,
	.driver = {
		.name = "da9188-rtc",
		.of_match_table = da9188_rtc_of_match,
	},
};
module_platform_driver(da9188_rtc_driver);

MODULE_DESCRIPTION("Google Malibu DA9188 PMIC RTC driver");
MODULE_LICENSE("GPL");
