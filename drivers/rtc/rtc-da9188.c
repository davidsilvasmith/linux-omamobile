// SPDX-License-Identifier: GPL-2.0-only
/*
 * Real-time clock driver for the DA9188 PMIC on Google Tensor G6 (Malibu).
 *
 * Matches google,da9188-rtc populated under google,malibu-cpm-io in
 * malibu.dtsi. The CPM firmware owns the PMIC, so all accesses are mailbox
 * requests to it. The RTC counts seconds since 2020-01-01 in 32 bits.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/malibu-cpm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/rtc.h>

#define DA9188_RTC_EPOCH_2020	1577836800ULL

static int da9188_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	return malibu_cpm_rtc_xfer(dev->parent, MALIBU_CPM_RTC_READ_TIME,
				   tm, NULL, 0);
}

static int da9188_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	return malibu_cpm_rtc_xfer(dev->parent, MALIBU_CPM_RTC_SET_TIME,
				   tm, NULL, 0);
}

static int da9188_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	return malibu_cpm_rtc_xfer(dev->parent, MALIBU_CPM_RTC_READ_ALARM,
				   NULL, alrm, 0);
}

static int da9188_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	return malibu_cpm_rtc_xfer(dev->parent, MALIBU_CPM_RTC_SET_ALARM,
				   NULL, alrm, 0);
}

static int da9188_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	return malibu_cpm_rtc_xfer(dev->parent, MALIBU_CPM_RTC_ALARM_IRQ_ENABLE,
				   NULL, NULL, enabled);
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
	struct rtc_device *rtc = data;

	rtc_update_irq(rtc, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static int da9188_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rtc_device *rtc;
	int irq, ret;

	if (!dev->parent ||
	    !of_device_is_compatible(dev->parent->of_node, "google,malibu-cpm-io"))
		return dev_err_probe(dev, -ENODEV,
				     "missing parent CPM controller\n");

	rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc))
		return dev_err_probe(dev, PTR_ERR(rtc),
				     "failed to allocate RTC device\n");

	rtc->ops = &da9188_rtc_ops;
	rtc->range_min = DA9188_RTC_EPOCH_2020;
	rtc->range_max = U32_MAX;

	device_init_wakeup(dev, of_property_read_bool(dev->of_node,
						      "wakeup-source"));

	irq = platform_get_irq_optional(pdev, 0);
	if (irq < 0 && irq != -ENXIO)
		return dev_err_probe(dev, irq, "failed to parse alarm IRQ\n");
	if (irq > 0) {
		ret = devm_request_threaded_irq(dev, irq, NULL,
						da9188_rtc_alarm_irq,
						IRQF_ONESHOT,
						"da9188-rtc", rtc);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request alarm IRQ\n");
		if (device_can_wakeup(dev)) {
			ret = devm_pm_set_wake_irq(dev, irq);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to set wake IRQ\n");
		}
	}

	return devm_rtc_register_device(rtc);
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
