// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/usb/role.h>

#define MALIBU_USB_TOP_CFG1		0x4
#define MALIBU_USB_TOP_CFG1_USB2_ONLY	BIT(5)

/* bounded retry for transient repeater I2C arbitration loss bursts */
#define MALIBU_DWC3_REPEATER_INIT_RETRIES	4
#define MALIBU_DWC3_REPEATER_RETRY_MS		50

static const char * const malibu_dwc3_pd_names[] = { "psw", "top" };

static const struct dev_pm_domain_attach_data malibu_dwc3_pd_data = {
	.pd_names = malibu_dwc3_pd_names,
	.num_pd_names = ARRAY_SIZE(malibu_dwc3_pd_names),
	.pd_flags = PD_FLAG_DEV_LINK_ON,
};

struct malibu_dwc3 {
	struct device *dev;
	void __iomem *top;
	struct clk_bulk_data clks[3];
	struct reset_control_bulk_data resets[5];
	struct usb_role_switch *phy_switch;
	struct phy *repeater_phy;
	struct usb_role_switch *role_switch;
	enum usb_role role;
	bool repeater_active;
	bool suspended;
	bool powered;
};

/* Serialize callback entry with clearing a removed switch's private data. */
static DEFINE_MUTEX(malibu_dwc3_role_lock);

static int malibu_dwc3_disconnect(struct malibu_dwc3 *malibu)
{
	int ret;

	ret = usb_role_switch_set_role(malibu->phy_switch, USB_ROLE_NONE);
	if (ret)
		return ret;
	if (!malibu->repeater_active)
		return 0;
	ret = phy_exit(malibu->repeater_phy);
	if (!ret)
		malibu->repeater_active = false;
	return ret;
}

static int malibu_dwc3_apply_role(struct malibu_dwc3 *malibu, enum usb_role role)
{
	const char *stage = "repeater";
	int ret = 0;

	dev_info_ratelimited(malibu->dev, "USB2 role request: %s\n", usb_role_string(role));
	if (role == USB_ROLE_NONE) {
		ret = malibu_dwc3_disconnect(malibu);
		dev_info_ratelimited(malibu->dev, "USB2 disconnect result: %d\n", ret);
		return ret;
	}
	if (role != USB_ROLE_DEVICE)
		return -EOPNOTSUPP;

	if (!malibu->repeater_active) {
		unsigned int attempt;

		for (attempt = 0;
		     attempt < MALIBU_DWC3_REPEATER_INIT_RETRIES;
		     attempt++) {
			ret = phy_init(malibu->repeater_phy);
			if (ret != -EAGAIN)
				break;
			if (attempt + 1 < MALIBU_DWC3_REPEATER_INIT_RETRIES) {
				dev_info_ratelimited(malibu->dev,
						     "USB2 repeater init -EAGAIN (%u/%u), retrying\n",
						     attempt + 1,
						     MALIBU_DWC3_REPEATER_INIT_RETRIES);
				msleep(MALIBU_DWC3_REPEATER_RETRY_MS);
			}
		}
		if (!ret) {
			malibu->repeater_active = true;
			if (attempt)
				dev_info_ratelimited(malibu->dev,
						     "USB2 repeater init recovered after %u -EAGAIN %s\n",
						     attempt,
						     attempt == 1 ? "retry" : "retries");
		}
	}
	if (!ret) {
		stage = "PHY";
		ret = usb_role_switch_set_role(malibu->phy_switch, USB_ROLE_DEVICE);
	}
	dev_info_ratelimited(malibu->dev, "USB2 device role %s result: %d\n", stage, ret);
	if (ret && malibu_dwc3_disconnect(malibu))
		dev_warn(malibu->dev, "failed to fully roll back USB2 role\n");
	return ret;
}

static int malibu_dwc3_set_role(struct usb_role_switch *sw, enum usb_role role)
{
	struct malibu_dwc3 *malibu;

	guard(mutex)(&malibu_dwc3_role_lock);
	malibu = usb_role_switch_get_drvdata(sw);
	if (!malibu)
		return -ENODEV;
	if (role != USB_ROLE_NONE && role != USB_ROLE_DEVICE)
		return -EOPNOTSUPP;
	malibu->role = role;
	if (malibu->suspended)
		return 0;
	return malibu_dwc3_apply_role(malibu, role);
}

static void malibu_dwc3_unregister_role(void *data)
{
	struct malibu_dwc3 *malibu = data;
	struct usb_role_switch *sw = malibu->role_switch;

	if (!sw)
		return;
	scoped_guard(mutex, &malibu_dwc3_role_lock) {
		usb_role_switch_set_drvdata(sw, NULL);
		if (malibu_dwc3_disconnect(malibu))
			dev_warn(malibu->dev, "failed to fully disconnect USB2 on removal\n");
	}
	usb_role_switch_unregister(sw);
}

static void malibu_dwc3_put_switch(void *data)
{
	usb_role_switch_put(data);
}

static int malibu_dwc3_get_switch(struct device *dev, struct device_node *node,
				  const struct bus_type *bus, const char *compatible,
				  struct usb_role_switch **out)
{
	struct device *supplier __free(put_device) = NULL;
	struct device_link *link;
	struct usb_role_switch *sw;
	int ret;

	if (!node || !of_device_is_compatible(node, compatible))
		return -EINVAL;
	supplier = bus_find_device_by_fwnode(bus, of_fwnode_handle(node));
	if (!supplier)
		return -EPROBE_DEFER;
	link = device_link_add(dev, supplier, DL_FLAG_AUTOREMOVE_CONSUMER | DL_FLAG_PM_RUNTIME);
	if (!link)
		return -EINVAL;
	if (READ_ONCE(link->status) != DL_STATE_CONSUMER_PROBE)
		return -EPROBE_DEFER;
	sw = usb_role_switch_find_by_fwnode(of_fwnode_handle(node));
	if (!sw)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, malibu_dwc3_put_switch, sw);
	if (!ret)
		*out = sw;
	return ret;
}

static int malibu_dwc3_get_role_endpoints(struct malibu_dwc3 *malibu)
{
	struct device *dev = malibu->dev;
	struct device_node *child __free(device_node) =
		of_get_next_available_child(dev->of_node, NULL);
	struct device_node *phy __free(device_node) = of_parse_phandle(child, "phys", 0);
	int ret;

	ret = malibu_dwc3_get_switch(dev, phy, &platform_bus_type,
				     "google,malibu-usb2-phy", &malibu->phy_switch);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get USB2 PHY switch\n");
	malibu->repeater_phy = devm_phy_get(dev, "repeater");
	if (IS_ERR(malibu->repeater_phy))
		return dev_err_probe(dev, PTR_ERR(malibu->repeater_phy),
				     "failed to get USB2 repeater PHY\n");
	return 0;
}

static int malibu_dwc3_register_role(struct malibu_dwc3 *malibu)
{
	struct device *dev = malibu->dev;
	struct usb_role_switch_desc desc = {
		.fwnode = dev_fwnode(dev),
		.set = malibu_dwc3_set_role,
		.driver_data = malibu,
	};
	struct usb_role_switch *sw;
	int ret;

	ret = malibu_dwc3_disconnect(malibu);
	if (ret)
		return ret;
	ret = devm_add_action(dev, malibu_dwc3_unregister_role, malibu);
	if (ret)
		return ret;
	sw = usb_role_switch_register(dev, &desc);
	if (IS_ERR(sw))
		return PTR_ERR(sw);
	malibu->role_switch = sw;
	dev_info(dev, "USB2 role switch registered in disconnected state\n");
	return 0;
}

static int malibu_dwc3_check_child(struct device_node *node)
{
	const char *mode, *speed;
	bool found = false;

	for_each_available_child_of_node_scoped(node, child) {
		if (found || !of_device_is_compatible(child, "snps,dwc3"))
			return -EINVAL;

		if (of_property_read_string(child, "dr_mode", &mode) ||
		    strcmp(mode, "peripheral") ||
		    of_property_read_string(child, "maximum-speed", &speed) ||
		    strcmp(speed, "high-speed"))
			return -EINVAL;

		if (of_property_count_strings(child, "phy-names") != 1 ||
		    of_property_match_string(child, "phy-names", "usb2-phy") ||
		    !of_property_present(child, "phys") ||
		    !of_property_present(child, "iommus") ||
		    of_property_present(child, "usb-role-switch"))
			return -EINVAL;

		found = true;
	}

	return found ? 0 : -ENODEV;
}

static void malibu_dwc3_put_runtime(void *data)
{
	pm_runtime_put_sync_suspend(data);
}

static int malibu_dwc3_power_on(struct malibu_dwc3 *malibu)
{
	u32 value;
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(malibu->clks), malibu->clks);
	if (ret) {
		dev_err(malibu->dev, "failed to enable wrapper clocks: %pe\n",
			ERR_PTR(ret));
		return ret;
	}

	/* Unreset APB/top CSRs before latching USB2-only with core resets held. */
	ret = reset_control_bulk_deassert(2, &malibu->resets[3]);
	if (ret) {
		dev_err(malibu->dev, "failed to release wrapper APB/top resets: %pe\n",
			ERR_PTR(ret));
		goto disable_clks;
	}

	value = readl(malibu->top + MALIBU_USB_TOP_CFG1);
	writel(value | MALIBU_USB_TOP_CFG1_USB2_ONLY,
	       malibu->top + MALIBU_USB_TOP_CFG1);

	ret = reset_control_bulk_deassert(3, malibu->resets);
	if (ret) {
		dev_err(malibu->dev, "failed to release wrapper core resets: %pe\n",
			ERR_PTR(ret));
		reset_control_bulk_assert(2, &malibu->resets[3]);
		goto disable_clks;
	}

	if (!(readl(malibu->top + MALIBU_USB_TOP_CFG1) &
	      MALIBU_USB_TOP_CFG1_USB2_ONLY)) {
		dev_err(malibu->dev, "USB2-only mode did not latch\n");
		reset_control_bulk_assert(ARRAY_SIZE(malibu->resets),
					  malibu->resets);
		ret = -EIO;
		goto disable_clks;
	}

	malibu->powered = true;
	return 0;

disable_clks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(malibu->clks), malibu->clks);
	return ret;
}

static void malibu_dwc3_power_off(void *data)
{
	struct malibu_dwc3 *malibu = data;
	int ret;

	if (!malibu->powered)
		return;

	malibu->powered = false;
	ret = reset_control_bulk_assert(ARRAY_SIZE(malibu->resets), malibu->resets);
	if (ret)
		dev_warn(malibu->dev, "failed to assert wrapper resets: %pe\n",
			 ERR_PTR(ret));
	clk_bulk_disable_unprepare(ARRAY_SIZE(malibu->clks), malibu->clks);
}

static int malibu_dwc3_suspend(struct device *dev)
{
	struct malibu_dwc3 *malibu = dev_get_drvdata(dev);
	int ret;

	if (malibu->role_switch) {
		guard(mutex)(&malibu_dwc3_role_lock);
		ret = malibu_dwc3_disconnect(malibu);
		if (ret)
			return ret;
		malibu->suspended = true;
	}

	malibu_dwc3_power_off(malibu);
	return 0;
}

static int malibu_dwc3_resume(struct device *dev)
{
	struct malibu_dwc3 *malibu = dev_get_drvdata(dev);
	int ret;

	ret = malibu_dwc3_power_on(malibu);
	if (ret)
		return ret;

	if (malibu->role_switch) {
		guard(mutex)(&malibu_dwc3_role_lock);
		malibu->suspended = false;
		if (malibu->role == USB_ROLE_DEVICE) {
			ret = malibu_dwc3_apply_role(malibu, USB_ROLE_DEVICE);
			if (ret) {
				malibu_dwc3_power_off(malibu);
				return ret;
			}
		}
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(malibu_dwc3_pm_ops, malibu_dwc3_suspend,
				malibu_dwc3_resume);

static int malibu_dwc3_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_list *domains;
	struct malibu_dwc3 *malibu;
	struct resource *res;
	bool role_routing;
	int ret;

	ret = malibu_dwc3_check_child(dev->of_node);
	if (ret)
		return dev_err_probe(dev, ret, "expected one USB2 peripheral controller\n");

	malibu = devm_kzalloc(dev, sizeof(*malibu), GFP_KERNEL);
	if (!malibu)
		return -ENOMEM;
	malibu->dev = dev;
	platform_set_drvdata(pdev, malibu);

	role_routing = of_property_read_bool(dev->of_node, "usb-role-switch");
	if (role_routing) {
		ret = malibu_dwc3_get_role_endpoints(malibu);
		if (ret)
			return ret;
	}

	malibu->top = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(malibu->top))
		return PTR_ERR(malibu->top);
	if (resource_size(res) < MALIBU_USB_TOP_CFG1 + sizeof(u32))
		return dev_err_probe(dev, -EINVAL, "USB top register range is too small\n");

	malibu->clks[0].id = "non-sticky";
	malibu->clks[1].id = "sticky";
	malibu->clks[2].id = "usb2-apb";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(malibu->clks), malibu->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get wrapper clocks\n");

	malibu->resets[0].id = "non-sticky";
	malibu->resets[1].id = "sticky";
	malibu->resets[2].id = "drd-bus";
	malibu->resets[3].id = "usb2-apb";
	malibu->resets[4].id = "top";
	ret = devm_reset_control_bulk_get_exclusive(dev, ARRAY_SIZE(malibu->resets),
						    malibu->resets);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get wrapper resets\n");

	ret = devm_pm_domain_attach_list(dev, &malibu_dwc3_pd_data, &domains);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to attach USB power domains\n");
	if (ret != ARRAY_SIZE(malibu_dwc3_pd_names))
		return dev_err_probe(dev, -ENODEV, "USB power domains unavailable\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/* Retain wrapper power through generic DWC3 child probe and removal. */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power USB wrapper\n");
	ret = devm_add_action_or_reset(dev, malibu_dwc3_put_runtime, dev);
	if (ret)
		return ret;

	ret = malibu_dwc3_power_on(malibu);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, malibu_dwc3_power_off, malibu);
	if (ret)
		return ret;

	/* The child PHY accesses its configuration registers via the USB2 APB. */
	ret = devm_of_platform_populate(dev);
	if (ret)
		return ret;
	if (role_routing)
		return malibu_dwc3_register_role(malibu);
	return 0;
}

static void malibu_dwc3_shutdown(struct platform_device *pdev)
{
	struct malibu_dwc3 *malibu = platform_get_drvdata(pdev);

	if (!malibu)
		return;

	if (malibu->role_switch) {
		scoped_guard(mutex, &malibu_dwc3_role_lock)
			malibu->suspended = true;
	}

	/*
	 * Stop child DWC3 gadget transfers, clear DCTL.RUN_STOP, and exit
	 * the USB2 PHY while the wrapper APB clock and reset remain active.
	 */
	devm_of_platform_depopulate(malibu->dev);

	if (malibu->role_switch) {
		scoped_guard(mutex, &malibu_dwc3_role_lock) {
			if (malibu_dwc3_disconnect(malibu))
				dev_warn(malibu->dev,
					 "failed to disconnect USB2 on shutdown\n");
		}
	}

	malibu_dwc3_power_off(malibu);
}

static const struct of_device_id malibu_dwc3_of_match[] = {
	{ .compatible = "google,malibu-dwc3" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_dwc3_of_match);

static struct platform_driver malibu_dwc3_driver = {
	.probe = malibu_dwc3_probe,
	.shutdown = malibu_dwc3_shutdown,
	.driver = {
		.name = "dwc3-google-malibu",
		.of_match_table = malibu_dwc3_of_match,
		.pm = pm_sleep_ptr(&malibu_dwc3_pm_ops),
	},
};
module_platform_driver(malibu_dwc3_driver);

MODULE_DESCRIPTION("Google Malibu DWC3 USB2 platform driver");
MODULE_LICENSE("GPL");
