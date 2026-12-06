// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G6 (Malibu) PCIe PHY driver.
 *
 * Matches google,malibu-pcie-phy (top, phy_sram, and phy register windows)
 * shared by the Malibu pcie0 (modem) and pcie1 (Wi-Fi) root complexes.
 * Hardware calibration and SRAM load sequences remain gated until live
 * Slot-B hardware verification; this driver provides resource validation,
 * CPM runtime PM power-domain sequencing, and generic PHY lifecycle hooks.
 */

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

struct malibu_pcie_phy {
	struct device *dev;
	void __iomem *top;
	void __iomem *phy_sram;
	void __iomem *phy;
	struct phy *generic_phy;
	struct mutex lock; /* Serializes PHY lifecycle transitions. */
	bool initialized;
	bool powered;
};

static int malibu_pcie_phy_init(struct phy *phy)
{
	struct malibu_pcie_phy *priv = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&priv->lock);
	if (priv->initialized)
		return 0;

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret)
		return ret;

	priv->initialized = true;
	return 0;
}

static int malibu_pcie_phy_exit(struct phy *phy)
{
	struct malibu_pcie_phy *priv = phy_get_drvdata(phy);

	guard(mutex)(&priv->lock);
	if (!priv->initialized)
		return 0;

	priv->initialized = false;
	pm_runtime_put_sync(priv->dev);
	return 0;
}

static int malibu_pcie_phy_power_on(struct phy *phy)
{
	struct malibu_pcie_phy *priv = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&priv->lock);
	if (priv->powered)
		return 0;

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret)
		return ret;

	priv->powered = true;
	return 0;
}

static int malibu_pcie_phy_power_off(struct phy *phy)
{
	struct malibu_pcie_phy *priv = phy_get_drvdata(phy);

	guard(mutex)(&priv->lock);
	if (!priv->powered)
		return 0;

	priv->powered = false;
	pm_runtime_put_sync(priv->dev);
	return 0;
}

static int malibu_pcie_phy_set_mode(struct phy *phy, enum phy_mode mode,
				    int submode)
{
	if (mode != PHY_MODE_PCIE)
		return -EINVAL;

	return 0;
}

static const struct phy_ops malibu_pcie_phy_ops = {
	.init = malibu_pcie_phy_init,
	.exit = malibu_pcie_phy_exit,
	.power_on = malibu_pcie_phy_power_on,
	.power_off = malibu_pcie_phy_power_off,
	.set_mode = malibu_pcie_phy_set_mode,
	.owner = THIS_MODULE,
};

static int malibu_pcie_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct malibu_pcie_phy *priv;
	struct phy_provider *provider;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);

	priv->top = devm_platform_ioremap_resource_byname(pdev, "top");
	if (IS_ERR(priv->top))
		return dev_err_probe(dev, PTR_ERR(priv->top),
				     "failed to map top registers\n");

	priv->phy_sram = devm_platform_ioremap_resource_byname(pdev, "phy_sram");
	if (IS_ERR(priv->phy_sram))
		return dev_err_probe(dev, PTR_ERR(priv->phy_sram),
				     "failed to map phy_sram region\n");

	priv->phy = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(priv->phy))
		return dev_err_probe(dev, PTR_ERR(priv->phy),
				     "failed to map phy registers\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable runtime PM\n");

	priv->generic_phy = devm_phy_create(dev, NULL, &malibu_pcie_phy_ops);
	if (IS_ERR(priv->generic_phy))
		return dev_err_probe(dev, PTR_ERR(priv->generic_phy),
				     "failed to create PCIe PHY\n");

	phy_set_drvdata(priv->generic_phy, priv);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return dev_err_probe(dev, PTR_ERR(provider),
				     "failed to register PHY provider\n");

	return 0;
}

static const struct of_device_id malibu_pcie_phy_of_match[] = {
	{ .compatible = "google,malibu-pcie-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_pcie_phy_of_match);

static struct platform_driver malibu_pcie_phy_driver = {
	.probe = malibu_pcie_phy_probe,
	.driver = {
		.name = "google-malibu-pcie-phy",
		.of_match_table = malibu_pcie_phy_of_match,
	},
};
module_platform_driver(malibu_pcie_phy_driver);

MODULE_DESCRIPTION("Google Tensor G6 (Malibu) PCIe PHY driver");
MODULE_LICENSE("GPL");
