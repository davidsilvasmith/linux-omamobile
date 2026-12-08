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
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/unaligned.h>

#define MALIBU_PCIE_PHY_CTRL		0x18
#define MALIBU_PCIE_PHY_INIT_DONE	BIT(4)
#define MALIBU_PCIE_PHY_SRAM_READY	BIT(7)
#define MALIBU_PCIE_PHY_READY_POLL_US	50
#define MALIBU_PCIE_PHY_READY_TMO_US	1000000
#define MALIBU_PCIE_PHY_FW_NAME		"malibu_pcie_phy_fw.bin"
#define MALIBU_PCIE_PHY_FW_REC_SIZE	6

struct malibu_pcie_phy {
	struct device *dev;
	void __iomem *top;
	void __iomem *phy_sram;
	resource_size_t phy_sram_size;
	void __iomem *phy;
	struct phy *generic_phy;
	struct mutex lock; /* Serializes PHY lifecycle transitions. */
	bool initialized;
	bool powered;
};

struct malibu_pcie_phy_reg {
	u32 offset;
	u32 val;
};

static const struct malibu_pcie_phy_reg malibu_pcie_phy_init_seq[] = {
	{ 0xc004, 0x080f }, { 0xc008, 0x0038 }, { 0xc00c, 0x02f8 },
	{ 0xc010, 0x0004 }, { 0xc014, 0x080f }, { 0xc018, 0x0007 },
	{ 0xc01c, 0x02f9 }, { 0xc020, 0x0004 }, { 0xc024, 0x9016 },
	{ 0xc104, 0x080f }, { 0xc108, 0x0038 }, { 0xc10c, 0x02f8 },
	{ 0xc110, 0x0004 }, { 0xc114, 0x080f }, { 0xc118, 0x0007 },
	{ 0xc11c, 0x02f9 }, { 0xc120, 0x0004 }, { 0xc124, 0x9016 },
	{ 0xc404, 0x080f }, { 0xc408, 0x000c }, { 0xc40c, 0x00c4 },
	{ 0xc410, 0x0003 }, { 0xc414, 0x9016 },
};

static int malibu_pcie_phy_load_sram_fw(struct malibu_pcie_phy *priv)
{
	const struct firmware *fw;
	size_t count, i;
	int ret;

	ret = firmware_request_nowarn(&fw, MALIBU_PCIE_PHY_FW_NAME, priv->dev);
	if (ret) {
		dev_warn(priv->dev, "PCIe PHY firmware %s unavailable (%d); skipping SRAM patch\n",
			 MALIBU_PCIE_PHY_FW_NAME, ret);
		return 0;
	}

	count = min_t(size_t, fw->size / MALIBU_PCIE_PHY_FW_REC_SIZE,
		      priv->phy_sram_size / sizeof(u32));
	for (i = 0; i < count; i++) {
		const u8 *rec = fw->data + i * MALIBU_PCIE_PHY_FW_REC_SIZE;
		u32 offset = get_unaligned_le32(rec);
		u16 val = get_unaligned_le16(rec + sizeof(u32));

		if ((resource_size_t)offset + sizeof(u32) > priv->phy_sram_size) {
			dev_err(priv->dev, "PHY FW offset out of range: %#x/%pa\n",
				offset, &priv->phy_sram_size);
			release_firmware(fw);
			return -EFAULT;
		}
		writel_relaxed(val, priv->phy_sram + offset);
	}

	release_firmware(fw);
	return 0;
}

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
	u32 ctrl;
	size_t i;
	int ret;

	guard(mutex)(&priv->lock);
	if (priv->powered)
		return 0;

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret)
		return ret;

	ret = readl_poll_timeout(priv->phy + MALIBU_PCIE_PHY_CTRL, ctrl,
				 ctrl & MALIBU_PCIE_PHY_SRAM_READY,
				 MALIBU_PCIE_PHY_READY_POLL_US,
				 MALIBU_PCIE_PHY_READY_TMO_US);
	if (ret) {
		dev_err(priv->dev, "PCIe PHY SRAM init timeout (ctrl=%#x)\n", ctrl);
		goto err_pm_put;
	}

	if (!(ctrl & MALIBU_PCIE_PHY_INIT_DONE)) {
		ret = malibu_pcie_phy_load_sram_fw(priv);
		if (ret)
			goto err_pm_put;

		for (i = 0; i < ARRAY_SIZE(malibu_pcie_phy_init_seq); i++)
			writel_relaxed(malibu_pcie_phy_init_seq[i].val,
				       priv->phy_sram +
				       malibu_pcie_phy_init_seq[i].offset);
		/* Ensure SRAM patch and overrides complete before INIT_DONE. */
		wmb();

		ctrl = readl(priv->phy + MALIBU_PCIE_PHY_CTRL);
		writel(ctrl | MALIBU_PCIE_PHY_INIT_DONE,
		       priv->phy + MALIBU_PCIE_PHY_CTRL);
	}

	priv->powered = true;
	return 0;

err_pm_put:
	pm_runtime_put_sync(priv->dev);
	return ret;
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

	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "phy_sram");
	if (!res)
		return dev_err_probe(dev, -EINVAL,
				     "missing phy_sram resource\n");
	priv->phy_sram_size = resource_size(res);
	priv->phy_sram = devm_ioremap_resource(dev, res);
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
