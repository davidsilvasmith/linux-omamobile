// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Tensor G6 (Malibu) DesignWare PCIe host controller driver.
 *
 * Matches google,malibu-pcie (pcie0@49de024 for the modem slot and
 * pcie1@49de08c for Wi-Fi) with wrapper top/sii/psm_state register banks,
 * DWC dbi/atu/config regions, shared google,malibu-pcie-phy, PERST# GPIO,
 * split MSI0..MSI7 IRQs, and optional runtime PM / CPM power domains.
 *
 * Implements wrapper reset release, SII/DBI/syscon initialization, and
 * app_ltssm_en link training for Malibu PCIe controllers.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pci.h>
#include <linux/pci-pwrctrl.h>
#include <linux/phy/phy.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#include "pcie-designware.h"

struct malibu_pcie {
	struct dw_pcie pci;
	void __iomem *top;
	void __iomem *sii;
	void __iomem *psm_state;
	struct regmap *top_psm_map;
	struct regmap *subsys_gen_map;
	struct phy *phy;
	struct gpio_desc *reset_gpio;
	int link_down_irq;
	int ltssm_irq;
	int aggr_err_irq;
	bool l1ss_reported;
};

#define to_malibu_pcie(dw_pcie) \
	container_of((dw_pcie), struct malibu_pcie, pci)

#define MALIBU_PCIE_PSM_STATE_MASK	GENMASK(4, 0)
#define MALIBU_PCIE_PSM_STATE_ON	0x10
#define MALIBU_PCIE_PSM_POLL_US		100
#define MALIBU_PCIE_PSM_TIMEOUT_US	100000

#define MALIBU_PCIE_TOP_SW_RESET_N		0x60
#define MALIBU_PCIE_SII_LINK_CTRL		0x08
#define MALIBU_PCIE_SII_APP_LTSSM_EN		BIT(0)
#define MALIBU_PCIE_SII_INTR_ENABLE		0x0c
#define MALIBU_PCIE_SII_INTR_INIT_MASK		0xf800
#define MALIBU_PCIE_SII_LINK_CFG		0x94
#define MALIBU_PCIE_SII_LINK_CFG_MASK		0x0e000000
#define MALIBU_PCIE_SII_LTSSM_PREP		0x380
#define MALIBU_PCIE_SII_LTSSM_PREP_VAL		0x80
#define MALIBU_PCIE_SUBSYS_GEN_CTRL		0x40
#define MALIBU_PCIE_SUBSYS_GEN_KEEP_MASK	0x70007U
#define MALIBU_PCIE_DBI_MISC_CTRL		0xb44
#define MALIBU_PCIE_DBI_L1SUB_T_POWER_OFF	GENMASK(1, 0)
#define MALIBU_PCIE_DBI_L1SUB_T_L1_2		GENMASK(5, 2)
#define MALIBU_PCIE_DBI_L1SUB_T_PCLKACK		GENMASK(7, 6)
#define MALIBU_PCIE_DBI_L1SUB_TIMING_MASK	GENMASK(7, 0)
#define MALIBU_PCIE_DBI_MISC_CTRL_BIT		BIT(8)
#define MALIBU_PCIE_L1SS_T_POWER_ON_SCALE	1	/* 10 us units */
#define MALIBU_PCIE_L1SS_T_POWER_ON_VALUE	20	/* 200 us */
#define MALIBU_PCIE_L1SS_CM_RESTORE_US		42
#define MALIBU_PCIE_DBI_LTR_CTRL		0xc80
#define MALIBU_PCIE_DBI_LTR_CTRL_VAL		2
#define MALIBU_PCIE_LINK_TRAINING_BIT		BIT(29)

/*
 * DBI 0xb44[7:0] carries L1.2 entry timings on gs201, whereas on Malibu only
 * BIT(8) is currently silicon-proven. Keep [7:0] readback-preserved by default
 * and require explicit opt-in before testing gs201-derived timing fields.
 */
static bool l1ss_l1sub_timing_override;
module_param(l1ss_l1sub_timing_override, bool, 0444);
MODULE_PARM_DESC(l1ss_l1sub_timing_override,
		 "Override DBI 0xb44[7:0] with gs201-derived L1.2 timings (default: preserve)");

static int malibu_pcie_verify_psm_on(struct malibu_pcie *pcie)
{
	struct device *dev = pcie->pci.dev;
	u32 psm = 0;
	int ret;

	if (pcie->top_psm_map) {
		ret = regmap_read_poll_timeout(pcie->top_psm_map, 0, psm,
					       (psm & MALIBU_PCIE_PSM_STATE_MASK) ==
					       MALIBU_PCIE_PSM_STATE_ON,
					       MALIBU_PCIE_PSM_POLL_US,
					       MALIBU_PCIE_PSM_TIMEOUT_US);
		if (ret) {
			dev_err(dev,
				"PCIe top PSM not ON (top_psm_state=%#x)\n",
				psm);
			return -EIO;
		}
	}

	ret = readl_poll_timeout(pcie->psm_state, psm,
				 (psm & MALIBU_PCIE_PSM_STATE_MASK) ==
				 MALIBU_PCIE_PSM_STATE_ON,
				 MALIBU_PCIE_PSM_POLL_US,
				 MALIBU_PCIE_PSM_TIMEOUT_US);
	if (ret) {
		dev_err(dev, "PCIe ctrl PSM not ON (psm_state=%#x)\n", psm);
		return -EIO;
	}

	return 0;
}

static void malibu_pcie_setup_l1ss(struct malibu_pcie *pcie)
{
	struct dw_pcie *pci = &pcie->pci;
	u32 pre_cap, post_cap;
	u32 pre_misc, post_misc;
	u32 val;
	u16 l1ss;

	l1ss = dw_pcie_find_ext_capability(pci, PCI_EXT_CAP_ID_L1SS);
	if (!l1ss) {
		dev_warn(pci->dev, "no L1 PM Substates capability in DBI\n");
		pci->l1ss_support = false;
		return;
	}

	pre_cap = dw_pcie_readl_dbi(pci, l1ss + PCI_L1SS_CAP);
	pre_misc = dw_pcie_readl_dbi(pci, MALIBU_PCIE_DBI_MISC_CTRL);

	val = pre_cap;
	val &= ~(PCI_L1SS_CAP_CM_RESTORE_TIME | PCI_L1SS_CAP_P_PWR_ON_SCALE |
		 PCI_L1SS_CAP_P_PWR_ON_VALUE);
	val |= FIELD_PREP(PCI_L1SS_CAP_CM_RESTORE_TIME,
			  MALIBU_PCIE_L1SS_CM_RESTORE_US) |
	       FIELD_PREP(PCI_L1SS_CAP_P_PWR_ON_SCALE,
			  MALIBU_PCIE_L1SS_T_POWER_ON_SCALE) |
	       FIELD_PREP(PCI_L1SS_CAP_P_PWR_ON_VALUE,
			  MALIBU_PCIE_L1SS_T_POWER_ON_VALUE);
	val |= PCI_L1SS_CAP_PCIPM_L1_1 | PCI_L1SS_CAP_PCIPM_L1_2 |
	       PCI_L1SS_CAP_ASPM_L1_1 | PCI_L1SS_CAP_ASPM_L1_2 |
	       PCI_L1SS_CAP_L1_PM_SS;
	dw_pcie_writel_dbi(pci, l1ss + PCI_L1SS_CAP, val);

	/*
	 * Always preserve BIT(8) MISC_CTRL and bits [31:9]. Leave [7:0]
	 * untouched unless l1ss_l1sub_timing_override is explicitly set.
	 */
	val = pre_misc | MALIBU_PCIE_DBI_MISC_CTRL_BIT;
	if (l1ss_l1sub_timing_override) {
		val &= ~MALIBU_PCIE_DBI_L1SUB_TIMING_MASK;
		val |= FIELD_PREP(MALIBU_PCIE_DBI_L1SUB_T_POWER_OFF, 2) |
		       FIELD_PREP(MALIBU_PCIE_DBI_L1SUB_T_L1_2, 10) |
		       FIELD_PREP(MALIBU_PCIE_DBI_L1SUB_T_PCLKACK, 3);
	}
	dw_pcie_writel_dbi(pci, MALIBU_PCIE_DBI_MISC_CTRL, val);

	post_cap = dw_pcie_readl_dbi(pci, l1ss + PCI_L1SS_CAP);
	post_misc = dw_pcie_readl_dbi(pci, MALIBU_PCIE_DBI_MISC_CTRL);

	if (pcie->l1ss_reported) {
		dev_dbg(pci->dev,
			"L1SS cap %#010x->%#010x dbi0xb44 %#010x->%#010x override=%d\n",
			pre_cap, post_cap, pre_misc, post_misc,
			l1ss_l1sub_timing_override);
		return;
	}
	pcie->l1ss_reported = true;
	dev_info(pci->dev,
		 "L1SS cap %#010x->%#010x dbi0xb44 %#010x->%#010x override=%d\n",
		 pre_cap, post_cap, pre_misc, post_misc,
		 l1ss_l1sub_timing_override);
}

static void malibu_pcie_hw_init(struct malibu_pcie *pcie)
{
	struct dw_pcie *pci = &pcie->pci;
	struct device *dev = pci->dev;
	u16 exp_cap;
	u32 val;

	dw_pcie_dbi_ro_wr_en(pci);
	dw_pcie_writel_dbi(pci, MALIBU_PCIE_DBI_LTR_CTRL,
			   MALIBU_PCIE_DBI_LTR_CTRL_VAL);
	val = dw_pcie_readl_dbi(pci, MALIBU_PCIE_DBI_MISC_CTRL);
	dw_pcie_writel_dbi(pci, MALIBU_PCIE_DBI_MISC_CTRL,
			   val | MALIBU_PCIE_DBI_MISC_CTRL_BIT);

	if (pci->l1ss_support)
		malibu_pcie_setup_l1ss(pcie);

	if (device_property_present(dev, "google,disable-completion-timeout")) {
		exp_cap = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
		if (exp_cap) {
			val = dw_pcie_readl_dbi(pci, exp_cap + PCI_EXP_DEVCTL2);
			dw_pcie_writel_dbi(pci, exp_cap + PCI_EXP_DEVCTL2,
					   val | PCI_EXP_DEVCTL2_COMP_TMOUT_DIS);
		}
	}
	dw_pcie_dbi_ro_wr_dis(pci);

	writel(readl(pcie->sii + MALIBU_PCIE_SII_INTR_ENABLE) |
	       MALIBU_PCIE_SII_INTR_INIT_MASK,
	       pcie->sii + MALIBU_PCIE_SII_INTR_ENABLE);

	if (pcie->subsys_gen_map)
		regmap_update_bits(pcie->subsys_gen_map,
				   MALIBU_PCIE_SUBSYS_GEN_CTRL,
				   ~MALIBU_PCIE_SUBSYS_GEN_KEEP_MASK, 0);

	writel(readl(pcie->sii + MALIBU_PCIE_SII_LINK_CFG) |
	       MALIBU_PCIE_SII_LINK_CFG_MASK,
	       pcie->sii + MALIBU_PCIE_SII_LINK_CFG);
}

static int malibu_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct malibu_pcie *pcie = to_malibu_pcie(pci);
	struct device *dev = pci->dev;
	int ret;

	ret = pinctrl_pm_select_default_state(dev);
	if (ret)
		return ret;

	/* Keep PERST# asserted (physical LOW) and restore pad output-enable. */
	ret = gpiod_direction_output(pcie->reset_gpio, 1);
	if (ret)
		return ret;

	/* Release controller top wrapper reset and verify PSMs before PHY init. */
	writel(1, pcie->top + MALIBU_PCIE_TOP_SW_RESET_N);
	ret = malibu_pcie_verify_psm_on(pcie);
	if (ret)
		return ret;

	ret = phy_set_mode(pcie->phy, PHY_MODE_PCIE);
	if (ret)
		return ret;

	ret = phy_init(pcie->phy);
	if (ret)
		return ret;

	ret = phy_power_on(pcie->phy);
	if (ret)
		goto err_phy_exit;

	malibu_pcie_hw_init(pcie);

	/*
	 * Create and power child pwrctrl devices (e.g. wlan_reg_on +
	 * 20 ms startup-delay-us) BEFORE releasing PERST#.
	 */
	if (!pci->suspended) {
		ret = pci_pwrctrl_create_devices(dev);
		if (ret)
			goto err_phy_power_off;
	}

	if (!pp->skip_pwrctrl_off) {
		ret = pci_pwrctrl_power_on_devices(dev);
		if (ret)
			goto err_pwrctrl_destroy;
	}

	msleep(PCIE_T_PVPERL_MS);
	gpiod_set_value_cansleep(pcie->reset_gpio, 0);
	usleep_range(1000, 1500);

	return 0;

err_pwrctrl_destroy:
	if (ret != -EPROBE_DEFER && !pci->suspended)
		pci_pwrctrl_destroy_devices(dev);
err_phy_power_off:
	phy_power_off(pcie->phy);
err_phy_exit:
	phy_exit(pcie->phy);
	return ret;
}

static void malibu_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct malibu_pcie *pcie = to_malibu_pcie(pci);

	gpiod_set_value_cansleep(pcie->reset_gpio, 1);
	phy_power_off(pcie->phy);
	phy_exit(pcie->phy);
	if (!pp->skip_pwrctrl_off)
		pci_pwrctrl_power_off_devices(pci->dev);
	pinctrl_pm_select_sleep_state(pci->dev);
}

static const struct dw_pcie_host_ops malibu_pcie_host_ops = {
	.init = malibu_pcie_host_init,
	.deinit = malibu_pcie_host_deinit,
};

static bool malibu_pcie_link_up(struct dw_pcie *pci)
{
	u16 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 dbg;
	u16 val;

	if (!offset)
		return false;

	val = dw_pcie_readw_dbi(pci, offset + PCI_EXP_LNKSTA);
	dbg = dw_pcie_readl_dbi(pci, PCIE_PORT_DEBUG0);
	return (val & PCI_EXP_LNKSTA_DLLLA) &&
	       !(dbg & MALIBU_PCIE_LINK_TRAINING_BIT);
}

static int malibu_pcie_start_link(struct dw_pcie *pci)
{
	struct malibu_pcie *pcie = to_malibu_pcie(pci);

	writel(0, pcie->sii + MALIBU_PCIE_SII_LTSSM_PREP);
	writel(MALIBU_PCIE_SII_LTSSM_PREP_VAL,
	       pcie->sii + MALIBU_PCIE_SII_LTSSM_PREP);
	writel(readl(pcie->sii + MALIBU_PCIE_SII_LINK_CTRL) |
	       MALIBU_PCIE_SII_APP_LTSSM_EN,
	       pcie->sii + MALIBU_PCIE_SII_LINK_CTRL);
	return 0;
}

static void malibu_pcie_stop_link(struct dw_pcie *pci)
{
	struct malibu_pcie *pcie = to_malibu_pcie(pci);

	writel(readl(pcie->sii + MALIBU_PCIE_SII_LINK_CTRL) &
	       ~MALIBU_PCIE_SII_APP_LTSSM_EN,
	       pcie->sii + MALIBU_PCIE_SII_LINK_CTRL);
}

static const struct dw_pcie_ops malibu_pcie_ops = {
	.link_up = malibu_pcie_link_up,
	.start_link = malibu_pcie_start_link,
	.stop_link = malibu_pcie_stop_link,
};

static int malibu_pcie_get_optional_irq(struct platform_device *pdev,
					const char *name)
{
	int irq;

	irq = platform_get_irq_byname_optional(pdev, name);
	if (irq == -ENXIO)
		return 0;

	return irq;
}

static void malibu_pcie_pm_put(void *data)
{
	pm_runtime_put_sync(data);
}

static int malibu_pcie_link_supply_gpio(struct device *dev,
					struct device_node *port,
					const char *supply_prop)
{
	struct device_node *reg_np __free(device_node) =
		of_parse_phandle(port, supply_prop, 0);
	struct of_phandle_args gpio_args;
	struct platform_device *gpio_pdev;
	struct device_link *link;
	int ret;

	if (!reg_np || !of_device_is_available(reg_np))
		return 0;

	ret = of_parse_phandle_with_args(reg_np, "gpio", "#gpio-cells", 0,
					 &gpio_args);
	if (ret)
		ret = of_parse_phandle_with_args(reg_np, "enable-gpios",
						 "#gpio-cells", 0, &gpio_args);
	if (ret)
		return 0;

	if (!of_device_is_available(gpio_args.np)) {
		of_node_put(gpio_args.np);
		return 0;
	}

	gpio_pdev = of_find_device_by_node(gpio_args.np);
	of_node_put(gpio_args.np);
	if (!gpio_pdev)
		return -EPROBE_DEFER;

	if (!device_is_bound(&gpio_pdev->dev)) {
		platform_device_put(gpio_pdev);
		return -EPROBE_DEFER;
	}

	/*
	 * Keep the pwrctrl GPIO provider runtime-active and ordered as a
	 * supplier across noirq system sleep so slot power cycling cannot
	 * fail with -EACCES while runtime PM is disabled.
	 */
	link = device_link_add(dev, &gpio_pdev->dev,
			       DL_FLAG_PM_RUNTIME | DL_FLAG_AUTOREMOVE_CONSUMER);
	platform_device_put(gpio_pdev);
	return link ? 0 : -EINVAL;
}

static int malibu_pcie_link_pwrctrl_suppliers(struct device *dev)
{
	static const char * const supplies[] = {
		"vpcie3v3-supply",
		"vpcie12v-supply",
		"vpcie1v5-supply",
	};
	int i, ret;

	for_each_available_child_of_node_scoped(dev->of_node, port) {
		for (i = 0; i < ARRAY_SIZE(supplies); i++) {
			ret = malibu_pcie_link_supply_gpio(dev, port,
							   supplies[i]);
			if (ret)
				return ret;
		}
	}

	return 0;
}

static int malibu_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct malibu_pcie *pcie;
	int ret;

	pcie = devm_kzalloc(dev, sizeof(*pcie), GFP_KERNEL);
	if (!pcie)
		return -ENOMEM;

	pcie->pci.dev = dev;
	pcie->pci.ops = &malibu_pcie_ops;
	pcie->pci.pp.ops = &malibu_pcie_host_ops;
	pcie->pci.pp.num_vectors = MAX_MSI_IRQS;
	pcie->pci.pp.use_atu_msg = true;

	pcie->top = devm_platform_ioremap_resource_byname(pdev, "top");
	if (IS_ERR(pcie->top))
		return dev_err_probe(dev, PTR_ERR(pcie->top),
				     "failed to map top registers\n");

	pcie->sii = devm_platform_ioremap_resource_byname(pdev, "sii");
	if (IS_ERR(pcie->sii))
		return dev_err_probe(dev, PTR_ERR(pcie->sii),
				     "failed to map sii registers\n");

	pcie->psm_state = devm_platform_ioremap_resource_byname(pdev,
								"psm_state");
	if (IS_ERR(pcie->psm_state))
		return dev_err_probe(dev, PTR_ERR(pcie->psm_state),
				     "failed to map psm_state register\n");

	pcie->top_psm_map = syscon_regmap_lookup_by_phandle_optional(dev->of_node,
								     "google,top-psm-state");
	if (IS_ERR(pcie->top_psm_map))
		return dev_err_probe(dev, PTR_ERR(pcie->top_psm_map),
				     "failed to get top-psm-state syscon\n");

	pcie->subsys_gen_map = syscon_regmap_lookup_by_phandle_optional(dev->of_node,
									"google,pcie-subsystem-general");
	if (IS_ERR(pcie->subsys_gen_map))
		return dev_err_probe(dev, PTR_ERR(pcie->subsys_gen_map),
				     "failed to get pcie-subsystem-general syscon\n");

	pcie->phy = devm_phy_get(dev, "pcie");
	if (IS_ERR(pcie->phy))
		return dev_err_probe(dev, PTR_ERR(pcie->phy),
				     "failed to get PCIe PHY\n");

	pcie->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pcie->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(pcie->reset_gpio),
				     "failed to get reset GPIO\n");

	pcie->link_down_irq = malibu_pcie_get_optional_irq(pdev, "link_down");
	if (pcie->link_down_irq < 0)
		return dev_err_probe(dev, pcie->link_down_irq,
				     "failed to parse link_down IRQ\n");

	pcie->ltssm_irq = malibu_pcie_get_optional_irq(pdev, "ltssm_int");
	if (pcie->ltssm_irq < 0)
		return dev_err_probe(dev, pcie->ltssm_irq,
				     "failed to parse ltssm_int IRQ\n");

	pcie->aggr_err_irq = malibu_pcie_get_optional_irq(pdev, "aggr_err");
	if (pcie->aggr_err_irq < 0)
		return dev_err_probe(dev, pcie->aggr_err_irq,
				     "failed to parse aggr_err IRQ\n");

	platform_set_drvdata(pdev, pcie);
	pcie->pci.l1ss_support = device_property_read_bool(dev,
							   "supports-clkreq");

	ret = malibu_pcie_link_pwrctrl_suppliers(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to link pwrctrl GPIO supplier\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable runtime PM\n");

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to resume PCIe power domain\n");

	ret = devm_add_action_or_reset(dev, malibu_pcie_pm_put, dev);
	if (ret)
		return ret;

	ret = dw_pcie_host_init(&pcie->pci.pp);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to initialize PCIe host\n");

	return 0;
}

static void malibu_pcie_remove(struct platform_device *pdev)
{
	struct malibu_pcie *pcie = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&pcie->pci.pp);
	pci_pwrctrl_destroy_devices(&pdev->dev);
}

static int malibu_pcie_suspend_noirq(struct device *dev)
{
	struct malibu_pcie *pcie = dev_get_drvdata(dev);
	int ret;

	ret = dw_pcie_suspend_noirq(&pcie->pci);
	if (ret)
		return ret;

	/*
	 * PcieCtrl1.v lacks GENPD_FLAG_ACTIVE_WAKEUP and power-collapses in
	 * genpd_suspend_noirq(). Refuse suspend if a downstream device blocked
	 * D3cold and left the controller unsuspended.
	 */
	if (!pcie->pci.suspended)
		return -EBUSY;

	return 0;
}

static int malibu_pcie_resume_noirq(struct device *dev)
{
	struct malibu_pcie *pcie = dev_get_drvdata(dev);

	return dw_pcie_resume_noirq(&pcie->pci);
}

static DEFINE_NOIRQ_DEV_PM_OPS(malibu_pcie_pm_ops,
			       malibu_pcie_suspend_noirq,
			       malibu_pcie_resume_noirq);

static const struct of_device_id malibu_pcie_of_match[] = {
	{ .compatible = "google,malibu-pcie" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_pcie_of_match);

static struct platform_driver malibu_pcie_driver = {
	.probe = malibu_pcie_probe,
	.remove = malibu_pcie_remove,
	.driver = {
		.name = "google-malibu-pcie",
		.of_match_table = malibu_pcie_of_match,
		.pm = pm_sleep_ptr(&malibu_pcie_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(malibu_pcie_driver);

MODULE_DESCRIPTION("Google Tensor G6 (Malibu) PCIe host controller driver");
MODULE_LICENSE("GPL");
