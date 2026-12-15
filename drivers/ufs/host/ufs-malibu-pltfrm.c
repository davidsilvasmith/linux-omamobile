// SPDX-License-Identifier: GPL-2.0-only

#include <dt-bindings/clock/google,malibu-cpm-io.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/iommu.h>
#include <linux/iommu-dma.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/ktime.h>
#include <linux/malibu-cpm.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/slab.h>

#include <ufs/ufshcd.h>
#include "ufs-malibu.h"

#define MALIBU_AMB_BASE			0x04190000
#define MALIBU_UFS_SID			0x8000
#define MALIBU_UFS_SGIA_BASE		0x3c272040
#define MALIBU_UFS_HCI_INPUT		0x1a
#define MALIBU_UFS_HCI_SPI		0x17a
#define MALIBU_UFS_MCQ_SPI_BASE		0x168
#define MALIBU_UFS_MCQ_IRQS		16
#define MALIBU_GIC_SPI			0
#define MALIBU_UFS_HC_PSM_ADDR		0x3c00c210
#define MALIBU_UFS_PHY_PSM_ADDR		0x3c00d108
#define MALIBU_UFS_PSM_HIBERN8		MALIBU_UFS_PSM_OFF
#define MALIBU_UFS_PSM_PREP_ON		0x12
#define MALIBU_UFS_PSM_PREP_OFF		0x13
#define MALIBU_UFS_PREP_SETTLE_POLL_US	50
#define MALIBU_UFS_PREP_SETTLE_WAIT_US	25000
#define MALIBU_UFS_POWERON_INTR_MASK	GENMASK(31, 29)

/* Pixel SoCs integrate a single UFS host controller; tracks retained deep-h8 across rebinds. */
static bool malibu_deep_h8_retained;

static bool read_only = IS_ENABLED(CONFIG_SCSI_UFS_MALIBU_READ_ONLY);
module_param(read_only, bool, 0444);
MODULE_PARM_DESC(read_only, "Enforce read-only disks (ro=1) and reject mutating UFS/SCSI writes");

static bool ufs_malibu_is_supported_board(void)
{
	return of_machine_is_compatible("google,malibu-grizzly") ||
	       of_machine_is_compatible("google,malibu-kodiak");
}

static int ufs_malibu_check_dma(struct device *dev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct of_phandle_args iommu;
	struct resource res;
	phys_addr_t phys;
	dma_addr_t addr;
	void *buf;
	int ret;

	if (of_count_phandle_with_args(dev->of_node, "iommus", "#iommu-cells") != 1)
		return -EINVAL;
	ret = of_parse_phandle_with_args(dev->of_node, "iommus", "#iommu-cells", 0, &iommu);
	if (ret)
		return ret;

	if (iommu.args_count != 1 || iommu.args[0] != MALIBU_UFS_SID ||
	    !of_device_is_compatible(iommu.np, "arm,smmu-v3") ||
	    !of_device_is_available(iommu.np) ||
	    of_address_to_resource(iommu.np, 0, &res) || res.start != MALIBU_AMB_BASE)
		ret = -EINVAL;
	of_node_put(iommu.np);
	if (ret)
		return ret;

	if (!domain || domain->type != IOMMU_DOMAIN_DMA ||
	    !use_dma_iommu(dev) || !dev_is_dma_coherent(dev))
		return -ENODEV;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(MALIBU_UFS_DMA_BITS));
	if (ret)
		return ret;

	buf = kzalloc(PAGE_SIZE, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	/* Exercise the live DMA page table without submitting work to the HCI. */
	addr = dma_map_single(dev, buf, PAGE_SIZE, DMA_TO_DEVICE);
	if (dma_mapping_error(dev, addr)) {
		ret = -EIO;
		goto free_buf;
	}

	phys = virt_to_phys(buf);
	if (addr > DMA_BIT_MASK(MALIBU_UFS_DMA_BITS) - (PAGE_SIZE - 1) ||
	    iommu_iova_to_phys(domain, addr) != phys ||
	    iommu_iova_to_phys(domain, addr + PAGE_SIZE - 1) != phys + PAGE_SIZE - 1)
		ret = -EIO;
	dma_unmap_single(dev, addr, PAGE_SIZE, DMA_TO_DEVICE);
free_buf:
	kfree(buf);
	return ret;
}

static bool ufs_malibu_gic_spi(const struct of_phandle_args *route, u32 spi)
{
	return of_device_is_compatible(route->np, "arm,gic-v3") &&
	       route->args_count == 4 && route->args[0] == MALIBU_GIC_SPI &&
	       route->args[1] == spi && route->args[2] == IRQ_TYPE_LEVEL_HIGH &&
	       route->args[3] == 0;
}

static int ufs_malibu_get_hci_irq(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct of_phandle_args sgia, parent, direct;
	struct resource res;
	int irq, i, ret;

	if (of_irq_count(np) != 1 + MALIBU_UFS_MCQ_IRQS)
		return -EINVAL;
	ret = of_irq_parse_one(np, 0, &sgia);
	if (ret)
		return ret;

	if (!of_device_is_compatible(sgia.np, "google,malibu-level-sgia") ||
	    sgia.args_count != 1 || sgia.args[0] != MALIBU_UFS_HCI_INPUT ||
	    of_address_to_resource(sgia.np, 0, &res) || res.start != MALIBU_UFS_SGIA_BASE)
		ret = -EINVAL;
	else
		ret = of_irq_parse_one(sgia.np, 0, &parent);
	of_node_put(sgia.np);
	if (ret)
		return ret;

	if (!ufs_malibu_gic_spi(&parent, MALIBU_UFS_HCI_SPI)) {
		ret = -EINVAL;
		goto put_parent;
	}
	for (i = 0; i < MALIBU_UFS_MCQ_IRQS; i++) {
		ret = of_irq_parse_one(np, i + 1, &direct);
		if (ret)
			goto put_parent;
		if (direct.np != parent.np ||
		    !ufs_malibu_gic_spi(&direct, MALIBU_UFS_MCQ_SPI_BASE + i))
			ret = -EINVAL;
		of_node_put(direct.np);
		if (ret)
			goto put_parent;
	}

	irq = platform_get_irq_byname(pdev, "hci");
	if (irq < 0) {
		ret = irq;
		goto put_parent;
	}
	ret = platform_get_irq(pdev, 0);
	if (ret >= 0)
		ret = ret == irq ? irq : -EINVAL;
put_parent:
	of_node_put(parent.np);
	return ret;
}

static struct device *ufs_malibu_get_cpm(struct device *dev)
{
	struct of_phandle_args prep, core;
	struct device *cpm = ERR_PTR(-EINVAL);
	int ret;

	if (of_count_phandle_with_args(dev->of_node, "power-domains", "#power-domain-cells") != 2)
		return cpm;
	ret = of_parse_phandle_with_args(dev->of_node, "power-domains", "#power-domain-cells",
					 0, &prep);
	if (ret)
		return ERR_PTR(ret);
	ret = of_parse_phandle_with_args(dev->of_node, "power-domains", "#power-domain-cells",
					 1, &core);
	if (ret) {
		cpm = ERR_PTR(ret);
		goto put_prep;
	}

	if (prep.np == core.np && of_device_is_compatible(prep.np, "google,malibu-cpm-io") &&
	    prep.args_count == 1 && prep.args[0] == MALIBU_CPM_PD_UFS_PREP &&
	    core.args_count == 1 && core.args[0] == MALIBU_CPM_PD_UFS)
		cpm = bus_find_device_by_of_node(&platform_bus_type, prep.np) ?:
			      ERR_PTR(-EPROBE_DEFER);
	of_node_put(core.np);
put_prep:
	of_node_put(prep.np);
	return cpm;
}

static int ufs_malibu_get_supplies(struct ufs_malibu_device *device)
{
	struct device *dev = device->dev;
	const char * const names[] = { "vdd0p75", "vdd1p2", "vcc", "vccq" };
	struct regulator **rails[] = {
		&device->vdd075, &device->vdd12, &device->vcc, &device->vccq,
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		*rails[i] = devm_regulator_get_optional(dev, names[i]);
		if (IS_ERR(*rails[i]))
			return dev_err_probe(dev, PTR_ERR(*rails[i]),
					     "getting %s rail\n", names[i]);
	}

	device->refclk = devm_clk_get(dev, "gpio-ref");
	if (IS_ERR(device->refclk))
		return PTR_ERR(device->refclk);

	device->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(device->pinctrl))
		return PTR_ERR(device->pinctrl);
	device->gpio_prepare = pinctrl_lookup_state(device->pinctrl, "gpio-prepare");
	if (IS_ERR(device->gpio_prepare))
		return PTR_ERR(device->gpio_prepare);
	device->refclk_on = pinctrl_lookup_state(device->pinctrl, "refclk-on");
	if (IS_ERR(device->refclk_on))
		return PTR_ERR(device->refclk_on);
	device->refclk_off = pinctrl_lookup_state(device->pinctrl, "refclk-off");
	return PTR_ERR_OR_ZERO(device->refclk_off);
}

static int ufs_malibu_get_gpios(struct ufs_malibu_device *device)
{
	struct device *dev = device->dev;

	device->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(device->reset))
		return PTR_ERR(device->reset);
	device->power = devm_gpiod_get(dev, "power", GPIOD_ASIS);
	if (IS_ERR(device->power))
		return PTR_ERR(device->power);
	device->lss = devm_gpiod_get(dev, "lss", GPIOD_ASIS);
	return PTR_ERR_OR_ZERO(device->lss);
}

static int ufs_malibu_check_idle(void __iomem *hci)
{
	u32 cap = readl(hci + REG_CONTROLLER_CAPABILITIES);

	if (!(cap & MASK_64_ADDRESSING_SUPPORT) || (cap & MASK_LSDB_SUPPORT))
		return -EOPNOTSUPP;
	if ((cap & MASK_MCQ_SUPPORT) && (readl(hci + REG_UFS_MEM_CFG) & MCQ_MODE_SELECT))
		return -EBUSY;
	if (readl(hci + REG_UTP_TRANSFER_REQ_DOOR_BELL) ||
	    readl(hci + REG_UTP_TASK_REQ_DOOR_BELL))
		return -EBUSY;

	return 0;
}

static void __iomem *ufs_malibu_map(struct platform_device *pdev, const char *name,
				    resource_size_t base, resource_size_t size)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);

	if (!res || res->start != base || resource_size(res) != size)
		return ERR_PTR(-EINVAL);

	return devm_ioremap_resource(&pdev->dev, res);
}

static void ufs_malibu_pd_power_off(struct device *pd_dev)
{
	pm_runtime_put_sync_suspend(pd_dev);
	/*
	 * device_shutdown() holds a pm_runtime_get_noresume() reference on the
	 * virtual genpd devices before calling ufs_malibu_shutdown(), leaving
	 * HsioSUfsPrep.v powered across pm_runtime_put_sync_suspend(). Force
	 * suspend so HsioSUfs.v and HsioSUfsPrep.v collapse before gating
	 * malibu-ufs-gpio-ref.
	 */
	if (!pm_runtime_status_suspended(pd_dev))
		pm_runtime_force_suspend(pd_dev);
}

static bool ufs_malibu_psms_in_hibern8(struct ufs_malibu *ufs)
{
	return (readl(ufs->psm_hci) & MALIBU_UFS_PSM_STATE) == MALIBU_UFS_PSM_HIBERN8 &&
	       (readl(ufs->phy.psm) & MALIBU_UFS_PSM_STATE) == MALIBU_UFS_PSM_HIBERN8;
}

static int ufs_malibu_enable_deep_h8(struct ufs_malibu *ufs)
{
	int ret;

	if (ufs->deep_h8_active)
		return 0;
	if (malibu_deep_h8_retained || __clk_is_enabled(ufs->deep_h8)) {
		malibu_deep_h8_retained = false;
		ufs->deep_h8_active = true;
		return 0;
	}
	ret = clk_prepare_enable(ufs->deep_h8);
	if (!ret)
		ufs->deep_h8_active = true;
	return ret;
}

/*
 * CPM LPCM8 deep-h8 unprepare requests PSM1 state 1 (0x11) and panics CPM
 * (0x8c23) if issued after HsioSUfsPrep.v collapses to 0x13 or before both
 * HC and PHY PSMs reach 0x11 in Hibern8. Unconditionally retain deep-h8
 * across suspend, shutdown, and error unwind; release on remove only when
 * both PSMs are settled in Hibern8 while domains remain powered, and use
 * __clk_is_enabled() on reload to avoid leaking a CCF reference.
 */
static void ufs_malibu_retain_deep_h8(struct ufs_malibu *ufs)
{
	if (!ufs->deep_h8_active)
		return;
	dev_dbg(ufs->device.dev,
		"retaining deep-h8 vote (core_pd=%d psm_hci=0x%08x psm_phy=0x%08x)\n",
		ufs->core_pd_active, readl(ufs->psm_hci), readl(ufs->phy.psm));
	malibu_deep_h8_retained = true;
	ufs->deep_h8_active = false;
}

static void ufs_malibu_power_down(struct ufs_malibu *ufs, bool allow_release)
{
	ufs_malibu_device_off(&ufs->device);
	ufs_malibu_phy_restore_refclk(&ufs->phy);
	if (allow_release && ufs->deep_h8_active && ufs->core_pd_active &&
	    ufs_malibu_psms_in_hibern8(ufs)) {
		clk_disable_unprepare(ufs->deep_h8);
		malibu_deep_h8_retained = false;
		ufs->deep_h8_active = false;
	} else {
		ufs_malibu_retain_deep_h8(ufs);
	}
	if (ufs->core_pd_active) {
		ufs_malibu_pd_power_off(ufs->core_pd);
		ufs->core_pd_active = false;
	}
	ufs_malibu_pd_power_off(ufs->prep_pd);
	if (!ufs->clks_suspended) {
		clk_disable_unprepare(ufs->core_clk);
		ufs->clks_suspended = true;
	}
	if (ufs->device.refclk_enabled) {
		clk_disable_unprepare(ufs->device.refclk);
		ufs->device.refclk_enabled = false;
	}
}

static int ufs_malibu_prep_pd_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct ufs_malibu *ufs = container_of(nb, struct ufs_malibu, prep_nb);
	int ret;

	switch (action) {
	case GENPD_NOTIFY_OFF:
		if (!ufs->suspended || ufs->clks_suspended)
			return NOTIFY_OK;
		clk_disable_unprepare(ufs->core_clk);
		if (ufs->device.refclk_enabled) {
			clk_disable_unprepare(ufs->device.refclk);
			ufs->device.refclk_enabled = false;
		}
		ufs->clks_suspended = true;
		return NOTIFY_OK;
	case GENPD_NOTIFY_PRE_ON:
		if (!ufs->clks_suspended)
			return NOTIFY_OK;
		ret = ufs_malibu_enable_deep_h8(ufs);
		if (ret) {
			ufs->prep_resume_err = ret;
			return notifier_from_errno(ret);
		}
		ret = clk_prepare_enable(ufs->core_clk);
		if (ret) {
			malibu_deep_h8_retained = true;
			ufs->deep_h8_active = false;
			ufs->prep_resume_err = ret;
			return notifier_from_errno(ret);
		}
		ufs->clks_suspended = false;
		return NOTIFY_OK;
	case GENPD_NOTIFY_ON:
		if (!ufs->suspended)
			return NOTIFY_OK;
		/*
		 * Program TOP_CTRL, REXT, and LSS_MODE while HsioSUfsPrep.v is
		 * ON and child HsioSUfs.v is still OFF (MALIBU_UFS_PSM_OFF).
		 */
		ufs->prep_prepared = true;
		ufs->prep_resume_err = ufs_malibu_phy_prepare(&ufs->phy);
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

static void ufs_malibu_clear_poweron_intr(struct ufs_malibu *ufs)
{
	u32 status;

	if (!ufs->hci)
		return;
	status = readl(ufs->hci + REG_INTERRUPT_STATUS) &
		 MALIBU_UFS_POWERON_INTR_MASK;
	if (status)
		writel(status, ufs->hci + REG_INTERRUPT_STATUS);
}

static int ufs_malibu_core_pd_notify(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct ufs_malibu *ufs = container_of(nb, struct ufs_malibu, core_nb);

	if (action == GENPD_NOTIFY_ON && ufs->suspended && !ufs->clks_suspended &&
	    !ufs_malibu_phy_wait_power(ufs->device.dev, &ufs->phy))
		ufs_malibu_clear_poweron_intr(ufs);
	return NOTIFY_OK;
}

static int ufs_malibu_get_prep_pd_settled(struct ufs_malibu *ufs,
					  u32 *psm_hc_prep, u32 *psm_phy_prep)
{
	struct device *dev = ufs->device.dev;
	u32 psm_hc_pre, psm_phy_pre;
	u32 psm_hc_first, psm_phy_first;
	u32 psm_hc_settle, psm_hc_on;
	ktime_t start;
	int ret;

	psm_hc_pre = readl(ufs->psm_hci);
	psm_phy_pre = readl(ufs->phy.psm);

	start = ktime_get();
	ret = pm_runtime_resume_and_get(ufs->prep_pd);
	if (ret < 0)
		return ret;

	psm_hc_first = readl(ufs->psm_hci);
	psm_phy_first = readl(ufs->phy.psm);
	*psm_hc_prep = psm_hc_first;
	*psm_phy_prep = psm_phy_first;
	if ((psm_hc_first & MALIBU_UFS_PSM_STATE) != MALIBU_UFS_PSM_ON ||
	    (psm_phy_first & MALIBU_UFS_PSM_STATE) != MALIBU_UFS_PSM_OFF) {
		if ((psm_phy_first & MALIBU_UFS_PSM_STATE) == MALIBU_UFS_PSM_OFF &&
		    (psm_hc_first & MALIBU_UFS_PSM_STATE) != MALIBU_UFS_PSM_PREP_ON) {
			ret = read_poll_timeout(readl, psm_hc_on,
						(psm_hc_on & MALIBU_UFS_PSM_STATE) ==
						MALIBU_UFS_PSM_PREP_ON,
						MALIBU_UFS_PREP_SETTLE_POLL_US,
						MALIBU_UFS_PREP_SETTLE_WAIT_US, false,
						ufs->psm_hci);
			*psm_hc_prep = psm_hc_on;
			*psm_phy_prep = readl(ufs->phy.psm);
			if (ret) {
				dev_err(dev,
					"prep_pd on-settle timeout after %lld us: pre_prep=(0x%08x,0x%08x) first_get=(0x%08x,0x%08x) post_settle=(0x%08x,0x%08x)\n",
					ktime_us_delta(ktime_get(), start),
					psm_hc_pre, psm_phy_pre,
					psm_hc_first, psm_phy_first,
					*psm_hc_prep, *psm_phy_prep);
				pm_runtime_put_sync_suspend(ufs->prep_pd);
				return ret;
			}
		}
		dev_info(dev,
			 "prep_pd ready without bounce in %lld us: pre_prep=(0x%08x,0x%08x) first_get=(0x%08x,0x%08x) post_settle=(0x%08x,0x%08x)\n",
			 ktime_us_delta(ktime_get(), start),
			 psm_hc_pre, psm_phy_pre, psm_hc_first, psm_phy_first,
			 *psm_hc_prep, *psm_phy_prep);
		return 0;
	}

	/*
	 * If ABL handoff left HC PSM in 0x10 with PHY in 0x11, bounce prep_pd
	 * through settled 0x13 before re-enabling and polling HC == 0x12 so
	 * MBFS ack cannot outrun wrapper settle before TOP/PHY setup.
	 */
	start = ktime_get();
	pm_runtime_put_sync_suspend(ufs->prep_pd);
	ret = read_poll_timeout(readl, psm_hc_settle,
				(psm_hc_settle & MALIBU_UFS_PSM_STATE) ==
				MALIBU_UFS_PSM_PREP_OFF,
				MALIBU_UFS_PREP_SETTLE_POLL_US,
				MALIBU_UFS_PREP_SETTLE_WAIT_US, false,
				ufs->psm_hci);
	if (ret) {
		dev_err(dev,
			"prep_pd settle timeout after %lld us: pre_prep=(0x%08x,0x%08x) first_get=(0x%08x,0x%08x) psm_hci=0x%08x psm_phy=0x%08x\n",
			ktime_us_delta(ktime_get(), start),
			psm_hc_pre, psm_phy_pre, psm_hc_first, psm_phy_first,
			psm_hc_settle, readl(ufs->phy.psm));
		return ret;
	}

	ret = pm_runtime_resume_and_get(ufs->prep_pd);
	if (ret < 0)
		return ret;

	ret = read_poll_timeout(readl, psm_hc_on,
				(psm_hc_on & MALIBU_UFS_PSM_STATE) ==
				MALIBU_UFS_PSM_PREP_ON,
				MALIBU_UFS_PREP_SETTLE_POLL_US,
				MALIBU_UFS_PREP_SETTLE_WAIT_US, false,
				ufs->psm_hci);
	*psm_hc_prep = psm_hc_on;
	*psm_phy_prep = readl(ufs->phy.psm);
	if (ret) {
		dev_err(dev,
			"prep_pd on-settle timeout after %lld us: pre_prep=(0x%08x,0x%08x) first_get=(0x%08x,0x%08x) post_bounce=(0x%08x,0x%08x)\n",
			ktime_us_delta(ktime_get(), start),
			psm_hc_pre, psm_phy_pre, psm_hc_first, psm_phy_first,
			*psm_hc_prep, *psm_phy_prep);
		pm_runtime_put_sync_suspend(ufs->prep_pd);
		return ret;
	}

	dev_info(dev,
		 "prep_pd settled to prep_on in %lld us: pre_prep=(0x%08x,0x%08x) first_get=(0x%08x,0x%08x) post_bounce=(0x%08x,0x%08x)\n",
		 ktime_us_delta(ktime_get(), start),
		 psm_hc_pre, psm_phy_pre, psm_hc_first, psm_phy_first,
		 *psm_hc_prep, *psm_phy_prep);
	return 0;
}

static int ufs_malibu_probe(struct platform_device *pdev)
{
	static const char * const domain_names[] = { "prep", "core" };
	const struct dev_pm_domain_attach_data attach = {
		.pd_names = domain_names,
		.num_pd_names = ARRAY_SIZE(domain_names),
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_list *domains;
	struct device *cpm;
	struct ufs_hba *hba;
	struct ufs_malibu *ufs;
	struct clk *mphy;
	void __iomem *hci;
	u32 psm_hc_pre, psm_phy_pre, psm_hc_prep, psm_phy_prep;
	int vdd075_en, vdd12_en;
	int irq, ret;

	if (!ufs_malibu_is_supported_board())
		return -ENODEV;

	irq = ufs_malibu_get_hci_irq(pdev);
	if (irq < 0)
		return dev_err_probe(dev, irq, "invalid or unavailable UFS IRQ route\n");
	ret = ufs_malibu_check_dma(dev);
	if (ret)
		return dev_err_probe(dev, ret, "AMB DMA preflight failed\n");

	ufs = devm_kzalloc(dev, sizeof(*ufs), GFP_KERNEL);
	if (!ufs)
		return -ENOMEM;
	ufs->device.dev = dev;
	ret = ufs_malibu_phy_read_config(dev, &ufs->phy);
	if (ret)
		return ret;
	ret = ufs_malibu_get_supplies(&ufs->device);
	if (ret)
		return ret;

	hci = ufs_malibu_map(pdev, "hci", 0x3c2d0000, 0x3000);
	if (IS_ERR(hci))
		return PTR_ERR(hci);
	ufs->hci = hci;
	ufs->phy.top = ufs_malibu_map(pdev, "top", 0x3c2e0000, 0x718);
	if (IS_ERR(ufs->phy.top))
		return PTR_ERR(ufs->phy.top);
	ufs->phy.subsystem = ufs_malibu_map(pdev, "subsystem", 0x3c34a000, 0x18);
	if (IS_ERR(ufs->phy.subsystem))
		return PTR_ERR(ufs->phy.subsystem);
	ufs->phy.psm = ufs_malibu_map(pdev, "psm-phy", MALIBU_UFS_PHY_PSM_ADDR, sizeof(u32));
	if (IS_ERR(ufs->phy.psm))
		return PTR_ERR(ufs->phy.psm);
	ufs->psm_hci = ufs_malibu_map(pdev, "psm-hci", MALIBU_UFS_HC_PSM_ADDR, sizeof(u32));
	if (IS_ERR(ufs->psm_hci))
		return PTR_ERR(ufs->psm_hci);
	ufs->phy.reset = devm_reset_control_get_exclusive(dev, "phy");
	if (IS_ERR(ufs->phy.reset))
		return PTR_ERR(ufs->phy.reset);

	mphy = devm_clk_get(dev, "mphy-ref");
	if (IS_ERR(mphy))
		return PTR_ERR(mphy);
	if (clk_get_rate(mphy) != 38400000)
		return -EINVAL;

	ufs->deep_h8 = devm_clk_get(dev, "deep-h8");
	if (IS_ERR(ufs->deep_h8))
		return PTR_ERR(ufs->deep_h8);
	ufs->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(ufs->core_clk))
		return PTR_ERR(ufs->core_clk);

	ret = devm_pm_domain_attach_list(dev, &attach, &domains);
	if (ret != ARRAY_SIZE(domain_names))
		return ret < 0 ? ret : -ENODEV;
	ufs->prep_pd = domains->pd_devs[0];
	ufs->core_pd = domains->pd_devs[1];

	cpm = ufs_malibu_get_cpm(dev);
	if (IS_ERR(cpm))
		return PTR_ERR(cpm);
	ufs->cpm = cpm;

	ret = ufshcd_alloc_host(dev, &hba);
	if (ret)
		goto put_cpm;
	ufs->hba = hba;
	hba->vops = &ufs_malibu_vops;
	hba->lanes_per_direction = 2;
	hba->quirks |= UFSHCD_QUIRK_READ_ONLY_REF_CLK |
		       UFSHCD_QUIRK_BROKEN_AUTO_HIBERN8;
	if (read_only) {
		hba->quirks |= UFSHCD_QUIRK_READ_ONLY;
		dev_info(dev, "enforcing read-only UFS host guard (ro=1)\n");
	}
	ufshcd_parse_dev_ref_clk_freq(hba, mphy);
	ufshcd_set_variant(hba, ufs);

	ret = ufs_malibu_get_gpios(&ufs->device);
	if (ret)
		goto put_cpm;
	ret = ufs_malibu_device_init_gpios(&ufs->device);
	if (ret)
		goto put_cpm;

	ret = ufs_malibu_enable_deep_h8(ufs);
	if (ret)
		goto put_cpm;
	ret = clk_prepare_enable(ufs->core_clk);
	if (ret)
		goto retain_deep_h8;
	ret = malibu_cpm_ufs_decouple_enable(cpm);
	if (ret)
		goto disable_core_clk;
	vdd075_en = ufs->device.vdd075 ? regulator_is_enabled(ufs->device.vdd075) : -ENODEV;
	vdd12_en = ufs->device.vdd12 ? regulator_is_enabled(ufs->device.vdd12) : -ENODEV;
	psm_hc_pre = readl(ufs->psm_hci);
	psm_phy_pre = readl(ufs->phy.psm);
	ret = ufs_malibu_get_prep_pd_settled(ufs, &psm_hc_prep, &psm_phy_prep);
	if (ret < 0)
		goto disable_core_clk;
	ret = ufs_malibu_phy_prepare(&ufs->phy);
	if (ret)
		goto put_prep;
	dev_info(dev,
		 "probe checkpoints: vdd075_en=%d vdd12_en=%d pre_prep=(0x%08x,0x%08x) after_prep=(0x%08x,0x%08x) pre_core=(0x%08x,0x%08x)\n",
		 vdd075_en, vdd12_en, psm_hc_pre, psm_phy_pre,
		 psm_hc_prep, psm_phy_prep,
		 readl(ufs->psm_hci), readl(ufs->phy.psm));
	ret = pm_runtime_resume_and_get(ufs->core_pd);
	if (ret < 0)
		goto put_prep;
	ufs->core_pd_active = true;
	ret = ufs_malibu_phy_wait_power(dev, &ufs->phy);
	if (ret) {
		dev_err(dev, "wait_power failed: psm_hci=0x%08x psm_phy=0x%08x\n",
			readl(ufs->psm_hci), readl(ufs->phy.psm));
		goto put_core;
	}
	ret = ufs_malibu_check_idle(hci);
	if (ret)
		goto put_core;
	ret = ufs_malibu_phy_post_power_on(dev, &ufs->phy, 0);
	if (ret)
		goto put_core;
	ufs_malibu_clear_poweron_intr(ufs);
	ret = ufs_malibu_device_prepare(&ufs->device);
	if (ret)
		goto put_core;
	ret = ufs_malibu_device_on(&ufs->device, ufs->phy.hs_lss);
	if (ret)
		goto put_core;

	ufs->prep_nb.notifier_call = ufs_malibu_prep_pd_notify;
	ret = dev_pm_genpd_add_notifier(ufs->prep_pd, &ufs->prep_nb);
	if (ret)
		goto device_off;
	ufs->core_nb.notifier_call = ufs_malibu_core_pd_notify;
	ret = dev_pm_genpd_add_notifier(ufs->core_pd, &ufs->core_nb);
	if (ret)
		goto remove_prep_notifier;

	ret = ufshcd_init(hba, hci, irq);
	if (ret)
		goto remove_notifier;

	/*
	 * ufshcd_init() initializes hba->spm_lvl from defaults; override it
	 * afterward so s2idle power-collapse uses full link power-down/restore.
	 */
	hba->spm_lvl = UFS_PM_LVL_5;
	return 0;

remove_notifier:
	dev_pm_genpd_remove_notifier(ufs->core_pd);
remove_prep_notifier:
	dev_pm_genpd_remove_notifier(ufs->prep_pd);
device_off:
	ufs_malibu_device_off(&ufs->device);
put_core:
	ufs_malibu_phy_restore_refclk(&ufs->phy);
	if (ufs->core_pd_active) {
		pm_runtime_put_sync_suspend(ufs->core_pd);
		ufs->core_pd_active = false;
	}
put_prep:
	pm_runtime_put_sync_suspend(ufs->prep_pd);
	if (ufs->device.refclk_enabled) {
		clk_disable_unprepare(ufs->device.refclk);
		ufs->device.refclk_enabled = false;
	}
disable_core_clk:
	clk_disable_unprepare(ufs->core_clk);
retain_deep_h8:
	ufs_malibu_retain_deep_h8(ufs);
put_cpm:
	put_device(cpm);
	return ret;
}

static void ufs_malibu_remove(struct platform_device *pdev)
{
	struct ufs_hba *hba = platform_get_drvdata(pdev);
	struct ufs_malibu *ufs;

	if (!hba)
		return;

	ufs = ufshcd_get_variant(hba);
	ufshcd_remove(hba);
	dev_pm_genpd_remove_notifier(ufs->core_pd);
	dev_pm_genpd_remove_notifier(ufs->prep_pd);
	ufs_malibu_power_down(ufs, true);
	put_device(ufs->cpm);
	platform_set_drvdata(pdev, NULL);
}

static void ufs_malibu_shutdown(struct platform_device *pdev)
{
	struct ufs_hba *hba = platform_get_drvdata(pdev);
	struct ufs_malibu *ufs;

	if (!hba)
		return;

	/*
	 * ufshcd_wl_shutdown() already quiesced the SCSI host and suspended the
	 * controller during device_shutdown(). Avoid calling ufshcd_remove()
	 * here, as tearing down tmf_queue/scsi_host during shutdown triggers a
	 * free_percpu oops; instead perform Malibu PHY, clock, and genpd
	 * power-down only.
	 */
	ufs = ufshcd_get_variant(hba);
	if (hba->is_powered) {
		ufshcd_hba_stop(hba);
		ufshcd_disable_irq(hba);
		hba->is_powered = false;
	}
	dev_pm_genpd_remove_notifier(ufs->core_pd);
	dev_pm_genpd_remove_notifier(ufs->prep_pd);
	ufs_malibu_power_down(ufs, false);
}

static int ufs_malibu_suspend(struct device *dev)
{
	struct ufs_hba *hba = dev_get_drvdata(dev);
	struct ufs_malibu *ufs = ufshcd_get_variant(hba);
	int ret;

	ret = ufshcd_system_suspend(dev);
	if (ret)
		return ret;

	ret = reset_control_assert(ufs->phy.reset);
	if (ret) {
		ufshcd_system_resume(dev);
		return ret;
	}
	ufs->phy.initialized = false;

	/*
	 * Disable device refclk (malibu-ufs-gpio-ref) before tearing down
	 * the subsystem refclk mux in 0x3c34a000 so CPM LPCM gates cleanly.
	 */
	ret = ufs_malibu_device_off(&ufs->device);
	if (ret) {
		ufshcd_system_resume(dev);
		return ret;
	}

	ufs_malibu_phy_restore_refclk(&ufs->phy);
	/* Unconditionally retain deep-h8 across suspend before noirq PD collapse. */
	ufs_malibu_retain_deep_h8(ufs);

	/*
	 * Keep core_clk, deep_h8, and device.refclk until noirq
	 * GENPD_NOTIFY_OFF collapses HsioSUfsPrep.v; CPM LPCM rejects
	 * gating gpio-ref while HsioSUfsPrep.v is still powered (-110).
	 */
	ufs->prep_resume_err = 0;
	ufs->prep_prepared = false;
	ufs->suspended = true;
	return 0;
}

static int ufs_malibu_resume(struct device *dev)
{
	struct ufs_hba *hba = dev_get_drvdata(dev);
	struct ufs_malibu *ufs = ufshcd_get_variant(hba);
	int ret;

	if (!ufs->suspended)
		return ufshcd_system_resume(dev);

	ret = ufs_malibu_enable_deep_h8(ufs);
	if (ret)
		return ret;

	if (ufs->clks_suspended) {
		ret = clk_prepare_enable(ufs->core_clk);
		if (ret) {
			ufs_malibu_retain_deep_h8(ufs);
			return ret;
		}
		ufs->clks_suspended = false;
	}

	if (ufs->prep_resume_err) {
		dev_err(dev, "resume: prep_pd notifier failed: %d\n", ufs->prep_resume_err);
		return ufs->prep_resume_err;
	}
	if (!ufs->prep_prepared) {
		/*
		 * pm_test=devices skips noirq genpd power collapse; cycle the
		 * UFS domains explicitly so HsioSUfs.v re-runs cold PHY init.
		 */
		if (ufs->core_pd_active) {
			pm_runtime_put_sync_suspend(ufs->core_pd);
			ufs->core_pd_active = false;
		}
		pm_runtime_put_sync_suspend(ufs->prep_pd);
		ret = pm_runtime_resume_and_get(ufs->prep_pd);
		if (ret < 0) {
			dev_err(dev, "resume: prep_pd get failed: %d\n", ret);
			return ret;
		}
		if (ufs->prep_resume_err) {
			dev_err(dev, "resume: prep_pd notify err: %d\n", ufs->prep_resume_err);
			return ufs->prep_resume_err;
		}
		if (!ufs->prep_prepared) {
			ret = ufs_malibu_phy_prepare(&ufs->phy);
			if (ret) {
				dev_err(dev, "resume: phy_prepare failed: %d\n", ret);
				return ret;
			}
		}
	}
	if (!ufs->core_pd_active) {
		ret = pm_runtime_resume_and_get(ufs->core_pd);
		if (ret < 0) {
			dev_err(dev, "resume: core_pd get failed: %d\n", ret);
			return ret;
		}
		ufs->core_pd_active = true;
	}

	ret = malibu_cpm_ufs_decouple_enable(ufs->cpm);
	if (ret) {
		dev_err(dev, "resume: decouple failed: %d\n", ret);
		return ret;
	}

	ret = ufs_malibu_phy_post_power_on(dev, &ufs->phy, 0);
	if (ret) {
		dev_err(dev, "resume: phy_post_power_on failed: %d\n", ret);
		return ret;
	}
	ufs_malibu_clear_poweron_intr(ufs);

	ret = ufs_malibu_device_init_gpios(&ufs->device);
	if (ret) {
		dev_err(dev, "resume: device_init_gpios failed: %d\n", ret);
		goto restore_refclk;
	}

	ret = ufs_malibu_device_on(&ufs->device, ufs->phy.hs_lss);
	if (ret) {
		dev_err(dev, "resume: device_on failed: %d\n", ret);
		goto restore_refclk;
	}

	ret = ufshcd_system_resume(dev);
	if (ret) {
		dev_err(dev, "resume: ufshcd_system_resume failed: %d\n", ret);
		goto device_off;
	}

	ufs->suspended = false;
	return 0;

device_off:
	ufs_malibu_device_off(&ufs->device);
restore_refclk:
	ufs_malibu_phy_restore_refclk(&ufs->phy);
	return ret;
}

static const struct dev_pm_ops ufs_malibu_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(ufs_malibu_suspend, ufs_malibu_resume)
	.prepare = pm_sleep_ptr(ufshcd_suspend_prepare),
	.complete = pm_sleep_ptr(ufshcd_resume_complete),
};

static const struct of_device_id ufs_malibu_of_match[] = {
	{ .compatible = "google,malibu-ufshc" },
	{ }
};
MODULE_DEVICE_TABLE(of, ufs_malibu_of_match);

static struct platform_driver ufs_malibu_driver = {
	.probe = ufs_malibu_probe,
	.remove = ufs_malibu_remove,
	.shutdown = ufs_malibu_shutdown,
	.driver = {
		.name = "ufs-malibu",
		.of_match_table = ufs_malibu_of_match,
		.pm = pm_sleep_ptr(&ufs_malibu_pm_ops),
	},
};
module_platform_driver(ufs_malibu_driver);

MODULE_DESCRIPTION("Google Tensor G6 Malibu UFS platform host driver");
MODULE_LICENSE("GPL");
