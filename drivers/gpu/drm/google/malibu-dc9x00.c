// SPDX-License-Identifier: GPL-2.0-only

#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/malibu-cpm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/timekeeping.h>

#include <dt-bindings/clock/google,malibu-cpm-io.h>

#define MALIBU_DC9X00_BASE	0x0f600000
#define MALIBU_BE_MUX_ADDR	0x0f6d4004
#define MALIBU_BE_SGIA_BASE	0x0f46e020
#define MALIBU_BE_FRAME_START	4

static bool sample_be_csr;
module_param(sample_be_csr, bool, 0400);
MODULE_PARM_DESC(sample_be_csr,
		 "Sample the Grizzly BE output mux once at probe; needs display_be_selector4_gate=1 in clk-google-malibu-cpm and is refused with display_wrapper=1");

struct malibu_dc9x00 {
	bool be_vote;	/* runtime PM reference held on the BE supplier */
};

/* Give the BE vote back; safe to call on any exit path. */
static void malibu_dc9x00_release_be(struct platform_device *pdev)
{
	struct malibu_dc9x00 *dc = platform_get_drvdata(pdev);

	if (!dc->be_vote)
		return;

	dc->be_vote = false;
	pm_runtime_put_sync(&pdev->dev);
}

static int malibu_dc9x00_check_be_layout(struct platform_device *pdev, int irq, u32 end)
{
	struct irq_data *irq_data = irq_get_irq_data(irq);
	struct device *dev = &pdev->dev;
	struct resource *res;

	if (!dev->pm_domain)
		return -ENODEV;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != MALIBU_DC9X00_BASE || res->end + 1 < end + sizeof(u32))
		return -EINVAL;

	if (!irq_data || irqd_to_hwirq(irq_data) != MALIBU_BE_FRAME_START || !irq_data->domain)
		return -EINVAL;
	if (!of_device_is_compatible(irq_domain_get_of_node(irq_data->domain),
				     "google,malibu-level-sgia"))
		return -EINVAL;
	return 0;
}

static int malibu_dc9x00_sample_be_csr(struct platform_device *pdev, int irq)
{
	struct irq_data *irq_data = irq_get_irq_data(irq);
	struct malibu_dc9x00 *dc = platform_get_drvdata(pdev);
	struct platform_device *cpm, *sgia;
	struct of_phandle_args domain;
	struct resource *sgia_res;
	struct device *dev = &pdev->dev;
	void __iomem *mux;
	bool masked;
	u32 value;
	int ret;

	/* Only the BE SGIA of the two same-compatible aggregators owns input 4. */
	if (!irq_data || !irq_data->domain)
		return -EINVAL;
	sgia = of_find_device_by_node(irq_domain_get_of_node(irq_data->domain));
	if (!sgia)
		return -ENODEV;
	sgia_res = platform_get_resource(sgia, IORESOURCE_MEM, 0);
	ret = sgia_res && sgia_res->start == MALIBU_BE_SGIA_BASE ? 0 : -EINVAL;
	put_device(&sgia->dev);
	if (ret)
		return ret;

	ret = of_parse_phandle_with_args(dev->of_node, "power-domains", "#power-domain-cells",
					 0, &domain);
	if (ret)
		return ret;
	cpm = NULL;
	if (domain.args_count == 1 && domain.args[0] == MALIBU_CPM_PD_DPU_BE)
		cpm = of_find_device_by_node(domain.np);
	of_node_put(domain.np);
	if (!cpm)
		return -ENODEV;

	mux = devm_ioremap(dev, MALIBU_BE_MUX_ADDR, sizeof(value));
	if (!mux) {
		ret = -ENOMEM;
		goto put_cpm;
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto put_cpm;
	dc->be_vote = true;

	ret = malibu_cpm_check_be_csr(&cpm->dev);
	if (ret)
		goto release_vote;
	ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked);
	if (ret)
		goto release_vote;
	if (!masked) {
		ret = -EBUSY;
		goto release_vote;
	}

	/* Nothing below uses the supplier, so its reference goes first. */
	put_device(&cpm->dev);
	dev_info(dev, "be-csr: initial read of 0x%08x, frame-start irq %d verified masked\n",
		 MALIBU_BE_MUX_ADDR, irq);
	value = readl(mux);
	dev_info(dev, "be-csr: raw=0x%08x mono_ns=%llu\n", value, ktime_get_mono_fast_ns());

	/* Hold BE across the driver core's runtime PM get/put at unbind. */
	return 0;

release_vote:
	malibu_dc9x00_release_be(pdev);
put_cpm:
	put_device(&cpm->dev);
	return ret;
}

static irqreturn_t malibu_dc9x00_frame_start(int irq, void *data)
{
	/* The BE status and acknowledgment path is not qualified yet. */
	return IRQ_NONE;
}

static int malibu_dc9x00_probe(struct platform_device *pdev)
{
	struct malibu_dc9x00 *dc;
	struct device *dev = &pdev->dev;
	int irq, ret;

	dc = devm_kzalloc(dev, sizeof(*dc), GFP_KERNEL);
	if (!dc)
		return -ENOMEM;
	platform_set_drvdata(pdev, dc);

	irq = platform_get_irq_byname(pdev, "frame-start");
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to get frame-start IRQ\n");

	ret = devm_request_irq(dev, irq, malibu_dc9x00_frame_start,
			       IRQF_NO_AUTOEN, dev_name(dev), dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reserve frame-start IRQ\n");

	dev_info(dev, "frame-start IRQ %d reserved and masked\n", irq);
	if (!sample_be_csr)
		return 0;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable runtime PM\n");

	ret = malibu_dc9x00_check_be_layout(pdev, irq, MALIBU_BE_MUX_ADDR);
	if (ret)
		return dev_err_probe(dev, ret, "unexpected BE mux layout\n");

	ret = malibu_dc9x00_sample_be_csr(pdev, irq);
	if (ret) {
		malibu_dc9x00_release_be(pdev);
		return dev_err_probe(dev, ret, "BE CSR guard failed\n");
	}

	return 0;
}

static void malibu_dc9x00_remove(struct platform_device *pdev)
{
	malibu_dc9x00_release_be(pdev);
}

static const struct of_device_id malibu_dc9x00_of_match[] = {
	{ .compatible = "google,malibu-dc9x00" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_dc9x00_of_match);

static struct platform_driver malibu_dc9x00_driver = {
	.probe = malibu_dc9x00_probe,
	.remove = malibu_dc9x00_remove,
	.driver = {
		.name = "malibu-dc9x00",
		.of_match_table = malibu_dc9x00_of_match,
	},
};
module_platform_driver(malibu_dc9x00_driver);

MODULE_DESCRIPTION("Google Malibu DC9x00 frame-start IRQ scaffold");
MODULE_LICENSE("GPL");
