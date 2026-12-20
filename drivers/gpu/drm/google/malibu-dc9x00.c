// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Malibu (Tensor G6) DC9x00 IRQ scaffold and flip-only KMS driver.
 *
 * stage=0 (default): preserves the safe masked frame-start IRQ reservation and
 * optional guarded BE mux CSR sampling for cold power bring-up.
 * stage=1: maps the DC9x00 block under CPM runtime PM, clears and unmasks BE0
 * frame-start/vblank interrupts, and counts hardware interrupts.
 * stage=2: also registers a flip-only atomic KMS device (shared across
 * Grizzly 1280x2856 and Kodiak 1344x2992) preserving active DSI2/CDPHY setup
 * and restoring saved bootloader layer-0 state on unbind or shutdown.
 */

#include <linux/aperture.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/jiffies.h>
#include <linux/ktime.h>
#include <linux/malibu-cpm.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include <dt-bindings/clock/google,malibu-cpm-io.h>

#define MALIBU_DC_BE_MUX		0x0f6d4004
#define MALIBU_BE_SGIA			0x0f46e020

/* FE0 / FE1 base offsets (from DC9x00 base 0x0f600000) */
#define DC9X00_FE1_OFFSET		0x40000U
#define DC9X00_FE_INTR_EN0		0x000ec
#define DC9X00_FE_INTR_STS0		0x000f0
#define DC9X00_FE_SW_RST_DONE		BIT(17)
#define DC9X00_FE_INTR_EN_ALL		0x00ffffffU
#define DC9X00_FE_SW_RST		0x00100
#define DC9X00_FE_QOS_CFG		0x00104
#define DC9X00_FE_BANK_SEL		0x00140

/* Per-layer register offsets relative to dc9x00_layer_base(hw_id) */
#define DC9X00_L_SHADOW_EN0		0x000U
#define DC9X00_L_RDMA_SID		0x020U
#define DC9X00_L_Y_ADDR_LO		0x02cU
#define DC9X00_L_Y_ADDR_HI		0x030U
#define DC9X00_L_U_ADDR_LO		0x034U
#define DC9X00_L_U_ADDR_HI		0x038U
#define DC9X00_L_V_ADDR_LO		0x03cU
#define DC9X00_L_V_ADDR_HI		0x040U
#define DC9X00_L_Y_STRIDE		0x044U
#define DC9X00_L_U_STRIDE		0x048U
#define DC9X00_L_V_STRIDE		0x04cU
#define DC9X00_L_FB_SIZE		0x05cU
#define DC9X00_L_EXT_FB_BASE		0x060U
#define DC9X00_L_EXT_FB_END		0x084U
#define DC9X00_L_CTRL			0x088U
#define DC9X00_L_Y2R			0x094U
#define DC9X00_L_SCL_SRAM_SIZE_KB	0x288U
#define DC9X00_L_ROI_MODE		0x28cU
#define DC9X00_L_DMA_SRAM_SIZE_KB	0x290U
#define DC9X00_L_DST_POS		0x29cU
#define DC9X00_L_DST_SIZE		0x2a0U
#define DC9X00_L_IDLE_STS0		0xa54U
#define DC9X00_L_IDLE_STS1		0xa58U
#define DC9X00_L_QOS_CFG		0xa7cU

/* Legacy layer 0 offsets kept for timeout diagnostics & boot restore */
#define DC9X00_LAYER_SHADOW_EN0		0x18000
#define DC9X00_LAYER_Y_ADDR_LO		0x1802c
#define DC9X00_LAYER_Y_ADDR_HI		0x18030
#define DC9X00_LAYER_Y_STRIDE		0x18044
#define DC9X00_LAYER_FB_SIZE		0x1805c
#define DC9X00_LAYER_EXT_FB_END		0x18084
#define DC9X00_LAYER_CTRL		0x18088
#define DC9X00_LAYER_CTRL_PRESERVE	0xc080c7feU
#define DC9X00_LAYER_CTRL_EN		BIT(0)
#define DC9X00_LAYER_CTRL_Y2R_EN	BIT(8)
#define DC9X00_LAYER_CTRL_UV_SWIZZLE	BIT(11)
#define DC9X00_LAYER_CTRL_SWIZZLE_SHIFT	12
#define DC9X00_LAYER_CTRL_FMT_SHIFT	24
#define DC9X00_SWIZZLE_NONE		0U
#define DC9X00_SWIZZLE_ABGR		2U
#define DC9X00_LAYER_IDLE_MASK		0x1fU
#define DC9X00_LAYER_IDLE_DONE		0x18U
#define DC9X00_QOS_INIT			0x03030303U
#define DC9X00_LAYER_SHADOW_EN		BIT(0)
#define DC9X00_LAYER0_OUT_MUX		0xd7000
#define DC9X00_BE_LAYER0_OUT_MUX	0xe7000

#define DC9X00_FMT_ARGB8888		0x0U
#define DC9X00_FMT_XRGB8888		0x1U
#define DC9X00_FMT_RGB565		0x5U
#define DC9X00_FMT_YUV420		0xdU
#define DC9X00_FMT_NV12			0xeU
#define DC9X00_FMT_NV16			0xfU

#define DC9X00_Y2R_LIMITED		0x2U
#define DC9X00_Y2R_FULL			0x4U
#define DC9X00_Y2R_BT601		0x0U
#define DC9X00_Y2R_BT709		0x10U
#define DC9X00_Y2R_BT2020		0x20U

#define DC9X00_MAX_PLANES		8U

/* BE0 interrupts, commit triggers, output path 0 & DSC0 */
#define DC9X00_BE_BANK_SEL		0x80000
#define DC9X00_BE_INTR_EN0		0x80004
#define DC9X00_BE_EN0_DISP0_FS		BIT(0)
#define DC9X00_BE_EN0_DISP0_FD		BIT(1)
#define DC9X00_BE_EN0_DISP0_UR		BIT(2)
#define DC9X00_BE_EN0_DISP0_VBLANK	(BIT(25) | BIT(26))
#define DC9X00_BE_EN0_COLD		(DC9X00_BE_EN0_DISP0_FS | \
					 DC9X00_BE_EN0_DISP0_FD | \
					 DC9X00_BE_EN0_DISP0_VBLANK)
#define DC9X00_BE_INTR_STS0		0x80008
#define DC9X00_BE_STS0_DISP0_FS		BIT(0)
#define DC9X00_BE_STS0_DISP0_FD		BIT(1)
#define DC9X00_BE_STS0_DISP0_UR		BIT(2)
#define DC9X00_BE_STS0_DISP0_VB		BIT(25)
#define DC9X00_BE_STS0_CLEAR_MASK	0xffff1fffU
#define DC9X00_BE_INTR_STS0_ALT		0x80014
#define DC9X00_BE_INTR_EN1		0x80018
#define DC9X00_BE_INTR_STS1		0x8001c
#define DC9X00_BE_INTR_STS1_ALT		0x80028
#define DC9X00_BE_STS1_CLEAR_MASK	0xfff1ff3fU
#define DC9X00_BE_SW_RST_DONE		BIT(20)
#define DC9X00_BE_SW_RST		0x80068
#define DC9X00_BE_QOS_VALUE		0x8006c
#define DC9X00_BE_CLK_ISO		0x80248
#define DC9X00_BE_CLK_ISO_ALL		GENMASK(3, 0)
#define DC9X00_BE_LAYER0_CFG0		0x88000
#define DC9X00_BE_LAYER0_CFG0_PRESERVE	0xf000f800U
#define DC9X00_BE_LAYER0_CFG0_BLEND_EN	BIT(13)
#define DC9X00_BE_LAYER0_CFG0_PREMULTI	0x03b224ccU
#define DC9X00_BE_LAYER0_ALPHA		0x88004
#define DC9X00_BE_LAYER0_CFG3		0x8800c
#define DC9X00_BE_LAYER0_CFG4		0x88010
#define DC9X00_BE_BLD0_W		0x88294
#define DC9X00_BE_BLD0_H		0x88298

#define DC9X00_DISP0_SHADOW_EN		0x8c000
#define DC9X00_DISP0_SHADOW_EN2		0x8c004
#define DC9X00_DISP0_BUS_FMT		0x8c028
#define DC9X00_DISP0_BLD_W		0x8c044
#define DC9X00_DISP0_BLD_H		0x8c048
#define DC9X00_BE_LUT0_BASE		0xd2010
#define DC9X00_BE_LUT1_BASE		0xd2144
#define DC9X00_BE_LUT_EN0		0xd21f0
#define DC9X00_BE_LUT_EN1		0xd21f4
#define DC9X00_BE_DSC_SEL0		0x909bc
#define DC9X00_BE_PANEL_H		0x909cc
#define DC9X00_BE_PANEL_V		0x909d0

/* Output controller 0 */
#define DC9X00_DISP0_OUTPUT_START	0xb6000
#define DC9X00_DISP0_SW_SOF_TRIGGER	0xb6004
#define DC9X00_DISP0_PANEL_CFG		0xb6008
#define DC9X00_DISP0_PANEL_CFG_TE_EN	BIT(1)
#define DC9X00_DISP0_TE_POL		0xb6014
#define DC9X00_DISP0_TE_POL_MASK	GENMASK(1, 0)
#define DC9X00_DISP0_TE_MODE		0xb6018
#define DC9X00_DISP0_HPOL		0xb601c
#define DC9X00_DISP0_HFP		0xb6020
#define DC9X00_DISP0_HACTIVE		0xb6024
#define DC9X00_DISP0_HBP		0xb6028
#define DC9X00_DISP0_HSW		0xb602c
#define DC9X00_DISP0_VPOL		0xb6030
#define DC9X00_DISP0_VFP		0xb6034
#define DC9X00_DISP0_VACTIVE		0xb6038
#define DC9X00_DISP0_VBP		0xb603c
#define DC9X00_DISP0_VSW		0xb6040
#define DC9X00_DISP0_OUT_FMT		0xb6060
#define DC9X00_DISP0_BPC		0xb6064
#define DC9X00_DISP0_SHADOW_CTRL2	0xb606c
#define DC9X00_DISP0_HARD_RESET		BIT(1)
#define DC9X00_DISP0_QOS_TH0		0xb6070
#define DC9X00_DISP0_QOS_TH1		0xb6074
#define DC9X00_DISP0_URGENT_TH0		0xb607c
#define DC9X00_DISP0_URGENT_TH1		0xb6080
#define DC9X00_DISP0_TE_WINDOW		0xb6094
#define DC9X00_DISP0_TE_OPT		0xb609c
#define DC9X00_DISP0_OUT_EN		0xb60b4
#define DC9X00_BE_PANEL_OUT_MUX		0xd4004

/* Display 0 test patterns: pre-DSC (0xbc000) and post-DSC OUT_CTRL0 (0xbc068) */
#define DC9X00_DISP0_PRE_PAT_CTRL	0xbc000
#define DC9X00_DISP0_PRE_PAT_MODE	0xbc004
#define DC9X00_DISP0_PRE_PAT_BAR_W	0xbc028
#define DC9X00_DISP0_PAT_EN		0xbc068

/* DPU GPCSR block (optional reg resource 1, 0x0f790000) */
#define DC9X00_GPCSR_BE_IDLE_REQ	0x107c
#define DC9X00_GPCSR_BE_IDLE_REQ_VAL	0x01000002U
#define DC9X00_GPCSR_BE_IDLE_STS	0x1084
#define DC9X00_GPCSR_BE_BUSY_BIT	BIT(14)

/* DSC encoder 0 */
#define DC9X00_DSC0_CTRL0		0xf9000
#define DC9X00_DSC0_CTRL1		0xf9100
#define DC9X00_DSC0_PPS_BASE		0xf9130

#define DC9X00_FLIP_TIMEOUT_MS		100U
#define DC9X00_IRQ_STORM_LIMIT		2000U

enum malibu_dc9x00_stage {
	DC9X00_STAGE_SCAFFOLD,
	DC9X00_STAGE_MEASURE,
	DC9X00_STAGE_KMS,
};

static int stage = DC9X00_STAGE_SCAFFOLD;
module_param(stage, int, 0444);
MODULE_PARM_DESC(stage,
		 "0 = IRQ scaffold + optional BE CSR sample (default), 1 = count IRQs, 2 = flip KMS");

static bool fbdev;
module_param(fbdev, bool, 0444);
MODULE_PARM_DESC(fbdev, "Expose an fbdev console over DRM in stage=2 (default: off)");

static bool sample_be_csr;
module_param(sample_be_csr, bool, 0400);
MODULE_PARM_DESC(sample_be_csr, "Read the Grizzly BE output mux once with guarded AP votes");

static bool test_pattern;
module_param(test_pattern, bool, 0444);
MODULE_PARM_DESC(test_pattern, "Enable BE0 solid color display test pattern on cold init");

static bool link_node;
module_param(link_node, bool, 0444);
MODULE_PARM_DESC(link_node,
		 "Deprecated no-op on Malibu DC9400 (0x104xxx is TZ-protected)");

static unsigned long dpu_rate_hz = 672000000UL;
module_param(dpu_rate_hz, ulong, 0444);
MODULE_PARM_DESC(dpu_rate_hz,
		 "Target DPU BE/FE/CHNL clock rate in Hz in stage >= 1 (0 = keep boot rate)");

static const struct drm_display_mode grizzly_panel_mode = {
	.clock = (1280 + 80 + 24 + 42) * (2856 + 12 + 4 + 22) * 120 / 1000,
	.hdisplay = 1280,
	.hsync_start = 1280 + 80,
	.hsync_end = 1280 + 80 + 24,
	.htotal = 1280 + 80 + 24 + 42,
	.vdisplay = 2856,
	.vsync_start = 2856 + 12,
	.vsync_end = 2856 + 12 + 4,
	.vtotal = 2856 + 12 + 4 + 22,
	.width_mm = 66,
	.height_mm = 147,
	.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static const struct drm_display_mode kodiak_panel_mode = {
	.clock = (1344 + 88 + 24 + 44) * (2992 + 12 + 4 + 22) * 120 / 1000,
	.hdisplay = 1344,
	.hsync_start = 1344 + 88,
	.hsync_end = 1344 + 88 + 24,
	.htotal = 1344 + 88 + 24 + 44,
	.vdisplay = 2992,
	.vsync_start = 2992 + 12,
	.vsync_end = 2992 + 12 + 4,
	.vtotal = 2992 + 12 + 4 + 22,
	.width_mm = 70,
	.height_mm = 156,
	.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

struct malibu_dc9x00_plane {
	struct drm_plane base;
	u8 hw_id;
	u8 dma_sram;
	bool yuv;
	bool init_done;
};

struct malibu_dc9x00 {
	struct drm_device drm;
	struct device *dev;
	struct dev_pm_domain_list *pd_list;
	unsigned int num_pds_active;
	struct clk *clk_be;
	struct clk *clk_fe0;
	struct clk *clk_fe1;
	struct clk *clk_chnl;
	void __iomem *regs;
	void __iomem *gpcsr;

	struct malibu_dc9x00_plane planes[DC9X00_MAX_PLANES];
	unsigned int num_planes;
	bool has_fe1;
	bool planes_dirty;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct drm_display_mode mode;

	struct resource boot_fb;
	bool has_boot_fb;

	u32 width;
	u32 height;
	u32 pitch;

	u32 boot_y_lo;
	u32 boot_y_hi;
	u32 boot_stride;
	u32 boot_size;
	u32 boot_ctrl;
	u32 boot_intr_en;

	int irq;
	int irq_fd;
	int irq_ur;
	bool irqs_on;
	bool kms;
	bool has_bridge;
	bool cold_init;
	bool display_enabled;
	bool output_started;
	bool going_down;

	/* Protects scanout register updates and pending vblank flip event */
	spinlock_t lock;
	struct drm_pending_vblank_event *event;
	bool flip_pending;
	struct delayed_work flip_timeout;

	u64 frame_irqs;
	u64 fs_irqs;
	u64 fd_irqs;
	u64 ur_irqs;
	u32 storm_count;
	ktime_t storm_window;
};

static inline struct malibu_dc9x00 *drm_to_dc9x00(struct drm_device *drm)
{
	return container_of(drm, struct malibu_dc9x00, drm);
}

static inline struct malibu_dc9x00_plane *to_dc9x00_plane(struct drm_plane *p)
{
	return container_of(p, struct malibu_dc9x00_plane, base);
}

static inline u32 dc9x00_layer_reg(u8 hw_id, u32 lreg)
{
	u32 fe_off = (hw_id >= 8U) ? DC9X00_FE1_OFFSET : 0U;

	return fe_off + 0x18000U + ((u32)(hw_id & 7U) << 14) + lreg;
}

static inline u32 dc9x00_layer_out_mux(u8 hw_id)
{
	return DC9X00_LAYER0_OUT_MUX + ((u32)hw_id << 12);
}

static inline u32 dc9x00_be_layer_out_mux(u8 hw_id)
{
	return DC9X00_BE_LAYER0_OUT_MUX + ((u32)hw_id << 12);
}

static inline u32 dc9x00_be_layer_cfg(u8 hw_id, u32 off)
{
	return DC9X00_BE_LAYER0_CFG0 + (u32)hw_id * 0x28U + off;
}

static int malibu_dc9x00_sample_be_csr(struct platform_device *pdev, int irq)
{
	struct irq_data *irq_data = irq_get_irq_data(irq);
	struct device *dev = &pdev->dev;
	struct device_node *router;
	struct platform_device *supplier;
	struct of_phandle_args domain;
	struct resource *res;
	void __iomem *mux;
	bool masked;
	u32 value;
	int ret;

	if (!of_machine_is_compatible("google,malibu") || !dev->pm_domain)
		return -ENODEV;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x0f600000 || res->end < MALIBU_DC_BE_MUX + 3)
		return -EINVAL;
	if (!irq_data || irqd_to_hwirq(irq_data) != 4 || !irq_data->domain)
		return -EINVAL;
	router = irq_domain_get_of_node(irq_data->domain);
	if (!of_device_is_compatible(router, "google,malibu-level-sgia"))
		return -EINVAL;
	supplier = of_find_device_by_node(router);
	if (!supplier)
		return -ENODEV;
	res = platform_get_resource(supplier, IORESOURCE_MEM, 0);
	ret = res && res->start == MALIBU_BE_SGIA ? 0 : -EINVAL;
	put_device(&supplier->dev);
	if (ret)
		return ret;

	ret = of_parse_phandle_with_args(dev->of_node, "power-domains",
					 "#power-domain-cells", 0, &domain);
	if (ret)
		return ret;
	supplier = NULL;
	if (domain.args_count == 1 && domain.args[0] == MALIBU_CPM_PD_DPU_BE)
		supplier = of_find_device_by_node(domain.np);
	of_node_put(domain.np);
	if (!supplier)
		return -ENODEV;

	mux = devm_ioremap(dev, MALIBU_DC_BE_MUX, sizeof(value));
	if (!mux) {
		ret = -ENOMEM;
		goto put_supplier;
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto put_supplier;
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto put_supplier;
	ret = malibu_cpm_check_be_csr(&supplier->dev);
	if (ret)
		goto put_pm;

	ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_MASKED, &masked);
	if (ret || !masked) {
		if (!ret)
			ret = -EBUSY;
		goto put_pm;
	}

	dev_info(dev, "BE CSR before_read addr=0x%08x frame-start irq=%d masked\n",
		 MALIBU_DC_BE_MUX, irq);
	value = readl(mux);
	dev_info(dev, "BE CSR sampled raw=0x%08x mono_ns=%llu\n", value,
		 ktime_get_mono_fast_ns());

	/* Keep BE active across the driver core's runtime PM get/put at unbind. */
	goto put_supplier;

put_pm:
	pm_runtime_put_sync(dev);
put_supplier:
	put_device(&supplier->dev);
	return ret;
}

static void dc9x00_complete_flip_locked(struct malibu_dc9x00 *dc)
{
	struct drm_pending_vblank_event *event = dc->event;

	dc->flip_pending = false;
	if (!event)
		return;

	dc->event = NULL;
	spin_lock(&dc->drm.event_lock);
	drm_crtc_send_vblank_event(&dc->crtc, event);
	spin_unlock(&dc->drm.event_lock);
	drm_crtc_vblank_put(&dc->crtc);
}

static u32 dc9x00_pack_5bit_group(const struct drm_dsc_config *dsc,
				  unsigned int base, int field)
{
	u32 val = 0;
	unsigned int i;

	for (i = 0; i < 5 && (base + i) < DSC_NUM_BUF_RANGES; i++) {
		u32 v;

		if (field == 0)
			v = dsc->rc_range_params[base + i].range_min_qp & 0x1f;
		else if (field == 1)
			v = dsc->rc_range_params[base + i].range_max_qp & 0x1f;
		else
			v = dsc->rc_range_params[base + i].range_bpg_offset & 0x3f;
		val |= v << (i * (field == 2 ? 6 : 5));
	}
	return val;
}

/* Samsung DDI overrides ranges [10..14] relative to DRM_DSC_1_2_444. */
static const struct drm_dsc_rc_range_parameters dc9x00_rc_ranges_tail[5] = {
	{ .range_min_qp = 5, .range_max_qp = 11, .range_bpg_offset = -10 },
	{ .range_min_qp = 5, .range_max_qp = 12, .range_bpg_offset = -12 },
	{ .range_min_qp = 5, .range_max_qp = 13, .range_bpg_offset = -12 },
	{ .range_min_qp = 7, .range_max_qp = 13, .range_bpg_offset = -12 },
	{ .range_min_qp = 13, .range_max_qp = 15, .range_bpg_offset = -12 },
};

/* Program DC9x00 BE DSC0 encoder matching 2-slice 8bpc/8bpp panel PPS. */
static int dc9x00_config_dsc0(struct malibu_dc9x00 *dc,
			      const struct drm_display_mode *mode)
{
	const u32 ss_num = 1;
	const u32 slice_per_line = 2;
	const u32 slice_per_enc = slice_per_line / ss_num;
	const u32 video_mode = 0;
	struct drm_dsc_config dsc = {
		.dsc_version_major = 1,
		.dsc_version_minor = 2,
		.line_buf_depth = 9,
		.bits_per_component = 8,
		.bits_per_pixel = 8 << 4,
		.convert_rgb = true,
		.block_pred_enable = true,
		.slice_count = 2,
		.slice_width = mode->hdisplay / 2,
		.slice_height = (mode->hdisplay == 1344) ? 34 : 24,
		.pic_width = mode->hdisplay,
		.pic_height = mode->vdisplay,
	};
	u32 init_bytes, initial_delay_cnt, mux_lat, bpp_int, ob_max_addr, val, i;
	u32 dual_delay;
	int ret;

	drm_dsc_set_const_params(&dsc);
	drm_dsc_set_rc_buf_thresh(&dsc);
	ret = drm_dsc_setup_rc_params(&dsc, DRM_DSC_1_2_444);
	if (ret)
		return ret;
	memcpy(&dsc.rc_range_params[10], dc9x00_rc_ranges_tail,
	       sizeof(dc9x00_rc_ranges_tail));
	dsc.initial_scale_value = drm_dsc_initial_scale_value(&dsc);
	ret = drm_dsc_compute_rc_parameters(&dsc);
	if (ret)
		return ret;

	bpp_int = dsc.bits_per_pixel >> 4;
	dual_delay = ((slice_per_enc - 1U) *
		      (((u32)dsc.slice_chunk_size << 3) | 1U)) /
		     slice_per_enc;
	mux_lat = (u32)dsc.initial_xmit_delay + ss_num * 279U + 5U +
		  (bpp_int + dsc.mux_word_size + 0x47fU) / bpp_int +
		  (bpp_int + dual_delay - 1U) / bpp_int +
		  dsc.slice_width + 0x1cU;
	initial_delay_cnt = mux_lat / dsc.slice_width;
	init_bytes = (min_t(u32, dsc.slice_width * ss_num, 4096U) *
		      (slice_per_enc - 1U)) / (2U * slice_per_enc);
	ob_max_addr = (ss_num == 1U) ? 0x0e5c0000U : 0x072c0000U;

	writel(2, dc->regs + DC9X00_BE_DSC_SEL0);
	writel((ss_num << 7) | BIT(6) | BIT(1) | BIT(0) |
	       (((init_bytes << 18) & 0xfff80000U) + 0xc0000U),
	       dc->regs + DC9X00_DSC0_CTRL0);
	/* Bit [9] encodes video_mode (0 in command mode); ob_max_addr=0x0e5c0000 for ss_num=1. */
	writel(ob_max_addr | (video_mode << 9) | initial_delay_cnt,
	       dc->regs + DC9X00_DSC0_CTRL1);

	val = (dsc.bits_per_component & 0xf) |
	      ((dsc.convert_rgb ? 1U : 0U) << 4) |
	      ((dsc.simple_422 ? 1U : 0U) << 5) |
	      ((dsc.line_buf_depth & 0xf) << 6) |
	      ((u32)dsc.bits_per_pixel << 10) |
	      ((dsc.block_pred_enable ? 1U : 0U) << 20) |
	      ((dsc.native_422 ? 1U : 0U) << 21) |
	      ((dsc.native_420 ? 1U : 0U) << 22) |
	      ((dsc.dsc_version_minor & 0xf) << 28);
	writel(val, dc->regs + DC9X00_DSC0_PPS_BASE + 0x00);
	writel(((u32)dsc.pic_height << 16) | dsc.pic_width,
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x04);
	writel(((u32)dsc.slice_height << 16) | dsc.slice_width,
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x08);
	writel(dsc.slice_chunk_size, dc->regs + DC9X00_DSC0_PPS_BASE + 0x0c);
	writel(((u32)dsc.initial_dec_delay << 16) | dsc.initial_xmit_delay,
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x10);
	writel(dsc.initial_scale_value, dc->regs + DC9X00_DSC0_PPS_BASE + 0x14);
	writel(((u32)dsc.scale_decrement_interval << 16) | dsc.scale_increment_interval,
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x18);
	writel(dsc.first_line_bpg_offset | ((u32)dsc.second_line_bpg_offset << 5),
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x1c);
	writel(((u32)dsc.slice_bpg_offset << 16) | dsc.nfl_bpg_offset,
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x20);
	writel(((u32)dsc.final_offset << 16) | dsc.initial_offset,
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x24);
	writel(((u32)dsc.second_line_offset_adj << 16) | dsc.nsl_bpg_offset,
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x28);
	writel(dsc.flatness_min_qp | ((u32)dsc.flatness_max_qp << 5) |
	       (0x800U << (dsc.bits_per_component - 8)),
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x2c);
	writel(dsc.rc_model_size, dc->regs + DC9X00_DSC0_PPS_BASE + 0x30);
	writel(dsc.rc_edge_factor |
	       ((u32)dsc.rc_quant_incr_limit0 << 8) |
	       ((u32)dsc.rc_quant_incr_limit1 << 13) |
	       ((u32)dsc.rc_tgt_offset_high << 20) |
	       ((u32)dsc.rc_tgt_offset_low << 24),
	       dc->regs + DC9X00_DSC0_PPS_BASE + 0x34);

	for (i = 0; i < 4; i++) {
		u32 w = 0;
		unsigned int b;

		for (b = 0; b < 4 && (i * 4 + b) < (DSC_NUM_BUF_RANGES - 1); b++)
			w |= (u32)(dsc.rc_buf_thresh[i * 4 + b] & 0xff) << (b * 8);
		writel(w, dc->regs + DC9X00_DSC0_PPS_BASE + 0x38 + i * 4);
	}

	for (i = 0; i < 3; i++) {
		writel(dc9x00_pack_5bit_group(&dsc, i * 5, 0),
		       dc->regs + DC9X00_DSC0_PPS_BASE + 0x48 + i * 4);
		writel(dc9x00_pack_5bit_group(&dsc, i * 5, 1),
		       dc->regs + DC9X00_DSC0_PPS_BASE + 0x54 + i * 4);
		writel(dc9x00_pack_5bit_group(&dsc, i * 5, 2),
		       dc->regs + DC9X00_DSC0_PPS_BASE + 0x60 + i * 4);
	}

	return 0;
}

static const u32 dc9x00_be_lut0[] = {
	0x03d3ff32, 0x279af561, 0xf561279a, 0xff3203d3, 0xff420000,
	0xf5c103ac, 0x2a2e24f9, 0x03f1f517, 0x0000ff22, 0x037eff54,
	0x224bf637, 0xf4e62cac, 0xff150405, 0xff670000, 0xf6be0349,
	0x2f121f95, 0x040ff4d1, 0x0000ff0b, 0x030fff79, 0x1cdbf756,
	0xf4d9315d, 0xff03040e, 0xff8c0000, 0xf7fb02d0, 0x33881a21,
	0x0401f500, 0x0000feff, 0x028eff9e, 0x176af8ab, 0xf5483592,
	0xfefe03e7, 0xffaf0000, 0xf9640249, 0x377414bb, 0x03c0f5b3,
	0x0000ff02, 0x0203ffbf, 0x1217fa23, 0xf641392d, 0xff0a038c,
	0xffce0000, 0xfae601bc, 0x3aba0f81, 0x034af6f4, 0x0000ff17,
	0x0176ffdb, 0x0cfefbab, 0xf7cd3c18, 0xff2802f9, 0xffe70000,
	0xfc6f0130, 0x3d450a8f, 0x029bf8cc, 0x0000ff3f, 0x00edfff0,
	0x0839fd31, 0xf9f13e3e, 0xff5b022f, 0xfff70000, 0xfdf000ac,
	0x3f0105fc, 0x01b6fb3d, 0x0000ff7d, 0x006ffffc, 0x03ddfea8,
	0xfcae3f8e, 0xffa40130, 0xffff0000, 0xff590035, 0x3fe301de,
	0x009dfe45, 0x0000ffd0, 0x00000000, 0x00000000, 0x00004000,
	0x00000000, 0x00000000,
};

static const u32 dc9x00_be_lut1[] = {
	0x23fffc01, 0xfc0123ff, 0xfc600000, 0x26b72142, 0x0000fba7,
	0x1e84fcc2, 0xfb542966, 0xfd240000, 0x2c061bca, 0x0000fb0c,
	0x1917fd86, 0xfad12e92, 0xfde40000, 0x31061670, 0x0000faa6,
	0x13d9fe3e, 0xfa8e335b, 0xfe910000, 0x358d1156, 0x0000fa8c,
	0x0ee9fede, 0xfaa23797, 0xff230000, 0x39730c96, 0x0000fad4,
	0x0a60ff5f, 0xfb253b1c, 0xff910000, 0x3c8f084a, 0x0000fb96,
	0x0656ffba, 0xfc2b3dc5, 0xffda0000, 0x3ebb0486, 0x0000fce5,
	0x02dcfff0, 0xfdc63f6e, 0xfffc0000, 0x3fdb015a, 0x0000fecf,
	0x00000000, 0x00004000, 0x00000000,
};

static void dc9x00_be_hw_init(struct malibu_dc9x00 *dc)
{
	unsigned int i;

	writel(0x8000U, dc->regs + DC9X00_BE_LUT_EN0);
	writel(0x8000U, dc->regs + DC9X00_BE_LUT_EN1);
	for (i = 0; i < ARRAY_SIZE(dc9x00_be_lut0); i++)
		writel(dc9x00_be_lut0[i], dc->regs + DC9X00_BE_LUT0_BASE + i * 4);
	for (i = 0; i < ARRAY_SIZE(dc9x00_be_lut1); i++)
		writel(dc9x00_be_lut1[i], dc->regs + DC9X00_BE_LUT1_BASE + i * 4);
}

static void dc9x00_set_disp0_shadow(struct malibu_dc9x00 *dc, bool enable)
{
	u32 shadow = readl(dc->regs + DC9X00_DISP0_SHADOW_EN);
	u32 shadow2 = readl(dc->regs + DC9X00_DISP0_SHADOW_EN2);
	u32 ctrl2 = readl(dc->regs + DC9X00_DISP0_SHADOW_CTRL2);

	/* Match dc_hw_enable_shadow_register() for disp_id=0: 0x8c000, 0x8c004, 0xb606c. */
	if (enable) {
		writel(shadow | BIT(0), dc->regs + DC9X00_DISP0_SHADOW_EN);
		writel(shadow2 | BIT(0), dc->regs + DC9X00_DISP0_SHADOW_EN2);
		writel(ctrl2 | BIT(0), dc->regs + DC9X00_DISP0_SHADOW_CTRL2);
	} else {
		writel(shadow & ~BIT(0), dc->regs + DC9X00_DISP0_SHADOW_EN);
		writel(shadow2 & ~BIT(0), dc->regs + DC9X00_DISP0_SHADOW_EN2);
		writel(ctrl2 & ~BIT(0), dc->regs + DC9X00_DISP0_SHADOW_CTRL2);
	}
}

static void dc9x00_set_dpu_clocks(struct malibu_dc9x00 *dc)
{
	struct {
		const char *name;
		struct clk *clk;
	} clks[] = {
		{ "be", dc->clk_be },
		{ "fe0", dc->clk_fe0 },
		{ "fe1", dc->clk_fe1 },
		{ "chnl", dc->clk_chnl },
	};
	unsigned int i;

	if (!dpu_rate_hz || stage < DC9X00_STAGE_MEASURE)
		return;

	for (i = 0; i < ARRAY_SIZE(clks); i++) {
		int ret;

		if (!clks[i].clk)
			continue;
		ret = clk_set_rate(clks[i].clk, dpu_rate_hz);
		if (ret)
			dev_warn(dc->dev, "DC9x00 clk_set_rate(%s, %lu) failed: %d\n",
				 clks[i].name, dpu_rate_hz, ret);
	}
	dev_info(dc->dev, "DC9x00 clks be=%lu fe0=%lu fe1=%lu chnl=%lu\n",
		 dc->clk_be ? clk_get_rate(dc->clk_be) : 0,
		 dc->clk_fe0 ? clk_get_rate(dc->clk_fe0) : 0,
		 dc->clk_fe1 ? clk_get_rate(dc->clk_fe1) : 0,
		 dc->clk_chnl ? clk_get_rate(dc->clk_chnl) : 0);
}

static void dc9x00_cold_enable_display(struct malibu_dc9x00 *dc,
				       const struct drm_display_mode *mode)
{
	u32 hfp = mode->hsync_start - mode->hdisplay;
	u32 hsw = mode->hsync_end - mode->hsync_start;
	u32 hbp = mode->htotal - mode->hsync_end;
	u32 vfp = mode->vsync_start - mode->vdisplay;
	u32 vsw = mode->vsync_end - mode->vsync_start;
	u32 vbp = mode->vtotal - mode->vsync_end;
	const u32 te_usec = 373U;
	u32 intr_en, vrefresh, frame_us, te_wait, te_pol, i;
	int ret;

	dc9x00_set_dpu_clocks(dc);

	/* Prime BE CSR path and de-isolate BE0 clock domain during setup. */
	for (i = 0; i < 30; i++)
		readl(dc->regs + DC9X00_BE_PANEL_OUT_MUX);

	writel(0, dc->regs + DC9X00_BE_CLK_ISO);
	writel(0, dc->regs + DC9X00_FE_BANK_SEL);
	writel(0, dc->regs + DC9X00_BE_BANK_SEL);
	if (dc->has_fe1) {
		writel(0, dc->regs + DC9X00_FE1_OFFSET + DC9X00_FE_BANK_SEL);
		writel(0x0f0f0f0fU, dc->regs + DC9X00_FE1_OFFSET + DC9X00_FE_QOS_CFG);
	}

	/*
	 * Enable DISP0 output block first (matches display_set_mode):
	 * writes to 0xb6008..0xb606c are ignored while DISP0_OUT_EN is 0, then
	 * release any prior DISP0 hard-reset latch before programming.
	 */
	writel(1, dc->regs + DC9X00_DISP0_OUT_EN);
	writel(readl(dc->regs + DC9X00_DISP0_SHADOW_CTRL2) &
	       ~DC9X00_DISP0_HARD_RESET,
	       dc->regs + DC9X00_DISP0_SHADOW_CTRL2);
	dc9x00_set_disp0_shadow(dc, false);
	dc9x00_be_hw_init(dc);
	writel(0x0f0f0f0fU, dc->regs + DC9X00_FE_QOS_CFG);
	writel(0x0f0f0f0fU, dc->regs + DC9X00_BE_QOS_VALUE);
	writel(0x40U, dc->regs + DC9X00_DISP0_QOS_TH0);
	writel(0x80U, dc->regs + DC9X00_DISP0_QOS_TH1);
	writel(0x20U, dc->regs + DC9X00_DISP0_URGENT_TH0);
	writel(0x40U, dc->regs + DC9X00_DISP0_URGENT_TH1);

	writel(mode->hdisplay, dc->regs + DC9X00_BE_PANEL_H);
	writel(mode->vdisplay, dc->regs + DC9X00_BE_PANEL_V);

	ret = dc9x00_config_dsc0(dc, mode);
	if (ret)
		dev_warn(dc->dev, "DSC0 config failed: %d\n", ret);

	writel(0, dc->regs + DC9X00_DISP0_BUS_FMT);
	writel(0xb, dc->regs + DC9X00_DISP0_OUT_FMT);
	writel(5, dc->regs + DC9X00_DISP0_BPC);
	writel((mode->flags & DRM_MODE_FLAG_NHSYNC) ? 1U : 0U,
	       dc->regs + DC9X00_DISP0_HPOL);
	writel(hfp, dc->regs + DC9X00_DISP0_HFP);
	writel(mode->hdisplay, dc->regs + DC9X00_DISP0_HACTIVE);
	writel(hbp, dc->regs + DC9X00_DISP0_HBP);
	writel(hsw, dc->regs + DC9X00_DISP0_HSW);
	writel((mode->flags & DRM_MODE_FLAG_NVSYNC) ? 1U : 0U,
	       dc->regs + DC9X00_DISP0_VPOL);
	writel(vfp, dc->regs + DC9X00_DISP0_VFP);
	writel(mode->vdisplay, dc->regs + DC9X00_DISP0_VACTIVE);
	writel(vbp, dc->regs + DC9X00_DISP0_VBP);
	writel(vsw, dc->regs + DC9X00_DISP0_VSW);
	writel(readl(dc->regs + DC9X00_DISP0_PANEL_CFG) |
	       DC9X00_DISP0_PANEL_CFG_TE_EN,
	       dc->regs + DC9X00_DISP0_PANEL_CFG);

	/* Configure command-mode external TE wait window (vs_drm display_set_mode). */
	vrefresh = drm_mode_vrefresh(mode) ? : 120;
	frame_us = 1000000U / vrefresh;
	te_wait = (frame_us > te_usec && mode->vdisplay) ?
		  ((frame_us - te_usec) * 99U) / mode->vdisplay : 0;
	te_pol = readl(dc->regs + DC9X00_DISP0_TE_POL) &
		 ~DC9X00_DISP0_TE_POL_MASK;
	writel(te_pol, dc->regs + DC9X00_DISP0_TE_POL);
	writel(0, dc->regs + DC9X00_DISP0_TE_MODE);
	writel(((u32)mode->vdisplay << 16) | (te_wait & 0xffffU),
	       dc->regs + DC9X00_DISP0_TE_WINDOW);
	writel(0, dc->regs + DC9X00_DISP0_TE_OPT);

	/* Blender 0 size (FE blender + DISP0 input size). */
	writel(mode->hdisplay, dc->regs + DC9X00_BE_BLD0_W);
	writel(mode->vdisplay, dc->regs + DC9X00_BE_BLD0_H);
	writel(mode->hdisplay, dc->regs + DC9X00_DISP0_BLD_W);
	writel(mode->vdisplay, dc->regs + DC9X00_DISP0_BLD_H);
	dev_info(dc->dev, "DC9x00 cold bld readback be_w=0x%x disp_w=0x%x dsc0=0x%08x/0x%08x\n",
		 readl(dc->regs + DC9X00_BE_BLD0_W),
		 readl(dc->regs + DC9X00_DISP0_BLD_W),
		 readl(dc->regs + DC9X00_DSC0_CTRL0),
		 readl(dc->regs + DC9X00_DSC0_CTRL1));

	if (test_pattern) {
		writel(0, dc->regs + DC9X00_DISP0_PAT_EN);
		writel(1U, dc->regs + DC9X00_DISP0_PRE_PAT_CTRL);
		writel(2U, dc->regs + DC9X00_DISP0_PRE_PAT_MODE);
		writel(mode->hdisplay / 8U,
		       dc->regs + DC9X00_DISP0_PRE_PAT_BAR_W);
		dc9x00_set_disp0_shadow(dc, true);
	} else {
		writel(0, dc->regs + DC9X00_DISP0_PRE_PAT_CTRL);
		writel(0, dc->regs + DC9X00_DISP0_PAT_EN);
		writel(DC9X00_FE_INTR_EN_ALL, dc->regs + DC9X00_FE_INTR_EN0);
		if (dc->has_fe1)
			writel(DC9X00_FE_INTR_EN_ALL,
			       dc->regs + DC9X00_FE1_OFFSET + DC9X00_FE_INTR_EN0);
	}

	writel(DC9X00_BE_STS0_CLEAR_MASK, dc->regs + DC9X00_BE_INTR_STS0);
	intr_en = readl(dc->regs + DC9X00_BE_INTR_EN0) | DC9X00_BE_EN0_COLD;
	writel(intr_en, dc->regs + DC9X00_BE_INTR_EN0);
	dc->irqs_on = true;
	dev_info(dc->dev, "DC9x00 cold BE0/DSC0 enabled (%ux%u intr_en=0x%08x)\n",
		 mode->hdisplay, mode->vdisplay, intr_en);
}

static void dc9x00_flip_timeout(struct work_struct *work)
{
	struct malibu_dc9x00 *dc = container_of(to_delayed_work(work),
						struct malibu_dc9x00,
						flip_timeout);
	unsigned long flags;

	spin_lock_irqsave(&dc->lock, flags);
	if (dc->flip_pending) {
		u32 b0_y, b0_roi, b0_ctrl, b0_cfg, b0_bld, b0_dbld;
		u32 b1_y, b1_roi, b1_ctrl, b1_bld, b1_bw, b1_ctrl2;

		writel(0, dc->regs + DC9X00_FE_BANK_SEL);
		writel(0, dc->regs + DC9X00_BE_BANK_SEL);
		b0_y = readl(dc->regs + DC9X00_LAYER_Y_ADDR_LO);
		b0_roi = readl(dc->regs + DC9X00_LAYER_EXT_FB_END);
		b0_ctrl = readl(dc->regs + DC9X00_LAYER_CTRL);
		b0_cfg = readl(dc->regs + DC9X00_BE_LAYER0_CFG0);
		b0_bld = readl(dc->regs + DC9X00_BE_BLD0_W);
		b0_dbld = readl(dc->regs + DC9X00_DISP0_BLD_W);

		writel(1, dc->regs + DC9X00_FE_BANK_SEL);
		writel(1, dc->regs + DC9X00_BE_BANK_SEL);
		b1_y = readl(dc->regs + DC9X00_LAYER_Y_ADDR_LO);
		b1_roi = readl(dc->regs + DC9X00_LAYER_EXT_FB_END);
		b1_ctrl = readl(dc->regs + DC9X00_LAYER_CTRL);
		b1_bld = readl(dc->regs + DC9X00_BE_LAYER0_CFG0);
		b1_bw = readl(dc->regs + DC9X00_BE_BLD0_W);
		b1_ctrl2 = readl(dc->regs + DC9X00_DISP0_SHADOW_CTRL2);
		writel(0, dc->regs + DC9X00_BE_BANK_SEL);
		writel(0, dc->regs + DC9X00_FE_BANK_SEL);
		dev_warn_ratelimited(dc->dev,
				     "flip timed out waiting for vblank (sts0=0x%08x sts1=0x%08x fe0=0x%08x dsc=0x%08x/%08x/%08x/%08x dsc_c=%08x/%08x out=0x%08x en=0x%08x disp=%ux%u qos=%x/%x fmt=0x%x sh=%x/%x/%x be_qos=0x%08x mux=0x%08x lmux=%x/%x bld=%08x/%ux%u b0=%08x/%x/%08x/%08x/%x/%x b1=%08x/%x/%08x/%08x/%x/%x irqs=%llu fs=%llu fd=%llu ur=%llu)\n",
				     readl(dc->regs + DC9X00_BE_INTR_STS0),
				     readl(dc->regs + DC9X00_BE_INTR_STS1),
				     readl(dc->regs + DC9X00_FE_INTR_STS0),
				     readl(dc->regs + 0xf9104),
				     readl(dc->regs + 0xf9108),
				     readl(dc->regs + 0xf910c),
				     readl(dc->regs + 0xf9110),
				     readl(dc->regs + DC9X00_DSC0_CTRL0),
				     readl(dc->regs + DC9X00_DSC0_CTRL1),
				     readl(dc->regs + DC9X00_DISP0_OUTPUT_START),
				     readl(dc->regs + DC9X00_DISP0_OUT_EN),
				     readl(dc->regs + DC9X00_DISP0_HACTIVE),
				     readl(dc->regs + DC9X00_DISP0_VACTIVE),
				     readl(dc->regs + DC9X00_DISP0_QOS_TH0),
				     readl(dc->regs + DC9X00_DISP0_QOS_TH1),
				     readl(dc->regs + DC9X00_DISP0_OUT_FMT),
				     readl(dc->regs + DC9X00_DISP0_SHADOW_EN),
				     readl(dc->regs + DC9X00_DISP0_SHADOW_EN2),
				     readl(dc->regs + DC9X00_DISP0_SHADOW_CTRL2),
				     readl(dc->regs + DC9X00_BE_QOS_VALUE),
				     readl(dc->regs + DC9X00_BE_PANEL_OUT_MUX),
				     readl(dc->regs + DC9X00_LAYER0_OUT_MUX),
				     readl(dc->regs + DC9X00_BE_LAYER0_OUT_MUX),
				     b0_cfg, b0_bld, readl(dc->regs + DC9X00_BE_BLD0_H),
				     b0_y, b0_roi, b0_ctrl, b0_cfg, b0_bld, b0_dbld,
				     b1_y, b1_roi, b1_ctrl, b1_bld, b1_bw, b1_ctrl2,
				     dc->frame_irqs, dc->fs_irqs,
				     dc->fd_irqs, dc->ur_irqs);
		dc9x00_complete_flip_locked(dc);
	}
	spin_unlock_irqrestore(&dc->lock, flags);
}

static void dc9x00_restore_boot_fb(struct malibu_dc9x00 *dc)
{
	u32 shadow;

	if (!dc->regs || dc->cold_init)
		return;

	shadow = readl(dc->regs + DC9X00_LAYER_SHADOW_EN0);
	writel(shadow & ~DC9X00_LAYER_SHADOW_EN,
	       dc->regs + DC9X00_LAYER_SHADOW_EN0);
	writel(dc->boot_y_lo, dc->regs + DC9X00_LAYER_Y_ADDR_LO);
	writel(dc->boot_y_hi, dc->regs + DC9X00_LAYER_Y_ADDR_HI);
	writel(dc->boot_stride, dc->regs + DC9X00_LAYER_Y_STRIDE);
	writel(dc->boot_size, dc->regs + DC9X00_LAYER_FB_SIZE);
	writel(dc->boot_ctrl, dc->regs + DC9X00_LAYER_CTRL);
	writel(shadow | DC9X00_LAYER_SHADOW_EN,
	       dc->regs + DC9X00_LAYER_SHADOW_EN0);
	writel(DC9X00_BE_STS0_DISP0_FS, dc->regs + DC9X00_BE_INTR_STS0);
	writel(1, dc->regs + DC9X00_DISP0_SW_SOF_TRIGGER);
}

static void dc9x00_irqs_off(struct malibu_dc9x00 *dc)
{
	if (!dc->irqs_on || !dc->regs)
		return;

	writel(dc->boot_intr_en, dc->regs + DC9X00_BE_INTR_EN0);
	writel(DC9X00_BE_STS0_CLEAR_MASK, dc->regs + DC9X00_BE_INTR_STS0);
	dc->irqs_on = false;
}

static irqreturn_t malibu_dc9x00_frame_start(int irq, void *data)
{
	struct malibu_dc9x00 *dc = data;
	u32 sts;
	unsigned long flags;
	ktime_t now;

	if (!dc->regs || stage == DC9X00_STAGE_SCAFFOLD)
		return IRQ_NONE;

	sts = readl(dc->regs + DC9X00_BE_INTR_STS0);
	if (!sts) {
		if (irq == dc->irq_ur) {
			spin_lock_irqsave(&dc->lock, flags);
			dc->ur_irqs++;
			spin_unlock_irqrestore(&dc->lock, flags);
			dev_info_ratelimited(dc->dev,
					     "DC9x00 ur irq (sts0=0 en0=0x%08x fs=%llu fd=%llu ur=%llu)\n",
					     readl(dc->regs + DC9X00_BE_INTR_EN0),
					     dc->fs_irqs, dc->fd_irqs, dc->ur_irqs);
			writel(DC9X00_BE_STS0_DISP0_UR,
			       dc->regs + DC9X00_BE_INTR_STS0);
			return IRQ_HANDLED;
		}
		return IRQ_NONE;
	}

	writel(sts, dc->regs + DC9X00_BE_INTR_STS0);
	/*
	 * DC9400 erratum in command SW-trigger mode: the underrun timer keeps
	 * re-asserting DISP0_UR while DISP0 is idle between frames. Match stock
	 * vs_drm by gating DC9X00_BE_EN0_DISP0_UR strictly between FS and FD.
	 */
	if (dc->cold_init) {
		if ((sts & DC9X00_BE_STS0_DISP0_FS) &&
		    !(sts & DC9X00_BE_STS0_DISP0_FD)) {
			u32 en = readl(dc->regs + DC9X00_BE_INTR_EN0);

			writel(DC9X00_BE_STS0_DISP0_UR,
			       dc->regs + DC9X00_BE_INTR_STS0);
			writel(en | DC9X00_BE_EN0_DISP0_UR,
			       dc->regs + DC9X00_BE_INTR_EN0);
		}
		if (sts & DC9X00_BE_STS0_DISP0_FD) {
			u32 en = readl(dc->regs + DC9X00_BE_INTR_EN0);

			writel(en & ~DC9X00_BE_EN0_DISP0_UR,
			       dc->regs + DC9X00_BE_INTR_EN0);
			writel(DC9X00_BE_STS0_DISP0_UR,
			       dc->regs + DC9X00_BE_INTR_STS0);
		}
	}
	spin_lock_irqsave(&dc->lock, flags);
	if (sts & DC9X00_BE_STS0_DISP0_FS)
		dc->fs_irqs++;
	if (sts & DC9X00_BE_STS0_DISP0_FD)
		dc->fd_irqs++;
	if (sts & DC9X00_BE_STS0_DISP0_UR) {
		dc->ur_irqs++;
		dev_info_ratelimited(dc->dev,
				     "DC9x00 ur sts0=0x%08x en0=0x%08x fs=%llu fd=%llu ur=%llu\n",
				     sts, readl(dc->regs + DC9X00_BE_INTR_EN0),
				     dc->fs_irqs, dc->fd_irqs, dc->ur_irqs);
	}
	spin_unlock_irqrestore(&dc->lock, flags);

	if (!(sts & (DC9X00_BE_STS0_DISP0_FS | DC9X00_BE_STS0_DISP0_FD |
		     DC9X00_BE_STS0_DISP0_VB)))
		return IRQ_HANDLED;
	if (dc->cold_init && !(sts & DC9X00_BE_STS0_DISP0_FD))
		return IRQ_HANDLED;

	now = ktime_get();
	spin_lock_irqsave(&dc->lock, flags);
	dc->frame_irqs++;
	if (ktime_ms_delta(now, dc->storm_window) > 1000) {
		dc->storm_window = now;
		dc->storm_count = 0;
	} else if (++dc->storm_count > DC9X00_IRQ_STORM_LIMIT) {
		writel(dc->boot_intr_en, dc->regs + DC9X00_BE_INTR_EN0);
		dev_err_ratelimited(dc->dev, "BE0 IRQ storm suppressed\n");
		spin_unlock_irqrestore(&dc->lock, flags);
		return IRQ_HANDLED;
	}
	spin_unlock_irqrestore(&dc->lock, flags);

	if (dc->kms)
		drm_crtc_handle_vblank(&dc->crtc);

	spin_lock_irqsave(&dc->lock, flags);
	if (dc->flip_pending) {
		dc9x00_complete_flip_locked(dc);
		cancel_delayed_work(&dc->flip_timeout);
	}
	spin_unlock_irqrestore(&dc->lock, flags);

	return IRQ_HANDLED;
}

struct dc9x00_fmt_desc {
	u32 fourcc;
	u32 hw_fmt;
	u32 swizzle;
	bool uv_swizzle;
	bool is_yuv;
	bool swap_uv_planes;
};

static const struct dc9x00_fmt_desc dc9x00_fmt_table[] = {
	{ DRM_FORMAT_XRGB8888, DC9X00_FMT_XRGB8888, DC9X00_SWIZZLE_NONE, false, false, false },
	{ DRM_FORMAT_ARGB8888, DC9X00_FMT_ARGB8888, DC9X00_SWIZZLE_NONE, false, false, false },
	{ DRM_FORMAT_XBGR8888, DC9X00_FMT_XRGB8888, DC9X00_SWIZZLE_ABGR, false, false, false },
	{ DRM_FORMAT_ABGR8888, DC9X00_FMT_ARGB8888, DC9X00_SWIZZLE_ABGR, false, false, false },
	{ DRM_FORMAT_RGB565,   DC9X00_FMT_RGB565,   DC9X00_SWIZZLE_NONE, false, false, false },
	{ DRM_FORMAT_NV12,     DC9X00_FMT_NV12,     DC9X00_SWIZZLE_NONE, false, true,  false },
	{ DRM_FORMAT_NV21,     DC9X00_FMT_NV12,     DC9X00_SWIZZLE_NONE, true,  true,  false },
	{ DRM_FORMAT_YUV420,   DC9X00_FMT_YUV420,   DC9X00_SWIZZLE_NONE, false, true,  false },
	{ DRM_FORMAT_YVU420,   DC9X00_FMT_YUV420,   DC9X00_SWIZZLE_NONE, false, true,  true  },
	{ DRM_FORMAT_NV16,     DC9X00_FMT_NV16,     DC9X00_SWIZZLE_NONE, false, true,  false },
};

static const struct dc9x00_fmt_desc *dc9x00_lookup_fmt(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dc9x00_fmt_table); i++) {
		if (dc9x00_fmt_table[i].fourcc == fourcc)
			return &dc9x00_fmt_table[i];
	}
	return NULL;
}

static u32 dc9x00_y2r_cfg(const struct drm_plane_state *state)
{
	u32 cfg;

	switch (state->color_encoding) {
	case DRM_COLOR_YCBCR_BT601:
		cfg = DC9X00_Y2R_BT601;
		break;
	case DRM_COLOR_YCBCR_BT2020:
		cfg = DC9X00_Y2R_BT2020;
		break;
	case DRM_COLOR_YCBCR_BT709:
	default:
		cfg = DC9X00_Y2R_BT709;
		break;
	}

	if (state->color_range == DRM_COLOR_YCBCR_FULL_RANGE)
		cfg |= DC9X00_Y2R_FULL;
	else
		cfg |= DC9X00_Y2R_LIMITED;

	return cfg;
}

static int dc9x00_plane_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct malibu_dc9x00_plane *p = to_dc9x00_plane(plane);
	struct drm_crtc_state *crtc_state;
	struct malibu_dc9x00 *dc = drm_to_dc9x00(plane->dev);
	struct drm_framebuffer *fb = new->fb;
	const struct dc9x00_fmt_desc *fdesc;
	bool is_primary = (plane->type == DRM_PLANE_TYPE_PRIMARY);
	u32 src_x, src_y, src_w, src_h;
	unsigned int i;
	int ret;

	if (!new->crtc || !fb)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	if (!crtc_state)
		return -EINVAL;

	fdesc = dc9x00_lookup_fmt(fb->format->format);
	if (!fdesc || (fdesc->is_yuv && !p->yuv))
		return -EINVAL;

	/* Reject sub-pixel source offsets until fractional phase scaling is wired. */
	if ((new->src_x | new->src_y | new->src_w | new->src_h) & 0xffffU)
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(new, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  !is_primary, true);
	if (ret)
		return ret;

	if (!new->visible)
		return 0;

	src_x = new->src.x1 >> 16;
	src_y = new->src.y1 >> 16;
	src_w = drm_rect_width(&new->src) >> 16;
	src_h = drm_rect_height(&new->src) >> 16;

	/* Hardware minimum source dimensions in vs_drm dc_plane_info are 8x8. */
	if (src_w < 8U || src_h < 8U)
		return -EINVAL;

	if (is_primary && (src_w != dc->width || src_h != dc->height ||
			   src_x != 0U || src_y != 0U))
		return -EINVAL;

	if (fdesc->is_yuv) {
		u8 hsub = fb->format->hsub;
		u8 vsub = fb->format->vsub;

		if ((hsub > 1 && ((src_x & (hsub - 1U)) || (src_w & (hsub - 1U)))) ||
		    (vsub > 1 && ((src_y & (vsub - 1U)) || (src_h & (vsub - 1U)))))
			return -EINVAL;
	}

	for (i = 0; i < fb->format->num_planes; i++) {
		u32 pw = drm_format_info_plane_width(fb->format, fb->width, i);
		u32 min_pitch = drm_format_info_min_pitch(fb->format, i, pw);

		if (fb->pitches[i] < min_pitch)
			return -EINVAL;
	}

	return 0;
}

static void dc9x00_start_disp0_locked(struct malibu_dc9x00 *dc)
{
	if (dc->cold_init && !dc->output_started) {
		u32 mux = readl(dc->regs + DC9X00_BE_PANEL_OUT_MUX);
		unsigned int i;

		for (i = 1; i < 4; i++) {
			u32 shift = i * 4;

			if (((mux >> shift) & 0x7U) == 0U)
				mux = (mux & ~(0x7U << shift)) | ((i + 1U) << shift);
		}
		mux &= ~0x7U;
		writel(mux, dc->regs + DC9X00_BE_PANEL_OUT_MUX);
		writel(DC9X00_BE_STS0_DISP0_FS,
		       dc->regs + DC9X00_BE_INTR_STS0);
		writel(1, dc->regs + DC9X00_DISP0_OUTPUT_START);
		dc->output_started = true;
	}
	writel(1, dc->regs + DC9X00_DISP0_SW_SOF_TRIGGER);
	dc->flip_pending = true;
}

static void dc9x00_disable_layer_locked(struct malibu_dc9x00 *dc, u8 hw_id)
{
	u32 shadow_reg = dc9x00_layer_reg(hw_id, DC9X00_L_SHADOW_EN0);
	u32 ctrl_reg = dc9x00_layer_reg(hw_id, DC9X00_L_CTRL);
	u32 cfg0_reg = dc9x00_be_layer_cfg(hw_id, 0U);
	u32 shadow, ctrl, bld;

	shadow = readl(dc->regs + shadow_reg);
	writel(shadow & ~DC9X00_LAYER_SHADOW_EN, dc->regs + shadow_reg);

	ctrl = readl(dc->regs + ctrl_reg) &
	       (DC9X00_LAYER_CTRL_PRESERVE & ~DC9X00_LAYER_CTRL_Y2R_EN);
	writel(ctrl, dc->regs + ctrl_reg);
	writel(0U, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_Y2R));
	writel(0U, dc->regs + dc9x00_layer_out_mux(hw_id));
	writel(0U, dc->regs + dc9x00_be_layer_out_mux(hw_id));

	bld = readl(dc->regs + cfg0_reg);
	writel(bld & ~DC9X00_BE_LAYER0_CFG0_BLEND_EN, dc->regs + cfg0_reg);

	writel(shadow | DC9X00_LAYER_SHADOW_EN, dc->regs + shadow_reg);
}

static void dc9x00_plane_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct malibu_dc9x00_plane *p = to_dc9x00_plane(plane);
	struct malibu_dc9x00 *dc = drm_to_dc9x00(plane->dev);
	struct drm_framebuffer *fb = new->fb;
	const struct dc9x00_fmt_desc *fdesc;
	dma_addr_t y_addr, u_addr = 0, v_addr = 0;
	u32 u_stride = 0, v_stride = 0;
	u32 src_w, src_h, dst_w, dst_h, dst_pos, dst_size;
	u32 ctrl, shadow;
	u8 hw_id = p->hw_id;
	unsigned long flags;

	if (!fb || !new->visible)
		return;

	fdesc = dc9x00_lookup_fmt(fb->format->format);
	if (!fdesc)
		return;

	if (dc->cold_init && !dc->display_enabled) {
		struct drm_crtc_state *crtc_state = new->crtc ?
			drm_atomic_get_new_crtc_state(state, new->crtc) : NULL;
		const struct drm_display_mode *mode =
			(crtc_state && crtc_state->adjusted_mode.hdisplay) ?
			&crtc_state->adjusted_mode : &dc->mode;

		dc9x00_cold_enable_display(dc, mode);
		dc->display_enabled = true;
	}

	y_addr = drm_fb_dma_get_gem_addr(fb, new, 0);
	if (fb->format->num_planes >= 2) {
		unsigned int u_idx = fdesc->swap_uv_planes ? 2U : 1U;

		u_addr = drm_fb_dma_get_gem_addr(fb, new, u_idx);
		u_stride = fb->pitches[u_idx];
	}
	if (fb->format->num_planes >= 3) {
		unsigned int v_idx = fdesc->swap_uv_planes ? 1U : 2U;

		v_addr = drm_fb_dma_get_gem_addr(fb, new, v_idx);
		v_stride = fb->pitches[v_idx];
	}

	src_w = drm_rect_width(&new->src) >> 16;
	src_h = drm_rect_height(&new->src) >> 16;
	dst_w = drm_rect_width(&new->dst);
	dst_h = drm_rect_height(&new->dst);
	dst_pos = (((u32)new->dst.y1 & 0xffffU) << 16) |
		  ((u32)new->dst.x1 & 0xffffU);
	dst_size = (dst_h << 16) | dst_w;

	spin_lock_irqsave(&dc->lock, flags);
	/* Gate per-layer shadow updates during register programming. */
	shadow = readl(dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_SHADOW_EN0));
	writel(shadow & ~DC9X00_LAYER_SHADOW_EN,
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_SHADOW_EN0));

	if (dc->cold_init && test_pattern) {
		/*
		 * Keep test_pattern=1 strictly BE0-only: leave Layer DMA
		 * disabled and do not program FE addresses, strides, or muxes.
		 */
		dc9x00_set_disp0_shadow(dc, false);
		ctrl = readl(dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_CTRL)) &
		       (DC9X00_LAYER_CTRL_PRESERVE & ~DC9X00_LAYER_CTRL_Y2R_EN);
		writel(ctrl, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_CTRL));
		writel(shadow | DC9X00_LAYER_SHADOW_EN,
		       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_SHADOW_EN0));
		dc->planes_dirty = true;
		spin_unlock_irqrestore(&dc->lock, flags);
		return;
	}

	if (dc->cold_init)
		dc9x00_set_disp0_shadow(dc, false);

	if ((dc->cold_init || hw_id != 0U) && !p->init_done) {
		u32 off;

		writel(0U, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_SCL_SRAM_SIZE_KB));
		writel(0U, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_ROI_MODE));
		writel(p->dma_sram,
		       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_DMA_SRAM_SIZE_KB));
		writel(0x0f0f0f0fU,
		       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_QOS_CFG));
		for (off = DC9X00_L_EXT_FB_BASE; off <= DC9X00_L_EXT_FB_END; off += 4)
			writel(0U, dc->regs + dc9x00_layer_reg(hw_id, off));
		if (dc->cold_init && hw_id == 0U && !dc->output_started) {
			writel(dc->width, dc->regs + DC9X00_BE_BLD0_W);
			writel(dc->height, dc->regs + DC9X00_BE_BLD0_H);
			writel(dc->width, dc->regs + DC9X00_DISP0_BLD_W);
			writel(dc->height, dc->regs + DC9X00_DISP0_BLD_H);
		}
		p->init_done = true;
	}

	if (dc->cold_init || hw_id != 0U) {
		u32 bld0 = readl(dc->regs + dc9x00_be_layer_cfg(hw_id, 0U));
		u32 alpha10 = (u32)(new->alpha >> 6) & 0x3ffU;
		bool need_blend = (alpha10 < 0x3ffU) ||
				  (fb->format->has_alpha &&
				   new->pixel_blend_mode != DRM_MODE_BLEND_PIXEL_NONE);

		if (!need_blend) {
			writel(bld0 & ~DC9X00_BE_LAYER0_CFG0_BLEND_EN,
			       dc->regs + dc9x00_be_layer_cfg(hw_id, 0U));
		} else {
			writel(alpha10, dc->regs + dc9x00_be_layer_cfg(hw_id, 0x04U));
			writel(((bld0 & 0xf7fedffeU) &
				DC9X00_BE_LAYER0_CFG0_PRESERVE) |
			       DC9X00_BE_LAYER0_CFG0_PREMULTI,
			       dc->regs + dc9x00_be_layer_cfg(hw_id, 0U));
			writel(alpha10, dc->regs + dc9x00_be_layer_cfg(hw_id, 0x0cU));
			writel(alpha10, dc->regs + dc9x00_be_layer_cfg(hw_id, 0x10U));
		}
	}

	/* Stock plane_fe0_info[0]+0x6d sets 127 (0x7f) outstanding RDMA reqs. */
	writel(127U, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_RDMA_SID));
	writel(lower_32_bits(y_addr),
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_Y_ADDR_LO));
	writel(upper_32_bits(y_addr),
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_Y_ADDR_HI));
	writel(lower_32_bits(u_addr),
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_U_ADDR_LO));
	writel(upper_32_bits(u_addr),
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_U_ADDR_HI));
	writel(lower_32_bits(v_addr),
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_V_ADDR_LO));
	writel(upper_32_bits(v_addr),
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_V_ADDR_HI));
	writel(fb->pitches[0],
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_Y_STRIDE));
	writel(u_stride, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_U_STRIDE));
	writel(v_stride, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_V_STRIDE));
	writel((src_h << 16) | src_w,
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_FB_SIZE));
	writel(dst_pos, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_DST_POS));
	writel(dst_size, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_DST_SIZE));
	writel(fdesc->is_yuv ? dc9x00_y2r_cfg(new) : 0U,
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_Y2R));

	/*
	 * Non-shadow display routing (0xd7000 + hw_id * 0x1000) and shadow
	 * zpos (0xe7000 + hw_id * 0x1000).
	 */
	writel(0U, dc->regs + dc9x00_layer_out_mux(hw_id));
	writel(new->normalized_zpos & 0xfU,
	       dc->regs + dc9x00_be_layer_out_mux(hw_id));

	ctrl = readl(dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_CTRL)) &
	       (DC9X00_LAYER_CTRL_PRESERVE & ~DC9X00_LAYER_CTRL_Y2R_EN);
	ctrl |= DC9X00_LAYER_CTRL_EN |
		(fdesc->swizzle << DC9X00_LAYER_CTRL_SWIZZLE_SHIFT) |
		(fdesc->hw_fmt << DC9X00_LAYER_CTRL_FMT_SHIFT);
	if (fdesc->is_yuv)
		ctrl |= DC9X00_LAYER_CTRL_Y2R_EN;
	if (fdesc->uv_swizzle)
		ctrl |= DC9X00_LAYER_CTRL_UV_SWIZZLE;
	writel(ctrl, dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_CTRL));
	writel(shadow | DC9X00_LAYER_SHADOW_EN,
	       dc->regs + dc9x00_layer_reg(hw_id, DC9X00_L_SHADOW_EN0));

	dc->planes_dirty = true;
	spin_unlock_irqrestore(&dc->lock, flags);
}

static void dc9x00_wait_be_idle(struct malibu_dc9x00 *dc)
{
	u32 val;
	int ret;

	if (!dc->gpcsr)
		return;

	writel(DC9X00_GPCSR_BE_IDLE_REQ_VAL,
	       dc->gpcsr + DC9X00_GPCSR_BE_IDLE_REQ);
	ret = readl_poll_timeout(dc->gpcsr + DC9X00_GPCSR_BE_IDLE_STS, val,
				 !(val & DC9X00_GPCSR_BE_BUSY_BIT),
				 50, 100000);
	if (ret) {
		dev_warn(dc->dev, "DC9x00 BE idle timeout (gpcsr_1084=0x%08x), pulsing BE_SW_RST\n",
			 val);
		writel(1, dc->regs + DC9X00_BE_SW_RST);
		readl_poll_timeout(dc->regs + DC9X00_BE_INTR_STS1, val,
				   val & DC9X00_BE_SW_RST_DONE, 50, 20000);
	}
}

static void dc9x00_wait_idle(struct malibu_dc9x00 *dc)
{
	unsigned int i;
	bool fe0_reset = false, fe1_reset = false;
	u32 val;
	int ret;

	for (i = 0; i < dc->num_planes; i++) {
		u8 hw_id = dc->planes[i].hw_id;
		u32 sts0 = dc9x00_layer_reg(hw_id, DC9X00_L_IDLE_STS0);
		u32 sts1 = dc9x00_layer_reg(hw_id, DC9X00_L_IDLE_STS1);
		bool is_fe1 = (hw_id >= 8U);

		if ((is_fe1 && fe1_reset) || (!is_fe1 && fe0_reset))
			continue;

		ret = readl_poll_timeout(dc->regs + sts0, val,
					 (val | readl(dc->regs + sts1)) == 0 ||
					 (val & DC9X00_LAYER_IDLE_MASK) == DC9X00_LAYER_IDLE_DONE,
					 100, 50000);
		if (ret) {
			u32 fe_off = is_fe1 ? DC9X00_FE1_OFFSET : 0U;

			dev_warn(dc->dev, "DC9x00 %s layer%u idle timeout (sts0=0x%08x), pulsing FE_SW_RST\n",
				 is_fe1 ? "FE1" : "FE0", hw_id, val);
			writel(1, dc->regs + fe_off + DC9X00_FE_SW_RST);
			readl_poll_timeout(dc->regs + fe_off + DC9X00_FE_INTR_STS0, val,
					   val & DC9X00_FE_SW_RST_DONE, 50, 20000);
			if (is_fe1)
				fe1_reset = true;
			else
				fe0_reset = true;
		}
	}
}

static void dc9x00_plane_atomic_disable(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct malibu_dc9x00_plane *p = to_dc9x00_plane(plane);
	struct malibu_dc9x00 *dc = drm_to_dc9x00(plane->dev);
	unsigned long flags;

	spin_lock_irqsave(&dc->lock, flags);
	if (dc->cold_init) {
		if (!dc->display_enabled) {
			spin_unlock_irqrestore(&dc->lock, flags);
			return;
		}
		dc9x00_disable_layer_locked(dc, p->hw_id);
		if (plane->type == DRM_PLANE_TYPE_PRIMARY && dc->output_started) {
			writel(0, dc->regs + DC9X00_DISP0_OUTPUT_START);
			writel(0, dc->regs + DC9X00_DISP0_SW_SOF_TRIGGER);
			dc->output_started = false;
		} else {
			dc->planes_dirty = true;
		}
	} else if (plane->type == DRM_PLANE_TYPE_PRIMARY) {
		dc9x00_restore_boot_fb(dc);
	} else {
		dc9x00_disable_layer_locked(dc, p->hw_id);
		dc->planes_dirty = true;
	}
	spin_unlock_irqrestore(&dc->lock, flags);
}

static const struct drm_plane_helper_funcs dc9x00_plane_helper_funcs = {
	.atomic_check = dc9x00_plane_atomic_check,
	.atomic_update = dc9x00_plane_atomic_update,
	.atomic_disable = dc9x00_plane_atomic_disable,
};

static const struct drm_plane_funcs dc9x00_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const u32 dc9x00_rgb_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
};

static const u32 dc9x00_yuv_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_YUV420,
	DRM_FORMAT_YVU420,
	DRM_FORMAT_NV16,
};

static int dc9x00_crtc_atomic_check(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct drm_crtc_state *new = drm_atomic_get_new_crtc_state(state, crtc);

	if (!new->active)
		return 0;

	return drm_atomic_helper_check_crtc_primary_plane(new);
}

static void dc9x00_crtc_atomic_flush(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct malibu_dc9x00 *dc = drm_to_dc9x00(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	crtc->state->event = NULL;

	spin_lock_irqsave(&dc->lock, flags);
	if (crtc->state->active && (dc->planes_dirty || event)) {
		if (dc->cold_init) {
			dc9x00_set_disp0_shadow(dc, true);
			if (!dc->output_started) {
				dev_info(dc->dev,
					 "DC9x00 pre-start ctrl=0x%08x be_cfg0=0x%08x dsc0=0x%08x/0x%08x sh=%x/%x/%x mux=0x%x\n",
					 readl(dc->regs + DC9X00_LAYER_CTRL),
					 readl(dc->regs + DC9X00_BE_LAYER0_CFG0),
					 readl(dc->regs + DC9X00_DSC0_CTRL0),
					 readl(dc->regs + DC9X00_DSC0_CTRL1),
					 readl(dc->regs + DC9X00_LAYER_SHADOW_EN0),
					 readl(dc->regs + DC9X00_DISP0_SHADOW_EN),
					 readl(dc->regs + DC9X00_DISP0_SHADOW_CTRL2),
					 readl(dc->regs + DC9X00_BE_PANEL_OUT_MUX));
			}
		}
		writel(DC9X00_BE_STS0_DISP0_FS | DC9X00_BE_STS0_DISP0_FD,
		       dc->regs + DC9X00_BE_INTR_STS0);
		dc9x00_start_disp0_locked(dc);
		dc->planes_dirty = false;
	}

	if (!event) {
		spin_unlock_irqrestore(&dc->lock, flags);
		return;
	}

	if (crtc->state->active && dc->flip_pending &&
	    !drm_crtc_vblank_get(crtc)) {
		WARN_ON(dc->event);
		dc->event = event;
		mod_delayed_work(system_dfl_wq, &dc->flip_timeout,
				 msecs_to_jiffies(DC9X00_FLIP_TIMEOUT_MS));
	} else {
		spin_lock(&crtc->dev->event_lock);
		drm_crtc_send_vblank_event(crtc, event);
		spin_unlock(&crtc->dev->event_lock);
	}
	spin_unlock_irqrestore(&dc->lock, flags);
}

static void dc9x00_crtc_atomic_enable(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	/*
	 * Defer cold DISP0 configuration to plane atomic_update so downstream
	 * DSI2H/CD-PHY bridges and pixel clocks are active before DISP0_OUT_EN.
	 */
	drm_crtc_vblank_on(crtc);
}

static void dc9x00_quiesce_disp0(struct malibu_dc9x00 *dc)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(35);
	unsigned long flags;
	bool wait_fd;
	u64 start_fd;
	u32 ctrl2;
	unsigned int i;

	if (!dc->cold_init || !dc->display_enabled)
		return;

	spin_lock_irqsave(&dc->lock, flags);
	wait_fd = dc->output_started || dc->flip_pending ||
		  dc->fs_irqs != dc->fd_irqs;
	if (dc->flip_pending)
		dc9x00_complete_flip_locked(dc);
	start_fd = READ_ONCE(dc->fd_irqs);

	/* Disable all active FE0/FE1 layers before stopping DISP0. */
	for (i = 0; i < dc->num_planes; i++) {
		dc9x00_disable_layer_locked(dc, dc->planes[i].hw_id);
		dc->planes[i].init_done = false;
	}
	dc->planes_dirty = false;
	if (test_pattern) {
		writel(0, dc->regs + DC9X00_DISP0_PRE_PAT_CTRL);
		writel(0, dc->regs + DC9X00_DISP0_PAT_EN);
	}

	dc9x00_set_disp0_shadow(dc, false);
	if (dc->output_started) {
		writel(0, dc->regs + DC9X00_DISP0_OUTPUT_START);
		writel(0, dc->regs + DC9X00_DISP0_SW_SOF_TRIGGER);
		dc->output_started = false;
	}
	dc9x00_set_disp0_shadow(dc, true);
	dc->display_enabled = false;
	spin_unlock_irqrestore(&dc->lock, flags);
	cancel_delayed_work_sync(&dc->flip_timeout);

	while (wait_fd && time_before(jiffies, deadline)) {
		if (READ_ONCE(dc->fd_irqs) != start_fd ||
		    (readl(dc->regs + DC9X00_BE_INTR_STS0) &
		     DC9X00_BE_STS0_DISP0_FD))
			break;
		usleep_range(500, 1000);
	}
	dev_info(dc->dev, "DC9x00 quiesce_disp0 post-fd wait (fd=%llu sts0=0x%08x)\n",
		 READ_ONCE(dc->fd_irqs),
		 readl(dc->regs + DC9X00_BE_INTR_STS0));
	dc9x00_wait_idle(dc);
	dc9x00_wait_be_idle(dc);

	spin_lock_irqsave(&dc->lock, flags);
	dc9x00_set_disp0_shadow(dc, false);
	writel(readl(dc->regs + DC9X00_BE_PANEL_OUT_MUX) & ~0x7U,
	       dc->regs + DC9X00_BE_PANEL_OUT_MUX);
	writel(readl(dc->regs + DC9X00_DISP0_PANEL_CFG) &
	       ~DC9X00_DISP0_PANEL_CFG_TE_EN,
	       dc->regs + DC9X00_DISP0_PANEL_CFG);
	/* Match vs_dc_disable: assert DISP0 hard reset without clearing DISP0_OUT_EN. */
	ctrl2 = readl(dc->regs + DC9X00_DISP0_SHADOW_CTRL2);
	writel(ctrl2 | DC9X00_DISP0_HARD_RESET,
	       dc->regs + DC9X00_DISP0_SHADOW_CTRL2);
	writel(0, dc->regs + DC9X00_BE_INTR_EN0);
	writel(0, dc->regs + DC9X00_FE_INTR_EN0);
	writel(DC9X00_BE_STS0_CLEAR_MASK,
	       dc->regs + DC9X00_BE_INTR_STS0);
	writel(DC9X00_FE_INTR_EN_ALL,
	       dc->regs + DC9X00_FE_INTR_STS0);
	if (dc->has_fe1) {
		writel(0, dc->regs + DC9X00_FE1_OFFSET + DC9X00_FE_INTR_EN0);
		writel(DC9X00_FE_INTR_EN_ALL,
		       dc->regs + DC9X00_FE1_OFFSET + DC9X00_FE_INTR_STS0);
	}
	dc->irqs_on = false;
	spin_unlock_irqrestore(&dc->lock, flags);
}

static void dc9x00_crtc_atomic_disable(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct malibu_dc9x00 *dc = drm_to_dc9x00(crtc->dev);
	unsigned long flags;

	dev_info(dc->dev, "DC9x00 crtc_atomic_disable enter (cold=%d out=%d fs=%llu fd=%llu)\n",
		 dc->cold_init, dc->output_started, dc->fs_irqs, dc->fd_irqs);

	if (dc->cold_init) {
		dc9x00_quiesce_disp0(dc);
	} else {
		spin_lock_irqsave(&dc->lock, flags);
		if (dc->flip_pending)
			dc9x00_complete_flip_locked(dc);
		dc9x00_restore_boot_fb(dc);
		spin_unlock_irqrestore(&dc->lock, flags);
		cancel_delayed_work_sync(&dc->flip_timeout);
	}

	drm_crtc_vblank_off(crtc);
	dev_info(dc->dev, "DC9x00 crtc_atomic_disable exit\n");

	spin_lock_irq(&crtc->dev->event_lock);
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static int dc9x00_enable_vblank(struct drm_crtc *crtc)
{
	return 0;
}

static void dc9x00_disable_vblank(struct drm_crtc *crtc)
{
}

static const struct drm_crtc_helper_funcs dc9x00_crtc_helper_funcs = {
	.atomic_check = dc9x00_crtc_atomic_check,
	.atomic_flush = dc9x00_crtc_atomic_flush,
	.atomic_enable = dc9x00_crtc_atomic_enable,
	.atomic_disable = dc9x00_crtc_atomic_disable,
};

static const struct drm_crtc_funcs dc9x00_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = dc9x00_enable_vblank,
	.disable_vblank = dc9x00_disable_vblank,
};

static int dc9x00_connector_get_modes(struct drm_connector *connector)
{
	struct malibu_dc9x00 *dc = drm_to_dc9x00(connector->dev);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &dc->mode);
	if (!mode)
		return 0;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = dc->mode.width_mm;
	connector->display_info.height_mm = dc->mode.height_mm;

	return 1;
}

static const struct drm_connector_helper_funcs dc9x00_connector_helper_funcs = {
	.get_modes = dc9x00_connector_get_modes,
};

static const struct drm_connector_funcs dc9x00_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_encoder_funcs dc9x00_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static const struct drm_mode_config_funcs dc9x00_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static void dc9x00_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;
	struct malibu_dc9x00 *dc = drm_to_dc9x00(drm);
	struct drm_crtc_state *old_crtc_state, *new_crtc_state;
	struct drm_crtc *crtc;
	unsigned int i;

	/*
	 * Stop cold DISP0 scanout before bridge->atomic_post_disable runs so
	 * DSI2H IPI/CORE are idle before PHY/clocks power down.
	 */
	for_each_oldnew_crtc_in_state(state, crtc, old_crtc_state, new_crtc_state, i) {
		if (dc->cold_init && old_crtc_state->active &&
		    drm_atomic_crtc_needs_modeset(new_crtc_state))
			dc9x00_quiesce_disp0(dc);
	}

	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	drm_atomic_helper_commit_planes(drm, state, DRM_PLANE_COMMIT_ACTIVE_ONLY);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs dc9x00_mode_config_helpers = {
	.atomic_commit_tail = dc9x00_commit_tail,
};

DEFINE_DRM_GEM_DMA_FOPS(dc9x00_fops);

static const struct drm_driver dc9x00_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC |
			   DRIVER_SYNCOBJ | DRIVER_SYNCOBJ_TIMELINE,
	.fops = &dc9x00_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "malibu-dc9x00",
	.desc = "Google Malibu DC9x00 (flip only)",
	.major = 0,
	.minor = 1,
};

struct dc9x00_plane_hw_cfg {
	u8 hw_id;
	u8 dma_sram;
	bool yuv;
};

/*
 * FE0 and FE1 each provide a 512 KiB DMA line-buffer SRAM pool (`vs_drm`
 * vs_dpu_sram_pools_init). Allocate 256+128+64+64 = 512 KiB per FE while
 * fabdisp DVFS stays fixed, exposing YUV+Y2R on Layers 0/1/8/9.
 */
static const struct dc9x00_plane_hw_cfg dc9x00_plane_cfgs[DC9X00_MAX_PLANES] = {
	{ .hw_id = 0,  .dma_sram = 3, .yuv = true  }, /* FE0 primary */
	{ .hw_id = 1,  .dma_sram = 1, .yuv = true  }, /* FE0 overlay + YUV */
	{ .hw_id = 2,  .dma_sram = 0, .yuv = false }, /* FE0 overlay RGB */
	{ .hw_id = 3,  .dma_sram = 0, .yuv = false }, /* FE0 overlay RGB */
	{ .hw_id = 8,  .dma_sram = 3, .yuv = true  }, /* FE1 overlay + YUV */
	{ .hw_id = 9,  .dma_sram = 1, .yuv = true  }, /* FE1 overlay + YUV */
	{ .hw_id = 10, .dma_sram = 0, .yuv = false }, /* FE1 overlay RGB */
	{ .hw_id = 11, .dma_sram = 0, .yuv = false }, /* FE1 overlay RGB */
};

static int dc9x00_kms_init(struct malibu_dc9x00 *dc)
{
	struct drm_device *drm = &dc->drm;
	struct drm_bridge *bridge;
	unsigned int i;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 1;
	drm->mode_config.max_width = dc->width;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_height = dc->height;
	drm->mode_config.preferred_depth = 24;
	drm->mode_config.funcs = &dc9x00_mode_config_funcs;
	drm->mode_config.helper_private = &dc9x00_mode_config_helpers;

	dc->has_fe1 = !!dc->clk_fe1;
	dc->num_planes = dc->has_fe1 ? DC9X00_MAX_PLANES : 4U;

	for (i = 0; i < dc->num_planes; i++) {
		struct malibu_dc9x00_plane *p = &dc->planes[i];
		enum drm_plane_type ptype = (i == 0) ?
			DRM_PLANE_TYPE_PRIMARY : DRM_PLANE_TYPE_OVERLAY;
		const u32 *fmts = dc9x00_plane_cfgs[i].yuv ?
			dc9x00_yuv_formats : dc9x00_rgb_formats;
		size_t n_fmts = dc9x00_plane_cfgs[i].yuv ?
			ARRAY_SIZE(dc9x00_yuv_formats) :
			ARRAY_SIZE(dc9x00_rgb_formats);

		p->hw_id = dc9x00_plane_cfgs[i].hw_id;
		p->dma_sram = dc9x00_plane_cfgs[i].dma_sram;
		p->yuv = dc9x00_plane_cfgs[i].yuv;

		ret = drm_universal_plane_init(drm, &p->base, 1,
					       &dc9x00_plane_funcs, fmts, n_fmts,
					       NULL, ptype, NULL);
		if (ret)
			return ret;
		drm_plane_helper_add(&p->base, &dc9x00_plane_helper_funcs);

		ret = drm_plane_create_blend_mode_property(&p->base,
							   BIT(DRM_MODE_BLEND_PIXEL_NONE) |
							   BIT(DRM_MODE_BLEND_PREMULTI));
		if (ret)
			return ret;

		ret = drm_plane_create_alpha_property(&p->base);
		if (ret)
			return ret;

		ret = drm_plane_create_zpos_property(&p->base, i, 0,
						     dc->num_planes - 1);
		if (ret)
			return ret;

		if (p->yuv) {
			ret = drm_plane_create_color_properties(&p->base,
								BIT(DRM_COLOR_YCBCR_BT601) |
								BIT(DRM_COLOR_YCBCR_BT709) |
								BIT(DRM_COLOR_YCBCR_BT2020),
								BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
								BIT(DRM_COLOR_YCBCR_FULL_RANGE),
								DRM_COLOR_YCBCR_BT709,
								DRM_COLOR_YCBCR_LIMITED_RANGE);
			if (ret)
				return ret;
		}
	}

	ret = drm_crtc_init_with_planes(drm, &dc->crtc, &dc->planes[0].base, NULL,
					&dc9x00_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&dc->crtc, &dc9x00_crtc_helper_funcs);

	ret = drm_encoder_init(drm, &dc->encoder, &dc9x00_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;
	dc->encoder.possible_crtcs = drm_crtc_mask(&dc->crtc);

	/*
	 * Attach downstream DSI2H bridge when enabled in DT; otherwise keep
	 * the self-contained flip-only DSI connector over bootloader scanout.
	 */
	bridge = devm_drm_of_get_bridge(dc->dev, dc->dev->of_node, 0, 0);
	if (IS_ERR(bridge)) {
		if (PTR_ERR(bridge) != -ENODEV)
			return PTR_ERR(bridge);

		ret = drmm_connector_init(drm, &dc->connector,
					  &dc9x00_connector_funcs,
					  DRM_MODE_CONNECTOR_DSI, NULL);
		if (ret)
			return ret;
		drm_connector_helper_add(&dc->connector,
					 &dc9x00_connector_helper_funcs);

		ret = drm_connector_attach_encoder(&dc->connector, &dc->encoder);
		if (ret)
			return ret;
	} else {
		ret = drm_bridge_attach(&dc->encoder, bridge, NULL, 0);
		if (ret)
			return ret;
		dc->has_bridge = true;

		/*
		 * Order device_shutdown() so display tears down the panel
		 * while its DSI bridge, panel, and I2C regulator are still up.
		 */
		drm_for_each_bridge_in_chain(&dc->encoder, b) {
			if (!b->of_node)
				continue;
			if (drm_bridge_is_panel(b)) {
				struct drm_panel *panel = of_drm_find_panel(b->of_node);

				if (!IS_ERR(panel) && panel->dev)
					device_link_add(dc->dev, panel->dev,
							DL_FLAG_AUTOREMOVE_CONSUMER);
			} else {
				struct platform_device *bpdev =
					of_find_device_by_node(b->of_node);

				if (bpdev) {
					device_link_add(dc->dev, &bpdev->dev,
							DL_FLAG_AUTOREMOVE_CONSUMER);
					put_device(&bpdev->dev);
				}
			}
		}
	}

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	return 0;
}

static void malibu_dc9x00_select_default_mode(struct malibu_dc9x00 *dc)
{
	if (of_machine_is_compatible("google,malibu-kodiak"))
		dc->mode = kodiak_panel_mode;
	else
		dc->mode = grizzly_panel_mode;

	if (dc->width && dc->height &&
	    (dc->width != dc->mode.hdisplay || dc->height != dc->mode.vdisplay)) {
		dc->mode.hdisplay = dc->width;
		dc->mode.hsync_start = dc->width + 80;
		dc->mode.hsync_end = dc->width + 104;
		dc->mode.htotal = dc->width + 146;
		dc->mode.vdisplay = dc->height;
		dc->mode.vsync_start = dc->height + 12;
		dc->mode.vsync_end = dc->height + 16;
		dc->mode.vtotal = dc->height + 38;
		dc->mode.clock = dc->mode.htotal * dc->mode.vtotal * 120 / 1000;
	}
}

static int malibu_dc9x00_runtime_resume(struct device *dev)
{
	struct malibu_dc9x00 *dc = dev_get_drvdata(dev);
	unsigned int i;

	if (!dc || !dc->regs || stage == DC9X00_STAGE_SCAFFOLD)
		return 0;

	for (i = 0; i < 30; i++)
		(void)readl(dc->regs + DC9X00_BE_PANEL_OUT_MUX);
	writel(0, dc->regs + DC9X00_BE_CLK_ISO);
	return 0;
}

static int malibu_dc9x00_runtime_suspend(struct device *dev)
{
	struct malibu_dc9x00 *dc = dev_get_drvdata(dev);

	if (!dc || !dc->regs || stage == DC9X00_STAGE_SCAFFOLD)
		return 0;

	dc9x00_irqs_off(dc);
	if (dc->cold_init) {
		dc9x00_wait_be_idle(dc);
		dc9x00_wait_idle(dc);
	}

	writel(0, dc->regs + DC9X00_BE_INTR_EN0);
	writel(0, dc->regs + DC9X00_BE_INTR_EN1);
	writel(0, dc->regs + DC9X00_FE_INTR_EN0);
	writel(DC9X00_BE_STS0_CLEAR_MASK, dc->regs + DC9X00_BE_INTR_STS0);
	writel(DC9X00_BE_STS0_CLEAR_MASK, dc->regs + DC9X00_BE_INTR_STS0_ALT);
	writel(DC9X00_BE_STS1_CLEAR_MASK, dc->regs + DC9X00_BE_INTR_STS1);
	writel(DC9X00_BE_STS1_CLEAR_MASK, dc->regs + DC9X00_BE_INTR_STS1_ALT);
	writel(DC9X00_FE_INTR_EN_ALL, dc->regs + DC9X00_FE_INTR_STS0);
	if (dc->has_fe1) {
		writel(0, dc->regs + DC9X00_FE1_OFFSET + DC9X00_FE_INTR_EN0);
		writel(DC9X00_FE_INTR_EN_ALL,
		       dc->regs + DC9X00_FE1_OFFSET + DC9X00_FE_INTR_STS0);
	}

	writel(DC9X00_BE_CLK_ISO_ALL, dc->regs + DC9X00_BE_CLK_ISO);
	return 0;
}

static int malibu_dc9x00_suspend(struct device *dev)
{
	struct malibu_dc9x00 *dc = dev_get_drvdata(dev);
	int ret;

	if (!dc || !dc->regs || stage == DC9X00_STAGE_SCAFFOLD)
		return 0;

	if (dc->kms) {
		if (!dc->cold_init) {
			dc->cold_init = true;
			dc->display_enabled = true;
			dc->output_started = true;
		}
		ret = drm_mode_config_helper_suspend(&dc->drm);
		if (ret)
			return ret;
	}

	return malibu_dc9x00_runtime_suspend(dev);
}

static int malibu_dc9x00_resume(struct device *dev)
{
	struct malibu_dc9x00 *dc = dev_get_drvdata(dev);
	int ret;

	if (!dc || !dc->regs || stage == DC9X00_STAGE_SCAFFOLD)
		return 0;

	ret = malibu_dc9x00_runtime_resume(dev);
	if (ret)
		return ret;

	dc9x00_set_dpu_clocks(dc);

	if (dc->kms)
		return drm_mode_config_helper_resume(&dc->drm);

	writel(DC9X00_BE_STS0_CLEAR_MASK, dc->regs + DC9X00_BE_INTR_STS0);
	writel(dc->boot_intr_en | DC9X00_BE_EN0_DISP0_VBLANK,
	       dc->regs + DC9X00_BE_INTR_EN0);
	dc->irqs_on = true;
	return 0;
}

static const struct dev_pm_ops malibu_dc9x00_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(malibu_dc9x00_suspend, malibu_dc9x00_resume)
	RUNTIME_PM_OPS(malibu_dc9x00_runtime_suspend,
		       malibu_dc9x00_runtime_resume, NULL)
};

/*
 * In stage=2 KMS, dsi2h0 and dsi0_phy manage MALIBU_CPM_PD_DSI0 (pd[0]) across
 * modesets so DpuDsi0.v can collapse between post_atomic_disable and re-enable.
 */
static unsigned int malibu_dc9x00_pd_start(const struct malibu_dc9x00 *dc)
{
	return (stage == DC9X00_STAGE_KMS && dc->pd_list &&
		dc->pd_list->num_pds > 1) ? 1 : 0;
}

static void malibu_dc9x00_pd_put(void *data)
{
	struct malibu_dc9x00 *dc = data;
	unsigned int start = malibu_dc9x00_pd_start(dc);
	int i;

	if (!dc->pd_list)
		return;
	for (i = (int)dc->num_pds_active - 1; i >= (int)start; i--)
		pm_runtime_put_sync_suspend(dc->pd_list->pd_devs[i]);
	for (i = dc->pd_list->num_pds - 1; i >= 0; i--)
		dev_pm_domain_detach(dc->pd_list->pd_devs[i], true);
	kfree(dc->pd_list->pd_devs);
	kfree(dc->pd_list);
	dc->pd_list = NULL;
	dc->num_pds_active = 0;
}

static void malibu_dc9x00_pm_put(void *data)
{
	struct malibu_dc9x00 *dc = data;

	pm_runtime_put_sync_suspend(dc->dev);
}

static int malibu_dc9x00_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct malibu_dc9x00 *dc;
	struct clk *clk_fe1, *clk_chnl;
	struct resource *res;
	unsigned long irq_flags = 0;
	u32 be_iso;
	int ret;

	dc = devm_drm_dev_alloc(dev, &dc9x00_drm_driver, struct malibu_dc9x00, drm);
	if (IS_ERR(dc))
		return PTR_ERR(dc);

	dc->dev = dev;
	spin_lock_init(&dc->lock);
	INIT_DELAYED_WORK(&dc->flip_timeout, dc9x00_flip_timeout);
	platform_set_drvdata(pdev, dc);

	dc->irq = platform_get_irq_byname(pdev, "frame-start");
	if (dc->irq < 0)
		return dc->irq;

	if (stage == DC9X00_STAGE_SCAFFOLD)
		irq_flags = IRQF_NO_AUTOEN;

	if (stage == DC9X00_STAGE_SCAFFOLD) {
		ret = devm_request_irq(dev, dc->irq, malibu_dc9x00_frame_start,
				       irq_flags, dev_name(dev), dc);
		if (ret)
			return dev_err_probe(dev, ret, "failed to reserve frame-start IRQ\n");

		dev_info(dev, "frame-start IRQ %d reserved and masked\n", dc->irq);
		if (sample_be_csr) {
			ret = malibu_dc9x00_sample_be_csr(pdev, dc->irq);
			if (ret)
				return dev_err_probe(dev, ret, "BE CSR guard failed\n");
		}
		return 0;
	}

	dc->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dc->regs))
		return PTR_ERR(dc->regs);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		dc->gpcsr = devm_ioremap_resource(dev, res);
		if (IS_ERR(dc->gpcsr))
			return PTR_ERR(dc->gpcsr);
	}

	if (!dev->pm_domain) {
		static const struct dev_pm_domain_attach_data pd_data = {
			.pd_flags = PD_FLAG_NO_DEV_LINK,
		};

		ret = dev_pm_domain_attach_list(dev, &pd_data, &dc->pd_list);
		if (ret < 0)
			return ret;
	}

	if (dc->pd_list && dc->pd_list->num_pds) {
		unsigned int i;

		ret = devm_add_action_or_reset(dev, malibu_dc9x00_pd_put, dc);
		if (ret)
			return ret;
		for (i = malibu_dc9x00_pd_start(dc); i < dc->pd_list->num_pds; i++) {
			ret = pm_runtime_resume_and_get(dc->pd_list->pd_devs[i]);
			if (ret < 0)
				return ret;
			dc->num_pds_active = i + 1;
		}
	}

	dc->clk_be = devm_clk_get_optional_enabled(dev, "be");
	if (IS_ERR(dc->clk_be))
		return PTR_ERR(dc->clk_be);

	dc->clk_fe0 = devm_clk_get_optional_enabled(dev, "fe0");
	if (IS_ERR(dc->clk_fe0))
		return PTR_ERR(dc->clk_fe0);

	clk_fe1 = devm_clk_get_optional_enabled(dev, "fe1");
	if (IS_ERR(clk_fe1))
		return PTR_ERR(clk_fe1);
	dc->clk_fe1 = clk_fe1;

	clk_chnl = devm_clk_get_optional_enabled(dev, "chnl");
	if (IS_ERR(clk_chnl))
		return PTR_ERR(clk_chnl);
	dc->clk_chnl = clk_chnl;

	/*
	 * Register pm_put after the DPU clocks so devm LIFO unwind suspends
	 * MMIO registers before gating be/fe0/fe1/chnl clocks on rmmod.
	 */
	if (dev->pm_domain || (dc->pd_list && dc->pd_list->num_pds)) {
		ret = devm_pm_runtime_enable(dev);
		if (ret)
			return ret;
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			return ret;
		ret = devm_add_action_or_reset(dev, malibu_dc9x00_pm_put, dc);
		if (ret)
			return ret;
	}

	be_iso = readl(dc->regs + DC9X00_BE_CLK_ISO);
	if (be_iso)
		writel(0, dc->regs + DC9X00_BE_CLK_ISO);

	dc9x00_set_dpu_clocks(dc);

	dev_info(dev,
		 "DC9x00 pm_runtime + clocks active (pds=%u fe1=%d chnl=%d be_iso=0x%x link_node=%d), reading boot state\n",
		 dc->pd_list ? dc->pd_list->num_pds : (dev->pm_domain ? 1U : 0U),
		 !!clk_fe1, !!clk_chnl, be_iso, (int)link_node);

	dc->boot_y_lo = readl(dc->regs + DC9X00_LAYER_Y_ADDR_LO);
	dc->boot_y_hi = readl(dc->regs + DC9X00_LAYER_Y_ADDR_HI);
	dc->boot_stride = readl(dc->regs + DC9X00_LAYER_Y_STRIDE);
	dc->boot_size = readl(dc->regs + DC9X00_LAYER_FB_SIZE);
	dc->boot_ctrl = readl(dc->regs + DC9X00_LAYER_CTRL);
	dc->boot_intr_en = readl(dc->regs + DC9X00_BE_INTR_EN0);

	dc->width = dc->boot_size & 0xffffU;
	dc->height = dc->boot_size >> 16;
	dc->cold_init = !(dc->boot_ctrl & DC9X00_LAYER_CTRL_EN);
	malibu_dc9x00_select_default_mode(dc);
	if (!dc->width || !dc->height) {
		dc->width = dc->mode.hdisplay;
		dc->height = dc->mode.vdisplay;
	}
	dc->pitch = dc->boot_stride ? dc->boot_stride : dc->width * 4U;

	dev_info(dev, "DC9x00 stage=%d %ux%u pitch=%u y=0x%08x%08x ctrl=0x%08x\n",
		 stage, dc->width, dc->height, dc->pitch,
		 dc->boot_y_hi, dc->boot_y_lo, dc->boot_ctrl);

	ret = devm_request_irq(dev, dc->irq, malibu_dc9x00_frame_start,
			       0, dev_name(dev), dc);
	if (ret)
		return ret;

	dc->irq_fd = platform_get_irq_byname_optional(pdev, "frame-done");
	if (dc->irq_fd > 0) {
		ret = devm_request_irq(dev, dc->irq_fd, malibu_dc9x00_frame_start,
				       0, "dc9x00-fd", dc);
		if (ret)
			return ret;
	}

	dc->irq_ur = platform_get_irq_byname_optional(pdev, "underrun");
	if (dc->irq_ur > 0) {
		ret = devm_request_irq(dev, dc->irq_ur, malibu_dc9x00_frame_start,
				       0, "dc9x00-ur", dc);
		if (ret)
			return ret;
	}

	dc->storm_window = ktime_get();
	writel(DC9X00_BE_STS0_CLEAR_MASK, dc->regs + DC9X00_BE_INTR_STS0);
	writel(dc->boot_intr_en | DC9X00_BE_EN0_DISP0_VBLANK,
	       dc->regs + DC9X00_BE_INTR_EN0);
	dc->irqs_on = true;

	if (stage < DC9X00_STAGE_KMS)
		return 0;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(36));
	if (ret)
		goto err_irqs;

	if (!of_reserved_mem_region_to_resource_byname(dev->of_node,
						       "boot-framebuffer",
						       &dc->boot_fb)) {
		dc->has_boot_fb = true;
		ret = aperture_remove_conflicting_devices(dc->boot_fb.start,
							  resource_size(&dc->boot_fb),
							  dc9x00_drm_driver.name);
		if (ret)
			goto err_irqs;

		ret = devm_aperture_acquire_for_platform_device(pdev, dc->boot_fb.start,
								resource_size(&dc->boot_fb));
		if (ret)
			goto err_irqs;
	}

	ret = dc9x00_kms_init(dc);
	if (ret)
		goto err_irqs;

	dc->kms = true;
	ret = drm_dev_register(&dc->drm, 0);
	if (ret) {
		dc->kms = false;
		goto err_irqs;
	}

	if (fbdev)
		drm_client_setup(&dc->drm, NULL);

	dev_info(dev, "flip-only KMS registered (%ux%u@120)\n",
		 dc->width, dc->height);
	return 0;

err_irqs:
	dc9x00_irqs_off(dc);
	return ret;
}

static void malibu_dc9x00_remove(struct platform_device *pdev)
{
	struct malibu_dc9x00 *dc = platform_get_drvdata(pdev);

	if (dc->kms) {
		dc->going_down = true;
		drm_dev_unplug(&dc->drm);
		drm_atomic_helper_shutdown(&dc->drm);
		cancel_delayed_work_sync(&dc->flip_timeout);
		if (!dc->cold_init)
			dc9x00_restore_boot_fb(dc);
	}
	dc9x00_irqs_off(dc);
	if (stage == DC9X00_STAGE_SCAFFOLD && sample_be_csr)
		pm_runtime_put_sync(&pdev->dev);
}

static void malibu_dc9x00_shutdown(struct platform_device *pdev)
{
	struct malibu_dc9x00 *dc = platform_get_drvdata(pdev);

	if (dc->kms) {
		dc->going_down = true;
		drm_atomic_helper_shutdown(&dc->drm);
		if (!dc->cold_init)
			dc9x00_restore_boot_fb(dc);
	}
	dc9x00_irqs_off(dc);
}

static const struct of_device_id malibu_dc9x00_of_match[] = {
	{ .compatible = "google,malibu-dc9x00" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_dc9x00_of_match);

static struct platform_driver malibu_dc9x00_driver = {
	.probe = malibu_dc9x00_probe,
	.remove = malibu_dc9x00_remove,
	.shutdown = malibu_dc9x00_shutdown,
	.driver = {
		.name = "malibu-dc9x00",
		.of_match_table = malibu_dc9x00_of_match,
		.pm = pm_ptr(&malibu_dc9x00_pm_ops),
	},
};
module_platform_driver(malibu_dc9x00_driver);

MODULE_DESCRIPTION("Google Malibu DC9x00 frame-start IRQ and flip-only KMS driver");
MODULE_LICENSE("GPL");
