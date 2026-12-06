// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synopsys DW MIPI CD-PHY G301 driver for Google Malibu (Tensor G6).
 *
 * Implements the G301 lifecycle (init, D-PHY/ULPS mode, 38.4 MHz pllref PLL
 * and per-lane D-PHY timing calculation, and power-on/power-off sequencing)
 * across cdphy-tx (0x0f7c0000 / 0x0f7e0000) and APB regbank (0x0f7d8800 /
 * 0x0f7f8800).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-mipi-dphy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#define CDPHY_DEFAULT_PLLREF_HZ		38400000UL
#define CDPHY_MAX_LANES			4
#define CDPHY_READY_TIMEOUT_US		10000
#define CDPHY_READY_POLL_US		50

/*
 * G301 core digital & AFE register offsets inside the 0x18000-byte cdphy-tx
 * MMIO window.
 */
#define CDPHY_CORE_DIG_IOCTRL_AFE_CB_CTRL_2_0	0x1080
#define CDPHY_CORE_DIG_IOCTRL_AFE_CB_CTRL_2_1	0x1084
#define CDPHY_CORE_DIG_IOCTRL_AFE_LANE_CTRL_2(n) (0x1100 + (n) * 0x80)
#define CDPHY_AFE_ULPS_EN			BIT(0)
#define CDPHY_AFE_LPTX_DIN_OVR_EN		BIT(4)
#define CDPHY_AFE_LPTX_EN_PON_OVR_EN		BIT(5)
#define CDPHY_AFE_TURNDISABLE_OVR		BIT(6)

#define CDPHY_CORE_DIG_PLL_CTRL_0		0x2000
#define CDPHY_PLL_N_MASK			GENMASK(3, 0)
#define CDPHY_PLL_MINT_MASK			GENMASK(15, 4)
#define CDPHY_PLL_VCO_CNTRL_MASK		GENMASK(21, 16)
#define CDPHY_PLL_FRAC_EN			BIT(24)

#define CDPHY_CORE_DIG_PLL_CTRL_1		0x2004
#define CDPHY_PLL_FRAC_MASK			GENMASK(15, 0)

#define CDPHY_CORE_DIG_DLANE_CLK_HS_TX_0	0x3000
#define CDPHY_CORE_DIG_DLANE_CLK_HS_TX_1	0x3004
#define CDPHY_CORE_DIG_DLANE_HS_TX_0(n)		(0x3100 + (n) * 0x100)
#define CDPHY_CORE_DIG_DLANE_HS_TX_1(n)		(0x3104 + (n) * 0x100)

#define CDPHY_HS_TX_TLPX_MASK			GENMASK(7, 0)
#define CDPHY_HS_TX_THSPRPR_MASK		GENMASK(15, 8)
#define CDPHY_HS_TX_THSZERO_MASK		GENMASK(23, 16)
#define CDPHY_HS_TX_THSTRAIL_MASK		GENMASK(31, 24)
#define CDPHY_HS_TX_THSEXIT_MASK		GENMASK(7, 0)
#define CDPHY_HS_TX_TCLKPRE_MASK		GENMASK(15, 8)
#define CDPHY_HS_TX_TCLKPOST_MASK		GENMASK(23, 16)

/* G301 status registers inside the cdphy-tx core bank */
#define CDPHY_G301_READY_STS			0x70bc
#define CDPHY_G301_READY_BIT			BIT(0)
#define CDPHY_G301_ACTIVE_STATE			0x7124
#define CDPHY_G301_ACTIVE_BIT			BIT(8)

/* Wrapper APB register bank (0x0f7d8800 / 0x0f7f8800, size 0x800) */
#define CDPHY_APB_CTRL				0x0000
#define CDPHY_APB_PHY_ENABLE			BIT(0)
#define CDPHY_APB_CPHY_MODE			BIT(1)
#define CDPHY_APB_NON24X_FIX			BIT(2)
#define CDPHY_APB_PLL_EN			BIT(4)
#define CDPHY_APB_LANE_EN_MASK			GENMASK(11, 8)

struct dw_cdphy_pll_cfg {
	u32 m;
	u32 mint;
	u32 n;
	u32 frac;
	u32 vco_cntrl;
	bool frac_en;
};

struct dw_cdphy_lane_timing {
	u8 tlpx;
	u8 thsprpr;
	u8 thszero;
	u8 thstrail;
	u8 thsexit;
	u8 tclkpre;
	u8 tclkpost;
};

struct dw_mipi_cdphy {
	struct device *dev;
	struct phy *phy;
	struct clk *pllref;
	struct regmap *tx_regmap;
	struct regmap *apb_regmap;
	struct regmap_field *apb_phy_en;
	struct regmap_field *apb_pll_en;
	struct regmap_field *apb_mode;
	struct regmap_field *apb_lanes;
	/* Serializes PHY lifecycle, timing calculation, and power state. */
	struct mutex lock;

	unsigned long pllref_hz;
	u32 lanes;
	bool is_cphy;
	bool non24x_fix;
	bool configured;
	bool powered;
	bool ulps_active;

	struct phy_configure_opts_mipi_dphy dphy_cfg;
	struct dw_cdphy_pll_cfg pll;
	struct dw_cdphy_lane_timing timing;
};

static const struct regmap_config dw_cdphy_tx_regmap_cfg = {
	.name = "cdphy-tx",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x17ffc,
};

static const struct regmap_config dw_cdphy_apb_regmap_cfg = {
	.name = "cdphy-apb",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x7fc,
};

static u8 dw_cdphy_ps_to_ui_div(unsigned int ps, u64 ui_ps, u8 min_val)
{
	u64 ticks;

	if (!ui_ps)
		return min_val;

	ticks = DIV_ROUND_UP_ULL(ps, ui_ps * 8);
	if (ticks < min_val)
		ticks = min_val;
	if (ticks > U8_MAX)
		ticks = U8_MAX;

	return (u8)ticks;
}

static int pll_calc_v2(unsigned long f_clkin, unsigned long hs_clk_rate,
		       bool non24x_fix, struct dw_cdphy_pll_cfg *pll)
{
	u64 target_vco, ratio_q16;
	u32 n = 1, m, mint, frac, vco_cntrl;

	if (!f_clkin || !hs_clk_rate)
		return -EINVAL;

	/* DDR bit clock runs at 2 * hs_clk_rate (or hs_clk_rate for full rate). */
	target_vco = (u64)hs_clk_rate;
	if (target_vco < 320000000ULL)
		vco_cntrl = 0x3f;
	else if (target_vco < 640000000ULL)
		vco_cntrl = 0x2f;
	else if (target_vco < 1280000000ULL)
		vco_cntrl = 0x1f;
	else
		vco_cntrl = 0x0f;

	if (non24x_fix)
		n = 2;

	ratio_q16 = div64_u64((target_vco * n) << 16, f_clkin);
	mint = (u32)(ratio_q16 >> 16);
	frac = (u32)(ratio_q16 & GENMASK(15, 0));
	m = mint;

	if (!mint || mint > 0xfff)
		return -ERANGE;

	pll->n = n;
	pll->m = m;
	pll->mint = mint;
	pll->frac = frac;
	pll->frac_en = frac != 0;
	pll->vco_cntrl = vco_cntrl;
	return 0;
}

static void dphy_regs_calc(const struct phy_configure_opts_mipi_dphy *cfg,
			   struct dw_cdphy_lane_timing *t)
{
	u64 ui_ps;

	ui_ps = div64_u64(1000000000000ULL, cfg->hs_clk_rate);
	if (!ui_ps)
		ui_ps = 1;

	t->tlpx = dw_cdphy_ps_to_ui_div(cfg->lpx, ui_ps, 2);
	t->thsprpr = dw_cdphy_ps_to_ui_div(cfg->hs_prepare, ui_ps, 1);
	t->thszero = dw_cdphy_ps_to_ui_div(cfg->hs_zero, ui_ps, 4);
	t->thstrail = dw_cdphy_ps_to_ui_div(cfg->hs_trail, ui_ps, 2);
	t->thsexit = dw_cdphy_ps_to_ui_div(cfg->hs_exit, ui_ps, 4);
	t->tclkpre = clamp_t(u32, DIV_ROUND_UP(cfg->clk_pre, 8), 1, U8_MAX);
	t->tclkpost = dw_cdphy_ps_to_ui_div(cfg->clk_post, ui_ps, 4);
}

static int dw_cdphy_set_ulps(struct dw_mipi_cdphy *cdphy, bool enter)
{
	u32 val = enter ? CDPHY_AFE_ULPS_EN : 0;
	unsigned int lane;
	int ret;

	ret = regmap_update_bits(cdphy->tx_regmap,
				 CDPHY_CORE_DIG_IOCTRL_AFE_CB_CTRL_2_0,
				 CDPHY_AFE_ULPS_EN, val);
	if (ret)
		return ret;

	ret = regmap_update_bits(cdphy->tx_regmap,
				 CDPHY_CORE_DIG_IOCTRL_AFE_CB_CTRL_2_1,
				 CDPHY_AFE_ULPS_EN, val);
	if (ret)
		return ret;

	for (lane = 0; lane <= CDPHY_MAX_LANES; lane++) {
		ret = regmap_update_bits(cdphy->tx_regmap,
					 CDPHY_CORE_DIG_IOCTRL_AFE_LANE_CTRL_2(lane),
					 CDPHY_AFE_ULPS_EN, val);
		if (ret)
			return ret;
	}

	cdphy->ulps_active = enter;
	return 0;
}

static void dw_cdphy_clear_overrides(struct dw_mipi_cdphy *cdphy)
{
	static const u32 ovr_mask = CDPHY_AFE_LPTX_DIN_OVR_EN |
				    CDPHY_AFE_LPTX_EN_PON_OVR_EN |
				    CDPHY_AFE_TURNDISABLE_OVR;
	unsigned int lane;

	/* Clear dw_cdphy_lptx_din/en_pon and turndisable overrides before power-on. */
	for (lane = 0; lane <= CDPHY_MAX_LANES; lane++)
		regmap_update_bits(cdphy->tx_regmap,
				   CDPHY_CORE_DIG_IOCTRL_AFE_LANE_CTRL_2(lane),
				   ovr_mask, 0);
}

static int dw_dphy_init_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	u32 state = 0;
	int ret;

	if (!cdphy)
		return -EINVAL;

	guard(mutex)(&cdphy->lock);

	ret = pm_runtime_resume_and_get(cdphy->dev);
	if (ret < 0)
		return ret;

	ret = clk_prepare_enable(cdphy->pllref);
	if (ret)
		goto err_pm;

	ret = regmap_read(cdphy->tx_regmap, CDPHY_G301_ACTIVE_STATE, &state);
	if (ret)
		goto err_clk;

	dev_dbg(cdphy->dev, "G301 init: active_state=0x%08x (bit8=%lu)\n",
		state, (unsigned long)FIELD_GET(CDPHY_G301_ACTIVE_BIT, state));

	return 0;

err_clk:
	clk_disable_unprepare(cdphy->pllref);
err_pm:
	pm_runtime_put_sync(cdphy->dev);
	return ret;
}

static int dw_dphy_exit_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);

	if (!cdphy)
		return -EINVAL;

	guard(mutex)(&cdphy->lock);
	clk_disable_unprepare(cdphy->pllref);
	pm_runtime_put_sync(cdphy->dev);
	return 0;
}

static int dw_dphy_set_mode_g301(struct phy *phy, enum phy_mode mode, int submode)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	int ret;

	if (!cdphy)
		return -EINVAL;

	if (mode != PHY_MODE_MIPI_DPHY)
		return -EOPNOTSUPP;

	if (cdphy->is_cphy)
		return -EINVAL;

	guard(mutex)(&cdphy->lock);

	ret = regmap_field_update_bits_base(cdphy->apb_mode, 1, 0,
					    NULL, false, false);
	if (ret)
		return ret;

	if (submode)
		return dw_cdphy_set_ulps(cdphy, true);

	return dw_cdphy_set_ulps(cdphy, false);
}

static int dw_dphy_configure_g301(struct phy *phy, union phy_configure_opts *opts)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	struct phy_configure_opts_mipi_dphy *cfg;
	struct dw_cdphy_pll_cfg pll;
	struct dw_cdphy_lane_timing t;
	u32 hs0, hs1, pll0;
	unsigned int lane;
	unsigned long f_clkin;
	int ret;

	if (!cdphy || !opts)
		return -EINVAL;

	cfg = &opts->mipi_dphy;
	ret = phy_mipi_dphy_config_validate(cfg);
	if (ret)
		return ret;

	guard(mutex)(&cdphy->lock);

	f_clkin = clk_get_rate(cdphy->pllref);
	if (!f_clkin)
		f_clkin = cdphy->pllref_hz;

	ret = pll_calc_v2(f_clkin, cfg->hs_clk_rate, cdphy->non24x_fix, &pll);
	if (ret)
		return ret;

	dphy_regs_calc(cfg, &t);

	pll0 = FIELD_PREP(CDPHY_PLL_N_MASK, pll.n) |
	       FIELD_PREP(CDPHY_PLL_MINT_MASK, pll.mint) |
	       FIELD_PREP(CDPHY_PLL_VCO_CNTRL_MASK, pll.vco_cntrl) |
	       (pll.frac_en ? CDPHY_PLL_FRAC_EN : 0);

	ret = regmap_write(cdphy->tx_regmap, CDPHY_CORE_DIG_PLL_CTRL_0, pll0);
	if (ret)
		return ret;
	ret = regmap_write(cdphy->tx_regmap, CDPHY_CORE_DIG_PLL_CTRL_1,
			   FIELD_PREP(CDPHY_PLL_FRAC_MASK, pll.frac));
	if (ret)
		return ret;

	hs0 = FIELD_PREP(CDPHY_HS_TX_TLPX_MASK, t.tlpx) |
	      FIELD_PREP(CDPHY_HS_TX_THSPRPR_MASK, t.thsprpr) |
	      FIELD_PREP(CDPHY_HS_TX_THSZERO_MASK, t.thszero) |
	      FIELD_PREP(CDPHY_HS_TX_THSTRAIL_MASK, t.thstrail);
	hs1 = FIELD_PREP(CDPHY_HS_TX_THSEXIT_MASK, t.thsexit) |
	      FIELD_PREP(CDPHY_HS_TX_TCLKPRE_MASK, t.tclkpre) |
	      FIELD_PREP(CDPHY_HS_TX_TCLKPOST_MASK, t.tclkpost);

	ret = regmap_write(cdphy->tx_regmap, CDPHY_CORE_DIG_DLANE_CLK_HS_TX_0, hs0);
	if (ret)
		return ret;
	ret = regmap_write(cdphy->tx_regmap, CDPHY_CORE_DIG_DLANE_CLK_HS_TX_1, hs1);
	if (ret)
		return ret;

	for (lane = 0; lane < min_t(u32, cfg->lanes, CDPHY_MAX_LANES); lane++) {
		ret = regmap_write(cdphy->tx_regmap, CDPHY_CORE_DIG_DLANE_HS_TX_0(lane), hs0);
		if (ret)
			return ret;
		ret = regmap_write(cdphy->tx_regmap, CDPHY_CORE_DIG_DLANE_HS_TX_1(lane), hs1);
		if (ret)
			return ret;
	}

	cdphy->dphy_cfg = *cfg;
	cdphy->pll = pll;
	cdphy->timing = t;
	cdphy->lanes = cfg->lanes;
	cdphy->configured = true;
	return 0;
}

static int dw_dphy_power_on_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	u32 lane_mask, ready = 0;
	int ret;

	if (!cdphy)
		return -EINVAL;

	guard(mutex)(&cdphy->lock);

	dw_cdphy_clear_overrides(cdphy);

	lane_mask = GENMASK(min_t(u32, cdphy->lanes, CDPHY_MAX_LANES) - 1, 0);
	ret = regmap_field_update_bits_base(cdphy->apb_lanes,
					    GENMASK(CDPHY_MAX_LANES - 1, 0),
					    lane_mask, NULL, false, false);
	if (ret)
		return ret;

	ret = regmap_field_update_bits_base(cdphy->apb_pll_en, 1, 1,
					    NULL, false, false);
	if (ret)
		return ret;

	ret = regmap_field_update_bits_base(cdphy->apb_phy_en, 1, 1,
					    NULL, false, false);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(cdphy->tx_regmap, CDPHY_G301_READY_STS,
				       ready, ready & CDPHY_G301_READY_BIT,
				       CDPHY_READY_POLL_US,
				       CDPHY_READY_TIMEOUT_US);
	if (ret) {
		dev_err(cdphy->dev, "G301 ready timeout (0x70bc=0x%08x)\n", ready);
		return ret;
	}

	cdphy->powered = true;
	dev_info(cdphy->dev, "G301 D-PHY powered on (lanes=%u 0x70bc=0x%08x)\n",
		 cdphy->lanes, ready);
	return 0;
}

static int dw_dphy_power_off_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	int ret;

	if (!cdphy)
		return -EINVAL;

	guard(mutex)(&cdphy->lock);

	ret = regmap_field_update_bits_base(cdphy->apb_phy_en, 1, 0,
					    NULL, false, false);
	if (ret)
		return ret;

	ret = regmap_field_update_bits_base(cdphy->apb_pll_en, 1, 0,
					    NULL, false, false);
	if (ret)
		return ret;

	cdphy->powered = false;
	return 0;
}

static const struct phy_ops dw_dphy_g301_ops = {
	.init = dw_dphy_init_g301,
	.exit = dw_dphy_exit_g301,
	.set_mode = dw_dphy_set_mode_g301,
	.configure = dw_dphy_configure_g301,
	.power_on = dw_dphy_power_on_g301,
	.power_off = dw_dphy_power_off_g301,
	.owner = THIS_MODULE,
};

static struct phy *dw_cdphy_xlate(struct device *dev, const struct of_phandle_args *args)
{
	struct dw_mipi_cdphy *cdphy = dev_get_drvdata(dev);

	if (args->args_count > 1)
		return ERR_PTR(-EINVAL);

	if (args->args_count == 1 && args->args[0] > 1)
		return ERR_PTR(-EINVAL);

	return cdphy->phy;
}

static int dw_cdphy_init_apb_fields(struct dw_mipi_cdphy *cdphy)
{
	static const struct reg_field f_phy = REG_FIELD(CDPHY_APB_CTRL, 0, 0);
	static const struct reg_field f_mode = REG_FIELD(CDPHY_APB_CTRL, 1, 1);
	static const struct reg_field f_pll = REG_FIELD(CDPHY_APB_CTRL, 4, 4);
	static const struct reg_field f_lanes = REG_FIELD(CDPHY_APB_CTRL, 8, 11);

	cdphy->apb_phy_en = devm_regmap_field_alloc(cdphy->dev, cdphy->apb_regmap, f_phy);
	if (IS_ERR(cdphy->apb_phy_en))
		return PTR_ERR(cdphy->apb_phy_en);

	cdphy->apb_mode = devm_regmap_field_alloc(cdphy->dev, cdphy->apb_regmap, f_mode);
	if (IS_ERR(cdphy->apb_mode))
		return PTR_ERR(cdphy->apb_mode);

	cdphy->apb_pll_en = devm_regmap_field_alloc(cdphy->dev, cdphy->apb_regmap, f_pll);
	if (IS_ERR(cdphy->apb_pll_en))
		return PTR_ERR(cdphy->apb_pll_en);

	cdphy->apb_lanes = devm_regmap_field_alloc(cdphy->dev, cdphy->apb_regmap, f_lanes);
	if (IS_ERR(cdphy->apb_lanes))
		return PTR_ERR(cdphy->apb_lanes);

	return 0;
}

static void __iomem *dw_cdphy_ioremap_apb(struct platform_device *pdev)
{
	static const char * const names[] = { "u0-apb-regbank", "u1-apb-regbank", "apb" };
	struct resource *res;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[i]);
		if (res)
			return devm_ioremap_resource(&pdev->dev, res);
	}

	return devm_platform_ioremap_resource(pdev, 1);
}

static int malibu_cdphy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dw_mipi_cdphy *cdphy;
	void __iomem *tx_base;
	void __iomem *apb_base;
	u32 is_cphy = 0;
	int ret;

	cdphy = devm_kzalloc(dev, sizeof(*cdphy), GFP_KERNEL);
	if (!cdphy)
		return -ENOMEM;

	cdphy->dev = dev;
	cdphy->lanes = CDPHY_MAX_LANES;
	cdphy->pllref_hz = CDPHY_DEFAULT_PLLREF_HZ;

	ret = devm_mutex_init(dev, &cdphy->lock);
	if (ret)
		return ret;

	tx_base = devm_platform_ioremap_resource_byname(pdev, "cdphy-tx");
	if (IS_ERR(tx_base))
		return dev_err_probe(dev, PTR_ERR(tx_base), "missing cdphy-tx resource\n");

	apb_base = dw_cdphy_ioremap_apb(pdev);
	if (IS_ERR(apb_base))
		return dev_err_probe(dev, PTR_ERR(apb_base), "missing APB regbank resource\n");

	cdphy->tx_regmap = devm_regmap_init_mmio(dev, tx_base, &dw_cdphy_tx_regmap_cfg);
	if (IS_ERR(cdphy->tx_regmap))
		return PTR_ERR(cdphy->tx_regmap);

	cdphy->apb_regmap = devm_regmap_init_mmio(dev, apb_base, &dw_cdphy_apb_regmap_cfg);
	if (IS_ERR(cdphy->apb_regmap))
		return PTR_ERR(cdphy->apb_regmap);

	ret = dw_cdphy_init_apb_fields(cdphy);
	if (ret)
		return ret;

	cdphy->pllref = devm_clk_get(dev, "pllref");
	if (IS_ERR(cdphy->pllref))
		return dev_err_probe(dev, PTR_ERR(cdphy->pllref), "missing pllref clock\n");

	of_property_read_u32(dev->of_node, "is_cphy", &is_cphy);
	cdphy->is_cphy = is_cphy != 0;
	cdphy->non24x_fix = of_property_read_bool(dev->of_node, "non24x_fix");

	platform_set_drvdata(pdev, cdphy);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	cdphy->phy = devm_phy_create(dev, dev->of_node, &dw_dphy_g301_ops);
	if (IS_ERR(cdphy->phy))
		return PTR_ERR(cdphy->phy);

	phy_set_drvdata(cdphy->phy, cdphy);

	return PTR_ERR_OR_ZERO(devm_of_phy_provider_register(dev, dw_cdphy_xlate));
}

static const struct of_device_id malibu_cdphy_of_match[] = {
	{ .compatible = "synopsys,dw-mipi-cdphy-v2" },
	{ .compatible = "google,malibu-dsi-cdphy" },
	{ }
};
MODULE_DEVICE_TABLE(of, malibu_cdphy_of_match);

static struct platform_driver malibu_cdphy_driver = {
	.probe = malibu_cdphy_probe,
	.driver = {
		.name = "malibu-cdphy",
		.of_match_table = malibu_cdphy_of_match,
	},
};
module_platform_driver(malibu_cdphy_driver);

MODULE_DESCRIPTION("Synopsys DW MIPI CD-PHY G301 driver for Google Malibu");
MODULE_LICENSE("GPL");
