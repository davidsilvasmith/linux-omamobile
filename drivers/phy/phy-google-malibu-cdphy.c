// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synopsys DW MIPI CD-PHY G301 driver for Google Malibu (Tensor G6).
 *
 * Implements the G301 lifecycle (init, D-PHY/ULPS mode, 38.4 MHz pllref PLL
 * via the real G301 u0-apb-regbank PLL registers, per-lane D-PHY TX timings
 * across cdphy-tx 0xc400..0xe400, and power-on/power-off sequencing).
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
#define CDPHY_AFE_LANES			5
#define CDPHY_READY_TIMEOUT_US		150000
#define CDPHY_READY_POLL_US		50

/*
 * G301 cdphy-tx MMIO bank (0x0f7c0000 / 0x0f7e0000, size 0x18000).
 */
#define CDPHY_TX_GLB_0			0x3008
#define CDPHY_TX_GLB_1			0x300c
#define CDPHY_TX_GLB_2			0x3018
#define CDPHY_TX_GLB_3			0x3028
#define CDPHY_TX_GLB_4			0x3040
#define CDPHY_TX_GLB_5			0x3044
#define CDPHY_TX_GLB_6			0x3098

#define CDPHY_TX_SYS_0			0x3804
#define CDPHY_TX_SYS_1			0x3808
#define CDPHY_TX_SYS_2			0x380c
#define CDPHY_TX_SYS_3			0x3814
#define CDPHY_TX_SYS_4			0x3818
#define CDPHY_TX_SYS_5			0x3820

#define CDPHY_TX_PPI_0			0x3900
#define CDPHY_TX_PPI_1			0x3980
#define CDPHY_TX_PPI_2			0x3984
#define CDPHY_TX_PPI_3			0x3988
/* Stock G301 programs 0x38d8 [1:0] = 0x3; 0x399c is unused */
#define CDPHY_TX_PPI_CTRL		0x38d0
#define CDPHY_TX_PPI_4			0x38d8

#define CDPHY_TX_AFE_LANE_TURNDIS_OVR(n) (0x4020 + (n) * 0x800)
#define CDPHY_TURNDIS_OVR_MASK		GENMASK(4, 3)
#define CDPHY_TX_AFE_LANE_BIAS(n)	(0x4088 + (n) * 0x800)
#define CDPHY_AFE_CLK_LANE_IDX		2
#define CDPHY_AFE_BIAS_EN		BIT(0)
#define CDPHY_TX_AFE_LANE_ULPS(n)	(0x408c + (n) * 0x800)
#define CDPHY_AFE_ULPS_EN		BIT(4)
#define CDPHY_AFE_ULPS_SEL		BIT(8)
#define CDPHY_LPTX_DIN_VAL_MASK		GENMASK(10, 9)
#define CDPHY_TX_AFE_LANE_PON(n)	(0x4090 + (n) * 0x800)
#define CDPHY_LPTX_DIN_EN_MASK		GENMASK(7, 6)
#define CDPHY_TX_AFE_LANE_TURN(n)	(0x409c + (n) * 0x800)
#define CDPHY_AFE_TURN_CLK_EN		(BIT(6) | BIT(7))
#define CDPHY_LPTX_EN_PON_VAL_MASK	GENMASK(3, 0)
#define CDPHY_TX_AFE_LANE_OVR(n)	(0x40a0 + (n) * 0x800)
#define CDPHY_AFE_OVR_CLK_MASK		GENMASK(3, 0)
#define CDPHY_LPTX_EN_PON_EN_MASK	GENMASK(7, 6)

#define CDPHY_TX_CB_0			0x7080
#define CDPHY_TX_CB_1			0x7084
#define CDPHY_TX_CB_2			0x7088
#define CDPHY_TX_CB_3			0x708c
#define CDPHY_TX_CB_4			0x7090
#define CDPHY_TX_CB_5			0x7094
#define CDPHY_TX_CB_6			0x7098
#define CDPHY_TX_CB_7			0x709c
#define CDPHY_TX_PRESET_STS		0x7030
#define CDPHY_TX_READY_OVR		0x70a0
#define CDPHY_G301_READY_STS		0x70bc
#define CDPHY_G301_ACTIVE_STATE		0x7124
#define CDPHY_G301_ACTIVE_BIT		BIT(8)

#define CDPHY_TX_GLB_ULPS		0x73c0
#define CDPHY_TX_GLB_ULPS_OVR		0x73c8
#define CDPHY_GLB_ULPS_OVR_EN		BIT(12)
#define CDPHY_GLB_ULPS_OVR_VAL		BIT(13)

/* Per-lane digital HS TX configuration banks inside cdphy-tx */
#define CDPHY_DLANE_CFG(n)		(0xc100 + (n) * 0x800)
#define CDPHY_DLANE_CFG_POST(n)		(0xc108 + (n) * 0x800)
#define CDPHY_DLANE_TX_BASE(n)		(0xc400 + (n) * 0x800)
#define CDPHY_CLANE_CTRL		0xe000
#define CDPHY_CLANE_EN_MASK		GENMASK(1, 0)
#define CDPHY_CLANE_CFG			0xe100
#define CDPHY_CLANE_CFG_POST		0xe108
#define CDPHY_CLANE_TX_BASE		0xe400

#define CDPHY_LANE_THSPRPR_REG		0x00
#define CDPHY_LANE_THSZERO_REG		0x04
#define CDPHY_LANE_TCLKPRE_REG		0x08
#define CDPHY_LANE_THSPRPR_DCO_REG	0x0c
#define CDPHY_CLANE_THSPRPR_DCO_EN	BIT(15)
#define CDPHY_LANE_TLPX_REG		0x10
#define CDPHY_LANE_THSTRAIL_REG		0x14
#define CDPHY_LANE_THSEXIT_REG		0x18
#define CDPHY_LANE_TCLKPOST_REG		0x20
#define CDPHY_LANE_TWAKEUP_REG		0x24
#define CDPHY_LANE_TCLKZERO_REG		0x28
#define CDPHY_LANE_TCLKTRAIL_REG	0x30
#define CDPHY_CLANE_TLPX_DCO_REG	0x34

/*
 * G301 APB wrapper register bank (0x0f7d8800 / 0x0f7f8800, size 0x800).
 */
#define CDPHY_APB_PLL_CFG0		0x0000
#define CDPHY_APB_PLL_CLKSEL_MASK	GENMASK(2, 1)
#define CDPHY_APB_PLL_CFG0_BASE		(BIT(8) | BIT(27))

#define CDPHY_APB_PLL_CFG1		0x0004
#define CDPHY_APB_PLL_CFG2		0x0008
#define CDPHY_APB_PLL_CFG2_DEFAULT	((1U << 4) | (0xffU << 14) | (3U << 22))

#define CDPHY_APB_PLL_CFG3		0x000c
#define CDPHY_PLL_MINT_MASK		GENMASK(11, 0)
#define CDPHY_PLL_M_MASK		GENMASK(23, 12)
#define CDPHY_PLL_N_MASK		GENMASK(29, 24)
#define CDPHY_PLL_FRAC_UPDATE_EN	BIT(30)
#define CDPHY_PLL_FRAC_EN		BIT(31)

#define CDPHY_APB_PLL_CFG4		0x0010
#define CDPHY_PLL_FRAC_DEN_MASK		GENMASK(15, 0)

#define CDPHY_APB_PLL_CFG5		0x0014
#define CDPHY_PLL_SSC_STEPSIZE_MASK	GENMASK(20, 0)
#define CDPHY_APB_PLL_CFG6		0x0018
#define CDPHY_PLL_SSC_EN		BIT(0)
#define CDPHY_PLL_SSC_PEAK_MASK		GENMASK(22, 3)

#define CDPHY_APB_PLL_CFG7		0x001c
#define CDPHY_PLL_FRAC_QUOT_MASK	GENMASK(15, 0)
#define CDPHY_PLL_FRAC_REM_MASK		GENMASK(31, 16)

#define CDPHY_APB_PLL_CP		0x0020
#define CDPHY_PLL_VCO_CNTRL_MASK	GENMASK(2, 0)
#define CDPHY_PLL_P_CNTRL_MASK		GENMASK(5, 3)
#define CDPHY_PLL_PROP_CNTRL_MASK	GENMASK(11, 6)
#define CDPHY_PLL_INT_CNTRL_MASK	GENMASK(17, 12)
#define CDPHY_PLL_GMP_CNTRL_MASK	GENMASK(19, 18)
#define CDPHY_PLL_CPBIAS_CNTRL_MASK	GENMASK(26, 20)

#define CDPHY_APB_PHY_STS		0x0024
#define CDPHY_APB_PHY_READY		BIT(0)
#define CDPHY_APB_PLL_LOCK		BIT(1)

#define CDPHY_APB_PHY_CTRL0		0x0028
#define CDPHY_APB_PHY_RST_N		BIT(0)
#define CDPHY_APB_SHUTDOWN_N		BIT(1)
#define CDPHY_APB_PHY_MODE_CPHY		BIT(8)

#define CDPHY_APB_PHY_EXT_CTRL1		0x0030
#define CDPHY_APB_LANE_EN_MASK		GENMASK(3, 0)
#define CDPHY_APB_DCK_EN		BIT(4)
#define CDPHY_APB_FORCETXSTOP_DCK	BIT(7)
#define CDPHY_APB_FORCETXSTOP_MASK	GENMASK(11, 7)
#define CDPHY_APB_TXDATAWIDTHHS_MASK	GENMASK(23, 16)
#define CDPHY_APB_TXDATAWIDTHHS_16BIT	0x55
#define CDPHY_APB_CONT_EN		BIT(28)
#define CDPHY_APB_CONT_EN_OV_EN		BIT(31)

struct dw_cdphy_vco_band {
	u32 min_fvco_khz;
	u32 max_fvco_khz;
	u32 p;
	u32 vco_cntrl;
	u32 cpbias_cntrl;
	u32 gmp_cntrl;
	u32 int_cntrl;
	u32 prop_cntrl;
};

/*
 * Extracted from Stock Android 16 mipi-cdphy.ko (pll_charge_pump_table)
 * for G301 D-PHY VCO half-rate ranges 40 MHz .. 2250 MHz (80..4500 Mbps).
 */
static const struct dw_cdphy_vco_band dw_cdphy_vco_bands[] = {
	{ 1706250, 2250000, 0, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{ 1413750, 1793750, 0, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{ 1170000, 1486260, 0, 0x03, 0x00, 0x01, 0x08, 0x10 },
	{  975000, 1230000, 0, 0x07, 0x10, 0x01, 0x08, 0x10 },
	{  853125, 1025000, 1, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{  706875,  896875, 1, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{  585000,  743125, 1, 0x03, 0x00, 0x01, 0x08, 0x10 },
	{  487500,  615000, 1, 0x07, 0x10, 0x01, 0x08, 0x10 },
	{  426560,  512500, 2, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{  353400,  484400, 2, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{  292500,  371500, 2, 0x03, 0x00, 0x01, 0x08, 0x10 },
	{  243750,  307500, 2, 0x07, 0x10, 0x01, 0x08, 0x10 },
	{  213300,  256250, 3, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{  176720,  224200, 3, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{  146250,  185780, 3, 0x03, 0x00, 0x01, 0x08, 0x10 },
	{  121880,  153750, 3, 0x07, 0x10, 0x01, 0x08, 0x10 },
	{  106640,  125120, 4, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{   88360,  112100, 4, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{   73130,   92900, 4, 0x03, 0x00, 0x01, 0x08, 0x10 },
	{   60930,   76870, 4, 0x07, 0x10, 0x01, 0x08, 0x10 },
	{   53320,   64000, 5, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{   44180,   56000, 5, 0x00, 0x00, 0x01, 0x08, 0x10 },
	{   40000,   46440, 5, 0x03, 0x00, 0x01, 0x08, 0x10 },
};

struct dw_cdphy_pll_cfg {
	u32 n_minus_1;
	u32 m;
	u32 mint;
	u32 frac_quot;
	u32 frac_rem;
	u32 frac_den;
	u32 ssc_peak;
	u32 ssc_stepsize;
	bool frac_en;
	bool ssc_en;
	const struct dw_cdphy_vco_band *band;
};

struct dw_cdphy_lane_timing {
	u16 tlpx;
	u16 thsprpr_dco;
	u16 clane_thsprpr;
	u16 dlane_thsprpr;
	u16 clane_thszero;
	u16 dlane_thszero;
	u16 clane_thstrail;
	u16 dlane_thstrail;
	u16 thsexit;
	u16 tclkpre;
	u16 tclkpost;
	u16 clane_twakeup;
	u16 dlane_twakeup;
	u16 tclkzero;
	u16 tclktrail;
	u16 clane_tlpx_dco;
};

struct dw_mipi_cdphy {
	struct device *dev;
	struct phy *phy;
	struct clk *pllref;
	struct regmap *tx_regmap;
	struct regmap *apb_regmap;
	/* Serializes PHY lifecycle, timing calculation, and power state. */
	struct mutex lock;

	unsigned long pllref_hz;
	u32 lanes;
	u32 ext_ctrl1;
	bool is_primary;
	bool is_cphy;
	bool non24x_fix;
	bool configured;
	bool powered;
	bool ulps_active;

	struct phy_configure_opts_mipi_dphy dphy_cfg;
	struct dw_cdphy_pll_cfg pll;
	struct dw_cdphy_lane_timing timing;
};

static u32 dw_cdphy_shared_cb_ctrl_val;
static DEFINE_MUTEX(dw_cdphy_cb_lock);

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

static const struct dw_cdphy_vco_band *dw_cdphy_find_band(u32 half_rate_khz)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dw_cdphy_vco_bands); i++) {
		const struct dw_cdphy_vco_band *b = &dw_cdphy_vco_bands[i];

		if (half_rate_khz >= b->min_fvco_khz &&
		    half_rate_khz <= b->max_fvco_khz)
			return b;
	}

	return NULL;
}

static int pll_calc_v2(unsigned long f_clkin_hz, unsigned long hs_clk_hz,
		       bool non24x_fix, struct dw_cdphy_pll_cfg *pll)
{
	u32 rate_mbps = (u32)DIV_ROUND_CLOSEST(hs_clk_hz, 1000000UL);
	u32 clkin_khz = (u32)DIV_ROUND_CLOSEST(f_clkin_hz, 1000UL);
	const struct dw_cdphy_vco_band *band;
	u32 n_minus_1 = 0, ref_khz = clkin_khz;
	u32 n_cand, fvco_khz, m_div2;
	u64 rem_q15;

	if (rate_mbps < 80 || rate_mbps > 4500 || clkin_khz < 19200)
		return -EINVAL;

	for (n_cand = 1; n_cand <= 16; n_cand++) {
		u32 r = clkin_khz / n_cand;

		if ((clkin_khz % n_cand) == 0 && r >= 19200 && r <= 64000) {
			n_minus_1 = n_cand - 1;
			ref_khz = r;
			break;
		}
	}

	band = dw_cdphy_find_band(rate_mbps * 500U);
	if (!band)
		return -ERANGE;

	fvco_khz = rate_mbps * (1000U << band->p);
	m_div2 = (fvco_khz << 1) / ref_khz;
	if (m_div2 < 32 || (m_div2 - 32) > 0xfff)
		return -ERANGE;

	pll->n_minus_1 = n_minus_1;
	pll->band = band;
	pll->mint = m_div2 - 32;
	if (!non24x_fix && (fvco_khz % ref_khz) == 0) {
		pll->frac_en = false;
		pll->m = ((fvco_khz / ref_khz) << 1) - 32;
		pll->frac_quot = 0;
		pll->frac_rem = 0;
		pll->frac_den = 0;
		pll->ssc_en = false;
		pll->ssc_peak = 0;
		pll->ssc_stepsize = 0;
	} else {
		u32 rem = (fvco_khz << 1) % ref_khz;

		rem_q15 = ((u64)rem << 15) / ref_khz;
		pll->frac_en = true;
		pll->m = 0;
		pll->frac_quot = (u32)(rem_q15 & 0xffff);
		pll->frac_rem = 0;
		pll->frac_den = 1;
		if (non24x_fix) {
			pll->ssc_en = true;
			pll->ssc_peak = (u32)div64_u64(1000000ULL +
						       ((u64)(m_div2 * 5000U) << 16),
						       1000000ULL);
			pll->ssc_stepsize = (u32)div64_u64((u64)m_div2 * 5284823040000000ULL +
							   (u64)ref_khz * 500000000ULL,
							   (u64)ref_khz * 1000000000ULL);
		} else {
			pll->ssc_en = false;
			pll->ssc_peak = 0;
			pll->ssc_stepsize = 0;
		}
	}

	return 0;
}

static void dphy_regs_calc(const struct phy_configure_opts_mipi_dphy *cfg,
			   struct dw_cdphy_lane_timing *t)
{
	u32 mbps, ui_ps, t8ui, t_clkp, t_dlp;
	s32 t_s;

	/*
	 * G301 D-PHY uses separate clock-lane and data-lane HS timing margins
	 * derived from the link data rate in Mbps (rounded-closest integer UI).
	 */
	mbps = clamp_t(u32, DIV_ROUND_CLOSEST_ULL(cfg->hs_clk_rate, 1000000ULL),
		       80, 4500);
	ui_ps = DIV_ROUND_CLOSEST(1000000U, mbps);
	t8ui = 8 * ui_ps;

	t_clkp = (12 * ui_ps + 165001U) / 2U;
	t_dlp = (max_t(u32, t8ui, 4 * ui_ps + 60000U) +
		 (12 * ui_ps + 105000U)) / 2U;
	t_s = 16 * (s32)ui_ps - 16695;

	t->tlpx = 11;
	t->thsprpr_dco = 2;
	t->clane_thsprpr = (u16)(((t8ui - 1U + t_clkp) / t8ui) + 2U);
	t->dlane_thsprpr = (u16)(((t8ui - 1U + t_dlp) / t8ui) + 2U);
	t->clane_thszero = (u16)max_t(s32,
				      ((s32)(401534U - 16 * ui_ps) / (s32)t8ui) - 1,
				      1);
	t->dlane_thszero = (u16)max_t(s32,
				      ((s32)(223849U - 6 * ui_ps) / (s32)t8ui) - 1,
				      1);
	t->clane_thstrail = (u16)max_t(s32,
				       ((t_s + (s32)t_clkp) / 4770) - 1, 1);
	t->dlane_thstrail = (u16)max_t(s32,
				       ((t_s + (s32)t_dlp) / 4770) - 1, 1);
	t->thsexit = 52;
	t->tclkpre = 3;
	t->tclkpost = (u16)max_t(s32,
				 (s32)(((t8ui - 1U) +
					((572U * ui_ps + 660005U) / 10U)) /
				       t8ui) - 3,
				 1);
	t->clane_twakeup = 17;
	t->dlane_twakeup = (u16)(((((110U * ui_ps + 1375010U) / 20U) + 17269U) /
				  4770U) - 1U);
	t->tclkzero = 52;
	t->tclktrail = 23;
	t->clane_tlpx_dco = 2;
}

static int dw_cdphy_set_ulps(struct dw_mipi_cdphy *cdphy, bool enter)
{
	int ret;

	if (enter) {
		ret = regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PLL_CFG3,
					 CDPHY_PLL_FRAC_UPDATE_EN, 0);
	} else {
		ret = regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_GLB_ULPS_OVR,
					 CDPHY_GLB_ULPS_OVR_EN | CDPHY_GLB_ULPS_OVR_VAL,
					 0);
	}
	if (ret)
		return ret;

	cdphy->ulps_active = enter;
	return 0;
}

static void dw_cdphy_lptx_din_ovr_en(struct dw_mipi_cdphy *cdphy, bool en)
{
	unsigned int lane;

	for (lane = 0; lane < CDPHY_AFE_LANES; lane++)
		regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_AFE_LANE_PON(lane),
				   CDPHY_LPTX_DIN_EN_MASK,
				   en ? CDPHY_LPTX_DIN_EN_MASK : 0);
}

static void dw_cdphy_lptx_din_ovr_val(struct dw_mipi_cdphy *cdphy,
				      bool val0, bool val1)
{
	u32 val = (val0 ? BIT(10) : 0) | (val1 ? BIT(9) : 0);
	unsigned int lane;

	for (lane = 0; lane < CDPHY_AFE_LANES; lane++)
		regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_AFE_LANE_ULPS(lane),
				   CDPHY_LPTX_DIN_VAL_MASK, val);
}

static void dw_cdphy_lptx_en_pon_ovr(struct dw_mipi_cdphy *cdphy, bool en)
{
	unsigned int lane;

	for (lane = 0; lane < CDPHY_AFE_LANES; lane++) {
		if (en)
			regmap_update_bits(cdphy->tx_regmap,
					   CDPHY_TX_AFE_LANE_TURN(lane),
					   CDPHY_LPTX_EN_PON_VAL_MASK,
					   CDPHY_LPTX_EN_PON_VAL_MASK);
		regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_AFE_LANE_OVR(lane),
				   CDPHY_LPTX_EN_PON_EN_MASK,
				   en ? CDPHY_LPTX_EN_PON_EN_MASK : 0);
	}
}

static void dw_cdphy_turndisable_ovr(struct dw_mipi_cdphy *cdphy, bool en)
{
	unsigned int lane;

	for (lane = 0; lane < CDPHY_AFE_LANES; lane++)
		regmap_update_bits(cdphy->tx_regmap,
				   CDPHY_TX_AFE_LANE_TURNDIS_OVR(lane),
				   CDPHY_TURNDIS_OVR_MASK,
				   en ? CDPHY_TURNDIS_OVR_MASK : 0);
}

static void dw_cdphy_clear_overrides(struct dw_mipi_cdphy *cdphy)
{
	unsigned int lane;

	dw_cdphy_lptx_din_ovr_en(cdphy, false);
	dw_cdphy_lptx_en_pon_ovr(cdphy, false);
	dw_cdphy_turndisable_ovr(cdphy, false);
	dw_cdphy_lptx_din_ovr_val(cdphy, false, false);
	for (lane = 0; lane < CDPHY_AFE_LANES; lane++) {
		if (lane != CDPHY_AFE_CLK_LANE_IDX)
			regmap_update_bits(cdphy->tx_regmap,
					   CDPHY_TX_AFE_LANE_TURN(lane),
					   CDPHY_LPTX_EN_PON_VAL_MASK, 0);
	}
}

static void dw_cdphy_init_tx_common(struct dw_mipi_cdphy *cdphy)
{
	static const struct {
		u32 reg;
		u32 val;
	} init_seq[] = {
		{ CDPHY_TX_GLB_0, 0x3 },
		{ CDPHY_TX_GLB_1, 0x26 },
		{ CDPHY_TX_GLB_2, 0x10 },
		{ CDPHY_TX_GLB_3, 0x21 },
		{ CDPHY_TX_GLB_4, 0x2f },
		{ CDPHY_TX_GLB_5, 0x233 },
		{ CDPHY_TX_GLB_6, 0x1f4 },
		{ CDPHY_TX_SYS_0, 0x99 },
		{ CDPHY_TX_SYS_1, 0x320 },
		{ CDPHY_TX_SYS_2, 0x1b },
		{ CDPHY_TX_SYS_3, (0x7fU << 9) | 0x2fU },
		{ CDPHY_TX_SYS_4, (0x2fU << 7) | (0x1bU << 2) | BIT(1) },
		{ CDPHY_TX_SYS_5, 0x1 },
		{ CDPHY_TX_PPI_0, 0x26 },
		{ CDPHY_TX_PPI_1, 0x17f },
		{ CDPHY_TX_PPI_2, 0xbf },
		{ CDPHY_TX_PPI_3, 0x0 },
		{ CDPHY_TX_PPI_4, 0x3 },
	};
	unsigned int i;

	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_GLB_ULPS, GENMASK(7, 2),
			   FIELD_PREP(GENMASK(7, 2), 0x3f));
	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_GLB_ULPS_OVR,
			   CDPHY_GLB_ULPS_OVR_EN | CDPHY_GLB_ULPS_OVR_VAL, 0);

	for (i = 0; i < ARRAY_SIZE(init_seq); i++)
		regmap_write(cdphy->tx_regmap, init_seq[i].reg, init_seq[i].val);

	for (i = 0; i < CDPHY_AFE_LANES; i++) {
		bool is_clk = (i == CDPHY_AFE_CLK_LANE_IDX);

		regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_AFE_LANE_BIAS(i),
				   CDPHY_AFE_BIAS_EN,
				   is_clk ? CDPHY_AFE_BIAS_EN : 0);
		regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_AFE_LANE_ULPS(i),
				   CDPHY_AFE_ULPS_SEL | CDPHY_AFE_ULPS_EN,
				   is_clk ? 0 : CDPHY_AFE_ULPS_EN);
		if (is_clk) {
			regmap_update_bits(cdphy->tx_regmap,
					   CDPHY_TX_AFE_LANE_TURN(i),
					   CDPHY_AFE_TURN_CLK_EN,
					   CDPHY_AFE_TURN_CLK_EN);
			regmap_update_bits(cdphy->tx_regmap,
					   CDPHY_TX_AFE_LANE_OVR(i),
					   CDPHY_AFE_OVR_CLK_MASK, 0);
		}
	}

	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_CB_0, BIT(15), 0);
	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_CB_1, BIT(15), 0);
	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_CB_3, BIT(8) | BIT(9),
			   BIT(8) | BIT(9));
	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_CB_4, BIT(15), 0);
	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_CB_5, BIT(8), 0);
	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_CB_6, BIT(13) | BIT(14),
			   BIT(13) | BIT(14));
	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_CB_7, GENMASK(14, 9), 0);

	/* G301 programs bits [15:12]=1 and [11:8]=6 on active data lanes. */
	for (i = 0; i < CDPHY_MAX_LANES; i++) {
		regmap_update_bits(cdphy->tx_regmap, CDPHY_DLANE_CFG(i),
				   GENMASK(15, 8), 0x1600);
		regmap_update_bits(cdphy->tx_regmap, CDPHY_DLANE_CFG_POST(i),
				   BIT(0), 0);
	}
	regmap_update_bits(cdphy->tx_regmap, CDPHY_CLANE_CFG,
			   GENMASK(15, 12), 0x1000);
	regmap_update_bits(cdphy->tx_regmap, CDPHY_CLANE_CFG_POST, BIT(0), 0);
}

static int dw_cdphy_set_forcetxstop(struct dw_mipi_cdphy *cdphy, bool stop)
{
	if (stop)
		cdphy->ext_ctrl1 |= CDPHY_APB_FORCETXSTOP_MASK;
	else
		cdphy->ext_ctrl1 &= ~CDPHY_APB_FORCETXSTOP_MASK;

	return regmap_write(cdphy->apb_regmap, CDPHY_APB_PHY_EXT_CTRL1,
			    cdphy->ext_ctrl1);
}

static void dw_cdphy_write_lane_timings(struct dw_mipi_cdphy *cdphy, u32 base,
					bool is_clk,
					const struct dw_cdphy_lane_timing *t)
{
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_THSPRPR_REG,
		     is_clk ? t->clane_thsprpr : t->dlane_thsprpr);
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_THSZERO_REG,
		     is_clk ? t->clane_thszero : t->dlane_thszero);
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_THSPRPR_DCO_REG,
		     t->thsprpr_dco);
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_TLPX_REG, t->tlpx);
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_THSTRAIL_REG,
		     is_clk ? t->clane_thstrail : t->dlane_thstrail);
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_THSEXIT_REG, t->thsexit);
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_TWAKEUP_REG,
		     is_clk ? t->clane_twakeup : t->dlane_twakeup);
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_TCLKZERO_REG,
		     t->tclkzero);
	regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_TCLKTRAIL_REG,
		     t->tclktrail);
	if (is_clk) {
		regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_TCLKPRE_REG,
			     t->tclkpre);
		regmap_write(cdphy->tx_regmap, base + CDPHY_LANE_TCLKPOST_REG,
			     t->tclkpost);
	}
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

	ret = regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0,
				 CDPHY_APB_PHY_MODE_CPHY, 0);
	if (ret)
		return ret;

	/* Stock G301 maps submode 2 -> enter ULPS and submode 3 -> exit ULPS. */
	if (submode == 2)
		return dw_cdphy_set_ulps(cdphy, true);
	if (submode == 3)
		return dw_cdphy_set_ulps(cdphy, false);

	return 0;
}

static int dw_dphy_configure_g301(struct phy *phy, union phy_configure_opts *opts)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	struct phy_configure_opts_mipi_dphy *cfg;
	struct dw_cdphy_pll_cfg pll;
	struct dw_cdphy_lane_timing t;
	u32 cfg0, cfg3, cp, ext1, sts = 0;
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

	ret = pll_calc_v2(f_clkin, cfg->hs_clk_rate, false, &pll);
	if (ret)
		return ret;

	dphy_regs_calc(cfg, &t);

	/* Keep PHY in reset + forcetxstopmode while programming PLL and lanes. */
	regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0,
			   CDPHY_APB_PHY_RST_N | CDPHY_APB_SHUTDOWN_N |
			   CDPHY_APB_PHY_MODE_CPHY, 0);
	regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_PPI_CTRL, BIT(0), 0);
	cdphy->ext_ctrl1 = CDPHY_APB_LANE_EN_MASK | CDPHY_APB_DCK_EN |
			   CDPHY_APB_FORCETXSTOP_MASK | CDPHY_APB_CONT_EN;
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PHY_EXT_CTRL1,
		     cdphy->ext_ctrl1);

	dw_cdphy_init_tx_common(cdphy);

	dw_cdphy_write_lane_timings(cdphy, CDPHY_CLANE_TX_BASE, true, &t);
	for (lane = 0; lane < min_t(u32, cfg->lanes, CDPHY_MAX_LANES); lane++)
		dw_cdphy_write_lane_timings(cdphy, CDPHY_DLANE_TX_BASE(lane),
					    false, &t);

	/* Stock synopsys,dw-mipi-cdphy-v2 (pin_swap=0) leaves clk swap=0. */
	regmap_update_bits(cdphy->tx_regmap, CDPHY_CLANE_CTRL,
			   CDPHY_CLANE_EN_MASK, 0);
	regmap_update_bits(cdphy->tx_regmap,
			   CDPHY_CLANE_TX_BASE + CDPHY_LANE_THSPRPR_DCO_REG,
			   CDPHY_CLANE_THSPRPR_DCO_EN, 0);

	cfg0 = CDPHY_APB_PLL_CFG0_BASE;
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG0, cfg0);
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG1, 0x3);
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG2,
		     CDPHY_APB_PLL_CFG2_DEFAULT);

	/* Write fractional and SSC registers before asserting FRAC_UPDATE_EN. */
	cfg3 = FIELD_PREP(CDPHY_PLL_MINT_MASK, pll.mint) |
	       FIELD_PREP(CDPHY_PLL_M_MASK, pll.m) |
	       FIELD_PREP(CDPHY_PLL_N_MASK, pll.n_minus_1) |
	       (pll.frac_en ? CDPHY_PLL_FRAC_EN : 0);
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG3, cfg3);
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG4,
		     FIELD_PREP(CDPHY_PLL_FRAC_DEN_MASK, pll.frac_den));
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG5,
		     FIELD_PREP(CDPHY_PLL_SSC_STEPSIZE_MASK, pll.ssc_stepsize));
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG6,
		     (pll.ssc_en ? CDPHY_PLL_SSC_EN : 0) |
		     FIELD_PREP(CDPHY_PLL_SSC_PEAK_MASK, pll.ssc_peak));
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG7,
		     FIELD_PREP(CDPHY_PLL_FRAC_QUOT_MASK, pll.frac_quot) |
		     FIELD_PREP(CDPHY_PLL_FRAC_REM_MASK, pll.frac_rem));
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CFG3,
		     cfg3 | CDPHY_PLL_FRAC_UPDATE_EN);

	cp = FIELD_PREP(CDPHY_PLL_VCO_CNTRL_MASK, pll.band->vco_cntrl) |
	     FIELD_PREP(CDPHY_PLL_P_CNTRL_MASK, pll.band->p) |
	     FIELD_PREP(CDPHY_PLL_PROP_CNTRL_MASK, pll.band->prop_cntrl) |
	     FIELD_PREP(CDPHY_PLL_INT_CNTRL_MASK, pll.band->int_cntrl) |
	     FIELD_PREP(CDPHY_PLL_GMP_CNTRL_MASK, pll.band->gmp_cntrl) |
	     FIELD_PREP(CDPHY_PLL_CPBIAS_CNTRL_MASK, pll.band->cpbias_cntrl);
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PLL_CP, cp);

	ext1 = CDPHY_APB_LANE_EN_MASK | CDPHY_APB_DCK_EN |
	       CDPHY_APB_FORCETXSTOP_MASK |
	       FIELD_PREP(CDPHY_APB_TXDATAWIDTHHS_MASK,
			  CDPHY_APB_TXDATAWIDTHHS_16BIT) |
	       CDPHY_APB_CONT_EN;
	cdphy->ext_ctrl1 = ext1;
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PHY_EXT_CTRL1, ext1);

	scoped_guard(mutex, &dw_cdphy_cb_lock) {
		if (!cdphy->is_primary && dw_cdphy_shared_cb_ctrl_val) {
			regmap_write(cdphy->tx_regmap, CDPHY_TX_READY_OVR,
				     dw_cdphy_shared_cb_ctrl_val);
			regmap_update_bits(cdphy->tx_regmap, CDPHY_TX_CB_7,
					   GENMASK(14, 11), GENMASK(14, 11));
		}
	}

	/* Non-24x LPTX override recovery applies on ULPS resume, never cold boot. */
	if (cdphy->non24x_fix && cdphy->ulps_active) {
		dw_cdphy_set_forcetxstop(cdphy, false);
		dw_cdphy_lptx_en_pon_ovr(cdphy, true);
		dw_cdphy_lptx_din_ovr_val(cdphy, false, false);
		dw_cdphy_lptx_din_ovr_en(cdphy, true);
		dw_cdphy_turndisable_ovr(cdphy, true);
		usleep_range(430, 450);
	}

	regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0,
			   CDPHY_APB_SHUTDOWN_N, CDPHY_APB_SHUTDOWN_N);
	regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0,
			   CDPHY_APB_PHY_RST_N, CDPHY_APB_PHY_RST_N);

	if (cdphy->non24x_fix && cdphy->ulps_active) {
		dw_cdphy_lptx_din_ovr_val(cdphy, true, false);
		usleep_range(215, 230);
		dw_cdphy_lptx_din_ovr_val(cdphy, true, true);
		usleep_range(215, 230);
		dw_cdphy_set_forcetxstop(cdphy, true);
		usleep_range(50, 60);
	}

	ret = regmap_read_poll_timeout(cdphy->apb_regmap, CDPHY_APB_PHY_STS,
				       sts, sts & CDPHY_APB_PHY_READY,
				       CDPHY_READY_POLL_US,
				       CDPHY_READY_TIMEOUT_US);
	if (ret) {
		dev_err(cdphy->dev, "G301 phy_ready timeout (sts=0x%08x)\n", sts);
		return ret;
	}
	ret = regmap_read_poll_timeout(cdphy->apb_regmap, CDPHY_APB_PHY_STS,
				       sts, sts & CDPHY_APB_PLL_LOCK,
				       CDPHY_READY_POLL_US,
				       CDPHY_READY_TIMEOUT_US);
	if (ret) {
		dev_err(cdphy->dev, "G301 pll_lock timeout (sts=0x%08x)\n", sts);
		return ret;
	}

	regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PLL_CFG0,
			   CDPHY_APB_PLL_CLKSEL_MASK,
			   FIELD_PREP(CDPHY_APB_PLL_CLKSEL_MASK, 1));

	cdphy->dphy_cfg = *cfg;
	cdphy->pll = pll;
	cdphy->timing = t;
	cdphy->lanes = cfg->lanes;
	cdphy->configured = true;
	if (cdphy->powered)
		dw_cdphy_set_forcetxstop(cdphy, false);
	return 0;
}

static int dw_dphy_power_on_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	u32 sts = 0, ext1 = 0, ulps = 0, ulps_ovr = 0;
	int ret;

	if (!cdphy)
		return -EINVAL;

	guard(mutex)(&cdphy->lock);

	dw_cdphy_clear_overrides(cdphy);

	ret = regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0,
				 CDPHY_APB_PHY_RST_N | CDPHY_APB_SHUTDOWN_N,
				 CDPHY_APB_PHY_RST_N | CDPHY_APB_SHUTDOWN_N);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(cdphy->apb_regmap, CDPHY_APB_PHY_STS,
				       sts, sts & CDPHY_APB_PHY_READY,
				       CDPHY_READY_POLL_US,
				       CDPHY_READY_TIMEOUT_US);
	if (ret) {
		dev_err(cdphy->dev, "G301 phy_ready timeout (sts=0x%08x)\n", sts);
		return ret;
	}

	ret = regmap_read_poll_timeout(cdphy->apb_regmap, CDPHY_APB_PHY_STS,
				       sts, sts & CDPHY_APB_PLL_LOCK,
				       CDPHY_READY_POLL_US,
				       CDPHY_READY_TIMEOUT_US);
	if (ret) {
		dev_err(cdphy->dev, "G301 pll_lock timeout (sts=0x%08x)\n", sts);
		return ret;
	}

	/* Route PLL clock and release forcetxstopmode after lock. */
	ret = regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PLL_CFG0,
				 CDPHY_APB_PLL_CLKSEL_MASK,
				 FIELD_PREP(CDPHY_APB_PLL_CLKSEL_MASK, 1));
	if (ret)
		return ret;

	ret = dw_cdphy_set_forcetxstop(cdphy, false);
	if (ret)
		return ret;

	cdphy->powered = true;
	scoped_guard(mutex, &dw_cdphy_cb_lock) {
		if (!dw_cdphy_shared_cb_ctrl_val) {
			u32 rdy_sts = 0;

			regmap_read(cdphy->tx_regmap, CDPHY_G301_READY_STS, &rdy_sts);
			if (rdy_sts) {
				dw_cdphy_shared_cb_ctrl_val = rdy_sts;
				cdphy->is_primary = true;
			}
		}
	}
	regmap_read(cdphy->apb_regmap, CDPHY_APB_PHY_EXT_CTRL1, &ext1);
	regmap_read(cdphy->tx_regmap, CDPHY_TX_GLB_ULPS, &ulps);
	regmap_read(cdphy->tx_regmap, CDPHY_TX_GLB_ULPS_OVR, &ulps_ovr);
	dev_dbg(cdphy->dev,
		"G301 ext1=0x%08x cached=0x%08x ulps=0x%08x ovr=0x%08x\n",
		ext1, cdphy->ext_ctrl1, ulps, ulps_ovr);
	dev_info(cdphy->dev, "G301 D-PHY powered on (lanes=%u sts=0x%08x)\n",
		 cdphy->lanes, sts);
	return 0;
}

static int dw_dphy_power_off_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	int ret;

	if (!cdphy)
		return -EINVAL;

	guard(mutex)(&cdphy->lock);

	dw_cdphy_set_forcetxstop(cdphy, true);
	regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PLL_CFG0,
			   CDPHY_APB_PLL_CLKSEL_MASK, 0);

	ret = regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0,
				 CDPHY_APB_PHY_RST_N | CDPHY_APB_SHUTDOWN_N, 0);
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

static void dw_cdphy_cb_cleanup(void *data)
{
	struct dw_mipi_cdphy *cdphy = data;

	guard(mutex)(&dw_cdphy_cb_lock);
	if (cdphy->is_primary)
		dw_cdphy_shared_cb_ctrl_val = 0;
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

	cdphy->pllref = devm_clk_get(dev, "pllref");
	if (IS_ERR(cdphy->pllref))
		return dev_err_probe(dev, PTR_ERR(cdphy->pllref), "missing pllref clock\n");

	of_property_read_u32(dev->of_node, "is_cphy", &is_cphy);
	cdphy->is_cphy = is_cphy != 0;
	cdphy->non24x_fix = of_property_read_bool(dev->of_node, "non24x_fix");

	platform_set_drvdata(pdev, cdphy);

	ret = devm_add_action_or_reset(dev, dw_cdphy_cb_cleanup, cdphy);
	if (ret)
		return ret;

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
