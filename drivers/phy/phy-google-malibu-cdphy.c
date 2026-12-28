// SPDX-License-Identifier: GPL-2.0 AND MIT
/*
 * Synopsys DesignWare MIPI C/D-PHY G301 in the Google Tensor G6 (Malibu).
 * Only D-PHY mode is supported.
 *
 * The register layout and the setup sequence are from the vsi-drm driver in
 * Google's kernel (phy/synopsys/dw-mipi-cdphy-g301.c):
 * Copyright (c) 2020 Synopsys, Inc. and/or its affiliates.
 *
 * The PLL and lane timing calculations are from
 * phy/synopsys/dw-mipi-cdphy-g301-clock-calc.c there, under the MIT license:
 * Copyright (c) 2023 Google Inc.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-mipi-dphy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

#define CDPHY_MAX_LANES			4
/* Four data lanes and the clock lane, which is AFE lane 2 */
#define CDPHY_AFE_LANES			5
#define CDPHY_AFE_CLK_LANE		2
#define CDPHY_READY_TIMEOUT_US		150000
#define CDPHY_READY_POLL_US		50

/* "cdphy-tx" registers */
#define PPI_STARTUP_RW_COMMON_DPHY_2	0x3008
#define PPI_STARTUP_RW_COMMON_DPHY_3	0x300c
#define PPI_STARTUP_RW_COMMON_DPHY_6	0x3018
#define PPI_STARTUP_RW_COMMON_DPHY_A	0x3028
#define PPI_STARTUP_RW_COMMON_DPHY_10	0x3040
#define PPI_STARTUP_RW_COMMON_STARTUP_1_1 0x3044
#define PPI_CALIBCTRL_RW_COMMON_BG_0	0x3098

#define PPI_RW_LPDCOCAL_TIMEBASE	0x3804
#define PPI_RW_LPDCOCAL_NREF		0x3808
#define PPI_RW_LPDCOCAL_NREF_RANGE	0x380c
#define PPI_RW_LPDCOCAL_TWAIT_CONFIG	0x3814
#define LPDCOCAL_TWAIT_COARSE		GENMASK(8, 0)
#define LPDCOCAL_TWAIT_PON		GENMASK(15, 9)
#define PPI_RW_LPDCOCAL_VT_CONFIG	0x3818
#define LPDCOCAL_USE_IDEAL_NREF		BIT(1)
#define LPDCOCAL_VT_NREF_RANGE		GENMASK(6, 2)
#define LPDCOCAL_TWAIT_FINE		GENMASK(15, 7)
#define PPI_RW_LPDCOCAL_COARSE_CFG	0x3820
#define PPI_RW_HSTX_FIFO_CFG		0x38d0
#define HSTX_FIFO_TXDATATRANSFERENHS_SEL BIT(0)
#define PPI_RW_COMMON_CFG		0x38d8
#define PPI_RW_TERMCAL_CFG_0		0x3900
#define PPI_RW_PLL_STARTUP_CFG_0	0x3980
#define PPI_RW_PLL_STARTUP_CFG_1	0x3984
#define PPI_RW_PLL_STARTUP_CFG_2	0x3988

/* CORE_DIG_IOCTRL_RW_DPHY_PPI_LANEn_OVR_0_8 */
#define DPHY_PPI_LANE_OVR_0_8(n)	(0x4020 + (n) * 0x800)
#define PPI_LANE_TURN_OVR_EN		GENMASK(4, 3)
/* CORE_DIG_IOCTRL_RW_AFE_LANEn_CTRL_2_x */
#define AFE_LANE_CTRL_2_2(n)		(0x4088 + (n) * 0x800)
#define AFE_LANE_SEL_LANE_CFG		BIT(0)
#define AFE_LANE_CTRL_2_3(n)		(0x408c + (n) * 0x800)
#define AFE_LANE_HSTX_SEL_PHASE0	BIT(4)
#define AFE_LANE_HSTX_SEL_CLKLB		BIT(8)
#define AFE_LANE_LPTX_DIN_OVR_VAL	GENMASK(10, 9)
#define AFE_LANE_CTRL_2_4(n)		(0x4090 + (n) * 0x800)
#define AFE_LANE_LPTX_DIN_OVR_EN	GENMASK(7, 6)
#define AFE_LANE_CTRL_2_7(n)		(0x409c + (n) * 0x800)
#define AFE_LANE_LPTX_PON_OVR_VAL	GENMASK(3, 0)
#define AFE_LANE_LPRX_PON_OVR_EN	GENMASK(7, 6)
#define AFE_LANE_CTRL_2_8(n)		(0x40a0 + (n) * 0x800)
#define AFE_LANE_LPRX_PON_OVR_VAL	GENMASK(3, 0)
#define AFE_LANE_LPTX_PON_OVR_EN	GENMASK(7, 6)

/* CORE_DIG_IOCTRL_RW_AFE_CB_CTRL_2_x */
#define AFE_CB_CTRL_2_0			0x7080
#define AFE_CB_DCO_CLK90_EN_OVR_VAL	BIT(15)
#define AFE_CB_CTRL_2_1			0x7084
#define AFE_CB_DCO_CLK0_EN_OVR_VAL	BIT(15)
#define AFE_CB_CTRL_2_3			0x708c
#define AFE_CB_DCO_CLK_EN_OVR_EN	GENMASK(9, 8)
#define AFE_CB_CTRL_2_4			0x7090
#define AFE_CB_CAL_SINK_EN_OVR_VAL	BIT(15)
#define AFE_CB_CTRL_2_5			0x7094
#define AFE_CB_SEL_45OHM_50OHM		BIT(8)
#define AFE_CB_CTRL_2_6			0x7098
#define AFE_CB_DCO_EN_OVR_EN		GENMASK(14, 13)
#define AFE_CB_CTRL_2_7			0x709c
#define AFE_CB_DCO_EN_OVR_VAL		GENMASK(10, 9)
#define AFE_CB_SETR_OVR_EN		GENMASK(14, 11)
#define AFE_CB_CTRL_2_8			0x70a0
/* CORE_DIG_IOCTRL_R_AFE_CB_CTRL_2_15 */
#define AFE_CB_CTRL_R_2_15		0x70bc

/* CORE_DIG_ANACTRL_RW_COMMON_ANACTRL_x */
#define COMMON_ANACTRL_0		0x73c0
#define ANACTRL_CB_LP_DCO_EN_DLY	GENMASK(7, 2)
#define COMMON_ANACTRL_2		0x73c8
#define ANACTRL_GLOBAL_ULPS_OVR		GENMASK(13, 12)

/* CORE_DIG_DLANE_n_RW_x, with the clock lane after the data lanes */
#define DLANE_CLK			CDPHY_MAX_LANES
#define DLANE_CFG_0(n)			(0xc000 + (n) * 0x800)
#define DLANE_CFG_0_PIN_SWAP		GENMASK(1, 0)
#define DLANE_LP_0(n)			(0xc100 + (n) * 0x800)
#define DLANE_LP_0_TTAGO		GENMASK(11, 8)
#define DLANE_LP_0_ITMINRX		GENMASK(15, 12)
#define DLANE_LP_2(n)			(0xc108 + (n) * 0x800)
#define DLANE_LP_2_FILTER_INPUT_SAMPLING BIT(0)
#define DLANE_HS_TX(n, reg)		(0xc400 + (n) * 0x800 + (reg) * 4)

/* APB register bank */
#define CDPHY_APB_PLL_CFG0			0x00
#define CDPHY_APB_PLL_CLKSEL_MASK	GENMASK(2, 1)
#define PLL_CFG0_OPMODE			GENMASK(8, 4)
#define PLL_CFG0_CLKOUTEN_LEFT		BIT(27)
#define PLL_CFG1			0x04
#define PLL_CFG2			0x08
#define PLL_CFG2_TH1			GENMASK(13, 4)
#define PLL_CFG2_TH2			GENMASK(21, 14)
#define PLL_CFG2_TH3			GENMASK(29, 22)
#define PLL_CFG3			0x0c
#define PLL_CFG3_MINT			GENMASK(11, 0)
#define PLL_CFG3_M			GENMASK(23, 12)
#define PLL_CFG3_N			GENMASK(29, 24)
#define PLL_CFG3_FRACN_CFG_UPDATE_EN	BIT(30)
#define PLL_CFG3_FRACN_EN		BIT(31)
#define PLL_CFG4			0x10
#define PLL_CFG4_FRAC_DEN		GENMASK(15, 0)
#define PLL_CFG5			0x14
#define PLL_CFG6			0x18
#define PLL_CFG7			0x1c
#define PLL_CFG7_FRAC_QUOT		GENMASK(15, 0)
#define PLL_CP				0x20
#define PLL_CP_VCO_CNTRL_0_2		GENMASK(2, 0)
#define PLL_CP_VCO_CNTRL_3_5		GENMASK(5, 3)
#define PLL_CP_PROP_CNTRL		GENMASK(11, 6)
#define PLL_CP_INT_CNTRL		GENMASK(17, 12)
#define PLL_CP_GMP_CNTRL		GENMASK(19, 18)
#define PLL_CP_CPBIAS_CNTRL		GENMASK(26, 20)
#define PHY_STS				0x24
#define PHY_STS_PHY_READY		BIT(0)
#define PHY_STS_PLL_LOCK		BIT(1)
#define CDPHY_APB_PHY_CTRL0			0x28
#define CDPHY_APB_PHY_RST_N		BIT(0)
#define CDPHY_APB_SHUTDOWN_N		BIT(1)
#define PHY_CTRL0_PHY_MODE_CPHY		BIT(8)
#define CDPHY_APB_PHY_EXT_CTRL1		0x30
/* ENABLE and FORCETXSTOPMODE cover the data lanes and the clock lane */
#define PHY_EXT1_ENABLE			GENMASK(4, 0)
#define CDPHY_APB_FORCETXSTOP_MASK	GENMASK(11, 7)
#define PHY_EXT1_TXDATAWIDTHHS		GENMASK(23, 16)
#define PHY_EXT1_TXDATAWIDTHHS_16BIT	0x55
#define PHY_EXT1_CONT_EN		BIT(28)

#define CDPHY_MIN_MBPS			80
#define CDPHY_MAX_MBPS			4500
#define PLL_LOOP_COMP_MIN_KHZ		19200
#define PLL_LOOP_COMP_MAX_KHZ		64000
#define PLL_VCO_OSC_MIN_KHZ		2000000
#define PLL_VCO_OSC_MAX_KHZ		4500000

/* Times in ps, except the register values for the 4.77 ns low-power DCO */
#define T_LP_DCO			4770
#define T_LPX				55000
#define T_LPX_FALL_DELAY		12500
#define T_CLK_PREPARE			73150
#define T_CLK_PREPARE_ZERO		300000
#define T_CLK_TRAIL			60000
#define HS_TX_TLPTXOVERLAP		2
#define HS_TX_TLPX_DCO			11
#define HS_TX_CLK_THSPRPR_DCO		17
#define HS_TX_TLP11_DCO			52
#define HS_TX_THSEXIT_DCO		23
#define DPHY_D2A_HS_TX_DELAY		3

struct cdphy_vco_band {
	u32 min_khz;
	u32 max_khz;
	u8 log2_p;
	u8 vco_cntrl;
	u8 cpbias_cntrl;
};

/* pll_charge_pump_table; the other charge pump settings never change */
static const struct cdphy_vco_band cdphy_vco_bands[] = {
	{ 1706250, 2250000, 0, 0, 0 },
	{ 1413750, 1793750, 0, 0, 0 },
	{ 1170000, 1486260, 0, 3, 0 },
	{  975000, 1230000, 0, 7, 16 },
	{  853125, 1025000, 1, 0, 0 },
	{  706875,  896875, 1, 0, 0 },
	{  585000,  743125, 1, 3, 0 },
	{  487500,  615000, 1, 7, 16 },
	{  426560,  512500, 2, 0, 0 },
	{  353400,  484400, 2, 0, 0 },
	{  292500,  371500, 2, 3, 0 },
	{  243750,  307500, 2, 7, 16 },
	{  213300,  256250, 3, 0, 0 },
	{  176720,  224200, 3, 0, 0 },
	{  146250,  185780, 3, 3, 0 },
	{  121880,  153750, 3, 7, 16 },
	{  106640,  125120, 4, 0, 0 },
	{   88360,  112100, 4, 0, 0 },
	{   73130,   92900, 4, 3, 0 },
	{   60930,   76870, 4, 7, 16 },
	{   53320,   64000, 5, 0, 0 },
	{   44180,   56000, 5, 0, 0 },
	{   40000,   46440, 5, 3, 0 },
};

struct cdphy_pll_cfg {
	const struct cdphy_vco_band *band;
	u32 n;
	u32 m;
	u32 mint;
	u32 frac_quot;
	bool frac_en;
};

/* DLANE_HS_TX register numbers */
enum cdphy_hs_tx_reg {
	HS_TX_0_THSTRAIL = 0,
	HS_TX_1_THSZERO = 1,
	HS_TX_2_TCLKPRE = 2,
	HS_TX_3_TLPTXOVERLAP = 3,
	HS_TX_4_TLPX_DCO = 4,
	HS_TX_5_THSTRAIL_DCO = 5,
	HS_TX_6_TLP11END_DCO = 6,
	HS_TX_8_TCLKPOST = 8,
	HS_TX_9_THSPRPR_DCO = 9,
	HS_TX_10_TLP11INIT_DCO = 10,
	HS_TX_12_THSEXIT_DCO = 12,
};

/* The timings that depend on the lane type or the data rate */
struct cdphy_lane_timing {
	u16 thstrail;
	u16 thszero;
	u16 thstrail_dco;
	u16 thsprpr_dco;
};

struct cdphy_timing {
	struct cdphy_lane_timing clk;
	struct cdphy_lane_timing data;
	u16 tclkpost;
};

struct dw_mipi_cdphy {
	struct device *dev;
	struct clk *pllref;
	struct regmap *tx_regmap;
	struct regmap *apb_regmap;
	/* Serializes the PHY operations. */
	struct mutex lock;
	u32 ext_ctrl1;
	bool is_primary;
	bool non24x_fix;
	bool powered;
};

/*
 * Calibration result of the PHY that came up first, for the other one.
 * Zero until then.
 */
static u32 cdphy_shared_cb_ctrl;
static DEFINE_MUTEX(cdphy_shared_cb_lock);

static const struct regmap_config cdphy_tx_regmap_cfg = {
	.name = "cdphy-tx",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x17ffc,
};

static const struct regmap_config cdphy_apb_regmap_cfg = {
	.name = "cdphy-apb",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x7fc,
};

static const struct cdphy_vco_band *cdphy_find_band(u32 out_khz)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cdphy_vco_bands); i++) {
		const struct cdphy_vco_band *band = &cdphy_vco_bands[i];
		u32 osc_khz = out_khz << (band->log2_p + 1);

		if (in_range(out_khz, band->min_khz,
			     band->max_khz - band->min_khz + 1) &&
		    osc_khz >= PLL_VCO_OSC_MIN_KHZ &&
		    osc_khz <= PLL_VCO_OSC_MAX_KHZ)
			return band;
	}

	return NULL;
}

/*
 *         1/n         m or mint.frac         1/p         *2
 * pllref ----> vco_in --------------> osc ------> out ------> data rate
 */
static int cdphy_pll_calc(u32 ref_khz, u32 mbps, struct cdphy_pll_cfg *pll)
{
	u32 n, in_khz, osc_khz, m2;

	if (mbps < CDPHY_MIN_MBPS || mbps > CDPHY_MAX_MBPS)
		return -EINVAL;

	n = max(DIV_ROUND_UP(ref_khz, PLL_LOOP_COMP_MAX_KHZ), 1U);
	if (n > 16 || ref_khz % n || ref_khz / n < PLL_LOOP_COMP_MIN_KHZ)
		return -EINVAL;

	pll->band = cdphy_find_band(mbps * 500);
	if (!pll->band)
		return -ERANGE;

	in_khz = ref_khz / n;
	osc_khz = mbps * 1000 << pll->band->log2_p;
	/* The multiplier in steps of 0.5 */
	m2 = osc_khz * 2 / in_khz;

	pll->n = n - 1;
	pll->frac_en = osc_khz % in_khz;
	if (pll->frac_en) {
		pll->m = 0;
		pll->mint = m2 - 32;
		pll->frac_quot = (osc_khz * 2 % in_khz << 15) / in_khz;
	} else {
		pll->m = m2 - 32;
		pll->mint = 0;
		pll->frac_quot = 0;
	}

	return 0;
}

static void cdphy_lane_trail_calc(struct cdphy_lane_timing *t, u32 trail,
				  u32 word_clk)
{
	t->thstrail = DIV_ROUND_UP(trail, word_clk) - 1 + DPHY_D2A_HS_TX_DELAY;
	t->thstrail_dco = DIV_ROUND_CLOSEST((DPHY_D2A_HS_TX_DELAY - 1) * word_clk +
					    trail - 4 * T_LP_DCO, T_LP_DCO) - 1;
}

/* All times are in ps. */
static void cdphy_timing_calc(u32 mbps, struct cdphy_timing *t)
{
	u32 ui = DIV_ROUND_CLOSEST(1000000, mbps);
	u32 word_clk = 8 * ui;
	u32 eot = 105000 + 12 * ui;
	u32 hs_prepare, hs_prepare_zero, hs_trail, clk_zero, clk_post;

	hs_prepare = DIV_ROUND_CLOSEST((125000 + 10 * ui) * 11, 20);
	hs_prepare_zero = 145000 + 10 * ui;
	hs_trail = max(8 * ui, 60000 + 4 * ui);
	clk_zero = DIV_ROUND_CLOSEST((T_CLK_PREPARE_ZERO - T_CLK_PREPARE) * 11, 10);
	clk_post = DIV_ROUND_CLOSEST((60000 + 52 * ui) * 11, 10);

	cdphy_lane_trail_calc(&t->clk, DIV_ROUND_CLOSEST(T_CLK_TRAIL + eot, 2),
			      word_clk);
	t->clk.thszero = DIV_ROUND_UP(T_LPX + T_CLK_PREPARE + clk_zero +
				      5 * T_LP_DCO - 3 * word_clk, word_clk) - 1;
	t->clk.thsprpr_dco = HS_TX_CLK_THSPRPR_DCO;
	t->tclkpost = DIV_ROUND_UP(clk_post, word_clk) - 3;

	cdphy_lane_trail_calc(&t->data, DIV_ROUND_CLOSEST(hs_trail + eot, 2),
			      word_clk);
	t->data.thszero = DIV_ROUND_UP(T_LPX + hs_prepare_zero + 5 * T_LP_DCO -
				       3 * word_clk, word_clk) - 1;
	t->data.thsprpr_dco = DIV_ROUND_UP(T_LPX_FALL_DELAY + hs_prepare,
					   T_LP_DCO) - 1;
}

static void cdphy_write_lane_timing(struct dw_mipi_cdphy *cdphy,
				    unsigned int lane,
				    const struct cdphy_lane_timing *t)
{
	const struct reg_sequence seq[] = {
		{ DLANE_HS_TX(lane, HS_TX_0_THSTRAIL), t->thstrail },
		{ DLANE_HS_TX(lane, HS_TX_1_THSZERO), t->thszero },
		{ DLANE_HS_TX(lane, HS_TX_3_TLPTXOVERLAP), HS_TX_TLPTXOVERLAP },
		{ DLANE_HS_TX(lane, HS_TX_4_TLPX_DCO), HS_TX_TLPX_DCO },
		{ DLANE_HS_TX(lane, HS_TX_5_THSTRAIL_DCO), t->thstrail_dco },
		{ DLANE_HS_TX(lane, HS_TX_6_TLP11END_DCO), HS_TX_TLP11_DCO },
		{ DLANE_HS_TX(lane, HS_TX_9_THSPRPR_DCO), t->thsprpr_dco },
		{ DLANE_HS_TX(lane, HS_TX_10_TLP11INIT_DCO), HS_TX_TLP11_DCO },
		{ DLANE_HS_TX(lane, HS_TX_12_THSEXIT_DCO), HS_TX_THSEXIT_DCO },
	};

	regmap_multi_reg_write(cdphy->tx_regmap, seq, ARRAY_SIZE(seq));
}

/* The counts are for the 38.4 MHz configuration clock. */
static const struct reg_sequence cdphy_common_seq[] = {
	{ PPI_STARTUP_RW_COMMON_DPHY_2, 3 },		/* RCAL_ADDR */
	{ PPI_STARTUP_RW_COMMON_DPHY_3, 38 },		/* PLL_START_ADDR */
	{ PPI_STARTUP_RW_COMMON_DPHY_6, 16 },		/* LP_DCO_CAL_ADDR */
	{ PPI_STARTUP_RW_COMMON_DPHY_A, 33 },		/* HIBERNATE_ADDR */
	{ PPI_STARTUP_RW_COMMON_DPHY_10, 47 },		/* PHY_READY_ADDR */
	{ PPI_STARTUP_RW_COMMON_STARTUP_1_1, 563 },	/* PHY_READY_DLY */
	{ PPI_CALIBCTRL_RW_COMMON_BG_0, 500 },		/* BG_MAX_COUNTER */
	{ PPI_RW_LPDCOCAL_TIMEBASE, 153 },
	{ PPI_RW_LPDCOCAL_NREF, 800 },
	{ PPI_RW_LPDCOCAL_NREF_RANGE, 27 },
	{ PPI_RW_LPDCOCAL_TWAIT_CONFIG,
	  FIELD_PREP_CONST(LPDCOCAL_TWAIT_PON, 127) |
	  FIELD_PREP_CONST(LPDCOCAL_TWAIT_COARSE, 47) },
	{ PPI_RW_LPDCOCAL_VT_CONFIG,
	  FIELD_PREP_CONST(LPDCOCAL_TWAIT_FINE, 47) |
	  FIELD_PREP_CONST(LPDCOCAL_VT_NREF_RANGE, 27) |
	  LPDCOCAL_USE_IDEAL_NREF },
	{ PPI_RW_LPDCOCAL_COARSE_CFG, 1 },		/* NCOARSE_START */
	{ PPI_RW_TERMCAL_CFG_0, 38 },			/* TERMCAL_TIMER */
	{ PPI_RW_PLL_STARTUP_CFG_0, 383 },		/* PLL_RST_TIME */
	{ PPI_RW_PLL_STARTUP_CFG_1, 191 },		/* PLL_GEAR_SHIFT_TIME */
	{ PPI_RW_PLL_STARTUP_CFG_2, 0 },		/* PLL_LOCK_DET_TIME */
	{ PPI_RW_COMMON_CFG, 3 },			/* CFG_CLK_DIV_FACTOR: 8 */
};

static void cdphy_init_common(struct dw_mipi_cdphy *cdphy)
{
	struct regmap *tx = cdphy->tx_regmap;
	unsigned int i;

	regmap_update_bits(tx, COMMON_ANACTRL_0, ANACTRL_CB_LP_DCO_EN_DLY,
			   ANACTRL_CB_LP_DCO_EN_DLY);
	regmap_clear_bits(tx, COMMON_ANACTRL_2, ANACTRL_GLOBAL_ULPS_OVR);
	regmap_multi_reg_write(tx, cdphy_common_seq, ARRAY_SIZE(cdphy_common_seq));

	for (i = 0; i < CDPHY_AFE_LANES; i++) {
		bool is_clk = i == CDPHY_AFE_CLK_LANE;

		regmap_update_bits(tx, AFE_LANE_CTRL_2_2(i), AFE_LANE_SEL_LANE_CFG,
				   is_clk ? AFE_LANE_SEL_LANE_CFG : 0);
		regmap_update_bits(tx, AFE_LANE_CTRL_2_3(i),
				   AFE_LANE_HSTX_SEL_CLKLB | AFE_LANE_HSTX_SEL_PHASE0,
				   is_clk ? 0 : AFE_LANE_HSTX_SEL_PHASE0);
	}

	/* Keep the receivers of the clock lane off. */
	regmap_set_bits(tx, AFE_LANE_CTRL_2_7(CDPHY_AFE_CLK_LANE),
			AFE_LANE_LPRX_PON_OVR_EN);
	regmap_clear_bits(tx, AFE_LANE_CTRL_2_8(CDPHY_AFE_CLK_LANE),
			  AFE_LANE_LPRX_PON_OVR_VAL);

	/* Keep the oscillator of the transmit loopback off. */
	regmap_clear_bits(tx, AFE_CB_CTRL_2_0, AFE_CB_DCO_CLK90_EN_OVR_VAL);
	regmap_clear_bits(tx, AFE_CB_CTRL_2_1, AFE_CB_DCO_CLK0_EN_OVR_VAL);
	regmap_set_bits(tx, AFE_CB_CTRL_2_3, AFE_CB_DCO_CLK_EN_OVR_EN);
	regmap_clear_bits(tx, AFE_CB_CTRL_2_4, AFE_CB_CAL_SINK_EN_OVR_VAL);
	regmap_clear_bits(tx, AFE_CB_CTRL_2_5, AFE_CB_SEL_45OHM_50OHM);
	regmap_set_bits(tx, AFE_CB_CTRL_2_6, AFE_CB_DCO_EN_OVR_EN);
	regmap_clear_bits(tx, AFE_CB_CTRL_2_7,
			  AFE_CB_DCO_EN_OVR_VAL | AFE_CB_SETR_OVR_EN);

	for (i = 0; i < CDPHY_MAX_LANES; i++) {
		regmap_update_bits(tx, DLANE_LP_0(i),
				   DLANE_LP_0_ITMINRX | DLANE_LP_0_TTAGO,
				   FIELD_PREP(DLANE_LP_0_ITMINRX, 1) |
				   FIELD_PREP(DLANE_LP_0_TTAGO, 6));
		regmap_clear_bits(tx, DLANE_LP_2(i), DLANE_LP_2_FILTER_INPUT_SAMPLING);
	}
	regmap_update_bits(tx, DLANE_LP_0(DLANE_CLK), DLANE_LP_0_ITMINRX,
			   FIELD_PREP(DLANE_LP_0_ITMINRX, 1));
	regmap_clear_bits(tx, DLANE_LP_2(DLANE_CLK), DLANE_LP_2_FILTER_INPUT_SAMPLING);
	/* Only the first version of the PHY has the clock pins swapped. */
	regmap_clear_bits(tx, DLANE_CFG_0(DLANE_CLK), DLANE_CFG_0_PIN_SWAP);
}

static void cdphy_write_pll(struct dw_mipi_cdphy *cdphy,
			    const struct cdphy_pll_cfg *pll)
{
	u32 cfg3 = FIELD_PREP(PLL_CFG3_MINT, pll->mint) |
		   FIELD_PREP(PLL_CFG3_M, pll->m) |
		   FIELD_PREP(PLL_CFG3_N, pll->n) |
		   (pll->frac_en ? PLL_CFG3_FRACN_EN : 0);
	const struct reg_sequence seq[] = {
		/* CLKSEL stays 0 until the PLL has locked. */
		{ CDPHY_APB_PLL_CFG0, FIELD_PREP(PLL_CFG0_OPMODE, 16) | PLL_CFG0_CLKOUTEN_LEFT },
		{ PLL_CFG1, 3 },
		{ PLL_CFG2, FIELD_PREP(PLL_CFG2_TH1, 1) |
			    FIELD_PREP(PLL_CFG2_TH2, 255) |
			    FIELD_PREP(PLL_CFG2_TH3, 3) },
		{ PLL_CFG3, cfg3 },
		{ PLL_CFG4, FIELD_PREP(PLL_CFG4_FRAC_DEN, pll->frac_en) },
		/* No spread spectrum */
		{ PLL_CFG5, 0 },
		{ PLL_CFG6, 0 },
		{ PLL_CFG7, FIELD_PREP(PLL_CFG7_FRAC_QUOT, pll->frac_quot) },
		{ PLL_CFG3, cfg3 | PLL_CFG3_FRACN_CFG_UPDATE_EN },
		{ PLL_CP, FIELD_PREP(PLL_CP_VCO_CNTRL_0_2, pll->band->vco_cntrl) |
			  FIELD_PREP(PLL_CP_VCO_CNTRL_3_5, pll->band->log2_p) |
			  FIELD_PREP(PLL_CP_PROP_CNTRL, 16) |
			  FIELD_PREP(PLL_CP_INT_CNTRL, 8) |
			  FIELD_PREP(PLL_CP_GMP_CNTRL, 1) |
			  FIELD_PREP(PLL_CP_CPBIAS_CNTRL, pll->band->cpbias_cntrl) },
	};

	regmap_multi_reg_write(cdphy->apb_regmap, seq, ARRAY_SIZE(seq));
}

static int cdphy_wait_locked(struct dw_mipi_cdphy *cdphy)
{
	u32 mask = PHY_STS_PHY_READY | PHY_STS_PLL_LOCK;
	u32 sts = 0;
	int ret;

	ret = regmap_read_poll_timeout(cdphy->apb_regmap, PHY_STS, sts,
				       (sts & mask) == mask, CDPHY_READY_POLL_US,
				       CDPHY_READY_TIMEOUT_US);
	if (ret) {
		dev_err(cdphy->dev, "PHY not ready or PLL not locked (status 0x%08x)\n",
			sts);
		return ret;
	}

	return regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PLL_CFG0,
				  CDPHY_APB_PLL_CLKSEL_MASK,
				  FIELD_PREP(CDPHY_APB_PLL_CLKSEL_MASK, 1));
}

static int dw_cdphy_set_forcetxstop(struct dw_mipi_cdphy *cdphy, bool stop)
{
	u32 val = cdphy->ext_ctrl1;
	int ret;

	if (stop)
		val |= CDPHY_APB_FORCETXSTOP_MASK;
	else
		val &= ~CDPHY_APB_FORCETXSTOP_MASK;

	ret = regmap_write(cdphy->apb_regmap, CDPHY_APB_PHY_EXT_CTRL1, val);
	if (!ret)
		cdphy->ext_ctrl1 = val;

	return ret;
}

static int dw_dphy_init_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	int ret;

	ret = pm_runtime_resume_and_get(cdphy->dev);
	if (ret < 0)
		return ret;

	ret = clk_prepare_enable(cdphy->pllref);
	if (ret)
		pm_runtime_put_sync(cdphy->dev);

	return ret;
}

static int dw_dphy_exit_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);

	clk_disable_unprepare(cdphy->pllref);
	pm_runtime_put_sync(cdphy->dev);
	return 0;
}

static int dw_dphy_configure_g301(struct phy *phy, union phy_configure_opts *opts)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	struct phy_configure_opts_mipi_dphy *cfg = &opts->mipi_dphy;
	struct cdphy_pll_cfg pll;
	struct cdphy_timing t;
	unsigned int lane;
	u32 mbps;
	int ret;

	ret = phy_mipi_dphy_config_validate(cfg);
	if (ret)
		return ret;

	mbps = DIV_ROUND_CLOSEST_ULL(cfg->hs_clk_rate, 1000000);
	ret = cdphy_pll_calc(clk_get_rate(cdphy->pllref) / 1000, mbps, &pll);
	if (ret) {
		dev_err(cdphy->dev, "no PLL setting for %u Mbps\n", mbps);
		return ret;
	}
	cdphy_timing_calc(mbps, &t);

	guard(mutex)(&cdphy->lock);

	/* Hold the PHY in reset with the lanes stopped during the setup. */
	regmap_clear_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0,
			  CDPHY_APB_PHY_RST_N | CDPHY_APB_SHUTDOWN_N |
			  PHY_CTRL0_PHY_MODE_CPHY);
	regmap_clear_bits(cdphy->tx_regmap, PPI_RW_HSTX_FIFO_CFG,
			  HSTX_FIFO_TXDATATRANSFERENHS_SEL);
	cdphy->ext_ctrl1 = PHY_EXT1_ENABLE | CDPHY_APB_FORCETXSTOP_MASK |
			   (cdphy->non24x_fix ? PHY_EXT1_CONT_EN : 0);
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PHY_EXT_CTRL1, cdphy->ext_ctrl1);

	cdphy_init_common(cdphy);

	cdphy_write_lane_timing(cdphy, DLANE_CLK, &t.clk);
	regmap_write(cdphy->tx_regmap, DLANE_HS_TX(DLANE_CLK, HS_TX_2_TCLKPRE),
		     DPHY_D2A_HS_TX_DELAY);
	regmap_write(cdphy->tx_regmap, DLANE_HS_TX(DLANE_CLK, HS_TX_8_TCLKPOST),
		     t.tclkpost);
	for (lane = 0; lane < min(cfg->lanes, CDPHY_MAX_LANES); lane++)
		cdphy_write_lane_timing(cdphy, lane, &t.data);

	cdphy_write_pll(cdphy, &pll);

	cdphy->ext_ctrl1 |= FIELD_PREP(PHY_EXT1_TXDATAWIDTHHS,
				       PHY_EXT1_TXDATAWIDTHHS_16BIT);
	regmap_write(cdphy->apb_regmap, CDPHY_APB_PHY_EXT_CTRL1, cdphy->ext_ctrl1);

	scoped_guard(mutex, &cdphy_shared_cb_lock) {
		if (!cdphy->is_primary && cdphy_shared_cb_ctrl) {
			regmap_write(cdphy->tx_regmap, AFE_CB_CTRL_2_8,
				     cdphy_shared_cb_ctrl);
			regmap_set_bits(cdphy->tx_regmap, AFE_CB_CTRL_2_7,
					AFE_CB_SETR_OVR_EN);
		}
	}

	regmap_set_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0, CDPHY_APB_SHUTDOWN_N);
	regmap_set_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0, CDPHY_APB_PHY_RST_N);

	ret = cdphy_wait_locked(cdphy);
	if (ret)
		return ret;

	return cdphy->powered ? dw_cdphy_set_forcetxstop(cdphy, false) : 0;
}

/* Give the lanes back to the controller, whatever ran before. */
static void cdphy_clear_lane_overrides(struct dw_mipi_cdphy *cdphy)
{
	struct regmap *tx = cdphy->tx_regmap;
	unsigned int i;

	for (i = 0; i < CDPHY_AFE_LANES; i++) {
		regmap_clear_bits(tx, AFE_LANE_CTRL_2_4(i), AFE_LANE_LPTX_DIN_OVR_EN);
		regmap_clear_bits(tx, AFE_LANE_CTRL_2_8(i), AFE_LANE_LPTX_PON_OVR_EN);
		regmap_clear_bits(tx, DPHY_PPI_LANE_OVR_0_8(i), PPI_LANE_TURN_OVR_EN);
		regmap_clear_bits(tx, AFE_LANE_CTRL_2_3(i), AFE_LANE_LPTX_DIN_OVR_VAL);
		if (i != CDPHY_AFE_CLK_LANE)
			regmap_clear_bits(tx, AFE_LANE_CTRL_2_7(i),
					  AFE_LANE_LPTX_PON_OVR_VAL);
	}
}

static int dw_dphy_power_on_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&cdphy->lock);

	cdphy_clear_lane_overrides(cdphy);

	ret = regmap_set_bits(cdphy->apb_regmap, CDPHY_APB_PHY_CTRL0,
			      CDPHY_APB_PHY_RST_N | CDPHY_APB_SHUTDOWN_N);
	if (ret)
		return ret;

	ret = cdphy_wait_locked(cdphy);
	if (ret)
		return ret;

	ret = dw_cdphy_set_forcetxstop(cdphy, false);
	if (ret)
		return ret;

	cdphy->powered = true;

	guard(mutex)(&cdphy_shared_cb_lock);
	if (!cdphy_shared_cb_ctrl) {
		u32 val = 0;

		regmap_read(cdphy->tx_regmap, AFE_CB_CTRL_R_2_15, &val);
		cdphy_shared_cb_ctrl = val;
		cdphy->is_primary = val;
	}

	return 0;
}

static int dw_dphy_power_off_g301(struct phy *phy)
{
	struct dw_mipi_cdphy *cdphy = phy_get_drvdata(phy);
	int ret;

	guard(mutex)(&cdphy->lock);

	ret = dw_cdphy_set_forcetxstop(cdphy, true);
	if (ret)
		return ret;

	ret = regmap_update_bits(cdphy->apb_regmap, CDPHY_APB_PLL_CFG0,
				 CDPHY_APB_PLL_CLKSEL_MASK, 0);
	if (ret)
		return ret;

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
	.configure = dw_dphy_configure_g301,
	.power_on = dw_dphy_power_on_g301,
	.power_off = dw_dphy_power_off_g301,
	.owner = THIS_MODULE,
};

static void cdphy_shared_cb_cleanup(void *data)
{
	struct dw_mipi_cdphy *cdphy = data;

	guard(mutex)(&cdphy_shared_cb_lock);
	if (cdphy->is_primary)
		cdphy_shared_cb_ctrl = 0;
}

static int malibu_cdphy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dw_mipi_cdphy *cdphy;
	void __iomem *base;
	struct phy *phy;
	u32 is_cphy = 0;
	int ret;

	of_property_read_u32(dev->of_node, "is_cphy", &is_cphy);
	if (is_cphy)
		return dev_err_probe(dev, -EOPNOTSUPP, "C-PHY mode is not supported\n");

	cdphy = devm_kzalloc(dev, sizeof(*cdphy), GFP_KERNEL);
	if (!cdphy)
		return -ENOMEM;

	cdphy->dev = dev;
	cdphy->non24x_fix = of_property_read_bool(dev->of_node, "non24x_fix");

	ret = devm_mutex_init(dev, &cdphy->lock);
	if (ret)
		return ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	cdphy->tx_regmap = devm_regmap_init_mmio(dev, base, &cdphy_tx_regmap_cfg);
	if (IS_ERR(cdphy->tx_regmap))
		return PTR_ERR(cdphy->tx_regmap);

	base = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(base))
		return PTR_ERR(base);

	cdphy->apb_regmap = devm_regmap_init_mmio(dev, base, &cdphy_apb_regmap_cfg);
	if (IS_ERR(cdphy->apb_regmap))
		return PTR_ERR(cdphy->apb_regmap);

	cdphy->pllref = devm_clk_get(dev, "pllref");
	if (IS_ERR(cdphy->pllref))
		return dev_err_probe(dev, PTR_ERR(cdphy->pllref), "missing pllref clock\n");

	ret = devm_add_action_or_reset(dev, cdphy_shared_cb_cleanup, cdphy);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	phy = devm_phy_create(dev, dev->of_node, &dw_dphy_g301_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, cdphy);

	return PTR_ERR_OR_ZERO(devm_of_phy_provider_register(dev, of_phy_simple_xlate));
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

MODULE_DESCRIPTION("Synopsys DesignWare MIPI C/D-PHY G301 driver for Google Malibu");
MODULE_LICENSE("GPL");
