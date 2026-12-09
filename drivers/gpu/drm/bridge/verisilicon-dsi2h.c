// SPDX-License-Identifier: GPL-2.0-only
/*
 * Verisilicon DC9x00 MIPI DSI2 Host DRM bridge & mipi_dsi_host driver
 * for Google Malibu (Tensor G6).
 *
 * Implements CRI packet TX/RX transfer (0x2c0..0x2d0), DT link configuration
 * import, bootloader power handoff detection, and cold bridge enable/disable
 * sequencing paired with Synopsys DW MIPI CD-PHY G301.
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

#include <video/mipi_display.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>

/* DC9x00 MIPI DSI2H register map (base 0x0f7d8000 / 0x0f7f8000, size 0x800) */
#define DSI2H_PWR_UP			0x000c
#define DSI2H_PWR_UP_EN			BIT(0)
#define DSI2H_CMD_TX_LPM		BIT(24)
#define DSI2H_CMD_TX_BTA		BIT(28)
#define DSI2H_CMD_TX_LONG		BIT(29)

#define DSI2H_SOFT_RESET		0x0010
#define DSI2H_SYS_RSTN			BIT(2)
#define DSI2H_PHY_RSTN			BIT(1)
#define DSI2H_IPI_RSTN			BIT(0)

#define DSI2H_MODE_CTRL			0x0018
#define DSI2H_MODE_STATUS		0x001c
#define DSI2H_CORE_STATUS		0x0020
#define DSI2H_CORE_BUSY			BIT(0)
#define DSI2H_IPI_BUSY			BIT(8)
#define DSI2H_CRI_BUSY			BIT(16)
#define DSI2H_CRI_FIFOS_NOT_EMPTY	BIT(17)
#define DSI2H_CRI_RD_DATA_AVAIL		BIT(18)

#define DSI2H_MANUAL_MODE_CFG		0x0024
#define DSI2H_MANUAL_MODE_EN		BIT(0)

#define DSI2H_TIMEOUT_HSTX_CFG		0x0048
#define DSI2H_TIMEOUT_HSRD_CFG		0x004c
#define DSI2H_TIMEOUT_LPRX_CFG		0x0050
#define DSI2H_TIMEOUT_LPTX_CFG		0x0054
#define DSI2H_TIMEOUT_LPRD_CFG		0x0058
#define DSI2H_TIMEOUT_BTA_CFG		0x005c
#define DSI2H_TIMEOUT_PRESP_CFG		0x0060

#define DSI2H_PHY_MODE_CFG		0x0100
#define DSI2H_PHY_TYPE_CPHY		BIT(0)
#define DSI2H_PHY_LANES_MASK		GENMASK(5, 4)
#define DSI2H_PPI_WIDTH_MASK		GENMASK(9, 8)
#define DSI2H_PHY_CLK_TYPE		BIT(12)

#define DSI2H_PHY_CLK_CFG		0x0104
#define DSI2H_CLK_NON_CONTINUOUS	BIT(0)
#define DSI2H_PHY_LPTX_CLK_DIV_MASK	GENMASK(13, 8)
#define DSI2H_PHY_STATUS		0x0108

#define DSI2H_PHY_LP2HS_MAN_CFG		0x010c
#define DSI2H_PHY_HS2LP_MAN_CFG		0x0114
#define DSI2H_PHY_ESC_BYTE_TIME_AUTO	0x011c
#define DSI2H_PHY_LP2HS_AUTO		0x0124
#define DSI2H_PHY_HS2LP_AUTO		0x012c
#define DSI2H_PHY_IPI_RATIO_MAN_CFG	0x0134
#define DSI2H_PHY_IPI_RATIO_MASK	GENMASK(21, 0)
#define DSI2H_PHY_SYS_RATIO_MAN_CFG	0x013c
#define DSI2H_PHY_SYS_RATIO_MASK	GENMASK(17, 0)

#define DSI2H_PRI_CFG_0			0x0460
#define DSI2H_PRI_CFG_1			0x0464
#define DSI2H_PRI_CFG_2			0x0468
#define DSI2H_PRI_CFG_3			0x046c
#define DSI2H_PRI_CFG_4			0x0470
#define DSI2H_PRI_CFG_5			0x0474

#define DSI2H_DSI_GENERAL_CFG		0x0200
#define DSI2H_EOTP_TX_EN		BIT(0)
#define DSI2H_BTA_EN			BIT(1)

#define DSI2H_DSI_VCID_CFG		0x0204
#define DSI2H_DSI_SCRAMBLING_CFG	0x0208
#define DSI2H_DSI_VID_TX_CFG		0x020c
#define DSI2H_VID_MODE_TYPE_MASK	GENMASK(1, 0)
#define DSI2H_BLK_HSA_HS_EN		BIT(4)
#define DSI2H_BLK_HBP_HS_EN		BIT(5)
#define DSI2H_BLK_HFP_HS_EN		BIT(6)
#define DSI2H_BLK_VSA_HS_EN		BIT(12)
#define DSI2H_BLK_VBP_HS_EN		BIT(13)
#define DSI2H_BLK_VFP_HS_EN		BIT(14)
#define DSI2H_BTA_TO_CFG		0x0210
#define DSI2H_TEAR_EFFECT_CFG		0x0214
#define DSI2H_AUTO_TEAR_BTA_DISABLE	BIT(0)
#define DSI2H_TE_TYPE_HW		BIT(1)
#define DSI2H_CRI_LPDT_CMD_EN		0x0218
#define DSI2H_PRI_TX_TRIG		0x01c0
#define DSI2H_PRI_TX_CFG		0x01cc

/* CRI TX/RX & launch registers */
#define DSI2H_CRI_TX_HDR		0x02c0
#define DSI2H_CRI_TX_PLD		0x02c4
#define DSI2H_CRI_RX_HDR		0x02c8
#define DSI2H_CRI_RX_PLD		0x02cc
#define DSI2H_CRI_LAUNCH		0x02d0

#define DSI2H_IPI_COLOR_MAN_CFG		0x0300
#define DSI2H_IPI_FORMAT_MASK		GENMASK(3, 0)
#define DSI2H_IPI_DEPTH_MASK		GENMASK(7, 4)
#define DSI2H_IPI_FORMAT_RGB		0x0
#define DSI2H_IPI_FORMAT_DSC		0xb
#define DSI2H_IPI_DEPTH_8_BITS		0x5

#define DSI2H_IPI_VID_HSA_MAN_CFG	0x0304
#define DSI2H_IPI_VID_HBP_MAN_CFG	0x030c
#define DSI2H_IPI_VID_HACT_MAN_CFG	0x0314
#define DSI2H_IPI_VID_HLINE_MAN_CFG	0x031c
#define DSI2H_IPI_VID_VSA_MAN_CFG	0x0324
#define DSI2H_IPI_VID_VBP_MAN_CFG	0x032c
#define DSI2H_IPI_VID_VACT_MAN_CFG	0x0334
#define DSI2H_IPI_VID_VFP_MAN_CFG	0x033c
#define DSI2H_IPI_PIX_PKT_CFG		0x0344
#define DSI2H_IPI_HIBERNATE_CFG		0x0348

#define DSI2H_CRI_TIMEOUT_US		50000
#define DSI2H_CRI_POLL_US		50

struct dw_dsi2h_link_cfg {
	u32 lanes;
	u32 max_data_lanes;
	u32 is_cphy;
	u32 clk_type;
	u32 datarate_mbps;
	u32 ppi_width;
	u32 ipi_clk_khz;
	u32 phy_clk_khz;
	u32 sys_clk_khz;
	u32 lptx_clk_khz;
	u32 lp2hs_time;
	u32 hs2lp_time;
	u32 eotp;
	u32 bta;
	u32 tear_effect;
	u32 hs_en[6];
	u32 vid_mode_type;
	u32 mode_ctrl;
	u32 auto_calc_en;
	bool dynamic_hs_clk_en;
	bool handoff_dt;
};

struct dw_mipi_dsi2h {
	struct drm_bridge bridge;
	struct drm_bridge *panel_bridge;
	struct mipi_dsi_host dsi_host;
	struct device *dev;
	struct regmap *regmap;
	struct regmap_field *fld_pwr_up;
	struct regmap_field *fld_ipi_fmt;
	struct regmap_field *fld_ipi_depth;
	struct regmap_field *fld_phy_lanes;
	struct phy *phy;
	struct clk *pix_clk;
	struct clk *sys_clk;
	struct clk *pclk;
	/* Serializes CRI transfers, bridge state, and PHY handoff. */
	struct mutex lock;

	struct dw_dsi2h_link_cfg cfg;
	struct drm_display_mode mode;
	enum mipi_dsi_pixel_format format;
	unsigned long mode_flags;
	unsigned int channel;
	bool phy_powered;
	bool clks_pm_held;
	bool host_enabled;
	bool ulps_active;
	bool handoff_active;
	int irq;
};

static inline struct dw_mipi_dsi2h *host_to_dsi2h(struct mipi_dsi_host *host)
{
	return container_of(host, struct dw_mipi_dsi2h, dsi_host);
}

static inline struct dw_mipi_dsi2h *bridge_to_dsi2h(struct drm_bridge *bridge)
{
	return container_of(bridge, struct dw_mipi_dsi2h, bridge);
}

static const struct regmap_config dw_dsi2h_regmap_cfg = {
	.name = "dc9x00-dsi2h",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x7fc,
};

static void dw_dsi2h_import_device_config(struct dw_mipi_dsi2h *dsi2h)
{
	struct device_node *np = dsi2h->dev->of_node;
	struct dw_dsi2h_link_cfg *cfg = &dsi2h->cfg;

	cfg->lanes = 4;
	cfg->max_data_lanes = 4;
	cfg->is_cphy = 0;
	cfg->clk_type = 1;
	cfg->datarate_mbps = 1368;
	cfg->ppi_width = 1;
	cfg->ipi_clk_khz = 75000;
	cfg->phy_clk_khz = 1200000;
	cfg->sys_clk_khz = 300000;
	cfg->lptx_clk_khz = 20000;
	cfg->lp2hs_time = 0x009b00d4;
	cfg->hs2lp_time = 0x006a80cc;
	cfg->eotp = 1;
	cfg->bta = 1;
	cfg->tear_effect = 1;
	cfg->hs_en[0] = 1; /* blk_vfp_hs_en */
	cfg->hs_en[1] = 1; /* blk_vbp_hs_en */
	cfg->hs_en[2] = 1; /* blk_vsa_hs_en */
	cfg->hs_en[3] = 0; /* blk_hfp_hs_en */
	cfg->hs_en[4] = 1; /* blk_hbp_hs_en */
	cfg->hs_en[5] = 1; /* blk_hsa_hs_en */
	cfg->vid_mode_type = 2;
	cfg->mode_ctrl = 3;
	cfg->auto_calc_en = 1;

	of_property_read_u32(np, "lanes", &cfg->lanes);
	of_property_read_u32(np, "max_data_lanes", &cfg->max_data_lanes);
	of_property_read_u32(np, "is_cphy", &cfg->is_cphy);
	of_property_read_u32(np, "clk_type", &cfg->clk_type);
	of_property_read_u32(np, "datarate", &cfg->datarate_mbps);
	of_property_read_u32(np, "ppi_width", &cfg->ppi_width);
	of_property_read_u32(np, "ipi_clk", &cfg->ipi_clk_khz);
	of_property_read_u32(np, "phy_clk", &cfg->phy_clk_khz);
	of_property_read_u32(np, "sys_clk", &cfg->sys_clk_khz);
	of_property_read_u32(np, "lptx_clk", &cfg->lptx_clk_khz);
	of_property_read_u32(np, "lp2hs_time", &cfg->lp2hs_time);
	of_property_read_u32(np, "hs2lp_time", &cfg->hs2lp_time);
	of_property_read_u32(np, "eotp", &cfg->eotp);
	of_property_read_u32(np, "bta", &cfg->bta);
	of_property_read_u32(np, "tear_effect", &cfg->tear_effect);
	of_property_read_u32_array(np, "hs_en", cfg->hs_en,
				   ARRAY_SIZE(cfg->hs_en));
	of_property_read_u32(np, "vid_mode_type", &cfg->vid_mode_type);
	of_property_read_u32(np, "mode_ctrl", &cfg->mode_ctrl);
	of_property_read_u32(np, "auto_calc_en", &cfg->auto_calc_en);
	cfg->dynamic_hs_clk_en = of_property_read_bool(np, "dynamic_hs_clk_en");
	cfg->handoff_dt = of_property_read_bool(np, "google,bootloader-handoff");
}

static bool _dsi_has_power_during_handoff_dt(struct dw_mipi_dsi2h *dsi2h)
{
	u32 pwr = 0;
	bool reg_on;

	if (!dsi2h->cfg.handoff_dt)
		return false;

	if (regmap_read(dsi2h->regmap, DSI2H_PWR_UP, &pwr))
		reg_on = false;
	else
		reg_on = (pwr & DSI2H_PWR_UP_EN) != 0;

	dev_info(dsi2h->dev, "DSI power handoff from bootloader: dt=%d reg=%d\n",
		 dsi2h->cfg.handoff_dt, reg_on);

	return reg_on;
}

static int dw_dsi2h_wait_cri_not_busy(struct dw_mipi_dsi2h *dsi2h)
{
	u32 status = 0;

	return regmap_read_poll_timeout(dsi2h->regmap, DSI2H_CORE_STATUS,
					status, !(status & DSI2H_CRI_BUSY),
					DSI2H_CRI_POLL_US, DSI2H_CRI_TIMEOUT_US);
}

static bool dw_dsi2h_cri_rd_data_avail(struct dw_mipi_dsi2h *dsi2h, u32 *rx_hdr)
{
	u32 status = 0;

	if (!regmap_read(dsi2h->regmap, DSI2H_CORE_STATUS, &status) &&
	    (status & DSI2H_CRI_RD_DATA_AVAIL))
		return !regmap_read(dsi2h->regmap, DSI2H_CRI_RX_HDR, rx_hdr);

	return false;
}

static int dw_mipi_dsi2h_exit_ulps(struct dw_mipi_dsi2h *dsi2h)
{
	u32 sts = 0;
	int ret;

	if (!dsi2h->ulps_active)
		return 0;

	if (dsi2h->phy) {
		ret = phy_set_mode_ext(dsi2h->phy, PHY_MODE_MIPI_DPHY, 0);
		if (ret)
			return ret;
	}

	regmap_update_bits(dsi2h->regmap, DSI2H_PRI_TX_CFG, GENMASK(31, 16),
			   0x08f7U << 16);
	regmap_write(dsi2h->regmap, DSI2H_PRI_TX_TRIG, 0x2000);
	regmap_read_poll_timeout(dsi2h->regmap, DSI2H_CORE_STATUS,
				 sts, !(sts & BIT(24)),
				 DSI2H_CRI_POLL_US, DSI2H_CRI_TIMEOUT_US);

	if (dsi2h->phy) {
		ret = phy_set_mode_ext(dsi2h->phy, PHY_MODE_MIPI_DPHY, 3);
		if (ret)
			return ret;
		usleep_range(100, 110);
	}

	dsi2h->ulps_active = false;
	return 0;
}

static void dw_dsi2h_dump_cri_timeout(struct dw_mipi_dsi2h *dsi2h, u32 hdr_val)
{
	u32 core = 0, mode = 0, rst = 0, man = 0, pmode = 0, pclk = 0, psts = 0;
	u32 st_main = 0, st_phy = 0, st_to = 0, st_ack = 0, st_err = 0;

	regmap_read(dsi2h->regmap, DSI2H_CORE_STATUS, &core);
	regmap_read(dsi2h->regmap, DSI2H_MODE_STATUS, &mode);
	regmap_read(dsi2h->regmap, DSI2H_SOFT_RESET, &rst);
	regmap_read(dsi2h->regmap, DSI2H_MANUAL_MODE_CFG, &man);
	regmap_read(dsi2h->regmap, DSI2H_PHY_MODE_CFG, &pmode);
	regmap_read(dsi2h->regmap, DSI2H_PHY_CLK_CFG, &pclk);
	regmap_read(dsi2h->regmap, DSI2H_PHY_STATUS, &psts);
	regmap_read(dsi2h->regmap, 0x0400, &st_main);
	regmap_read(dsi2h->regmap, 0x0420, &st_phy);
	regmap_read(dsi2h->regmap, 0x0424, &st_to);
	regmap_read(dsi2h->regmap, 0x0428, &st_ack);
	regmap_read(dsi2h->regmap, 0x042c, &st_err);
	dev_err(dsi2h->dev,
		"CRI timeout hdr=0x%08x core=0x%08x mode=%u rst=0x%x man=%u pmode=0x%x pclk=0x%x psts=0x%08x st=%08x/%08x/%08x/%08x/%08x\n",
		hdr_val, core, mode, rst, man, pmode, pclk, psts,
		st_main, st_phy, st_to, st_ack, st_err);
}

static inline u32 dw_mipi_dsi2h_target_mode(const struct dw_mipi_dsi2h *dsi2h)
{
	/*
	 * mipi-dsi2h overrides DT mode_ctrl=3 to op-mode 4 when video_mode=0:
	 * mode 4 is IPI/CRI command mode, whereas mode 3 expects DPI video syncs.
	 */
	if (!(dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO))
		return 4;

	return dsi2h->cfg.mode_ctrl ? : 3;
}

static int dw_mipi_dsi2h_set_mode(struct dw_mipi_dsi2h *dsi2h, u32 mode);

static ssize_t dw_mipi_dsi2h_host_transfer(struct mipi_dsi_host *host,
					   const struct mipi_dsi_msg *msg)
{
	struct dw_mipi_dsi2h *dsi2h = host_to_dsi2h(host);
	bool lpm = msg->flags & MIPI_DSI_MSG_USE_LPM;
	struct mipi_dsi_packet packet;
	const u8 *tx_buf;
	u32 hdr_val = 0, rx_hdr = 0, val;
	u32 cur_mode = 0, restore_mode = 0;
	bool restore_cmd_mode = false;
	size_t len, i, j;
	int ret;

	ret = mipi_dsi_create_packet(&packet, msg);
	if (ret)
		return ret;

	guard(mutex)(&dsi2h->lock);

	if (!dsi2h->host_enabled)
		return -ESHUTDOWN;

	ret = pm_runtime_resume_and_get(dsi2h->dev);
	if (ret < 0)
		return ret;

	if (!(dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO) &&
	    !regmap_read(dsi2h->regmap, DSI2H_MODE_STATUS, &cur_mode) &&
	    cur_mode != 2) {
		u32 core_sts = 0;
		const u8 *tx = msg->tx_buf;

		if (msg->tx_len > 0 && tx &&
		    (tx[0] == MIPI_DCS_SET_DISPLAY_ON ||
		     tx[0] == 0x23 ||
		     msg->rx_len > 0))
			dev_info(dsi2h->dev,
				 "DSI2H CRI xfer cmd=0x%02x rx=%zu while mode=%u; switching to 2\n",
				 tx[0], msg->rx_len, cur_mode);
		ret = regmap_read_poll_timeout(dsi2h->regmap, DSI2H_CORE_STATUS,
					       core_sts,
					       !(core_sts & DSI2H_IPI_BUSY),
					       DSI2H_CRI_POLL_US, 25000);
		if (ret) {
			regmap_update_bits(dsi2h->regmap, DSI2H_SOFT_RESET,
					   DSI2H_IPI_RSTN, 0);
			udelay(5);
			regmap_update_bits(dsi2h->regmap, DSI2H_SOFT_RESET,
					   DSI2H_IPI_RSTN, DSI2H_IPI_RSTN);
		}
		ret = dw_mipi_dsi2h_set_mode(dsi2h, 2);
		if (ret)
			goto out_pm;
		restore_mode = cur_mode;
		restore_cmd_mode = true;
	}

	ret = dw_mipi_dsi2h_exit_ulps(dsi2h);
	if (ret)
		goto out_restore_mode;

	ret = dw_dsi2h_wait_cri_not_busy(dsi2h);
	if (ret) {
		dw_dsi2h_dump_cri_timeout(dsi2h, 0);
		goto out_restore_mode;
	}

	if (msg->rx_buf && msg->rx_len) {
		u32 mrps = MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE |
			   ((msg->rx_len & 0xffffU) << 8) |
			   (lpm ? DSI2H_CMD_TX_LPM : 0);

		ret = regmap_write(dsi2h->regmap, DSI2H_CRI_TX_HDR, mrps);
		if (ret)
			goto out_restore_mode;
		ret = dw_dsi2h_wait_cri_not_busy(dsi2h);
		if (ret) {
			dw_dsi2h_dump_cri_timeout(dsi2h, mrps);
			regmap_write(dsi2h->regmap, DSI2H_CRI_LAUNCH, 0);
			goto out_restore_mode;
		}
	}

	tx_buf = packet.payload;
	len = packet.payload_length;
	while (len) {
		__le32 word = 0;
		size_t chunk = min_t(size_t, len, sizeof(u32));

		memcpy(&word, tx_buf, chunk);
		ret = regmap_write(dsi2h->regmap, DSI2H_CRI_TX_PLD, le32_to_cpu(word));
		if (ret)
			goto out_restore_mode;
		tx_buf += chunk;
		len -= chunk;
	}

	memcpy(&hdr_val, packet.header, sizeof(packet.header));
	if (lpm)
		hdr_val |= DSI2H_CMD_TX_LPM;
	if (msg->rx_buf && msg->rx_len)
		hdr_val |= DSI2H_CMD_TX_BTA;
	if (mipi_dsi_packet_format_is_long(msg->type))
		hdr_val |= DSI2H_CMD_TX_LONG;

	ret = regmap_write(dsi2h->regmap, DSI2H_CRI_TX_HDR, hdr_val);
	if (ret)
		goto out_restore_mode;

	if (msg->rx_buf && msg->rx_len) {
		u8 *rx_buf = msg->rx_buf;
		u8 data_type;
		u16 wc;

		ret = read_poll_timeout(dw_dsi2h_cri_rd_data_avail, val, val,
					DSI2H_CRI_POLL_US, DSI2H_CRI_TIMEOUT_US,
					false, dsi2h, &rx_hdr);
		if (ret) {
			dw_dsi2h_dump_cri_timeout(dsi2h, hdr_val);
			regmap_write(dsi2h->regmap, DSI2H_CRI_LAUNCH, 0);
			dw_dsi2h_wait_cri_not_busy(dsi2h);
			goto out_restore_mode;
		}

		data_type = rx_hdr & 0x3f;
		if (mipi_dsi_packet_format_is_short(data_type)) {
			for (i = 0; i < msg->rx_len && i < 2; i++)
				rx_buf[i] = (rx_hdr >> (8 * (i + 1))) & 0xff;
		} else {
			wc = (rx_hdr >> 8) & 0xffff;
			for (i = 0; i < msg->rx_len && i < wc; i += 4) {
				ret = regmap_read(dsi2h->regmap, DSI2H_CRI_RX_PLD, &val);
				if (ret)
					goto out_restore_mode;
				for (j = 0; j < 4 && (i + j) < msg->rx_len && (i + j) < wc; j++)
					rx_buf[i + j] = (val >> (8 * j)) & 0xff;
			}
		}
		ret = msg->rx_len;
	} else {
		ret = dw_dsi2h_wait_cri_not_busy(dsi2h);
		if (ret) {
			dw_dsi2h_dump_cri_timeout(dsi2h, hdr_val);
			regmap_write(dsi2h->regmap, DSI2H_CRI_LAUNCH, 0);
			dw_dsi2h_wait_cri_not_busy(dsi2h);
			goto out_restore_mode;
		}
		ret = packet.size;
	}

out_restore_mode:
	if (restore_cmd_mode)
		dw_mipi_dsi2h_set_mode(dsi2h, restore_mode);
out_pm:
	pm_runtime_put_sync(dsi2h->dev);
	return ret;
}

static int dw_mipi_dsi2h_host_attach(struct mipi_dsi_host *host,
				     struct mipi_dsi_device *device)
{
	struct dw_mipi_dsi2h *dsi2h = host_to_dsi2h(host);
	struct drm_bridge *bridge;

	if (device->lanes > dsi2h->cfg.max_data_lanes) {
		dev_err(dsi2h->dev, "requested lanes (%u) exceed max (%u)\n",
			device->lanes, dsi2h->cfg.max_data_lanes);
		return -EINVAL;
	}

	dsi2h->cfg.lanes = device->lanes;
	dsi2h->channel = device->channel;
	dsi2h->format = device->format;
	dsi2h->mode_flags = device->mode_flags;

	bridge = devm_drm_of_get_bridge(dsi2h->dev, dsi2h->dev->of_node, 1, 0);
	if (IS_ERR(bridge))
		return PTR_ERR(bridge);

	bridge->pre_enable_prev_first = true;
	dsi2h->panel_bridge = bridge;

	drm_bridge_add(&dsi2h->bridge);
	return 0;
}

static int dw_mipi_dsi2h_host_detach(struct mipi_dsi_host *host,
				     struct mipi_dsi_device *device)
{
	struct dw_mipi_dsi2h *dsi2h = host_to_dsi2h(host);

	drm_bridge_remove(&dsi2h->bridge);
	dsi2h->panel_bridge = NULL;
	return 0;
}

static const struct mipi_dsi_host_ops dw_mipi_dsi2h_host_ops = {
	.attach = dw_mipi_dsi2h_host_attach,
	.detach = dw_mipi_dsi2h_host_detach,
	.transfer = dw_mipi_dsi2h_host_transfer,
};

static int dw_mipi_dsi2h_prepare_phy(struct dw_mipi_dsi2h *dsi2h)
{
	union phy_configure_opts opts;
	unsigned long long hs_clk_hz;
	int ret;

	if (!dsi2h->phy)
		return 0;

	hs_clk_hz = (unsigned long long)dsi2h->cfg.datarate_mbps * 1000000ULL;
	ret = phy_mipi_dphy_get_default_config_for_hsclk(hs_clk_hz,
							 dsi2h->cfg.lanes,
							 &opts.mipi_dphy);
	if (ret)
		return ret;

	ret = phy_init(dsi2h->phy);
	if (ret)
		return ret;

	ret = phy_configure(dsi2h->phy, &opts);
	if (ret)
		goto err_exit;

	return 0;

err_exit:
	phy_exit(dsi2h->phy);
	return ret;
}

static int dw_mipi_dsi2h_set_mode(struct dw_mipi_dsi2h *dsi2h, u32 mode)
{
	u32 status = 0, core = 0;
	int ret;

	if (!regmap_read(dsi2h->regmap, DSI2H_MODE_STATUS, &status) &&
	    status == mode && mode != 1)
		return 0;

	/* Writing MODE_CTRL while IPI is busy hangs APB; wait for IPI idle first. */
	if (!regmap_read(dsi2h->regmap, DSI2H_CORE_STATUS, &core) &&
	    (core & DSI2H_IPI_BUSY)) {
		ret = regmap_read_poll_timeout(dsi2h->regmap, DSI2H_CORE_STATUS,
					       core, !(core & DSI2H_IPI_BUSY),
					       DSI2H_CRI_POLL_US,
					       DSI2H_CRI_TIMEOUT_US);
		if (ret) {
			dev_warn(dsi2h->dev,
				 "skipping mode %u change while IPI busy (core=0x%08x msts=%u)\n",
				 mode, core, status);
			return -EBUSY;
		}
	}

	ret = regmap_write(dsi2h->regmap, DSI2H_MODE_CTRL, mode);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(dsi2h->regmap, DSI2H_MODE_STATUS,
				       status, status == mode,
				       DSI2H_CRI_POLL_US, DSI2H_CRI_TIMEOUT_US);
	if (ret) {
		dev_warn(dsi2h->dev, "mode %u transition timeout (status=%u)\n",
			 mode, status);
		return ret;
	}

	if (mode == 1) {
		ret = regmap_read_poll_timeout(dsi2h->regmap, DSI2H_MODE_STATUS,
					       status, status == 0,
					       DSI2H_CRI_POLL_US, 500000);
		if (ret)
			dev_warn(dsi2h->dev, "mode 1 idle timeout (msts=%u)\n",
				 status);
	}

	return ret;
}

static void dw_mipi_dsi2h_program_timings(struct dw_mipi_dsi2h *dsi2h)
{
	const struct drm_display_mode *mode = &dsi2h->mode;
	bool cmd_mode = !(dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO);
	u32 txbyte_khz, ratio_q16, div_raw, lptx_div, clk_cfg;
	u32 ipi_clk_khz, sys_clk_khz;
	unsigned long pix_hz, sys_hz;
	u32 gen_cfg = 0, vid_tx_cfg = 0, ipi_fmt;

	regmap_write(dsi2h->regmap, DSI2H_TIMEOUT_HSTX_CFG, 0);
	regmap_write(dsi2h->regmap, DSI2H_TIMEOUT_HSRD_CFG, 0xffff);
	regmap_write(dsi2h->regmap, DSI2H_TIMEOUT_LPRX_CFG, 0xffff);
	regmap_write(dsi2h->regmap, DSI2H_TIMEOUT_LPTX_CFG, 0xffff);
	regmap_write(dsi2h->regmap, DSI2H_TIMEOUT_LPRD_CFG, 0xffff);
	regmap_write(dsi2h->regmap, DSI2H_TIMEOUT_BTA_CFG, 0xffff);
	regmap_write(dsi2h->regmap, DSI2H_TIMEOUT_PRESP_CFG, 0xffff);

	regmap_write(dsi2h->regmap, DSI2H_MANUAL_MODE_CFG,
		     (cmd_mode || !dsi2h->cfg.auto_calc_en) ? DSI2H_MANUAL_MODE_EN : 0);

	regmap_field_update_bits_base(dsi2h->fld_phy_lanes,
				      GENMASK(1, 0),
				      dsi2h->cfg.lanes - 1,
				      NULL, false, false);
	regmap_update_bits(dsi2h->regmap, DSI2H_PHY_MODE_CFG,
			   DSI2H_PHY_TYPE_CPHY | DSI2H_PPI_WIDTH_MASK |
			   DSI2H_PHY_CLK_TYPE,
			   (dsi2h->cfg.is_cphy ? DSI2H_PHY_TYPE_CPHY : 0) |
			   FIELD_PREP(DSI2H_PPI_WIDTH_MASK, dsi2h->cfg.ppi_width) |
			   (dsi2h->cfg.clk_type ? DSI2H_PHY_CLK_TYPE : 0));

	/* Stock G6 computes TxByteClkHS directly from datarate and PPI width. */
	if (dsi2h->cfg.is_cphy)
		txbyte_khz = DIV_ROUND_CLOSEST(dsi2h->cfg.datarate_mbps * 1000U,
					       dsi2h->cfg.ppi_width == 2 ? 14 : 7);
	else
		txbyte_khz = (dsi2h->cfg.datarate_mbps * 1000U) >>
			     (3 + min_t(u32, dsi2h->cfg.ppi_width, 2));
	if (!txbyte_khz)
		txbyte_khz = dsi2h->cfg.phy_clk_khz;

	pix_hz = clk_get_rate(dsi2h->pix_clk);
	sys_hz = clk_get_rate(dsi2h->sys_clk);
	ipi_clk_khz = pix_hz ? (u32)(pix_hz / 1000UL) : dsi2h->cfg.ipi_clk_khz;
	sys_clk_khz = sys_hz ? (u32)(sys_hz / 1000UL) : dsi2h->cfg.sys_clk_khz;

	div_raw = sys_clk_khz / max_t(u32, dsi2h->cfg.lptx_clk_khz, 1);
	if (div_raw < 4)
		lptx_div = 1;
	else if (div_raw > 125)
		lptx_div = 63;
	else
		lptx_div = div_raw >> 1;

	clk_cfg = FIELD_PREP(DSI2H_PHY_LPTX_CLK_DIV_MASK, lptx_div);
	if (dsi2h->mode_flags & MIPI_DSI_CLOCK_NON_CONTINUOUS)
		clk_cfg |= DSI2H_CLK_NON_CONTINUOUS;
	regmap_write(dsi2h->regmap, DSI2H_PHY_CLK_CFG, clk_cfg);

	regmap_write(dsi2h->regmap, DSI2H_PHY_LP2HS_MAN_CFG,
		     dsi2h->cfg.lp2hs_time);
	regmap_write(dsi2h->regmap, DSI2H_PHY_HS2LP_MAN_CFG,
		     dsi2h->cfg.hs2lp_time);
	regmap_write(dsi2h->regmap, DSI2H_PHY_ESC_BYTE_TIME_AUTO,
		     (txbyte_khz * 8) / 1000);
	regmap_write(dsi2h->regmap, DSI2H_PHY_LP2HS_AUTO, 0x0083e9d4);
	regmap_write(dsi2h->regmap, DSI2H_PHY_HS2LP_AUTO, 0x0047f3e8);

	if (ipi_clk_khz) {
		ratio_q16 = (u32)div_u64((u64)txbyte_khz << 16,
					 ipi_clk_khz);
		regmap_write(dsi2h->regmap, DSI2H_PHY_IPI_RATIO_MAN_CFG,
			     ratio_q16 & DSI2H_PHY_IPI_RATIO_MASK);
	}
	if (sys_clk_khz) {
		ratio_q16 = (u32)div_u64((u64)txbyte_khz << 16,
					 sys_clk_khz);
		regmap_write(dsi2h->regmap, DSI2H_PHY_SYS_RATIO_MAN_CFG,
			     ratio_q16 & DSI2H_PHY_SYS_RATIO_MASK);
	}

	if (dsi2h->cfg.eotp && !(dsi2h->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET))
		gen_cfg |= DSI2H_EOTP_TX_EN;
	if (dsi2h->cfg.bta)
		gen_cfg |= DSI2H_BTA_EN;
	regmap_write(dsi2h->regmap, DSI2H_DSI_GENERAL_CFG, gen_cfg);
	regmap_write(dsi2h->regmap, DSI2H_DSI_VCID_CFG, dsi2h->channel & 0x3);
	regmap_write(dsi2h->regmap, DSI2H_DSI_SCRAMBLING_CFG, 0);
	regmap_write(dsi2h->regmap, DSI2H_BTA_TO_CFG, 1000);
	regmap_write(dsi2h->regmap, DSI2H_TEAR_EFFECT_CFG,
		     dsi2h->cfg.tear_effect ? DSI2H_AUTO_TEAR_BTA_DISABLE : 0);
	regmap_write(dsi2h->regmap, DSI2H_CRI_LPDT_CMD_EN, 1);
	/* 0x0348 is IPI hibernate enable/count, not auto_calc_en; keep disabled. */
	regmap_write(dsi2h->regmap, DSI2H_IPI_HIBERNATE_CFG, 0);
	vid_tx_cfg = FIELD_PREP(DSI2H_VID_MODE_TYPE_MASK,
				dsi2h->cfg.vid_mode_type) |
		     (dsi2h->cfg.hs_en[0] ? DSI2H_BLK_VFP_HS_EN : 0) |
		     (dsi2h->cfg.hs_en[1] ? DSI2H_BLK_VBP_HS_EN : 0) |
		     (dsi2h->cfg.hs_en[2] ? DSI2H_BLK_VSA_HS_EN : 0) |
		     (dsi2h->cfg.hs_en[3] ? DSI2H_BLK_HFP_HS_EN : 0) |
		     (dsi2h->cfg.hs_en[4] ? DSI2H_BLK_HBP_HS_EN : 0) |
		     (dsi2h->cfg.hs_en[5] ? DSI2H_BLK_HSA_HS_EN : 0);
	regmap_update_bits(dsi2h->regmap, DSI2H_DSI_VID_TX_CFG,
			   DSI2H_VID_MODE_TYPE_MASK | DSI2H_BLK_HSA_HS_EN |
			   DSI2H_BLK_HBP_HS_EN | DSI2H_BLK_HFP_HS_EN |
			   DSI2H_BLK_VSA_HS_EN | DSI2H_BLK_VBP_HS_EN |
			   DSI2H_BLK_VFP_HS_EN,
			   vid_tx_cfg);
	regmap_write(dsi2h->regmap, DSI2H_PRI_CFG_0, 0x0003001f);
	regmap_write(dsi2h->regmap, DSI2H_PRI_CFG_1, 0x0);
	regmap_write(dsi2h->regmap, DSI2H_PRI_CFG_2, 0x0000ffff);
	regmap_write(dsi2h->regmap, DSI2H_PRI_CFG_3, 0x000f010f);
	regmap_write(dsi2h->regmap, DSI2H_PRI_CFG_4, 0x3);
	regmap_write(dsi2h->regmap, DSI2H_PRI_CFG_5, 0x003f007f);

	ipi_fmt = (dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO) ?
		  DSI2H_IPI_FORMAT_RGB : DSI2H_IPI_FORMAT_DSC;
	regmap_field_update_bits_base(dsi2h->fld_ipi_fmt, GENMASK(3, 0),
				      ipi_fmt, NULL, false, false);
	regmap_field_update_bits_base(dsi2h->fld_ipi_depth, GENMASK(3, 0),
				      DSI2H_IPI_DEPTH_8_BITS, NULL, false, false);

	if (mode->hdisplay && mode->vdisplay) {
		regmap_write(dsi2h->regmap, DSI2H_IPI_PIX_PKT_CFG,
			     (dw_mipi_dsi2h_target_mode(dsi2h) == 4) ?
			     mode->hdisplay : 0);

		if (dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO) {
			u32 hsa = mode->hsync_end - mode->hsync_start;
			u32 hbp = mode->htotal - mode->hsync_end;
			u32 vsa = mode->vsync_end - mode->vsync_start;
			u32 vfp = mode->vsync_start - mode->vdisplay;
			u32 vbp = mode->vtotal - mode->vsync_end;

			regmap_write(dsi2h->regmap, DSI2H_IPI_VID_HSA_MAN_CFG, hsa);
			regmap_write(dsi2h->regmap, DSI2H_IPI_VID_HBP_MAN_CFG, hbp);
			regmap_write(dsi2h->regmap, DSI2H_IPI_VID_HACT_MAN_CFG,
				     mode->hdisplay);
			regmap_write(dsi2h->regmap, DSI2H_IPI_VID_HLINE_MAN_CFG,
				     mode->htotal);
			regmap_write(dsi2h->regmap, DSI2H_IPI_VID_VSA_MAN_CFG, vsa);
			regmap_write(dsi2h->regmap, DSI2H_IPI_VID_VBP_MAN_CFG, vbp);
			regmap_write(dsi2h->regmap, DSI2H_IPI_VID_VACT_MAN_CFG,
				     mode->vdisplay);
			regmap_write(dsi2h->regmap, DSI2H_IPI_VID_VFP_MAN_CFG, vfp);
		}
	}
}

static void dw_mipi_dsi2h_release_clks_pm(struct dw_mipi_dsi2h *dsi2h)
{
	if (!dsi2h->clks_pm_held)
		return;

	dsi2h->clks_pm_held = false;
	dev_info(dsi2h->dev, "DSI2H disabling pix/sys/pclk\n");
	clk_disable_unprepare(dsi2h->pix_clk);
	clk_disable_unprepare(dsi2h->sys_clk);
	clk_disable_unprepare(dsi2h->pclk);
	dev_info(dsi2h->dev, "DSI2H pm_runtime_put_sync\n");
	pm_runtime_put_sync(dsi2h->dev);
}

static void dw_dsi2h_clear_latched_errors(struct dw_mipi_dsi2h *dsi2h)
{
	u32 val;

	/* INT_ST_{PHY,TO,ACK,IPI} clear on read after panel reset/mode change. */
	regmap_read(dsi2h->regmap, 0x0420, &val);
	regmap_read(dsi2h->regmap, 0x0424, &val);
	regmap_read(dsi2h->regmap, 0x0428, &val);
	regmap_read(dsi2h->regmap, 0x042c, &val);
}

static void dw_mipi_dsi2h_enable(struct dw_mipi_dsi2h *dsi2h)
{
	u32 core_sts = 0, phy_sts = 0, target, pre_mode;
	int ret;

	guard(mutex)(&dsi2h->lock);

	dw_dsi2h_import_device_config(dsi2h);
	dsi2h->handoff_active = false;
	target = dw_mipi_dsi2h_target_mode(dsi2h);
	pre_mode = (dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO) ? target : 2;

	if (!dsi2h->clks_pm_held) {
		ret = pm_runtime_resume_and_get(dsi2h->dev);
		if (ret < 0) {
			dev_err(dsi2h->dev, "runtime PM resume failed: %d\n", ret);
			return;
		}

		ret = clk_prepare_enable(dsi2h->pclk);
		if (ret) {
			dev_err(dsi2h->dev, "pclk enable failed: %d\n", ret);
			goto err_pm;
		}
		ret = clk_prepare_enable(dsi2h->sys_clk);
		if (ret) {
			dev_err(dsi2h->dev, "sys_clk enable failed: %d\n", ret);
			goto err_pclk;
		}
		ret = clk_prepare_enable(dsi2h->pix_clk);
		if (ret) {
			dev_err(dsi2h->dev, "pix_clk enable failed: %d\n", ret);
			goto err_sys_clk;
		}
		dsi2h->clks_pm_held = true;
	}
	dsi2h->host_enabled = true;
	if (_dsi_has_power_during_handoff_dt(dsi2h)) {
		dsi2h->handoff_active = true;
		return;
	}

	if (dsi2h->phy && dsi2h->phy_powered) {
		/*
		 * post_atomic_disable() keeps PHY/clocks alive when CORE/IPI
		 * stayed busy; avoid slamming PWR_UP=0/SOFT_RESET=0 mid-traffic
		 * and simply re-enter target mode cleanly.
		 */
		if ((dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO) &&
		    dsi2h->cfg.auto_calc_en)
			dw_mipi_dsi2h_set_mode(dsi2h, 1);
		dw_mipi_dsi2h_set_mode(dsi2h, pre_mode);
		dw_mipi_dsi2h_exit_ulps(dsi2h);
		dw_dsi2h_clear_latched_errors(dsi2h);
		regmap_read(dsi2h->regmap, DSI2H_CORE_STATUS, &core_sts);
		regmap_read(dsi2h->regmap, DSI2H_PHY_STATUS, &phy_sts);
		dev_info(dsi2h->dev,
			 "DSI2H re-enabled with held PHY (mode=%u sts=0x%08x psts=0x%08x)\n",
			 pre_mode, core_sts, phy_sts);
		return;
	}

	regmap_field_update_bits_base(dsi2h->fld_pwr_up, 1, 0,
				      NULL, false, false);
	regmap_write(dsi2h->regmap, DSI2H_SOFT_RESET, 0);
	regmap_write(dsi2h->regmap, DSI2H_CRI_LAUNCH, 0);
	regmap_write(dsi2h->regmap, DSI2H_MODE_CTRL, 0);
	usleep_range(50, 100);
	regmap_write(dsi2h->regmap, DSI2H_SOFT_RESET,
		     DSI2H_SYS_RSTN | DSI2H_PHY_RSTN | DSI2H_IPI_RSTN);
	dw_mipi_dsi2h_program_timings(dsi2h);

	ret = dw_mipi_dsi2h_prepare_phy(dsi2h);
	if (ret) {
		dev_err(dsi2h->dev, "CD-PHY configuration failed: %d\n", ret);
		goto err_clks;
	}

	if (dsi2h->phy) {
		ret = phy_power_on(dsi2h->phy);
		if (ret) {
			dev_err(dsi2h->dev, "CD-PHY power-on failed: %d\n", ret);
			regmap_field_update_bits_base(dsi2h->fld_pwr_up, 1, 0,
						      NULL, false, false);
			phy_exit(dsi2h->phy);
			goto err_clks;
		}
		dsi2h->phy_powered = true;
	}

	regmap_field_update_bits_base(dsi2h->fld_pwr_up, 1, 1,
				      NULL, false, false);
	usleep_range(10, 20);

	if ((dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO) &&
	    dsi2h->cfg.auto_calc_en)
		dw_mipi_dsi2h_set_mode(dsi2h, 1);
	dw_mipi_dsi2h_set_mode(dsi2h, pre_mode);
	dw_mipi_dsi2h_exit_ulps(dsi2h);
	dw_dsi2h_clear_latched_errors(dsi2h);
	regmap_read(dsi2h->regmap, DSI2H_CORE_STATUS, &core_sts);
	regmap_read(dsi2h->regmap, DSI2H_PHY_STATUS, &phy_sts);
	dev_info(dsi2h->dev,
		 "DSI2H cold enabled (mode=%u lanes=%u rate=%uMbps sts=0x%08x psts=0x%08x)\n",
		 pre_mode,
		 dsi2h->cfg.lanes, dsi2h->cfg.datarate_mbps,
		 core_sts, phy_sts);
	return;

err_clks:
	dsi2h->host_enabled = false;
	dw_mipi_dsi2h_release_clks_pm(dsi2h);
	return;
err_sys_clk:
	clk_disable_unprepare(dsi2h->sys_clk);
err_pclk:
	clk_disable_unprepare(dsi2h->pclk);
err_pm:
	pm_runtime_put_sync(dsi2h->dev);
}

static void dw_mipi_dsi2h_bridge_atomic_pre_enable(struct drm_bridge *bridge,
						   struct drm_atomic_commit *state)
{
	dw_mipi_dsi2h_enable(bridge_to_dsi2h(bridge));
}

static void dw_mipi_dsi2h_bridge_atomic_enable(struct drm_bridge *bridge,
					       struct drm_atomic_commit *state)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);
	u32 target = dw_mipi_dsi2h_target_mode(dsi2h);
	u32 core_sts = 0, phy_sts = 0;

	if (dsi2h->handoff_active)
		return;

	guard(mutex)(&dsi2h->lock);
	dw_dsi2h_clear_latched_errors(dsi2h);
	dw_mipi_dsi2h_set_mode(dsi2h, target);
	regmap_read(dsi2h->regmap, DSI2H_CORE_STATUS, &core_sts);
	regmap_read(dsi2h->regmap, DSI2H_PHY_STATUS, &phy_sts);
	dev_info(dsi2h->dev, "DSI2H atomic_enable (mode=%u sts=0x%08x psts=0x%08x)\n",
		 target, core_sts, phy_sts);
}

static void dw_mipi_dsi2h_bridge_atomic_disable(struct drm_bridge *bridge,
						struct drm_atomic_commit *state)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);
	u32 sts = 0;
	int ret;

	if (dsi2h->handoff_active)
		return;

	guard(mutex)(&dsi2h->lock);
	ret = regmap_read_poll_timeout(dsi2h->regmap, DSI2H_CORE_STATUS, sts,
				       !(sts & (DSI2H_CORE_BUSY | DSI2H_IPI_BUSY)),
				       DSI2H_CRI_POLL_US, 25000);
	if (!(dsi2h->mode_flags & MIPI_DSI_MODE_VIDEO)) {
		if (ret || (sts & DSI2H_IPI_BUSY)) {
			regmap_update_bits(dsi2h->regmap, DSI2H_SOFT_RESET,
					   DSI2H_IPI_RSTN, 0);
			udelay(5);
			regmap_update_bits(dsi2h->regmap, DSI2H_SOFT_RESET,
					   DSI2H_IPI_RSTN, DSI2H_IPI_RSTN);
		}
		/* Return to CRI Command Mode 2 before panel disable sends 0x28/0x10. */
		dw_mipi_dsi2h_set_mode(dsi2h, 2);
	}
}

static void dw_mipi_dsi2h_bridge_post_atomic_disable(struct drm_bridge *bridge,
						     struct drm_atomic_commit *state)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);
	u32 sts = 0;
	int ret = 0;

	guard(mutex)(&dsi2h->lock);
	dev_info(dsi2h->dev, "DSI2H post_atomic_disable enter (handoff=%d phy=%d)\n",
		 dsi2h->handoff_active, dsi2h->phy_powered);

	if (!dsi2h->handoff_active) {
		regmap_write(dsi2h->regmap, DSI2H_IPI_PIX_PKT_CFG, 0);
		ret = regmap_read_poll_timeout(dsi2h->regmap, DSI2H_CORE_STATUS,
					       sts,
					       !(sts & (DSI2H_CORE_BUSY |
							DSI2H_IPI_BUSY |
							DSI2H_CRI_BUSY)),
					       DSI2H_CRI_POLL_US, 25000);
		if (ret)
			dev_warn(dsi2h->dev,
				 "DSI2H busy before disable (sts=0x%08x); continuing stock teardown\n",
				 sts);
		dw_mipi_dsi2h_set_mode(dsi2h, 0);
	}

	dsi2h->ulps_active = false;
	dsi2h->host_enabled = false;

	if (!dsi2h->handoff_active) {
		regmap_write(dsi2h->regmap, DSI2H_SOFT_RESET, 0);
		regmap_field_update_bits_base(dsi2h->fld_pwr_up, 1, 0,
					      NULL, false, false);
		/*
		 * Always clear MODE_CTRL and CRI_LAUNCH while held in reset so
		 * re-enable starts from op-mode 0 before phy_power_on().
		 */
		regmap_write(dsi2h->regmap, DSI2H_CRI_LAUNCH, 0);
		regmap_write(dsi2h->regmap, DSI2H_MODE_CTRL, 0);
	}

	if (dsi2h->phy_powered) {
		dev_info(dsi2h->dev, "DSI2H phy_power_off\n");
		phy_power_off(dsi2h->phy);
		dev_info(dsi2h->dev, "DSI2H phy_exit\n");
		phy_exit(dsi2h->phy);
		dsi2h->phy_powered = false;
	}

	dw_mipi_dsi2h_release_clks_pm(dsi2h);
	dev_info(dsi2h->dev, "DSI2H post_atomic_disable exit\n");
}

static void dw_mipi_dsi2h_bridge_mode_set(struct drm_bridge *bridge,
					  const struct drm_display_mode *mode,
					  const struct drm_display_mode *adjusted_mode)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);

	drm_mode_copy(&dsi2h->mode, adjusted_mode);
}

static int dw_mipi_dsi2h_bridge_attach(struct drm_bridge *bridge,
				       struct drm_encoder *encoder,
				       enum drm_bridge_attach_flags flags)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);

	encoder->encoder_type = DRM_MODE_ENCODER_DSI;
	return drm_bridge_attach(encoder, dsi2h->panel_bridge, bridge, flags);
}

static const struct drm_bridge_funcs dw_mipi_dsi2h_bridge_funcs = {
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_pre_enable = dw_mipi_dsi2h_bridge_atomic_pre_enable,
	.atomic_enable = dw_mipi_dsi2h_bridge_atomic_enable,
	.atomic_disable = dw_mipi_dsi2h_bridge_atomic_disable,
	.atomic_post_disable = dw_mipi_dsi2h_bridge_post_atomic_disable,
	.mode_set = dw_mipi_dsi2h_bridge_mode_set,
	.attach = dw_mipi_dsi2h_bridge_attach,
};

static int dw_mipi_dsi2h_init_fields(struct dw_mipi_dsi2h *dsi2h)
{
	static const struct reg_field f_pwr = REG_FIELD(DSI2H_PWR_UP, 0, 0);
	static const struct reg_field f_fmt = REG_FIELD(DSI2H_IPI_COLOR_MAN_CFG, 0, 3);
	static const struct reg_field f_depth = REG_FIELD(DSI2H_IPI_COLOR_MAN_CFG, 4, 7);
	static const struct reg_field f_lanes = REG_FIELD(DSI2H_PHY_MODE_CFG, 4, 5);

	dsi2h->fld_pwr_up = devm_regmap_field_alloc(dsi2h->dev, dsi2h->regmap, f_pwr);
	if (IS_ERR(dsi2h->fld_pwr_up))
		return PTR_ERR(dsi2h->fld_pwr_up);

	dsi2h->fld_ipi_fmt = devm_regmap_field_alloc(dsi2h->dev, dsi2h->regmap, f_fmt);
	if (IS_ERR(dsi2h->fld_ipi_fmt))
		return PTR_ERR(dsi2h->fld_ipi_fmt);

	dsi2h->fld_ipi_depth = devm_regmap_field_alloc(dsi2h->dev, dsi2h->regmap, f_depth);
	if (IS_ERR(dsi2h->fld_ipi_depth))
		return PTR_ERR(dsi2h->fld_ipi_depth);

	dsi2h->fld_phy_lanes = devm_regmap_field_alloc(dsi2h->dev, dsi2h->regmap, f_lanes);
	if (IS_ERR(dsi2h->fld_phy_lanes))
		return PTR_ERR(dsi2h->fld_phy_lanes);

	return 0;
}

static int dw_mipi_dsi2h_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dw_mipi_dsi2h *dsi2h;
	void __iomem *base;
	int ret;

	dsi2h = devm_drm_bridge_alloc(dev, struct dw_mipi_dsi2h, bridge,
				      &dw_mipi_dsi2h_bridge_funcs);
	if (IS_ERR(dsi2h))
		return PTR_ERR(dsi2h);

	dsi2h->dev = dev;
	ret = devm_mutex_init(dev, &dsi2h->lock);
	if (ret)
		return ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return dev_err_probe(dev, PTR_ERR(base), "failed to map DSI2H registers\n");

	dsi2h->regmap = devm_regmap_init_mmio(dev, base, &dw_dsi2h_regmap_cfg);
	if (IS_ERR(dsi2h->regmap))
		return PTR_ERR(dsi2h->regmap);

	ret = dw_mipi_dsi2h_init_fields(dsi2h);
	if (ret)
		return ret;

	dsi2h->phy = devm_phy_optional_get(dev, "dphy");
	if (IS_ERR(dsi2h->phy))
		return dev_err_probe(dev, PTR_ERR(dsi2h->phy), "failed to get dphy\n");
	if (!dsi2h->phy) {
		dsi2h->phy = devm_phy_optional_get(dev, "cdphy");
		if (IS_ERR(dsi2h->phy))
			return dev_err_probe(dev, PTR_ERR(dsi2h->phy), "failed to get cdphy\n");
	}

	dsi2h->pix_clk = devm_clk_get_optional(dev, "pix");
	if (IS_ERR(dsi2h->pix_clk))
		return PTR_ERR(dsi2h->pix_clk);

	dsi2h->sys_clk = devm_clk_get_optional(dev, "sys");
	if (IS_ERR(dsi2h->sys_clk))
		return PTR_ERR(dsi2h->sys_clk);

	dsi2h->pclk = devm_clk_get_optional(dev, "pclk");
	if (IS_ERR(dsi2h->pclk))
		return PTR_ERR(dsi2h->pclk);

	dsi2h->irq = platform_get_irq_optional(pdev, 0);
	if (dsi2h->irq < 0 && dsi2h->irq != -ENXIO)
		return dsi2h->irq;

	dw_dsi2h_import_device_config(dsi2h);
	platform_set_drvdata(pdev, dsi2h);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	dsi2h->bridge.driver_private = dsi2h;
	dsi2h->bridge.of_node = dev->of_node;

	dsi2h->dsi_host.ops = &dw_mipi_dsi2h_host_ops;
	dsi2h->dsi_host.dev = dev;
	return mipi_dsi_host_register(&dsi2h->dsi_host);
}

static void dw_mipi_dsi2h_remove(struct platform_device *pdev)
{
	struct dw_mipi_dsi2h *dsi2h = platform_get_drvdata(pdev);

	dw_mipi_dsi2h_release_clks_pm(dsi2h);
	mipi_dsi_host_unregister(&dsi2h->dsi_host);
}

static const struct of_device_id dw_mipi_dsi2h_of_match[] = {
	{ .compatible = "verisilicon,dc9x00-mipi-dsi2h" },
	{ }
};
MODULE_DEVICE_TABLE(of, dw_mipi_dsi2h_of_match);

static struct platform_driver dw_mipi_dsi2h_driver = {
	.probe = dw_mipi_dsi2h_probe,
	.remove = dw_mipi_dsi2h_remove,
	.driver = {
		.name = "verisilicon-dsi2h",
		.of_match_table = dw_mipi_dsi2h_of_match,
	},
};
module_platform_driver(dw_mipi_dsi2h_driver);

MODULE_DESCRIPTION("Verisilicon DC9x00 MIPI DSI2 Host DRM bridge driver");
MODULE_LICENSE("GPL");
