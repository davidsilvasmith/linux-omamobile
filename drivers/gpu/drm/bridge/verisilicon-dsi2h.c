// SPDX-License-Identifier: GPL-2.0
/*
 * Synopsys DesignWare MIPI DSI2 host of the Verisilicon DC9x00 display
 * controller in the Google Tensor G6 (Malibu).
 *
 * Only command-mode panels on a D-PHY are supported.
 *
 * The register layout and the setup sequence are from the vsi-drm driver in
 * Google's kernel (bridge/synopsys/dsi2host/dw-mipi-dsi2h.c):
 * Copyright (c) 2020-2021 Synopsys, Inc. and/or its affiliates.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/minmax.h>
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

#define DSI2H_PWR_UP			0x000c
#define DSI2H_SOFT_RESET		0x0010
#define DSI2H_IPI_RSTN			BIT(0)
#define DSI2H_PHY_RSTN			BIT(1)
#define DSI2H_SYS_RSTN			BIT(2)
#define DSI2H_MODE_CTRL			0x0018
#define DSI2H_MODE_STATUS		0x001c
#define DSI2H_MODE_IDLE			0
#define DSI2H_MODE_COMMAND		2
#define DSI2H_MODE_DATA_STREAM		4
#define DSI2H_CORE_STATUS		0x0020
#define DSI2H_CORE_BUSY			BIT(0)
#define DSI2H_IPI_BUSY			BIT(8)
#define DSI2H_CRI_BUSY			BIT(16)
#define DSI2H_CRI_RD_DATA_AVAIL		BIT(18)
#define DSI2H_MANUAL_MODE_CFG		0x0024
#define DSI2H_MANUAL_MODE_EN		BIT(0)

#define DSI2H_TO_HSTX_CFG		0x0048
#define DSI2H_TO_HSTXRDY_CFG		0x004c
#define DSI2H_TO_LPRX_CFG		0x0050
#define DSI2H_TO_LPTXRDY_CFG		0x0054
#define DSI2H_TO_LPTXTRIG_CFG		0x0058
#define DSI2H_TO_LPTXULPS_CFG		0x005c
#define DSI2H_TO_BTA_CFG		0x0060

#define DSI2H_PHY_MODE_CFG		0x0100
#define DSI2H_PHY_TYPE_CPHY		BIT(0)
#define DSI2H_PHY_LANES			GENMASK(5, 4)
#define DSI2H_PPI_WIDTH			GENMASK(9, 8)
#define DSI2H_PPI_WIDTH_16BIT		1
#define DSI2H_HS_TRANSFEREN_EN		BIT(12)
#define DSI2H_PHY_CLK_CFG		0x0104
#define DSI2H_CLK_NON_CONTINUOUS	BIT(0)
#define DSI2H_LPTX_CLK_DIV		GENMASK(13, 8)
#define DSI2H_PHY_STATUS		0x0108
#define DSI2H_PHY_LP2HS_MAN_CFG		0x010c
#define DSI2H_PHY_HS2LP_MAN_CFG		0x0114
#define DSI2H_PHY_MAX_RD_T_MAN_CFG	0x011c
#define DSI2H_PHY_ESC_CMD_T_MAN_CFG	0x0124
#define DSI2H_PHY_ESC_BYTE_T_MAN_CFG	0x012c
#define DSI2H_PHY_IPI_RATIO_MAN_CFG	0x0134
#define DSI2H_PHY_IPI_RATIO		GENMASK(21, 0)
#define DSI2H_PHY_SYS_RATIO_MAN_CFG	0x013c
#define DSI2H_PHY_SYS_RATIO		GENMASK(16, 0)

#define DSI2H_DSI_GENERAL_CFG		0x0200
#define DSI2H_EOTP_TX_EN		BIT(0)
#define DSI2H_BTA_EN			BIT(1)
#define DSI2H_DSI_VCID_CFG		0x0204
#define DSI2H_DSI_SCRAMBLING_CFG	0x0208
#define DSI2H_DSI_VID_TX_CFG		0x020c
#define DSI2H_VID_MODE_TYPE		GENMASK(1, 0)
#define DSI2H_BLK_HSA_HS_EN		BIT(4)
#define DSI2H_BLK_HBP_HS_EN		BIT(5)
#define DSI2H_BLK_HFP_HS_EN		BIT(6)
#define DSI2H_BLK_VSA_HS_EN		BIT(12)
#define DSI2H_BLK_VBP_HS_EN		BIT(13)
#define DSI2H_BLK_VFP_HS_EN		BIT(14)
#define DSI2H_DSI_MAX_RPS_CFG		0x0210
#define DSI2H_DSI_TEAR_EFFECT_CFG	0x0214
#define DSI2H_AUTO_TEAR_BTA_DISABLE	BIT(0)
#define DSI2H_DSI_DS_TX_CFG		0x0218

/* Command Register Interface (CRI) */
#define DSI2H_CRI_TX_HDR		0x02c0
#define DSI2H_CMD_TX_MODE_LP		BIT(24)
#define DSI2H_CMD_HDR_RD		BIT(28)
#define DSI2H_CMD_HDR_LONG		BIT(29)
#define DSI2H_CRI_TX_PLD		0x02c4
#define DSI2H_CRI_RX_HDR		0x02c8
#define DSI2H_RX_HDR_DATA_TYPE		GENMASK(5, 0)
#define DSI2H_RX_HDR_WC			GENMASK(23, 8)
#define DSI2H_CRI_RX_PLD		0x02cc
#define DSI2H_CRI_TX_CTRL		0x02d0

/* Image Pixel Interface (IPI) */
#define DSI2H_IPI_COLOR_MAN_CFG		0x0300
#define DSI2H_IPI_FORMAT		GENMASK(3, 0)
#define DSI2H_IPI_FORMAT_RGB		0x0
#define DSI2H_IPI_FORMAT_COMPRESSED	0xb
#define DSI2H_IPI_DEPTH			GENMASK(7, 4)
#define DSI2H_IPI_DEPTH_8_BIT		0x5
#define DSI2H_IPI_PIX_PKT_CFG		0x0344
#define DSI2H_IPI_HIBERNATE_CFG		0x0348

#define DSI2H_INT_ST_MAIN		0x0400
#define DSI2H_INT_ST_PHY		0x0420
#define DSI2H_INT_ST_TO			0x0424
#define DSI2H_INT_ST_ACK		0x0428
#define DSI2H_INT_ST_IPI		0x042c
#define DSI2H_INT_MASK_PHY		0x0460
#define DSI2H_INT_MASK_TO		0x0464
#define DSI2H_INT_MASK_ACK		0x0468
#define DSI2H_INT_MASK_IPI		0x046c
#define DSI2H_INT_MASK_PRI		0x0470
#define DSI2H_INT_MASK_CRI		0x0474

#define DSI2H_POLL_US			50
#define DSI2H_TIMEOUT_US		50000
#define DSI2H_IDLE_TIMEOUT_US		25000

#define DSI2H_PCLK_HZ			300000000UL
#define DSI2H_PIX_CLK_HZ		150000000UL

/* In the order of the hs_en property */
static const u32 dw_dsi2h_blk_hs_en[] = {
	DSI2H_BLK_VFP_HS_EN,
	DSI2H_BLK_VBP_HS_EN,
	DSI2H_BLK_VSA_HS_EN,
	DSI2H_BLK_HFP_HS_EN,
	DSI2H_BLK_HBP_HS_EN,
	DSI2H_BLK_HSA_HS_EN,
};

/* The clocks are in kHz. */
struct dw_dsi2h_link_cfg {
	u32 max_data_lanes;
	u32 high_speed;
	u32 datarate_mbps;
	u32 ipi_clk;
	u32 sys_clk;
	u32 lptx_clk;
	u32 lp2hs_time;
	u32 hs2lp_time;
	u32 eotp;
	u32 bta;
	u32 tear_effect;
	u32 hs_en[ARRAY_SIZE(dw_dsi2h_blk_hs_en)];
	u32 vid_mode_type;
	bool hs_link_enable;
};

struct dw_mipi_dsi2h {
	struct drm_bridge bridge;
	struct drm_bridge *panel_bridge;
	struct mipi_dsi_host dsi_host;
	struct mipi_dsi_device *dsi_dev;
	struct device *dev;
	struct regmap *regmap;
	struct phy *phy;
	struct clk *pix_clk;
	struct clk *sys_clk;
	struct clk *pclk;
	/* Serializes the transfers and the bridge state. */
	struct mutex lock;

	struct dw_dsi2h_link_cfg cfg;
	struct drm_display_mode mode;
	/* The clocks, the host and the PHY are on. */
	bool enabled;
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

/* The values that Google's device trees have for this SoC */
static const struct dw_dsi2h_link_cfg dw_dsi2h_default_cfg = {
	.max_data_lanes = 4,
	.high_speed = 1,
	.datarate_mbps = 1368,
	.ipi_clk = 75000,
	.sys_clk = 300000,
	.lptx_clk = 20000,
	.lp2hs_time = 0x009b00d4,
	.hs2lp_time = 0x006a80cc,
	.eotp = 1,
	.bta = 1,
	.tear_effect = 1,
	.hs_en = { 1, 1, 1, 0, 1, 1 },
	.vid_mode_type = 2,
};

static int dw_dsi2h_parse_dt(struct dw_mipi_dsi2h *dsi2h)
{
	struct device_node *np = dsi2h->dev->of_node;
	struct dw_dsi2h_link_cfg *cfg = &dsi2h->cfg;
	u32 is_cphy = 0, ppi_width = DSI2H_PPI_WIDTH_16BIT;

	*cfg = dw_dsi2h_default_cfg;

	of_property_read_u32(np, "is_cphy", &is_cphy);
	of_property_read_u32(np, "ppi_width", &ppi_width);
	if (is_cphy || ppi_width != DSI2H_PPI_WIDTH_16BIT)
		return dev_err_probe(dsi2h->dev, -EOPNOTSUPP,
				     "only a 16-bit D-PHY is supported\n");

	of_property_read_u32(np, "max_data_lanes", &cfg->max_data_lanes);
	of_property_read_u32(np, "high_speed", &cfg->high_speed);
	of_property_read_u32(np, "datarate", &cfg->datarate_mbps);
	of_property_read_u32(np, "ipi_clk", &cfg->ipi_clk);
	of_property_read_u32(np, "sys_clk", &cfg->sys_clk);
	of_property_read_u32(np, "lptx_clk", &cfg->lptx_clk);
	of_property_read_u32(np, "lp2hs_time", &cfg->lp2hs_time);
	of_property_read_u32(np, "hs2lp_time", &cfg->hs2lp_time);
	of_property_read_u32(np, "eotp", &cfg->eotp);
	of_property_read_u32(np, "bta", &cfg->bta);
	of_property_read_u32(np, "tear_effect", &cfg->tear_effect);
	of_property_read_u32_array(np, "hs_en", cfg->hs_en, ARRAY_SIZE(cfg->hs_en));
	of_property_read_u32(np, "vid_mode_type", &cfg->vid_mode_type);
	cfg->hs_link_enable = of_property_read_bool(np, "hs_link_enable");

	if (!cfg->datarate_mbps || !cfg->ipi_clk || !cfg->sys_clk || !cfg->lptx_clk)
		return dev_err_probe(dsi2h->dev, -EINVAL, "invalid link rate\n");

	return 0;
}

static int dw_dsi2h_wait_not_busy(struct dw_mipi_dsi2h *dsi2h, u32 busy,
				  u32 timeout_us)
{
	u32 status;

	return regmap_read_poll_timeout(dsi2h->regmap, DSI2H_CORE_STATUS, status,
					!(status & busy), DSI2H_POLL_US, timeout_us);
}

static int dw_dsi2h_wait_rd_data(struct dw_mipi_dsi2h *dsi2h)
{
	u32 status;

	return regmap_read_poll_timeout(dsi2h->regmap, DSI2H_CORE_STATUS, status,
					status & DSI2H_CRI_RD_DATA_AVAIL,
					DSI2H_POLL_US, DSI2H_TIMEOUT_US);
}

static void dw_dsi2h_report_timeout(struct dw_mipi_dsi2h *dsi2h, u32 hdr)
{
	u32 core = 0, mode = 0, phy = 0, st_main = 0, st_phy = 0, st_to = 0, st_ack = 0;

	regmap_read(dsi2h->regmap, DSI2H_CORE_STATUS, &core);
	regmap_read(dsi2h->regmap, DSI2H_MODE_STATUS, &mode);
	regmap_read(dsi2h->regmap, DSI2H_PHY_STATUS, &phy);
	regmap_read(dsi2h->regmap, DSI2H_INT_ST_MAIN, &st_main);
	regmap_read(dsi2h->regmap, DSI2H_INT_ST_PHY, &st_phy);
	regmap_read(dsi2h->regmap, DSI2H_INT_ST_TO, &st_to);
	regmap_read(dsi2h->regmap, DSI2H_INT_ST_ACK, &st_ack);
	dev_err_ratelimited(dsi2h->dev,
			    "command 0x%08x timed out: core 0x%08x mode %u phy 0x%08x int 0x%08x/0x%08x/0x%08x/0x%08x\n",
			    hdr, core, mode, phy, st_main, st_phy, st_to, st_ack);
}

static int dw_dsi2h_send_header(struct dw_mipi_dsi2h *dsi2h, u32 hdr)
{
	return regmap_write(dsi2h->regmap, DSI2H_CRI_TX_HDR, hdr);
}

static int dw_dsi2h_wait_sent(struct dw_mipi_dsi2h *dsi2h, u32 hdr)
{
	int ret;

	ret = dw_dsi2h_wait_not_busy(dsi2h, DSI2H_CRI_BUSY, DSI2H_TIMEOUT_US);
	if (ret)
		dw_dsi2h_report_timeout(dsi2h, hdr);

	return ret;
}

static ssize_t dw_dsi2h_read_response(struct dw_mipi_dsi2h *dsi2h,
				      const struct mipi_dsi_msg *msg, u32 tx_hdr)
{
	u8 *rx_buf = msg->rx_buf;
	size_t i, j, len;
	u32 hdr, val;
	int ret;

	ret = dw_dsi2h_wait_rd_data(dsi2h);
	if (ret) {
		dw_dsi2h_report_timeout(dsi2h, tx_hdr);
		return ret;
	}

	ret = regmap_read(dsi2h->regmap, DSI2H_CRI_RX_HDR, &hdr);
	if (ret)
		return ret;

	switch (FIELD_GET(DSI2H_RX_HDR_DATA_TYPE, hdr)) {
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
	case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
	case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
		len = min(msg->rx_len, 2);
		for (i = 0; i < len; i++)
			rx_buf[i] = hdr >> (8 * (i + 1));
		return len;
	case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
	case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
		/* Empty the FIFO even if there is more than was asked for. */
		len = FIELD_GET(DSI2H_RX_HDR_WC, hdr);
		for (i = 0; i < len; i += 4) {
			ret = dw_dsi2h_wait_rd_data(dsi2h);
			if (ret)
				return ret;
			ret = regmap_read(dsi2h->regmap, DSI2H_CRI_RX_PLD, &val);
			if (ret)
				return ret;
			for (j = i; j < min3(i + 4, len, msg->rx_len); j++)
				rx_buf[j] = val >> (8 * (j - i));
		}
		return min(len, msg->rx_len);
	case MIPI_DSI_RX_ACKNOWLEDGE_AND_ERROR_REPORT:
		dev_err_ratelimited(dsi2h->dev, "panel reported error 0x%04lx\n",
				    FIELD_GET(DSI2H_RX_HDR_WC, hdr));
		return -EIO;
	default:
		return -EPROTO;
	}
}

static ssize_t dw_mipi_dsi2h_host_transfer(struct mipi_dsi_host *host,
					   const struct mipi_dsi_msg *msg)
{
	struct dw_mipi_dsi2h *dsi2h = host_to_dsi2h(host);
	u32 lp = msg->flags & MIPI_DSI_MSG_USE_LPM ? DSI2H_CMD_TX_MODE_LP : 0;
	bool read = msg->rx_buf && msg->rx_len;
	struct mipi_dsi_packet packet;
	size_t i;
	u32 hdr;
	int ret;

	ret = mipi_dsi_create_packet(&packet, msg);
	if (ret)
		return ret;

	guard(mutex)(&dsi2h->lock);

	if (!dsi2h->enabled)
		return -ESHUTDOWN;

	ret = dw_dsi2h_wait_sent(dsi2h, 0);
	if (ret)
		return ret;

	if (read) {
		hdr = MIPI_DSI_SET_MAXIMUM_RETURN_PACKET_SIZE |
		      (msg->rx_len & 0xffff) << 8 | lp;
		ret = dw_dsi2h_send_header(dsi2h, hdr);
		if (ret)
			return ret;
		ret = dw_dsi2h_wait_sent(dsi2h, hdr);
		if (ret)
			return ret;
	}

	for (i = 0; i < packet.payload_length; i += sizeof(__le32)) {
		__le32 word = 0;

		memcpy(&word, packet.payload + i,
		       min(packet.payload_length - i, sizeof(word)));
		ret = regmap_write(dsi2h->regmap, DSI2H_CRI_TX_PLD, le32_to_cpu(word));
		if (ret)
			return ret;
	}

	hdr = packet.header[0] | packet.header[1] << 8 | packet.header[2] << 16 | lp;
	if (read)
		hdr |= DSI2H_CMD_HDR_RD;
	if (mipi_dsi_packet_format_is_long(msg->type))
		hdr |= DSI2H_CMD_HDR_LONG;

	ret = dw_dsi2h_send_header(dsi2h, hdr);
	if (ret)
		return ret;

	if (read)
		return dw_dsi2h_read_response(dsi2h, msg, hdr);

	ret = dw_dsi2h_wait_sent(dsi2h, hdr);
	return ret ?: packet.size;
}

static int dw_mipi_dsi2h_host_attach(struct mipi_dsi_host *host,
				     struct mipi_dsi_device *device)
{
	struct dw_mipi_dsi2h *dsi2h = host_to_dsi2h(host);
	struct drm_bridge *bridge;

	if (!device->lanes || device->lanes > dsi2h->cfg.max_data_lanes) {
		dev_err(dsi2h->dev, "%u lanes requested, 1 to %u supported\n",
			device->lanes, dsi2h->cfg.max_data_lanes);
		return -EINVAL;
	}

	if (device->mode_flags & MIPI_DSI_MODE_VIDEO ||
	    device->format != MIPI_DSI_FMT_RGB888) {
		dev_err(dsi2h->dev, "only RGB888 command-mode panels are supported\n");
		return -EOPNOTSUPP;
	}

	bridge = devm_drm_of_get_bridge(dsi2h->dev, dsi2h->dev->of_node, 1, 0);
	if (IS_ERR(bridge))
		return PTR_ERR(bridge);

	bridge->pre_enable_prev_first = true;
	dsi2h->panel_bridge = bridge;
	dsi2h->dsi_dev = device;

	drm_bridge_add(&dsi2h->bridge);
	return 0;
}

static int dw_mipi_dsi2h_host_detach(struct mipi_dsi_host *host,
				     struct mipi_dsi_device *device)
{
	struct dw_mipi_dsi2h *dsi2h = host_to_dsi2h(host);

	drm_bridge_remove(&dsi2h->bridge);
	dsi2h->panel_bridge = NULL;
	dsi2h->dsi_dev = NULL;
	return 0;
}

static const struct mipi_dsi_host_ops dw_mipi_dsi2h_host_ops = {
	.attach = dw_mipi_dsi2h_host_attach,
	.detach = dw_mipi_dsi2h_host_detach,
	.transfer = dw_mipi_dsi2h_host_transfer,
};

static int dw_mipi_dsi2h_set_mode(struct dw_mipi_dsi2h *dsi2h, u32 mode)
{
	u32 status;
	int ret;

	/* A write to MODE_CTRL while the IPI is busy hangs the bus. */
	ret = dw_dsi2h_wait_not_busy(dsi2h, DSI2H_IPI_BUSY, DSI2H_TIMEOUT_US);
	if (ret) {
		dev_warn(dsi2h->dev, "pixel interface busy, mode %u not set\n", mode);
		return ret;
	}

	ret = regmap_write(dsi2h->regmap, DSI2H_MODE_CTRL, mode);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(dsi2h->regmap, DSI2H_MODE_STATUS, status,
				       status == mode, DSI2H_POLL_US,
				       DSI2H_TIMEOUT_US);
	if (ret)
		dev_warn(dsi2h->dev, "mode %u not reached (status %u)\n", mode, status);

	return ret;
}

static void dw_dsi2h_config(struct dw_mipi_dsi2h *dsi2h)
{
	const struct dw_dsi2h_link_cfg *cfg = &dsi2h->cfg;
	const struct mipi_dsi_device *dsi_dev = dsi2h->dsi_dev;
	u32 hstx_clk = cfg->datarate_mbps * 1000 / 16;
	u32 ipi_clk = clk_get_rate(dsi2h->pix_clk) / 1000 ?: cfg->ipi_clk;
	u32 lptx_div = clamp(cfg->sys_clk / cfg->lptx_clk / 2, 1U, 63U);
	u32 general = 0, vid_tx = FIELD_PREP(DSI2H_VID_MODE_TYPE, cfg->vid_mode_type);
	unsigned int i;

	if (cfg->eotp && !(dsi_dev->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET))
		general |= DSI2H_EOTP_TX_EN;
	if (cfg->bta)
		general |= DSI2H_BTA_EN;
	for (i = 0; i < ARRAY_SIZE(cfg->hs_en); i++)
		if (cfg->hs_en[i])
			vid_tx |= dw_dsi2h_blk_hs_en[i];

	const struct reg_sequence seq[] = {
		/* Timeouts, 0 is off */
		{ DSI2H_TO_HSTX_CFG, 0 },
		{ DSI2H_TO_HSTXRDY_CFG, 0xffff },
		{ DSI2H_TO_LPRX_CFG, 0xffff },
		{ DSI2H_TO_LPTXRDY_CFG, 0xffff },
		{ DSI2H_TO_LPTXTRIG_CFG, 0xffff },
		{ DSI2H_TO_LPTXULPS_CFG, 0xffff },
		{ DSI2H_TO_BTA_CFG, 0xffff },
		/* The automatic timing calculation needs video mode. */
		{ DSI2H_MANUAL_MODE_CFG, DSI2H_MANUAL_MODE_EN },

		{ DSI2H_PHY_MODE_CFG,
		  FIELD_PREP(DSI2H_PHY_LANES, dsi_dev->lanes - 1) |
		  FIELD_PREP(DSI2H_PPI_WIDTH, DSI2H_PPI_WIDTH_16BIT) |
		  (cfg->high_speed ? DSI2H_HS_TRANSFEREN_EN : 0) },
		{ DSI2H_PHY_CLK_CFG,
		  FIELD_PREP(DSI2H_LPTX_CLK_DIV, lptx_div) |
		  (dsi_dev->mode_flags & MIPI_DSI_CLOCK_NON_CONTINUOUS ?
		   DSI2H_CLK_NON_CONTINUOUS : 0) },
		{ DSI2H_PHY_IPI_RATIO_MAN_CFG,
		  div_u64((u64)hstx_clk << 16, ipi_clk) & DSI2H_PHY_IPI_RATIO },
		{ DSI2H_PHY_SYS_RATIO_MAN_CFG,
		  div_u64((u64)hstx_clk << 16, cfg->sys_clk) & DSI2H_PHY_SYS_RATIO },
		{ DSI2H_PHY_HS2LP_MAN_CFG, cfg->hs2lp_time },
		{ DSI2H_PHY_LP2HS_MAN_CFG, cfg->lp2hs_time },
		{ DSI2H_PHY_MAX_RD_T_MAN_CFG, 8 * hstx_clk / 1000 },
		/* Google's driver has these two as fixed numbers. */
		{ DSI2H_PHY_ESC_CMD_T_MAN_CFG, 8645076 },
		{ DSI2H_PHY_ESC_BYTE_T_MAN_CFG, 4715496 },

		{ DSI2H_DSI_GENERAL_CFG, general },
		{ DSI2H_DSI_VCID_CFG, dsi_dev->channel },
		{ DSI2H_DSI_SCRAMBLING_CFG, 0 },
		{ DSI2H_DSI_VID_TX_CFG, vid_tx },
		{ DSI2H_DSI_MAX_RPS_CFG, 1000 },
		{ DSI2H_DSI_TEAR_EFFECT_CFG,
		  cfg->tear_effect ? DSI2H_AUTO_TEAR_BTA_DISABLE : 0 },
		{ DSI2H_DSI_DS_TX_CFG, cfg->hs_link_enable },

		{ DSI2H_IPI_HIBERNATE_CFG, 0 },
		{ DSI2H_IPI_PIX_PKT_CFG, dsi2h->mode.hdisplay },
		{ DSI2H_IPI_COLOR_MAN_CFG,
		  FIELD_PREP(DSI2H_IPI_FORMAT, dsi_dev->dsc ?
			     DSI2H_IPI_FORMAT_COMPRESSED : DSI2H_IPI_FORMAT_RGB) |
		  FIELD_PREP(DSI2H_IPI_DEPTH, DSI2H_IPI_DEPTH_8_BIT) },

		{ DSI2H_INT_MASK_PHY, 0x0003001f },
		{ DSI2H_INT_MASK_TO, 0 },
		{ DSI2H_INT_MASK_ACK, 0x0000ffff },
		{ DSI2H_INT_MASK_IPI, 0x000f010f },
		{ DSI2H_INT_MASK_PRI, 0x00000003 },
		{ DSI2H_INT_MASK_CRI, 0x003f007f },
	};

	regmap_multi_reg_write(dsi2h->regmap, seq, ARRAY_SIZE(seq));
}

/* The INT_ST registers clear on read. */
static void dw_dsi2h_clear_errors(struct dw_mipi_dsi2h *dsi2h)
{
	u32 val;

	regmap_read(dsi2h->regmap, DSI2H_INT_ST_PHY, &val);
	regmap_read(dsi2h->regmap, DSI2H_INT_ST_TO, &val);
	regmap_read(dsi2h->regmap, DSI2H_INT_ST_ACK, &val);
	regmap_read(dsi2h->regmap, DSI2H_INT_ST_IPI, &val);
}

static int dw_dsi2h_clks_on(struct dw_mipi_dsi2h *dsi2h)
{
	int ret;

	ret = pm_runtime_resume_and_get(dsi2h->dev);
	if (ret < 0)
		return ret;

	/* The CPM firmware ungates these clocks only when their rate is set. */
	clk_set_rate(dsi2h->pclk, DSI2H_PCLK_HZ);
	clk_set_rate(dsi2h->pix_clk, DSI2H_PIX_CLK_HZ);

	ret = clk_prepare_enable(dsi2h->pclk);
	if (ret)
		goto err_pm;
	ret = clk_prepare_enable(dsi2h->sys_clk);
	if (ret)
		goto err_pclk;
	ret = clk_prepare_enable(dsi2h->pix_clk);
	if (ret)
		goto err_sys_clk;

	return 0;

err_sys_clk:
	clk_disable_unprepare(dsi2h->sys_clk);
err_pclk:
	clk_disable_unprepare(dsi2h->pclk);
err_pm:
	pm_runtime_put_sync(dsi2h->dev);
	return ret;
}

static void dw_dsi2h_clks_off(struct dw_mipi_dsi2h *dsi2h)
{
	clk_disable_unprepare(dsi2h->pix_clk);
	clk_disable_unprepare(dsi2h->sys_clk);
	clk_disable_unprepare(dsi2h->pclk);
	pm_runtime_put_sync(dsi2h->dev);
}

static void dw_dsi2h_hold_reset(struct dw_mipi_dsi2h *dsi2h)
{
	regmap_write(dsi2h->regmap, DSI2H_SOFT_RESET, 0);
	regmap_write(dsi2h->regmap, DSI2H_PWR_UP, 0);
	regmap_write(dsi2h->regmap, DSI2H_CRI_TX_CTRL, 0);
	regmap_write(dsi2h->regmap, DSI2H_MODE_CTRL, DSI2H_MODE_IDLE);
}

static int dw_dsi2h_enable(struct dw_mipi_dsi2h *dsi2h)
{
	union phy_configure_opts opts = {};
	int ret;

	ret = phy_mipi_dphy_get_default_config_for_hsclk(dsi2h->cfg.datarate_mbps * 1000000ULL,
							 dsi2h->dsi_dev->lanes,
							 &opts.mipi_dphy);
	if (ret)
		return ret;

	ret = dw_dsi2h_clks_on(dsi2h);
	if (ret)
		return ret;

	dw_dsi2h_hold_reset(dsi2h);
	usleep_range(50, 100);
	regmap_write(dsi2h->regmap, DSI2H_SOFT_RESET,
		     DSI2H_SYS_RSTN | DSI2H_PHY_RSTN | DSI2H_IPI_RSTN);
	dw_dsi2h_config(dsi2h);

	ret = phy_init(dsi2h->phy);
	if (ret)
		goto err_reset;

	ret = phy_configure(dsi2h->phy, &opts);
	if (ret)
		goto err_phy_exit;

	regmap_write(dsi2h->regmap, DSI2H_PWR_UP, 1);
	usleep_range(10, 20);

	ret = phy_power_on(dsi2h->phy);
	if (ret)
		goto err_phy_exit;

	/* The panel gets its setup commands before the pixel stream starts. */
	ret = dw_mipi_dsi2h_set_mode(dsi2h, DSI2H_MODE_COMMAND);
	if (ret)
		goto err_phy_off;

	dw_dsi2h_clear_errors(dsi2h);
	return 0;

err_phy_off:
	phy_power_off(dsi2h->phy);
err_phy_exit:
	phy_exit(dsi2h->phy);
err_reset:
	dw_dsi2h_hold_reset(dsi2h);
	dw_dsi2h_clks_off(dsi2h);
	return ret;
}

static void dw_mipi_dsi2h_bridge_atomic_pre_enable(struct drm_bridge *bridge,
						   struct drm_atomic_commit *state)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);
	int ret;

	guard(mutex)(&dsi2h->lock);

	if (dsi2h->enabled)
		return;

	ret = dw_dsi2h_enable(dsi2h);
	if (ret) {
		dev_err(dsi2h->dev, "failed to enable the DSI host: %d\n", ret);
		return;
	}

	dsi2h->enabled = true;
}

static void dw_mipi_dsi2h_bridge_atomic_enable(struct drm_bridge *bridge,
					       struct drm_atomic_commit *state)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);

	guard(mutex)(&dsi2h->lock);

	/* The registers can't be accessed without the clocks. */
	if (!dsi2h->enabled)
		return;

	dw_dsi2h_clear_errors(dsi2h);
	dw_mipi_dsi2h_set_mode(dsi2h, DSI2H_MODE_DATA_STREAM);
}

static void dw_mipi_dsi2h_bridge_atomic_disable(struct drm_bridge *bridge,
						struct drm_atomic_commit *state)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);

	guard(mutex)(&dsi2h->lock);

	if (!dsi2h->enabled)
		return;

	if (dw_dsi2h_wait_not_busy(dsi2h, DSI2H_CORE_BUSY | DSI2H_IPI_BUSY,
				   DSI2H_IDLE_TIMEOUT_US)) {
		regmap_clear_bits(dsi2h->regmap, DSI2H_SOFT_RESET, DSI2H_IPI_RSTN);
		udelay(5);
		regmap_set_bits(dsi2h->regmap, DSI2H_SOFT_RESET, DSI2H_IPI_RSTN);
	}

	/* The panel still gets its display off and sleep commands. */
	dw_mipi_dsi2h_set_mode(dsi2h, DSI2H_MODE_COMMAND);
}

static void dw_mipi_dsi2h_bridge_atomic_post_disable(struct drm_bridge *bridge,
						     struct drm_atomic_commit *state)
{
	struct dw_mipi_dsi2h *dsi2h = bridge_to_dsi2h(bridge);

	guard(mutex)(&dsi2h->lock);

	if (!dsi2h->enabled)
		return;

	dsi2h->enabled = false;

	if (dw_dsi2h_wait_not_busy(dsi2h, DSI2H_CORE_BUSY | DSI2H_IPI_BUSY | DSI2H_CRI_BUSY,
				   DSI2H_IDLE_TIMEOUT_US))
		dev_warn(dsi2h->dev, "DSI host still busy, turning it off anyway\n");

	dw_mipi_dsi2h_set_mode(dsi2h, DSI2H_MODE_IDLE);
	dw_dsi2h_hold_reset(dsi2h);
	phy_power_off(dsi2h->phy);
	phy_exit(dsi2h->phy);
	dw_dsi2h_clks_off(dsi2h);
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
	.atomic_post_disable = dw_mipi_dsi2h_bridge_atomic_post_disable,
	.mode_set = dw_mipi_dsi2h_bridge_mode_set,
	.attach = dw_mipi_dsi2h_bridge_attach,
};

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
		return PTR_ERR(base);

	dsi2h->regmap = devm_regmap_init_mmio(dev, base, &dw_dsi2h_regmap_cfg);
	if (IS_ERR(dsi2h->regmap))
		return PTR_ERR(dsi2h->regmap);

	ret = dw_dsi2h_parse_dt(dsi2h);
	if (ret)
		return ret;

	/* The binding requires one PHY but permits an unnamed reference. */
	if (of_count_phandle_with_args(dev->of_node, "phys", "#phy-cells") != 1)
		return dev_err_probe(dev, -EINVAL, "expected one DSI PHY\n");

	dsi2h->phy = devm_phy_get(dev, NULL);
	if (IS_ERR(dsi2h->phy))
		return dev_err_probe(dev, PTR_ERR(dsi2h->phy), "failed to get DSI PHY\n");

	dsi2h->pix_clk = devm_clk_get_optional(dev, "pix");
	if (IS_ERR(dsi2h->pix_clk))
		return dev_err_probe(dev, PTR_ERR(dsi2h->pix_clk), "failed to get pix clock\n");

	dsi2h->sys_clk = devm_clk_get_optional(dev, "sys");
	if (IS_ERR(dsi2h->sys_clk))
		return dev_err_probe(dev, PTR_ERR(dsi2h->sys_clk), "failed to get sys clock\n");

	dsi2h->pclk = devm_clk_get_optional(dev, "pclk");
	if (IS_ERR(dsi2h->pclk))
		return dev_err_probe(dev, PTR_ERR(dsi2h->pclk), "failed to get pclk\n");

	platform_set_drvdata(pdev, dsi2h);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	dsi2h->bridge.of_node = dev->of_node;

	dsi2h->dsi_host.ops = &dw_mipi_dsi2h_host_ops;
	dsi2h->dsi_host.dev = dev;
	return mipi_dsi_host_register(&dsi2h->dsi_host);
}

static void dw_mipi_dsi2h_remove(struct platform_device *pdev)
{
	struct dw_mipi_dsi2h *dsi2h = platform_get_drvdata(pdev);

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

MODULE_DESCRIPTION("Verisilicon DC9x00 MIPI DSI2 host bridge driver");
MODULE_LICENSE("GPL");
