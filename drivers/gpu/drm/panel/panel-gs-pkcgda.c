// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shared Google Pixel 11 AMOLED DSI panel driver (panel-gs-pkcgda).
 *
 * Supports:
 * - google,gs-cgyda (Pixel 11 Pro / grizzly: 1280x2856 @ 30/60/120 Hz)
 * - google,gs-pkkda (Pixel 11 Pro XL / kodiak: 1344x2992 @ 30/60/120 Hz)
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#define PKCGDA_MAX_BRIGHTNESS		4095
#define PKCGDA_DEFAULT_BRIGHTNESS	4095
#define PKCGDA_DCS_ALL_PIXELS_ON	0x23

static bool test_all_pixels_on;
module_param(test_all_pixels_on, bool, 0644);
MODULE_PARM_DESC(test_all_pixels_on, "Send MIPI_DCS 0x23 ALL_PIXELS_ON during enable");

static bool debug_bta;
module_param(debug_bta, bool, 0644);
MODULE_PARM_DESC(debug_bta, "Read diagnostic panel DCS registers via CRI BTA on enable");

struct gs_pkcgda_desc {
	const char *name;
	const struct drm_display_mode *modes;
	unsigned int num_modes;
	unsigned int width_mm;
	unsigned int height_mm;
	unsigned int te_hz;
	struct drm_dsc_config dsc;
};

struct gs_pkcgda {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct gs_pkcgda_desc *desc;
	struct regulator_bulk_data supplies[3];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *err_fg_gpio;
	struct gpio_desc *tout_gpio;
	struct gpio_desc *pmic_irq_gpio;
	/* Serializes panel state, refresh-rate switches, and backlight updates. */
	struct mutex lock;
	bool prepared;
	bool enabled;
	unsigned int hz;
	u16 brightness;
};

static inline struct gs_pkcgda *to_gs_pkcgda(struct drm_panel *panel)
{
	return container_of(panel, struct gs_pkcgda, panel);
}

#define CGYDA_MODE(hz, type_flags) {					\
	.clock = (1280 + 80 + 24 + 42) * (2856 + 12 + 4 + 22) * (hz) / 1000, \
	.hdisplay = 1280,						\
	.hsync_start = 1280 + 80,					\
	.hsync_end = 1280 + 80 + 24,					\
	.htotal = 1280 + 80 + 24 + 42,					\
	.vdisplay = 2856,						\
	.vsync_start = 2856 + 12,					\
	.vsync_end = 2856 + 12 + 4,					\
	.vtotal = 2856 + 12 + 4 + 22,					\
	.width_mm = 66,							\
	.height_mm = 147,						\
	.type = DRM_MODE_TYPE_DRIVER | (type_flags),			\
	.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,		\
}

#define PKKDA_MODE(hz, type_flags) {					\
	.clock = (1344 + 88 + 24 + 44) * (2992 + 12 + 4 + 22) * (hz) / 1000, \
	.hdisplay = 1344,						\
	.hsync_start = 1344 + 88,					\
	.hsync_end = 1344 + 88 + 24,					\
	.htotal = 1344 + 88 + 24 + 44,					\
	.vdisplay = 2992,						\
	.vsync_start = 2992 + 12,					\
	.vsync_end = 2992 + 12 + 4,					\
	.vtotal = 2992 + 12 + 4 + 22,					\
	.width_mm = 70,							\
	.height_mm = 156,						\
	.type = DRM_MODE_TYPE_DRIVER | (type_flags),			\
	.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,		\
}

static const struct drm_display_mode cgyda_modes[] = {
	CGYDA_MODE(120, DRM_MODE_TYPE_PREFERRED),
	CGYDA_MODE(60, 0),
	CGYDA_MODE(30, 0),
};

static const struct drm_display_mode pkkda_modes[] = {
	PKKDA_MODE(120, DRM_MODE_TYPE_PREFERRED),
	PKKDA_MODE(60, 0),
	PKKDA_MODE(30, 0),
};

static const struct gs_pkcgda_desc cgyda_desc = {
	.name = "gs-cgyda",
	.modes = cgyda_modes,
	.num_modes = ARRAY_SIZE(cgyda_modes),
	.width_mm = 66,
	.height_mm = 147,
	.te_hz = 240,
	.dsc = {
		.dsc_version_major = 1,
		.dsc_version_minor = 2,
		.slice_height = 24,
		.slice_width = 640,
		.slice_count = 2,
		.bits_per_component = 8,
		.bits_per_pixel = 8 << 4,
		.block_pred_enable = true,
	},
};

static const struct gs_pkcgda_desc pkkda_desc = {
	.name = "gs-pkkda",
	.modes = pkkda_modes,
	.num_modes = ARRAY_SIZE(pkkda_modes),
	.width_mm = 70,
	.height_mm = 156,
	.te_hz = 480,
	.dsc = {
		.dsc_version_major = 1,
		.dsc_version_minor = 2,
		.slice_height = 34,
		.slice_width = 672,
		.slice_count = 2,
		.bits_per_component = 8,
		.bits_per_pixel = 8 << 4,
		.block_pred_enable = true,
	},
};

/* Samsung DDI overrides ranges [10..14] relative to DRM_DSC_1_2_444. */
static const struct drm_dsc_rc_range_parameters gs_pkcgda_rc_ranges_tail[5] = {
	{ .range_min_qp = 5, .range_max_qp = 11, .range_bpg_offset = -10 },
	{ .range_min_qp = 5, .range_max_qp = 12, .range_bpg_offset = -12 },
	{ .range_min_qp = 5, .range_max_qp = 13, .range_bpg_offset = -12 },
	{ .range_min_qp = 7, .range_max_qp = 13, .range_bpg_offset = -12 },
	{ .range_min_qp = 13, .range_max_qp = 15, .range_bpg_offset = -12 },
};

static void gs_dcs_write_dsc_config(struct gs_pkcgda *ctx,
				    struct mipi_dsi_multi_context *dsi_ctx)
{
	const struct drm_display_mode *mode = &ctx->desc->modes[0];
	struct drm_dsc_config dsc = ctx->desc->dsc;
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	dsc.pic_width = mode->hdisplay;
	dsc.pic_height = mode->vdisplay;
	dsc.line_buf_depth = 9;
	dsc.convert_rgb = true;
	drm_dsc_set_const_params(&dsc);
	drm_dsc_set_rc_buf_thresh(&dsc);
	ret = drm_dsc_setup_rc_params(&dsc, DRM_DSC_1_2_444);
	if (ret) {
		dsi_ctx->accum_err = ret;
		return;
	}
	memcpy(&dsc.rc_range_params[10], gs_pkcgda_rc_ranges_tail,
	       sizeof(gs_pkcgda_rc_ranges_tail));
	dsc.initial_scale_value = drm_dsc_initial_scale_value(&dsc);
	ret = drm_dsc_compute_rc_parameters(&dsc);
	if (ret) {
		dsi_ctx->accum_err = ret;
		return;
	}

	drm_dsc_pps_payload_pack(&pps, &dsc);
	mipi_dsi_picture_parameter_set_multi(dsi_ctx, &pps);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9d, 0x01);
}

static void gs_pkcgda_write_rate(struct mipi_dsi_multi_context *dsi_ctx,
				 unsigned int hz)
{
	u8 div_val, rate_cmd;
	u8 bd_seq[2];
	u8 rate_seq[2];

	switch (hz) {
	case 120:
		div_val = 0x66;
		rate_cmd = 0x00;
		break;
	case 60:
		div_val = 0x65;
		rate_cmd = 0x08;
		break;
	case 30:
		div_val = 0x66;
		rate_cmd = 0x0a;
		break;
	default:
		return;
	}

	bd_seq[0] = 0xbd;
	bd_seq[1] = div_val;
	rate_seq[0] = 0x83;
	rate_seq[1] = rate_cmd;

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x03, 0xbd);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, bd_seq, sizeof(bd_seq));
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, rate_seq, sizeof(rate_seq));
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x2f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
}

static void gs_pkcgda_update_ffc(struct mipi_dsi_multi_context *dsi_ctx)
{
	/* Stock pkcgda_update_ffc(1368 Mbps) HS clock interference mitigation. */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x3e, 0xc5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc5, 0x11, 0x10, 0x50,
				     0x05, 0x42, 0x33);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
}

static void gs_pkcgda_te2_setting(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x01, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x11, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x02, 0x49, 0x05,
				     0x02, 0x49, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
}

static void gs_pkcgda_set_panel_feat(struct mipi_dsi_multi_context *dsi_ctx)
{
	/* Stock pkcgda_set_panel_feat() fixed 120 Hz TE + emission/FD settings. */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x29);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x08, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0xb8, 0xa3, 0x02,
				     0xb8, 0xa3, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x89, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x83, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x05, 0xbd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x03, 0xbd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x66);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x54, 0xbd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x60, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x2f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
}

static void gs_pkcgda_power_off_rails(struct gs_pkcgda *ctx)
{
	regulator_disable(ctx->supplies[2].consumer);
	usleep_range(10000, 11000);
	regulator_disable(ctx->supplies[1].consumer);
	regulator_disable(ctx->supplies[0].consumer);
	usleep_range(1000, 1500);
}

static void gs_pkcgda_reset_pulse(struct gs_pkcgda *ctx)
{
	if (!ctx->reset_gpio)
		return;

	gpiod_direction_output(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 12000);
}

static void gs_pkcgda_set_mfd_settings(struct mipi_dsi_multi_context *dsi_ctx,
				       const struct drm_display_mode *mode)
{
	const u8 dft_xmit = (mode->hdisplay == 1344) ? 0xd4 : 0x4c;
	const u8 mfd_cfg[] = { 0x83, 0x08, 0x00, 0x0b, dft_xmit };

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x01, 0x83);
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, mfd_cfg, sizeof(mfd_cfg));
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x2f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
}

static int gs_pkcgda_prepare(struct drm_panel *panel)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	const struct drm_display_mode *mode = &ctx->desc->modes[0];
	u16 hmax = mode->hdisplay - 1;
	u16 vmax = mode->vdisplay - 1;
	u8 scaler = (mode->hdisplay == 1080) ? 0x33 : 0x02;
	int ret;

	guard(mutex)(&ctx->lock);
	if (ctx->prepared)
		return 0;

	/* Match stock gs-panel reg_ctrl_on: VCI -> 1 ms -> VDDI/VDDD -> 10 ms -> reset. */
	ret = regulator_enable(ctx->supplies[0].consumer);
	if (ret)
		return ret;
	usleep_range(1000, 1500);

	ret = regulator_enable(ctx->supplies[1].consumer);
	if (ret)
		goto err_vci;

	if (ctx->supplies[2].consumer)
		regulator_set_voltage(ctx->supplies[2].consumer, 887500, 887500);

	ret = regulator_enable(ctx->supplies[2].consumer);
	if (ret)
		goto err_vddi;
	usleep_range(10000, 11000);

	if (ctx->reset_gpio)
		gpiod_direction_output(ctx->reset_gpio, 1);

	gs_pkcgda_reset_pulse(ctx);

	gs_dcs_write_dsc_config(ctx, &dsi_ctx);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx,
				       MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe5, 0x1d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x01, 0xf8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf8, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfc, 0xa5, 0xa5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	{
		const u8 c3_seq[] = { 0xc3, scaler };
		const u8 caset[] = {
			MIPI_DCS_SET_COLUMN_ADDRESS,
			0x00, 0x00, hmax >> 8, hmax & 0xff,
		};
		const u8 paset[] = {
			MIPI_DCS_SET_PAGE_ADDRESS,
			0x00, 0x00, vmax >> 8, vmax & 0xff,
		};
		const u8 wrctrld[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20 };
		const u8 brt[] = {
			MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
			ctx->brightness >> 8, ctx->brightness & 0xff,
		};

		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, c3_seq,
						sizeof(c3_seq));
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, caset, sizeof(caset));
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, paset, sizeof(paset));
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
		gs_pkcgda_set_mfd_settings(&dsi_ctx, mode);
		gs_pkcgda_update_ffc(&dsi_ctx);
		gs_pkcgda_te2_setting(&dsi_ctx);
		if (mode->hdisplay == 1344)
			gs_pkcgda_set_panel_feat(&dsi_ctx);
		gs_pkcgda_write_rate(&dsi_ctx, ctx->hz);
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, wrctrld,
						sizeof(wrctrld));
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, brt, sizeof(brt));
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x2f);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	}

	dev_info(&ctx->dsi->dev,
		 "%s prepare: tx_err=%d brt=0x%04x\n",
		 ctx->desc->name, dsi_ctx.accum_err, ctx->brightness);

	if (dsi_ctx.accum_err) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		gs_pkcgda_power_off_rails(ctx);
		return dsi_ctx.accum_err;
	}

	ctx->prepared = true;
	return 0;

err_vddi:
	regulator_disable(ctx->supplies[1].consumer);
err_vci:
	regulator_disable(ctx->supplies[0].consumer);
	usleep_range(1000, 1500);
	return ret;
}

static void gs_pkcgda_log_bta(struct gs_pkcgda *ctx, const char *stage)
{
	u8 pwr = 0, err_cnt = 0, sig = 0, diag = 0, ctrl = 0;
	u8 brt[2] = { 0, 0 };
	u8 id[3] = { 0, 0, 0 };
	int r_pwr, r_err, r_sig, r_diag, r_brt, r_ctrl, r_id0, r_id1, r_id2;

	r_pwr = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_POWER_MODE, &pwr, 1);
	r_err = mipi_dsi_dcs_read(ctx->dsi, 0x05, &err_cnt, 1);
	r_sig = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_SIGNAL_MODE, &sig, 1);
	r_diag = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_DIAGNOSTIC_RESULT, &diag, 1);
	r_brt = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_DISPLAY_BRIGHTNESS, brt, 2);
	r_ctrl = mipi_dsi_dcs_read(ctx->dsi, MIPI_DCS_GET_CONTROL_DISPLAY, &ctrl, 1);
	r_id0 = mipi_dsi_dcs_read(ctx->dsi, 0xda, &id[0], 1);
	r_id1 = mipi_dsi_dcs_read(ctx->dsi, 0xdb, &id[1], 1);
	r_id2 = mipi_dsi_dcs_read(ctx->dsi, 0xdc, &id[2], 1);

	dev_info(&ctx->dsi->dev,
		 "%s BTA[%s]: 0a=0x%02x(%d) 05=0x%02x(%d) 0e=0x%02x(%d) 0f=0x%02x(%d) 52=0x%02x%02x(%d) 54=0x%02x(%d) id=%02x.%02x.%02x(%d/%d/%d) rst=%d\n",
		 ctx->desc->name, stage, pwr, r_pwr, err_cnt, r_err,
		 sig, r_sig, diag, r_diag, brt[0], brt[1], r_brt,
		 ctrl, r_ctrl, id[0], id[1], id[2], r_id0, r_id1, r_id2,
		 ctx->reset_gpio ? gpiod_get_value_cansleep(ctx->reset_gpio) : -1);
}

static int gs_pkcgda_enable(struct drm_panel *panel)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (ctx->enabled)
		return 0;

	if (debug_bta)
		gs_pkcgda_log_bta(ctx, "pre_dispon");
	{
		const u8 wrctrld[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20 };
		const u8 brt[] = {
			MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
			ctx->brightness >> 8, ctx->brightness & 0xff,
		};

		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, wrctrld,
						sizeof(wrctrld));
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, brt, sizeof(brt));
	}
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	if (test_all_pixels_on)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx,
					     PKCGDA_DCS_ALL_PIXELS_ON);
	mipi_dsi_msleep(&dsi_ctx, 20);
	if (debug_bta || test_all_pixels_on)
		gs_pkcgda_log_bta(ctx, test_all_pixels_on ? "post_0x23" : "post_dispon");
	dev_info(&ctx->dsi->dev, "%s enable: tx_err=%d all_px=%d\n",
		 ctx->desc->name, dsi_ctx.accum_err, test_all_pixels_on);
	if (!dsi_ctx.accum_err)
		ctx->enabled = true;

	return dsi_ctx.accum_err;
}

static int gs_pkcgda_disable(struct drm_panel *panel)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	dev_info(&ctx->dsi->dev, "%s disable enter (enabled=%d)\n",
		 ctx->desc->name, ctx->enabled);
	guard(mutex)(&ctx->lock);
	if (!ctx->enabled)
		return 0;

	/* Send both Display OFF (0x28) and Sleep In (0x10) while DSI host clocks live. */
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);
	dev_info(&ctx->dsi->dev, "%s disable tx_err=%d\n",
		 ctx->desc->name, dsi_ctx.accum_err);
	if (!dsi_ctx.accum_err)
		ctx->enabled = false;

	return dsi_ctx.accum_err;
}

static int gs_pkcgda_unprepare(struct drm_panel *panel)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);

	dev_info(&ctx->dsi->dev, "%s unprepare enter (prepared=%d)\n",
		 ctx->desc->name, ctx->prepared);
	guard(mutex)(&ctx->lock);
	if (!ctx->prepared)
		return 0;

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	gs_pkcgda_power_off_rails(ctx);

	ctx->prepared = false;
	dev_info(&ctx->dsi->dev, "%s unprepare exit\n", ctx->desc->name);
	return 0;
}

static int gs_pkcgda_get_modes(struct drm_panel *panel,
			       struct drm_connector *connector)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	unsigned int i;

	for (i = 0; i < ctx->desc->num_modes; i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &ctx->desc->modes[i]);
		if (!mode)
			return i;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = ctx->desc->width_mm;
	connector->display_info.height_mm = ctx->desc->height_mm;
	return i;
}

static int gs_pkcgda_set_refresh_rate(struct drm_panel *panel, unsigned int hz)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (hz != 30 && hz != 60 && hz != 120)
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	ctx->hz = hz;
	if (!ctx->prepared)
		return 0;

	gs_pkcgda_write_rate(&dsi_ctx, hz);
	return dsi_ctx.accum_err;
}

static const struct drm_panel_funcs gs_pkcgda_panel_funcs = {
	.prepare = gs_pkcgda_prepare,
	.enable = gs_pkcgda_enable,
	.disable = gs_pkcgda_disable,
	.unprepare = gs_pkcgda_unprepare,
	.get_modes = gs_pkcgda_get_modes,
	.set_refresh_rate = gs_pkcgda_set_refresh_rate,
};

static int gs_pkcgda_bl_update_status(struct backlight_device *bl)
{
	struct gs_pkcgda *ctx = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	u8 brt[3] = {
		MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
		brightness >> 8,
		brightness & 0xff,
	};
	int ret;

	guard(mutex)(&ctx->lock);
	if (!backlight_is_blank(bl) && bl->props.brightness)
		ctx->brightness = bl->props.brightness;
	if (!ctx->prepared)
		return 0;

	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, brt, sizeof(brt));
	return ret < 0 ? ret : 0;
}

static const struct backlight_ops gs_pkcgda_bl_ops = {
	.update_status = gs_pkcgda_bl_update_status,
};

static struct gpio_desc *gs_pkcgda_get_gpio_alt(struct device *dev,
						const char *primary,
						const char *fallback,
						enum gpiod_flags flags)
{
	struct gpio_desc *gpio;

	gpio = devm_gpiod_get_optional(dev, primary, flags);
	if (!gpio && fallback)
		gpio = devm_gpiod_get_optional(dev, fallback, flags);
	return gpio;
}

static int gs_pkcgda_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = PKCGDA_DEFAULT_BRIGHTNESS,
		.max_brightness = PKCGDA_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	const struct gs_pkcgda_desc *desc;
	struct backlight_device *bl;
	struct gs_pkcgda *ctx;
	int ret;

	desc = of_device_get_match_data(dev);
	if (!desc)
		return -ENODEV;

	ctx = devm_drm_panel_alloc(dev, struct gs_pkcgda, panel,
				   &gs_pkcgda_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->dsi = dsi;
	ctx->desc = desc;
	ctx->hz = 120;
	ctx->brightness = PKCGDA_DEFAULT_BRIGHTNESS;

	ctx->supplies[0].supply = "vci";
	ctx->supplies[1].supply = "vddi";
	ctx->supplies[2].supply = "vddd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get panel regulators\n");

	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset GPIO\n");

	ctx->err_fg_gpio = gs_pkcgda_get_gpio_alt(dev, "err-fg", "err_fg", GPIOD_IN);
	if (IS_ERR(ctx->err_fg_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->err_fg_gpio),
				     "failed to get err_fg GPIO\n");

	ctx->tout_gpio = devm_gpiod_get_optional(dev, "tout", GPIOD_IN);
	if (IS_ERR(ctx->tout_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->tout_gpio),
				     "failed to get tout GPIO\n");

	ctx->pmic_irq_gpio = gs_pkcgda_get_gpio_alt(dev, "pmic-irq", "pmic_irq", GPIOD_IN);
	if (IS_ERR(ctx->pmic_irq_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->pmic_irq_gpio),
				     "failed to get pmic_irq GPIO\n");

	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &gs_pkcgda_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl),
				     "failed to register backlight\n");
	ctx->panel.backlight = bl;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void gs_pkcgda_remove(struct mipi_dsi_device *dsi)
{
	struct gs_pkcgda *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id gs_pkcgda_of_match[] = {
	{ .compatible = "google,gs-cgyda", .data = &cgyda_desc },
	{ .compatible = "google,gs-pkkda", .data = &pkkda_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, gs_pkcgda_of_match);

static struct mipi_dsi_driver gs_pkcgda_driver = {
	.probe = gs_pkcgda_probe,
	.remove = gs_pkcgda_remove,
	.driver = {
		.name = "panel-gs-pkcgda",
		.of_match_table = gs_pkcgda_of_match,
	},
};
module_mipi_dsi_driver(gs_pkcgda_driver);

MODULE_DESCRIPTION("Google Pixel 11 CGYDA/PKKDA MIPI-DSI AMOLED panel driver");
MODULE_LICENSE("GPL");
