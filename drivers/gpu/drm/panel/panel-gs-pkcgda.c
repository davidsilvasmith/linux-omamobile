// SPDX-License-Identifier: GPL-2.0-only AND MIT
/*
 * AMOLED panels of the Google Pixel 11 Pro (CGYDA, 1280x2856) and the
 * Pixel 11 Pro XL (PKKDA, 1344x2992).
 *
 * The timings and the command sequences are from panel-gs-pkcgda.c in
 * Google's kernel, which is under the MIT license and by Safayat Ullah.
 */

#include <linux/backlight.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/minmax.h>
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

/*
 * Levels of the normal brightness range, 0.5 to 1450 nits. The levels above
 * are the high brightness mode for sunlight.
 */
#define PKCGDA_MIN_BRIGHTNESS		345
#define PKCGDA_MAX_BRIGHTNESS		12908
#define PKCGDA_DEFAULT_BRIGHTNESS	4460	/* 140 nits */

#define PKCGDA_VDDD_UV			887500

struct gs_pkcgda_desc {
	const struct drm_display_mode *modes;
	unsigned int num_modes;
	unsigned int slice_height;
	/* MFD setting, B9h TE width, B9h TE2 edges, 69h IRC setting */
	u8 mfd;
	u8 te_width[3];
	u8 te2_edges[3];
	u8 irc[6];
	/* Mitigation of interference from the DSI clock, for one data rate */
	void (*update_ffc)(struct mipi_dsi_multi_context *dsi_ctx);
};

struct gs_pkcgda {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct gs_pkcgda_desc *desc;
	struct drm_dsc_config dsc;
	struct regulator *vci;
	struct regulator *vddi;
	struct regulator *vddd;
	struct gpio_desc *reset_gpio;
	/* Serializes the panel state, the refresh rate and the brightness. */
	struct mutex lock;
	bool prepared;
	unsigned int hz;
	u16 brightness;
};

static inline struct gs_pkcgda *to_gs_pkcgda(struct drm_panel *panel)
{
	return container_of(panel, struct gs_pkcgda, panel);
}

#define CGYDA_MODE(hz, type_flags) {					\
	.type = DRM_MODE_TYPE_DRIVER | (type_flags),			\
	.clock = (1280 + 80 + 24 + 46) * (2856 + 12 + 4 + 28) * (hz) / 1000, \
	.hdisplay = 1280,						\
	.hsync_start = 1280 + 80,					\
	.hsync_end = 1280 + 80 + 24,					\
	.htotal = 1280 + 80 + 24 + 46,					\
	.vdisplay = 2856,						\
	.vsync_start = 2856 + 12,					\
	.vsync_end = 2856 + 12 + 4,					\
	.vtotal = 2856 + 12 + 4 + 28,					\
	.width_mm = 66,							\
	.height_mm = 147,						\
}

#define PKKDA_MODE(hz, type_flags) {					\
	.type = DRM_MODE_TYPE_DRIVER | (type_flags),			\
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

/* The panel takes most settings only between these two. */
static void gs_pkcgda_unlock(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);
}

static void gs_pkcgda_lock(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
}

/* 1390 Mbps */
static void cgyda_update_ffc(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x42, 0xc5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc5, 0x41, 0x27);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x3e, 0xc5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc5, 0x11, 0x10, 0x50, 0x05);
}

/* 1368 Mbps */
static void pkkda_update_ffc(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x3e, 0xc5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc5, 0x11, 0x10, 0x50, 0x05, 0x42, 0x33);
}

static const struct gs_pkcgda_desc cgyda_desc = {
	.modes = cgyda_modes,
	.num_modes = ARRAY_SIZE(cgyda_modes),
	.slice_height = 24,
	.mfd = 0x4c,
	.te_width = { 0xb0, 0xe3, 0x02 },
	.te2_edges = { 0x02, 0x49, 0x05 },
	.irc = { 0x01, 0x02, 0x06, 0x04, 0x06, 0x08 },
	.update_ffc = cgyda_update_ffc,
};

static const struct gs_pkcgda_desc pkkda_desc = {
	.modes = pkkda_modes,
	.num_modes = ARRAY_SIZE(pkkda_modes),
	.slice_height = 34,
	.mfd = 0xd4,
	.te_width = { 0xb8, 0xa3, 0x02 },
	.te2_edges = { 0x02, 0x4b, 0x05 },
	.irc = { 0x02, 0x02, 0x06, 0x06, 0x06, 0x08 },
	.update_ffc = pkkda_update_ffc,
};

static int gs_pkcgda_init_dsc(struct gs_pkcgda *ctx)
{
	const struct drm_display_mode *mode = &ctx->desc->modes[0];
	struct drm_dsc_config *dsc = &ctx->dsc;
	int ret;

	dsc->dsc_version_major = 1;
	dsc->dsc_version_minor = 2;
	dsc->pic_width = mode->hdisplay;
	dsc->pic_height = mode->vdisplay;
	dsc->slice_count = 2;
	dsc->slice_width = mode->hdisplay / dsc->slice_count;
	dsc->slice_height = ctx->desc->slice_height;
	dsc->bits_per_component = 8;
	dsc->bits_per_pixel = 8 << 4;
	dsc->line_buf_depth = 9;
	dsc->block_pred_enable = true;
	dsc->convert_rgb = true;

	drm_dsc_set_const_params(dsc);
	drm_dsc_set_rc_buf_thresh(dsc);
	ret = drm_dsc_setup_rc_params(dsc, DRM_DSC_1_1_PRE_SCR);
	if (ret)
		return ret;
	dsc->initial_scale_value = drm_dsc_initial_scale_value(dsc);

	return drm_dsc_compute_rc_parameters(dsc);
}

/*
 * The panel stays in its 120 Hz operating mode and gets told how often to
 * scan out. TE stays at 120 Hz.
 */
static void gs_pkcgda_write_rate(struct mipi_dsi_multi_context *dsi_ctx,
				 unsigned int hz)
{
	u8 rate = hz == 120 ? 0x00 : hz == 60 ? 0x01 : 0x02;

	/* No early exit */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x03, 0xbd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x66);
	/* Manual mode */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x01);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0x83, rate);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x2f);
}

static void gs_pkcgda_write_settings(struct gs_pkcgda *ctx,
				     struct mipi_dsi_multi_context *dsi_ctx)
{
	const struct gs_pkcgda_desc *desc = ctx->desc;
	const u8 *te = desc->te_width, *te2 = desc->te2_edges, *irc = desc->irc;

	/* GRAM collision detection */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xe5, 0x1d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x01, 0xf8);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf8, 0x04);
	/* Interference from the DSI clock */
	desc->update_ffc(dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0xa5, 0xa5);

	/* MFD function */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x01, 0x83);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0x83, 0x08, 0x00, 0x0b, desc->mfd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x2f);

	/* TE2 follows the refresh rate */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x01, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x11, 0xb9);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0xb9, te2[0], te2[1], te2[2],
					 te2[0], te2[1], te2[2]);

	/* No scaling */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x02);
	mipi_dsi_dcs_set_column_address_multi(dsi_ctx, 0, ctx->dsc.pic_width - 1);
	mipi_dsi_dcs_set_page_address_multi(dsi_ctx, 0, ctx->dsc.pic_height - 1);

	/* Fixed 120 Hz TE */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x29);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x08, 0xb9);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0xb9, te[0], te[1], te[2],
					 te[0], te[1], te[2]);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x91, 0xb9);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb9, 0x00);

	/* IRC in flat mode */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x77, 0x6d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6d, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x07, 0xc5, 0x69);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0x69, irc[0], irc[1], irc[2],
					 irc[3], irc[4], irc[5]);

	/* Standard PWM rate */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x83, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x05, 0xbd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x00);

	/* No manual frame insertion */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x2a, 0xbd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x01, 0xbd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbd, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x1e, 0x67);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x67, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x28, 0x67);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x67, 0xf3);

	/* Touch sync */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x05, 0xf2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x03);
}

static int gs_pkcgda_power_on(struct gs_pkcgda *ctx)
{
	int ret;

	ret = regulator_enable(ctx->vci);
	if (ret)
		return ret;
	usleep_range(1000, 1500);

	ret = regulator_enable(ctx->vddi);
	if (ret)
		goto err_vci;

	/* Not an error: the supply may be fixed. */
	if (regulator_set_voltage(ctx->vddd, PKCGDA_VDDD_UV, PKCGDA_VDDD_UV))
		dev_dbg(&ctx->dsi->dev, "vddd voltage not set\n");

	ret = regulator_enable(ctx->vddd);
	if (ret)
		goto err_vddi;
	usleep_range(10000, 11000);

	return 0;

err_vddi:
	regulator_disable(ctx->vddi);
err_vci:
	regulator_disable(ctx->vci);
	return ret;
}

static void gs_pkcgda_power_off(struct gs_pkcgda *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_disable(ctx->vddd);
	usleep_range(10000, 11000);
	regulator_disable(ctx->vddi);
	regulator_disable(ctx->vci);
	usleep_range(1000, 1500);
}

static int gs_pkcgda_prepare(struct drm_panel *panel)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	guard(mutex)(&ctx->lock);

	ret = gs_pkcgda_power_on(ctx);
	if (ret)
		return ret;

	gpiod_direction_output(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 12000);

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x01);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	gs_pkcgda_unlock(&dsi_ctx);
	gs_pkcgda_write_settings(ctx, &dsi_ctx);
	gs_pkcgda_write_rate(&dsi_ctx, ctx->hz);
	gs_pkcgda_lock(&dsi_ctx);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x20);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					 ctx->brightness >> 8, ctx->brightness & 0xff);

	if (dsi_ctx.accum_err) {
		gs_pkcgda_power_off(ctx);
		return dsi_ctx.accum_err;
	}

	ctx->prepared = true;
	return 0;
}

static int gs_pkcgda_enable(struct drm_panel *panel)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	return dsi_ctx.accum_err;
}

static int gs_pkcgda_disable(struct drm_panel *panel)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);

	/* Google's driver goes back to 120 Hz before it turns the panel off. */
	gs_pkcgda_unlock(&dsi_ctx);
	gs_pkcgda_write_rate(&dsi_ctx, 120);
	gs_pkcgda_lock(&dsi_ctx);

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);

	/*
	 * The power goes off next whatever happened here. With an error, the
	 * core would take the panel as still on and not turn it on again.
	 */
	return 0;
}

static int gs_pkcgda_unprepare(struct drm_panel *panel)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);

	guard(mutex)(&ctx->lock);

	ctx->prepared = false;
	gs_pkcgda_power_off(ctx);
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
			break;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = ctx->desc->modes[0].width_mm;
	connector->display_info.height_mm = ctx->desc->modes[0].height_mm;
	return i;
}

static int gs_pkcgda_set_refresh_rate(struct drm_panel *panel, unsigned int hz)
{
	struct gs_pkcgda *ctx = to_gs_pkcgda(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (hz != 30 && hz != 60 && hz != 120)
		return -EINVAL;

	guard(mutex)(&ctx->lock);

	if (ctx->prepared) {
		gs_pkcgda_unlock(&dsi_ctx);
		gs_pkcgda_write_rate(&dsi_ctx, hz);
		gs_pkcgda_lock(&dsi_ctx);
	}
	if (!dsi_ctx.accum_err)
		ctx->hz = hz;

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
	u16 level = backlight_get_brightness(bl);

	guard(mutex)(&ctx->lock);

	/* While blanked, keep the last level for the next time it turns on. */
	if (level) {
		level = max(level, PKCGDA_MIN_BRIGHTNESS);
		ctx->brightness = level;
	}
	if (!ctx->prepared)
		return 0;

	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi, level);
}

static const struct backlight_ops gs_pkcgda_bl_ops = {
	.update_status = gs_pkcgda_bl_update_status,
};

static int gs_pkcgda_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = PKCGDA_DEFAULT_BRIGHTNESS,
		.max_brightness = PKCGDA_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct gs_pkcgda *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct gs_pkcgda, panel,
				   &gs_pkcgda_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->desc = of_device_get_match_data(dev);
	if (!ctx->desc)
		return -ENODEV;

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->dsi = dsi;
	ctx->hz = 120;
	ctx->brightness = PKCGDA_DEFAULT_BRIGHTNESS;

	ret = gs_pkcgda_init_dsc(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "invalid DSC configuration\n");

	ctx->vci = devm_regulator_get(dev, "vci");
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci), "failed to get vci\n");

	ctx->vddi = devm_regulator_get(dev, "vddi");
	if (IS_ERR(ctx->vddi))
		return dev_err_probe(dev, PTR_ERR(ctx->vddi), "failed to get vddi\n");

	ctx->vddd = devm_regulator_get(dev, "vddd");
	if (IS_ERR(ctx->vddd))
		return dev_err_probe(dev, PTR_ERR(ctx->vddd), "failed to get vddd\n");

	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset GPIO\n");

	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;
	dsi->dsc = &ctx->dsc;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev), dev,
							      ctx, &gs_pkcgda_bl_ops,
							      &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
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

MODULE_DESCRIPTION("Google Pixel 11 Pro and Pro XL DSI panel driver");
MODULE_LICENSE("GPL");
