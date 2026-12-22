// SPDX-License-Identifier: GPL-2.0-only
/*
 * The FocalTech FT8006S video mode panel of the Xiaomi Redmi 9A (dandelion),
 * made by Helitai with a BOE cell.
 *
 * Copyright (c) 2026 Jucan Andrei Daniel
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

/* 72% of the 11-bit range: what the stock firmware drives the LEDs to. */
#define FT8006S_MAX_BRIGHTNESS		1473
#define FT8006S_DEFAULT_BRIGHTNESS	736

struct ft8006s {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data *supplies;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *backlight_gpio;
	/*
	 * Blanking keeps the panel powered and out of reset, as the stock
	 * kernel does: the touch controller, part of the same chip, then waits
	 * for a double tap. Shutdown and removal cut the power.
	 */
	bool retained, shutting_down;
};

static const struct regulator_bulk_data ft8006s_supplies[] = {
	{ .supply = "vpos" },
	{ .supply = "vneg" },
};

static inline struct ft8006s *to_ft8006s(struct drm_panel *panel)
{
	return container_of(panel, struct ft8006s, panel);
}

static void ft8006s_power_off(struct ft8006s *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ft8006s_supplies), ctx->supplies);
	ctx->retained = false;
}

static int ft8006s_prepare(struct drm_panel *panel)
{
	struct ft8006s *ctx = to_ft8006s(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	if (!ctx->retained) {
		ret = regulator_bulk_enable(ARRAY_SIZE(ft8006s_supplies), ctx->supplies);
		if (ret)
			return ret;
	}
	ctx->retained = false;

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x41, 0x5a, 0x19);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xa0, 0x00, 0x00, 0x46, 0x00);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x41, 0x5a, 0x24);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x42, 0x24);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x8d, 0x5a);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x41, 0x5a, 0x2f);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x19, 0x01);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0x4c, 0x03);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, 0x00);

	if (dsi_ctx.accum_err)
		ft8006s_power_off(ctx);

	return dsi_ctx.accum_err;
}

static int ft8006s_disable(struct drm_panel *panel)
{
	struct ft8006s *ctx = to_ft8006s(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int ft8006s_unprepare(struct drm_panel *panel)
{
	struct ft8006s *ctx = to_ft8006s(panel);

	if (ctx->shutting_down)
		ft8006s_power_off(ctx);
	else
		ctx->retained = true;

	return 0;
}

static const struct drm_display_mode ft8006s_mode = {
	.clock = (720 + 48 + 16 + 45) * (1600 + 115 + 8 + 45) * 60 / 1000,
	.hdisplay = 720,
	.hsync_start = 720 + 48,
	.hsync_end = 720 + 48 + 16,
	.htotal = 720 + 48 + 16 + 45,
	.vdisplay = 1600,
	.vsync_start = 1600 + 115,
	.vsync_end = 1600 + 115 + 8,
	.vtotal = 1600 + 115 + 8 + 45,
	.width_mm = 68,
	.height_mm = 151,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int ft8006s_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &ft8006s_mode);
}

static const struct drm_panel_funcs ft8006s_panel_funcs = {
	.prepare = ft8006s_prepare,
	.disable = ft8006s_disable,
	.unprepare = ft8006s_unprepare,
	.get_modes = ft8006s_get_modes,
};

static int ft8006s_backlight_update_status(struct backlight_device *bl)
{
	struct ft8006s *ctx = bl_get_data(bl);
	unsigned int level = backlight_get_brightness(bl) << 1;
	u8 payload[] = { level >> 4, level & 0x0e };
	int ret;

	ret = mipi_dsi_dcs_write(ctx->dsi, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				 payload, sizeof(payload));
	if (ret < 0)
		return ret;

	gpiod_set_value_cansleep(ctx->backlight_gpio, level > 0);

	return 0;
}

static const struct backlight_ops ft8006s_backlight_ops = {
	.update_status = ft8006s_backlight_update_status,
};

static int ft8006s_probe(struct mipi_dsi_device *dsi)
{
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = FT8006S_DEFAULT_BRIGHTNESS,
		.max_brightness = FT8006S_MAX_BRIGHTNESS,
	};
	struct device *dev = &dsi->dev;
	struct ft8006s *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ft8006s, panel,
				   &ft8006s_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(ft8006s_supplies),
					    ft8006s_supplies, &ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get the reset GPIO\n");
	gpiod_direction_output(ctx->reset_gpio, 0);

	/* The boost converter of the backlight LEDs */
	ctx->backlight_gpio = devm_gpiod_get(dev, "backlight", GPIOD_ASIS);
	if (IS_ERR(ctx->backlight_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->backlight_gpio),
				     "Failed to get the backlight GPIO\n");
	gpiod_direction_output(ctx->backlight_gpio, 1);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
							      &ft8006s_backlight_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to register the backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to the DSI host\n");
	}

	return 0;
}

static void ft8006s_remove(struct mipi_dsi_device *dsi)
{
	struct ft8006s *ctx = mipi_dsi_get_drvdata(dsi);

	ctx->shutting_down = true;
	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
	if (ctx->retained)
		ft8006s_power_off(ctx);
}

static void ft8006s_shutdown(struct mipi_dsi_device *dsi)
{
	struct ft8006s *ctx = mipi_dsi_get_drvdata(dsi);

	/* The display controller, shut down later, unprepares a lit panel */
	ctx->shutting_down = true;
	if (ctx->retained)
		ft8006s_power_off(ctx);
}

static const struct of_device_id ft8006s_of_match[] = {
	{ .compatible = "xiaomi,dandelion-ft8006s" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft8006s_of_match);

static struct mipi_dsi_driver ft8006s_driver = {
	.probe = ft8006s_probe,
	.remove = ft8006s_remove,
	.shutdown = ft8006s_shutdown,
	.driver = {
		.name = "panel-xiaomi-dandelion-ft8006s",
		.of_match_table = ft8006s_of_match,
	},
};
module_mipi_dsi_driver(ft8006s_driver);

MODULE_DESCRIPTION("Xiaomi Redmi 9A FT8006S panel driver");
MODULE_LICENSE("GPL");
