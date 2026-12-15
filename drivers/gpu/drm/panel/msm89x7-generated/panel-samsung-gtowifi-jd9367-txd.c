// SPDX-License-Identifier: GPL-2.0-only
// Generated from Samsung SM-T290 (gtowifi) device DTBO:
//   qcom,mdss_dsi_jd9367_wxga_video_txd

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

struct jd9367_txd {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
};

static inline struct jd9367_txd *to_jd9367_txd(struct drm_panel *panel)
{
	return container_of_const(panel, struct jd9367_txd, panel);
}

static void jd9367_txd_reset(struct jd9367_txd *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(120);
}

static int jd9367_txd_on(struct jd9367_txd *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe1, 0x93);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe2, 0x65);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe3, 0xf8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x01, 0x6e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x04, 0x75);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x17, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x18, 0xd7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x19, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1b, 0xd7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1c, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1f, 0x79);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x20, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x21, 0x2d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x22, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x37, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x38, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x39, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3a, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3c, 0x70);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3d, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3e, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3f, 0x7f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x40, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0xa0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x43, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x44, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x45, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4b, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x56, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x57, 0xa9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x58, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5b, 0x19);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5d, 0x78);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5e, 0x57);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5f, 0x45);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0x33);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x62, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x27);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x64, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x29);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x67, 0x27);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x68, 0x45);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x69, 0x32);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6a, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6b, 0x39);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6c, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6e, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x70, 0x78);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x71, 0x57);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x72, 0x45);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x73, 0x37);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x74, 0x33);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x75, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x76, 0x27);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x77, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x78, 0x29);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x79, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7a, 0x27);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7b, 0x45);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7c, 0x32);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7d, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7e, 0x39);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7f, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x80, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x01, 0x44);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x02, 0x46);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x03, 0x48);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x04, 0x4a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x05, 0x4c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x06, 0x4e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x07, 0x57);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x08, 0x77);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x09, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0a, 0x50);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0b, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0c, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0d, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0e, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0f, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x10, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x11, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x12, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x13, 0x52);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x14, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x15, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x16, 0x41);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x17, 0x45);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x18, 0x47);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x19, 0x49);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1a, 0x4b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1b, 0x4d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1c, 0x4f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1d, 0x57);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1e, 0x77);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1f, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x20, 0x51);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x21, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x22, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x23, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x24, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x25, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x27, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x28, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x29, 0x53);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2c, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2d, 0x0f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2e, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2f, 0x0b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x30, 0x09);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x31, 0x07);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x32, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x33, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x34, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x36, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x37, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x38, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x39, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3a, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3c, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3d, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3e, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3f, 0x13);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x40, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x42, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x43, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x44, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x45, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x46, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x47, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x48, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x49, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4a, 0x17);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4b, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4c, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4d, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4e, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4f, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x50, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x52, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x54, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x56, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x57, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x58, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5b, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5c, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5d, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5e, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5f, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x62, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x64, 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0x75);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x67, 0xb4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x68, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x69, 0x64);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6a, 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6b, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6c, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6e, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6f, 0xc8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x70, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x71, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x72, 0x06);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x73, 0x7b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x74, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x75, 0xbc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x76, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x77, 0x0d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x78, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x79, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7b, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7c, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7d, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7e, 0x7b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9b, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xaf, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x09, 0x11);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0e, 0x48);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x27, 0x48);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x2b);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2e, 0x44);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2d, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4b, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x12, 0x72);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe0, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe6, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe7, 0x06);
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0x00);

	return dsi_ctx.accum_err;
}

static int jd9367_txd_off(struct jd9367_txd *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int jd9367_txd_prepare(struct drm_panel *panel)
{
	struct jd9367_txd *ctx = to_jd9367_txd(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	jd9367_txd_reset(ctx);

	ret = jd9367_txd_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		return ret;
	}

	return 0;
}

static int jd9367_txd_unprepare(struct drm_panel *panel)
{
	struct jd9367_txd *ctx = to_jd9367_txd(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = jd9367_txd_off(ctx);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	return 0;
}

static const struct drm_display_mode jd9367_txd_mode = {
	.clock = (800 + 178 + 20 + 179) * (1280 + 30 + 4 + 10) * 60 / 1000,
	.hdisplay = 800,
	.hsync_start = 800 + 178,
	.hsync_end = 800 + 178 + 20,
	.htotal = 800 + 178 + 20 + 179,
	.vdisplay = 1280,
	.vsync_start = 1280 + 30,
	.vsync_end = 1280 + 30 + 4,
	.vtotal = 1280 + 30 + 4 + 10,
	.width_mm = 108,
	.height_mm = 173,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int jd9367_txd_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &jd9367_txd_mode);
}

static const struct drm_panel_funcs jd9367_txd_panel_funcs = {
	.prepare = jd9367_txd_prepare,
	.unprepare = jd9367_txd_unprepare,
	.get_modes = jd9367_txd_get_modes,
};

static int jd9367_txd_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct jd9367_txd *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct jd9367_txd, panel,
				   &jd9367_txd_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_VIDEO_HSE |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void jd9367_txd_remove(struct mipi_dsi_device *dsi)
{
	struct jd9367_txd *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id jd9367_txd_of_match[] = {
	{ .compatible = "samsung,gtowifi-jd9367-txd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jd9367_txd_of_match);

static struct mipi_dsi_driver jd9367_txd_driver = {
	.probe = jd9367_txd_probe,
	.remove = jd9367_txd_remove,
	.driver = {
		.name = "panel-samsung-gtowifi-jd9367-txd",
		.of_match_table = jd9367_txd_of_match,
	},
};
module_mipi_dsi_driver(jd9367_txd_driver);

MODULE_AUTHOR("SM-T290 Mainline Port");
MODULE_DESCRIPTION("DRM driver for Samsung gtowifi jd9367_wxga_video_txd panel");
MODULE_LICENSE("GPL");
