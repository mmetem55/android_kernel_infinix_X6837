// SPDX-License-Identifier: GPL-2.0
/*
 * ft8725_fhdp_dsi_vdo_txd_inx_120hz_x6837.ko -- ft8725+inx dsi vdo DSC 120hz Panel Driver
 *
 * Reverse-engineered from ft8725_fhdp_dsi_vdo_txd_inx_120hz_x6837.ko
 * Original author: diao.lu <diao.lu@transsion.com>
 *
 * 1080x2460 DSC video-mode DSI panel, 60/90/120 Hz, 4 lanes.
 * Needs: mtk_panel_ext, tran_touch, tran_drm_panel_i2c.
 */
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include <drivers/gpu/drm/mediatek/mediatek_v2/mtk_panel_ext.h>

/* Exported by tran_touch.ko / tran_drm_panel_i2c.ko */
extern int tran_call_tp_cmd_handle(int cmd, int *arg);
extern int tran_panel_i2c_write_bytes(unsigned char addr, unsigned char value);

#define REGFLAG_DELAY		0xFFFC
#define REGFLAG_END_OF_TABLE	0xFFFD

/* sizeof == 0x80 */
struct LCM_setting_table {
	unsigned int cmd;
	unsigned char count;
	unsigned char para_list[120];
};

#include "lcm_init_table.h"

/* sizeof == 0x58 */
struct lcm {
	struct device *dev;			/* 0x00 */
	struct drm_panel panel;			/* 0x08, size 0x30 */
	struct gpio_desc *reset_gpio;		/* 0x38 */
	struct gpio_desc *bias_pos;		/* 0x40 */
	struct gpio_desc *bias_neg;		/* 0x48 */
	bool prepared;				/* 0x50 */
	bool enabled;				/* 0x51 */
	int error;				/* 0x54 */
};

#define panel_to_lcm(p)		container_of(p, struct lcm, panel)

static bool tran_is_lcm_poweroff;
int tran_new_gesture_fun_enable;

/* 1080x2460, 69x157 mm. Timings recovered from the three drm_display_mode blobs. */
static const struct drm_display_mode switch_mode_120hz = {
	.clock = 341440,
	.hdisplay = 1080, .hsync_start = 1102, .hsync_end = 1112, .htotal = 1130,
	.vdisplay = 2460, .vsync_start = 2498, .vsync_end = 2508, .vtotal = 2518,
};

static const struct drm_display_mode switch_mode_90hz = {
	.clock = 341712,
	.hdisplay = 1080, .hsync_start = 1102, .hsync_end = 1112, .htotal = 1130,
	.vdisplay = 2460, .vsync_start = 3340, .vsync_end = 3350, .vtotal = 3360,
};

static const struct drm_display_mode switch_mode_60hz = {
	.clock = 341712,
	.hdisplay = 1080, .hsync_start = 1102, .hsync_end = 1112, .htotal = 1130,
	.vdisplay = 2460, .vsync_start = 5020, .vsync_end = 5030, .vtotal = 5040,
};

/*
 * The three parameter sets are byte-identical in the binary (only the
 * selected drm mode differs), so a single initializer is shared.
 */
#define EXT_PARAMS_INITIALIZER						\
{									\
	.data_rate = 874,						\
	.vfp_low_power = 4240,					\
	.output_mode = MTK_PANEL_DSC_SINGLE_PORT,			\
	.cust_esd_check = 1,						\
	.esd_check_enable = 1,						\
	.lcm_esd_check_table = {					\
		{ .cmd = 0x0A, .count = 1, .para_list = { 0x9C } },	\
	},								\
	.physical_width_um = 69174,					\
	.physical_height_um = 157563,					\
	.dsc_params = {							\
		.enable = 1,						\
		.ver = 0x11,						\
		.slice_mode = 1,					\
		.rgb_swap = 0,						\
		.dsc_cfg = 0x22,					\
		.rct_on = 1,						\
		.bit_per_channel = 8,					\
		.dsc_line_buf_depth = 9,				\
		.bp_enable = 1,						\
		.bit_per_pixel = 128,					\
		.pic_height = 2460,					\
		.pic_width = 1080,					\
		.slice_height = 20,					\
		.slice_width = 540,					\
		.chunk_size = 540,					\
		.xmit_delay = 512,					\
		.dec_delay = 616,					\
		.scale_value = 32,					\
		.increment_interval = 488,				\
		.decrement_interval = 7,				\
		.line_bpg_offset = 12,					\
		.nfl_bpg_offset = 1294,					\
		.slice_bpg_offset = 1302,				\
		.initial_offset = 6144,					\
		.final_offset = 4336,					\
		.flatness_minqp = 3,					\
		.flatness_maxqp = 12,					\
		.rc_model_size = 8192,					\
		.rc_edge_factor = 6,					\
		.rc_quant_incr_limit0 = 11,				\
		.rc_quant_incr_limit1 = 11,				\
		.rc_tgt_offset_hi = 3,					\
		.rc_tgt_offset_lo = 3,					\
	},								\
}

static struct mtk_panel_params ext_params_120hz = EXT_PARAMS_INITIALIZER;
static struct mtk_panel_params ext_params_90hz = EXT_PARAMS_INITIALIZER;
static struct mtk_panel_params ext_params_60hz = EXT_PARAMS_INITIALIZER;

static void push_table(struct lcm *ctx, struct LCM_setting_table *table,
		       unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		unsigned int cmd = table[i].cmd;
		unsigned char buffer[sizeof(table[i].para_list) + 1] = { 0 };
		ssize_t ret;

		switch (cmd) {
		case REGFLAG_DELAY:
			msleep(table[i].count);
			break;
		case REGFLAG_END_OF_TABLE:
			break;
		default:
			buffer[0] = cmd;
			memcpy(buffer + 1, table[i].para_list, table[i].count);
			if (ctx->error < 0)
				break;
			if ((cmd & 0xff) < 0xb0)
				ret = mipi_dsi_dcs_write_buffer(to_mipi_dsi_device(ctx->dev),
								buffer, table[i].count + 1);
			else
				ret = mipi_dsi_generic_write(to_mipi_dsi_device(ctx->dev),
							     buffer, table[i].count + 1);
			if (ret < 0) {
				dev_err(ctx->dev, "error %zd writing seq: %ph\n", ret, buffer);
				ctx->error = ret;
			}
			break;
		}
	}
}

static int lcm_unprepare(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);

	printk(KERN_INFO "%s Start\n", __func__);
	if (!ctx->prepared)
		return 0;

	push_table(ctx, lcm_deep_sleep_mode_in_setting,
		   ARRAY_SIZE(lcm_deep_sleep_mode_in_setting));

	tran_new_gesture_fun_enable = tran_call_tp_cmd_handle(0x3eb, 0);
	printk("ctp tran_new_gesture_fun_enable = %d\n", tran_new_gesture_fun_enable);

	if (!tran_new_gesture_fun_enable) {
		ctx->bias_neg = devm_gpiod_get_index(ctx->dev, "bias", 1, GPIOD_OUT_HIGH);
		if (IS_ERR(ctx->bias_neg)) {
			printk(KERN_ERR "[error]%s: cannot get bias_neg %ld\n",
			       __func__, PTR_ERR(ctx->bias_neg));
			return PTR_ERR(ctx->bias_neg);
		}
		gpiod_set_value(ctx->bias_neg, 0);
		devm_gpiod_put(ctx->dev, ctx->bias_neg);

		usleep_range(5000, 5550);

		ctx->bias_pos = devm_gpiod_get_index(ctx->dev, "bias", 0, GPIOD_OUT_HIGH);
		if (IS_ERR(ctx->bias_pos)) {
			printk(KERN_ERR "[error]%s: cannot get bias_pos %ld\n",
			       __func__, PTR_ERR(ctx->bias_pos));
			return PTR_ERR(ctx->bias_pos);
		}
		gpiod_set_value(ctx->bias_pos, 0);
		devm_gpiod_put(ctx->dev, ctx->bias_pos);

		tran_is_lcm_poweroff = true;
	}

	ctx->error = 0;
	ctx->prepared = false;
	printk(KERN_INFO "%s End\n", __func__);
	return 0;
}

static void lcm_panel_init(struct lcm *ctx)
{
	printk(KERN_INFO "%s Start\n", __func__);

	ctx->reset_gpio = devm_gpiod_get(ctx->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio)) {
		printk(KERN_ERR "[error]%s: cannot get reset_gpio %ld\n",
		       __func__, PTR_ERR(ctx->reset_gpio));
		return;
	}
	gpiod_set_value(ctx->reset_gpio, 0);
	usleep_range(5000, 5550);
	gpiod_set_value(ctx->reset_gpio, 1);
	usleep_range(5000, 5550);
	gpiod_set_value(ctx->reset_gpio, 0);
	usleep_range(5000, 5550);
	gpiod_set_value(ctx->reset_gpio, 1);
	usleep_range(10000, 11050);
	devm_gpiod_put(ctx->dev, ctx->reset_gpio);

	push_table(ctx, lcm_initialization_setting,
		   ARRAY_SIZE(lcm_initialization_setting));
	printk(KERN_INFO "%s End\n", __func__);
}

static int lcm_prepare(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);
	int ret;

	printk(KERN_INFO "%s Start\n", __func__);
	if (ctx->prepared)
		return 0;

	if (tran_is_lcm_poweroff) {
		ctx->reset_gpio = devm_gpiod_get(ctx->dev, "reset", GPIOD_OUT_HIGH);
		if (IS_ERR(ctx->reset_gpio))	/* original logs and carries on with the error pointer */
			printk(KERN_ERR "[error]%s: cannot get reset_gpio %ld\n",
			       __func__, PTR_ERR(ctx->reset_gpio));
		gpiod_set_value(ctx->reset_gpio, 0);
		usleep_range(5000, 5550);
		devm_gpiod_put(ctx->dev, ctx->reset_gpio);

		ctx->bias_pos = devm_gpiod_get_index(ctx->dev, "bias", 0, GPIOD_OUT_HIGH);
		if (IS_ERR(ctx->bias_pos)) {
			printk(KERN_ERR "[error]%s: cannot get bias_pos %ld\n",
			       __func__, PTR_ERR(ctx->bias_pos));
			return PTR_ERR(ctx->bias_pos);
		}
		gpiod_set_value(ctx->bias_pos, 1);
		devm_gpiod_put(ctx->dev, ctx->bias_pos);

		udelay(200);
		tran_panel_i2c_write_bytes(0x00, 0x0f);
		tran_panel_i2c_write_bytes(0x01, 0x0f);
		usleep_range(2000, 2250);

		ctx->bias_neg = devm_gpiod_get_index(ctx->dev, "bias", 1, GPIOD_OUT_HIGH);
		if (IS_ERR(ctx->bias_neg)) {
			printk(KERN_ERR "[error]%s: cannot get bias_neg %ld\n",
			       __func__, PTR_ERR(ctx->bias_neg));
			return PTR_ERR(ctx->bias_neg);
		}
		gpiod_set_value(ctx->bias_neg, 1);
		devm_gpiod_put(ctx->dev, ctx->bias_neg);

		tran_is_lcm_poweroff = false;
	}

	lcm_panel_init(ctx);

	ret = ctx->error;
	if (ret < 0)
		lcm_unprepare(panel);

	ctx->prepared = true;
	printk(KERN_INFO "%s End\n", __func__);
	return ret;
}

static int lcm_enable(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);

	if (!ctx->enabled)
		ctx->enabled = true;
	return 0;
}

static int lcm_disable(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);

	if (ctx->enabled)
		ctx->enabled = false;
	return 0;
}

static int lcm_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &switch_mode_120hz);
	if (!mode) {
		dev_err(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			1080, 2460, drm_mode_vrefresh(&switch_mode_120hz));
		return -ENOMEM;
	}
	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);

	mode = drm_mode_duplicate(connector->dev, &switch_mode_90hz);
	if (!mode) {
		dev_err(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			1080, 2460, drm_mode_vrefresh(&switch_mode_90hz));
		return -ENOMEM;
	}
	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);

	mode = drm_mode_duplicate(connector->dev, &switch_mode_60hz);
	if (!mode) {
		dev_err(connector->dev->dev, "failed to add mode %ux%ux@%u\n",
			1080, 2460, drm_mode_vrefresh(&switch_mode_60hz));
		return -ENOMEM;
	}
	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = 69;
	connector->display_info.height_mm = 157;

	return 3;
}

static const struct drm_panel_funcs lcm_drm_funcs = {
	.prepare = lcm_prepare,
	.enable = lcm_enable,
	.disable = lcm_disable,
	.unprepare = lcm_unprepare,
	.get_modes = lcm_get_modes,
};

static int panel_ext_reset(struct drm_panel *panel, int on)
{
	struct lcm *ctx = panel_to_lcm(panel);

	ctx->reset_gpio = devm_gpiod_get(ctx->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio)) {
		printk(KERN_ERR "[error]%s: cannot get reset_gpio %ld\n",
		       __func__, PTR_ERR(ctx->reset_gpio));
		return PTR_ERR(ctx->reset_gpio);
	}
	gpiod_set_value(ctx->reset_gpio, on);
	devm_gpiod_put(ctx->dev, ctx->reset_gpio);
	return 0;
}

static int panel_ata_check(struct drm_panel *panel)
{
	struct lcm *ctx = panel_to_lcm(panel);
	struct mipi_dsi_device *dsi = to_mipi_dsi_device(ctx->dev);
	unsigned char data[3] = { 0x00, 0x00, 0x00 };
	unsigned char id[3] = { 0x9c, 0x02, 0x00 };
	ssize_t ret;

	ret = mipi_dsi_dcs_read(dsi, 0x0A, data, 3);
	if (ret < 0) {
		printk(KERN_ERR "%s error\n", __func__);
		return 0;
	}

	printk(KERN_INFO "ATA read data %x %x %x\n", data[0], data[1], data[2]);

	if (data[0] == id[0])
		return 1;

	printk(KERN_INFO "ATA expect read data is %x %x %x\n", id[0], id[1], id[2]);
	return 0;
}

static struct drm_display_mode *get_mode_by_id(struct drm_connector *connector,
					       unsigned int mode)
{
	struct drm_display_mode *m;
	unsigned int i = 0;

	list_for_each_entry(m, &connector->modes, head) {
		if (i == mode)
			return m;
		i++;
	}
	return NULL;
}

static int mtk_panel_ext_param_set(struct drm_panel *panel,
				   struct drm_connector *connector, unsigned int mode)
{
	struct mtk_panel_ext *ext = find_panel_ext(panel);
	struct drm_display_mode *m = get_mode_by_id(connector, mode);

	if (!ext || !m)
		return 1;

	if (drm_mode_vrefresh(m) == 120)
		ext->params = &ext_params_120hz;
	else if (drm_mode_vrefresh(m) == 90)
		ext->params = &ext_params_90hz;
	else if (drm_mode_vrefresh(m) == 60)
		ext->params = &ext_params_60hz;
	else
		return 1;

	return 0;
}

static struct mtk_panel_funcs ext_funcs = {
	.reset = panel_ext_reset,
	.ata_check = panel_ata_check,
	.ext_param_set = mtk_panel_ext_param_set,
};

static int lcm_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct device_node *dsi_node, *remote_node = NULL, *endpoint = NULL;
	struct lcm *ctx;
	int ret;

	printk(KERN_INFO "%s+\n", __func__);

	dsi_node = of_get_parent(dev->of_node);
	if (dsi_node) {
		endpoint = of_graph_get_next_endpoint(dsi_node, NULL);
		if (endpoint) {
			remote_node = of_graph_get_remote_port_parent(endpoint);
			if (!remote_node) {
				printk(KERN_INFO "No panel connected,skip probe lcm\n");
				return -ENODEV;
			}
			printk(KERN_INFO "device node name:%s\n", remote_node->name);
		}
	}
	if (remote_node != dev->of_node) {
		printk(KERN_INFO "%s+ skip probe due to not current lcm\n", __func__);
		return -ENODEV;
	}

	ctx = devm_kzalloc(dev, sizeof(struct lcm), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	mipi_dsi_set_drvdata(dsi, ctx);
	ctx->dev = dev;
	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM;

	ctx->bias_pos = devm_gpiod_get_index(dev, "bias", 0, GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->bias_pos)) {
		printk(KERN_ERR "[error]%s: cannot get bias_pos %ld\n",
		       __func__, PTR_ERR(ctx->bias_pos));
		return PTR_ERR(ctx->bias_pos);
	}
	devm_gpiod_put(dev, ctx->bias_pos);

	ctx->bias_neg = devm_gpiod_get_index(dev, "bias", 1, GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->bias_neg)) {
		printk(KERN_ERR "[error]%s: cannot get bias_neg %ld\n",
		       __func__, PTR_ERR(ctx->bias_neg));
		return PTR_ERR(ctx->bias_neg);
	}
	devm_gpiod_put(dev, ctx->bias_neg);

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio)) {
		printk(KERN_ERR "[error]%s: cannot get reset-gpios %ld\n",
		       __func__, PTR_ERR(ctx->reset_gpio));
		return PTR_ERR(ctx->reset_gpio);
	}
	devm_gpiod_put(dev, ctx->reset_gpio);

	ctx->prepared = true;
	ctx->enabled = true;

	drm_panel_init(&ctx->panel, dev, &lcm_drm_funcs, DRM_MODE_CONNECTOR_DSI);
	/*
	 * The bootloader already lit the panel (ctx->prepared = true above). The 6.12 drm_panel core
	 * keeps its own prepared/enabled flags and would skip the very first unprepare ("already
	 * unprepared"): the panel stayed powered, the TP never got its 0x3eb/0x3ea hooks and the first
	 * gesture suspend/key-wake left the touch IC dead. Mirror the state in the core.
	 */
	ctx->panel.prepared = true;
	ctx->panel.enabled = true;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0)
		drm_panel_remove(&ctx->panel);

	ret = mtk_panel_ext_create(dev, &ext_params_120hz, &ext_funcs, &ctx->panel);
	if (ret < 0)
		printk(KERN_ERR "%s create new panel params fail\n", __func__);
	else
		printk(KERN_INFO "%s-\n", __func__);

	return ret;
}

static void lcm_remove(struct mipi_dsi_device *dsi)
{
	struct lcm *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static void lcm_shutdown(struct mipi_dsi_device *dsi)
{
	struct lcm *ctx = mipi_dsi_get_drvdata(dsi);

	printk(KERN_INFO "%s Start\n", __func__);

	if (!tran_is_lcm_poweroff) {
		printk(KERN_INFO "%s  lcm poweroff = %d, ctp_gesture = %d \n",
		       __func__, tran_is_lcm_poweroff, tran_new_gesture_fun_enable);

		ctx->reset_gpio = devm_gpiod_get(ctx->dev, "reset", GPIOD_OUT_HIGH);
		if (IS_ERR(ctx->reset_gpio))
			printk(KERN_ERR "[error]%s: cannot get reset_gpio %ld\n",
			       __func__, PTR_ERR(ctx->reset_gpio));
		gpiod_set_value(ctx->reset_gpio, 0);
		devm_gpiod_put(ctx->dev, ctx->reset_gpio);

		usleep_range(2000, 2250);

		ctx->bias_neg = devm_gpiod_get_index(ctx->dev, "bias", 1, GPIOD_OUT_HIGH);
		if (IS_ERR(ctx->bias_neg))
			printk(KERN_ERR "[error]%s: cannot get bias_neg %ld\n",
			       __func__, PTR_ERR(ctx->bias_neg));
		gpiod_set_value(ctx->bias_neg, 0);
		devm_gpiod_put(ctx->dev, ctx->bias_neg);

		usleep_range(5000, 5550);

		ctx->bias_pos = devm_gpiod_get_index(ctx->dev, "bias", 0, GPIOD_OUT_HIGH);
		if (IS_ERR(ctx->bias_pos))
			printk(KERN_ERR "[error]%s: cannot get bias_pos %ld\n",
			       __func__, PTR_ERR(ctx->bias_pos));
		gpiod_set_value(ctx->bias_pos, 0);
		devm_gpiod_put(ctx->dev, ctx->bias_pos);

		tran_is_lcm_poweroff = true;
	}

	printk(KERN_INFO "%s End\n", __func__);
}

static const struct of_device_id lcm_of_match[] = {
	{ .compatible = "ft8725,fhdp,dsi,vdo,txd,inx,120hz,x6837", },
	{ }
};
MODULE_DEVICE_TABLE(of, lcm_of_match);

static struct mipi_dsi_driver lcm_driver = {
	.probe = lcm_probe,
	.remove = lcm_remove,
	.shutdown = lcm_shutdown,
	.driver = {
		.name = "ft8725_fhdp_dsi_vdo_txd_inx_120hz_x6837",
		.owner = THIS_MODULE,
		.of_match_table = lcm_of_match,
	},
};

module_mipi_dsi_driver(lcm_driver);

MODULE_AUTHOR("diao.lu <diao.lu@transsion.com>");
MODULE_DESCRIPTION("ft8725+inx dsi vdo DSC 120hz Panel Driver");
MODULE_LICENSE("GPL v2");
