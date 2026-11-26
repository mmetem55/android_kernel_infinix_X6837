// SPDX-License-Identifier: GPL-2.0
/*
 * tran_drm_panel_i2c.ko -- "mediatek, panel i2c driver"
 *
 * Reverse-engineered from tran_drm_panel_i2c.ko
 * Original author: you.tan@transsion.com
 *
 * Thin I2C client for the LCD bias IC ("I2C_LCD_BIAS"). Exposes one-byte
 * register read/write helpers to the panel drivers.
 */
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>

static struct i2c_client *tran_panel_i2c_client;

int tran_panel_i2c_write_bytes(unsigned char addr, unsigned char value)
{
	unsigned char buf[2] = { 0 };
	int ret;

	if (!tran_panel_i2c_client) {
		printk(KERN_ERR "%s: ERROR!! client is null\n", __func__);
		return 0;
	}

	buf[0] = addr;
	buf[1] = value;
	ret = i2c_transfer_buffer_flags(tran_panel_i2c_client, buf, 2, 0);
	if (ret < 0)
		printk(KERN_ERR "%s: ERROR write 0x%x with 0x%x fail %d\n",
		       __func__, addr, value, ret);
	return ret;
}
EXPORT_SYMBOL(tran_panel_i2c_write_bytes);

int tran_panel_i2c_read_bytes(unsigned char addr, unsigned char *value)
{
	struct i2c_client *client = tran_panel_i2c_client;
	unsigned char buf[2] = { 0 };
	int ret;

	if (!client) {
		printk(KERN_ERR "%s: ERROR!! tran_panel_i2c_client is null\n", __func__);
		return 0;
	}

	buf[0] = addr;
	i2c_transfer_buffer_flags(client, buf, 1, 0);		/* select register */
	ret = i2c_transfer_buffer_flags(client, &buf[1], 1, I2C_M_RD);
	if (ret < 0)
		printk(KERN_ERR "%s: ERROR read 0x%x fail %d\n", __func__, addr, ret);
	*value = buf[1];
	return ret;
}
EXPORT_SYMBOL(tran_panel_i2c_read_bytes);

static int tran_panel_i2c_probe(struct i2c_client *client)
{
	printk(KERN_INFO "%s: name=%s addr=0x%x\n", __func__, client->name, client->addr);
	tran_panel_i2c_client = client;
	return 0;
}

static void tran_panel_i2c_remove(struct i2c_client *client)
{
	printk(KERN_INFO "%s: name=%s addr=0x%x\n", __func__, client->name, client->addr);
	tran_panel_i2c_client = NULL;
	i2c_unregister_device(client);
}

static const struct of_device_id tran_panel_i2c_of_match[] = {
	{ .compatible = "mediatek,i2c_lcd_bias", },
	{ },
};

static const struct i2c_device_id mtk_panel_i2c_id[] = {
	{ "I2C_LCD_BIAS", 0 },
	{ },
};

static struct i2c_driver tran_drm_i2c_driver = {
	.id_table = mtk_panel_i2c_id,
	.probe = tran_panel_i2c_probe,
	.remove = tran_panel_i2c_remove,
	.driver = {
		.owner = THIS_MODULE,
		.name = "I2C_LCD_BIAS",
		.of_match_table = tran_panel_i2c_of_match,
	},
};

static int __init tran_drm_i2c_init(void)
{
	int ret;

	printk(KERN_INFO "%s, add i2c driver\n", __func__);
	ret = i2c_add_driver(&tran_drm_i2c_driver);
	if (ret < 0) {
		printk(KERN_ERR "%s, failed to register i2c driver: %d\n", __func__, ret);
		return ret;
	}
	return 0;
}

static void __exit tran_drm_i2c_exit(void)
{
	i2c_del_driver(&tran_drm_i2c_driver);
}

module_init(tran_drm_i2c_init);
module_exit(tran_drm_i2c_exit);

MODULE_AUTHOR("you.tan@transsion.com>");
MODULE_DESCRIPTION("mediatek, panel i2c driver");
MODULE_LICENSE("GPL v2");
