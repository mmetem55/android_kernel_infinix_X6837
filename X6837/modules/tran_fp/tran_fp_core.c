// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion unified fingerprint driver: probe, resources and file ops.
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kobject.h>
#include <linux/kthread.h>
#include <linux/netlink.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/platform_data/spi-mt65xx.h>
#include <linux/poll.h>
#include <linux/pm.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/sysfs.h>
#include <net/netlink.h>
#include <net/sock.h>

#include "tran_fp.h"

struct tran_fp_data *g_tran_fp_datap;
EXPORT_SYMBOL(g_tran_fp_datap);
int g_fp_name_flg;
int g_tran_fp_req_irq_times;
u8 g_fp_vendor_id;
int tran_spi_speed = 1000000;
struct mtk_chip_config tran_chip_config;
int tran_fp_pid;
static struct kobject *fp_sys_kobj;
static unsigned int bufsiz = 64;
module_param(bufsiz, uint, S_IRUGO);
MODULE_PARM_DESC(bufsiz, "data bytes in biggest supported SPI message");

static DEFINE_MUTEX(device_list_lock);
static LIST_HEAD(device_list);
static DEFINE_MUTEX(ic_name_lock);
static DEFINE_MUTEX(vendor_name_lock);
static bool open_clk_count;
static bool close_clk_count;

/* ------------------------------------------------------------------ */
/* SPI helpers                                                         */
/* ------------------------------------------------------------------ */

int tran_fp_spi_xfer(struct tran_fp_data *d, const void *tx, void *rx, u32 len)
{
	struct spi_transfer t = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = len,
		.speed_hz = tran_spi_speed,
	};
	struct spi_message m;

	d->spi->controller_data = &tran_chip_config;
	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	return spi_sync(d->spi, &m);
}

int tran_fp_spi_xfer2(struct tran_fp_data *d, const void *tx1, void *rx1, u32 len1,
		      const void *tx2, void *rx2, u32 len2)
{
	struct spi_transfer t[2] = {
		{ .tx_buf = tx1, .rx_buf = rx1, .len = len1, .speed_hz = tran_spi_speed },
		{ .tx_buf = tx2, .rx_buf = rx2, .len = len2, .speed_hz = tran_spi_speed },
	};
	struct spi_message m;

	d->spi->controller_data = &tran_chip_config;
	spi_message_init(&m);
	spi_message_add_tail(&t[0], &m);
	if (tx2 || rx2)
		spi_message_add_tail(&t[1], &m);
	return spi_sync(d->spi, &m);
}

/* ------------------------------------------------------------------ */
/* power, reset, clock, irq                                            */
/* ------------------------------------------------------------------ */

int tran_fp_get_power_val(struct tran_fp_data *d, int *val)
{
	if (d->pwr_mode == TFP_PWR_VMCH) {
		if (IS_ERR_OR_NULL(d->vdd)) {
			fp_err("Regulator vdd is invalid,rc=%d\n\n", (int)PTR_ERR(d->vdd));
			return PTR_ERR(d->vdd);
		}
		*val = regulator_get_voltage(d->vdd);
		fp_info("cur vdd_val = %d  uv \n", *val);
	} else {
		if (!gpio_is_valid(d->pwr_gpio)) {
			fp_err("the state of pwr_gpio is invalid!\n");
			return -EINVAL;
		}
		*val = gpiod_get_raw_value_cansleep(gpio_to_desc(d->pwr_gpio));
		fp_info("cur pwr_gpio_val = %d \n", *val);
	}
	return 0;
}

static int tran_fp_pinctrl_init(struct tran_fp_data *d)
{
	int ret;

	d->pinctrl = devm_pinctrl_get(&d->spi->dev);
	if (IS_ERR(d->pinctrl)) {
		fp_err("devm_pinctrl_get failed!\n");
		ret = PTR_ERR(d->pinctrl);
		d->pinctrl = NULL;
		return ret;
	}

	d->reset_high = pinctrl_lookup_state(d->pinctrl, "tran_fp_reset_high");
	if (IS_ERR(d->reset_high)) {
		fp_err("pinctrl_lookup_state reset_active failed!\n");
		ret = PTR_ERR(d->reset_high);
		goto put;
	}
	d->reset_low = pinctrl_lookup_state(d->pinctrl, "tran_fp_reset_low");
	if (IS_ERR(d->reset_low)) {
		fp_err("pinctrl_lookup_state reset_deactive failed!\n");
		ret = PTR_ERR(d->reset_low);
		goto put;
	}
	d->irq_active = pinctrl_lookup_state(d->pinctrl, "tran_fp_pin_irq");
	if (IS_ERR(d->irq_active)) {
		fp_err("pinctrl_lookup_state irq_active failed!\n");
		ret = PTR_ERR(d->irq_active);
		goto put;
	}
	d->spi_default = pinctrl_lookup_state(d->pinctrl, "tran_fp_spi_default");
	if (IS_ERR(d->spi_default)) {
		fp_err("pinctrl_lookup_state spi_default failed!\n");
	} else {
		ret = pinctrl_select_state(d->pinctrl, d->spi_default);
		if (ret) {
			fp_err("[tran]cannot set spi default state, ret = %d \n\n", ret);
			goto put;
		}
		fp_info("[tran] set spi default state success!\n");
	}
	d->spi_gpio = pinctrl_lookup_state(d->pinctrl, "tran_fp_spi_gpio");
	if (IS_ERR(d->spi_gpio)) {
		fp_err("pinctrl_lookup_state spi_gpio failed! ret = %d\n",
		       (int)PTR_ERR(d->spi_gpio));
		/* stock dtbo has no tran_fp_spi_gpio state; never hand ERR_PTR to pinctrl_select_state() */
		d->spi_gpio = NULL;
	}
	return 0;
put:
	devm_pinctrl_put(d->pinctrl);
	d->pinctrl = NULL;
	return ret;
}

static int tran_fp_parse_dts_file(struct tran_fp_data *d)
{
	struct device_node *np, *cluster, *child;
	struct device_node *dev_np = d->spi->dev.of_node;
	u32 netlink_event = 0;
	u32 mask = 0;
	unsigned int idx = 0;
	int ret;

	fp_info(" from dts pinctrl\n\n");
	np = of_find_compatible_node(NULL, NULL, "tran_fp");
	if (!np) {
		fp_err(" device node is null\n\n");
		return -EINVAL;
	}
	of_property_read_u32(np, "netlink-event", &netlink_event);
	fp_info(" get netlink event[%d] from dts\n\n", netlink_event);

	if (tran_fp_pinctrl_init(d)) {
		fp_err(" tran_fp_pinctrl_init failed\n");
		return -EBUSY;
	}
	fp_info(" tran_fp_pinctrl_init success!\n\n");

	if (of_find_property(np, "vmch-supply", NULL)) {
		d->pwr_mode = TFP_PWR_VMCH;
	} else if (of_find_property(np, "tran,gpio_pwr", NULL) ||
		   of_find_property(np, "tran,gpio_pwr-std", NULL)) {
		d->pwr_mode = of_find_property(np, "vqmmc-supply", NULL) ?
			TFP_PWR_GPIO_VQMMC : TFP_PWR_GPIO;
	} else {
		d->pwr_mode = TFP_PWR_NONE;
	}

	d->reset_gpio = of_get_named_gpio(dev_np, "reset-gpio-std", 0);
	if (d->reset_gpio < 0) {
		fp_err("%s: get fp RST GPIO failed (%d)\n", __func__, d->reset_gpio);
		return -EINVAL;
	}
	d->irq_gpio = of_get_named_gpio(dev_np, "irq-gpio-std", 0);
	if (d->irq_gpio < 0) {
		fp_err("%s: get fp IRQ GPIO failed (%d)\n", __func__, d->irq_gpio);
		return -EINVAL;
	}

	cluster = of_find_node_opts_by_path("/cpus/cpu-map/cluster0", NULL);
	if (!cluster) {
		fp_err(" /cpus/cpu-map/cluster0 node is null\n\n");
	} else {
		for_each_child_of_node(cluster, child) {
			if (of_find_property(child, "cpu", NULL)) {
				mask = 1U << (idx & 31);
				idx++;
			}
			d->tee_affinity |= (u8)mask;
		}
		d->tee_affinity = ~d->tee_affinity;
		fp_info(" tran_fp_dev->tran_tee_afinity = %x\n\n", d->tee_affinity);
	}
	fp_info(" parse dts success!\n\n");
	ret = 0;
	return ret;
}

static struct device_node *tran_supply_node(struct tran_fp_data *d, const char *prop)
{
	return of_parse_phandle(d->spi->dev.of_node, prop, 0);
}

static int tran_fp_vreg_get(struct tran_fp_data *d, const char *name, const char *prop,
			    int line_min)
{
	struct device_node *np;
	int ret;

	d->vdd = regulator_get(&d->spi->dev, name);
	if (IS_ERR(d->vdd)) {
		fp_err("Regulator get failed vdd rc=%d\n\n", (int)PTR_ERR(d->vdd));
		return PTR_ERR(d->vdd);
	}
	np = tran_supply_node(d, prop);
	if (!np)
		np = d->spi->dev.of_node;
	ret = of_property_read_u32(np, "regulator-min-microvolt", &d->vdd_min_uv);
	if (ret < 0) {
		fp_err("get regulator-min-microvolt failed, rc=%d\n\n", ret);
		return ret;
	}
	ret = of_property_read_u32(np, "regulator-max-microvolt", &d->vdd_max_uv);
	if (ret < 0) {
		fp_err("get regulator-max-microvolt failed, rc=%d\n\n", ret);
		return ret;
	}
	return 0;
}

static int tran_fp_power_init(struct tran_fp_data *d, bool on)
{
	int ret;

	if (d->pwr_mode == TFP_PWR_VMCH) {
		if (!on) {
			if (d->power_inited == 1) {
				if (regulator_count_voltages(d->vdd) > 0)
					regulator_set_voltage(d->vdd, d->vdd_min_uv,
							      d->vdd_max_uv);
				regulator_put(d->vdd);
				d->power_inited = 0;
			}
			return 0;
		}
		if (d->power_inited)
			return 0;
		ret = tran_fp_vreg_get(d, "vmch", "vmch-supply", 0);
		if (ret)
			return ret;
		fp_info("regulator-min-microvolt = %d uv, regulator-max-microvolt = %d uv\n",
			d->vdd_min_uv, d->vdd_max_uv);
		if (regulator_count_voltages(d->vdd) > 0) {
			ret = regulator_set_voltage(d->vdd, d->vdd_max_uv, d->vdd_max_uv);
			if (ret) {
				fp_err("Regulator set failed vdd rc=%d\n\n", ret);
				regulator_put(d->vdd);
				return ret;
			}
		}
		d->power_inited = 1;
		return 0;
	}

	if (!on) {
		if (d->power_inited != 1)
			return 0;
		if (!gpio_is_valid(d->pwr_gpio)) {
			fp_err("the state of pwr_gpio is invalid!\n");
			return -EINVAL;
		}
		gpio_free(d->pwr_gpio);
		d->power_inited = 0;
		fp_info("devm_gpio_free pwr_gpio success!\n");
		return 0;
	}
	if (d->power_inited)
		return 0;

	fp_info("prase tran,gpio_pwr-std \n\n");
	d->pwr_gpio = of_get_named_gpio(d->spi->dev.of_node, "tran,gpio_pwr-std", 0);
	if (d->pwr_mode == TFP_PWR_GPIO_VQMMC && !d->power_inited) {
		ret = tran_fp_vreg_get(d, "vqmmc", "vqmmc-supply", 0);
		if (ret) {
			fp_err("vqmcc get failed vdd rc=%d\n\n", ret);
			return ret;
		}
		fp_info("vqmmc-regulator-min-microvolt = %d uv, vqmmc-regulator-max-microvolt = %d uv\n",
			d->vdd_min_uv, d->vdd_max_uv);
		if (regulator_count_voltages(d->vdd) > 0) {
			ret = regulator_set_voltage(d->vdd, d->vdd_min_uv, d->vdd_max_uv);
			if (ret) {
				fp_err("Regulator set failed vdd rc=%d\n\n", ret);
				regulator_put(d->vdd);
				return ret;
			}
		}
	}
	fp_info("tran_fp_dev->hw_pwr_gpio= %d\n", d->pwr_gpio);
	if (!gpio_is_valid(d->pwr_gpio)) {
		fp_err("the state of pwr_gpio is invalid\n");
		return -EINVAL;
	}
	ret = gpio_request(d->pwr_gpio, "tran_pwr_gpio");
	if (ret) {
		fp_err("devm_gpio_request pwr_gpio failed! rc = %d\n", ret);
		return -EBUSY;
	}
	fp_info("devm_gpio_request pwr_gpio success!\n");
	d->power_inited = 1;
	return 0;
}

static int tran_fp_power_onoff(struct tran_fp_data *d, bool on)
{
	int ret;

	if (d->power_inited != 1)
		return 0;

	if (d->pwr_mode == TFP_PWR_GPIO_VQMMC) {
		if (on) {
			if (!d->power_on) {
				ret = regulator_enable(d->vdd);
				if (ret) {
					fp_err("Regulator vqmmc vdd enable failed rc=%d\n\n", ret);
					return ret;
				}
			}
			goto gpio_on;
		}
		if (d->power_on == 1) {
			ret = regulator_disable(d->vdd);
			if (ret) {
				fp_err("Regulator vqmmc vdd disable failed rc=%d\n\n", ret);
				return ret;
			}
		}
		goto gpio_off;
	}

	if (d->pwr_mode == TFP_PWR_VMCH) {
		if (on) {
			if (d->power_on)
				return 0;
			ret = regulator_enable(d->vdd);
			if (ret) {
				fp_err("Regulator vdd enable failed rc=%d\n\n", ret);
				return ret;
			}
			d->power_on = 1;
			return 0;
		}
		if (d->power_on != 1)
			return 0;
		ret = regulator_disable(d->vdd);
		if (ret) {
			fp_err("Regulator vdd disable failed rc=%d\n\n", ret);
			return ret;
		}
		d->power_on = 0;
		return 0;
	}

	if (on) {
gpio_on:
		if (d->power_on)
			return 0;
		gpiod_direction_output_raw(gpio_to_desc(d->pwr_gpio), 1);
		usleep_range(1000, 1150);
		d->power_on = 1;
		return 0;
	}
gpio_off:
	if (d->power_on != 1)
		return 0;
	gpiod_direction_output_raw(gpio_to_desc(d->pwr_gpio), 0);
	usleep_range(1000, 1150);
	d->power_on = 0;
	return 0;
}

static int tran_fp_open_clock(struct tran_fp_data *d)
{
	if (!open_clk_count) {
		mt_spi_enable_master_clk(d->spi);
		fp_dbg("[%s][%d]entered \n\n", __func__, __LINE__);
		open_clk_count = true;
		close_clk_count = true;
	}
	return 0;
}

static int tran_fp_close_clock(struct tran_fp_data *d)
{
	if (close_clk_count) {
		mt_spi_disable_master_clk(d->spi);
		fp_dbg("[%s][%d]entered \n\n", __func__, __LINE__);
		close_clk_count = false;
		open_clk_count = false;
	}
	return 0;
}

int tran_fp_reset_sensor(struct tran_fp_data *d, u32 low_us, u32 high_us)
{
	int ret = 0;

	if (d->pinctrl) {
		ret = pinctrl_select_state(d->pinctrl, d->reset_low);
		if (ret) {
			fp_err("[tran]cannot set suspend pinctrl state\n\n");
			return ret;
		}
	}
	udelay(low_us);
	fp_info("GPIO %d state is %d\n\n", d->reset_gpio,
		gpiod_get_raw_value_cansleep(gpio_to_desc(d->reset_gpio)));

	if (d->pinctrl) {
		ret = pinctrl_select_state(d->pinctrl, d->reset_high);
		if (ret) {
			fp_err("[tran]cannot set active pinctrl state\n\n");
			return ret;
		}
	}
	if (high_us)
		udelay(high_us);
	fp_info("GPIO %d state is %d\n\n", d->reset_gpio,
		gpiod_get_raw_value_cansleep(gpio_to_desc(d->reset_gpio)));
	return 0;
}

void tran_fp_reset_gpio_high(struct tran_fp_data *d)
{
	pinctrl_select_state(d->pinctrl, d->reset_high);
	usleep_range(2000, 2250);
	fp_info("GPIO %d state is %d\n\n", d->reset_gpio,
		gpiod_get_raw_value_cansleep(gpio_to_desc(d->reset_gpio)));
}

int tran_fp_shutdown_sensor(struct tran_fp_data *d)
{
	int ret = 0;

	if (d->pinctrl) {
		ret = pinctrl_select_state(d->pinctrl, d->reset_low);
		if (ret)
			fp_err("[tran]cannot set suspend pinctrl state\n\n");
	}
	usleep_range(2000, 2250);
	fp_info("GPIO %d state is %d\n\n", d->reset_gpio,
		gpiod_get_raw_value_cansleep(gpio_to_desc(d->reset_gpio)));
	return ret;
}

int tran_init_eint(struct tran_fp_data *d)
{
	struct device_node *np;
	u32 deb[2] = {};
	int irq, ret;

	np = of_find_compatible_node(NULL, NULL, "tran_fp");
	if (IS_ERR_OR_NULL(np)) {
		fp_err("irq node not found !\n\n");
		return -EINVAL;
	}
	d->irq_node = np;
	irq = irq_of_parse_and_map(np, 0);
	fp_info("parsed irq = %d\n\n", irq);
	if (irq < 0) {
		fp_err("irq number get error!\n\n");
		return -EINVAL;
	}
	ret = of_property_read_u32_array(np, "debounce", deb, 2);
	if (ret < 0) {
		fp_err("get debounce failed, ret=%d\n\n", ret);
		return ret;
	}
	fp_info("int gpio = %d,debounce=%d\n\n", deb[0], deb[1]);
	gpiod_set_debounce(gpio_to_desc(deb[0]), deb[1]);
	d->irq = irq;
	return 0;
}

void tran_fp_enable_irq(struct tran_fp_data *d)
{
	d->irq_state = 0;
	if (d->irq_enabled) {
		fp_info(" irq already enabled\n\n");
	} else {
		enable_irq(d->irq);
		d->irq_enabled = true;
		fp_dbg(" enable interrupt!\n\n");
	}
}

void tran_fp_disable_irq(struct tran_fp_data *d)
{
	if (!d->irq_enabled) {
		fp_info(" irq already disabled\n\n");
	} else {
		disable_irq_nosync(d->irq);
		d->irq_enabled = false;
		fp_dbg(" disable interrupt!\n\n");
	}
	d->irq_state = 0;
}

static int tran_fp_resource_init(struct tran_fp_data *d)
{
	if (tran_init_eint(d) < 0) {
		fp_err("tran_init_eint error!\n\n");
		return -EINVAL;
	}
	spin_lock_init(&d->lock);
	mutex_init(&d->buf_lock);
	mutex_init(&d->release_lock);
	INIT_LIST_HEAD(&d->device_entry);
	d->ws = wakeup_source_register(NULL, "tran_wakelock");
	init_waitqueue_head(&d->wq_irq_return);
	d->wq = create_singlethread_workqueue("tran_fp_wq");
	return 0;
}

/* ------------------------------------------------------------------ */
/* input / netlink                                                     */
/* ------------------------------------------------------------------ */

static const unsigned short tran_fp_keys[] = {
	KEY_HOME, KEY_MENU, KEY_BACK, KEY_POWER, KEY_F28_TRAN, KEY_ENTER,
	KEY_UP, KEY_LEFT, KEY_RIGHT, KEY_DOWN, KEY_WAKEUP, KEY_CAMERA,
};

int tran_fp_input_init(void)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	int i, ret;

	fp_info(" enter.\n\n");
	d->input = input_allocate_device();
	if (!d->input) {
		fp_err("input_allocate_device(..) failed.\n\n");
		return -ENOMEM;
	}
	d->input->name = "tran-keys";
	__set_bit(EV_KEY, d->input->evbit);
	for (i = 0; i < ARRAY_SIZE(tran_fp_keys); i++)
		input_set_capability(d->input, EV_KEY, tran_fp_keys[i]);

	if (d->ops.customize_input)
		d->ops.customize_input(d);

	ret = input_register_device(d->input);
	if (ret) {
		fp_err("input_register_device(..) = %d.\n\n", ret);
		input_free_device(d->input);
		d->input = NULL;
		return -ENODEV;
	}
	fp_info(" leave.\n\n");
	return 0;
}

int tran_fp_report_key_nav_event(struct input_dev *dev, struct tran_fp_key_event *ev)
{
	unsigned int code;

	fp_dbg("(..) enter.\n\n");
	switch (ev->key) {
	case 0:
		fp_info("key none\n");
		code = KEY_UNKNOWN;
		goto none;
	case 1: fp_info("key home\n"); code = KEY_HOME; break;
	case 2: fp_info("key power\n"); code = KEY_POWER; break;
	case 3: fp_info("key menu\n"); code = KEY_MENU; break;
	case 4: fp_info("key back\n"); code = KEY_BACK; break;
	case 5: fp_info("key camera\n"); code = KEY_CAMERA; break;
	case 6:
		fp_info("nav finger up\n");
		code = KEY_UNKNOWN;
		break;
	case 7:
		fp_info("nav finger down\n");
		code = KEY_UNKNOWN;
		break;
	case 8: fp_info("nav up\n"); code = KEY_UP; break;
	case 9: fp_info("nav down\n"); code = KEY_DOWN; break;
	case 10: fp_info("nav left\n"); code = KEY_LEFT; break;
	case 11: fp_info("nav right\n"); code = KEY_RIGHT; break;
	case 12: fp_info("nav volume down\n"); code = KEY_VOLUMEDOWN; break;
	case 13: fp_info("nav chat\n"); code = 0xd8; break;
	case 14: fp_info("nav search\n"); code = 0xd9; break;
	case 15: fp_info("nav volume up\n"); code = KEY_VOLUMEUP; break;
	case 16: fp_info("nav F28\n"); code = KEY_F28_TRAN; break;
	case 17: fp_info("nav enter\n"); code = KEY_ENTER; break;
	case 18: fp_info("nav wakeup\n"); code = KEY_WAKEUP; break;
	case 19: fp_info("nav pageup\n"); code = KEY_PAGEUP; break;
	case 20: fp_info("nav pagedown\n"); code = KEY_PAGEDOWN; break;
	default:
		fp_info("key_nav none or bad parameter, kevent->key = %d \n", ev->key);
		code = KEY_UNKNOWN;
		goto none;
	}
	goto report;
none:
	/* KEY_UNKNOWN (0xf0) is only logged for the "none" cases */
report:
	fp_info(" key_code[%d], key=%d, value=%d\n\n", code, ev->key, ev->value);
	/* finger up/down navigation markers (6 and 7) are not reported */
	if ((ev->key & 0xfffffffe) != 6) {
		input_event(dev, EV_KEY, code, ev->value != 0);
		input_event(dev, EV_SYN, SYN_REPORT, 0);
	}
	fp_dbg("(..) leave.\n\n");
	return 0;
}

void tran_fasync_for_lcm_full_HBM(void)
{
	char *envp[] = { "TRAN_FULL_HBM_EVENT=FULL_HBM_SET", NULL };

	fp_info("lcm start setting HBM and prepare to notify fp HAL by uevent\n");
	kobject_uevent_env(&g_tran_fp_datap->spi->dev.kobj, KOBJ_CHANGE, envp);
}
EXPORT_SYMBOL(tran_fasync_for_lcm_full_HBM);

void yxy_test_func(void)
{
}
EXPORT_SYMBOL(yxy_test_func);

static void tran_netlink_recv(struct sk_buff *skb)
{
	struct nlmsghdr *nlh;
	char msg[0x80] = {};

	skb_get(skb);
	if (skb->len < NLMSG_HDRLEN) {
		fp_err("[%s] data len incorrect\n\n", __func__);
		kfree_skb(skb);
		return;
	}
	nlh = nlmsg_hdr(skb);
	memcpy(msg, nlmsg_data(nlh), min_t(u32, skb->len - NLMSG_HDRLEN, sizeof(msg) - 1));
	if (g_fp_name_flg == FP_VENDOR_GOODIX ||
	    (g_fp_name_flg == FP_VENDOR_SILEAD && strlen(msg) == 2 &&
	     msg[0] == 'F' && msg[1] == 'P'))
		tran_fp_pid = nlh->nlmsg_pid;
	fp_dbg("[%s]nlh->nlmsg_pid = %d,  pid = %d, msg = %s\n\n", __func__,
	       nlh->nlmsg_pid, tran_fp_pid, msg);
	kfree_skb(skb);
}

static int tran_netlink_init(struct tran_fp_data *d)
{
	struct netlink_kernel_cfg cfg = { .input = tran_netlink_recv };

	d->nl_sk = netlink_kernel_create(&init_net, TRAN_NETLINK_PROTO, &cfg);
	if (!d->nl_sk) {
		fp_err(" netlink create failed\n\n");
		return -1;
	}
	fp_info(" netlink create success\n\n");
	return 0;
}

void tran_netlink_send(struct tran_fp_data *d, u8 msg)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;

	if (!d || !d->nl_sk) {
		fp_err("[%s] invalid socket\n\n", __func__);
		return;
	}
	if (!tran_fp_pid) {
		fp_err("[%s] invalid PID\n\n", __func__);
		return;
	}

	skb = alloc_skb(NLMSG_SPACE(16), GFP_ATOMIC);
	if (!skb)
		return;
	nlh = nlmsg_put(skb, 0, 0, 0, 16, 0);
	if (!nlh) {
		fp_err("[%s] nlmsg_put() failed\n\n", __func__);
		kfree_skb(skb);
		return;
	}
	NETLINK_CB(skb).dst_group = 0;
	*(u8 *)nlmsg_data(nlh) = msg;
	if (netlink_unicast(d->nl_sk, skb, tran_fp_pid, MSG_DONTWAIT) < 0)
		fp_err("[%s] send failed\n\n", __func__);
}

static int tran_netlink_destroy(struct tran_fp_data *d)
{
	if (!d->nl_sk) {
		fp_err(" no netlink socket yet\n\n");
		return -1;
	}
	netlink_kernel_release(d->nl_sk);
	d->nl_sk = NULL;
	return 0;
}

/* ------------------------------------------------------------------ */
/* sysfs: /sys/kernel/tran_fp/{vendor_name,ic_name}                   */
/* ------------------------------------------------------------------ */

static ssize_t ic_name_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	ssize_t n;

	mutex_lock(&ic_name_lock);
	n = sprintf(buf, "%s\n", g_tran_fp_datap->ic_name);
	mutex_unlock(&ic_name_lock);
	return n;
}

static ssize_t ic_name_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	mutex_lock(&ic_name_lock);
	fp_info("[%s]has not been implemented.\n\n", __func__);
	mutex_unlock(&ic_name_lock);
	return count;
}

static ssize_t vendor_name_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	ssize_t n;

	mutex_lock(&vendor_name_lock);
	n = sprintf(buf, "%s\n", g_tran_fp_datap->tee_name);
	mutex_unlock(&vendor_name_lock);
	return n;
}

static ssize_t vendor_name_store(struct kobject *kobj, struct kobj_attribute *attr,
				 const char *buf, size_t count)
{
	mutex_lock(&vendor_name_lock);
	fp_info("[%s]has not been implemented.\n\n", __func__);
	mutex_unlock(&vendor_name_lock);
	return count;
}

static struct kobj_attribute vendor_name_attr = __ATTR(vendor_name, 0664, vendor_name_show, vendor_name_store);
static struct kobj_attribute ic_name_attr = __ATTR(ic_name, 0664, ic_name_show, ic_name_store);

static struct attribute *vendor_attrs[] = {
	&vendor_name_attr.attr,
	&ic_name_attr.attr,
	NULL,
};

static const struct attribute_group vendor_attr_group = {
	.attrs = vendor_attrs,
};

/* ------------------------------------------------------------------ */
/* file operations                                                     */
/* ------------------------------------------------------------------ */

static int tran_fp_open(struct inode *inode, struct file *filp)
{
	struct tran_fp_data *d;
	int status = -ENXIO;

	fp_info("entered!\n");
	mutex_lock(&device_list_lock);
	list_for_each_entry(d, &device_list, device_entry) {
		if (d->devt != inode->i_rdev)
			continue;
		status = 0;
		break;
	}
	if (status) {
		fp_info("tran_fp_datap: nothing for minor %d\n\n", iminor(inode));
		goto out;
	}
	if (!d->tx_buf) {
		d->tx_buf = kmalloc(bufsiz, GFP_KERNEL | __GFP_ZERO);
		if (!d->tx_buf) {
			fp_err("open no memory\n\n");
			status = -ENOMEM;
			goto out;
		}
	}
	d->fp_opened = true;
	d->users++;
	filp->private_data = d;
	nonseekable_open(inode, filp);
out:
	mutex_unlock(&device_list_lock);
	return status;
}

static int tran_fp_fasync(int fd, struct file *filp, int mode)
{
	struct tran_fp_data *d = g_tran_fp_datap;

	fp_info("enter, mode = %#08x\n\n", mode);
	return fasync_helper(fd, filp, mode, &d->async);
}

static int tran_fp_release(struct inode *inode, struct file *filp)
{
	struct tran_fp_data *d;
	int ret = 0;

	fp_info("entered!\n");
	mutex_lock(&device_list_lock);
	d = filp->private_data;
	filp->private_data = NULL;
	d->users--;
	if (!d->users) {
		d->ops.disable_irq(d);
		kfree(d->tx_buf);
		d->tx_buf = NULL;
	}
	d->fp_opened = false;
	mutex_unlock(&device_list_lock);

	if (g_fp_name_flg == FP_VENDOR_FOCALTECH)
		ret = tran_fp_fasync(-1, filp, 0);
	return ret;
}

static __poll_t tran_fp_poll(struct file *filp, poll_table *wait)
{
	struct tran_fp_data *d = g_tran_fp_datap;

	poll_wait(filp, &d->wq_irq_return, wait);

	if (d->cancel == 1) {
		fp_info(" chipone cancle\n\n");
		d->cancel = 0;
		return EPOLLERR;
	}

	if (d->irq_state == 0) {
		int sync = d->cdf_sign_sync;

		if (sync != 0) {
			__poll_t mask = 0;

			if (sync == 2) {
				fp_info(" cdfinger sign_sync 2\n\n");
				mask = EPOLLOUT;
			} else if (sync == 1) {
				fp_info(" cdfinger sign_sync 1\n\n");
				mask = EPOLLIN | EPOLLPRI;
			}
			d->cdf_sign_sync = 0;
			return mask;
		}
		if (d->egis_irq_flag == 0) {
			if (d->egis_abort == 1) {
				d->egis_abort = 0;
				return EPOLLRDHUP;
			}
			return 0;
		}
		fp_info("egis get irq\n\n");
		return EPOLLIN | EPOLLRDNORM;
	}

	if (d->irq_state == 2) {
		fp_info("chipone get fp on notify\n\n");
		return EPOLLIN | EPOLLOUT;
	}
	fp_info("chipone get irq\n\n");
	return EPOLLIN | EPOLLRDNORM;
}

static long tran_fp_compat_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	return tran_fp_ioctl(filp, cmd, arg);
}

static const struct file_operations tran_fp_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = tran_fp_ioctl,
	.compat_ioctl = tran_fp_compat_ioctl,
	.open = tran_fp_open,
	.release = tran_fp_release,
	.poll = tran_fp_poll,
	.fasync = tran_fp_fasync,
	.llseek = noop_llseek,
};

/* ------------------------------------------------------------------ */
/* spi driver                                                          */
/* ------------------------------------------------------------------ */

static void tran_fp_ops_init(struct tran_fp_data *d)
{
	d->ops.power_onoff = tran_fp_power_onoff;
	d->ops.power_init = tran_fp_power_init;
	d->ops.open_clock = tran_fp_open_clock;
	d->ops.close_clock = tran_fp_close_clock;
	d->ops.reset_sensor = tran_fp_reset_sensor;
	d->ops.shutdown_sensor = tran_fp_shutdown_sensor;
	d->ops.enable_irq = tran_fp_enable_irq;
	d->ops.disable_irq = tran_fp_disable_irq;
}

static void tran_fp_probe_fail_cleanup(struct tran_fp_data *d)
{
	if (d->pinctrl) {
		devm_pinctrl_put(d->pinctrl);
		d->pinctrl = NULL;
	}
	d->ops.power_init(d, false);
}

static int tran_fp_probe(struct spi_device *spi)
{
	struct tran_fp_data *d;
	struct kobject *parent = NULL;
	int ret;

	fp_info("enter\n");
	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d) {
		fp_err("no enough mem for tran_fp_datap!\n");
		return -ENOMEM;
	}
	d->spi = spi;
	g_tran_fp_datap = d;
	spi->bits_per_word = 8;
	spi->max_speed_hz = 4000000;
	spi->mode = 0;

	d->misc.minor = TRAN_FP_MISC_MINOR;
	d->misc.fops = &tran_fp_fops;
	/* module loads after the "on fs" chmod/chown in vendor.fpsensor.rc, so make the node usable by uid system directly */
	d->misc.mode = 0666;

	if (!d->tx_buf) {
		d->tx_buf = kmalloc(bufsiz, GFP_KERNEL);
		if (!d->tx_buf) {
			ret = -ENOMEM;
			goto err_free;
		}
	}

	ret = tran_fp_parse_dts_file(d);
	if (ret < 0) {
		fp_err(" tran_fp_parse_dts_file failed\n");
		tran_fp_probe_fail_cleanup(d);
		goto err_free;
	}

	tran_fp_ops_init(d);
	ret = tran_fp_resource_init(d);
	if (ret < 0)
		goto err_wq;

	if (d->pwr_mode != TFP_PWR_NONE) {
		ret = d->ops.power_init(d, true);
		if (ret < 0) {
			fp_err("power init failed! err=%d\n", ret);
			goto err_res;
		}
		ret = d->ops.power_onoff(d, true);
		if (ret < 0) {
			fp_err("power on failed! err=%d\n", ret);
			goto err_res;
		}
		usleep_range(12000, 13250);
	}

	d->ops.open_clock(d);
	ret = tran_get_fp_sensor_chip_id(d);
	if (ret < 0) {
		fp_err(" tran_get_fp_sensor_chip_id failed\n");
		/* No sensor: switch the SPI clock off, it blocks the deepest SoC suspend state. */
		d->ops.close_clock(d);
		goto err_res;
	}

	fp_sys_kobj = kobject_create_and_add("tran_fp", kernel_kobj);
	if (!fp_sys_kobj) {
		fp_err("%s, Failed to create /sys/kernel/tran_fp dir\n\n", __func__);
		ret = -ENOMEM;
		goto err_vendor;
	}
	ret = sysfs_create_group(fp_sys_kobj, &vendor_attr_group);
	if (ret) {
		fp_err("%s, Failed to create /sys/kernel/tran_fp/vendor_name node\n\n", __func__);
		goto err_kobj;
	}

	ret = misc_register(&d->misc);
	if (ret < 0) {
		fp_err(" misc_register failed\n");
		goto err_group;
	}
	d->devt = MKDEV(MISC_MAJOR, d->misc.minor);

	mutex_lock(&device_list_lock);
	list_add(&d->device_entry, &device_list);
	mutex_unlock(&device_list_lock);

	if (d->vendor_sysfs) {
		if (g_fp_name_flg == FP_VENDOR_FPC && d->pdev)
			parent = &d->pdev->dev.kobj;
		else if (g_fp_name_flg == FP_VENDOR_GOODIX)
			parent = &d->spi->dev.kobj;
		else if (g_fp_name_flg == FP_VENDOR_SUNWAVE)
			parent = &d->misc.this_device->kobj;
		if (parent) {
			ret = sysfs_create_group(parent, d->vendor_sysfs);
			if (ret < 0) {
				fp_err(" sysfs_create_group failed\n");
				goto err_list;
			}
		}
	}

	ret = d->ops.proc_init ? d->ops.proc_init(d) : 0;
	if (ret < 0) {
		fp_err(" tran_proc_init failed\n");
		goto err_sysfs;
	}

	ret = tran_fp_input_init();
	if (ret < 0) {
		fp_err(" tran_fp_input_init failed\n");
		goto err_proc;
	}

	if (d->pinctrl && pinctrl_select_state(d->pinctrl, d->irq_active))
		fp_err("[tran]cannot set irq pinctrl state, rc = %d \n\n", -EINVAL);
	if (d->ops.irq_init) {
		ret = d->ops.irq_init();
		if (ret < 0) {
			fp_err(" tran_fp_irq_init failed\n");
			goto err_input;
		}
	}

	ret = tran_netlink_init(d);
	if (ret) {
		fp_err(" tran_netlink_init failed\n");
		ret = -1;
		if (d->irq && g_tran_fp_req_irq_times == 1) {
			free_irq(d->irq, d);
			d->irq_enabled = false;
			g_tran_fp_req_irq_times = 0;
		}
		goto err_input;
	}

	if (d->nb.notifier_call) {
		mtk_disp_notifier_register("FINGERPRINT", &d->nb);
		d->nb_registered = true;
	}
	d->screen_on = 1;
	d->fpc_wakeup_enable = 0;
	d->fw_info = 0;
	d->cdf_screen_on = 1;
	d->fpc_ic_exist = 1;
	d->driver_inited = false;

	fp_info("%s success! \n\n", __func__);
	spi_set_drvdata(spi, d);
	d->ops.close_clock(d);
	return 0;

err_input:
	input_unregister_device(d->input);
	d->input = NULL;
err_proc:
	if (d->ops.proc_deinit)
		d->ops.proc_deinit(d);
err_sysfs:
	if (d->vendor_sysfs && parent)
		sysfs_remove_group(parent, d->vendor_sysfs);
err_list:
	mutex_lock(&device_list_lock);
	list_del(&d->device_entry);
	mutex_unlock(&device_list_lock);
	misc_deregister(&d->misc);
err_group:
	sysfs_remove_group(fp_sys_kobj, &vendor_attr_group);
err_kobj:
	kobject_del(fp_sys_kobj);
err_vendor:
	if (g_fp_name_flg == FP_VENDOR_FPC)
		platform_driver_unregister(tran_fp_platform_driver_ptr());
	else if (g_fp_name_flg == FP_VENDOR_CDFINGER) {
		kthread_stop(d->cdf_thread);
		del_timer(&d->cdf_timer);
	}
	d->ops.close_clock(d);
err_res:
	tran_fp_probe_fail_cleanup(d);
err_wq:
	d->ops.power_onoff(d, false);
err_free:
	kfree(d->tx_buf);
	kfree(d);
	g_tran_fp_datap = NULL;
	return ret;
}

static void tran_fp_remove(struct spi_device *spi)
{
	struct tran_fp_data *d = spi_get_drvdata(spi);
	struct kobject *parent = NULL;
	int ret;

	fp_info(" entered!\n\n");
	d->ops.disable_irq(d);
	tran_netlink_destroy(d);
	if (d->irq && g_tran_fp_req_irq_times == 1) {
		free_irq(d->irq, d);
		d->irq_enabled = false;
		g_tran_fp_req_irq_times = 0;
	}
	input_unregister_device(d->input);
	d->input = NULL;
	if (d->ops.proc_deinit)
		d->ops.proc_deinit(d);

	if (d->vendor_sysfs) {
		if (g_fp_name_flg == FP_VENDOR_FPC && d->pdev)
			parent = &d->pdev->dev.kobj;
		else if (g_fp_name_flg == FP_VENDOR_GOODIX)
			parent = &d->spi->dev.kobj;
		else if (g_fp_name_flg == FP_VENDOR_SUNWAVE)
			parent = &d->misc.this_device->kobj;
		if (parent)
			sysfs_remove_group(parent, d->vendor_sysfs);
	}
	misc_deregister(&d->misc);
	sysfs_remove_group(fp_sys_kobj, &vendor_attr_group);
	kobject_del(fp_sys_kobj);
	devm_pinctrl_put(d->pinctrl);
	d->pinctrl = NULL;

	spin_lock_irq(&d->lock);
	d->spi = NULL;
	spi_set_drvdata(spi, NULL);
	spin_unlock_irq(&d->lock);

	ret = d->ops.power_onoff(d, false);
	if (ret < 0)
		fp_err("power off failed! err=%d\n\n", ret);
	{
		int val;

		tran_fp_get_power_val(d, &val);
	}
	ret = d->ops.power_init(d, false);
	if (ret < 0)
		fp_err("power deinit failed! err=%d\n", ret);

	if (d->wq) {
		destroy_workqueue(d->wq);
		d->wq = NULL;
	}
	wakeup_source_unregister(d->ws);
	wakeup_source_unregister(d->sil_ws);

	mutex_lock(&device_list_lock);
	list_del(&d->device_entry);
	mutex_unlock(&device_list_lock);

	if (g_fp_name_flg == FP_VENDOR_EGIS)
		del_timer_sync(&d->egis_timer);

	kfree(d->tx_buf);
	d->tx_buf = NULL;
	kfree(d);
}

static int tran_fp_suspend(struct device *dev)
{
	fp_info(" entering \n");
	return 0;
}

static int tran_fp_resume(struct device *dev)
{
	fp_info(" entering \n");
	return 0;
}

static SIMPLE_DEV_PM_OPS(tran_fp_pm_ops, tran_fp_suspend, tran_fp_resume);

static const struct of_device_id tran_of_match[] = {
	{ .compatible = "tran_fp", },
	{},
};
MODULE_DEVICE_TABLE(of, tran_of_match);

static const struct spi_device_id tran_id_table[] = {
	{ "tran_fp", 0 },
	{},
};
MODULE_DEVICE_TABLE(spi, tran_id_table);

static struct spi_driver tran_fp_driver = {
	.driver = {
		.name = "tran_fp",
		.owner = THIS_MODULE,
		.pm = &tran_fp_pm_ops,
		.of_match_table = tran_of_match,
	},
	.id_table = tran_id_table,
	.probe = tran_fp_probe,
	.remove = tran_fp_remove,
};

/* FPC needs a platform device as well (irq is requested on it) */
static int tran_fp_platform_probe(struct platform_device *pdev)
{
	fp_info("enter\n");
	g_tran_fp_datap->pdev = pdev;
	return 0;
}

static void tran_fp_platform_remove(struct platform_device *pdev)
{
	fp_info(" entered!\n\n");
}

static const struct of_device_id tran_of_plat_match[] = {
	{ .compatible = "tran_fp", },
	{},
};
MODULE_DEVICE_TABLE(of, tran_of_plat_match);

static struct platform_driver tran_fp_platform_driver = {
	.driver = {
		.name = "tran_fp",
		.of_match_table = tran_of_plat_match,
	},
	.probe = tran_fp_platform_probe,
	.remove = tran_fp_platform_remove,
};

struct platform_driver *tran_fp_platform_driver_ptr(void)
{
	return &tran_fp_platform_driver;
}

static int __init tran_fp_init(void)
{
	int ret;

	fp_info("entered!\n");
	ret = spi_register_driver(&tran_fp_driver);
	if (ret < 0)
		fp_err("tran platform/spi driver register failed!\n");
	return ret;
}

static void __exit tran_fp_exit(void)
{
	fp_info("entered!\n");
	if (g_fp_name_flg == FP_VENDOR_FPC)
		platform_driver_unregister(&tran_fp_platform_driver);
	spi_unregister_driver(&tran_fp_driver);
}

module_init(tran_fp_init);
module_exit(tran_fp_exit);
MODULE_DESCRIPTION("User mode SPI device interface");
MODULE_LICENSE("GPL");
