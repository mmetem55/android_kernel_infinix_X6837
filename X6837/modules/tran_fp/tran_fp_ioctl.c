// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion unified fingerprint driver: ioctl entry. The HAL of each
 * supported vendor (Goodix, Sunwave/Fortsense, Chipone, Cdfinger, FPC,
 * Focaltech, Silead, OXI, Egis) uses its own command set; all of them are
 * handled here.
 */
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/interrupt.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/proc_fs.h>
#include <linux/uaccess.h>
#include <linux/netlink.h>
#include <net/sock.h>
#include <linux/input.h>

#include "tran_fp.h"

u8 tran_fp_android_version;
#define SF_HW_INFO_SIZE 0x160

static int fp_reset(struct tran_fp_data *d)
{
	return d->ops.reset_sensor(d, d->reset_low_us, d->reset_high_us);
}

static int fp_get_user(void *dst, const void __user *src, size_t n)
{
	return copy_from_user(dst, src, n) ? -EFAULT : 0;
}

static int fp_put_user_buf(void __user *dst, const void *src, size_t n)
{
	return copy_to_user(dst, src, n) ? -EFAULT : 0;
}

static int fp_report_press_release(struct tran_fp_data *d, u32 key)
{
	struct tran_fp_key_event ev = { .key = key, .value = 1 };

	tran_fp_report_key_nav_event(d->input, &ev);
	ev.value = 0;
	tran_fp_report_key_nav_event(d->input, &ev);
	return 0;
}

/* generic "report this key event" with the vendor mapping applied */
static int fp_report_mapped(struct tran_fp_data *d, struct tran_fp_key_event *ev,
			    int (*adjust)(struct tran_fp_key_event *, unsigned int),
			    unsigned int cmd)
{
	if (adjust)
		adjust(ev, cmd);
	return tran_fp_report_key_nav_event(d->input, ev);
}

static int fp_power_on(struct tran_fp_data *d)
{
	int v;

	d->ops.power_init(d, true);
	d->ops.power_onoff(d, true);
	tran_fp_get_power_val(d, &v);
	return 0;
}

static int fp_power_off(struct tran_fp_data *d)
{
	int v;

	d->ops.power_onoff(d, false);
	tran_fp_get_power_val(d, &v);
	d->ops.power_init(d, false);
	return 0;
}

/* ---- Goodix ---- */

static int gf_init(struct tran_fp_data *d, void __user *arg)
{
	u8 nl = TRAN_NETLINK_PROTO;
	int ret;

	fp_info(" GF_IOC_INIT gf init======\n\n");
	fp_dbg(" Linux Version %s\n\n", "V1.01.04");
	if (fp_put_user_buf(arg, &nl, 1))
		return -EFAULT;
	if (d->gf_inited) {
		fp_info(" system re-started======\n\n");
		return 0;
	}
	ret = request_threaded_irq(d->irq, NULL, gf_irq, IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				   "goodix_fp_irq", d);
	if (ret) {
		fp_err(" irq thread request failed, retval=%d\n\n", ret);
		return ret;
	}
	fp_info(" irq thread request success!\n\n");
	g_tran_fp_req_irq_times = 1;
	ret = irq_set_irq_wake(d->irq, 1);
	if (ret < 0) {
		fp_err(" enable_irq_wake failed , retval = %d \n\n", ret);
		free_irq(d->irq, d);
		return ret;
	}
	fp_info(" enable_irq_wake successful======\n\n");
	d->irq_enabled = true;
	d->ops.disable_irq(d);
	if (!d->nb_registered) {
		fp_info(" register lcm callback\n");
		ret = mtk_disp_notifier_register("FINGERPRINT", &d->nb);
		if (ret)
			fp_info("mtk_disp_notifier_register failed:%d\n\n", ret);
		d->nb_registered = true;
	}
	d->gf_irq_cnt = 0;
	d->gf_inited = true;
	fp_info(" gf init finished======\n\n");
	return 0;
}

static int gf_exit(struct tran_fp_data *d)
{
	fp_info(" GF_IOC_EXIT ======\n\n");
	d->ops.disable_irq(d);
	if (d->irq && g_tran_fp_req_irq_times == 1) {
		free_irq(d->irq, d);
		g_tran_fp_req_irq_times = 0;
		d->irq_enabled = false;
	}
	if (d->nb_registered) {
		fp_info(" unregister lcm callback\n");
		d->nb_registered = false;
	}
	d->gf_inited = false;
	fp_info(" gf exit finished ======\n\n");
	return 0;
}

static int gf_remove(struct tran_fp_data *d)
{
	struct device *dev;

	fp_info(" GF_IOC_REMOVE ======\n\n");
	if (d->nl_sk) {
		netlink_kernel_release(d->nl_sk);
		d->nl_sk = NULL;
	} else {
		fp_err(" no netlink socket yet\n\n");
	}

	mutex_lock(&d->release_lock);
	if (!d->input) {
		mutex_unlock(&d->release_lock);
		return 0;
	}
	input_unregister_device(d->input);
	d->input = NULL;
	mutex_unlock(&d->release_lock);

	dev = &d->spi->dev;
	if (d->vendor_sysfs)
		sysfs_remove_group(&dev->kobj, d->vendor_sysfs);
	misc_deregister(&d->misc);
	list_del(&d->device_entry);
	fp_power_off(d);
	d->ops.power_init(d, false);
	d->ops.close_clock(d);
	mutex_lock(&d->release_lock);
	kfree(d->tx_buf);
	d->tx_buf = NULL;
	mutex_unlock(&d->release_lock);
	dev_set_drvdata(dev, NULL);
	d->spi = NULL;
	fp_info(" GF_IOC_REMOVE leave======\n\n");
	return 0;
}

/* ---- Focaltech ---- */

static int ff_init_driver(struct tran_fp_data *d)
{
	int ret;

	fp_info(" ======FF_IOC_INIT_DRIVER======\n");
	if (d->driver_inited) {
		fp_info(" ======driver inited already======\n");
		return 0;
	}
	ret = request_threaded_irq(d->irq, ff_ctl_device_irq, NULL,
				   IRQF_TRIGGER_RISING | IRQF_ONESHOT, "ff_irq", d);
	if (ret) {
		fp_err("request_irq(..) = %d.\n", ret);
		return ret;
	}
	g_tran_fp_req_irq_times = 1;
	ret = irq_set_irq_wake(d->irq, 1);
	if (ret) {
		fp_err("enable_irq_wake(%d) = %d.\n", d->irq, ret);
		free_irq(d->irq, d);
		return ret;
	}
	fp_info(" enable_irq_wake successful======\n\n");
	d->irq_enabled = true;

	if (ff_g_config && ff_g_config->no_spi_master) {
		fp_err("there is no spi master controller on bus #%d.\n", ff_g_config->spi_bus);
		ret = irq_set_irq_wake(d->irq, 0);
		if (ret)
			fp_err("disable_irq_wake(%d) = %d.\n", d->irq, ret);
		free_irq(d->irq, d);
		return -ENODEV;
	}

	ret = focaltech_customize_input_init(d);
	if (ret)
		fp_err("focaltech_customize_input_init() = %d.\n", ret);
	d->ops.open_clock(d);

	if (!d->nb_registered) {
		ret = mtk_disp_notifier_register("FINGERPRINT", &d->nb);
		if (ret) {
			fp_err("mtk_disp_notifier_register failed, retval = %d.\n", ret);
			return ret;
		}
		d->nb_registered = true;
	}
	d->driver_inited = true;
	return 0;
}

static int ff_free_driver(struct tran_fp_data *d)
{
	int ret;

	fp_info(" ======FF_IOC_FREE_DRIVER======\n");
	if (!d->driver_inited)
		return 0;
	if (d->nb_registered)
		d->nb_registered = false;
	d->ops.close_clock(d);
	if (d->input) {
		input_unregister_device(d->input);
		d->input = NULL;
	}
	if (d->pinctrl) {
		devm_pinctrl_put(d->pinctrl);
		d->pinctrl = NULL;
	}
	if (d->irq) {
		ret = irq_set_irq_wake(d->irq, 0);
		if (ret)
			fp_err("disable_irq_wake(%d) = %d.\n", d->irq, ret);
		free_irq(d->irq, d);
		d->irq = -1;
		d->driver_inited = false;
		return 0;
	}
	d->driver_inited = false;
	return 0;
}

/* ---- Silead ---- */

static int sil_reset(struct tran_fp_data *d, void __user *arg)
{
	u8 delay = 2;
	u32 low, high;

	fp_info(" silead chip reset, delay = %d on start\n\n", delay);
	if (arg && copy_from_user(&delay, arg, 1))
		return -EFAULT;
	fp_info(" delay = %d after confluence of user space\n\n", delay);

	if (!d->power_on) {
		d->ops.power_init(d, true);
		d->ops.power_onoff(d, true);
		d->power_on = 1;
	}
	d->sil_resetting = 1;
	low = delay ? delay * 1000 : 5000;
	high = delay ? delay * 1000 : 3000;
	if (!d->irq_enabled && !d->sil_irq_freed) {
		d->ops.enable_irq(d);
		d->ops.reset_sensor(d, low, high);
		d->ops.disable_irq(d);
	} else {
		d->ops.reset_sensor(d, low, high);
	}
	d->sil_resetting = 0;
	return 0;
}

static int sil_init(struct tran_fp_data *d, void __user *arg)
{
	int ret;

	fp_info(" silead chip init command\n\n");
	if (!d->sil_users) {
		d->sil_irq_freed = 0;
		if (!d->power_on) {
			d->ops.power_init(d, true);
			d->ops.power_onoff(d, true);
			d->power_on = 1;
		}
		ret = request_threaded_irq(d->irq, silfp_irq_handler, NULL, IRQF_TRIGGER_RISING,
					   "silfp", d);
		if (ret < 0) {
			fp_err(" Failed to request_irq (%d), retval = %d\n", d->irq, ret);
			return -ENODEV;
		}
		g_tran_fp_req_irq_times = 1;
		fp_info(" Enable_irq_wake.\n\n");
		ret = irq_set_irq_wake(d->irq, 1);
		if (ret < 0) {
			fp_err(" enable_irq_wake failed , retval = %d \n\n", ret);
			free_irq(d->irq, d);
			return ret;
		}
		fp_info(" enable_irq_wake successful======\n\n");
		d->irq_enabled = true;
		d->ops.disable_irq(d);
		if (!d->input) {
			ret = tran_fp_input_init();
			if (ret) {
				fp_err(" Filed to init input, retval = %d\n", ret);
				return ret;
			}
		}
		d->sil_users = 1;
		*(u16 *)&silfp_dev_init_d[2] = 0x1000;
		if (d->sil_info[0]) {
			silfp_dev_init_d[1] = d->sil_info[0];
			*(u16 *)&silfp_dev_init_d[2] = (d->sil_info[1] & 0xfff) | 0x1000;
			*(u32 *)&silfp_dev_init_d[4] = d->sil_info[2];
		}
		if (copy_to_user(arg, silfp_dev_init_d, sizeof(silfp_dev_init_d)))
			return -EFAULT;
		fp_info(" silead chip init success\n\n");
		return 0;
	}
	d->sil_users++;
	if (copy_to_user(arg, silfp_dev_init_d, sizeof(silfp_dev_init_d)))
		return -EFAULT;
	fp_dbg(" dev already init(%d).\n\n", d->sil_users);
	return 0;
}

static int sil_deinit(struct tran_fp_data *d)
{
	fp_info(" silead chip deinit command\n\n");
	if (d->sil_users) {
		d->sil_users--;
		if (!d->sil_users) {
			fp_dbg(" no more users, free GPIOs\n\n");
			if (!d->sil_irq_freed) {
				d->ops.disable_irq(d);
				free_irq(d->irq, d);
				d->sil_irq_freed = 1;
			}
			gpiod_direction_input(gpio_to_desc(d->irq_gpio));
			d->reset_gpio = 0;
			d->irq_gpio = 0;
			if (d->input) {
				input_unregister_device(d->input);
				d->input = NULL;
			}
			if (d->power_on == 1) {
				d->ops.power_onoff(d, false);
				d->ops.power_init(d, false);
				d->power_on = 0;
			}
			if (d->sil_proc) {
				remove_proc_entry("fp_id", NULL);
				d->sil_proc = NULL;
			}
		}
		tran_netlink_send(d, TFP_MSG_SILEAD_DEINIT);
	}
	fp_info(" silead chip deinit success\n\n");
	return 0;
}

static int sil_set_kmap(struct tran_fp_data *d, void __user *arg)
{
	int i, ret;

	fp_info(" silead set kmap\n\n");
	if (!arg)
		return -EFAULT;
	if (copy_from_user(d->sil_kmap, arg, 0x12)) {
		fp_err(" silead [IOC_SET_KMAP] copy_from fail\n\n");
		return -EFAULT;
	}
	if (d->input)
		input_unregister_device(d->input);
	for (i = 0; i < 16; i++)
		if (d->sil_kmap[i])
			__set_bit(d->sil_kmap[i], d->input->keybit);
	ret = input_register_device(d->input);
	if (ret) {
		fp_err(" silead input_register_device(..) = %d.\n\n", ret);
		input_free_device(d->input);
		d->input = NULL;
		return -ENODEV;
	}
	return 0;
}

static int sil_user_flag(void __user *arg, u8 val)
{
	return fp_put_user_buf(arg, &val, 1);
}

/* ---- Egis ---- */

struct egis_ioc {
	u32 f0;
	u32 f1;
	u32 f2;
	u32 f3;
};

static int egis_ioctl(struct tran_fp_data *d, unsigned int cmd, void __user *arg)
{
	struct egis_ioc data = {};
	int ret;

	switch (cmd) {
	case 4:
		fp_info(" ======EGIS_FP_SENSOR_RESET======\n");
		return fp_reset(d);
	case 5:
		fp_info(" ======EGIS_FP_POWER_ONOFF======\n");
		if (fp_get_user(&data, arg, sizeof(data))) {
			fp_err("Failed to copy from user to kernel\n\n");
			return -EFAULT;
		}
		if (!data.f3) {
			if (d->power_on != 1)
				return 0;
			d->ops.power_onoff(d, false);
			d->ops.power_init(d, false);
			{
				int v;

				tran_fp_get_power_val(d, &v);
			}
			usleep_range(3000, 3350);
			d->power_on = 0;
		} else {
			int v;

			if (d->power_on)
				return 0;
			d->ops.power_init(d, true);
			d->ops.power_onoff(d, true);
			tran_fp_get_power_val(d, &v);
			usleep_range(3000, 3350);
			d->power_on = 1;
		}
		return 0;
	case 6:
		fp_info(" ======EGIS_FP_SET_SPI_CLOCK======\n");
		if (fp_get_user(&data, arg, sizeof(data))) {
			fp_err("Failed to copy from user to kernel\n\n");
			return -EFAULT;
		}
		d->egis_spi_clk = data.f0 * 1000000;
		fp_info("set clk speed %d\n", d->egis_spi_clk);
		return 0;
	case 7:
		fp_info(" ======EGIS_FP_RESET_SET======\n");
		if (fp_get_user(&data, arg, sizeof(data))) {
			fp_err("Failed to copy from user to kernel\n\n");
			return -EFAULT;
		}
		if (!d->pinctrl)
			return 0;
		if (!data.f0) {
			ret = pinctrl_select_state(d->pinctrl, d->reset_low);
			usleep_range(3000, 3350);
		} else {
			ret = pinctrl_select_state(d->pinctrl, d->reset_high);
			usleep_range(12000, 13250);
		}
		return ret;
	case 8:
		fp_info(" ======EGIS_FP_WAKELOCK_ENABLE======\n");
		pm_stay_awake(&d->spi->dev);
		return 0;
	case 9:
		fp_info(" ======EGIS_FP_WAKELOCK_DISABLE======\n");
		pm_relax(&d->spi->dev);
		return 0;
	case 0x11:
		fp_info(" ======EGIS_FP_GET_RESOURCE======\n");
		if (d->driver_inited)
			return 0;
		if (d->power_on == 1) {
			d->ops.power_onoff(d, false);
			d->ops.power_init(d, false);
			d->power_on = 0;
		}
		d->ops.shutdown_sensor(d);
		d->pinctrl = devm_pinctrl_get(&d->spi->dev);
		if (IS_ERR(d->pinctrl)) {
			fp_err("devm_pinctrl_get failed!\n");
			ret = PTR_ERR(d->pinctrl);
			d->pinctrl = NULL;
			return ret;
		}
		ret = pinctrl_select_state(d->pinctrl, d->spi_default);
		if (ret)
			fp_err(" pinctrl select spi default mode failed!\n");
		else
			fp_info("[tran] set spi default state success!\n");
		d->driver_inited = true;
		return ret;
	case 0x12:
		fp_info(" ======EGIS_FP_FREE_RESOURCE======\n");
		if (!d->driver_inited)
			return 0;
		if (g_tran_fp_req_irq_times == 1) {
			if (d->egis_irq_en == 1) {
				disable_irq_nosync(d->irq);
				d->egis_irq_en = 0;
			}
			free_irq(d->irq, d);
			g_tran_fp_req_irq_times = 0;
		}
		d->ops.close_clock(d);
		if (d->spi_gpio && pinctrl_select_state(d->pinctrl, d->spi_gpio))
			fp_err(" pinctrl select spi gpio mode failed!\n");
		d->ops.shutdown_sensor(d);
		usleep_range(1000, 1150);
		if (d->power_on == 1) {
			d->ops.power_onoff(d, false);
			d->ops.power_init(d, false);
			d->power_on = 0;
		}
		usleep_range(3000, 3350);
		if (d->pinctrl) {
			devm_pinctrl_put(d->pinctrl);
			d->pinctrl = NULL;
		}
		d->driver_inited = false;
		return 0;
	case 0x21: {
		int v;

		fp_info(" ======EGIS_GET_IO_STUS======\n");
		tran_fp_get_power_val(d, &v);
		return 0;
	}
	case 0x31: {
		struct tran_fp_key_event ev;

		fp_info(" ======EGIS_SEND_NAVI_EVENT======\n");
		if (fp_get_user(&data, arg, sizeof(data))) {
			fp_err("Failed to copy from user to kernel\n\n");
			return -EFAULT;
		}
		ev.key = data.f0;
		ev.value = 1;
		egf_key_nav_adjust(&ev, 0x31);
		ev.value = 1;
		tran_fp_report_key_nav_event(d->input, &ev);
		ev.value = 0;
		tran_fp_report_key_nav_event(d->input, &ev);
		return 0;
	}
	case 0xa4:
		fp_info(" ======EGIS_INT_TRIGGER_INIT======\n");
		if (fp_get_user(&data, arg, sizeof(data))) {
			fp_err("Failed to copy from user to kernel\n\n");
			return -EFAULT;
		}
		return egisfp_interrupt_init(d, data.f0, data.f1, data.f2);
	case 0xa5:
		fp_info(" ======EGIS_INT_TRIGGER_CLOSE======\n");
		egisfp_interrupt_free(d);
		return 0;
	case 0xa8:
		fp_info(" ======EGIS_INT_TRIGGER_ABORT======\n");
		d->egis_irq_flag = 0;
		d->egis_abort = 1;
		wake_up(&d->wq_irq_return);
		return 0;
	case 0xaa:
		fp_info(" ======EGIS_FP_SPICLK_ENABLE======\n");
		d->ops.open_clock(d);
		return 0;
	case 0xab:
		fp_info(" ======EGIS_FP_SPICLK_DISABLE======\n");
		d->ops.close_clock(d);
		return 0;
	case 0xac:
		fp_info(" ======EGIS_DELETE_DEVICE_NODE======\n");
		return 0;
	case 0xad:
		fp_info(" ======EGIS_FP_SPIPIN_SETTING======\n");
		return d->pinctrl ? pinctrl_select_state(d->pinctrl, d->spi_default) : 0;
	case 0xae:
		fp_info(" ======EGIS_FP_SPIPIN_PULLLOW======\n");
		return (d->pinctrl && d->spi_gpio) ? pinctrl_select_state(d->pinctrl, d->spi_gpio) : 0;
	case 0xaf:
		fp_info(" ======EGIS_FP_FREE_GPIO======\n");
		return 0;
	case 0xb1:
		fp_info(" ======EGIS_FP_WAKELOCK_TIMEOUT_ENABLE======\n");
		if (fp_get_user(&data, arg, sizeof(data)) || !data.f0)
			data.f0 = 2000;
		fp_info(" data.int_mode = %d\n", data.f0);
		pm_wakeup_dev_event(&d->spi->dev, data.f0, false);
		return 0;
	case 0xb2:
		fp_info(" ======EGIS_FP_WAKELOCK_TIMEOUT_DISABLE======\n");
		return 0;
	case 0xb3:
		fp_info(" ======EGIS_GET_SCREEN_ONOFF======\n");
		data.f0 = d->cdf_screen_on;
		if (fp_put_user_buf(arg, &data, sizeof(data))) {
			fp_err("Failed to copy from kernel to user \n\n");
			return -EFAULT;
		}
		return 0;
	}
	return -ENOTTY;
}

static int cdf_ioctl(struct tran_fp_data *d, unsigned int cmd, unsigned long arg)
{
	switch (cmd) {
	case 0x4001fb00:
		fp_info(" ======CDFINGER_INIT======\n");
		return 0;
	case 0x4001fb01:
		fp_info(" ======CDFINGER_GETIMAGE======\n");
		return 0;
	case 0x4001fb02:
		fp_info(" ======CDFINGER_INITERRUPT_MODE======\n");
		d->cdf_sign_sync = 0;
		d->cdf_key_mode_legacy = 1;
		d->ops.reset_sensor(d, 2000, 2000);
		return cdfinger_mode_init(d, 2);
	case 0x4001fb03:
		fp_info(" ======CDFINGER_INITERRUPT_KEYMODE======\n");
		return cdfinger_mode_init(d, 4);
	case 0x4001fb04:
		fp_info(" ======CDFINGER_INITERRUPT_FINGERUPMODE======\n");
		return cdfinger_mode_init(d, 8);
	case 0x4001fb07:
		fp_info(" ======CDFINGER_SET_SPI_SPEED======\n");
		return 0;
	case 0x4001fb0a:
		fp_info(" ======CDFINGER_REPORT_KEY_LEGACY======\n");
		return cdfinger_report_key_legacy(d, arg & 0xff);
	case 0x4001fb0e:
		fp_info(" ======CCDFINGER_HW_RESET======\n");
		return d->ops.reset_sensor(d, (int)arg * 1000, (int)arg * 1000);
	case 0x4001fb10:
	case 0x4001fb1e:
		if (arg == 0) {
			fp_info(" ======CDFINGER_DISABLE_CLK======\n");
			d->ops.close_clock(d);
		} else if (arg == 1) {
			fp_info(" ======CDFINGER_ENABLE_CLK======\n");
			d->ops.open_clock(d);
		}
		return 0;
	case 0x4001fb1a:
		fp_info(" ======CDFINGER_WAKE_LOCK======\n");
		cdfinger_wake_lock(d, (int)arg);
		return 0;
	case 0x4001fb25:
		fp_info(" ======CDFINGER_NEW_KEYMODE======\n");
		d->cdf_key_mode_legacy = 0;
		return cdfinger_mode_init(d, 2);

	case 0xfb05:
		fp_info(" ======CDFINGER_RELEASE_WAKELOCK======\n");
		cdfinger_release_wakelock(d);
		return 0;
	case 0xfb06:
		fp_info(" ======CDFINGER_CHECK_INTERRUPT======\n");
		return 0;
	case 0xfb0b:
		fp_info(" ======CDFINGER_POWERDOWN======\n");
		return 0;
	case 0xfb0c:
		fp_info(" ======CDFINGER_ENABLE_IRQ======\n");
		d->ops.enable_irq(d);
		return 0;
	case 0xfb0d:
		fp_info(" ======CDFINGER_DISABLE_IRQ======\n");
		d->ops.disable_irq(d);
		return 0;
	case 0xfb0f:
		fp_info(" ======CDFINGER_GET_STATUS======\n");
		return d->cdf_screen_on;
	case 0xfb1f:
		fp_info(" ======CDFINGER_POLL_TRIGGER======\n");
		d->cdf_sign_sync = 2;
		wake_up(&d->wq_irq_return);
		return 0;
	}
	return -ENOTTY;
}

static long tran_fp_do_ioctl(struct tran_fp_data *d, unsigned int cmd, unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	struct tran_fp_key_event ev;
	u8 b;
	u32 v;
	int ret;

	/* ---- commands shared by all vendors ---- */
	switch (cmd) {
	case 0x4004670e:	/* TRAN_IOC_NAV_EVENT */
		fp_info(" TRAN_IOC_NAV_EVENT ======\n\n");
		if (fp_get_user(&ev.key, argp, 4)) {
			fp_err("Failed to copy nav event from user to kernel\n\n");
			return -EFAULT;
		}
		gf_key_nav_adjust(&ev, cmd);
		return fp_report_press_release(d, ev.key);
	case 0x40086709:	/* TRAN_IOC_INPUT_KEY_EVENT */
		fp_info(" TRAN_IOC_INPUT_KEY_EVENT ======\n\n");
		if (fp_get_user(&ev, argp, 8)) {
			fp_err("Failed to copy input key event from user to kernel\n\n");
			return -EFAULT;
		}
		if (ev.key == 5 || ev.key == 2) {
			if (ev.value == 1) {
				tran_fp_report_key_nav_event(d->input, &ev);
				ev.value = 0;
				tran_fp_report_key_nav_event(d->input, &ev);
				ev.value = 1;
			}
		}
		if (ev.key == 1) {
			ev.key = 0x10;
			tran_fp_report_key_nav_event(d->input, &ev);
		}
		return 0;
	case 0x4008670d: {	/* TRAN_IOC_CHIP_INFO */
		u8 info[8];

		fp_info(" TRAN_IOC_CHIP_INFO ======\n\n");
		if (fp_get_user(info, argp, 8))
			return -EFAULT;
		g_fp_vendor_id = info[0];
		fp_info(" vendor_id 0x%x\n\n", info[0]);
		fp_info(" mode 0x%x\n\n", info[1]);
		fp_info(" operation 0x%x\n\n", info[2]);
		return 0;
	}
	case 0x7401:		/* TRAN_FP_TEE_AFINITY */
		if (fp_get_user(&v, argp, 4))
			fp_info(" TRAN_FP_TEE_AFINITY val = %x \n\n", v);
		if (!v) {
			set_tee_worker_threads_on_big_core(false, 0);
			tee_set_affinity();
			fp_err("set_tee_worker_threads_on_big_core false \n\n");
		} else {
			set_tee_worker_threads_on_big_core(true, d->tee_affinity);
			tee_set_affinity();
			fp_err("set_tee_worker_threads_on_big_core true \n\n");
		}
		return 0;
	case 0x7402:		/* TRAN_FP_OPENHAL_FLAG */
		v = 0;
		if (fp_get_user(&v, argp, 4))
			fp_info(" TRAN_FP_OPENHAL_FLAG = %d \n\n", v);
		if (!v) {
			u32 out = d->openhal_flag;

			if (fp_put_user_buf(argp, &out, 4)) {
				fp_err("Failed to copy data to user\n\n");
				return -EFAULT;
			}
			fp_info("Read  openHal_flag\n\n");
		} else {
			d->openhal_flag = 1;
			fp_info("Write openHal_flag\n\n");
		}
		return 0;
	}

	/* ---- Cdfinger ---- */
	if (((cmd >> 16) == 0x4001 && (cmd & 0xff00) == 0xfb00) ||
	    cmd == 0xfb05 || cmd == 0xfb06 || cmd == 0xfb0b || cmd == 0xfb0c ||
	    cmd == 0xfb0d || cmd == 0xfb0f || cmd == 0xfb1f) {
		ret = cdf_ioctl(d, cmd, arg);
		if (ret != -ENOTTY)
			return ret;
		goto unsupported;
	}
	if (cmd == 0x4008fb13) {
		fp_info(" ======CDFINGER_REPORT_KEY======\n");
		if (fp_get_user(&ev, argp, 8)) {
			fp_err("copy_from_user(..) failed.\n\n");
			return -EFAULT;
		}
		return fp_report_mapped(d, &ev, cdf_key_nav_adjust, cmd);
	}

	/* ---- Egis ---- */
	if (cmd < 0x100) {
		ret = egis_ioctl(d, cmd, argp);
		if (ret != -ENOTTY)
			return ret;
		goto unsupported;
	}

	switch (cmd) {
	/* ---- Goodix ---- */
	case 0x80016700: return gf_init(d, argp);
	case 0x8001670b:
		fp_info(" GF_IOC_GET_FW_INFO ======\n\n");
		b = d->fw_info;
		fp_dbg(" firmware info  0x%x\n\n", b);
		if (fp_put_user_buf(argp, &b, 1)) {
			fp_err("Failed to copy data to user\n\n");
			return -EFAULT;
		}
		return 0;
	case 0x6701: return gf_exit(d);
	case 0x6702:
		fp_info(" gf chip reset command\n\n");
		return fp_reset(d);
	case 0x6703:
		fp_info(" GF_IOC_ENABLE_IRQ ======\n\n");
		d->ops.enable_irq(d);
		return 0;
	case 0x6704:
		fp_info(" GF_IOC_DISABLE_IRQ ======\n\n");
		d->ops.disable_irq(d);
		return 0;
	case 0x40046705:
		fp_info(" GF_IOC_ENABLE_SPI_CLK ======\n\n");
		return d->ops.open_clock(d);
	case 0x6706:
		fp_info(" GF_IOC_DISABLE_SPI_CLK ======\n\n");
		return d->ops.close_clock(d);
	case 0x6707:
		fp_info(" GF_IOC_ENABLE_POWER ======\n\n");
		fp_power_on(d);
		return fp_reset(d);
	case 0x6708:
		fp_info(" GF_IOC_DISABLE_POWER ======\n\n");
		fp_power_off(d);
		return 0;
	case 0x670a:
		fp_info(" GF_IOC_ENTER_SLEEP_MODE ======\n\n");
		return 0;
	case 0x670c: return gf_remove(d);

	/* ---- Focaltech ---- */
	case 0x6600: return ff_init_driver(d);
	case 0x6601: return ff_free_driver(d);
	case 0x6602:
		fp_info(" ======FF_IOC_RESET_DEVICE======\n");
		return fp_reset(d);
	case 0x6603:
		fp_info(" ======FF_IOC_ENABLE_IRQ======\n");
		d->ops.enable_irq(d);
		return 0;
	case 0x6604:
		fp_info(" ======FF_IOC_DISABLE_IRQ======\n");
		d->ops.disable_irq(d);
		return 0;
	case 0x6605:
		fp_info(" ======FF_IOC_ENABLE_SPI_CLK======\n");
		return d->ops.open_clock(d);
	case 0x6606:
		fp_info(" ======FF_IOC_DISABLE_SPI_CLK======\n");
		return d->ops.close_clock(d);
	case 0x6607:
		fp_info(" ======FF_IOC_ENABLE_POWER======\n");
		return 0;
	case 0x6608:
		fp_info(" ======FF_IOC_DISABLE_POWER======\n");
		return 0;
	case 0x40086609:
		fp_info(" ======FF_IOC_REPORT_KEY_EVENT======\n");
		if (fp_get_user(&ev, argp, 8)) {
			fp_err("copy_from_user(..) failed.\n");
			return 0;
		}
		input_event(d->input, EV_KEY, ev.key, ev.value != 0);
		input_event(d->input, EV_SYN, SYN_REPORT, 0);
		return 0;
	case 0xc058660a:
		fp_info(" ======FF_IOC_SYNC_CONFIG======\n");
		ret = ff_sync_config(argp);
		return ret;
	case 0x8001660b: {
		const char *ver;

		fp_info(" ======FF_IOC_GET_VERSION======\n");
		ver = ff_ctl_get_version();
		if (fp_put_user_buf(argp, ver, 0x20)) {
			fp_err("copy_to_user(..) failed.\n");
			return -EFAULT;
		}
		return 0;
	}

	/* ---- OXI ---- */
	case 0x6b04:
		fp_info(" oxi chip reset command\n\n");
		return fp_reset(d);
	case 0x6b05:
		fp_info(" SF_IOC_RESET ======\n\n");
		return fp_reset(d);
	case 0x6b06:
		fp_info(" oxi chip reset-pin high command\n\n");
		tran_fp_reset_gpio_high(d);
		return 0;
	case 0x6b07:
		fp_info(" oxi chip reset-pin low command\n\n");
		d->ops.shutdown_sensor(d);
		return 0;
	case 0x40016b0d:
		fp_info(" oxi wakeup system command\n\n");
		return 0;
	case 0x80046b04:
		return 0;

	/* ---- Sunwave / Fortsense ---- */
	case 0x7300:
		fp_info(" SF_IOC_INIT ======\n\n");
		return 0;
	case 0x7301:
		fp_info(" SF_IOC_DEINIT ======\n\n");
		return 0;
	case 0x7302:
		fp_info(" SF_IOC_RESET ======\n\n");
		return fp_reset(d);
	case 0x7303:
		fp_info(" SF_IOC_ENABLE_IRQ ======\n\n");
		d->ops.enable_irq(d);
		return 0;
	case 0x7304:
		fp_info(" SF_IOC_DISABLE_IRQ ======\n\n");
		d->ops.disable_irq(d);
		return 0;
	case 0x7305:
		fp_info(" SF_IOC_ENABLE_SPI_CLK ======\n\n");
		return d->ops.open_clock(d);
	case 0x7306:
		fp_info(" SF_IOC_DISABLE_SPI_CLK ======\n\n");
		return d->ops.close_clock(d);
	case 0x7307:
		d->ops.power_init(d, true);
		d->ops.power_onoff(d, true);
		return 0;
	case 0x7308:
		d->ops.power_onoff(d, false);
		d->ops.power_init(d, false);
		return 0;
	case 0x730b:
	case 0x40046b04:
		fp_info(" SF_IOC_CTRL_SPI_SPEED ======\n\n");
		return 0;
	case 0x730d:
	case 0x40046b11:
		fp_info(" SF_IOC_ATTRIBUTE ======\n\n");
		if (put_user(d->attribute, (u32 __user *)argp))
			return -EFAULT;
		return 0;
	case 0x7321:
		fp_info(" SF_IOC_REQUEST_IRQ ======\n\n");
		return 0;
	case 0x7330:
		fp_info(" SF_IOC_SET_LIB_VERSION ======\n\n");
		if (fp_get_user(sf_hw_ver, argp, SF_HW_INFO_SIZE)) {
			fp_err("sf_hw_info_t copy_from_user(..) failed.\n\n");
			return -EFAULT;
		}
		return 0;
	case 0x7331:
		fp_info(" SF_IOC_GET_LIB_VERSION ======\n\n");
		if (fp_put_user_buf(argp, sf_hw_ver, SF_HW_INFO_SIZE)) {
			fp_err("sf_hw_info_t copy_to_user(..) failed.\n\n");
			return -EFAULT;
		}
		return 0;
	case 0x7340:
		fp_info(" SF_IOC_SET_SPI_BUF_SIZE ======\n\n");
		d->spi_buf_size = (u32)arg;
		return 0;
	case 0x7350:
		fp_info(" SF_IOC_SET_RESET_OUTPUT ======\n\n");
		if (!arg)
			d->ops.shutdown_sensor(d);
		else
			tran_fp_reset_gpio_high(d);
		return 0;
	case 0x80087320:
		fp_info(" SF_IOC_GET_VERSION ======\n\n");
		sf_ctl_get_version();
		if (fp_put_user_buf(argp, sf_ctl_version, 0x20)) {
			fp_err("copy_to_user(..) failed.\n\n");
			return -EFAULT;
		}
		return 0;
	case 0x40087309:
		fp_info(" SF_IOC_REPORT_KEY_EVENT ======\n\n");
		if (fp_get_user(&ev, argp, 8)) {
			fp_err("copy_from_user(..) failed.\n\n");
			return -EFAULT;
		}
		return fp_report_mapped(d, &ev, sf_key_nav_adjust, cmd);

	/* ---- Silead ---- */
	case 0x4001730a: return sil_reset(d, argp);
	case 0x730c:
		fp_info(" silead disable irq\n\n");
		d->ops.disable_irq(d);
		return 0;
	case 0x730e:
		fp_info(" silead clear irq\n\n");
		return 0;
	case 0x8001730b:
		fp_info(" silead enable irq\n\n");
		d->ops.enable_irq(d);
		return 0;
	case 0x80017312:
		fp_info(" silead irq status\n\n");
		b = 0;
		if (d->irq_gpio)
			b = gpiod_get_raw_value(gpio_to_desc(d->irq_gpio));
		return sil_user_flag(argp, b);
	case 0x8001730d:
		fp_info(" silead wait irq\n\n");
		wait_for_completion(&d->sil_irq_done);
		return sil_user_flag(argp, 1);
	case 0x80017314:
		fp_info(" silead screen status\n\n");
		if (!argp) {
			fp_info(" silead [IOC_SCR_STATUS] netlink_send !scr_off = %d\n\n",
				d->sil_scr_off == 0);
			tran_netlink_send(d, d->sil_scr_off ? TFP_MSG_SCREEN_OFF : TFP_MSG_SCREEN_ON);
			return 0;
		}
		fp_info(" silead [IOC_SCR_STATUS] put_user !scr_off = %d\n\n", d->sil_scr_off == 0);
		return sil_user_flag(argp, d->sil_scr_off == 0);
	case 0x80017319:
		fp_info(" silead package size\n\n");
		if (!argp)
			return 0;
		fp_dbg(" silead [IOC_PKG_SIZE] %d\n\n", 1);
		return sil_user_flag(argp, 1);
	case 0x800a7315:
		fp_info(" silead get version\n\n");
		if (copy_to_user(argp, "v0.3.0", 7)) {
			fp_err(" silead [IOC_GET_VER] copy_to fail\n\n");
			return -EFAULT;
		}
		return 0;
	case 0x7311:
		return sil_deinit(d);
	case 0x7317:
		fp_info(" silead enable clk\n\n");
		return d->ops.open_clock(d);
	case 0x7318:
		fp_info(" silead disable clk\n\n");
		return d->ops.close_clock(d);
	case 0x4001731b:
		if (argp) {
			if (fp_get_user(&b, argp, 1)) {
				fp_err(" silead [SIFP_IOC_WAKELOCK] copy_from fail\n\n");
				return -EFAULT;
			}
			silfp_wakelock_ctl(d, b);
		}
		return 0;
	case 0x4001731c:
		fp_info(" silead power down\n\n");
		if (!argp) {
			silfp_pwdn(d, 0);
		} else {
			if (fp_get_user(&b, argp, 1)) {
				fp_err(" silead [SIFP_IOC_PWDN] copy_from fail\n\n");
				return -EFAULT;
			}
			silfp_pwdn(d, b);
		}
		return 0;
	case 0x4001731e:
		fp_info(" silead set feature\n\n");
		if (argp) {
			if (fp_get_user(&b, argp, 1)) {
				fp_err(" silead [SIFP_IOC_SET_FEATURE] copy_from fail\n\n");
				return -EFAULT;
			}
			if (b == 1) {
				fp_info(" silead set feature flash cs\n\n");
				d->ops.disable_irq(d);
				free_irq(d->irq, d);
				pinctrl_select_state(d->pinctrl, d->reset_low);
				d->sil_irq_freed = 1;
			}
		}
		return 0;
	case 0x4008730f:
		fp_info(" silead key event\n\n");
		if (fp_get_user(&ev, argp, 8)) {
			fp_err(" silead copy key fail?\n\n");
			return -EFAULT;
		}
		return silfp_keyevent(d, &ev);
	case 0x400e7316:
		return sil_set_kmap(d, argp);
	case 0x4020731d:
		fp_info(" silead proc node\n\n");
		if (argp) {
			if (fp_get_user(sil_vendor_name, argp, 0x20)) {
				fp_err(" silead [SIFP_IOC_PROC_NODE] copy_from fail\n\n");
				return -EFAULT;
			}
			ret = silfp_proc_create_node(d);
			if (ret) {
				fp_err(" silfp_proc_create_node failed! retval = %d\n\n", ret);
				return ret;
			}
		}
		return 0;
	case 0x80307310: return sil_init(d, argp);
	case 0xc001731a:
		fp_info(" silead debug level\n\n");
		if (!argp)
			return 0;
		if (fp_get_user(&b, argp, 1) || b > 3)
			return -EFAULT;
		fp_dbg(" silead debug level %d-->%d\n\n", sil_debug_level, b);
		{
			u8 old = sil_debug_level;

			if (fp_put_user_buf(argp, &old, 1))
				return -EFAULT;
		}
		sil_debug_level = b;
		return 0;
	case 0xc008730a:
		return 0;

	/* ---- Chipone fpsensor ---- */
	case 0xc004f000:
		fp_info(" fpsensor init started======\n\n");
		tran_fp_android_version = 0x54;
		ret = request_threaded_irq(d->irq, fpsensor_irq, NULL,
					   IRQF_TRIGGER_RISING | IRQF_ONESHOT, "fpsensor", d);
		if (ret) {
			fp_err(" irq thread request failed , retval =%d \n\n", ret);
			return ret;
		}
		fp_info(" irq thread request success!\n\n");
		g_tran_fp_req_irq_times = 1;
		ret = irq_set_irq_wake(d->irq, 1);
		if (ret < 0) {
			fp_err(" enable_irq_wake failed , retval = %d \n\n", ret);
			free_irq(d->irq, d);
			return ret;
		}
		fp_info(" enable_irq_wake successful======\n\n");
		d->irq_enabled = true;
		d->fp_opened = true;
		d->ops.open_clock(d);
		d->ops.disable_irq(d);
		if (fp_put_user_buf(argp, &tran_fp_android_version, 1)) {
			fp_err("Failed to copy data to user\n\n");
			return -EFAULT;
		}
		fp_info(" fpsensor init finished======\n\n");
		return ret;
	case 0xc004f001:
		fp_info(" fpsensor exit started======\n\n");
		d->ops.disable_irq(d);
		d->ops.close_clock(d);
		if (d->irq && g_tran_fp_req_irq_times == 1) {
			irq_set_irq_wake(d->irq, 0);	/* balance the init-time enable */
			free_irq(d->irq, d);
			d->irq_enabled = false;
			g_tran_fp_req_irq_times = 0;
		}
		d->fp_opened = false;
		fp_info(" fpsensor exit finished======\n\n");
		return 0;
	case 0xc004f002:
		fp_info(" fpsensor chip reset command\n\n");
		return fp_reset(d);
	case 0xc004f003:
		fp_info(" fpsensor chip ENable IRQ command\n\n");
		d->ops.enable_irq(d);
		return 0;
	case 0xc004f004:
		fp_info(" fpsensor chip disable IRQ command\n\n");
		d->ops.disable_irq(d);
		return 0;
	case 0xc004f005:
		fp_info(" fpsensor get int val command\n\n");
		v = gpiod_get_raw_value(gpio_to_desc(d->irq_gpio));
		if (fp_put_user_buf(argp, &v, 4)) {
			fp_err("Failed to copy data to user\n\n");
			return -EFAULT;
		}
		return 0;
	case 0xc004f006:
		fp_info(" fpsensor DISABLE_SPI_CLK ======\n\n");
		return d->ops.close_clock(d);
	case 0xc004f007:
		fp_info(" fpsensor ENABLE_SPI_CLK ======\n\n");
		return d->ops.open_clock(d);
	case 0xc004f008:
		fp_info(" FPSENSOR_IOC_ENABLE_POWER ======\n\n");
		return 0;
	case 0xc004f009:
		fp_info(" FPSENSOR_IOC_DISABLE_POWER ======\n\n");
		return 0;
	case 0xc004f00c:
		fp_info(" FPSENSOR_IOC_REMOVE ======\n\n");
		d->ops.disable_irq(d);
		if (d->irq && g_tran_fp_req_irq_times == 1) {
			irq_set_irq_wake(d->irq, 0);	/* balance the init-time enable */
			free_irq(d->irq, d);
			d->irq_enabled = false;
		}
		d->fp_opened = false;
		fpsensor_dev_cleanup(d);
		d->removed = true;
		fp_info("fpsensor remove finished\n\n");
		return 0;
	case 0xc004f00d:
		fp_info(" FPSENSOR CANCEL WAIT\n\n");
		d->cancel = 1;
		wake_up(&d->wq_irq_return);
		return 0;
	case 0xc004f013:
		v = d->screen_on;
		fp_info(" FPSENSOR_IOC_GET_FP_STATUS  %d \n\n", v);
		if (fp_put_user_buf(argp, &v, 4)) {
			fp_err("Failed to copy data to user\n\n");
			return -EFAULT;
		}
		return 0;
	case 0xc004f015:
		fp_info(" FPSENSOR_IOC_ENABLE_REPORT_BLANKON \n\n");
		if (fp_get_user(&v, argp, 4))
			return -EFAULT;
		d->report_blankon = v;
		fp_dbg("FPSENSOR_IOC_ENABLE_REPORT_BLANKON: %d\n\n", v);
		return 0;
	case 0xc004f016:
		return 0;
	}

unsupported:
	fp_err("tran doesn't support this command(%#08x), _IOC_TYPE(cmd) = %c, _IOC_NR(cmd) = %#08x\n",
	       cmd, (cmd >> 8) & 0xff, cmd & 0xff);
	return 0;
}

long tran_fp_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct tran_fp_data *d = filp->private_data;
	struct spi_device *spi;
	long ret;

	if (_IOC_DIR(cmd) & _IOC_READ) {
		if (!access_ok((void __user *)arg, _IOC_SIZE(cmd))) {
			fp_err(" cannot access read! ======\n\n");
			return -EFAULT;
		}
	}
	if (_IOC_DIR(cmd) & _IOC_WRITE) {
		if (!access_ok((void __user *)arg, _IOC_SIZE(cmd))) {
			fp_err(" cannot access read! ======\n\n");
			return -EFAULT;
		}
	}

	if (!d) {
		fp_err(" tran_fp_datap is NULL ! ======\n\n");
		return -EINVAL;
	}

	d->cancel = 0;
	spin_lock_irq(&d->lock);
	spi = d->spi;
	if (!spi || !get_device(&spi->dev)) {
		spin_unlock_irq(&d->lock);
		fp_err(" no tran_fp_dev! ======\n\n");
		return -ESHUTDOWN;
	}
	spin_unlock_irq(&d->lock);

	mutex_lock(&d->buf_lock);
	ret = tran_fp_do_ioctl(d, cmd, arg);
	mutex_unlock(&d->buf_lock);
	put_device(&spi->dev);
	return ret;
}
