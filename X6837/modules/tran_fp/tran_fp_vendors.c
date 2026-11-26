// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion unified fingerprint driver: per vendor glue (irq handlers, lcd
 * notifiers, sysfs/proc nodes, key mapping and the setup of the detected
 * chip).
 */
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "tran_fp.h"

#define MTK_DISP_EVENT_BLANK		0x01
#define MTK_DISP_BLANK_UNBLANK		0
#define MTK_DISP_BLANK_POWERDOWN	1

static void fp_set_names(struct tran_fp_data *d, const char *tee, const char *ic)
{
	strscpy(d->tee_name, tee, sizeof(d->tee_name));
	if (ic)
		strscpy(d->ic_name, ic, sizeof(d->ic_name));
}

static int fp_noop_irq_init(void)
{
	return 0;
}

static int fp_noop_proc(struct tran_fp_data *d)
{
	return 0;
}

static struct tran_fp_data *nb_to_data(struct notifier_block *nb)
{
	return container_of(nb, struct tran_fp_data, nb);
}

/* ================================================================== */
/* Goodix                                                              */
/* ================================================================== */

irqreturn_t gf_irq(int irq, void *arg)
{
	struct tran_fp_data *d = arg;

	pm_wakeup_ws_event(g_tran_fp_datap->ws, 0x177, false);
	tran_netlink_send(d, TFP_MSG_IRQ);
	d->gf_irq_cnt++;
	return IRQ_HANDLED;
}

static int gf_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	struct tran_fp_data *d = nb_to_data(nb);
	int *blank = data;

	fp_dbg("%s, %d, enter\n\n", __func__, __LINE__);
	if (event != MTK_DISP_EVENT_BLANK)
		return 0;
	fp_dbg(" enter, blank=0x%x\n\n", *blank);
	if (*blank == MTK_DISP_BLANK_POWERDOWN) {
		fp_info(" lcd off notify\n\n");
		tran_netlink_send(d, TFP_MSG_SCREEN_OFF);
	} else if (*blank == MTK_DISP_BLANK_UNBLANK) {
		fp_info(" lcd on notify\n\n");
		tran_netlink_send(d, TFP_MSG_SCREEN_ON);
	} else {
		fp_info(" other notifier, ignore\n\n");
	}
	fp_dbg("%s, %d, exit\n\n", __func__, __LINE__);
	return 0;
}

int gf_key_nav_adjust(struct tran_fp_key_event *ev, unsigned int cmd)
{
	if (cmd == 0x40086709) {
		if (ev->key == 1)
			ev->key = 0x10;
	} else if (cmd == 0x4004670e) {
		if (ev->key >= 1 && ev->key <= 10)
			ev->key += 5;
	}
	return 0;
}

static ssize_t gf_debug_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "vendor id 0x%x\n", g_fp_vendor_id);
}

static ssize_t gf_debug_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct tran_fp_data *d = dev_get_drvdata(dev);
	int ret;

	if (!strncmp(buf, "-8", 2)) {
		fp_dbg(" parameter is -8, enable spi clock test===============\n\n");
		mt_spi_enable_master_clk(d->spi);
	} else if (!strncmp(buf, "-9", 2)) {
		fp_dbg(" parameter is -9, disable spi clock test===============\n\n");
		mt_spi_disable_master_clk(d->spi);
	} else if (!strncmp(buf, "-10", 3)) {
		fp_dbg(" parameter is -10, gf init start===============\n\n");
		tran_init_eint(d);
		ret = request_threaded_irq(d->irq, NULL, gf_irq, IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					   dev_name(&d->spi->dev), d);
		if (!ret)
			fp_info("irq thread request success!\n\n");
		else
			fp_err("irq thread request failed, retval=%d\n\n", ret);
		d->irq_enabled = true;
		d->ops.disable_irq(d);
		d->nb.notifier_call = gf_fb_notifier_callback;
		d->gf_irq_cnt = 0;
		fp_info(" gf init finished======\n\n");
	} else if (!strncmp(buf, "-11", 3)) {
		fp_dbg(" parameter is -11, enable irq===============\n\n");
		d->ops.enable_irq(d);
	} else if (!strncmp(buf, "-12", 3)) {
		fp_dbg(" parameter is -12, GPIO test===============\n\n");
		tran_fp_reset_gpio_high(d);
	} else if (!strncmp(buf, "-13", 3)) {
		u8 *t = d->tx_buf;
		u32 v;

		fp_dbg(" parameter is -13, Vendor ID test --> 0x%x\n\n", g_fp_vendor_id);
		memset(t, 0, 16);
		t[0] = 0xf0;
		t[4] = 0xf1;
		tran_fp_spi_xfer(g_tran_fp_datap, t, t, 3);
		tran_fp_spi_xfer(g_tran_fp_datap, t + 4, t + 4, 5);
		memcpy(&v, t + 5, 4);
		fp_info(" rx_test chip id:0x%x 0x%x 0x%x 0x%x \n\n", v & 0xff,
			(v >> 8) & 0xff, (v >> 16) & 0xff, v >> 24);
	} else {
		fp_err(" wrong parameter!===============\n\n");
	}
	return count;
}

static DEVICE_ATTR(debug, 0664, gf_debug_show, gf_debug_store);

static struct attribute *gf_attrs[] = {
	&dev_attr_debug.attr,
	NULL,
};
static const struct attribute_group gf_sysfs_entries = { .attrs = gf_attrs };

void tran_fp_setup_goodix(struct tran_fp_data *d, int variant)
{
	const char *tee = variant >= 3 ? "goodix_tee" : "goodix_opt_tee";
	const char *ic = NULL;

	fp_info("this is finger chip of GOODIX\n");
	g_fp_name_flg = FP_VENDOR_GOODIX;
	d->ops.irq_init = fp_noop_irq_init;	/* gf_fp_irq_init */
	d->ops.proc_init = fp_noop_proc;
	d->ops.proc_deinit = fp_noop_proc;
	d->misc.name = "goodix_fp";
	d->reset_low_us = 10000;
	d->reset_high_us = 10000;
	switch (variant) {
	case 0: ic = "GW9578"; break;
	case 3: ic = "GF3956"; break;
	case 5: ic = "GF3976"; break;
	default: break;
	}
	fp_set_names(d, tee, ic);
	d->vendor_sysfs = &gf_sysfs_entries;
	d->nb.notifier_call = gf_fb_notifier_callback;
	d->key_adjust = gf_key_nav_adjust;
}

/* ================================================================== */
/* Sunwave / Fortsense                                                 */
/* ================================================================== */

struct sf_hw_info {
	char solution[0x20];
	char ca[0x40];
	char ta[0x40];
	char alg[0x20];
	char nav[0x20];
	char driver[0x20];
	char firmware[0x20];
	char sensor[0x20];
	char vendor[0x20];
};
u8 sf_hw_ver[352];
char sf_ctl_version[32];
static char sf_screen_status[64];

void sf_ctl_get_version(void)
{
	strscpy(sf_ctl_version, "v2.2.26-2018-06-19", sizeof(sf_ctl_version));
}

static void sf_ctl_device_event(struct work_struct *work)
{
	char *envp[] = { "SPI_STATE=finger", NULL };

	kobject_uevent_env(&g_tran_fp_datap->misc.this_device->kobj, KOBJ_CHANGE, envp);
}

irqreturn_t sf_ctl_device_irq(int irq, void *arg)
{
	disable_irq_nosync(irq);
	queue_work(system_wq, &g_tran_fp_datap->work);
	pm_wakeup_ws_event(g_tran_fp_datap->ws, 0x4e2, false);
	enable_irq(irq);
	return IRQ_HANDLED;
}

int sf_fp_irq_init(void)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	int ret;

	fp_info("g_tran_fp_datap->irq = %d \n\n", d->irq);
	ret = request_threaded_irq(d->irq, sf_ctl_device_irq, NULL,
				   IRQF_TRIGGER_FALLING | IRQF_ONESHOT | IRQF_NO_SUSPEND,
				   "sf-irq", d);
	if (ret < 0) {
		fp_err("request_irq failed ret = %d \n\n", ret);
		return ret;
	}
	g_tran_fp_req_irq_times = 1;
	ret = irq_set_irq_wake(d->irq, 1);
	if (ret < 0) {
		fp_err(" enable_irq_wake failed , ret = %d \n\n", ret);
		if (d->irq && g_tran_fp_req_irq_times == 1) {
			free_irq(d->irq, d);
			g_tran_fp_req_irq_times = 0;
		}
	}
	return ret;
}

static int sf_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	int *blank = data;
	char *envp[] = { sf_screen_status, NULL };

	if (event != MTK_DISP_EVENT_BLANK)
		return 0;
	if (*blank == MTK_DISP_BLANK_POWERDOWN)
		sprintf(sf_screen_status, "SCREEN_STATUS=%s", "OFF");
	else if (*blank == MTK_DISP_BLANK_UNBLANK)
		sprintf(sf_screen_status, "SCREEN_STATUS=%s", "ON");
	else
		return 0;
	kobject_uevent_env(&g_tran_fp_datap->misc.this_device->kobj, KOBJ_CHANGE, envp);
	return 0;
}

int sf_key_nav_adjust(struct tran_fp_key_event *ev, unsigned int cmd)
{
	if (cmd != 0x40087309)
		return 0;
	switch (ev->key) {
	case 2: ev->key = 3; break;
	case 3: ev->key = 4; break;
	case 4: ev->key = 0x10; break;
	case 5: ev->key = 0x11; break;
	case 6: ev->key = 8; break;
	case 7: ev->key = 10; break;
	case 8: ev->key = 0xb; break;
	case 10: ev->key = 0x12; break;
	case 0xb ... 0x12: ev->key = 0; break;
	}
	return 0;
}

static ssize_t sunwave_version_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sf_hw_info *h = (struct sf_hw_info *)sf_hw_ver;

	return sprintf(buf, "%s\n", h->driver);
}

static ssize_t sunwave_chip_info_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sf_hw_info *h = (struct sf_hw_info *)sf_hw_ver;

	return sprintf(buf,
		       "chip   : %s %s\nid     : 0x0 lib:%s\nvendor : fw:%s\nmore   : fingerprint\n",
		       h->sensor, h->ca, h->alg, h->firmware);
}

static ssize_t sf_show_version(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sf_hw_info *h = (struct sf_hw_info *)sf_hw_ver;
	int n;

	n = sprintf(buf, "solution:%s\n", h->solution);
	n += sprintf(buf + n, "ca      :%s\n", h->ca);
	n += sprintf(buf + n, "ta      :%s\n", h->ta);
	n += sprintf(buf + n, "alg     :%s\n", h->alg);
	n += sprintf(buf + n, "nav     :%s\n", h->nav);
	n += sprintf(buf + n, "driver  :%s\n", h->driver);
	n += sprintf(buf + n, "firmware:%s\n", h->firmware);
	n += sprintf(buf + n, "sensor  :%s\n", h->sensor);
	n += sprintf(buf + n, "vendor  :%s\n", h->vendor);
	return n;
}

static ssize_t sf_store_set_fun(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	int blank = 0;

	sscanf(buf, "%d", &blank);
	fp_info("sf_store_set_fun (..) blank = %d.\n", blank);
	fp_dbg("sf_store_set_fun (..) end.\n");
	return count;
}

static DEVICE_ATTR(tee_version, 0444, sunwave_version_show, NULL);
static DEVICE_ATTR(chip_info, 0444, sunwave_chip_info_show, NULL);
static DEVICE_ATTR(version, 0444, sf_show_version, NULL);
static DEVICE_ATTR(set_fun, 0220, NULL, sf_store_set_fun);

static struct attribute *sf_attrs[] = {
	&dev_attr_tee_version.attr,
	&dev_attr_chip_info.attr,
	&dev_attr_version.attr,
	&dev_attr_set_fun.attr,
	NULL,
};
static const struct attribute_group sf_sysfs_entries = { .attrs = sf_attrs };

void tran_fp_setup_sunwave(struct tran_fp_data *d, bool fortsense)
{
	if (fortsense) {
		fp_info("this is finger chip of FORTSENSE\n");
		g_fp_name_flg = FP_VENDOR_FORTSENSE;
		d->misc.name = "fortsense_fp";
		fp_set_names(d, "fortsense_tee", "FS9722");
	} else {
		fp_info("this is finger chip of SUNWAVE\n");
		g_fp_name_flg = FP_VENDOR_SUNWAVE;
		d->misc.name = "sunwave_fp";
		fp_set_names(d, "sunwave_tee", NULL);
	}
	d->ops.irq_init = sf_fp_irq_init;
	d->ops.proc_init = fp_noop_proc;
	d->ops.proc_deinit = fp_noop_proc;
	d->reset_low_us = 2000;
	d->reset_high_us = 6000;
	d->vendor_sysfs = &sf_sysfs_entries;
	INIT_WORK(&d->work, sf_ctl_device_event);
	d->nb.notifier_call = sf_fb_notifier_callback;
	d->key_adjust = sf_key_nav_adjust;
}

/* ================================================================== */
/* Chipone                                                             */
/* ================================================================== */

static char cf_screen_status[64];

irqreturn_t fpsensor_irq(int irq, void *arg)
{
	struct tran_fp_data *d = arg;

	smp_wmb();
	pm_wakeup_ws_event(d->ws, 0xfa, false);
	g_tran_fp_datap->irq_state = 1;
	wake_up_interruptible(&d->wq_irq_return);
	return IRQ_HANDLED;
}

int cf_fp_irq_deinit(void)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	int ret;

	free_irq(d->irq, d);
	ret = irq_set_irq_wake(d->irq, 0);
	if (ret < 0)
		fp_err(" disable_irq_wake failed , retval =%d \n\n", ret);
	return ret;
}

void fpsensor_dev_cleanup(struct tran_fp_data *d)
{
	fp_dbg("%s, %d, enter\n\n", __func__, __LINE__);
	misc_deregister(&d->misc);
	fp_dbg("%s, %d, exit\n\n", __func__, __LINE__);
}

static int cf_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	int *blank = data;

	fp_dbg(" enter.  event : 0x%x\n\n", (unsigned int)event);
	if (event != MTK_DISP_EVENT_BLANK)
		return 0;
	fp_dbg(" enter, blank=0x%x\n\n", *blank);
	if (*blank == MTK_DISP_BLANK_POWERDOWN) {
		fp_info("lcd off notify\n\n");
		sprintf(cf_screen_status, "SCREEN_STATUS=%s", "OFF");
		d->screen_on = 0;
	} else if (*blank == MTK_DISP_BLANK_UNBLANK) {
		fp_info("lcd on notify\n\n");
		sprintf(cf_screen_status, "SCREEN_STATUS=%s", "ON");
		d->screen_on = 1;
		if (d->report_blankon) {
			d->irq_state = 2;
			wake_up_interruptible(&d->wq_irq_return);
		}
	} else {
		fp_info("other notifier, ignore\n\n");
	}
	fp_dbg("%s leave.\n\n", cf_screen_status);
	return 0;
}

static int fpsensordevinfo_proc_open(struct inode *inode, struct file *file)
{
	fp_info("inode:%p,file:%p\n\n", inode, file);
	return 0;
}

static const struct proc_ops fpsensordevinfo_proc_fops = {
	.proc_open = fpsensordevinfo_proc_open,
};

static int cf_proc_init(struct tran_fp_data *d)
{
	d->proc = proc_create("fpsensor", 0, NULL, &fpsensordevinfo_proc_fops);
	if (!d->proc) {
		fp_err("proc node create failed\n");
		return -2;
	}
	return 0;
}

static int cf_proc_deinit(struct tran_fp_data *d)
{
	if (d->proc)
		proc_remove(d->proc);
	return 0;
}

void tran_fp_setup_chipone(struct tran_fp_data *d, const u8 *id)
{
	const char *ic = NULL;

	if (id[2] == 0x12 && id[1] == 0x73)
		ic = "ICNF7312BL";
	else if (id[2] == 0x32 && id[1] == 0x73)
		ic = "ICNF7332AL";
	else if (id[2] == 0x19 && id[1] == 0x73)
		ic = "ICNF7319AL";

	fp_info("this is finger chip of CHIPONE\n");
	g_fp_name_flg = FP_VENDOR_CHIPONE;
	d->ops.irq_init = fp_noop_irq_init;	/* cf_fp_irq_init */
	d->ops.proc_init = cf_proc_init;
	d->ops.proc_deinit = cf_proc_deinit;
	d->misc.name = "fpsensor";
	d->reset_low_us = 1000;
	d->reset_high_us = 2000;
	fp_set_names(d, "chipone_tee", ic);
	d->nb.notifier_call = cf_fb_notifier_callback;
}

/* ================================================================== */
/* Cdfinger                                                            */
/* ================================================================== */

static DECLARE_WAIT_QUEUE_HEAD(cdf_waiter);

static void cdfinger_async_Report(void)
{
	fp_dbg("enter\n\n");
	kill_fasync(&g_tran_fp_datap->async, SIGIO, POLL_IN);
	fp_dbg("exit\n\n");
}

void cdfinger_release_wakelock(struct tran_fp_data *d)
{
	fp_dbg("enter\n\n");
	__pm_relax(d->ws);
	fp_dbg("exit\n\n");
}

int cdfinger_mode_init(struct tran_fp_data *d, int mode)
{
	fp_info("mode=0x%x\n\n", mode);
	d->cdf_int_mode = 1;
	d->cdf_key_state = 0;
	d->cdf_mode = mode;
	return 0;
}

void cdfinger_wake_lock(struct tran_fp_data *d, int on)
{
	fp_dbg("cdfinger_wake_lock enter----------\n\n");
	if (on)
		__pm_stay_awake(d->ws);
	else
		__pm_relax(d->ws);
}

int cdf_key_nav_adjust(struct tran_fp_key_event *ev, unsigned int cmd)
{
	switch (ev->key) {
	case 0x67: ev->key = 8; break;
	case 0x69: ev->key = 10; break;
	case 0x6a: ev->key = 0xb; break;
	case 0x6c: ev->key = 9; break;
	case 0xfe: ev->key = 0x10; break;
	}
	if (cmd != 0x4008fb13)
		return 0;
	switch (ev->key) {
	case 8:
	case 9:
		ev->key = 0;
		break;
	case 10: ev->key = 0x14; break;
	case 0xb: ev->key = 0x13; break;
	}
	return 0;
}

int cdfinger_report_key_legacy(struct tran_fp_data *d, u8 on)
{
	input_event(d->input, EV_KEY, KEY_F28_TRAN, on != 0);
	input_event(d->input, EV_SYN, SYN_REPORT, 0);
	return 0;
}

static int cdfinger_customize_input_init(struct tran_fp_data *d)
{
	int k;

	for (k = KEY_F1 + 0; k <= KEY_F1 + 3; k++)
		input_set_capability(d->input, EV_KEY, k);
	input_set_capability(d->input, EV_KEY, KEY_F28_TRAN);
	input_set_capability(d->input, EV_KEY, KEY_PAGEUP);
	input_set_capability(d->input, EV_KEY, KEY_PAGEDOWN);
	d->input->id.bustype = 0x19;
	return 0;
}

static void cdf_int_timer_handle(struct timer_list *t)
{
	struct tran_fp_data *d = g_tran_fp_datap;

	fp_dbg("enter\n\n");
	if (d->cdf_mode == 4) {
		if (d->cdf_key_state != 1)
			goto out;
		input_event(d->input, EV_KEY, KEY_F28_TRAN, 0);
		input_event(d->input, EV_SYN, SYN_REPORT, 0);
		d->cdf_key_state = 0;
	}
	if (d->cdf_mode == 8) {
		d->cdf_int_mode = 0;
		cdfinger_async_Report();
	}
out:
	fp_dbg("exit\n\n");
}

static irqreturn_t cdfinger_interrupt_handler(int irq, void *arg)
{
	struct tran_fp_data *d = arg;

	if (d->cdf_int_mode == 1) {
		mod_timer(&d->cdf_timer, jiffies + 25);
		d->cdf_sign = 1;
		wake_up_interruptible(&cdf_waiter);
	}
	return IRQ_HANDLED;
}

static int cdf_fp_irq_init(void)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	int ret;

	fp_info("g_tran_fp_datap->irq = %d \n\n", d->irq);
	ret = request_threaded_irq(d->irq, cdfinger_interrupt_handler, NULL,
				   IRQF_TRIGGER_RISING | IRQF_ONESHOT, "cdfinger-irq", d);
	if (ret) {
		fp_err("request_irq failed ret = %d \n\n", ret);
		return ret;
	}
	g_tran_fp_req_irq_times = 1;
	ret = irq_set_irq_wake(d->irq, 1);
	if (ret < 0) {
		fp_err(" enable_irq_wake failed , ret = %d \n\n", ret);
		if (d->irq && g_tran_fp_req_irq_times == 1) {
			free_irq(d->irq, d);
			g_tran_fp_req_irq_times = 0;
		}
	}
	return ret;
}

static int cdfinger_thread_func(void *arg)
{
	struct tran_fp_data *d = arg;

	for (;;) {
		wait_event_interruptible(cdf_waiter, d->cdf_sign != 0);
		fp_info("cdfinger:thread wakeup\n\n");
		d->cdf_sign = 0;
		pm_wakeup_ws_event(d->ws, jiffies_to_msecs(750), false);
		if (d->cdf_mode == 4) {
			if (d->cdf_key_state == 0) {
				input_event(d->input, EV_KEY, KEY_F28_TRAN, 1);
				input_event(d->input, EV_SYN, SYN_REPORT, 0);
				d->cdf_key_state = 1;
			}
		} else if (d->cdf_mode == 2) {
			d->cdf_int_mode = 0;
			d->cdf_sign_sync = 1;
			wake_up_interruptible(&d->wq_irq_return);
			cdfinger_async_Report();
			del_timer_sync(&d->cdf_timer);
		}
		if (kthread_should_stop()) {
			fp_dbg("thread exit\n\n");
			return -1;
		}
	}
}

static int cdf_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	struct tran_fp_data *d = nb_to_data(nb);
	int *blank = data;
	int key_mode;

	if (event != MTK_DISP_EVENT_BLANK)
		return 0;
	if (*blank == MTK_DISP_BLANK_POWERDOWN) {
		fp_info("==FB_BLANK_POWERDOWN==\n\n");
		mutex_lock(&d->buf_lock);
		key_mode = d->cdf_key_mode_legacy;
		d->cdf_screen_on = 0;
	} else if (*blank == MTK_DISP_BLANK_UNBLANK) {
		fp_info("==FB_BLANK_UNBLANK==\n\n");
		mutex_lock(&d->buf_lock);
		key_mode = d->cdf_key_mode_legacy;
		d->cdf_screen_on = 1;
	} else {
		return 0;
	}
	if (!key_mode) {
		d->irq_state = 1;
		wake_up_interruptible(&d->wq_irq_return);
		cdfinger_async_Report();
	}
	mutex_unlock(&d->buf_lock);
	return 0;
}

void tran_fp_setup_cdfinger(struct tran_fp_data *d, bool fps980)
{
	struct task_struct *t;

	fp_info("this is finger chip of CDFINGER\n");
	g_fp_name_flg = FP_VENDOR_CDFINGER;
	d->misc.name = "fpsdev0";
	d->ops.irq_init = cdf_fp_irq_init;
	d->ops.proc_init = fp_noop_proc;
	d->ops.proc_deinit = fp_noop_proc;
	d->reset_low_us = 1000;
	d->reset_high_us = 2000;
	fp_set_names(d, "cdfinger_tee", fps980 ? "FPS980SM" : NULL);
	timer_setup(&d->cdf_timer, cdf_int_timer_handle, 0);
	add_timer(&d->cdf_timer);
	d->ops.customize_input = cdfinger_customize_input_init;
	t = kthread_run(cdfinger_thread_func, d, "finger_thread");
	if (IS_ERR(t)) {
		d->cdf_thread = t;
		fp_err("kthread_run is failed\n\n");
		return;
	}
	d->cdf_thread = t;
	d->nb.notifier_call = cdf_fb_notifier_callback;
	d->key_adjust = cdf_key_nav_adjust;
}

/* ================================================================== */
/* FPC and Focaltech                                                   */
/* ================================================================== */

struct tran_fp_ff_config *ff_g_config;
static struct tran_fp_ff_config driver_config;
static struct work_struct ff_core_work;
static char ff_version[32];
static char ff_uevent_env_buf[0x80];
int g_log_level;

static void fpc1022_workqueue_notify(struct work_struct *work)
{
	sysfs_notify(&g_tran_fp_datap->pdev->dev.kobj, NULL, "irq");
}

static ssize_t irq_get(struct device *dev, struct device_attribute *attr, char *buf)
{
	int v = gpiod_get_raw_value(gpio_to_desc(g_tran_fp_datap->irq_gpio));

	return scnprintf(buf, PAGE_SIZE, "%i\n", v);
}

static ssize_t irq_ack(struct device *dev, struct device_attribute *attr,
		       const char *buf, size_t count)
{
	fp_info("---\n");
	return count;
}

static ssize_t fpc_ic_is_exist(struct device *dev, struct device_attribute *attr, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%i\n", g_tran_fp_datap->fpc_ic_exist);
}

static ssize_t clk_enable_set(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct tran_fp_data *d = g_tran_fp_datap;

	fp_dbg(" buff is %d \n", buf[0]);
	if (!d->spi) {
		fp_err(" spi clk NULL\n");
		return 0;
	}
	if (buf[0] == '1') {
		mt_spi_enable_master_clk(d->spi);
		fp_info(" enable spi clk \n");
	}
	if (buf[0] == '0') {
		mt_spi_disable_master_clk(d->spi);
		fp_info(" disable spi clk \n");
	}
	return 1;
}

static ssize_t do_wakeup_set(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct tran_fp_data *d = g_tran_fp_datap;

	if (!count)
		return -EINVAL;
	input_event(d->input, EV_KEY, KEY_POWER, 1);
	input_event(d->input, EV_KEY, KEY_POWER, 0);
	input_event(d->input, EV_SYN, SYN_REPORT, 0);
	return count;
}

static ssize_t wakeup_enable_set(struct device *dev, struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct tran_fp_data *d = g_tran_fp_datap;

	if (!strncmp(buf, "enable", 6)) {
		d->fpc_wakeup_enable = 1;
		smp_wmb();
	} else if (!strncmp(buf, "disable", 7)) {
		d->fpc_wakeup_enable = 0;
		smp_wmb();
	} else {
		return -EINVAL;
	}
	return count;
}

static ssize_t hw_reset_set(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	int ret;

	if (strncmp(buf, "reset", 5))
		return -EINVAL;
	ret = d->ops.reset_sensor(d, d->reset_low_us, d->reset_high_us);
	return ret ? ret : count;
}

static DEVICE_ATTR(irq, 0664, irq_get, irq_ack);
static DEVICE_ATTR(hw_reset, 0220, NULL, hw_reset_set);
static DEVICE_ATTR(wakeup_enable, 0220, NULL, wakeup_enable_set);
static DEVICE_ATTR(do_wakeup, 0220, NULL, do_wakeup_set);
static DEVICE_ATTR(clk_enable, 0220, NULL, clk_enable_set);
static DEVICE_ATTR(fpid_get, 0444, fpc_ic_is_exist, NULL);

static struct attribute *ff_attrs[] = {
	&dev_attr_irq.attr,
	&dev_attr_hw_reset.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_do_wakeup.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_fpid_get.attr,
	NULL,
};
static const struct attribute_group ff_sysfs_entries = { .attrs = ff_attrs };

static irqreturn_t fpc1022_irq_handler(int irq, void *arg)
{
	struct tran_fp_data *d = arg;

	smp_wmb();
	pm_wakeup_ws_event(d->ws, 500, false);
	queue_work(system_wq, &g_tran_fp_datap->work);
	return IRQ_HANDLED;
}

static int ff_fp_irq_init(void)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	int ret;

	fp_info("g_tran_fp_datap->irq = %d \n\n", d->irq);
	ret = devm_request_threaded_irq(&d->pdev->dev, d->irq, fpc1022_irq_handler, NULL,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT | IRQF_NO_SUSPEND,
					"fpc_irq", d);
	if (ret) {
		fp_err("request_irq failed ret = %d \n\n", ret);
		return ret;
	}
	g_tran_fp_req_irq_times = 1;
	ret = irq_set_irq_wake(d->irq, 1);
	if (ret < 0) {
		fp_err(" enable_irq_wake failed , ret = %d \n\n", ret);
		if (d->irq && g_tran_fp_req_irq_times == 1) {
			devm_free_irq(&d->pdev->dev, d->irq, d);
			g_tran_fp_req_irq_times = 0;
		}
	}
	return ret;
}

static int ff_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	fp_dbg(" enter\n\n");
	return 0;
}

int tran_fp_setup_fpc(struct tran_fp_data *d)
{
	int ret;

	fp_info("this is finger chip of FPC\n");
	g_fp_name_flg = FP_VENDOR_FPC;
	d->ops.irq_init = ff_fp_irq_init;
	d->ops.proc_init = fp_noop_proc;
	d->ops.proc_deinit = fp_noop_proc;
	d->misc.name = "fpc_fp";
	d->reset_low_us = 5000;
	d->reset_high_us = 2000;
	fp_set_names(d, "fpc_tee", NULL);
	d->vendor_sysfs = &ff_sysfs_entries;
	d->nb.notifier_call = ff_fb_notifier_callback;
	d->fpc_wakeup_enable = 0;
	INIT_WORK(&d->work, fpc1022_workqueue_notify);
	device_init_wakeup(&d->spi->dev, true);

	tran_fp_platform_driver_ptr()->driver.name = "fpc_spi";
	ret = platform_driver_register(tran_fp_platform_driver_ptr());
	if (ret) {
		fp_err("FPC register platform driver fail\n");
		return -EINVAL;
	}
	fp_info("FPC register platform driver success\n");
	return 0;
}

/* ---- Focaltech ---- */

static void ff_work_handler(struct work_struct *work)
{
	fp_dbg("enter ff_work_handler\n");
}

static void ff_ctl_device_event(struct work_struct *work)
{
	char *envp[] = { "FF_INTERRUPT", NULL };

	pm_wakeup_ws_event(g_tran_fp_datap->ws, jiffies_to_msecs(500), false);
	kobject_uevent_env(&g_tran_fp_datap->misc.this_device->kobj, KOBJ_CHANGE, envp);
}

irqreturn_t ff_ctl_device_irq(int irq, void *arg)
{
	struct tran_fp_data *d = arg;

	disable_irq_nosync(irq);
	queue_work(d->wq, &ff_core_work);
	if (d->irq == irq) {
		if (!ff_g_config || !ff_g_config->report_key_enable || !d->async)
			queue_work(system_wq, &d->work);
		else
			kill_fasync(&d->async, SIGIO, POLL_IN);
	}
	enable_irq(irq);
	return IRQ_HANDLED;
}

static int ftf_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	int *blank = data;
	const char *s;
	char *envp[2];

	if (event != MTK_DISP_EVENT_BLANK)
		return 0;
	fp_dbg("enter\n");
	if (*blank == MTK_DISP_BLANK_POWERDOWN)
		s = "FF_SCREEN_OFF";
	else if (*blank == MTK_DISP_BLANK_UNBLANK)
		s = "FF_SCREEN_ON";
	else
		s = "FF_SCREEN_??";
	envp[0] = (char *)s;
	envp[1] = NULL;
	kobject_uevent_env(&g_tran_fp_datap->misc.this_device->kobj, KOBJ_CHANGE, envp);
	fp_dbg("leave\n");
	return 1;
}

int focaltech_customize_input_init(struct tran_fp_data *d)
{
	int i;

	fp_dbg(" enter.\n\n");
	if (!d->input) {
		int ret = tran_fp_input_init();

		if (ret)
			return ret;
	}
	if (ff_g_config)
		for (i = 0; i < 8; i++)
			input_set_capability(d->input, EV_KEY, ff_g_config->keycode[i]);
	fp_dbg(" leave.\n\n");
	return 0;
}

const char *ff_ctl_get_version(void)
{
	ff_version[0] = 0;
	strcat(ff_version, "v2.1.1");
	strcat(ff_version, "-20240117");
	fp_info("version: '%s'.\n", ff_version);
	return ff_version;
}

void ff_log_printf(unsigned int level, const char *fmt, ...)
{
	static const char *const lvl_fmt[3] = {
		KERN_ERR "focaltech_fp: %s\n",
		KERN_WARNING "focaltech_fp: %s\n",
		KERN_NOTICE "focaltech_fp: %s\n",
	};
	va_list ap;
	int n;

	n = sprintf(ff_uevent_env_buf, "FF_LOG=%1d", level);
	va_start(ap, fmt);
	vsnprintf(ff_uevent_env_buf + strlen(ff_uevent_env_buf), 0x80 - n, fmt, ap);
	va_end(ap);
	if (g_tran_fp_datap && ff_g_config && ff_g_config->log_uevent) {
		char *envp[] = { ff_uevent_env_buf, NULL };

		kobject_uevent_env(&g_tran_fp_datap->misc.this_device->kobj, KOBJ_CHANGE, envp);
	}
	if (level - 3 < 3)
		printk(lvl_fmt[level - 3], ff_uevent_env_buf + strlen("FF_LOG=0"));
	else
		printk(KERN_DEBUG "focaltech_fp: %s\n", ff_uevent_env_buf + strlen("FF_LOG=0"));
}

void tran_fp_setup_focaltech(struct tran_fp_data *d)
{
	fp_info("this is finger chip of FOCALTECH\n");
	g_fp_name_flg = FP_VENDOR_FOCALTECH;
	d->misc.name = "focaltech_fp";
	d->ops.proc_init = fp_noop_proc;
	d->ops.proc_deinit = fp_noop_proc;
	d->ops.irq_init = fp_noop_irq_init;	/* ftf_fp_irq_init */
	d->reset_low_us = 5000;
	d->reset_high_us = 3000;
	fp_set_names(d, "focaltech_tee", NULL);
	d->nb.notifier_call = ftf_fb_notifier_callback;
	INIT_WORK(&d->work, ff_ctl_device_event);
	INIT_WORK(&ff_core_work, ff_work_handler);
}

/* the 0x58 byte driver config pushed by the HAL (FF_IOC_SYNC_CONFIG) */
int ff_sync_config(const void __user *arg)
{
	if (copy_from_user(&driver_config, arg, sizeof(driver_config))) {
		fp_err("copy_from_user(..) failed.\n");
		return -EFAULT;
	}
	ff_g_config = &driver_config;
	return 0;
}

/* ================================================================== */
/* Silead                                                              */
/* ================================================================== */

u8 silfp_dev_init_d[0x30] = {
	0, 8, 100, 0, 0x00, 0x12, 0x7a, 0,
	'/', 'd', 'e', 'v', '/', 's', 'p', 'i', 'd', 'e', 'v', '0', '.', '0', 0, 0,
	30, 0, 0, 0, 0, 0xa0, 0, 0x11, 0x51, 0x1e, 0xad, 0x0d,
};
int sil_debug_level = 1;
char sil_vendor_name[32];

int slf_write_reg(void *cfg, u8 reg, u32 val)
{
	struct tran_fp_data *d = g_tran_fp_datap;
	u8 *buf;
	int ret;

	buf = kzalloc(8, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf[0] = 0xff;
	buf[1] = val & 0xff;
	buf[2] = (val >> 8) & 0xff;
	buf[3] = (val >> 16) & 0xff;
	buf[4] = (val >> 24) & 0xff;
	buf[5] = reg;
	d->spi->controller_data = cfg;
	ret = tran_fp_spi_xfer(d, buf, NULL, 6);
	if (ret < 0)
		fp_err("silead spi_sync failed , ret = %d \n\n", ret);
	else
		ret = 6;
	kfree(buf);
	return ret;
}

void silfp_pwdn(struct tran_fp_data *d, u8 mode)
{
	int i;

	fp_dbg("[%s] enter, port=%d\n\n", __func__, d->reset_gpio);
	if (mode == 2) {
		d->ops.power_onoff(d, false);
		d->ops.power_init(d, false);
		for (i = 0; i < 200; i++)
			mdelay(1);
		d->ops.power_init(d, true);
		d->ops.power_onoff(d, true);
	}
	pinctrl_select_state(d->pinctrl, d->reset_low);
	if (d->sil_irq_freed)
		pinctrl_select_state(d->pinctrl, d->reset_high);
	if (mode == 1) {
		d->ops.power_onoff(d, false);
		d->ops.power_init(d, false);
	}
}

void silfp_wakelock_ctl(struct tran_fp_data *d, u8 on)
{
	if (!on)
		__pm_relax(d->sil_ws);
	else
		pm_wakeup_ws_event(d->sil_ws, 0x9c4, false);
}

irqreturn_t silfp_irq_handler(int irq, void *arg)
{
	struct tran_fp_data *d = arg;

	if (!d->sil_resetting) {
		pm_wakeup_ws_event(g_tran_fp_datap->ws, 0x9c4, false);
		queue_work(d->wq, &d->work);
		complete(&d->sil_irq_done);
	}
	return IRQ_HANDLED;
}

static void silfp_work_func(struct work_struct *work)
{
	struct tran_fp_data *d = container_of(work, struct tran_fp_data, work);

	tran_netlink_send(d, TFP_MSG_IRQ);
}

static int sif_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	struct tran_fp_data *d = nb_to_data(nb);
	int *blank = data;
	u8 msg;

	if (event != MTK_DISP_EVENT_BLANK)
		return 0;
	fp_dbg("[%s] enter, blank=0x%x\n\n", __func__, *blank);
	if (*blank == MTK_DISP_BLANK_POWERDOWN) {
		fp_info("[%s] LCD OFF\n\n", __func__);
		d->irq_state = 1;
		msg = TFP_MSG_SCREEN_OFF;
	} else if (*blank == MTK_DISP_BLANK_UNBLANK) {
		fp_info("[%s] LCD ON\n\n", __func__);
		msg = TFP_MSG_SCREEN_ON;
		d->irq_state = 0;
	} else {
		fp_info("[%s] Unknown notifier\n\n", __func__);
		return 0;
	}
	tran_netlink_send(d, msg);
	return 0;
}

static const u16 silfp_default_keys[7] = { 0x67, 0x6c, 0x69, 0x6a, 0x1c, 0x8b, 0x9e };

int silfp_keyevent(struct tran_fp_data *d, struct tran_fp_key_event *ev)
{
	unsigned int key = ev->key;
	unsigned int code, value;
	bool pressed;

	if (!d->input) {
		fp_err("[%s] invalid input device\n\n", __func__);
		return -1;
	}

	if (key >= 1 && key <= 9) {
		unsigned int idx;

		if (key == 9) {
			ev->key = 5;
			ev->value = 0;
			idx = 4;
			key = 5;
		} else if (key == 8) {
			ev->key = 5;
			ev->value = 1;
			idx = 4;
			key = 5;
		} else {
			idx = key - 1;
		}
		if (d->sil_kmap[idx]) {
			fp_info("[%s] custom-key %d\n\n", __func__, d->sil_kmap[idx]);
			code = d->sil_kmap[ev->key - 1];
			if (!code)
				return 0;
			value = ev->value;
			if (value == 2) {
				input_event(d->input, EV_KEY, code, 1);
				input_event(d->input, EV_SYN, SYN_REPORT, 0);
				code = d->sil_kmap[ev->key - 1];
				pressed = false;
			} else {
				pressed = value != 0;
			}
			goto report;
		}
	}

	if (key >= 1 && key <= 7) {
		code = silfp_default_keys[key - 1];
		fp_info("[%s] key %d\n\n", __func__, code);
		if (ev->value == 2) {
			input_event(d->input, EV_KEY, code, 1);
			input_event(d->input, EV_SYN, SYN_REPORT, 0);
			pressed = false;
		} else {
			pressed = ev->value != 0;
		}
		goto report;
	}

	fp_info("[%s] unregister custom-key %d\n\n", __func__, ev->key);
	code = ev->key;
	pressed = ev->value != 0;
report:
	input_event(d->input, EV_KEY, code, pressed);
	input_event(d->input, EV_SYN, SYN_REPORT, 0);
	return 0;
}

static int silfp_proc_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%s\n", sil_vendor_name);
	return 0;
}

static int silfp_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, silfp_proc_show, NULL);
}

static const struct proc_ops silfp_proc_fops = {
	.proc_open = silfp_proc_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

int silfp_proc_create_node(struct tran_fp_data *d)
{
	if (!d->sil_proc) {
		d->sil_proc = proc_create("fp_id", 0666, NULL, &silfp_proc_fops);
		if (!d->sil_proc) {
			fp_err("Create entry %s under /proc/ error!\n\n", "fp_id");
			return -ENOMEM;
		}
	}
	return 0;
}

static int sif_proc_init(struct tran_fp_data *d)
{
	if (d)
		d->sil_proc = NULL;
	return 0;
}

static int sif_proc_deinit(struct tran_fp_data *d)
{
	if (d && d->sil_proc) {
		remove_proc_entry("fp_id", NULL);
		d->sil_proc = NULL;
	}
	return 0;
}

void tran_fp_setup_silead(struct tran_fp_data *d, const u8 *id)
{
	const char *tee = "silead_tee";
	const char *ic = NULL;

	fp_info("this is finger chip of SILEAD\n");
	g_fp_name_flg = FP_VENDOR_SILEAD;
	d->misc.name = "silead_fp";
	d->ops.irq_init = fp_noop_irq_init;	/* sif_fp_irq_init */
	d->ops.proc_init = sif_proc_init;
	d->ops.proc_deinit = sif_proc_deinit;
	d->reset_low_us = 5000;
	d->reset_high_us = 3000;

	if (id[2] == 'W' && id[3] == 'a') {
		fp_info("this is capacity FP of GSL6157\n");
		ic = "GSL6157";
	} else if (id[2] == 'Y' && id[3] == 'a') {
		fp_info("this is capacity FP of GSL6159\n");
		ic = "GSL6159";
	} else if (id[2] == 0x15 && id[3] == 'p') {
		fp_info("this is optical FP of 7015(7002)\n");
		tee = "silead_opt_tee";
		ic = "GSL7002";
	} else if (id[3] == 'r') {
		fp_info("this is optic FP of Silead\n");
	}
	fp_set_names(d, tee, ic);

	fp_info("silead IC shut down to avoid RF interference\n");
	slf_write_reg(&tran_chip_config, 0xe4, 0xb5);
	d->sil_ws = wakeup_source_register(NULL, "silfp_wakelock_hal");
	d->sil_users = 0;
	INIT_WORK(&d->work, silfp_work_func);
	d->sil_resetting = 0;
	init_completion(&d->sil_irq_done);
	d->nb.notifier_call = sif_fb_notifier_callback;
}

/* ================================================================== */
/* OXI                                                                 */
/* ================================================================== */

static int of_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	return 0;
}

void tran_fp_setup_oxi(struct tran_fp_data *d)
{
	fp_info("this is finger chip of OXI\n");
	g_fp_name_flg = FP_VENDOR_OXI;
	d->misc.name = "oxifp";
	d->ops.irq_init = fp_noop_irq_init;
	d->ops.proc_init = fp_noop_proc;
	d->ops.proc_deinit = fp_noop_proc;
	d->reset_low_us = 10000;
	d->reset_high_us = 10000;
	fp_set_names(d, "oxi_tee", NULL);
	d->nb.notifier_call = of_fb_notifier_callback;
}

/* ================================================================== */
/* Egis                                                                */
/* ================================================================== */

static irqreturn_t fp_eint_func(int irq, void *arg)
{
	struct tran_fp_data *d = arg;

	if (d->egis_int_count == 0)
		mod_timer(&d->egis_timer, jiffies + msecs_to_jiffies(d->egis_period));
	d->egis_int_count++;
	fp_info(" fps_ints.int_count=%d \n", d->egis_int_count);
	pm_wakeup_dev_event(&d->spi->dev, 2000, false);
	return IRQ_HANDLED;
}

static irqreturn_t fp_eint_func_ll(int irq, void *arg)
{
	struct tran_fp_data *d = arg;
	unsigned long flags;

	fp_info(" enter \n");
	spin_lock_irqsave(&d->egis_lock, flags);
	if (d->egis_irq_en == 1) {
		d->egis_irq_flag = 1;
		disable_irq_nosync(d->irq);
		fp_info(" DRDY_IRQ_DISABLE \n");
		d->egis_irq_en = 0;
	}
	spin_unlock_irqrestore(&d->egis_lock, flags);
	wake_up_interruptible(&d->wq_irq_return);
	pm_wakeup_dev_event(&d->spi->dev, 2000, false);
	return IRQ_HANDLED;
}

static void egisfp_interrupt_timer_call(struct timer_list *t)
{
	struct tran_fp_data *d = from_timer(d, t, egis_timer);

	fp_info(" interrupt count = %d \n\n", d->egis_int_count);
	if (d->egis_int_count < d->egis_threshold) {
		fp_info(" interrupt not triggered \n");
	} else {
		d->egis_irq_flag = 1;
		fp_info(" interrupt triggered \n");
	}
	d->egis_int_count = 0;
	wake_up_interruptible(&d->wq_irq_return);
}

int egisfp_interrupt_init(struct tran_fp_data *d, u32 mode, u32 period, u32 threshold)
{
	unsigned long flags;
	irq_handler_t fn = fp_eint_func;
	unsigned int trig;
	int ret;

	fp_info(" mode = %d period = %d threshold = %d \n\n", mode, period, threshold);
	fp_info(" irq = %d  pin = %d \n\n", d->irq, d->irq_gpio);
	d->egis_period = period;
	d->egis_threshold = threshold;
	d->egis_int_count = 0;
	d->egis_irq_flag = 0;
	d->egis_abort = 0;

	if (!g_tran_fp_req_irq_times) {
		fp_info("current flag : %d disable: %d enable: %d \n\n", d->egis_irq_en, 0, 1);
		switch (mode) {
		case 0:
			fp_info("EDGE_TRIGGER_FALLING \n\n");
			trig = IRQF_TRIGGER_FALLING;
			break;
		case 1:
			fp_info("EDGE_TRIGGER_RISING \n\n");
			trig = IRQF_TRIGGER_RISING;
			break;
		case 2:
			fp_info("LEVEL_TRIGGER_LOW \n\n");
			trig = IRQF_TRIGGER_LOW;
			fn = fp_eint_func_ll;
			break;
		case 3:
			fp_info("LEVEL_TRIGGER_HIGH \n\n");
			trig = IRQF_TRIGGER_HIGH;
			fn = fp_eint_func_ll;
			break;
		default:
			trig = 0;
			goto skip_request;
		}
		ret = request_threaded_irq(d->irq, fn, NULL, trig, "fp_detect-eint", d);
		if (ret) {
			fp_err("request_irq failed return %d \n\n", ret);
			return ret;
		}
skip_request:
		g_tran_fp_req_irq_times = 1;
		disable_irq_nosync(d->irq);
		fp_info("request_irq return %d \n\n", 0);
	}

	fp_dbg("current flag : %d disable: %d enable: %d \n\n", d->egis_irq_en, 0, 1);
	spin_lock_irqsave(&d->egis_lock, flags);
	if (!d->egis_irq_en) {
		d->egis_irq_en = 1;
		fp_info("enable irq with mode = %d \n\n", mode);
		irq_set_irq_wake(d->irq, 1);
		enable_irq(d->irq);
	}
	spin_unlock_irqrestore(&d->egis_lock, flags);
	return 0;
}

int egisfp_interrupt_free(struct tran_fp_data *d)
{
	unsigned long flags;

	fp_dbg(" enter \n");
	spin_lock_irqsave(&d->egis_lock, flags);
	d->egis_irq_flag = 0;
	if (d->egis_irq_en == 1) {
		fp_dbg(" irq disable \n");
		disable_irq_nosync(d->irq);
		del_timer_sync(&d->egis_timer);
		d->egis_irq_en = 0;
	}
	spin_unlock_irqrestore(&d->egis_lock, flags);
	return 0;
}

int egf_key_nav_adjust(struct tran_fp_key_event *ev, unsigned int cmd)
{
	static const u8 map[9] = { 0xfe, 3, 8, 9, 10, 0xb, 0x13, 0x14, 1 };

	if (cmd == 0x31 && ev->key < ARRAY_SIZE(map))
		ev->key = map[ev->key];
	return 0;
}

static int egis_customize_input_init(struct tran_fp_data *d)
{
	input_set_capability(d->input, EV_KEY, KEY_PAGEUP);
	input_set_capability(d->input, EV_KEY, KEY_PAGEDOWN);
	input_set_capability(d->input, EV_KEY, KEY_F28_TRAN);
	return 0;
}

static int egf_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	struct tran_fp_data *d = nb_to_data(nb);
	int *blank = data;

	if (event != MTK_DISP_EVENT_BLANK)
		return 0;
	if (*blank == MTK_DISP_BLANK_POWERDOWN) {
		fp_info("==FB_BLANK_POWERDOWN==\n\n");
		mutex_lock(&d->buf_lock);
		d->cdf_screen_on = 0;
	} else if (*blank == MTK_DISP_BLANK_UNBLANK) {
		fp_info("==FB_BLANK_UNBLANK==\n\n");
		mutex_lock(&d->buf_lock);
		d->cdf_screen_on = 1;
	} else {
		return 0;
	}
	mutex_unlock(&d->buf_lock);
	return 0;
}

void tran_fp_setup_egis(struct tran_fp_data *d)
{
	fp_info("this is finger chip of EGIS\n");
	g_fp_name_flg = FP_VENDOR_EGIS;
	d->misc.name = "esfp0";
	d->ops.irq_init = fp_noop_irq_init;	/* egf_fp_irq_init */
	d->ops.proc_init = fp_noop_proc;
	d->ops.proc_deinit = fp_noop_proc;
	d->reset_low_us = 3000;
	d->reset_high_us = 12000;
	fp_set_names(d, "egis_tee", NULL);
	spin_lock_init(&d->egis_lock);
	timer_setup(&d->egis_timer, egisfp_interrupt_timer_call, 0);
	d->ops.customize_input = egis_customize_input_init;
	d->nb.notifier_call = egf_fb_notifier_callback;
	d->key_adjust = egf_key_nav_adjust;
}
