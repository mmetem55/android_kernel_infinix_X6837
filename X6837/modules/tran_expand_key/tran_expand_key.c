// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion expanded key handling:
 *  - "lpr": long power-key press reset. After the power key is held for
 *    ~7.5 s the filesystems are synced and the device is restarted.
 *  - "manual hang": Vol-Up + Vol-Down held for 10 s, then released within
 *    6 s, followed by 3 Vol-Up presses within 5 s triggers a manual hang
 *    dump through monitor_hang.
 * Both features can be disabled from the Transsion cloud engine
 * (ids 1003000002 / 1003000004). The key events are fed by mtk-pmic-keys.
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/hrtimer.h>
#include <linux/jiffies.h>
#include <linux/delay.h>
#include <linux/notifier.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/input-event-codes.h>

#include "transsion_tranlog.h"

#define CLOUD_ID_LPR		"1003000002"
#define CLOUD_ID_HANG		"1003000004"

#define LPR_DELAY_SEC		7
#define LPR_MAX_LOOPS		75			/* 75 * 100ms */
#define LPR_LONGPRESS_J		0x753			/* 1875 jiffies (7.5s @ HZ=250) */
#define LPR_SYNC_J		0x4e2			/* 1250 jiffies (5s) */
#define HANG_COMBO_REL_J	0x5dc			/* 1500 jiffies (6s) */
#define HANG_UP_WINDOW_J	0x4e2			/* 1250 jiffies (5s) */
#define HANG_TIMER_NS		10000000000ULL		/* 10s */

#define MT6366_PWRKEY_IRQ	0x30
#define MT6366_PWRKEY_REL_IRQ	0x32
#define MT6363_PWRKEY_REL_IRQ	0x33
#define MT6983_VOLDOWN_PRESS	0x31
#define MT6983_VOLDOWN_REL	0x34

struct cloudengine_cfg {
	char *id;
	char *config;
};

/* monitor_hang */
extern bool Mannual_hang;
extern wait_queue_head_t manual_two_key_hang;
/* mtk-pmic-keys */
extern int read_pmic_power_deb_reg(void);
extern void set_hardreboot_default_8s(void);
extern void set_hardreboot_11s(void);

static struct hrtimer manual_hang_timer;
static bool is_cloud_engine_notifier_registed_hang;
static bool is_cloud_engine_notifier_registed_lpr;
static bool is_already_getcloudkey_hang;
static bool hang_long_feature_enable;
static bool is_already_getcloudkey_lpr;
static bool lpr_long_feature_enable;
static bool g_lpr_en;
static bool g_is_powerkey_pressed;
static unsigned long g_tran_press_time;

static int volup_pressed;
static int voldown_pressed;
static bool double_key_10s_done;
static bool double_key_realse_under_6s;
static bool timer_started;
static unsigned long after_double_key_start;
static unsigned long after_double_key_end;
static int up_press_times;

void lpr_work(struct work_struct *work);
static void lpr_reset_work(struct work_struct *work);
static struct work_struct g_lpr_worker = __WORK_INITIALIZER(g_lpr_worker, lpr_work);
static struct delayed_work g_lpr_reset_worker;

static enum hrtimer_restart manual_hang_timer_func(struct hrtimer *timer)
{
	printk(KERN_INFO "[sean]transsion manual dump, volup & voldown pressed !\n");
	printk(KERN_INFO "Hang_Detect trigger_hangdb by developer\n");
	double_key_10s_done = true;
	after_double_key_start = jiffies;
	return HRTIMER_NORESTART;
}

static int hang_cloud_enable_change(struct notifier_block *nb,
				    unsigned long action, void *data)
{
	struct cloudengine_cfg *cfg = data;

	if (!cfg)
		return -1;

	if (!strcmp(cfg->id, CLOUD_ID_HANG)) {
		printk(KERN_ERR "hang cloudengine recv id:%s, config:%s\n",
		       cfg->id, cfg->config);
		is_already_getcloudkey_hang = false;
		hang_long_feature_enable = false;
		cloudengine_feed_back(CLOUD_ID_HANG, 1);
	}
	return 0;
}

static struct notifier_block hang_notifier_block = {
	.notifier_call = hang_cloud_enable_change,
};

static int lpr_cloud_enable_change(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct cloudengine_cfg *cfg = data;

	if (!cfg)
		return -1;

	if (!strcmp(cfg->id, CLOUD_ID_LPR)) {
		printk(KERN_ERR "lpr cloudengine recv id:%s, config:%s\n",
		       cfg->id, cfg->config);
		is_already_getcloudkey_lpr = false;
		lpr_long_feature_enable = false;
		cloudengine_feed_back(CLOUD_ID_LPR, 1);
	}
	return 0;
}

static struct notifier_block lpr_notifier_block = {
	.notifier_call = lpr_cloud_enable_change,
};

void tran_manual_hang_init(void)
{
	char ver[8] = "v1.0";

	hrtimer_init(&manual_hang_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	manual_hang_timer.function = manual_hang_timer_func;

	if (!is_cloud_engine_notifier_registed_hang) {
		if (!register_cloudengine_notifier(CLOUD_ID_HANG, ver,
						   &hang_notifier_block)) {
			is_cloud_engine_notifier_registed_hang = true;
			printk(KERN_INFO "hang_cloud_enable cloud control,cloud_engine_hang_init successfull");
		} else {
			printk(KERN_INFO "hang_cloud_enable cloud control,cloud_engine_hang_init failed");
		}
	}
}
EXPORT_SYMBOL(tran_manual_hang_init);

static void update_key_state(void)
{
	const char *val;

	if (is_already_getcloudkey_hang) {
		if (hang_long_feature_enable) {
			printk(KERN_INFO "hang_cloud value is false");
			return;
		}
	} else {
		val = cloudengine_getStringByID(CLOUD_ID_HANG, "hang_cloud_enable");
		if (val && !strcmp("false", val)) {
			hang_long_feature_enable = true;
			is_already_getcloudkey_hang = true;
			printk(KERN_INFO "hang_cloud value is false");
			return;
		}
		hang_long_feature_enable = false;
		is_already_getcloudkey_hang = true;
	}

	printk(KERN_INFO "keys state: volup_pressed(%d), voldown_pressed(%d)\n",
	       volup_pressed, voldown_pressed);

	if (double_key_10s_done && !volup_pressed && !voldown_pressed) {
		if ((long)(after_double_key_start - jiffies + HANG_COMBO_REL_J) >= 0) {
			double_key_realse_under_6s = true;
			after_double_key_end = jiffies;
		}
		double_key_10s_done = false;
	}

	if (double_key_realse_under_6s) {
		if (volup_pressed && !voldown_pressed)
			up_press_times++;

		printk(KERN_INFO "keys state: (jiffies -after_double_key_end )/HZ = %d ,up_press_times = (%d) \n ",
		       (int)((jiffies - after_double_key_end) / HZ), up_press_times);

		if (up_press_times == 3 &&
		    (long)(after_double_key_end - jiffies + HANG_UP_WINDOW_J) >= 0) {
			Mannual_hang = true;
			wake_up(&manual_two_key_hang);
			printk(KERN_INFO "keys state: success %d\n", up_press_times);
			double_key_realse_under_6s = false;
			up_press_times = 0;
		} else if (voldown_pressed ||
			   (long)(after_double_key_end - jiffies + HANG_UP_WINDOW_J) < 0) {
			double_key_realse_under_6s = false;
			up_press_times = 0;
			printk(KERN_INFO "keys state: overtime or down pressed\n");
		}
	}

	if (volup_pressed && voldown_pressed) {
		timer_started = true;
		hrtimer_start_range_ns(&manual_hang_timer, HANG_TIMER_NS, 0,
				       HRTIMER_MODE_REL);
		printk(KERN_INFO "manual_hang_timer started\n");
	} else if (timer_started) {
		hrtimer_cancel(&manual_hang_timer);
		timer_started = false;
		printk(KERN_INFO "manual_hang_timer canceled\n");
	}
}

void manual_hang_process_volumedown_mt6983(int hw_irq)
{
	printk("sean down %d", hw_irq);
	if (hw_irq == MT6983_VOLDOWN_PRESS)
		voldown_pressed = 1;
	else if (hw_irq == MT6983_VOLDOWN_REL)
		voldown_pressed = 0;
	else
		return;
	update_key_state();
}
EXPORT_SYMBOL(manual_hang_process_volumedown_mt6983);

void manual_hang_process(int code, short value)
{
	printk("KEY_VOLUMEUP=%d,KEY_VOLUMEDOWN=%d\n", KEY_VOLUMEUP, KEY_VOLUMEDOWN);
	printk("manual_hang_process hang %d -%d\n ", value, code);

	if (value == 0) {
		if (code == KEY_VOLUMEDOWN)
			voldown_pressed = 0;
		else if (code == KEY_VOLUMEUP)
			volup_pressed = 0;
		else
			return;
	} else {
		if (code == KEY_VOLUMEDOWN)
			voldown_pressed = 1;
		else if (code == KEY_VOLUMEUP)
			volup_pressed = 1;
		else
			return;
	}
	update_key_state();
}
EXPORT_SYMBOL(manual_hang_process);

void lpr_work(struct work_struct *work)
{
	static bool lpr_work_running;
	unsigned long press = g_tran_press_time;
	bool synced = false;
	int i = 0;
	int tenths;

	printk(KERN_INFO "lpr: delaytime = %d s %d %d\n", LPR_DELAY_SEC,
	       lpr_work_running, g_is_powerkey_pressed);

	if (lpr_work_running || !g_is_powerkey_pressed)
		return;

	lpr_work_running = true;
	do {
		if ((long)(jiffies - (press + LPR_LONGPRESS_J)) >= 0 ||
		    !g_is_powerkey_pressed) {
			if ((long)(jiffies - (press + LPR_LONGPRESS_J)) < 0)
				goto out;
			break;
		}
		if (synced || (long)(jiffies - (press + LPR_SYNC_J)) < 0) {
			msleep(100);
		} else {
			printk(KERN_INFO "lpr: sys_sync start\n");
			ksys_sync_helper();
			printk(KERN_INFO "lpr: sys_sync done\n");
			synced = true;
		}
		i++;
	} while (i != LPR_MAX_LOOPS);

	if (i && g_is_powerkey_pressed) {
		if (read_pmic_power_deb_reg() & 1)
			return;
		printk(KERN_INFO "lpr: sys_sync start\n");
		ksys_sync_helper();
		printk(KERN_INFO "lpr: sys_sync end\n");
		tenths = (int)((((jiffies - press) * 5) & LONG_MAX) / 125);
		printk(KERN_INFO "lpr: reset device after power press %d.%d sec (%d)\n",
		       tenths / 10, tenths % 10, i);
		msleep(200);
		kernel_restart("Say Goodbye to the world ...");
	}
out:
	lpr_work_running = false;
}
EXPORT_SYMBOL(lpr_work);

static void start_lpr_worker(void)
{
	const char *val;

	if (!is_already_getcloudkey_lpr) {
		val = cloudengine_getStringByID(CLOUD_ID_LPR, "lpr_cloud_enable");
		if (!val) {
			lpr_long_feature_enable = false;
		} else if (!strcmp("false", val)) {
			lpr_long_feature_enable = true;
			set_hardreboot_default_8s();
		} else {
			lpr_long_feature_enable = false;
			set_hardreboot_11s();
		}
		is_already_getcloudkey_lpr = true;
	}

	if (lpr_long_feature_enable) {
		printk(KERN_INFO "lpr_cloud value is false");
		return;
	}

	g_tran_press_time = jiffies;
	if (!work_pending(&g_lpr_worker))
		queue_work(system_wq, &g_lpr_worker);
}

void lpr_trigger_mt6366(int hw_irq)
{
	if (!g_lpr_en)
		return;

	if (hw_irq == MT6366_PWRKEY_REL_IRQ) {
		printk(KERN_INFO "lpr: powerkey released <hw_irq=%d> !\n", hw_irq);
		g_is_powerkey_pressed = false;
	} else if (hw_irq == MT6366_PWRKEY_IRQ) {
		printk(KERN_INFO "lpr: powerkey pressed <hw_irq=%d> !\n", hw_irq);
		g_is_powerkey_pressed = true;
		start_lpr_worker();
	}
}
EXPORT_SYMBOL(lpr_trigger_mt6366);

void lpr_trigger_mt6363(int hw_irq)
{
	if (!g_lpr_en)
		return;

	if (hw_irq == MT6363_PWRKEY_REL_IRQ) {
		printk(KERN_INFO "lpr: powerkey released <hw_irq=%d> !\n", hw_irq);
		g_is_powerkey_pressed = false;
	} else if (hw_irq == MT6366_PWRKEY_IRQ) {
		printk(KERN_INFO "lpr: powerkey pressed <hw_irq=%d> !\n", hw_irq);
		g_is_powerkey_pressed = true;
		start_lpr_worker();
	}
}
EXPORT_SYMBOL(lpr_trigger_mt6363);

static void lpr_reset_work(struct work_struct *work)
{
	char ver[8] = "v1.0";

	if (!is_cloud_engine_notifier_registed_lpr) {
		if (!register_cloudengine_notifier(CLOUD_ID_LPR, ver,
						   &lpr_notifier_block)) {
			is_cloud_engine_notifier_registed_lpr = true;
			printk(KERN_INFO "lpr_cloud_enable cloud control,cloud_engine_lpr_init successfull");
		} else {
			printk(KERN_INFO "lpr_cloud_enable cloud control,cloud_engine_lpr_init failed");
		}
	}
	set_hardreboot_11s();
	g_lpr_en = true;
}

static int __init tran_expand_key_init(void)
{
	INIT_DELAYED_WORK(&g_lpr_reset_worker, lpr_reset_work);
	queue_delayed_work(system_wq, &g_lpr_reset_worker, 15000);
	return 0;
}

module_init(tran_expand_key_init);
MODULE_LICENSE("GPL");
