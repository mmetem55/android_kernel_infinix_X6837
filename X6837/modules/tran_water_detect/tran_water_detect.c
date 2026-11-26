// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion water (liquid) detection on the type-c SBU lines.
 *
 * Reconstructed from tran_water_detect.ko.  A polling thread toggles two
 * GPIOs on the SBU pins and decides whether the connector is wet; the result
 * is reported through a uevent, the tranlog cloud engine and the
 * "water_detect" tran_device consumed by tran_chg.
 */

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/hrtimer.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/wait.h>

#include "charger_class.h"
#include "tran_common_class.h"
#include "transsion_tranlog.h"

/* exported by mtk_chg_type_det */
extern void tran_ignore_water(void);
/* exported by bootprof */
extern bool mt_boot_finish(void);

#define WD_LOG(lvl, fmt, ...)	pr_##lvl("[WATER_DETECT] " fmt, ##__VA_ARGS__)

#define WD_TID			0xd1cb5c7901ULL
#define WD_CLOUD_ID		"1003000005"
#define WD_CLOUD_VER		"v1.x"
#define WD_DEFAULT_POLL_SEC	5

/* props of the "water_detect" tran_device */
#define WD_PROP_GET_STATE	0
#define WD_PROP_USER_CMD	1
#define WD_PROP_IGNORE_PLUG	2
#define WD_PROP_PLUG_OUT	4
/* user commands */
#define WD_USER_DRY_ONCE	5
#define WD_USER_IGNORE		10
/* props of the tran_chg_control device */
#define TCC_PROP_WATER_SET	10
#define TCC_PROP_WATER_CLR	0xb

enum wd_scheme {
	WD_SCHEME_NONE,
	WD_SCHEME_GPIO,
};

struct wd_info {
	struct platform_device *pdev;
	struct device *dev;
	struct tran_device *tran_dev;
	struct tran_device *tcc_dev;
	struct tran_properties props;
	struct charger_device *chg_dev;
	bool is_water;
	wait_queue_head_t wait_que;
	int wake;
	u32 polling_interval;
	struct hrtimer timer;
	struct task_struct *thread;
	struct wakeup_source *ws;
	struct mutex thread_lock;
	int enabled;		/* detection is armed (charger plugged) */
	bool kpoc;
	int user_cmd;
	int ignore_plug;
	u32 scheme;
	int gpio_x;
	int gpio_y;
};

static bool g_fake_flooding_water;
module_param(g_fake_flooding_water, bool, 0644);

static int wd_cloud_feedback;
static bool g_tid_state;

static void wd_send_data(int msg_type)
{
	struct tranlog_msg *msg;
	const char *tag;
	int val;

	if (!g_tid_state) {
		WD_LOG(err, "%s: tid err, return\n", __func__);
		return;
	}
	WD_LOG(info, "%s: msg_type:%d\n", __func__, msg_type);
	msg = alloc_msg();
	switch (msg_type) {
	case 2:
		val = 10;
		tag = "user_select";
		break;
	case 1:
		val = 5;
		tag = "user_select";
		break;
	case 0:
		val = 1;
		tag = "trigger";
		break;
	default:
		WD_LOG(err, "%s: UNKNOWN msg type:%d\n", __func__, msg_type);
		goto out;
	}
	msg_put_int(&msg, "int", val);
	submit_msg(&msg, 1, WD_TID, tag);
out:
	free_msg(&msg);
}

/* uevent: UEVENT_NAME=<pdev name> WATER_STATE=<0|1> */
static int wd_uevent(struct wd_info *info, bool state, const char *prefix)
{
	char *envp[3] = {};
	char name_buf[56] = {};
	char state_buf[56] = {};
	char *page;
	int n, idx = 0;

	page = (char *)get_zeroed_page(GFP_KERNEL);
	if (!page) {
		dev_err(&info->pdev->dev, "out of memory in extcon_set_state\n");
		return -ENOMEM;
	}
	n = sprintf(page, "%s\n", info->pdev->name);
	if (n > 0) {
		if (page[n - 1] == '\n')
			page[n - 1] = '\0';
		snprintf(name_buf, sizeof(name_buf) - 6, "UEVENT_NAME=%s", page);
		envp[idx++] = name_buf;
	}
	n = sprintf(page, "%d\n", state);
	if (n > 0) {
		if (page[n - 1] == '\n')
			page[n - 1] = '\0';
		snprintf(state_buf, sizeof(state_buf) - 6, "WATER_STATE=%s", page);
		envp[idx++] = state_buf;
	}
	envp[idx] = NULL;
	dev_err(&info->pdev->dev, "%sname_buf:%s\n", prefix, name_buf);
	dev_err(&info->pdev->dev, "%sstate_buf:%s\n", prefix, state_buf);
	kobject_uevent_env(&info->pdev->dev.kobj, KOBJ_CHANGE, envp);
	free_pages((unsigned long)page, 0);
	return 0;
}

static void tran_water_send_uevent_env(struct wd_info *info, bool state)
{
	union com_propval val = { .intval = 1 };

	tran_dev_set_prop(info->tcc_dev,
			  (enum tran_common_prop)(state ? TCC_PROP_WATER_SET : TCC_PROP_WATER_CLR),
			  &val);
	wd_uevent(info, state, "");
}

static void tran_water_plug_out_reset(struct wd_info *info)
{
	union com_propval val = { .intval = 1 };

	hrtimer_cancel(&info->timer);
	info->is_water = false;
	info->wake = 0;
	info->kpoc = false;
	tran_dev_set_prop(info->tcc_dev, (enum tran_common_prop)TCC_PROP_WATER_CLR, &val);
	wd_uevent(info, false, "plug out ");
}

/* returns true when the SBU lines read back wrongly (wet connector) */
static bool wd_gpio_is_water_detected(struct wd_info *info)
{
	int st;

	gpiod_set_raw_value(gpio_to_desc(info->gpio_y), 1);
	gpiod_set_raw_value(gpio_to_desc(info->gpio_x), 1);
	msleep(50);
	st = gpiod_get_raw_value(gpio_to_desc(info->gpio_y));
	if (st == 1) {
		WD_LOG(err, "%s: SBUx the earthing short circuit, gpio_status:%d\n",
		       "wd_gpio_is_water_detected", st);
		return true;
	}
	WD_LOG(info, "%s: debug 1, gpio_status:%d\n", "wd_gpio_is_water_detected", st);

	gpiod_set_raw_value(gpio_to_desc(info->gpio_x), 0);
	msleep(50);
	st = gpiod_get_raw_value(gpio_to_desc(info->gpio_y));
	if (st == 0) {
		WD_LOG(err, "%s: SBUx the vbus is short-circuited, gpio_status:%d\n",
		       "wd_gpio_is_water_detected", st);
		return true;
	}
	WD_LOG(info, "%s: debug 2, gpio_status:%d\n", "wd_gpio_is_water_detected", st);
	return false;
}

static void wd_update_status(struct wd_info *info)
{
	int interval;
	bool rearm = true;

	if (info->kpoc)
		return;
	interval = info->polling_interval;

	if (wd_cloud_feedback > 1) {
		int en = cloudengine_getIntByID(WD_CLOUD_ID, "tran_wd_enable");

		pr_err("cloudengine get wd cloud en val %d\n", en);
		if (!en) {
			info->is_water = false;
			return;
		}
	}

	if (!info->is_water && info->enabled) {
		if (!info->chg_dev) {
			info->chg_dev = get_charger_by_name("primary_chg");
			if (!info->chg_dev) {
				WD_LOG(err, "%s: get charger device fail\n", "tran_water_detect");
				goto done;
			}
		}
		if (!info->tcc_dev) {
			info->tcc_dev = tran_get_by_name("tran_chg_control");
			if (!info->tcc_dev) {
				WD_LOG(err, "%s: get tcc device fail\n", "tran_water_detect");
				goto done;
			}
		}
		if (g_fake_flooding_water)
			info->is_water = true;
		else if (info->scheme == WD_SCHEME_GPIO)
			info->is_water = wd_gpio_is_water_detected(info);
	}
done:
	if (!info->enabled) {
		info->is_water = false;
	} else if (info->is_water && mt_boot_finish()) {
		tran_water_send_uevent_env(info, info->is_water);
		wd_send_data(0);
		WD_LOG(info, "%s: trigger is water = %d\n", __func__, info->is_water);
		return;
	}

	WD_LOG(info, "%s: is_water = %d\n", __func__, info->is_water);
	if (info->enabled && rearm)
		hrtimer_start(&info->timer, ns_to_ktime((u64)interval * NSEC_PER_SEC),
			      HRTIMER_MODE_REL);
}

static int water_detect_monitor(void *data)
{
	struct wd_info *info = data;

	while (!kthread_should_stop()) {
		wait_event_interruptible_exclusive(info->wait_que,
						   info->wake > 0 || kthread_should_stop());
		if (kthread_should_stop())
			break;

		__pm_stay_awake(info->ws);
		mutex_lock(&info->thread_lock);
		if (info->wake > 0 && !info->kpoc) {
			info->wake = 0;
			wd_update_status(info);
		}
		mutex_unlock(&info->thread_lock);
		__pm_relax(info->ws);
	}
	return 0;
}

static enum hrtimer_restart wd_hrtimer_func(struct hrtimer *timer)
{
	struct wd_info *info = container_of(timer, struct wd_info, timer);

	info->wake = 1;
	wake_up(&info->wait_que);
	return HRTIMER_NORESTART;
}

static int wd_tid_state_change(struct notifier_block *nb, unsigned long event, void *data)
{
	g_tid_state = is_tid_enable(WD_TID);
	WD_LOG(info, "%s: %s:g_tid_state:%d\n", __func__, __func__, g_tid_state);
	return 0;
}

static int wd_notifier_call(struct notifier_block *nb, unsigned long event, void *data)
{
	struct { const char *id; const char *cfg; } *cfg = data;

	if (!cfg)
		return -1;
	if (!strcmp(cfg->id, WD_CLOUD_ID)) {
		WD_LOG(err, "%s: cloudengine recv id:%s, config:%s\n", __func__, cfg->id, cfg->cfg);
		cloudengine_feed_back(WD_CLOUD_ID, 1);
		wd_cloud_feedback = 2;
	} else {
		wd_cloud_feedback = 1;
		WD_LOG(err, "%s: cloudengine id mismatch\n", __func__);
	}
	return 0;
}

static struct notifier_block wd_notifier_block = { .notifier_call = wd_notifier_call };
static struct notifier_block wd_tid_notifier = { .notifier_call = wd_tid_state_change };

static int water_detect_set_property(struct tran_device *dev, enum tran_common_prop prop,
				     const union com_propval *val)
{
	struct wd_info *info = tran_get_data(dev);
	union com_propval one = { .intval = 1 };

	switch ((int)prop) {
	case WD_PROP_PLUG_OUT:
		if (val->intval) {
			info->enabled = 0;
			tran_water_plug_out_reset(info);
		}
		return 0;
	case WD_PROP_IGNORE_PLUG:
		info->ignore_plug = val->intval;
		WD_LOG(err, "%s: ignore_plug:%d\n", __func__, info->ignore_plug);
		return 0;
	case WD_PROP_USER_CMD:
		info->user_cmd = val->intval;
		if (info->user_cmd == WD_USER_IGNORE) {
			tran_dev_set_prop(info->tcc_dev, (enum tran_common_prop)TCC_PROP_WATER_SET,
					  &one);
			wd_send_data(2);
		} else if (info->user_cmd == WD_USER_DRY_ONCE) {
			tran_dev_set_prop(info->tcc_dev, (enum tran_common_prop)TCC_PROP_WATER_CLR,
					  &one);
			if (info->ignore_plug)
				tran_ignore_water();
			wd_send_data(1);
		}
		WD_LOG(err, "%s: user_cmd:%d, %d\n", __func__, info->user_cmd, info->ignore_plug);
		return 0;
	default:
		return -EINVAL;
	}
}

static int water_detect_get_property(struct tran_device *dev, enum tran_common_prop prop,
				     union com_propval *val)
{
	struct wd_info *info = tran_get_data(dev);

	if ((int)prop != WD_PROP_GET_STATE)
		return -EINVAL;

	if (!info->user_cmd) {
		info->enabled = 1;
		info->is_water = false;
		wd_update_status(info);
		val->intval = info->is_water;
	} else {
		val->intval = 0;
	}
	return 0;
}

static const struct tran_ops water_detect_ops = {
	.set_prop = water_detect_set_property,
	.get_prop = water_detect_get_property,
};

static int wd_suspend(struct device *dev)
{
	struct wd_info *info = dev_get_drvdata(dev);

	if (!info) {
		WD_LOG(err, "%s: %s: info is null\n", "wd_suspend", "wd_suspend");
		return 0;
	}
	WD_LOG(info, "%s: %s\n", "wd_suspend", "wd_suspend");
	mutex_lock(&info->thread_lock);
	hrtimer_cancel(&info->timer);
	return 0;
}

static int wd_resume(struct device *dev)
{
	struct wd_info *info = dev_get_drvdata(dev);

	if (!info) {
		WD_LOG(err, "%s: %s: info is null\n", "wd_resume", "wd_resume");
		return 0;
	}
	WD_LOG(info, "%s: %s\n", "wd_resume", "wd_resume");
	mutex_unlock(&info->thread_lock);
	if (info->enabled && !info->kpoc && !info->is_water)
		hrtimer_start(&info->timer, 0, HRTIMER_MODE_REL);
	return 0;
}

static SIMPLE_DEV_PM_OPS(water_detect_pm_ops, wd_suspend, wd_resume);

static int water_detect_parse_dt(struct wd_info *info)
{
	struct device_node *np = info->dev->of_node;
	int ret;

	ret = of_property_read_u32(np, "polling_interval", &info->polling_interval);
	if (ret < 0) {
		WD_LOG(err, "%s: parse polling_interval failed ret = %d", __func__, ret);
		info->polling_interval = WD_DEFAULT_POLL_SEC;
	}
	ret = of_property_read_u32(np, "scheme", &info->scheme);
	if (ret < 0) {
		WD_LOG(err, "%s: parse scheme failed,use default 0, ret:%d\n", __func__, ret);
		info->scheme = 0;
		return ret;
	}
	if (info->scheme == WD_SCHEME_NONE)
		return 0;

	info->gpio_x = of_get_named_gpio(np, "gpio_x", 0);
	if (info->gpio_x < 0) {
		WD_LOG(err, "%s: parse gpio_x failed, gpio_x:%d\n", __func__, info->gpio_x);
		return info->gpio_x;
	}
	ret = gpio_request(info->gpio_x, "gpio_x");
	if (ret < 0) {
		WD_LOG(err, "%s: gpio_x request failed, ret:%d\n", __func__, ret);
		return ret;
	}
	info->gpio_y = of_get_named_gpio(np, "gpio_y", 0);
	if (info->gpio_y < 0) {
		WD_LOG(err, "%s: parse gpio_y failed, gpio_y:%d\n", __func__, info->gpio_y);
		return info->gpio_y;
	}
	ret = gpio_request(info->gpio_y, "gpio_y");
	if (ret < 0) {
		WD_LOG(err, "%s: gpio_y request failed, ret:%d\n", __func__, ret);
		return ret;
	}
	return 0;
}

static void wd_gpio_init(struct wd_info *info)
{
	if (info->scheme != WD_SCHEME_GPIO)
		return;
	if (gpiod_direction_output_raw(gpio_to_desc(info->gpio_x), 0) < 0) {
		WD_LOG(err, "%s: fail to set gpio_x dir\n", __func__);
		return;
	}
	if (gpiod_direction_output_raw(gpio_to_desc(info->gpio_y), 0) < 0)
		WD_LOG(err, "%s: fail to set gpio_y dir\n", __func__);
}

static int water_detect_probe(struct platform_device *pdev)
{
	struct wd_info *info;
	struct device_node *boot;
	const u32 *tag;
	int ret;

	WD_LOG(info, "%s: enter\n", __func__);
	info = devm_kzalloc(&pdev->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;
	info->pdev = pdev;
	info->dev = &pdev->dev;
	platform_set_drvdata(pdev, info);
	mutex_init(&info->thread_lock);
	info->is_water = false;

	ret = water_detect_parse_dt(info);
	if (ret < 0)
		WD_LOG(err, "%s: water detect parse dts failed, ret = %d", __func__, ret);
	wd_gpio_init(info);

	info->chg_dev = get_charger_by_name("primary_chg");
	if (!info->chg_dev) {
		WD_LOG(err, "%s: *** Error : can't find primary switch charger ***\n", __func__);
		return -ENODEV;
	}

	info->props.alias_name = "water_detect";
	info->tran_dev = tran_device_register("water_detect", info->dev, info,
					      &water_detect_ops, &info->props);
	if (IS_ERR_OR_NULL(info->tran_dev)) {
		WD_LOG(info, "%s: register water detect device failed\n", __func__);
		return -ENODEV;
	}

	boot = of_parse_phandle(info->dev->of_node, "bootmode", 0);
	if (!boot) {
		WD_LOG(err, "%s: failed to get boot mode phandle\n", __func__);
	} else {
		tag = of_get_property(boot, "atag,boot", NULL);
		if (!tag)
			WD_LOG(err, "%s: failed to get atag,boot\n", __func__);
		else if ((tag[2] & ~1U) == 8)
			info->kpoc = true;
	}

	register_cloudengine_notifier(WD_CLOUD_ID, WD_CLOUD_VER, &wd_notifier_block);
	register_athena_notifier(&wd_tid_notifier);
	info->ws = wakeup_source_register(NULL, "water detect seriver");
	init_waitqueue_head(&info->wait_que);

	info->thread = kthread_create(water_detect_monitor, info, "water_detect_serivce");
	if (IS_ERR(info->thread)) {
		WD_LOG(err, "%s: %s: fail to register water_detect_serivce kthread, ret:%d\n",
		       __func__, __func__, (int)PTR_ERR(info->thread));
		tran_device_unregister(info->tran_dev);
		return PTR_ERR(info->thread);
	}
	wake_up_process(info->thread);

	WD_LOG(info, "%s: %s\n", "wd_thread_hrtimer_init", "wd_thread_hrtimer_init");
	hrtimer_init(&info->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	info->timer.function = wd_hrtimer_func;
	WD_LOG(info, "%s: successfully\n", __func__);
	return 0;
}

static void water_detect_remove(struct platform_device *pdev)
{
}

static void water_detect_shutdown(struct platform_device *pdev)
{
}

static const struct of_device_id water_detect_of_match[] = {
	{ .compatible = "transsion, water_detect" },
	{ }
};
MODULE_DEVICE_TABLE(of, water_detect_of_match);

static struct platform_driver water_detect_platdrv = {
	.probe = water_detect_probe,
	.remove = water_detect_remove,
	.shutdown = water_detect_shutdown,
	.driver = {
		.name = "tran_water_detect",
		.of_match_table = water_detect_of_match,
		.pm = &water_detect_pm_ops,
	},
};
module_platform_driver(water_detect_platdrv);

MODULE_AUTHOR("Schack");
MODULE_DESCRIPTION("Transsion WATER DETECTION FUNCTION");
MODULE_VERSION("1.0.0_G");
MODULE_LICENSE("GPL");
