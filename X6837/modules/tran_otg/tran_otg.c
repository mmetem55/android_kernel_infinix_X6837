// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion OTG / reverse charging control ("tran,otg_fun").
 *
 * Reconstructed from tran_otg.ko.  Drives the charger IC boost, the external
 * DCP/OVP/VBUS pinctrl switches and, in mode 2, a periodic work that limits
 * the boost current by battery temperature.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/iio/consumer.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include "charger_class.h"
#include "tran_otg.h"

#define OTG_BOOST_VOLTAGE_UV		5300000
#define OTG_BOOST_CURRENT_UA		2000000
#define OTG_BOOST_LIMIT_HOT_UA		500000
#define OTG_WORK_PERIOD_NS		2000000000ULL
#define OTG_DEFAULT_BAT_TEMP		25
#define OTG_VBUS_SHORT_MV		2500
#define OTG_DEBUG_VBUS_SHORT		0x65

#define FTM_OTG_TEST_GPIO_OTG_CTL	_IOR('k', 0x0f, int)
#define FTM_OTG_TEST_GPIO_META_CTL	_IOR('k', 0x10, int)

struct tran_otg_info {
	struct device *dev;
	struct charger_device *chg_dev;
	struct power_supply *chg_psy;		/* "charger" (type) */
	struct power_supply *master_psy;	/* "mtk-master-charger" */
	struct power_supply *bat_psy;
	struct delayed_work get_psy_dwork;
	struct work_struct otg_work;
	struct hrtimer otg_timer;
	struct pinctrl *pinctrl;
	struct iio_channel *aux_chan;
	struct mutex ctl_lock;
	bool psy_ready;
	bool support_otg_dcp;
	bool otg_dcp_by_pmic;
	bool support_ext_otg;
	bool fake_typec_otg_detect;
	u32 rev_chg_limit_temp;
	u32 rev_chg_curr_lmt;
	u32 rev_chg_limit_temp_step1;
	u32 rev_chg_recovery_area;
	u32 boost_period;
	u32 boost_current;
	u32 otg_dcp_ctrl_type;
	u32 bootmode;
	u32 debug1;
	u32 debug2;
	int cur_limit;		/* current boost limit set by the thermal work */
	int cur_limit_step;
};

static struct tran_otg_info *g_tran_otg_info;
static int tran_otg_enable;
static bool g_tran_otg_plugin;
static bool tran_otg_temp_over;
static int get_psy_dwork_retry_cnt;

static struct pinctrl_state *meta_gpio_low, *meta_gpio_high;
static struct pinctrl_state *otg_gpio_low, *otg_gpio_high;
static struct pinctrl_state *otg_vchg_en_low, *otg_vchg_en_high;
static struct pinctrl_state *otg_dcp_low, *otg_dcp_high;
static struct pinctrl_state *otg_ovp1_en_low, *otg_ovp1_en_high;

#define STATE_OK(s)	(!IS_ERR_OR_NULL(s))

static void usb20_otg_dcp(bool en)
{
	struct tran_otg_info *info = g_tran_otg_info;

	if (!info->support_otg_dcp)
		return;

	if (!info->otg_dcp_by_pmic) {
		if (STATE_OK(otg_dcp_high) && STATE_OK(otg_dcp_low)) {
			pinctrl_select_state(info->pinctrl, en ? otg_dcp_high : otg_dcp_low);
			dev_info(info->dev, "en by dcp ic %d\n", en);
		}
	} else {
		dev_info(info->dev, "en by pmic %d\n", en);
		charger_dev_enable_dcp(info->chg_dev, en);
	}
}

static void usb20_otg_ovp(bool en)
{
	struct tran_otg_info *info = g_tran_otg_info;

	if (!info->support_otg_dcp || !STATE_OK(otg_ovp1_en_low) ||
	    !STATE_OK(otg_ovp1_en_high) || !STATE_OK(otg_vchg_en_high) ||
	    !STATE_OK(otg_vchg_en_low))
		return;

	if (en) {
		pinctrl_select_state(info->pinctrl, otg_vchg_en_high);
		msleep(100);
		pinctrl_select_state(info->pinctrl, otg_ovp1_en_low);
	} else {
		pinctrl_select_state(info->pinctrl, otg_vchg_en_low);
		pinctrl_select_state(info->pinctrl, otg_vchg_en_low);
	}
	dev_info(info->dev, "usb20_otg_ovp is %d\n", en);
}

int tran_set_otg_plug_in(bool plug)
{
	if (!plug) {
		usb20_otg_dcp(false);
		usb20_otg_ovp(false);
	}
	g_tran_otg_plugin = plug;
	return 0;
}
EXPORT_SYMBOL(tran_set_otg_plug_in);

static int tran_get_battery_temperature(struct tran_otg_info *info)
{
	union power_supply_propval val = {};
	int temp = OTG_DEFAULT_BAT_TEMP;

	if (!IS_ERR_OR_NULL(info->bat_psy) &&
	    power_supply_get_property(info->bat_psy, POWER_SUPPLY_PROP_TEMP, &val) >= 0) {
		temp = val.intval / 10;
		pr_info("%s: bat_temp = %d\n", __func__, temp);
	}
	return temp;
}

static void tran_ext_otg_vchg(bool en)
{
	struct tran_otg_info *info = g_tran_otg_info;

	if (info->support_ext_otg && STATE_OK(otg_vchg_en_high) && STATE_OK(otg_vchg_en_low))
		pinctrl_select_state(info->pinctrl, en ? otg_vchg_en_high : otg_vchg_en_low);
}

void tran_otg_enable_vbus(int en)
{
	struct tran_otg_info *info = g_tran_otg_info;
	struct charger_device *chg;
	union power_supply_propval type = {}, online = {};
	int temp;

	if (IS_ERR_OR_NULL(info))
		return;

	power_supply_get_property(info->chg_psy, POWER_SUPPLY_PROP_ONLINE, &online);
	power_supply_get_property(info->chg_psy, POWER_SUPPLY_PROP_TYPE, &type);
	power_supply_get_property(info->chg_psy, POWER_SUPPLY_PROP_USB_TYPE, &online);

	/* on a wireless charger the boost must stay off */
	if (online.intval && type.intval == 8) {
		dev_info(info->dev, "wireless type\n");
		return;
	}
	if (info->bootmode && en == 0 && g_tran_otg_plugin)
		return;
	if (!info->psy_ready)
		return;

	dev_info(info->dev, "%s:tran_otg_enable %d, en = %d, plug = %d, pd_hard_reset_val = %d\n",
		 __func__, tran_otg_enable, en, g_tran_otg_plugin, 0);
	chg = info->chg_dev;

	mutex_lock(&info->ctl_lock);
	if (en == 0) {
		hrtimer_cancel(&info->otg_timer);
		if (tran_otg_enable != TRAN_OTG_REVERSE_CHG || g_tran_otg_plugin != true) {
			usb20_otg_dcp(false);
			usb20_otg_ovp(false);
		}
		tran_ext_otg_vchg(false);
		charger_dev_set_pfm_mode(chg, false);
		charger_dev_enable_otg(chg, false);
		mutex_unlock(&info->ctl_lock);
		dev_info(info->dev, "%s = %d\n", __func__, 0);
		return;
	}

	info->boost_current = OTG_BOOST_CURRENT_UA;
	temp = tran_get_battery_temperature(info);
	if (temp >= info->rev_chg_limit_temp) {
		dev_info(info->dev, "temp over 45, limit 500mA\n");
		info->boost_current = OTG_BOOST_LIMIT_HOT_UA;
		if (tran_otg_enable == TRAN_OTG_REVERSE_CHG) {
			charger_dev_set_boost_current_limit(chg, OTG_BOOST_LIMIT_HOT_UA);
			charger_dev_set_boost_voltage(chg, OTG_BOOST_VOLTAGE_UV);
			goto plain_boost;
		}
	}
	charger_dev_set_boost_current_limit(chg, info->boost_current);
	charger_dev_set_boost_voltage(chg, OTG_BOOST_VOLTAGE_UV);

	if (en == 2) {
		if (g_tran_otg_plugin) {
			info->cur_limit = 0;
			charger_dev_enable_otg(chg, false);
			usb20_otg_dcp(true);
			charger_dev_set_pfm_mode(chg, true);
			msleep(200);
			charger_dev_enable_otg(chg, true);
			usb20_otg_ovp(true);
		}
	} else if (en == 1) {
plain_boost:
		if (tran_otg_enable != TRAN_OTG_REVERSE_CHG || temp < info->rev_chg_limit_temp) {
			bool rev = tran_otg_enable == TRAN_OTG_REVERSE_CHG;

			usb20_otg_dcp(rev);
			usb20_otg_ovp(rev);
		}
		tran_ext_otg_vchg(false);
		charger_dev_enable_otg(chg, true);
	}
	mutex_unlock(&info->ctl_lock);

	if (g_tran_otg_plugin)
		hrtimer_start(&info->otg_timer, ns_to_ktime(OTG_WORK_PERIOD_NS), HRTIMER_MODE_REL);
}
EXPORT_SYMBOL(tran_otg_enable_vbus);

int tran_get_otg_enable(void)
{
	return tran_otg_enable;
}
EXPORT_SYMBOL(tran_get_otg_enable);

/* detect an e-marked line (or a PC double type-c cable) from the CC ADC */
int emark_line_check(void)
{
	struct tran_otg_info *info = g_tran_otg_info;
	int s1 = 0, s2 = 0, s3 = 0, min, max, sum = 0, val, ret;

	if (IS_ERR_OR_NULL(info) || IS_ERR_OR_NULL(info->aux_chan))
		return 0;

	iio_read_channel_processed(info->aux_chan, &s1);
	min = max = s1;
	msleep(20);
	ret = iio_read_channel_processed(info->aux_chan, &s2);
	if (ret == 0) {
		sum = s2;
		min = min(min, s2);
		max = max(max, s2);
		msleep(20);
		ret = iio_read_channel_processed(info->aux_chan, &s3);
		if (ret == 0) {
			sum += s3;
			min = min(min, s3);
			max = max(max, s3);
		}
	}
	if (ret < 0) {
		pr_info("iio_read failed %d\n", ret);
		return 0;
	}

	val = (sum / 3 <= s1) ? min : max;
	pr_info("%s : val = %d\n", __func__, val);
	if ((unsigned int)(val - 180) < 221)
		return 0;
	pr_info("emark line or insert to pc use double type-c line!\n");
	return 1;
}
EXPORT_SYMBOL(emark_line_check);

/* ---- ftm ioctl --------------------------------------------------------- */

static long otg_ftm_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct tran_otg_info *info = g_tran_otg_info;
	int val = 0, ret;

	switch (cmd) {
	case FTM_OTG_TEST_GPIO_OTG_CTL:
		ret = copy_from_user(&val, (void __user *)arg, sizeof(val));
		pr_err("[%s] FTM_OTG_TEST_GPIO_OTG_CTL: %d,ret =%d\n", __func__, val, ret);
		if (STATE_OK(otg_gpio_low) && STATE_OK(otg_gpio_high))
			pinctrl_select_state(info->pinctrl, val ? otg_gpio_high : otg_gpio_low);
		return ret;
	case FTM_OTG_TEST_GPIO_META_CTL:
		ret = copy_from_user(&val, (void __user *)arg, sizeof(val));
		pr_err("[%s] FTM_OTG_TEST_GPIO_META_CTL: %d,ret =%d\n", __func__, val, ret);
		if (STATE_OK(meta_gpio_low) && STATE_OK(meta_gpio_high))
			pinctrl_select_state(info->pinctrl, val ? meta_gpio_high : meta_gpio_low);
		return ret;
	default:
		pr_err("[%s] Error ID\n", __func__);
		return -1;
	}
}

static int otg_ftm_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int otg_ftm_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations charger_ftm_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = otg_ftm_ioctl,
	.compat_ioctl = otg_ftm_ioctl,
	.open = otg_ftm_open,
	.release = otg_ftm_release,
};

static struct miscdevice otg_ftm_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "otg_ftm",
	.fops = &charger_ftm_fops,
};

/* ---- works --------------------------------------------------------------- */

static void get_psy_dwork(struct work_struct *work)
{
	struct tran_otg_info *info = container_of(to_delayed_work(work),
						  struct tran_otg_info, get_psy_dwork);
	const char *err;

	dev_info(info->dev, "%s\n", __func__);
	info->psy_ready = false;

	info->chg_dev = get_charger_by_name("primary_chg");
	err = "get primary_chg dev failed\n";
	if (IS_ERR_OR_NULL(info->chg_dev))
		goto fail;
	info->chg_psy = power_supply_get_by_name("charger");
	err = "get charger type psy failed\n";
	if (IS_ERR_OR_NULL(info->chg_psy))
		goto fail;
	info->master_psy = power_supply_get_by_name("mtk-master-charger");
	err = "get charger psy failed\n";
	if (IS_ERR_OR_NULL(info->master_psy))
		goto fail;
	info->bat_psy = power_supply_get_by_name("battery");
	err = "get bat psy failed\n";
	if (IS_ERR_OR_NULL(info->bat_psy))
		goto fail;

	info->psy_ready = true;
	info->aux_chan = iio_channel_get(info->dev, "AUX_CHG");
	if (IS_ERR_OR_NULL(info->aux_chan))
		dev_err(info->dev, "get iio AUX_CHG failed\n");
	dev_err(info->dev, "get charger psy suc\n");
	return;

fail:
	dev_err(info->dev, "%s", err);
	info->psy_ready = false;
	if (get_psy_dwork_retry_cnt++ < 10)
		queue_delayed_work(system_wq, &info->get_psy_dwork, msecs_to_jiffies(250));
}

static enum hrtimer_restart otg_timer_callback(struct hrtimer *timer)
{
	struct tran_otg_info *info = container_of(timer, struct tran_otg_info, otg_timer);

	queue_work(system_wq, &info->otg_work);
	return HRTIMER_NORESTART;
}

static void otg_work_func(struct work_struct *work)
{
	struct tran_otg_info *info = container_of(work, struct tran_otg_info, otg_work);
	union power_supply_propval vbus = {};
	int temp;

	charger_dev_kick_wdt(info->chg_dev);
	if (power_supply_get_property(info->master_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbus))
		dev_err(info->dev, "get vbus error\n");

	if (info->debug1 != OTG_DEBUG_VBUS_SHORT) {
		if (vbus.intval > OTG_VBUS_SHORT_MV || tran_otg_enable == 0 ||
		    !g_tran_otg_plugin) {
			if (tran_otg_enable == TRAN_OTG_REVERSE_CHG) {
				temp = tran_get_battery_temperature(info);
				if (temp >= info->rev_chg_limit_temp && !tran_otg_temp_over) {
					dev_info(info->dev,
						 "temp over 45, close 10w/6w boost charge\n");
					tran_otg_temp_over = true;
					tran_otg_enable_vbus(0);
					msleep(200);
					tran_otg_enable_vbus(1);
				} else if (temp >= info->rev_chg_limit_temp_step1 ||
					   info->cur_limit != 0) {
					if (temp < info->rev_chg_limit_temp_step1 - info->rev_chg_recovery_area &&
					    info->cur_limit > 0) {
						info->cur_limit = 0;
						charger_dev_set_boost_current_limit(info->chg_dev,
										    OTG_BOOST_CURRENT_UA);
					}
				} else {
					int lim = info->cur_limit_step > 0 ? info->cur_limit_step :
						  info->rev_chg_curr_lmt;

					lim = lim * -1000 + OTG_BOOST_CURRENT_UA;
					if (lim < 500001)
						lim = OTG_BOOST_LIMIT_HOT_UA;
					info->cur_limit = lim;
					charger_dev_set_boost_current_limit(info->chg_dev, lim);
				}
				if (tran_otg_temp_over && temp < info->rev_chg_limit_temp) {
					dev_info(info->dev, "temp recovery to nomarl\n");
					tran_otg_enable_vbus(0);
					msleep(100);
					tran_otg_enable_vbus(2);
					tran_otg_temp_over = false;
				}
			}
			hrtimer_start(&info->otg_timer, ns_to_ktime(OTG_WORK_PERIOD_NS),
				      HRTIMER_MODE_REL);
			return;
		}
		dev_info(info->dev, "ERROR:otg mode vbus short = %d\n", vbus.intval);
	}
	tran_otg_enable_vbus(0);
}

/* ---- sysfs --------------------------------------------------------------- */

static ssize_t otg_debug_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tran_otg_info *info = dev_get_drvdata(dev);

	return sprintf(buf, "%d, %d\n", info->debug1, info->debug2);
}

static ssize_t otg_debug_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct tran_otg_info *info = dev_get_drvdata(dev);
	unsigned int val = 0;

	if (kstrtouint(buf, 10, &val))
		val = 0;
	if (val == 100)
		info->debug1 = 0;
	else if (val == OTG_DEBUG_VBUS_SHORT)
		info->debug1 = OTG_DEBUG_VBUS_SHORT;
	else if (val < 201) {
		if (val == 200)
			info->debug2 = 0;
	} else {
		info->debug2 = 5;
	}
	dev_info(dev, "%s val = %d\n", __func__, val);
	return count;
}
static DEVICE_ATTR(otg_debug, 0664, otg_debug_show, otg_debug_store);

static ssize_t OTG_CTL_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%u\n", tran_otg_enable);
}

static ssize_t OTG_CTL_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	unsigned int val = 0;

	if (kstrtouint(buf, 10, &val))
		val = 0;
	if (val > 2) {
		dev_err(dev, "invalid otg ctrl val = %d\n", val);
		return count;
	}
	if (tran_otg_enable == val && g_tran_otg_plugin)
		return count;

	if (val == 0 || g_tran_otg_plugin) {
		if (val == 1 && tran_otg_enable == 2) {
			dev_info(dev, "otg switch to file trans mode!\n");
			tran_otg_enable_vbus(0);
			msleep(100);
		}
		tran_otg_enable = val;
		dev_info(dev, "%s val = %d, plug=%d\n", __func__, val, g_tran_otg_plugin);
		tran_otg_enable_vbus(val);
	} else {
		tran_otg_enable = val;
	}
	return count;
}
static DEVICE_ATTR(OTG_CTL, 0664, OTG_CTL_show, OTG_CTL_store);

/* ---- probe --------------------------------------------------------------- */

static struct pinctrl_state *otg_lookup(struct tran_otg_info *info, const char *name,
					const char *msg)
{
	struct pinctrl_state *st = pinctrl_lookup_state(info->pinctrl, name);

	if (IS_ERR(st))
		dev_err(info->dev, "%s", msg);
	return st;
}

static int tran_otg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node, *chosen;
	struct platform_device *chg_pdev;
	struct device_node *chg_np;
	struct tran_otg_info *info;
	const u32 *tag;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;
	info->dev = dev;
	platform_set_drvdata(pdev, info);
	g_tran_otg_info = info;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		chosen = of_find_node_by_path("/chosen@0");
	if (!chosen) {
		pr_err("chg_comn failed to get boot chosen\n");
	} else {
		tag = of_get_property(chosen, "atag,boot", NULL);
		if (!tag) {
			pr_err("chg_comn failed to get atag,boot\n");
		} else {
			info->bootmode = tag[2];
			pr_info("chg_commn boot mode = %d\n", tag[2]);
		}
	}

	info->support_otg_dcp = of_property_read_bool(np, "support_otg_dcp");
	dev_info(dev, "dts parse support_otg_dcp = %d\n", info->support_otg_dcp);
	info->otg_dcp_by_pmic = of_property_read_bool(np, "otg_dcp_by_pmic");
	dev_info(dev, "dts parse otg_dcp_by_pmic = %d\n", info->otg_dcp_by_pmic);
	if (of_property_read_u32(np, "otg_dcp_ctrl_type", &info->otg_dcp_ctrl_type) < 0)
		info->otg_dcp_ctrl_type = 1;
	else if (info->otg_dcp_ctrl_type == 2)
		info->otg_dcp_by_pmic = true;
	info->support_ext_otg = of_property_read_bool(np, "support_ext_otg");
	dev_info(dev, "dts parse support_ext_otg = %d\n", info->support_ext_otg);
	info->fake_typec_otg_detect = of_property_read_bool(np, "fake_typec_otg_detect");
	dev_info(dev, "dts parse fake_typec_otg_detect = %d\n", info->fake_typec_otg_detect);

	if (of_property_read_u32(np, "otg_revercharge_limit_temp", &info->rev_chg_limit_temp) < 0)
		info->rev_chg_limit_temp = 45;
	dev_info(dev, "dts parse otg_revercharge_limit_temp = %d\n", info->rev_chg_limit_temp);
	if (of_property_read_u32(np, "otg_reverse_chg_curr_lmt", &info->rev_chg_curr_lmt) < 0)
		info->rev_chg_curr_lmt = 500;
	if (of_property_read_u32(np, "otg_reverse_chg_limit_temp_step1",
				 &info->rev_chg_limit_temp_step1) < 0)
		info->rev_chg_limit_temp_step1 = 42;
	if (of_property_read_u32(np, "otg_reverse_chg_recovery_area",
				 &info->rev_chg_recovery_area) < 0)
		info->rev_chg_recovery_area = 3;
	if (of_property_read_u32(np, "boost_period", &info->boost_period) < 0)
		info->boost_period = 20;
	dev_info(dev, "dts parse boost_period = %d\n", info->boost_period);

	info->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR_OR_NULL(info->pinctrl)) {
		dev_err(dev, "no pinctrl dev find\n");
	} else {
		meta_gpio_low = otg_lookup(info, "meta_gpio_low", "Cannot find meta_gpio_low\n");
		meta_gpio_high = otg_lookup(info, "meta_gpio_high", "Cannot find meta_gpio_high\n");
		otg_gpio_low = otg_lookup(info, "otg_gpio_low", "Cannot find otg_gpio_low\n");
		otg_gpio_high = otg_lookup(info, "otg_gpio_high", "Cannot find otg_gpio_high\n");
		otg_vchg_en_low = otg_lookup(info, "drvvbus_low", "Cannot find pinctrl drvvbus_low\n");
		otg_vchg_en_high = otg_lookup(info, "drvvbus_high", "Cannot find pinctrl drvvbus_high\n");
		otg_dcp_low = otg_lookup(info, "otg_dcp_low", "Cannot find pinctrl otg_dcp_low\n");
		otg_dcp_high = otg_lookup(info, "otg_dcp_high", "Cannot find pinctrl otg_dcp_hige\n");
		otg_ovp1_en_low = otg_lookup(info, "otg_ovp_low", "Cannot find pinctrl otg_ovp_low\n");
		otg_ovp1_en_high = otg_lookup(info, "otg_ovp_high", "Cannot find pinctrl otg_ovp_high\n");
	}

	chg_np = of_find_compatible_node(NULL, NULL, "tran,chg_fun");
	chg_pdev = chg_np ? of_find_device_by_node(chg_np) : NULL;
	if (!chg_pdev) {
		dev_err(dev, "tran otg get tan chg failed\n");
		goto err;
	}

	if (info->bootmode) {
		dev_err(dev, "otg ftm init\n");
		tran_otg_enable = 1;
		misc_register(&otg_ftm_miscdev);
	}

	mutex_init(&info->ctl_lock);
	INIT_DELAYED_WORK(&info->get_psy_dwork, get_psy_dwork);
	queue_delayed_work(system_wq, &info->get_psy_dwork, 0);
	hrtimer_init(&info->otg_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	INIT_WORK(&info->otg_work, otg_work_func);
	info->otg_timer.function = otg_timer_callback;

	if (device_create_file(&chg_pdev->dev, &dev_attr_OTG_CTL)) {
		dev_err(dev, "tran otg create OTG file failed\n");
		goto err;
	}
	device_create_file(dev, &dev_attr_otg_debug);
	dev_info(dev, "%s success\n", __func__);
	return 0;
err:
	g_tran_otg_info = NULL;
	return -ENODEV;
}

static const struct of_device_id tran_otg_of_match[] = {
	{ .compatible = "tran,otg_fun" },
	{ }
};
MODULE_DEVICE_TABLE(of, tran_otg_of_match);

static struct platform_driver tran_otg_driver = {
	.probe = tran_otg_probe,
	.driver = {
		.name = "tran_otg",
		.of_match_table = tran_otg_of_match,
	},
};
module_platform_driver(tran_otg_driver);

MODULE_AUTHOR("Mike Lockwood <lockwood@android.com>");
MODULE_DESCRIPTION("tran otg driver");
MODULE_LICENSE("GPL v2");
