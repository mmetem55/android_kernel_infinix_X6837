// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion smart charging policy ("tran,smart_charging").
 *
 * Reconstructed from smart_charging.ko.  Userspace writes a "smart
 * charging" level (0..110) to the sysfs node; the driver stops the fast
 * charging algorithms or caps the charging current accordingly and exposes
 * the decision to tran_chg through the "smart_charging" tran_device.
 */

#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>

#include "charger_class.h"
#include "mtk_charger.h"
#include "mtk_charger_algorithm_class.h"
#include "tran_common_class.h"
#include "tran_mtk_charger.h"

#define SMARTCHG_LOG(fmt, ...)	pr_err("SMARTCHG:" fmt, ##__VA_ARGS__)

/* tran_device property ids served by this driver */
#define SC_PROP_TYPE		5
#define SC_PROP_POWER		6
#define SC_PROP_STATUS		7
#define SC_PROP_CHG_CURRENT	8
#define SC_PROP_MIN_CUR		9

struct smart_charging_info {
	const char *name;
	struct platform_device *pdev;
	struct device *dev;
	struct charger_device *chg1_dev;
	struct charger_device *chg2_dev;
	struct mtk_charger *mtk_chg;
	struct tran_device *tran_dev;
	struct tran_properties props;
	struct notifier_block psy_nb;
	int smartchg_min_cur;
	int smartchg_discharging;
	int smartchg_old_val;
	int smartchg_power;
	int smartchg_type;
};

static int smart_charging_get_type(struct smart_charging_info *sc)
{
	if (IS_ERR_OR_NULL(sc)) {
		SMARTCHG_LOG("%s para Error\n", __func__);
		return -EINVAL;
	}
	SMARTCHG_LOG("smart_charging_debug smartchg_type=%d\n", sc->smartchg_type);
	return sc->smartchg_type;
}

static int smart_charging_get_status(struct smart_charging_info *sc)
{
	if (IS_ERR_OR_NULL(sc)) {
		SMARTCHG_LOG("%s para Error\n", __func__);
		return -EINVAL;
	}
	SMARTCHG_LOG("smartchg_discharging=%d\n", sc->smartchg_discharging);
	return sc->smartchg_discharging;
}

static int smart_charging_get_min_cur(struct smart_charging_info *sc)
{
	if (IS_ERR_OR_NULL(sc)) {
		SMARTCHG_LOG("%s para Error\n", __func__);
		return -EINVAL;
	}
	SMARTCHG_LOG("smartchg_min_cur=%d\n", sc->smartchg_min_cur);
	return sc->smartchg_min_cur;
}

static int smart_charging_get_power(struct smart_charging_info *sc)
{
	if (IS_ERR_OR_NULL(sc)) {
		SMARTCHG_LOG("%s para Error\n", __func__);
		return -EINVAL;
	}
	SMARTCHG_LOG("smartchg_power=%d\n", sc->smartchg_power);
	return sc->smartchg_power;
}

static bool smart_charging_fast_ta_ready(struct mtk_charger *info)
{
	bool ready = false;
	int ta, i;

	for (i = 0; i < MAX_ALG_NO; i++) {
		if (!info->alg[i])
			continue;
		ta = 0;
		chg_alg_get_prop(info->alg[i], (enum chg_alg_props)TRAN_ALG_PROP_TA_READY, &ta);
		if (ta)
			ready = true;
	}
	return ready;
}

/* charging current limit (uA) once smart charging is applied */
static int smart_charging_change_current(struct smart_charging_info *sc)
{
	struct mtk_charger *info;
	int limit, ac = 0, fast_flag = 0;
	bool fast = false;

	if (IS_ERR_OR_NULL(sc) || IS_ERR_OR_NULL(sc->mtk_chg)) {
		SMARTCHG_LOG("%s para Error\n", __func__);
		return 0;
	}
	info = sc->mtk_chg;
	limit = info->chg_data[CHG1_SETTING].charging_current_limit;

	if (sc->smartchg_type == 1 && sc->smartchg_min_cur != 0) {
		if (sc->smartchg_discharging == 1) {
			ac = min(sc->smartchg_min_cur, limit);
		} else if (sc->smartchg_discharging == 0) {
			fast = smart_charging_fast_ta_ready(info);
			if (fast && sc->smartchg_power != 0) {
				int v = info->tran.ta_ac_charger_current *
					sc->smartchg_power / 100;

				ac = min(max(v, sc->smartchg_min_cur), limit);
			}
			fast_flag = fast;
		} else {
			ac = limit;
		}
		SMARTCHG_LOG("%s:ta_ac_charger_current:%d charging_current_limit:%d smart charging:%d %d %d ac_limit:%d smartchg_power:%d fast:%d %d",
			     __func__, info->tran.ta_ac_charger_current, limit,
			     sc->smartchg_min_cur, sc->smartchg_discharging,
			     sc->smartchg_type, ac, sc->smartchg_power, fast,
			     fast_flag);
		if (ac)
			return ac;
	}
	return limit;
}

static int smart_charging_get_charger_type(struct power_supply *psy)
{
	union power_supply_propval online = {}, type = {}, usb_type = {};

	if (IS_ERR_OR_NULL(psy)) {
		SMARTCHG_LOG("%s retry to get chg_psy\n", __func__);
		psy = power_supply_get_by_name("charger");
	}
	if (IS_ERR_OR_NULL(psy)) {
		SMARTCHG_LOG("%s Couldn't get chg_psy\n", __func__);
		return -EINVAL;
	}

	power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &online);
	power_supply_get_property(psy, POWER_SUPPLY_PROP_TYPE, &type);
	power_supply_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);

	if (!online.intval ||
	    (type.intval == POWER_SUPPLY_TYPE_USB && !usb_type.intval))
		type.intval = POWER_SUPPLY_TYPE_UNKNOWN;
	SMARTCHG_LOG("%s online:%d type:%d usb_type:%d\n", __func__, online.intval,
		     type.intval, usb_type.intval);
	return type.intval;
}

static int smart_charging_parse_dt(struct smart_charging_info *sc)
{
	struct device_node *np = sc->dev->of_node;
	u32 val = 0;

	if (!np) {
		SMARTCHG_LOG("%s: no device node\n", __func__);
		return -EINVAL;
	}
	if (of_property_read_u32(np, "smartchg_min_cur", &val) < 0)
		val = 0;
	sc->smartchg_min_cur = val;
	if (of_property_read_string(np, "smartchg_name", &sc->name))
		sc->name = "smart_charging";
	sc->smartchg_discharging = 0;
	sc->smartchg_old_val = 0;
	sc->smartchg_power = 100;
	SMARTCHG_LOG("%s: smartchg_min_cur=%d name=%s\n", __func__,
		     sc->smartchg_min_cur, sc->name);
	return 0;
}

static void smart_charging_pe5_pause(bool pause)
{
	struct chg_alg_device *pe5 = get_chg_alg_by_name("pe5");

	if (pe5 && pe5->alg_id == PE5_ID)
		chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_PE5_DISABLE, pause);
}

static int smart_charging_psy_notifier_cb(struct notifier_block *nb,
					  unsigned long event, void *data)
{
	struct smart_charging_info *sc = container_of(nb, struct smart_charging_info,
						      psy_nb);
	struct power_supply *psy = data;
	struct power_supply *chg_psy;
	int type;

	if (event != PSY_EVENT_PROP_CHANGED || IS_ERR_OR_NULL(psy) ||
	    IS_ERR_OR_NULL(sc)) {
		SMARTCHG_LOG("%s Changed Error\n", __func__);
		return NOTIFY_OK;
	}

	chg_psy = power_supply_get_by_name("charger");
	if (IS_ERR_OR_NULL(chg_psy)) {
		SMARTCHG_LOG("%s get power supply fail\n", __func__);
		return NOTIFY_OK;
	}
	SMARTCHG_LOG("%s chg_psy=%s\n", __func__, psy->desc->name);
	if (strcmp(psy->desc->name, "charger"))
		goto out;

	type = smart_charging_get_charger_type(chg_psy);
	if (type < 0) {
		SMARTCHG_LOG("%s get psy chr type fail(%d)\n", __func__, type);
		goto out;
	}
	if (type)
		goto out;

	/* cable removed: forget the smart charging request */
	if (sc->smartchg_discharging)
		smart_charging_pe5_pause(false);
	sc->smartchg_discharging = 0;
	sc->smartchg_old_val = 0;
	sc->smartchg_power = 100;
out:
	power_supply_put(chg_psy);
	return NOTIFY_OK;
}

static int smart_charging_set_property(struct tran_device *dev,
				       enum tran_common_prop prop,
				       const union com_propval *val)
{
	return -EINVAL;
}

static int smart_charging_get_property(struct tran_device *dev,
				       enum tran_common_prop prop,
				       union com_propval *val)
{
	struct smart_charging_info *sc = tran_get_data(dev);
	int ret = 0, v;

	switch ((int)prop) {
	case SC_PROP_TYPE:
		v = smart_charging_get_type(sc);
		ret = v < 0 ? v : 0;
		val->intval = max(v, 0);
		return ret;
	case SC_PROP_POWER:
		v = smart_charging_get_power(sc);
		ret = v < 0 ? -EINVAL : 0;
		val->intval = v < 0 ? 100 : v;
		return ret;
	case SC_PROP_STATUS:
		v = smart_charging_get_status(sc);
		ret = v < 0 ? v : 0;
		val->intval = max(v, 0);
		return ret;
	case SC_PROP_CHG_CURRENT:
		val->intval = smart_charging_change_current(sc);
		return 0;
	case SC_PROP_MIN_CUR:
		v = smart_charging_get_min_cur(sc);
		ret = v < 0 ? v : 0;
		val->intval = max(v, 0);
		return ret;
	default:
		return -EINVAL;
	}
}

static const struct tran_ops smart_charging_ops = {
	.set_prop = smart_charging_set_property,
	.get_prop = smart_charging_get_property,
};

static ssize_t smart_mincur_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct smart_charging_info *sc = dev_get_drvdata(dev);

	return sprintf(buf, "min_current=%duA\n", sc->smartchg_min_cur);
}

static ssize_t smart_mincur_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct smart_charging_info *sc = dev_get_drvdata(dev);
	unsigned int val = 0;

	if (buf && count) {
		if (kstrtouint(buf, 10, &val))
			val = 0;
		sc->smartchg_min_cur = val;
	}
	return count;
}
static DEVICE_ATTR(smart_mincur, 0664, smart_mincur_show, smart_mincur_store);

static ssize_t smart_charging_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct smart_charging_info *sc = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", sc->smartchg_discharging);
}

static void smart_charging_stop_algs(struct smart_charging_info *sc)
{
	struct mtk_charger *info = sc->mtk_chg;
	int i;

	for (i = 0; i < MAX_ALG_NO; i++) {
		struct chg_alg_device *alg = info->alg[i];

		if (!alg)
			continue;
		if (alg->alg_id == PE5_ID)
			chg_alg_set_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_DISABLE, 1);
		else
			chg_alg_stop_algo(alg);
	}
	if (sc->smartchg_min_cur == 0) {
		charger_dev_enable(sc->chg1_dev, false);
		if (sc->chg2_dev)
			charger_dev_enable(sc->chg2_dev, false);
	}
}

static ssize_t smart_charging_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct smart_charging_info *sc = dev_get_drvdata(dev);
	struct mtk_charger *info = sc->mtk_chg;
	unsigned int val = 0;
	int level;

	if (IS_ERR_OR_NULL(info) || IS_ERR_OR_NULL(sc->chg1_dev)) {
		SMARTCHG_LOG("%s: charger manager is not exit\n", __func__);
		return count;
	}
	if (!buf || !count)
		return count;

	if (kstrtouint(buf, 10, &val))
		val = 0;
	if (val == sc->smartchg_old_val) {
		SMARTCHG_LOG("[%s]not change val:%d oldval: %d discharging:%d\n",
			     __func__, val, val, sc->smartchg_discharging);
		return count;
	}
	sc->smartchg_discharging = val;
	sc->smartchg_old_val = val;
	SMARTCHG_LOG("[%s] smartchg_discharging: %d\n", __func__, sc->smartchg_discharging);

	level = sc->smartchg_discharging;
	if (level == 110) {
		sc->smartchg_discharging = 1;
		sc->smartchg_power = 100;
		sc->smartchg_type = 1;
		smart_charging_stop_algs(sc);
		return count;
	}
	if (level == 0) {
		sc->smartchg_discharging = 0;
		sc->smartchg_type = 0;
		sc->smartchg_power = 100;
	} else if (level >= 2 && level <= 30) {
		sc->smartchg_discharging = 0;
		sc->smartchg_type = 1;
		sc->smartchg_power = 30;
	} else if (level >= 30 && level <= 100) {
		sc->smartchg_discharging = 0;
		sc->smartchg_type = 1;
		sc->smartchg_power = val;
	} else if (level == 1) {
		smart_charging_stop_algs(sc);
		return count;
	} else if (level == 101) {
		sc->smartchg_discharging = 1;
		sc->smartchg_power = 101;
		sc->smartchg_type = 1;
		smart_charging_stop_algs(sc);
		return count;
	} else {
		return count;
	}

	smart_charging_pe5_pause(false);
	_wake_up_charger(info);
	return count;
}
static DEVICE_ATTR(smart_charging, 0664, smart_charging_show, smart_charging_store);

static int smart_charging_probe(struct platform_device *pdev)
{
	struct smart_charging_info *sc;
	int ret;

	SMARTCHG_LOG("%s\n", __func__);
	sc = devm_kzalloc(&pdev->dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;

	sc->pdev = pdev;
	sc->dev = &pdev->dev;
	platform_set_drvdata(pdev, sc);

	if (smart_charging_parse_dt(sc) < 0) {
		SMARTCHG_LOG("%s fail\n", __func__);
		return -EIO;
	}

	sc->chg1_dev = get_charger_by_name("primary_chg");
	if (IS_ERR_OR_NULL(sc->chg1_dev)) {
		SMARTCHG_LOG("%s: get primary charger device failed\n", __func__);
		return -EIO;
	}
	sc->chg2_dev = get_charger_by_name("secondary_chg");
	if (IS_ERR_OR_NULL(sc->chg2_dev))
		SMARTCHG_LOG("%s: Error : can't find secondary charger\n", __func__);

	sc->mtk_chg = get_mtk_charger();
	if (IS_ERR_OR_NULL(sc->mtk_chg)) {
		SMARTCHG_LOG("%s: charger device failed\n", __func__);
		return -EIO;
	}

	device_create_file(sc->dev, &dev_attr_smart_charging);
	device_create_file(sc->dev, &dev_attr_smart_mincur);

	sc->psy_nb.notifier_call = smart_charging_psy_notifier_cb;
	ret = power_supply_reg_notifier(&sc->psy_nb);
	if (ret < 0) {
		SMARTCHG_LOG("%s: register to power supply failed\n", __func__);
		return -EIO;
	}

	sc->props.alias_name = "smart_charging";
	sc->tran_dev = tran_device_register("smart_charging", sc->dev, sc,
					    &smart_charging_ops, &sc->props);
	if (IS_ERR_OR_NULL(sc->tran_dev)) {
		SMARTCHG_LOG("%s: register to common charger failed\n", __func__);
		return -EIO;
	}
	SMARTCHG_LOG("%s done\n", __func__);
	return 0;
}

static const struct of_device_id smart_charging_of_match[] = {
	{ .compatible = "tran,smart_charging" },
	{ }
};
MODULE_DEVICE_TABLE(of, smart_charging_of_match);

static struct platform_driver smart_charging_driver = {
	.probe = smart_charging_probe,
	.driver = {
		.name = "smart_charging",
		.of_match_table = smart_charging_of_match,
	},
};

static int __init smart_charging_driver_init(void)
{
	int ret = platform_driver_register(&smart_charging_driver);

	if (ret)
		SMARTCHG_LOG("%s failed to driver register\n", __func__);
	else
		SMARTCHG_LOG("[%s] done\n", __func__);
	return ret;
}

static void __exit smart_charging_driver_exit(void)
{
	platform_driver_unregister(&smart_charging_driver);
}

module_init(smart_charging_driver_init);
module_exit(smart_charging_driver_exit);

MODULE_DESCRIPTION("Transsion smart charging driver");
MODULE_VERSION("1.0.0");
MODULE_LICENSE("GPL");
