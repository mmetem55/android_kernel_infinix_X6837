// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek Pump Express (PE+) charging algorithm.
 *
 * Reconstructed from mtk_pep.ko.  Single charger algorithm: the TA is asked
 * for 7V (detect), then 9V and, if the DT allows it, 12V by sending current
 * patterns through the primary charger.
 */

#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>

#include "charger_class.h"
#include "mtk_charger.h"
#include "mtk_charger_algorithm_class.h"
#include "tran_mtk_charger.h"

#define PE_ICHG_LEAVE_THRESHOLD		1000000
#define PE_TA_START_BATTERY_SOC		0
#define PE_TA_STOP_BATTERY_SOC		85
#define PE_V_CHARGER_MIN		4600000
#define PE_TA_AC_CHARGING_CURRENT	3200000
#define PE_TA_AC_9V_INPUT_CURRENT	3200000
#define PE_TA_AC_7V_INPUT_CURRENT	3200000
#define PE_CHARGER_CURRENT		3000000

#define PE_LOG(lvl, fmt, ...) \
do { \
	if (pe_dbg_level > (lvl)) \
		pr_notice(fmt, ##__VA_ARGS__); \
} while (0)

static int pe_dbg_level = 1;

enum pe_state_enum {
	PE_HW_UNINIT = 0,
	PE_HW_FAIL,
	PE_HW_READY,
	PE_TA_NOT_SUPPORT,
	PE_RUN,
	PE_DONE,
};

static const char *pe_state_to_str(int state)
{
	static const char * const names[] = {
		"PE_HW_UNINIT", "PE_HW_FAIL", "PE_HW_READY", "PE_TA_NOT_SUPPORT",
		"PE_RUN", "PE_DONE",
	};

	if (state >= 0 && state < ARRAY_SIZE(names))
		return names[state];
	pr_notice("%s unknown state:%d\n", "pe_state_to_str", state);
	return "PE_UNKNOWN";
}

struct pe_hal {
	struct charger_device *chg1_dev;
	struct charger_device *chg2_dev;
};

struct mtk_pe {
	struct platform_device *pdev;
	struct chg_alg_device *alg;
	struct mutex access_lock;
	struct mutex cable_out_lock;
	struct wakeup_source *suspend_lock;
	int state;
	struct power_supply *bat_psy;
	int ta_vchr_org;
	bool is_cable_out_occur;
	int ichg_level_threshold;
	int ta_start_battery_soc;
	int ta_stop_battery_soc;
	int min_charger_voltage;
	int ta_ac_12v_input_current;
	int ta_ac_9v_input_current;
	int ta_ac_7v_input_current;
	int pe_charger_current;
	bool ta_12v_support;
	bool ta_9v_support;
	int vbat_threshold;
	int ref_vbat;
	int cv;
	int limit_icl;
	int limit_cc;
	int charging_current;
	int input_current;
};

static struct power_supply *get_pmic_vbus_chg_psy;

static struct pe_hal *to_hal(struct chg_alg_device *alg)
{
	return alg->driver_hal_data;
}

static int pe_hal_init_hardware(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	struct pe_hal *hal;

	PE_LOG(2, "%s\n", __func__);
	if (!alg) {
		pr_notice("%s: alg is null\n", __func__);
		return -EINVAL;
	}
	hal = alg->driver_hal_data;
	if (!hal) {
		hal = devm_kzalloc(&pe->pdev->dev, sizeof(*hal), GFP_KERNEL);
		if (!hal)
			return -ENOMEM;
		alg->driver_hal_data = hal;
	}
	hal->chg1_dev = get_charger_by_name("primary_chg");
	if (!hal->chg1_dev) {
		PE_LOG(0, "%s: Error : can't find primary charger\n", __func__);
		return -ENODEV;
	}
	PE_LOG(0, "%s: Found primary charger\n", __func__);
	return 0;
}

static int pe_hal_get_vbus(struct chg_alg_device *alg)
{
	union power_supply_propval prop = {};
	int vbus = 0, ret;

	if (!alg)
		return -EINVAL;
	ret = charger_dev_get_vbus(to_hal(alg)->chg1_dev, &vbus);
	if (ret >= 0)
		return vbus;

	if (!get_pmic_vbus_chg_psy)
		get_pmic_vbus_chg_psy = power_supply_get_by_name("mtk_charger_type");
	if (IS_ERR_OR_NULL(get_pmic_vbus_chg_psy)) {
		PE_LOG(0, "%s Couldn't get chg_psy\n", "get_pmic_vbus");
		ret = -1;
	} else {
		ret = power_supply_get_property(get_pmic_vbus_chg_psy,
						POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop);
	}
	PE_LOG(2, "%s vbus:%d\n", "get_pmic_vbus", prop.intval);
	vbus = prop.intval * 1000;
	if (ret < 0)
		PE_LOG(0, "%s: get vbus failed: %d\n", __func__, ret);
	return vbus;
}

static int pe_hal_get_ibat(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (IS_ERR_OR_NULL(pe->bat_psy)) {
		pr_notice("%s retry to get pe->bat_psy\n", __func__);
		pe->bat_psy = devm_power_supply_get_by_phandle(&pe->pdev->dev, "gauge");
	}
	if (IS_ERR_OR_NULL(pe->bat_psy)) {
		pr_notice("%s Couldn't get bat_psy\n", __func__);
		return 0;
	}
	power_supply_get_property(pe->bat_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &prop);
	return prop.intval;
}

static int pe_hal_get_uisoc(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (IS_ERR_OR_NULL(pe->bat_psy)) {
		pr_notice("%s retry to get pe->bat_psy\n", "pe_hal_get_uisoc");
		pe->bat_psy = devm_power_supply_get_by_phandle(&pe->pdev->dev, "gauge");
	}
	if (IS_ERR_OR_NULL(pe->bat_psy)) {
		pr_notice("%s Couldn't get bat_psy\n", "pe_hal_get_uisoc");
		return 50;
	}
	power_supply_get_property(pe->bat_psy, POWER_SUPPLY_PROP_CAPACITY, &prop);
	PE_LOG(2, "%s:%d\n", "pe_hal_get_uisoc", prop.intval);
	return prop.intval;
}

static int pe_hal_get_charger_type(struct chg_alg_device *alg)
{
	struct mtk_charger *info;

	if (!alg)
		return -EINVAL;
	info = get_mtk_charger();
	if (!info) {
		PE_LOG(0, "%s info is NULL\n", "pe_hal_get_charger_type");
		return -EINVAL;
	}
	PE_LOG(2, "%s type:%d\n", "pe_hal_get_charger_type", info->chr_type);
	return info->chr_type;
}

static int pe_hal_get_log_level(struct chg_alg_device *alg)
{
	struct mtk_charger *info;

	if (!alg)
		return -EINVAL;
	info = get_mtk_charger();
	if (!info) {
		PE_LOG(0, "%s info is NULL\n", __func__);
		return -1;
	}
	return info->log_level;
}

/* 30% / 50% smart-charging current scaling */
static int pe_hal_get_bypass_energy(struct chg_alg_device *alg)
{
	struct mtk_charger *info;

	if (!alg)
		return -EINVAL;
	info = get_mtk_charger();
	if (!info) {
		pr_notice("%s Couldn't get chg_psy\n", __func__);
		return -1;
	}
	pr_notice("%s prop.intval=%d\n", __func__, info->tran.ai_disable_soc);
	return info->tran.ai_disable_soc;
}

static int pe_hal_set_mivr(struct chg_alg_device *alg, int uV)
{
	int ret;

	if (!alg)
		return -EINVAL;
	ret = charger_dev_set_mivr(to_hal(alg)->chg1_dev, uV);
	if (ret < 0)
		PE_LOG(0, "%s: failed, ret = %d\n", __func__, ret);
	return ret;
}

static int pe_hal_enable_charging(struct chg_alg_device *alg, bool en)
{
	int ret;

	if (!alg)
		return -EINVAL;
	ret = charger_dev_enable(to_hal(alg)->chg1_dev, en);
	if (ret < 0)
		PE_LOG(0, "%s: failed, ret = %d\n", __func__, ret);
	return ret;
}

static int pe_hal_is_chg2_enabled(struct chg_alg_device *alg)
{
	struct pe_hal *hal = to_hal(alg);
	bool en = false;

	if (hal->chg1_dev && hal->chg2_dev)
		charger_dev_is_chip_enabled(hal->chg2_dev, &en);
	return en;
}

static int pe_hal_reset_ta(struct chg_alg_device *alg)
{
	if (!alg)
		return -EINVAL;
	return charger_dev_reset_ta(to_hal(alg)->chg1_dev) ? -1 : 0;
}

static int pe_hal_send_ta_current_pattern(struct chg_alg_device *alg, bool inc)
{
	if (!alg)
		return -EINVAL;
	return charger_dev_send_ta_current_pattern(to_hal(alg)->chg1_dev, inc);
}

static int mtk_pe_reset_ta_vchr(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	int ret = 0, vbus = 0, delta, i;

	PE_LOG(2, "%s: starts\n", __func__);
	if (alg)
		pe_hal_set_mivr(alg, pe->min_charger_voltage);

	for (i = 0; i < 3; i++) {
		if (!alg) {
			ret = -EINVAL;
		} else {
			if (pe_hal_is_chg2_enabled(alg))
				charger_dev_enable_chip(to_hal(alg)->chg2_dev, false);
			ret = pe_hal_reset_ta(alg);
		}
		if (ret < 0)
			PE_LOG(0, "%s: failed, ret = %d\n", __func__, ret);

		msleep(250);
		vbus = pe_hal_get_vbus(alg);
		delta = abs(vbus - pe->ta_vchr_org);
		if (delta < 1000001) {
			mtk_chg_enable_vbus_ovp(true);
			PE_LOG(2, "%s: OK\n", __func__);
			return 0;
		}
	}

	PE_LOG(0, "%s: failed, ret = %d\n", __func__, ret);
	pe_hal_set_mivr(alg, max(pe->min_charger_voltage, vbus - 1000000));
	return -5;
}

static int __pe_increase_ta_vchr(struct chg_alg_device *alg)
{
	int ret;

	if (!alg)
		return -EINVAL;
	if (pe_hal_get_charger_type(alg) == 0) {
		PE_LOG(0, "%s: failed, cable out\n", __func__);
		return -1;
	}
	ret = pe_hal_send_ta_current_pattern(alg, true);
	if (ret < 0) {
		PE_LOG(0, "%s: failed, ret = %d\n", __func__, ret);
		return -2;
	}
	PE_LOG(2, "%s: OK\n", __func__);
	return 0;
}

static int pe_increase_ta_vchr(struct chg_alg_device *alg, u32 vchr_target)
{
	int vchr_before, vchr_after = 0, retry = 0, type;

	do {
		if (alg && to_hal(alg)->chg2_dev && to_hal(alg)->chg1_dev &&
		    pe_hal_is_chg2_enabled(alg))
			charger_dev_enable_chip(to_hal(alg)->chg2_dev, false);

		vchr_before = pe_hal_get_vbus(alg);
		__pe_increase_ta_vchr(alg);
		vchr_after = pe_hal_get_vbus(alg);

		if (abs(vchr_after - (int)vchr_target) < 1500001) {
			PE_LOG(2, "%s: OK\n", __func__);
			return 0;
		}
		PE_LOG(2, "%s: retry:%d vchr_before:%d vchr_after:%d vchr_target:%d\n", __func__,
		       retry, vchr_before / 1000, vchr_after / 1000, vchr_target / 1000);
		type = alg ? pe_hal_get_charger_type(alg) : -EINVAL;
	} while (retry < 2 && ++retry && type != 0);

	PE_LOG(2, "%s: failed, vchr = (%d, %d), vchr_target = %d\n", __func__,
	       vchr_before / 1000, vchr_after / 1000, vchr_target / 1000);
	return -2;
}

static void pe_leave(struct chg_alg_device *alg, bool disable_charge)
{
	int ret;

	PE_LOG(2, "%s: starts\n", __func__);
	ret = alg ? pe_hal_enable_charging(alg, disable_charge) : -EINVAL;
	if (ret < 0)
		PE_LOG(0, "%s enable charging fail:%d\n", __func__, ret);

	ret = mtk_pe_reset_ta_vchr(alg);
	if (ret < 0) {
		PE_LOG(0, "%s: failed, ret = %d\n", __func__, ret);
		return;
	}
	PE_LOG(2, "%s: OK\n", __func__);
}

static int mtk_pe_set_charging_current(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	struct pe_hal *hal = to_hal(alg);
	int vbus = pe_hal_get_vbus(alg), delta = vbus - pe->ta_vchr_org;
	int bypass;

	if (delta > 6000000) {
		pe->charging_current = pe->ta_ac_12v_input_current;
		pe->input_current = pe->pe_charger_current;
	} else if (delta > 3000000) {
		pe->charging_current = pe->ta_ac_9v_input_current;
		pe->input_current = pe->pe_charger_current;
	} else if (delta > 1000000) {
		pe->charging_current = pe->ta_ac_7v_input_current;
		pe->input_current = pe->pe_charger_current;
	}

	if (pe->limit_cc != -1 && pe->limit_cc < pe->input_current)
		pe->input_current = pe->limit_cc;
	if (pe->limit_icl != -1 && pe->limit_icl < pe->charging_current)
		pe->charging_current = pe->limit_icl;

	if (alg) {
		bypass = pe_hal_get_bypass_energy(alg);
		if (bypass == 30 || bypass == 50) {
			int v = pe->input_current * bypass;

			pe->input_current = v >= 50000000 ? v / 100 : 500000;
		}
		charger_dev_set_charging_current(hal->chg1_dev, pe->charging_current);
		charger_dev_set_input_current(hal->chg1_dev, pe->input_current);
		charger_dev_set_constant_voltage(hal->chg1_dev, pe->cv);
	}
	PE_LOG(2, "%s cv:%d icl:%d cc:%d chr_org:%d chr_after:%d\n", __func__,
	       pe->cv, pe->charging_current, pe->input_current,
	       pe->ta_vchr_org / 1000, vbus / 1000);
	return 0;
}

/* returns 2 when the TA is lost, 1 when out of the SOC window, 0 when it works */
static int __pe_check_charger(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	int uisoc, type, ret = 0;

	PE_LOG(2, "%s: starts\n", __func__);
	uisoc = pe_hal_get_uisoc(alg);
	PE_LOG(2, "%s uisoc:%d s:%d end:%d type:%d\n", __func__, uisoc,
	       pe->ta_start_battery_soc, pe->ta_stop_battery_soc,
	       pe_hal_get_charger_type(alg));

	type = pe_hal_get_charger_type(alg);
	if (type != POWER_SUPPLY_TYPE_USB_DCP)
		goto fail;

	if (!((uisoc >= pe->ta_start_battery_soc || pe->ref_vbat >= pe->vbat_threshold) &&
	      uisoc < pe->ta_stop_battery_soc)) {
		ret = 1;
		goto out;
	}

	if (pe->is_cable_out_occur)
		goto fail;
	if (mtk_pe_reset_ta_vchr(alg) < 0)
		goto fail;
	if (pe->is_cable_out_occur)
		goto fail;

	PE_LOG(2, "%s: starts\n", "pe_init_ta");
	PE_LOG(2, "%s: starts\n", "pe_detect_ta");
	mtk_chg_enable_vbus_ovp(false);
	pe->ta_vchr_org = pe_hal_get_vbus(alg);
	if (pe_increase_ta_vchr(alg, 7000000) == 0) {
		PE_LOG(2, "%s: OK\n", "pe_detect_ta");
		PE_LOG(2, "%s: OK\n", __func__);
		return 0;
	}
	mtk_chg_enable_vbus_ovp(true);
	pe_hal_set_mivr(alg, pe->min_charger_voltage);
	PE_LOG(0, "%s: failed, ret:%d\n", "pe_detect_ta", -1);
fail:
	ret = 2;
out:
	PE_LOG(2, "%s: stop, SOC:%d, chr_type:%d, ret:%d:%d ref_vbat:%d\n", __func__,
	       pe_hal_get_uisoc(alg), pe_hal_get_charger_type(alg), 0, ret, pe->ref_vbat);
	return ret;
}

/* one iteration of the RUN state */
static int __pe_run(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	int vbus, vbus_low, ibat, uisoc, target, ichg = 0;
	bool leave_charge_on = false;

	PE_LOG(2, "%s: starts\n", __func__);
	vbus = pe_hal_get_vbus(alg);
	if (pe->is_cable_out_occur)
		return 0;

	/* drop the charging current while sampling to get an unloaded VBUS */
	charger_dev_get_charging_current(to_hal(alg)->chg1_dev, &ichg);
	PE_LOG(2, "%s idx:%d %lu\n", "pe_hal_get_charging_current", 0, (unsigned long)ichg);
	charger_dev_set_charging_current(to_hal(alg)->chg1_dev, 500000);
	msleep(20);
	vbus_low = pe_hal_get_vbus(alg);
	charger_dev_set_charging_current(to_hal(alg)->chg1_dev, ichg);

	if (!pe->ta_9v_support) {
		PE_LOG(2, "%s: failed, cable out\n", __func__);
		goto leave;
	}

	target = pe->ta_12v_support ? 12000000 : 9000000;
	if (abs(vbus - target) >= 1500001) {
		if (abs(vbus_low - target) <= 1500000) {
			PE_LOG(0, "%s: failed, ret = %d\n", __func__, -1);
			goto leave;
		}
		if (pe_increase_ta_vchr(alg, 9000000) < 0) {
			PE_LOG(0, "%s: failed, cannot increase to 9V\n", __func__);
			goto leave;
		}
		PE_LOG(2, "%s: output 9V ok,vbus:%d\n", __func__, pe_hal_get_vbus(alg));
		if (pe->ta_12v_support) {
			if (pe_increase_ta_vchr(alg, 12000000) < 0) {
				PE_LOG(0, "%s: failed, cannot increase to 12V\n", __func__);
				goto leave;
			}
			PE_LOG(2, "%s: output 12V ok,vbus:%d\n", __func__, pe_hal_get_vbus(alg));
		}
	} else {
		ibat = pe_hal_get_ibat(alg);
		uisoc = pe_hal_get_uisoc(alg);
		if (!(ibat < 1 || uisoc <= pe->ta_stop_battery_soc ||
		      pe->ichg_level_threshold <= ibat)) {
			PE_LOG(2, "%s: OK, SOC = (%d,%d), Ichg:%dmA,ret:%d stop PE+\n", __func__,
			       pe_hal_get_uisoc(alg), pe->ta_stop_battery_soc, ibat / 1000, 0);
			leave_charge_on = true;
			goto leave;
		}
	}

	mtk_pe_set_charging_current(alg);
	vbus = pe_hal_get_vbus(alg);
	if (pe_hal_set_mivr(alg, max(pe->min_charger_voltage, vbus - 1000000)) < 0) {
		PE_LOG(0, "%s: set mivr fail\n", __func__);
		goto leave;
	}
	PE_LOG(2, "%s: vchr_org = %d, vchr_after = %d, delta = %d\n", __func__,
	       pe->ta_vchr_org / 1000, vbus / 1000, (vbus - pe->ta_vchr_org) / 1000);
	PE_LOG(2, "%s: OK\n", __func__);
	return 0;

leave:
	pe_leave(alg, leave_charge_on);
	pe_hal_get_vbus(alg);
	pe->state = PE_TA_NOT_SUPPORT;
	return 2;
}

static int _pe_init_algo(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	int log_level;

	PE_LOG(2, "%s: starts\n", __func__);
	pe->state = pe_hal_init_hardware(alg) == 0 ? PE_HW_READY : PE_HW_FAIL;

	log_level = pe_hal_get_log_level(alg);
	pr_notice("%s: log_level=%d\n", __func__, log_level);
	if (log_level > 0)
		pe_dbg_level = log_level;
	return 0;
}

static int _pe_is_algo_ready(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	int uisoc, ret_value;

	PE_LOG(2, "%s state:%s\n", __func__, pe_state_to_str(pe->state));
	switch (pe->state) {
	case PE_HW_READY:
		uisoc = pe_hal_get_uisoc(alg);
		if (pe_hal_get_charger_type(alg) == POWER_SUPPLY_TYPE_USB_DCP) {
			if (uisoc < pe->ta_start_battery_soc && pe->vbat_threshold < pe->ref_vbat)
				return ALG_NOT_READY;
			if (uisoc < pe->ta_stop_battery_soc)
				return ALG_READY;
			return ALG_NOT_READY;
		}
		ret_value = ALG_TA_NOT_SUPPORT;
		break;
	case PE_TA_NOT_SUPPORT:
		ret_value = ALG_TA_NOT_SUPPORT;
		break;
	case PE_RUN:
		ret_value = ALG_RUNNING;
		break;
	case PE_DONE:
		ret_value = ALG_DONE;
		break;
	default:
		ret_value = ALG_INIT_FAIL;
		break;
	}
	return ret_value;
}

static int _pe_start_algo(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	int ret = 0, loop = 0;

	PE_LOG(2, "%s state:%d %s\n", __func__, pe->state, pe_state_to_str(pe->state));
	mutex_lock(&pe->access_lock);
	__pm_stay_awake(pe->suspend_lock);

	for (;;) {
		PE_LOG(1, "%s state:%d %s %d\n", __func__, pe->state,
		       pe_state_to_str(pe->state), loop);
		switch (pe->state) {
		case PE_HW_READY:
			ret = __pe_check_charger(alg);
			if (ret != 0) {
				if (ret != 1)
					pe->state = PE_TA_NOT_SUPPORT;
				goto out;
			}
			pe->state = PE_RUN;
			loop = 1;
			continue;
		case PE_RUN:
			ret = __pe_run(alg);
			goto out;
		case PE_HW_UNINIT:
		case PE_HW_FAIL:
		case PE_TA_NOT_SUPPORT:
		case PE_DONE:
			ret = 0;
			goto out;
		default:
			PE_LOG(0, "%s unknown state:%d\n", __func__, pe->state);
			ret = 0;
			goto out;
		}
	}
out:
	__pm_relax(pe->suspend_lock);
	mutex_unlock(&pe->access_lock);
	return ret;
}

static bool _pe_is_algo_running(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);

	PE_LOG(2, "%s: starts\n", __func__);
	return pe->state == PE_RUN;
}

static int _pe_stop_algo(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);

	PE_LOG(2, "%s state:%d\n", __func__, pe->state);
	if (pe->state == PE_RUN) {
		mtk_pe_reset_ta_vchr(alg);
		pe->state = PE_HW_READY;
	}
	return 0;
}

static int pe_plugout_reset(struct chg_alg_device *alg)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);
	int old = pe->state, ret;

	PE_LOG(2, "%s: starts\n", __func__);
	pe->state = PE_HW_READY;
	if (old != PE_RUN && old != PE_DONE) {
		PE_LOG(0, "%s:not running,state:%d\n", __func__, 2);
		return 0;
	}
	ret = mtk_pe_reset_ta_vchr(alg);
	if (ret < 0)
		PE_LOG(0, "%s: failed, ret = %d\n", __func__, ret);
	else
		PE_LOG(2, "%s: OK\n", __func__);
	return 0;
}

static int _pe_notifier_call(struct chg_alg_device *alg, struct chg_alg_notify *notify)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);

	PE_LOG(2, "%s evt:%d\n", __func__, notify->evt);
	PE_LOG(2, "%s state:%d %s\n", __func__, pe->state, pe_state_to_str(pe->state));
	switch (notify->evt) {
	case EVT_FULL:
		if (pe->state == PE_RUN) {
			PE_LOG(0, "%s evt full\n", __func__);
			pe_leave(alg, true);
			pe->state = PE_DONE;
		}
		break;
	case EVT_RECHARGE:
		if (pe->state == PE_DONE) {
			PE_LOG(0, "%s evt recharge\n", __func__);
			pe->state = PE_HW_READY;
		}
		break;
	case EVT_PLUG_OUT:
		pe_plugout_reset(alg);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int _pe_get_status(struct chg_alg_device *alg, enum chg_alg_props s, int *value)
{
	PE_LOG(2, "%s: starts\n", __func__);
	if (s == ALG_MAX_VBUS)
		*value = 12000;
	else
		PE_LOG(2, "%s does not support prop:%d\n", __func__, s);
	return 0;
}

static int _pe_set_prop(struct chg_alg_device *alg, enum chg_alg_props s, int value)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);

	pr_notice("%s %d %d\n", __func__, s, value);
	if (s == ALG_REF_VBAT)
		pe->ref_vbat = value;
	else if (s == ALG_LOG_LEVEL)
		pe_dbg_level = value;
	return 0;
}

static int _pe_set_setting(struct chg_alg_device *alg, struct chg_limit_setting *setting)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);

	PE_LOG(2, "%s cv:%d icl:%d cc:%d\n", __func__, setting->cv,
	       setting->input_current_limit1, setting->charging_current_limit1);
	pe->cv = setting->cv;
	pe->limit_icl = setting->input_current_limit1;
	pe->limit_cc = setting->charging_current_limit1;
	return 0;
}

static int pe_set_sc_pcb_current(struct chg_alg_device *alg, int cur)
{
	struct mtk_pe *pe = dev_get_drvdata(&alg->dev);

	pe->pe_charger_current = cur;
	pr_err("%s %d %d\n", __func__, cur, cur);
	return 0;
}

static struct chg_alg_ops pe_alg_ops = {
	.init_algo = _pe_init_algo,
	.is_algo_ready = _pe_is_algo_ready,
	.start_algo = _pe_start_algo,
	.is_algo_running = _pe_is_algo_running,
	.stop_algo = _pe_stop_algo,
	.notifier_call = _pe_notifier_call,
	.get_prop = _pe_get_status,
	.set_prop = _pe_set_prop,
	.set_sc_pcb_current = pe_set_sc_pcb_current,
	.set_current_limit = _pe_set_setting,
};

static void pe_read_u32(struct device_node *np, const char *name, int *val, int def,
			const char *msg)
{
	u32 v;

	if (of_property_read_u32(np, name, &v) < 0) {
		pr_notice("%s:%d\n", msg, def);
		*val = def;
	} else {
		*val = v;
	}
}

static int mtk_pe_probe(struct platform_device *pdev)
{
	struct mtk_pe *pe;
	struct device_node *np = pdev->dev.of_node;

	pr_notice("%s: starts\n", __func__);
	pe = devm_kzalloc(&pdev->dev, sizeof(*pe), GFP_KERNEL);
	if (!pe)
		return -ENOMEM;
	platform_set_drvdata(pdev, pe);
	pe->pdev = pdev;
	pe->suspend_lock = wakeup_source_register(NULL, "PE+ suspend wakelock");
	mutex_init(&pe->access_lock);
	mutex_init(&pe->cable_out_lock);
	pe->ta_vchr_org = 5000000;

	pe->ta_12v_support = of_property_read_bool(np, "ta_12v_support");
	pe->ta_9v_support = of_property_read_bool(np, "ta_9v_support");
	pe_read_u32(np, "pe_ichg_level_threshold", &pe->ichg_level_threshold,
		    PE_ICHG_LEAVE_THRESHOLD, "use default PE_ICHG_LEAVE_THRESHOLD");
	pe_read_u32(np, "ta_start_battery_soc", &pe->ta_start_battery_soc,
		    PE_TA_START_BATTERY_SOC, "use default TA_START_BATTERY_SOC");
	pe_read_u32(np, "ta_stop_battery_soc", &pe->ta_stop_battery_soc,
		    PE_TA_STOP_BATTERY_SOC, "use default TA_STOP_BATTERY_SOC");
	pe_read_u32(np, "min_charger_voltage", &pe->min_charger_voltage,
		    PE_V_CHARGER_MIN, "use default V_CHARGER_MIN");
	pe_read_u32(np, "ta_ac_12v_input_current", &pe->ta_ac_12v_input_current,
		    PE_TA_AC_CHARGING_CURRENT, "use default TA_AC_12V_INPUT_CURRENT");
	pe_read_u32(np, "ta_ac_9v_input_current", &pe->ta_ac_9v_input_current,
		    PE_TA_AC_9V_INPUT_CURRENT, "use default TA_AC_9V_INPUT_CURRENT");
	pe_read_u32(np, "ta_ac_7v_input_current", &pe->ta_ac_7v_input_current,
		    PE_TA_AC_7V_INPUT_CURRENT, "use default TA_AC_7V_INPUT_CURRENT");
	pe_read_u32(np, "pe_charger_current", &pe->pe_charger_current,
		    PE_CHARGER_CURRENT, "use default PE_CHARGER_CURRENT");
	pe_read_u32(np, "vbat_threshold", &pe->vbat_threshold, -1,
		    "use default VBAT_THRESHOLD");

	pe->bat_psy = devm_power_supply_get_by_phandle(&pdev->dev, "gauge");
	if (IS_ERR_OR_NULL(pe->bat_psy))
		PE_LOG(0, "%s: devm power fail to get bat_psy\n", __func__);

	pe->alg = chg_alg_device_register("pe", &pdev->dev, pe, &pe_alg_ops, NULL);
	return 0;
}

static void mtk_pe_remove(struct platform_device *pdev)
{
}

static void mtk_pe_shutdown(struct platform_device *pdev)
{
}

static const struct of_device_id mtk_pe_of_match[] = {
	{ .compatible = "mediatek,charger,pe" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_pe_of_match);

static struct platform_driver mtk_pe_driver = {
	.probe = mtk_pe_probe,
	.remove = mtk_pe_remove,
	.shutdown = mtk_pe_shutdown,
	.driver = {
		.name = "pe",
		.of_match_table = mtk_pe_of_match,
	},
};
module_platform_driver(mtk_pe_driver);

MODULE_AUTHOR("wy.chuang <wy.chuang@mediatek.com>");
MODULE_DESCRIPTION("MTK Pump Express algorithm Driver");
MODULE_LICENSE("GPL");
