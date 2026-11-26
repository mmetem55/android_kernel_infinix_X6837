// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek Pump Express 2.0 charging algorithm (Transsion build).
 *
 * Reconstructed from mtk_pep20.ko.  Besides the stock algorithm it honours
 * the smart_charging tran_device (bypass energy scaling) and the "is_ta_ready"
 * property that the Transsion charger framework polls.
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
#include "tran_common_class.h"
#include "tran_mtk_charger.h"

#define PE2_VBUS_5V			5000000
#define PE2_VBUS_8V5			8500000
#define PE2_VBUS_6V5			6500000
#define PE2_PROFILE_SIZE		10
#define PE2_ICHG_LEAVE_THRESHOLD	1000000
#define PE2_TA_START_BATTERY_SOC	0
#define PE2_TA_STOP_BATTERY_SOC		85
#define PE2_V_CHARGER_MIN		4600000
#define PE2_CABLE_IMP_THRESHOLD		699
#define PE2_VBAT_CABLE_IMP_THRESHOLD	3900000
#define PE2_SC_INPUT_CURRENT		3200000
#define PE2_SC_CHARGER_CURRENT		3000000
#define PE2_DCS_INPUT_CURRENT		3200000
#define PE2_DCS_CHG1_CHARGER_CURRENT	1500000
#define PE2_DCS_CHG2_CHARGER_CURRENT	1500000
#define PE2_SLAVE_MIVR_DIFF		100000
#define PE2_DUAL_POLLING_IEOC		1200000

#define PE2_LOG(fmt, ...) \
do { \
	if (pe2_dbg_level > 0) \
		pr_notice(fmt, ##__VA_ARGS__); \
} while (0)

static int pe2_dbg_level = 1;

enum pe2_state_enum {
	PE2_HW_UNINIT = 0,
	PE2_HW_FAIL,
	PE2_HW_READY,
	PE2_TA_NOT_SUPPORT,
	PE2_RUN,
	PE2_TUNING,
	PE2_POSTCC,
};

static const char *pe2_state_to_str(int state)
{
	static const char * const names[] = {
		"PE2_HW_UNINIT", "PE2_HW_FAIL", "PE2_HW_READY", "PE2_TA_NOT_SUPPORT",
		"PE2_RUN", "PE2_TUNING", "PE2_POSTCC",
	};

	if (state >= 0 && state < ARRAY_SIZE(names))
		return names[state];
	pr_notice("%s unknown state:%d\n", "pe2_state_to_str", state);
	return "PE2_UNKNOWN";
}

struct pe20_profile {
	int vbat;
	int vchr;
};

/* charger devices handed over through alg->driver_hal_data */
struct pe2_hal {
	struct charger_device *chg1_dev;
	struct charger_device *chg2_dev;
};

struct mtk_pe2 {
	struct platform_device *pdev;
	struct chg_alg_device *alg;
	struct mutex access_lock;
	struct wakeup_source *suspend_lock;
	struct mutex cable_out_lock;
	struct mutex data_lock;
	bool is_cable_out_occur;
	struct power_supply *bat_psy;
	int ta_vchr_target;		/* what the TA is asked for / reset to */
	int idx;			/* index into the vbat/vchr profile */
	int ta_vchr_org;		/* last voltage requested from the TA */
	int vbat_threshold;
	int ref_vbat;
	struct pe20_profile profile[PE2_PROFILE_SIZE];
	int vbat_after_reset;
	int aicr;
	int ichg_level_threshold;
	int ta_start_battery_soc;
	int ta_stop_battery_soc;
	int min_charger_voltage;
	int sc_input_current;
	int sc_charger_current;
	int dcs_input_current;
	int dcs_chg1_charger_current;
	int dcs_chg2_charger_current;
	int dual_polling_ieoc;
	int slave_mivr_diff;
	int cable_imp_threshold;
	int vbat_cable_imp_threshold;
	/* settings from the charger framework */
	int cv;
	int old_cv;
	int vbat_mon_en;
	int stop_6pin_re_en;
	int limit_icl1;
	int limit_icl2;
	int limit_cc1;
	int limit_cc2;
	/* resulting limits */
	int input_current1;
	int charging_current1;
	int input_current2;
	int charging_current2;
	bool is_ta_ready;
	enum pe2_state_enum state;
};

static int pe2_safety_check_eoc_cnt;
static struct power_supply *get_pmic_vbus_chg_psy;

/* ---- hal ---------------------------------------------------------------------- */

static int pe2_hal_init_hardware(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	struct pe2_hal *hal;

	PE2_LOG("%s\n", __func__);
	if (!alg) {
		pr_notice("%s: alg is null\n", __func__);
		return -EINVAL;
	}
	hal = alg->driver_hal_data;
	if (!hal) {
		hal = devm_kzalloc(&pe2->pdev->dev, sizeof(*hal), GFP_KERNEL);
		if (!hal)
			return -ENOMEM;
		alg->driver_hal_data = hal;
	}
	hal->chg1_dev = get_charger_by_name("primary_chg");
	if (!hal->chg1_dev)
		return -ENODEV;
	PE2_LOG("%s: Found primary charger\n", __func__);
	hal->chg2_dev = get_charger_by_name("secondary_chg");
	if (!hal->chg2_dev)
		PE2_LOG("%s: Error : can't find secondary charger\n", __func__);
	else
		PE2_LOG("%s: Found secondary charger\n", __func__);
	return 0;
}

static struct pe2_hal *to_hal(struct chg_alg_device *alg)
{
	return alg->driver_hal_data;
}

static int pe2_hal_get_vbat(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	union power_supply_propval prop = {};

	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		PE2_LOG("%s retry to get pe2->bat_psy\n", __func__);
		pe2->bat_psy = devm_power_supply_get_by_phandle(&pe2->pdev->dev, "gauge");
	}
	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		PE2_LOG("%s Couldn't get bat_psy\n", __func__);
		return 3999;
	}
	power_supply_get_property(pe2->bat_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop);
	return prop.intval;
}

static int pe2_hal_get_uisoc(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (!pe2)
		return -ENODEV;
	if (IS_ERR_OR_NULL(pe2->bat_psy))
		pe2->bat_psy = devm_power_supply_get_by_phandle(&pe2->pdev->dev, "gauge");
	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		PE2_LOG("%s Couldn't get bat_psy\n", __func__);
		return 50;
	}
	power_supply_get_property(pe2->bat_psy, POWER_SUPPLY_PROP_CAPACITY, &prop);
	PE2_LOG("%s:%d\n", __func__, prop.intval);
	return prop.intval;
}

static int pe2_hal_get_ibat(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		PE2_LOG("%s retry to get pe2->bat_psy\n", __func__);
		pe2->bat_psy = devm_power_supply_get_by_phandle(&pe2->pdev->dev, "gauge");
	}
	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		PE2_LOG("%s Couldn't get bat_psy\n", __func__);
		return 0;
	}
	power_supply_get_property(pe2->bat_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &prop);
	return prop.intval;
}

/* uV */
static int pe2_hal_get_vbus(struct chg_alg_device *alg)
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
		PE2_LOG("%s Couldn't get chg_psy\n", "get_pmic_vbus");
		ret = -1;
	} else {
		ret = power_supply_get_property(get_pmic_vbus_chg_psy,
						POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop);
	}
	PE2_LOG("%s vbus:%d\n", "get_pmic_vbus", prop.intval);
	vbus = prop.intval * 1000;
	if (ret < 0)
		PE2_LOG("%s: get vbus failed: %d\n", __func__, ret);
	return vbus;
}

static int pe2_hal_get_charger_type(struct chg_alg_device *alg)
{
	union power_supply_propval online = {}, type = {}, usb_type = {};
	struct power_supply *psy;

	if (!alg)
		return -EINVAL;
	psy = power_supply_get_by_name("charger");
	if (IS_ERR_OR_NULL(psy)) {
		pr_err("%s Couldn't get chg_psy\n", __func__);
	} else {
		power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &online);
		power_supply_get_property(psy, POWER_SUPPLY_PROP_TYPE, &type);
		power_supply_get_property(psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
		if (!online.intval || (type.intval == POWER_SUPPLY_TYPE_USB && !usb_type.intval))
			type.intval = POWER_SUPPLY_TYPE_UNKNOWN;
		power_supply_put(psy);
	}
	PE2_LOG("%s online:%d type:%d\n", __func__, online.intval, type.intval);
	return type.intval;
}

static int pe2_hal_set_mivr(struct chg_alg_device *alg, int uV)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	struct pe2_hal *hal;
	bool en = false;
	int ret;

	if (!alg)
		return -EINVAL;
	hal = to_hal(alg);
	ret = charger_dev_set_mivr(hal->chg1_dev, uV);
	if (ret < 0)
		PE2_LOG("%s: failed, ret = %d\n", __func__, ret);
	if (hal->chg2_dev) {
		charger_dev_is_chip_enabled(hal->chg2_dev, &en);
		if (en) {
			ret = charger_dev_set_mivr(hal->chg2_dev, uV + pe2->slave_mivr_diff);
			if (ret < 0)
				PE2_LOG("%s: chg2 failed, ret = %d\n", __func__, ret);
		}
	}
	return ret;
}

static int pe2_hal_get_charger_cnt(struct chg_alg_device *alg)
{
	struct pe2_hal *hal;

	if (!alg)
		return -EINVAL;
	hal = to_hal(alg);
	return (hal->chg1_dev ? 1 : 0) + (hal->chg2_dev ? 1 : 0);
}

static bool pe2_hal_is_chip_enable(struct chg_alg_device *alg, int idx)
{
	struct pe2_hal *hal;
	bool en = false;

	if (!alg)
		return true;
	hal = to_hal(alg);
	if (idx == 0)
		charger_dev_is_chip_enabled(hal->chg1_dev, &en);
	else if (idx == 1)
		charger_dev_is_chip_enabled(hal->chg2_dev, &en);
	else
		return false;
	return en;
}

static void pe2_hal_enable_charger(struct chg_alg_device *alg, int idx, bool en)
{
	struct pe2_hal *hal = to_hal(alg);
	struct charger_device *chg = idx == 0 ? hal->chg1_dev : idx == 1 ? hal->chg2_dev : NULL;

	if (chg)
		charger_dev_enable(chg, en);
	PE2_LOG("%s idx:%d %d\n", __func__, idx, en);
}

static void pe2_hal_charger_enable_chip(struct chg_alg_device *alg, int idx, bool en)
{
	struct pe2_hal *hal = to_hal(alg);
	struct charger_device *chg = idx == 0 ? hal->chg1_dev : idx == 1 ? hal->chg2_dev : NULL;

	PE2_LOG("%s idx:%d %d test\n", __func__, idx, en);
	if (chg)
		charger_dev_enable_chip(chg, en);
	PE2_LOG("%s idx:%d %d %d\n", __func__, idx, en, chg != NULL);
}

/* 30% / 50% smart-charging current scaling, from the tran extension */
static int pe2_hal_get_bypass_energy(struct chg_alg_device *alg)
{
	struct mtk_charger *info;

	if (!alg)
		return -EINVAL;
	info = get_mtk_charger();
	if (!info) {
		PE2_LOG("%s info is NULL\n", __func__);
		return -1;
	}
	PE2_LOG("%s prop.intval=%d\n", __func__, info->tran.ai_disable_soc);
	return info->tran.ai_disable_soc;
}

static void pe2_hal_vbat_mon_en(struct chg_alg_device *alg, bool en)
{
	int ret = charger_dev_enable_6pin_battery_charging(to_hal(alg)->chg1_dev, en);

	PE2_LOG("%s en=%d ret=%d\n", __func__, en, ret);
}

static int pe2_hal_safety_check(struct chg_alg_device *alg, int polling_ieoc)
{
	struct pe2_hal *hal;
	int ret;

	if (!alg)
		return -EINVAL;
	hal = to_hal(alg);
	ret = charger_dev_safety_check(hal->chg1_dev, polling_ieoc);
	if (ret == -EOPNOTSUPP) {
		int ibat = pe2_hal_get_ibat(alg);

		pe2_safety_check_eoc_cnt = ibat <= polling_ieoc ? pe2_safety_check_eoc_cnt + 1 : 0;
		PE2_LOG("%s: polling_ieoc = %d, ibat = %d\n", __func__, polling_ieoc, ibat);
		if (pe2_safety_check_eoc_cnt == 3) {
			charger_dev_notify(hal->chg1_dev, CHARGER_DEV_NOTIFY_EOC);
			pe2_safety_check_eoc_cnt = 0;
		}
	}
	return 0;
}

/* ---- ta control ---------------------------------------------------------------- */

static int pe2_reset_ta_vchr(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	struct pe2_hal *hal = to_hal(alg);
	int ret, ret_value, vbus = 0, delta = 0, i;

	PE2_LOG("%s: starts\n", __func__);
	ret_value = pe2_hal_set_mivr(alg, pe2->min_charger_voltage);
	if (ret_value < 0)
		PE2_LOG("%s:set mivr fail, ret:%d\n", __func__, ret_value);

	pe2->ta_vchr_target = PE2_VBUS_5V;
	for (i = 0; i < 3; i++) {
		if (alg->config == DUAL_CHARGERS_IN_SERIES && hal->chg2_dev &&
		    pe2_hal_is_chip_enable(alg, 1))
			pe2_hal_enable_charger(alg, 1, false);

		ret = charger_dev_reset_ta(hal->chg1_dev);
		if (ret)
			PE2_LOG("%s: fail ,ret=%d\n", "pe2_hal_reset_ta", ret);
		if (ret_value < 0)
			PE2_LOG("%s:reset TA fail, ret:%d\n", __func__, ret_value);
		msleep(250);
		vbus = pe2_hal_get_vbus(alg);
		PE2_LOG("%s: ori_vbus:%d vbus:%d\n", __func__, pe2->ta_vchr_target, vbus);
		delta = abs(vbus - pe2->ta_vchr_target);
		if (delta < 1000001) {
			pe2->idx = -1;
			pe2->ta_vchr_org = vbus;
			break;
		}
	}

	pe2_hal_vbat_mon_en(alg, false);
	pe2->old_cv = 0;
	pe2->stop_6pin_re_en = 0;
	if (delta < 1000001) {
		pe2->vbat_after_reset = pe2_hal_get_vbus(alg);
		PE2_LOG("%s: OK\n", __func__);
	} else {
		PE2_LOG("%s: failed, ret = %d\n", __func__, ret_value);
		ret = pe2_hal_set_mivr(alg, pe2->ta_vchr_org - 500000);
		ret_value = -2;
		if (ret < 0)
			PE2_LOG("%s:set mivr fail, ret:%d\n", __func__, ret);
	}
	return ret_value;
}

static void pe2_leave(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	int ret;

	PE2_LOG("%s: starts\n", __func__);
	ret = pe2_reset_ta_vchr(alg);
	if (ret)
		PE2_LOG("%s: failed, state = %d, ret = %d\n", __func__, pe2->state, ret);
	mtk_chg_enable_vbus_ovp(true);
	pe2_hal_set_mivr(alg, pe2->min_charger_voltage);
	PE2_LOG("%s: OK\n", __func__);
}

/* ask the TA for <uV>; 0 on success, -1 cable out, -2 failure */
static int pe20_set_ta_vchr(struct chg_alg_device *alg, u32 chr_volt)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	struct pe2_hal *hal = to_hal(alg);
	int retry_cnt = 0, pat_cnt = 0;
	int vchr_before, vchr_after = 0, delta, ret, ptn_ret;
	bool pattern_ok;

	PE2_LOG("%s: starts, target:%d\n", __func__, chr_volt / 1000);
	do {
		vchr_before = pe2_hal_get_vbus(alg);
		PE2_LOG("%s: starts\n", "_pe20_set_ta_vchr");
		if (pe2->is_cable_out_occur) {
			PE2_LOG("%s: failed, cable out\n", "_pe20_set_ta_vchr");
			pattern_ok = false;
			ret = -1;
		} else {
			if (alg->config == DUAL_CHARGERS_IN_SERIES && hal->chg2_dev &&
			    pe2_hal_is_chip_enable(alg, 1))
				pe2_hal_enable_charger(alg, 1, false);
			ptn_ret = charger_dev_send_ta20_current_pattern(hal->chg1_dev, chr_volt);
			pattern_ok = ptn_ret >= 0;
			if (!pattern_ok)
				PE2_LOG("%s: pattern failed, ret = %d\n", "_pe20_set_ta_vchr", ptn_ret);
			ret = pattern_ok ? 0 : -2;
		}

		vchr_after = pe2_hal_get_vbus(alg);
		delta = abs(vchr_after - (int)chr_volt);
		PE2_LOG("ret:%d delta:%d %d %d\n", ret, delta, vchr_after, chr_volt);
		if (pattern_ok && delta < 500000) {
			PE2_LOG("%s: OK, vchr = (%d, %d), vchr_target = %dmV\n", __func__,
				vchr_before / 1000, vchr_after / 1000, chr_volt / 1000);
			return 0;
		}

		if (retry_cnt > 1 || pattern_ok)
			pat_cnt++;
		else
			retry_cnt++;

		ptn_ret = pe2_hal_set_mivr(alg, pe2->min_charger_voltage);
		if (ptn_ret < 0)
			PE2_LOG("%s:set mivr fail, ret:%d\n", __func__, ptn_ret);
		PE2_LOG("%s: retry_cnt = (%d, %d), vchr = (%d, %d), vchr_target = %dmV\n", __func__,
			retry_cnt, pat_cnt, vchr_before / 1000, vchr_after / 1000, chr_volt / 1000);
		PE2_LOG("%s: %d %d %d %d\n", __func__, pe2->is_cable_out_occur,
			pe2_hal_get_charger_type(alg), pat_cnt, 2);

		if (pe2->is_cable_out_occur) {
			PE2_LOG("%s: failed, vchr_org = %dmV, vchr_after = %dmV, target_vchr = %dmV\n",
				__func__, pe2->ta_vchr_target / 1000, vchr_after / 1000,
				chr_volt / 1000);
			return -1;
		}
	} while (pat_cnt < 2 && pe2_hal_get_charger_type(alg) == POWER_SUPPLY_TYPE_USB_DCP);

	PE2_LOG("%s: failed, vchr_org = %dmV, vchr_after = %dmV, target_vchr = %dmV\n", __func__,
		pe2->ta_vchr_target / 1000, vchr_after / 1000, chr_volt / 1000);
	return pe2->is_cable_out_occur ? -1 : -2;
}

/* ---- charging current / cv ------------------------------------------------------ */

static void pe2_apply_cv(struct chg_alg_device *alg, struct mtk_pe2 *pe2)
{
	struct charger_device *chg1 = to_hal(alg)->chg1_dev;

	if (pe2->old_cv == 0 || pe2->old_cv != pe2->cv || !pe2->vbat_mon_en) {
		charger_dev_enable_6pin_battery_charging(chg1, false);
		charger_dev_set_constant_voltage(chg1, pe2->cv);
		if (pe2->vbat_mon_en && pe2->stop_6pin_re_en != 1)
			charger_dev_enable_6pin_battery_charging(chg1, true);
		pe2->old_cv = pe2->cv;
	} else if (pe2->stop_6pin_re_en != 1) {
		pe2->stop_6pin_re_en = 1;
		charger_dev_enable_6pin_battery_charging(chg1, true);
	}
}

static void pe2_set_chg1(struct chg_alg_device *alg, struct mtk_pe2 *pe2)
{
	struct charger_device *chg1 = to_hal(alg)->chg1_dev;

	charger_dev_set_charging_current(chg1, pe2->charging_current1);
	charger_dev_set_input_current(chg1, pe2->input_current1);
	charger_dev_set_constant_voltage(chg1, pe2->cv);
}

/*
 * Compute the limits for the running states. Returns the start_algo return
 * code (0 keep running, 7 leave).
 */
static int pe2_run_single(struct chg_alg_device *alg, struct mtk_pe2 *pe2)
{
	struct charger_device *chg1 = to_hal(alg)->chg1_dev;
	u32 min_cc = 0, min_in = 0;
	int bypass, cc, icl;

	if (pe2->limit_icl1 == 0 || pe2->limit_cc1 == 0)
		return 7;

	mutex_lock(&pe2->data_lock);
	cc = pe2->sc_charger_current;
	if (pe2->limit_cc1 == -1) {
		pe2->charging_current1 = cc;
	} else {
		if (pe2->limit_cc1 < cc)
			pe2->charging_current1 = pe2->limit_cc1;
		charger_dev_get_min_charging_current(chg1, &min_cc);
		if (pe2->limit_cc1 < (int)min_cc)
			pe2->charging_current1 = 0;
	}
	icl = pe2->sc_input_current;
	if (pe2->limit_icl1 == -1 || icl <= pe2->limit_icl1) {
		pe2->input_current1 = icl;
	} else {
		pe2->input_current1 = pe2->limit_icl1;
		charger_dev_get_min_input_current(chg1, &min_in);
		if (pe2->limit_icl1 < (int)min_in)
			pe2->input_current1 = 0;
	}
	mutex_unlock(&pe2->data_lock);

	if (pe2->input_current1 == 0 || pe2->charging_current1 == 0)
		return 7;

	bypass = pe2_hal_get_bypass_energy(alg);
	if (bypass == 30 || bypass == 50) {
		int v = pe2->charging_current1 * bypass;

		pe2->charging_current1 = v >= 50000000 ? v / 100 : 500000;
	}
	charger_dev_set_charging_current(chg1, pe2->charging_current1);
	charger_dev_set_input_current(chg1, pe2->input_current1);
	pe2_apply_cv(alg, pe2);
	return 0;
}

static int pe2_run_dual(struct chg_alg_device *alg, struct mtk_pe2 *pe2)
{
	struct pe2_hal *hal = to_hal(alg);
	struct charger_device *chg1 = hal->chg1_dev;
	struct charger_device *chg2 = hal->chg2_dev;
	u32 min_cc = 0, min_in = 0;
	bool chip_en;
	int bypass, icl, cc1;

	if (pe2->limit_icl1 == 0 || pe2->limit_cc1 == 0 || pe2->limit_cc2 == 0)
		return 7;

	mutex_lock(&pe2->data_lock);
	icl = pe2->dcs_input_current;
	if (pe2->limit_icl1 == -1 || icl <= pe2->limit_icl1) {
		pe2->input_current1 = icl;
	} else {
		pe2->input_current1 = pe2->limit_icl1;
		charger_dev_get_min_input_current(chg1, &min_in);
		if (pe2->limit_icl1 < (int)min_in)
			pe2->input_current1 = 0;
	}
	cc1 = pe2->dcs_chg1_charger_current;
	if (pe2->limit_cc1 == -1 || cc1 <= pe2->limit_cc1) {
		pe2->charging_current1 = cc1;
	} else {
		pe2->charging_current1 = pe2->limit_cc1;
		charger_dev_get_min_charging_current(chg1, &min_cc);
		if (pe2->limit_cc1 < (int)min_cc)
			pe2->charging_current1 = 0;
	}
	if (pe2->state == PE2_RUN) {
		pe2->charging_current2 = pe2->dcs_chg2_charger_current;
		pe2->input_current2 = pe2->input_current1;
	}
	if (pe2->limit_cc2 != -1 && pe2->limit_cc2 < pe2->charging_current2) {
		pe2->charging_current2 = pe2->limit_cc2;
		charger_dev_get_min_charging_current(chg2, &min_cc);
		if (pe2->limit_cc2 < (int)min_cc)
			pe2->charging_current2 = 0;
	}
	mutex_unlock(&pe2->data_lock);

	if (!pe2->input_current1 || !pe2->charging_current1 || !pe2->charging_current2) {
		charger_dev_enable(chg2, false);
		charger_dev_enable_chip(chg2, false);
		return 7;
	}

	bypass = pe2_hal_get_bypass_energy(alg);
	if (bypass == 30 || bypass == 50) {
		int v = pe2->charging_current1 * bypass;

		if (pe2->state == PE2_RUN) {
			pe2->charging_current2 = pe2->charging_current2 * bypass / 100;
			pe2->charging_current1 = v / 100;
			if (pe2->charging_current1 + pe2->charging_current2 < 1250000) {
				pe2->charging_current1 = 625000;
				pe2->charging_current2 = 625000;
			}
		} else {
			pe2->charging_current1 = v < 125000000 ? 1250000 : v / 100;
		}
	}

	charger_dev_is_chip_enabled(chg2, &chip_en);
	switch (pe2->state) {
	case PE2_POSTCC:
		charger_dev_enable_termination(chg1, true);
		pe2_set_chg1(alg, pe2);
		return 0;
	case PE2_TUNING:
	case PE2_RUN:
		if (!chip_en)
			charger_dev_enable_chip(chg2, true);
		charger_dev_enable(chg2, true);
		if (pe2->state == PE2_RUN) {
			charger_dev_set_input_current(chg2, pe2->input_current2);
			charger_dev_set_charging_current(chg2, pe2->charging_current2);
		}
		charger_dev_set_eoc_current(chg1, pe2->dual_polling_ieoc);
		charger_dev_enable_termination(chg1, false);
		pe2_hal_safety_check(alg, pe2->dual_polling_ieoc);
		pe2_set_chg1(alg, pe2);
		return 0;
	default:
		return 7;
	}
}

/* ---- algorithm ops ----------------------------------------------------------------- */

static int _pe2_init_algo(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	struct mtk_charger *info;
	int ret, cnt;

	mutex_lock(&pe2->access_lock);
	if (pe2_hal_init_hardware(alg) == 0) {
		pe2->state = PE2_HW_READY;
	} else {
		pe2->state = PE2_HW_FAIL;
		PE2_LOG("%s:init hw fail\n", __func__);
	}

	pe2_hal_vbat_mon_en(alg, false);
	pe2->old_cv = 0;
	pe2->stop_6pin_re_en = 0;
	pe2->is_ta_ready = false;

	if (!pe2->alg) {
		PE2_LOG("%s: use default table, %d\n", __func__, -EINVAL);
	} else {
		charger_dev_set_pe20_efficiency_table(to_hal(pe2->alg)->chg1_dev);
	}

	if (alg->config == DUAL_CHARGERS_IN_SERIES) {
		cnt = pe2_hal_get_charger_cnt(alg);
		alg->config = cnt == 2 ? DUAL_CHARGERS_IN_SERIES : SINGLE_CHARGER;
		goto log_level;
	}
	if (alg->config == DUAL_CHARGERS_IN_PARALLEL)
		PE2_LOG("%s does not support DUAL_CHARGERS_IN_PARALLEL\n", __func__);
	alg->config = SINGLE_CHARGER;

log_level:
	info = get_mtk_charger();
	if (!info) {
		pr_notice("%s: log_level=%d", __func__, -1);
	} else {
		ret = info->log_level;
		pr_notice("%s: log_level=%d", __func__, ret);
		if (ret > 0)
			pe2_dbg_level = ret;
	}
	mutex_unlock(&pe2->access_lock);
	PE2_LOG("%s config:%d\n", __func__, alg->config);
	return 0;
}

static int _pe2_is_algo_ready(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	int ret_value, uisoc;

	mutex_lock(&pe2->access_lock);
	__pm_stay_awake(pe2->suspend_lock);
	PE2_LOG("%s state:%s\n", __func__, pe2_state_to_str(pe2->state));

	switch (pe2->state) {
	case PE2_RUN:
	case PE2_TUNING:
	case PE2_POSTCC:
		ret_value = ALG_RUNNING;
		break;
	case PE2_HW_READY:
		uisoc = pe2_hal_get_uisoc(alg);
		if (pe2_hal_get_charger_type(alg) == POWER_SUPPLY_TYPE_USB_DCP) {
			if ((uisoc < pe2->ta_start_battery_soc &&
			     pe2->vbat_threshold < pe2->ref_vbat) ||
			    uisoc >= pe2->ta_stop_battery_soc ||
			    pe2->limit_cc1 != -1 ||
			    (pe2->limit_cc2 != -1 && alg->config == DUAL_CHARGERS_IN_SERIES))
				ret_value = ALG_NOT_READY;
			else
				ret_value = ALG_READY;
			break;
		}
		ret_value = ALG_TA_NOT_SUPPORT;
		break;
	case PE2_TA_NOT_SUPPORT:
		ret_value = ALG_TA_NOT_SUPPORT;
		break;
	default:
		ret_value = ALG_INIT_FAIL;
		break;
	}
	__pm_relax(pe2->suspend_lock);
	mutex_unlock(&pe2->access_lock);
	return ret_value;
}

/* HW_READY: decide whether to start PE2 and, if so, bring the TA up. */
static int pe2_ready_state(struct chg_alg_device *alg, struct mtk_pe2 *pe2, int *next_state)
{
	struct charger_device *chg1 = to_hal(alg)->chg1_dev;
	struct tran_device *sc;
	union com_propval blk = {};
	ktime_t t0;
	bool mivr_state = false;
	int uisoc, ret, target, v1, v2, imp, aicr;
	int ret_code = 2;
	struct mtk_charger *info;

	uisoc = pe2_hal_get_uisoc(alg);
	if (pe2_hal_get_charger_type(alg) != POWER_SUPPLY_TYPE_USB_DCP || pe2->is_cable_out_occur)
		goto not_support;

	if (!((uisoc >= pe2->ta_start_battery_soc || pe2->ref_vbat <= pe2->vbat_threshold) &&
	      uisoc < pe2->ta_stop_battery_soc))
		goto skip;

	sc = tran_get_by_name("smart_charging");
	if (IS_ERR_OR_NULL(sc))
		PE2_LOG("%s: get smartchg_dev fail\n", "pe2_hal_get_bypass_status");
	else {
		tran_dev_get_prop(sc, (enum tran_common_prop)TRAN_PROP_SC_BLOCK_ALG, &blk);
		if (blk.intval == 1)
			goto skip;
	}

	if (pe2_reset_ta_vchr(alg))
		goto not_support;
	if (pe2->is_cable_out_occur)
		goto not_support;

	aicr = alg->config == DUAL_CHARGERS_IN_SERIES ? pe2->dcs_input_current :
	       pe2->sc_input_current;
	if (pe2->vbat_cable_imp_threshold >= pe2->vbat_after_reset) {
		/* measure the cable impedance */
		charger_dev_enable_cable_drop_comp(chg1, false);
		t0 = ktime_get_boottime();
		charger_dev_set_charging_current(chg1, 2500000);
		mdelay(240);
		pe2_hal_set_mivr(alg, pe2->min_charger_voltage);
		PE2_LOG("%s: %lld\n", "pe2_check_cable_impedance", ktime_to_ms(ktime_sub(ktime_get_boottime(), t0)));
		charger_dev_set_input_current(chg1, 800000);
		msleep(150);
		charger_dev_get_mivr_state(chg1, &mivr_state);
		if (mivr_state) {
			pe2->aicr = 1000000;
		} else {
			v1 = pe2_hal_get_vbus(alg);
			charger_dev_set_input_current(chg1, 500000);
			msleep(20);
			v2 = pe2_hal_get_vbus(alg);
			imp = abs(v1 - v2) * 10 / 2775;
			charger_dev_set_input_current(chg1, 100000);
			msleep(250);
			if (imp < pe2->cable_imp_threshold) {
				pe2->aicr = aicr;
				PE2_LOG("Normal cable\n");
			} else {
				pe2->aicr = 1000000;
				PE2_LOG("Bad cable\n");
			}
			charger_dev_set_input_current(chg1, pe2->aicr);
		}
	} else {
		pe2->aicr = aicr;
		PE2_LOG("%s not started: set aicr:%dmA, vbat:%dmV, mivr_state:%d\n", "pe2_check_cable_impedance",
			pe2->aicr / 1000, pe2->vbat_after_reset / 1000, mivr_state);
	}
	if (pe2->is_cable_out_occur)
		goto not_support;

	info = get_mtk_charger();
	pe2->ta_vchr_org = pe2_hal_get_vbus(alg);
	mtk_chg_enable_vbus_ovp(false);
	target = abs(pe2->ta_vchr_org - PE2_VBUS_8V5) < 500001 ? PE2_VBUS_6V5 : PE2_VBUS_8V5;
	ret = pe20_set_ta_vchr(alg, target);
	if (ret < 0) {
		mtk_chg_enable_vbus_ovp(true);
		goto not_support;
	}
	if (info)
		mtk_chgstat_pump(info);
	pe2->is_ta_ready = true;
	*next_state = PE2_RUN;
	return 5;

skip:
	pe2_reset_ta_vchr(alg);
	return 1;
not_support:
	pe2_reset_ta_vchr(alg);
	*next_state = PE2_TA_NOT_SUPPORT;
	return ret_code;
}

static int pe2_run_state(struct chg_alg_device *alg, struct mtk_pe2 *pe2)
{
	struct pe20_profile *prof = pe2->profile;
	int vbat, vbus, ibat, uisoc, vbus_now, i, idx_new = -1, ret = 0, target, need;

	if (pe2->is_cable_out_occur)
		return 2;

	vbat = pe2_hal_get_vbat(alg);
	vbus = pe2_hal_get_vbus(alg);
	ibat = pe2_hal_get_ibat(alg);
	vbus_now = pe2_hal_get_vbus(alg);

	/* TA fell back to 5V by itself */
	if (abs(vbus_now - pe2->ta_vchr_target) < 1000000) {
		pe2_leave(alg);
		pe2->ta_vchr_target = vbus_now;
		return 1;
	}

	ibat = pe2_hal_get_ibat(alg);
	uisoc = pe2_hal_get_uisoc(alg);
	if (ibat >= 1 && uisoc > pe2->ta_stop_battery_soc && ibat < pe2->ichg_level_threshold) {
		pe2_leave(alg);
		return 7;
	}

	/* pick the profile step for the current vbat (with hysteresis) */
	for (i = 0; i < PE2_PROFILE_SIZE; i++) {
		if ((u32)(prof[i].vbat + 100000) < (u32)vbat)
			continue;
		if ((u32)(prof[i].vbat + 30000) < (u32)vbat && i < pe2->idx)
			continue;
		idx_new = i;
		break;
	}

	if (idx_new >= 0) {
		target = prof[idx_new].vchr;
		need = 2;
		if (target - vbus < 1000000)
			need = pe2->ta_vchr_org != target;
		pe2->idx = idx_new;
		pe2->ta_vchr_org = target;
		if (!need) {
			pe2_hal_set_mivr(alg, target - 800000);
		} else if (!pe20_set_ta_vchr(alg, target)) {
			pe2_hal_set_mivr(alg, pe2->ta_vchr_org - 800000);
		} else {
			pe2_leave(alg);
			return 2;
		}
	}

	if (alg->config != DUAL_CHARGERS_IN_SERIES)
		ret = pe2_run_single(alg, pe2);
	else
		ret = pe2_run_dual(alg, pe2);
	if (ret == 7)
		pe2_leave(alg);
	return ret;
}

static int _pe2_start_algo(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	int ret = 0, next = 0;

	mutex_lock(&pe2->access_lock);
	__pm_stay_awake(pe2->suspend_lock);

	while (1) {
		PE2_LOG("%s state:%d %s\n", __func__, pe2->state, pe2_state_to_str(pe2->state));
		switch (pe2->state) {
		case PE2_RUN:
		case PE2_TUNING:
		case PE2_POSTCC:
			ret = pe2_run_state(alg, pe2);
			if (ret == 1) {
				pe2->state = PE2_HW_READY;
				continue;
			}
			if (ret == 7)
				pe2->state = PE2_HW_READY;
			else if (ret == 2)
				pe2->state = PE2_TA_NOT_SUPPORT;
			goto out;
		case PE2_HW_READY:
			ret = pe2_ready_state(alg, pe2, &next);
			if (ret == 5) {
				pe2->state = next;
				continue;
			}
			if (ret == 2)
				pe2->state = PE2_TA_NOT_SUPPORT;
			goto out;
		case PE2_TA_NOT_SUPPORT:
			ret = 2;
			goto out;
		default:
			ret = 0;
			goto out;
		}
	}
out:
	__pm_relax(pe2->suspend_lock);
	mutex_unlock(&pe2->access_lock);
	return ret;
}

static bool _pe2_is_algo_running(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);

	PE2_LOG("%s\n", __func__);
	return pe2->state >= PE2_RUN && pe2->state <= PE2_POSTCC;
}

static int _pe2_stop_algo(struct chg_alg_device *alg)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);

	PE2_LOG("%s %d\n", __func__, pe2->state);
	if (pe2->state >= PE2_RUN && pe2->state <= PE2_POSTCC) {
		pe2_reset_ta_vchr(alg);
		pe2->state = PE2_HW_READY;
		if (alg->config == DUAL_CHARGERS_IN_SERIES && alg->driver_hal_data) {
			pe2_hal_enable_charger(alg, 1, false);
			pe2_hal_charger_enable_chip(alg, 1, false);
		}
	}
	return 0;
}

static int _pe2_notifier_call(struct chg_alg_device *alg, struct chg_alg_notify *notify)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);
	struct pe2_hal *hal;
	int ret = -EINVAL;

	PE2_LOG("%s evt:%d state:%s\n", __func__, notify->evt, pe2_state_to_str(pe2->state));
	switch (notify->evt) {
	case EVT_PLUG_IN:
		mutex_lock(&pe2->cable_out_lock);
		pe2->is_cable_out_occur = false;
		mutex_unlock(&pe2->cable_out_lock);
		ret = 0;
		break;
	case EVT_PLUG_OUT:
		pe2->stop_6pin_re_en = 0;
		switch (pe2->state) {
		case PE2_HW_UNINIT:
		case PE2_HW_FAIL:
			ret = 0;
			break;
		case PE2_HW_READY:
			mutex_lock(&pe2->cable_out_lock);
			pe2->is_cable_out_occur = true;
			mutex_unlock(&pe2->cable_out_lock);
			ret = 0;
			break;
		case PE2_TA_NOT_SUPPORT:
			pe2->state = PE2_HW_READY;
			ret = 0;
			break;
		default:
			mutex_lock(&pe2->cable_out_lock);
			pe2->is_cable_out_occur = true;
			mutex_unlock(&pe2->cable_out_lock);
			/* wait for the running start_algo to drop the lock */
			while (!mutex_trylock(&pe2->access_lock))
				msleep(100);
			mutex_lock(&pe2->cable_out_lock);
			pe2->is_cable_out_occur = false;
			mutex_unlock(&pe2->cable_out_lock);
			pe2->ta_vchr_target = PE2_VBUS_5V;
			pe2->idx = -1;
			pe2_hal_vbat_mon_en(alg, false);
			pe2->old_cv = 0;
			pe2->stop_6pin_re_en = 0;
			pe2->is_ta_ready = false;
			mtk_chg_enable_vbus_ovp(true);
			pe2_hal_set_mivr(alg, pe2->min_charger_voltage);
			if (alg->config == DUAL_CHARGERS_IN_SERIES && alg->driver_hal_data) {
				pe2_hal_enable_charger(alg, 1, false);
				pe2_hal_charger_enable_chip(alg, 1, false);
			}
			pe2->state = PE2_HW_READY;
			mutex_unlock(&pe2->access_lock);
			ret = 0;
			break;
		}
		break;
	case EVT_FULL:
		pe2->stop_6pin_re_en = 1;
		ret = 0;
		if (pe2->state < PE2_RUN)
			break;
		if (pe2->state <= PE2_POSTCC) {
			if (alg->config == DUAL_CHARGERS_IN_SERIES) {
				bool en = false, chip = false;
				u32 cur = 0, min = 0;

				hal = to_hal(alg);
				if (!alg->driver_hal_data) {
					chip = true;
				} else {
					if (hal->chg2_dev)
						charger_dev_is_enabled(hal->chg2_dev, &en);
					charger_dev_is_chip_enabled(hal->chg2_dev, &chip);
					if (en && chip) {
						if (hal->chg2_dev)
							charger_dev_get_charging_current(hal->chg2_dev,
											 (int *)&cur);
						if (hal->chg2_dev)
							charger_dev_get_min_charging_current(hal->chg2_dev,
											     &min);
						if ((int)min < (int)cur - 500000) {
							pe2->state = PE2_TUNING;
							mutex_lock(&pe2->data_lock);
							if (pe2->charging_current2 >= 500000)
								pe2->charging_current2 = cur - 500000;
							if (hal->chg2_dev)
								charger_dev_set_charging_current(hal->chg2_dev,
												 pe2->charging_current2);
							mutex_unlock(&pe2->data_lock);
							ret = 1;
						} else {
							pe2->state = PE2_POSTCC;
							if (hal->chg2_dev)
								charger_dev_enable(hal->chg2_dev, false);
							if (hal->chg1_dev)
								charger_dev_enable_termination(hal->chg1_dev, true);
							ret = 1;
						}
						break;
					}
				}
				pe2->state = PE2_HW_READY;
				pe2_leave(alg);
				ret = !alg->is_polling_mode;
				break;
			}
			if (pe2->state == PE2_RUN) {
				pe2_leave(alg);
				pe2->state = PE2_HW_READY;
				ret = 0;
			}
		}
		break;
	case EVT_BATPRO_DONE:
		pe2->vbat_mon_en = 0;
		ret = 0;
		break;
	default:
		break;
	}
	return ret;
}

static int _pe2_get_prop(struct chg_alg_device *alg, enum chg_alg_props s, int *value)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);

	pr_notice("%s\n", __func__);
	switch ((int)s) {
	case 3:
		*value = pe2->is_ta_ready;
		break;
	case ALG_MAX_VBUS:
		*value = 10000;
		break;
	default:
		pr_notice("%s does not support prop:%d\n", __func__, s);
		return 0;
	}
	return 0;
}

static int _pe2_set_prop(struct chg_alg_device *alg, enum chg_alg_props s, int value)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);

	pr_notice("%s %d %d\n", __func__, s, value);
	switch ((int)s) {
	case 3:
		pe2->is_ta_ready = value != 0;
		break;
	case ALG_REF_VBAT:
		pe2->ref_vbat = value;
		break;
	case ALG_LOG_LEVEL:
		pe2_dbg_level = value;
		break;
	}
	return 0;
}

static int _pe2_set_setting(struct chg_alg_device *alg, struct chg_limit_setting *setting)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);

	PE2_LOG("%s cv:%d icl:%d,%d cc:%d,%d, 6pin_en:%d\n", __func__, setting->cv,
		setting->input_current_limit1, setting->input_current_limit2,
		setting->charging_current_limit1, setting->charging_current_limit2,
		setting->vbat_mon_en);
	mutex_lock(&pe2->access_lock);
	__pm_stay_awake(pe2->suspend_lock);
	pe2->cv = setting->cv;
	pe2->vbat_mon_en = setting->vbat_mon_en;
	pe2->limit_icl1 = setting->input_current_limit1;
	pe2->limit_cc1 = setting->charging_current_limit1;
	pe2->limit_icl2 = setting->input_current_limit2;
	pe2->limit_cc2 = setting->charging_current_limit2;
	__pm_relax(pe2->suspend_lock);
	mutex_unlock(&pe2->access_lock);
	return 0;
}

static int pe2_set_sc_pcb_current(struct chg_alg_device *alg, int cur)
{
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);

	pe2->sc_charger_current = cur;
	pr_err("%s %d %d\n", __func__, cur, cur);
	return 0;
}

static int pe2_set_dcs_pcb_current(struct chg_alg_device *alg, int cur1, int cur2)
{
	static bool is_first;
	static int dcs_chg1_curr_max, dcs_chg2_curr_max;
	struct mtk_pe2 *pe2 = dev_get_drvdata(&alg->dev);

	if (!is_first) {
		dcs_chg1_curr_max = pe2->dcs_chg1_charger_current;
		dcs_chg2_curr_max = pe2->dcs_chg2_charger_current;
		is_first = true;
	}
	pe2->dcs_chg1_charger_current = min(cur1, dcs_chg1_curr_max);
	pe2->dcs_chg2_charger_current = min(cur2, dcs_chg2_curr_max);
	pr_info("%s %d %d\n", __func__, pe2->dcs_chg1_charger_current,
		pe2->dcs_chg2_charger_current);
	return 0;
}

static struct chg_alg_ops pe2_alg_ops = {
	.init_algo = _pe2_init_algo,
	.is_algo_ready = _pe2_is_algo_ready,
	.start_algo = _pe2_start_algo,
	.is_algo_running = _pe2_is_algo_running,
	.stop_algo = _pe2_stop_algo,
	.notifier_call = _pe2_notifier_call,
	.get_prop = _pe2_get_prop,
	.set_prop = _pe2_set_prop,
	.set_sc_pcb_current = pe2_set_sc_pcb_current,
	.set_dcs_pcb_current = pe2_set_dcs_pcb_current,
	.set_current_limit = _pe2_set_setting,
};

static const struct pe20_profile pe20_default_profile[PE2_PROFILE_SIZE] = {
	{ 3400000, 8500000 }, { 3500000, 8500000 }, { 3600000, 8500000 },
	{ 3700000, 9000000 }, { 3800000, 9000000 }, { 3900000, 9000000 },
	{ 4000000, 9000000 }, { 4100000, 9000000 }, { 4200000, 9000000 },
	{ 4300000, 9000000 },
};

static void pe2_read_u32(struct device_node *np, const char *name, int *val, int def,
			 const char *tag)
{
	u32 v;

	if (of_property_read_u32(np, name, &v) < 0) {
		pr_notice("use default %s:%d\n", tag, def);
		*val = def;
	} else {
		*val = v;
	}
}

static int mtk_pe2_probe(struct platform_device *pdev)
{
	struct mtk_pe2 *pe2;
	struct device_node *np = pdev->dev.of_node;
	u32 v;

	pr_notice("%s: starts\n", __func__);
	pe2 = devm_kzalloc(&pdev->dev, sizeof(*pe2), GFP_KERNEL);
	if (!pe2)
		return -ENOMEM;
	platform_set_drvdata(pdev, pe2);
	pe2->pdev = pdev;
	pe2->suspend_lock = wakeup_source_register(NULL, "PE+20 suspend wakelock");
	mutex_init(&pe2->access_lock);
	mutex_init(&pe2->cable_out_lock);
	mutex_init(&pe2->data_lock);
	pe2->ta_vchr_target = PE2_VBUS_5V;
	pe2->idx = -1;
	pe2->ta_vchr_org = PE2_VBUS_5V;
	pe2->state = PE2_HW_UNINIT;

	pe2_read_u32(np, "pe20_ichg_level_threshold", &pe2->ichg_level_threshold,
		     PE2_ICHG_LEAVE_THRESHOLD, "PE20_ICHG_LEAVE_THRESHOLD");
	pe2_read_u32(np, "ta_start_battery_soc", &pe2->ta_start_battery_soc,
		     PE2_TA_START_BATTERY_SOC, "TA_START_BATTERY_SOC");
	pe2_read_u32(np, "ta_stop_battery_soc", &pe2->ta_stop_battery_soc,
		     PE2_TA_STOP_BATTERY_SOC, "TA_STOP_BATTERY_SOC");
	pe2_read_u32(np, "min_charger_voltage", &pe2->min_charger_voltage,
		     PE2_V_CHARGER_MIN, "V_CHARGER_MIN");
	pe2_read_u32(np, "cable_imp_threshold", &pe2->cable_imp_threshold,
		     PE2_CABLE_IMP_THRESHOLD, "CABLE_IMP_THRESHOLD");
	pe2_read_u32(np, "vbat_cable_imp_threshold", &pe2->vbat_cable_imp_threshold,
		     PE2_VBAT_CABLE_IMP_THRESHOLD, "VBAT_CABLE_IMP_THRESHOLD");
	pe2_read_u32(np, "sc_input_current", &pe2->sc_input_current,
		     PE2_SC_INPUT_CURRENT, "SC_INPUT_CURRENT");
	pe2_read_u32(np, "sc_charger_current", &pe2->sc_charger_current,
		     PE2_SC_CHARGER_CURRENT, "SC_CHARGING_CURRENT");
	pe2_read_u32(np, "dcs_input_current", &pe2->dcs_input_current,
		     PE2_DCS_INPUT_CURRENT, "DCS_INPUT_CURRENT");
	pe2_read_u32(np, "dcs_chg1_charger_current", &pe2->dcs_chg1_charger_current,
		     PE2_DCS_CHG1_CHARGER_CURRENT, "DCS_CHG1_CHARGER_CURRENT");
	if (of_property_read_u32(np, "dcs_chg2_charger_current", &v) < 0) {
		pr_notice("use default DCS_CHG2_CHARGER_CURRENT:%d\n", 3000000);
		pe2->dcs_chg2_charger_current = PE2_DCS_CHG2_CHARGER_CURRENT;
	} else {
		pe2->dcs_chg2_charger_current = v;
	}
	pe2_read_u32(np, "slave_mivr_diff", &pe2->slave_mivr_diff,
		     PE2_SLAVE_MIVR_DIFF, "slave_mivr_diff");
	pe2_read_u32(np, "dual_polling_ieoc", &pe2->dual_polling_ieoc,
		     PE2_DUAL_POLLING_IEOC, "dual_polling_ieoc");
	if (of_property_read_u32(np, "vbat_threshold", &v) < 0) {
		pr_notice("turn off vbat_threshold checking:%d\n", -1);
		pe2->vbat_threshold = -1;
	} else {
		pe2->vbat_threshold = v;
	}

	pe2->bat_psy = devm_power_supply_get_by_phandle(&pdev->dev, "gauge");
	if (IS_ERR_OR_NULL(pe2->bat_psy))
		PE2_LOG("%s: devm power fail to get bat_psy\n", __func__);

	memcpy(pe2->profile, pe20_default_profile, sizeof(pe2->profile));

	pe2->alg = chg_alg_device_register("pe2", &pdev->dev, pe2, &pe2_alg_ops, NULL);
	return 0;
}

static void mtk_pe2_remove(struct platform_device *pdev)
{
}

static void mtk_pe2_shutdown(struct platform_device *pdev)
{
}

static const struct of_device_id mtk_pe2_of_match[] = {
	{ .compatible = "mediatek,charger,pe2" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_pe2_of_match);

static struct platform_driver mtk_pe2_driver = {
	.probe = mtk_pe2_probe,
	.remove = mtk_pe2_remove,
	.shutdown = mtk_pe2_shutdown,
	.driver = {
		.name = "pe2",
		.of_match_table = mtk_pe2_of_match,
	},
};
module_platform_driver(mtk_pe2_driver);

MODULE_AUTHOR("wy.chuang <wy.chuang@mediatek.com>");
MODULE_DESCRIPTION("MTK Pump Express 2 algorithm Driver");
MODULE_LICENSE("GPL");
