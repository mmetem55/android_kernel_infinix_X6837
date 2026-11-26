// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek Pump Express 4.0 (PD APDO / PPS) charging algorithm.
 *
 * Reconstructed from mtk_pep40.ko.  The adapter capability list is read from
 * the pd_adapter, a power/voltage point is picked from it for the requested
 * power, and the TA output is then steered in 50mV steps while the charger
 * input current is watched (cc state).
 */

#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>

#include "adapter_class.h"
#include "charger_class.h"
#include "mtk_charger.h"
#include "mtk_charger_algorithm_class.h"
#include "tran_mtk_charger.h"

#define PE4_LOG(lvl, fmt, ...) \
do { \
	if (pe4_dbg_level > (lvl)) \
		pr_notice(fmt, ##__VA_ARGS__); \
} while (0)

#define PE4_MAX_VBUS			11000
#define PE4_MAX_IBUS			3000
#define PE4_MIN_CHARGER_VOLTAGE		4600000
#define PE4_STOP_BATTERY_SOC		80
#define PE4_HIGH_TEMP_TO_LEAVE		46
#define PE4_HIGH_TEMP_TO_ENTER		39
#define PE4_LOW_TEMP_TO_LEAVE		10
#define PE4_LOW_TEMP_TO_ENTER		10
#define PE4_IBUS_ERR			14
#define PE4_R_CABLE_1A_LOWER		530
#define PE4_R_CABLE_2A_LOWER		390
#define PE4_R_CABLE_3A_LOWER		252
#define PE4_SC_INPUT_CURRENT		3000000
#define PE4_SC_CHARGER_CURRENT		3000000
#define PE4_DCS_INPUT_CURRENT		3000000
#define PE4_DCS_CHG1_CHARGER_CURRENT	1500000
#define PE4_DCS_CHG2_CHARGER_CURRENT	1500000
#define PE4_DUAL_POLLING_IEOC		750000
#define PE4_SLAVE_MIVR_DIFF		100000

#define PE4_CABLE_DROP_MAX		1200	/* mV */
#define PE4_ADAPTER_PROP_PD_TYPE	1

static int pe4_dbg_level = 1;

enum pe4_state_enum {
	PE4_HW_UNINIT = 0,
	PE4_HW_FAIL,
	PE4_HW_READY,
	PE4_TA_NOT_SUPPORT,
	PE4_INIT,
	PE4_RUN,
	PE4_TUNING,
	PE4_POSTCC,
};

static const char *pe4_state_to_str(int state)
{
	static const char * const names[] = {
		"PE4_HW_UNINIT", "PE4_HW_FAIL", "PE4_HW_READY", "PE4_TA_NOT_SUPPORT",
		"PE4_INIT", "PE4_RUN", "PE4_TUNING", "PE4_POSTCC",
	};

	if (state >= 0 && state < ARRAY_SIZE(names))
		return names[state];
	pr_notice("%s unknown state:%d\n", "pe4_state_to_str", state);
	return "PE4_UNKNOWN";
}

/* devices handed over through alg->driver_hal_data */
struct pe4_hal {
	struct charger_device *chg1_dev;
	struct charger_device *chg2_dev;
	struct adapter_device *adapter;
};

struct mtk_pe4 {
	struct platform_device *pdev;
	struct chg_alg_device *alg;
	struct mutex access_lock;
	struct mutex data_lock;
	struct wakeup_source *suspend_lock;
	bool can_query;			/* the TA reports its output */
	int state;
	struct adapter_power_cap cap;
	struct power_supply *bat_psy;
	int vbus;			/* requested TA voltage, mV */
	int vbat;
	int ibus;			/* requested TA current, mA */
	int watt;
	int vbat_threshold;
	int ref_vbat;
	int r_sw;
	int r_cable;
	int r_cable_2;
	int r_cable_3;
	int vbus_pmic;			/* VBUS and TA output at start, mV */
	int ta_vbus;
	int cable_drop;
	int max_ibus_now;		/* ibus limit of the chosen point, mA */
	int cur_max_vbus;
	int cur_max_ibus;
	int ibus_limit_cable;		/* uA, -1: none */
	int ibus_limit_ta;		/* uA, -1: none */
	int cv;
	int old_cv;
	int vbat_mon_en;
	int stop_6pin_re_en;
	int icl1, icl2, cc1, cc2;
	int chg1_cc, chg2_cc, chg1_icl, chg2_icl;
	int cc_poll;
	int sc_charger_current;
	int sc_input_current;
	int dcs_input_current;
	int dcs_chg1_charger_current;
	int dcs_chg2_charger_current;
	int min_charger_voltage;
	int max_vbus;
	int max_ibus;
	int stop_battery_soc;
	int high_temp_to_leave;
	int high_temp_to_enter;
	int low_temp_to_leave;
	int low_temp_to_enter;
	int ibus_err;
	int dual_polling_ieoc;
	int slave_mivr_diff;
	int r_cable_1a_lower;
	int r_cable_2a_lower;
	int r_cable_3a_lower;
};

static struct power_supply *get_pmic_vbus_chg_psy;

static struct pe4_hal *to_hal(struct chg_alg_device *alg)
{
	return alg->driver_hal_data;
}

static struct mtk_pe4 *to_pe4(struct chg_alg_device *alg)
{
	return dev_get_drvdata(&alg->dev);
}

/* ---------------------------------------------------------------- hal */

static int pe4_hal_init_hardware(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal;

	PE4_LOG(2, "%s\n", __func__);
	if (!alg) {
		PE4_LOG(0, "%s: alg is null\n", __func__);
		return -EINVAL;
	}
	hal = alg->driver_hal_data;
	if (!hal) {
		hal = devm_kzalloc(&pe4->pdev->dev, sizeof(*hal), GFP_KERNEL);
		if (!hal)
			return -ENOMEM;
		alg->driver_hal_data = hal;
	}
	hal->chg1_dev = get_charger_by_name("primary_chg");
	if (!hal->chg1_dev) {
		PE4_LOG(0, "%s: Error : can't find primary charger\n", __func__);
		return -ENODEV;
	}
	PE4_LOG(2, "%s: Found primary charger\n", __func__);
	hal->chg2_dev = get_charger_by_name("secondary_chg");
	if (!hal->chg2_dev)
		PE4_LOG(0, "%s: Error : can't find secondary charger\n", __func__);
	else
		PE4_LOG(2, "%s: Found secondary charger\n", __func__);
	hal->adapter = get_adapter_by_name("pd_adapter");
	if (!hal->adapter) {
		PE4_LOG(0, "%s: Error : can't find adapter\n", __func__);
		return -ENODEV;
	}
	PE4_LOG(2, "%s: Found pd adapter\n", __func__);
	return 0;
}

static int pe4_hal_get_vbus(struct chg_alg_device *alg)
{
	union power_supply_propval prop = {};
	u32 vbus = 0;
	int ret;

	if (!alg)
		return -EINVAL;
	ret = charger_dev_get_vbus(to_hal(alg)->chg1_dev, &vbus);
	vbus /= 1000;
	if (ret >= 0)
		return vbus;

	if (!get_pmic_vbus_chg_psy)
		get_pmic_vbus_chg_psy = power_supply_get_by_name("mtk_charger_type");
	if (IS_ERR_OR_NULL(get_pmic_vbus_chg_psy)) {
		PE4_LOG(0, "%s Couldn't get chg_psy\n", "get_pmic_vbus");
		ret = -1;
	} else {
		ret = power_supply_get_property(get_pmic_vbus_chg_psy,
						POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop);
	}
	PE4_LOG(2, "%s vbus:%d\n", "get_pmic_vbus", prop.intval);
	if (ret < 0)
		PE4_LOG(0, "%s: get vbus failed: %d\n", __func__, ret);
	return prop.intval;
}

static bool pe4_hal_bat_psy_ok(struct mtk_pe4 *pe4, const char *who)
{
	if (IS_ERR_OR_NULL(pe4->bat_psy)) {
		pr_notice("%s retry to get pe4->bat_psy\n", who);
		pe4->bat_psy = devm_power_supply_get_by_phandle(&pe4->pdev->dev, "gauge");
	}
	if (IS_ERR_OR_NULL(pe4->bat_psy)) {
		pr_notice("%s Couldn't get bat_psy\n", who);
		return false;
	}
	return true;
}

static int pe4_hal_get_vbat(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (!pe4_hal_bat_psy_ok(pe4, __func__))
		return 3999;
	power_supply_get_property(pe4->bat_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop);
	return prop.intval / 1000;
}

static int pe4_hal_get_ibat(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (!pe4_hal_bat_psy_ok(pe4, __func__))
		return 0;
	power_supply_get_property(pe4->bat_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &prop);
	return prop.intval / 1000;
}

static int pe4_hal_get_uisoc(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (!pe4_hal_bat_psy_ok(pe4, __func__))
		return 50;
	power_supply_get_property(pe4->bat_psy, POWER_SUPPLY_PROP_CAPACITY, &prop);
	PE4_LOG(2, "%s:%d\n", __func__, prop.intval);
	return prop.intval;
}

static int pe4_hal_get_battery_temperature(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	union power_supply_propval prop = {};
	int temp;

	if (!alg)
		return -EINVAL;
	if (!pe4_hal_bat_psy_ok(pe4, __func__)) {
		temp = 27;
	} else {
		power_supply_get_property(pe4->bat_psy, POWER_SUPPLY_PROP_TEMP, &prop);
		temp = prop.intval / 10;
	}
	PE4_LOG(2, "%s:%d\n", __func__, temp);
	return temp;
}

/* returns the ibus in uA */
static int pe4_hal_get_ibus(struct chg_alg_device *alg)
{
	u32 ibus = 0;
	int ret;

	if (!alg)
		return -EINVAL;
	ret = charger_dev_get_ibus(to_hal(alg)->chg1_dev, &ibus);
	if (ret < 0) {
		PE4_LOG(0, "%s: failed, ret = %d\n", "pe4_hal_get_ibus", ret);
		return ret;
	}
	return ibus;
}

static int pe4_hal_set_mivr(struct chg_alg_device *alg, int uV)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal;
	bool en = false;
	int ret;

	if (!alg)
		return -EINVAL;
	hal = to_hal(alg);
	ret = charger_dev_set_mivr(hal->chg1_dev, uV);
	if (ret < 0)
		PE4_LOG(0, "%s: failed, ret = %d\n", __func__, ret);
	if (hal->chg2_dev) {
		charger_dev_is_chip_enabled(hal->chg2_dev, &en);
		if (en) {
			ret = charger_dev_set_mivr(hal->chg2_dev, uV + pe4->slave_mivr_diff);
			if (ret < 0)
				pr_notice("%s: chg2 failed, ret = %d\n", __func__, ret);
		}
	}
	return ret;
}

static void pe4_hal_enable_termination(struct chg_alg_device *alg, int idx, bool en)
{
	struct pe4_hal *hal = to_hal(alg);
	struct charger_device *chg = idx == 1 ? hal->chg2_dev : idx == 0 ? hal->chg1_dev : NULL;

	if (chg)
		charger_dev_enable_termination(chg, en);
	PE4_LOG(2, "%s idx:%d en:%d\n", "pe4_hal_enable_termination", idx, en);
}

static void pe4_hal_set_eoc_current(struct chg_alg_device *alg, int idx, u32 uA)
{
	struct pe4_hal *hal = to_hal(alg);
	struct charger_device *chg = idx == 1 ? hal->chg2_dev : hal->chg1_dev;

	if (chg)
		charger_dev_set_eoc_current(chg, uA);
	PE4_LOG(2, "%s idx:%d %d\n", "pe4_hal_set_eoc_current", idx, uA);
}

static void pe4_hal_vbat_mon_en(struct chg_alg_device *alg, bool en)
{
	int ret = charger_dev_enable_6pin_battery_charging(to_hal(alg)->chg1_dev, en);

	PE4_LOG(0, "%s en:%d ret:%d\n", "pe4_hal_vbat_mon_en", en, ret);
}

static bool pe4_hal_chg2_chip_enabled(struct chg_alg_device *alg)
{
	bool en = false;

	charger_dev_is_chip_enabled(to_hal(alg)->chg2_dev, &en);
	return en;
}

static void pe4_hal_chg2_enable_chip(struct chg_alg_device *alg, bool en)
{
	struct charger_device *chg2 = to_hal(alg)->chg2_dev;

	if (chg2)
		charger_dev_enable_chip(chg2, en);
	PE4_LOG(2, "%s idx:%d en:%d %d\n", "pe4_hal_charger_enable_chip", 1, en, chg2 != NULL);
}

static void pe4_hal_force_disable_powerpath(struct chg_alg_device *alg, int idx, bool disable)
{
	struct power_supply *psy;
	union power_supply_propval prop = {};

	psy = power_supply_get_by_name(idx ? "mtk-slave-charger" : "mtk-master-charger");
	if (IS_ERR_OR_NULL(psy)) {
		PE4_LOG(0, "%s: %d no psy\n", "pe4_hal_force_disable_powerpath", idx);
		return;
	}
	prop.intval = disable;
	power_supply_set_property(psy, POWER_SUPPLY_PROP_CHARGE_CONTROL_LIMIT_MAX, &prop);
	PE4_LOG(2, "%s %d\n", "pe4_hal_force_disable_powerpath", prop.intval);
	power_supply_put(psy);
}

/* ALG_READY(5) / ALG_TA_NOT_SUPPORT(2) / ALG_TA_CHECKING(1) from the PD type */
static int pe4_hal_is_pd_adapter_ready(struct chg_alg_device *alg)
{
	static const int map[] = {
		ALG_TA_NOT_SUPPORT, ALG_TA_NOT_SUPPORT, ALG_READY, ALG_TA_NOT_SUPPORT,
	};
	int type;

	if (!alg) {
		PE4_LOG(0, "%s: alg is null\n", "pe4_hal_is_pd_adapter_ready");
		return -EINVAL;
	}
	type = adapter_dev_get_property(to_hal(alg)->adapter, PE4_ADAPTER_PROP_PD_TYPE);
	PE4_LOG(2, "%s type:%d\n", "pe4_hal_is_pd_adapter_ready", type);
	if (type >= 2 && type < 2 + ARRAY_SIZE(map))
		return map[type - 2];
	return ALG_TA_CHECKING;
}

static void pe4_hal_get_adapter_cap(struct chg_alg_device *alg, struct adapter_power_cap *cap)
{
	if (!alg) {
		PE4_LOG(0, "%s: alg is null\n", "pe4_hal_get_adapter_cap");
		return;
	}
	memset(cap, 0, sizeof(*cap));
	adapter_dev_get_cap(to_hal(alg)->adapter, MTK_PD_APDO, cap);
}

/* ------------------------------------------------------------ protocol */

static void mtk_pe40_reset(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);

	if (pe4->state >= PE4_INIT && pe4->state <= PE4_POSTCC) {
		PE4_LOG(2, "%s %d %d\n", "pe4_hal_set_adapter_cap_end", 5000, 2000);
		adapter_dev_set_cap(to_hal(alg)->adapter, MTK_PD_APDO_END, 5000, 2000);
		pe4_hal_set_mivr(alg, pe4->min_charger_voltage);
		mtk_chg_enable_vbus_ovp(true);
		pe4->cc_poll = 10;
		pe4->state = PE4_HW_READY;
		PE4_LOG(0, "%s: reset\n", __func__);
		pe4_hal_enable_termination(alg, 0, true);
		if (alg->config == DUAL_CHARGERS_IN_SERIES) {
			if (to_hal(alg)->chg2_dev)
				charger_dev_enable(to_hal(alg)->chg2_dev, false);
			pe4_hal_chg2_enable_chip(alg, false);
		}
	}
	pe4_hal_vbat_mon_en(alg, false);

	pe4->ibus_limit_cable = -1;
	pe4->ibus_limit_ta = -1;
	pe4->cur_max_vbus = pe4->max_vbus;
	pe4->cur_max_ibus = pe4->max_ibus;
	pe4->old_cv = 0;
	pe4->stop_6pin_re_en = 0;
	pe4->can_query = false;
	pe4->max_ibus_now = ((100 - pe4->ibus_err) * pe4->max_ibus) / 100;
}

static void mtk_pe40_end(struct chg_alg_device *alg, int which)
{
	mtk_pe40_reset(alg);
	PE4_LOG(0, "%s: %d\n", "mtk_pe40_end", which);
}

/*
 * Pick the PDO / voltage / current for @watt (uW).  *vbus is the preferred
 * voltage in mV (0: choose), *ta_ma gets the PDO current, *ibus the charger
 * input current, *ibus_limit the cable limited current.
 */
static int mtk_pe40_get_setting_by_watt(struct chg_alg_device *alg, int *vbus, int *ta_ma,
					int *ibus, int watt, int *ibus_limit)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct adapter_power_cap *cap = &pe4->cap;
	int code, k = 0, imax = 0, lim = 0, v = 0, ma = 0, i = 0, max_ibus = 0, max_mv = 0;

	PE4_LOG(2, "%s: vbus:%d watt:%d nr:%d\n", __func__, *vbus, watt, cap->nr);
	if (!cap->nr) {
		*vbus = 0;
		*ibus_limit = 0;
		*ibus = 0;
		*ta_ma = 0;
		return 0;
	}

	for (k = 0; k < cap->nr; k++) {
		if (k == ADAPTER_CAP_MAX_NR)
			break;
		imax = min(cap->ma[k], pe4->cur_max_ibus);
		lim = imax;
		if (pe4->icl1 != -1)
			lim = min(imax, pe4->icl1 / 1000);
		if (pe4->ibus_limit_cable != -1)
			lim = min(lim, pe4->ibus_limit_cable / 1000);
		pe4->max_ibus_now = ((100 - pe4->ibus_err) * lim) / 100;
		max_ibus = lim;
		PE4_LOG(0, "%s: idx:%d nr:%d max_mv:%d min_mv:%d ma:%d\n", __func__, k,
			cap->nr, cap->max_mv[k], cap->min_mv[k], cap->ma[k]);

		max_mv = min(cap->max_mv[k], pe4->cur_max_vbus);
		v = *vbus;
		if (v != 0 && v <= max_mv && cap->min_mv[k] <= v) {
			i = v ? watt / v : 0;
			if (i <= max_ibus) {
				*ta_ma = cap->ma[k];
				code = 1;
				goto out;
			}
		}
		if (max_mv >= 5000 && cap->min_mv[k] < 5001 &&
		    watt <= pe4->max_ibus_now * 5000) {
			*ta_ma = cap->ma[k];
			v = 5000;
			i = watt / 5000;
			code = 2;
			goto out;
		}
		if (!cap->pwr_limit[k]) {
			i = pe4->max_ibus_now - 200;
			if (watt <= i * max_mv) {
				*ta_ma = cap->ma[k];
				v = i ? watt / i : 0;
				v = max(cap->min_mv[k], v);
				code = 3;
				goto out;
			}
		} else if (cap->pdp) {
			int w = min(watt, cap->pdp * 1000000);

			watt = w;
			i = pe4->max_ibus_now - 200;
			if (w <= i * max_mv) {
				int vv = i ? w / i : 0;

				ma = cap->ma[k];
				*ta_ma = ma;
				v = max(cap->min_mv[k], min(vv, max_mv));
				code = 4;
				goto out;
			}
		}
		i = pe4->max_ibus_now;
	}
	/* nothing fits: fall back to the last point */
	*ta_ma = cap->ma[k - 1];
	v = max_mv;
	code = 5;
out:
	*vbus = v;
	*ibus_limit = max_ibus;
	*ibus = i;
	PE4_LOG(0, "%s: code:%d idx:%d watt:%d vbus:%d ma:%d ibus_lim:%d ibus:%d max:%d\n",
		__func__, code, k, watt, *vbus, *ta_ma, *ibus_limit, i, pe4->max_ibus_now);
	return code;
}

static int mtk_pe40_pd_1st_request(struct chg_alg_device *alg, int mv, int ma, u32 ibus_limit)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal = to_hal(alg);
	u32 icl = 3000000;
	int min_mv = pe4->min_charger_voltage, ret = 0;

	pe4_hal_set_mivr(alg, pe4->min_charger_voltage);
	charger_dev_get_input_current(hal->chg1_dev, &icl);
	icl /= 1000;
	PE4_LOG(0, "%s: %d %d %d\n", __func__, mv, ma, ibus_limit);
	min_mv /= 1000;
	if (ibus_limit < icl)
		charger_dev_set_input_current(hal->chg1_dev, ibus_limit * 1000);
	PE4_LOG(2, "%s %d %d\n", "pe4_hal_1st_set_adapter_cap", mv, ma);
	adapter_dev_set_cap(hal->adapter, MTK_PD_APDO_START, mv, ma);
	if (icl < ibus_limit)
		charger_dev_set_input_current(hal->chg1_dev, ibus_limit * 1000);

	pe4_hal_set_mivr(alg, max(mv - PE4_CABLE_DROP_MAX, min_mv) * 1000);
	pe4->ibus_limit_ta = ibus_limit * 1000;
	return ret;
}

static int mtk_pe40_pd_request(struct chg_alg_device *alg, int *mv, u32 *ma, u32 ibus_limit)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal = to_hal(alg);
	u32 mivr = 4600000, icl = 3000000;
	int req_mv = *mv, ret, min_mv = pe4->min_charger_voltage;
	u32 req_ma = *ma, lim;
	u32 pdp_w = pe4->cap.pdp * 1000000;

	charger_dev_get_mivr(hal->chg1_dev, &mivr);
	pe4_hal_set_mivr(alg, pe4->min_charger_voltage);
	charger_dev_get_input_current(hal->chg1_dev, &icl);
	icl /= 1000;
	if (ibus_limit < icl)
		charger_dev_set_input_current(hal->chg1_dev, ibus_limit * 1000);

	if (!pe4->cap.pdp || (int)(req_ma * req_mv) <= (int)pdp_w) {
		goto request;
	} else {
		*ma = req_mv ? pdp_w / req_mv : 0;
		if (icl > *ma)
			charger_dev_set_input_current(hal->chg1_dev, *ma * 1000);
	}
request:
	PE4_LOG(2, "%s %d %d\n", "pe4_hal_set_adapter_cap", req_mv, *ma);
	ret = adapter_dev_set_cap(hal->adapter, MTK_PD_APDO, req_mv, *ma);
	PE4_LOG(0, "%s: mv:%d ma:%d->%d ibus_limit:%d pdp:%d ret:%d\n", __func__, req_mv,
		req_ma, *ma, ibus_limit, pe4->cap.pdp, ret);
	if (ret == MTK_ADAPTER_REJECT) {
		PE4_LOG(0, "%s: rejected\n", __func__);
		charger_dev_set_input_current(hal->chg1_dev, ibus_limit * 1000);
		pe4_hal_set_mivr(alg, mivr);
		return ret;
	}

	min_mv /= 1000;
	if (!pe4->cap.pdp || (int)(req_ma * req_mv) <= (int)pdp_w) {
		lim = ibus_limit;
		if (icl < ibus_limit)
			charger_dev_set_input_current(hal->chg1_dev, lim * 1000);
	} else {
		lim = *ma;
		charger_dev_set_input_current(hal->chg1_dev, lim * 1000);
	}
	pe4_hal_set_mivr(alg, max(req_mv - PE4_CABLE_DROP_MAX, min_mv) * 1000);
	pe4->ibus_limit_ta = ibus_limit * 1000;
	return ret;
}

/* total power the TA can deliver, measured at 27W then 15W requests */
static int mtk_pe40_get_init_watt(struct chg_alg_device *alg)
{
	struct pe4_hal *hal = to_hal(alg);
	int vbus = 0, ta_ma = 1000, ibus_out = 0, limit = 0, ibus_a, ibus_b = 0;
	int ret, tries, vbus_a, vbat_a, vbus_b, vbat_b, req_mv;
	u32 ma;

	mtk_pe40_get_setting_by_watt(alg, &vbus, &ta_ma, &ibus_out, 27000000, &limit);
	ma = ibus_out;
	ret = mtk_pe40_pd_request(alg, &vbus, &ma, limit);
	if (ret != 0 && ret != MTK_ADAPTER_REJECT) {
		PE4_LOG(0, "%s: request 27W failed: %d\n", __func__, ret);
		return -1;
	}

	charger_dev_dump_registers(hal->chg1_dev);
	charger_dev_dump_registers(hal->chg2_dev);
	msleep(100);
	charger_dev_dump_registers(hal->chg1_dev);
	charger_dev_dump_registers(hal->chg2_dev);
	msleep(100);
	charger_dev_dump_registers(hal->chg1_dev);
	charger_dev_dump_registers(hal->chg2_dev);
	msleep(100);
	ibus_a = pe4_hal_get_ibus(alg);
	vbus_a = pe4_hal_get_vbus(alg);
	vbat_a = pe4_hal_get_vbat(alg);
	ibus_a /= 1000;
	req_mv = vbus;

	vbus = 0;
	mtk_pe40_get_setting_by_watt(alg, &vbus, &ta_ma, &ibus_out, 15000000, &limit);
	for (tries = 0; tries < 6; tries++) {
		ma = limit;
		ret = mtk_pe40_pd_request(alg, &vbus, &ma, limit);
		if (ret != 0) {
			PE4_LOG(0, "%s: request 15W failed: %d\n", __func__, ret);
			return -1;
		}
		msleep(100);
		ibus_b = pe4_hal_get_ibus(alg) / 1000;
		vbus_b = pe4_hal_get_vbus(alg);
		vbat_b = pe4_hal_get_vbat(alg);
		PE4_LOG(0, "%s: vbus %d %d ibus %d %d vbat %d %d\n", __func__, vbus_a, vbus_b,
			ibus_a, ibus_b, vbat_a, vbat_b);
	}
	return ibus_a * req_mv;
}

static int mtk_pe40_safety_check(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal = to_hal(alg);
	struct adapter_status sta;
	int vbus = pe4_hal_get_vbus(alg), out_mv = 0, out_ma = 0, ret, i, temp;

	if (vbus - pe4->vbus >= 2000) {
		PE4_LOG(0, "%s: vbus %d too high (target %d)\n", __func__, vbus, pe4->vbus);
		return -1;
	}

	if (pe4->can_query) {
		ret = adapter_dev_get_output(hal->adapter, &out_mv, &out_ma);
		if (ret) {
			PE4_LOG(0, "%s: get output failed:%d\n", __func__, ret);
			return -1;
		}
		if (out_mv != -1 && out_mv - vbus > PE4_CABLE_DROP_MAX) {
			PE4_LOG(0, "%s: cable drop %d > %d\n", __func__, out_mv - vbus,
				PE4_CABLE_DROP_MAX);
			return -1;
		}
		if (out_mv != -1 && out_mv >= pe4->vbus * 12 / 10) {
			PE4_LOG(0, "%s: ta output %d too high\n", __func__, out_mv);
			return -1;
		}
	}

	/* up to three reads: an invalid temperature (>= 100) is retried */
	for (i = 0; i < 3; i++) {
		memset(&sta, 0, sizeof(sta));
		sta.temperature = 25;
		ret = adapter_dev_get_status(hal->adapter, &sta);
		if (sta.temperature < 100 || ret == MTK_ADAPTER_NOT_SUPPORT ||
		    ret == MTK_ADAPTER_TIMEOUT)
			break;
		PE4_LOG(0, "%s: ta temperature %d retry %d\n", __func__, sta.temperature, i + 1);
	}
	if (i == 3) {
		PE4_LOG(0, "%s: ta status invalid\n", __func__);
		return -1;
	}
	if (ret == MTK_ADAPTER_TIMEOUT) {
		PE4_LOG(0, "%s: get status timeout\n", __func__);
		return -1;
	}
	if (ret != MTK_ADAPTER_NOT_SUPPORT && (sta.ocp || sta.otp || sta.ovp)) {
		PE4_LOG(0, "%s: ta ocp:%d otp:%d ovp:%d\n", __func__, sta.ocp, sta.otp, sta.ovp);
		return -1;
	}

	temp = pe4_hal_get_battery_temperature(alg);
	if (temp > pe4->high_temp_to_leave || temp < pe4->low_temp_to_leave) {
		PE4_LOG(0, "%s: battery temp %d out of (%d, %d)\n", __func__, temp,
			pe4->high_temp_to_leave, pe4->low_temp_to_leave);
		return 1;
	}
	return 0;
}

static void pe4_chg2_prepare(struct chg_alg_device *alg, struct mtk_pe4 *pe4)
{
	struct pe4_hal *hal = to_hal(alg);
	int i;

	if (!pe4_hal_chg2_chip_enabled(alg)) {
		pe4_hal_chg2_enable_chip(alg, true);
		charger_dev_enable(hal->chg2_dev, true);
		charger_dev_set_charging_current(hal->chg2_dev, pe4->dcs_chg2_charger_current);
		charger_dev_set_input_current(hal->chg2_dev, pe4->dcs_chg2_charger_current);
	}
	for (i = 2; i <= 4; i++) {
		PE4_LOG(2, "%s idx:%d en:1 %d\n", "pe4_hal_charger_enable_chip", i,
			hal->chg2_dev != NULL);
		charger_dev_set_charging_current(hal->chg2_dev, pe4->dcs_chg2_charger_current);
		if (i < 4)
			charger_dev_set_input_current(hal->chg2_dev, pe4->dcs_chg2_charger_current);
	}
	charger_dev_set_input_current(hal->chg2_dev, pe4->dcs_chg2_charger_current);
}

static int mtk_pe40_init_state(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal = to_hal(alg);
	int vbus = 0, ta_ma = 1000, ibus_out = 0, limit = 0, ret, watt, tries;
	int out_a_mv = 0, out_a_ma = 0, out_b_mv = 0, out_b_ma = 0, out_mv = 0, out_ma = 0;
	int vbus_a = 0, vbus_b = 0, vbat_a = 0, vbat_b = 0, ibus_a = 0, ibus_b = 0;
	int d1, d2, d3, dma, cable_limit = 5000000;
	u32 ma;

	PE4_LOG(0, "%s: start\n", __func__);
	pe4_hal_enable_termination(alg, 0, false);
	mtk_chg_enable_vbus_ovp(false);
	pe4_hal_get_adapter_cap(alg, &pe4->cap);

	/* first request: 5V */
	mtk_pe40_get_setting_by_watt(alg, &vbus, &ta_ma, &ibus_out, 5000000, &limit);
	ret = mtk_pe40_pd_1st_request(alg, vbus, ibus_out, ibus_out);
	if (ret) {
		PE4_LOG(0, "%s: 1st request failed:%d\n", __func__, ret);
		mtk_pe40_end(alg, 0);
		return 0;
	}

	pe4_hal_force_disable_powerpath(alg, 0, true);
	if (alg->config == DUAL_CHARGERS_IN_SERIES && hal->chg2_dev &&
	    pe4_hal_chg2_chip_enabled(alg)) {
		charger_dev_enable(hal->chg2_dev, false);
		pe4_hal_chg2_enable_chip(alg, false);
	}
	msleep(500);

	ret = adapter_dev_get_output(hal->adapter, &out_mv, &out_ma);
	pe4->can_query = true;
	if (ret == MTK_ADAPTER_NOT_SUPPORT || (ret == 0 && (out_mv == -1 || out_ma == -1)))
		pe4->can_query = false;
	else if (ret != 0)
		goto output_fail;
	PE4_LOG(0, "%s: can_query:%d\n", __func__, pe4->can_query);

	vbus_a = pe4_hal_get_vbus(alg);
	pe4->vbus_pmic = vbus_a;
	pe4->ta_vbus = out_mv;
	pe4->cable_drop = out_mv - vbus_a;
	PE4_LOG(0, "%s: vbus:%d ta:%d drop:%d ma:%d\n", __func__, vbus_a, out_mv,
		out_mv - vbus_a, out_ma);

	pe4_hal_force_disable_powerpath(alg, 0, false);

	if (alg->config == DUAL_CHARGERS_IN_SERIES) {
		charger_dev_set_charging_current(hal->chg1_dev, pe4->dcs_chg2_charger_current);
		charger_dev_set_input_current(hal->chg1_dev, pe4->dcs_input_current);
		if (hal->chg2_dev && hal->chg1_dev)
			pe4_chg2_prepare(alg, pe4);
	} else if (alg->config == SINGLE_CHARGER) {
		charger_dev_set_charging_current(hal->chg1_dev, pe4->sc_charger_current);
		charger_dev_set_input_current(hal->chg1_dev, pe4->sc_input_current);
	}
	charger_dev_dump_registers(hal->chg1_dev);
	charger_dev_dump_registers(hal->chg2_dev);
	msleep(100);

	if (out_ma >= 101) {
		PE4_LOG(0, "%s: ta output current %d too high\n", __func__, out_ma);
		goto fail;
	}

	if (pe4->can_query) {
		/* measure the cable: two requests at different power */
		vbus = 0;
		mtk_pe40_get_setting_by_watt(alg, &vbus, &ta_ma, &ibus_out, 5000000, &limit);
		ma = ibus_out;
		ret = mtk_pe40_pd_request(alg, &vbus, &ma, ibus_out);
		if (ret) {
			PE4_LOG(0, "%s: request 5W failed:%d\n", __func__, ret);
			goto fail;
		}
		for (tries = 3; tries >= 0; tries--) {
			msleep(250);
			vbus_a = pe4_hal_get_vbus(alg);
			vbat_a = pe4_hal_get_vbat(alg);
			ret = pe4_hal_get_ibus(alg);
			ibus_a = ret / 1000;
			if (adapter_dev_get_output(hal->adapter, &out_a_mv, &out_a_ma)) {
				PE4_LOG(0, "%s: get output failed\n", __func__);
				goto fail;
			}
			PE4_LOG(0, "%s: vbus:%d ibus:%d vbat:%d ta:%d,%d req:%d,%d\n", __func__,
				vbus_a, ibus_a, vbat_a, out_a_mv, out_a_ma, vbus, ma);
			if (abs(out_a_ma - ibus_out) < 200)
				break;
		}

		vbus = 0;
		mtk_pe40_get_setting_by_watt(alg, &vbus, &ta_ma, &ibus_out, 7500000, &limit);
		ma = ibus_out;
		ret = mtk_pe40_pd_request(alg, &vbus, &ma, ibus_out);
		if (ret) {
			PE4_LOG(0, "%s: request 7.5W failed:%d\n", __func__, ret);
			goto fail;
		}
		for (tries = 3; tries >= 0; tries--) {
			msleep(250);
			vbus_b = pe4_hal_get_vbus(alg);
			vbat_b = pe4_hal_get_vbat(alg);
			ret = pe4_hal_get_ibus(alg);
			ibus_b = ret / 1000;
			if (adapter_dev_get_output(hal->adapter, &out_b_mv, &out_b_ma))
				goto fail;
			PE4_LOG(0, "%s: vbus:%d ibus:%d vbat:%d ta:%d,%d req:%d,%d\n", __func__,
				vbus_b, ibus_b, vbat_b, out_b_mv, out_b_ma, vbus, ma);
			if (abs(out_b_ma - ibus_out) < 200)
				break;
		}
		PE4_LOG(0, "%s: vbus %d %d ta %d %d ibus %d %d ta_ma %d %d vbat %d %d\n", __func__,
			vbus_a, vbus_b, out_a_mv, out_b_mv, ibus_a, ibus_b, out_a_ma, out_b_ma,
			vbat_a, vbat_b);

		dma = abs(out_b_ma - out_a_ma);
		d1 = abs((vbat_a - vbat_b) + (vbus_b - vbus_a));
		pe4->r_sw = dma ? d1 * 1000 / dma : 0;

		d2 = abs((out_b_mv - (vbus_b - vbus_a)) - out_a_mv);
		pe4->r_cable = dma ? d2 * 1000 / dma : 0;

		d3 = abs((out_b_mv - vbus_b) - pe4->cable_drop);
		pe4->r_cable_3 = abs(out_b_ma) ? d3 * 1000 / abs(out_b_ma) : 0;

		d1 = abs((out_a_mv - vbus_a) - pe4->cable_drop);
		pe4->r_cable_2 = abs(out_a_ma) ? d1 * 1000 / abs(out_a_ma) : 0;

		if ((u32)pe4->r_cable_2 >= (u32)pe4->r_cable_3a_lower) {
			if ((u32)pe4->r_cable_2 < (u32)pe4->r_cable_2a_lower)
				cable_limit = 3000000;
			else if ((u32)pe4->r_cable_2 < (u32)pe4->r_cable_1a_lower)
				cable_limit = 2000000;
			else
				cable_limit = 1000000;
		}
		pe4->ibus_limit_cable = cable_limit;
		PE4_LOG(0, "%s: cable resistance done\n", __func__);
	} else {
		PE4_LOG(0, "%s: ta can not be queried\n", __func__);
	}

	watt = mtk_pe40_get_init_watt(alg);
	vbus = 0;
	mtk_pe40_get_setting_by_watt(alg, &vbus, &ta_ma, &ibus_out, watt, &limit);
	pe4->vbus = (vbus / 10) * 10;
	ma = ta_ma;
	ret = mtk_pe40_pd_request(alg, &pe4->vbus, &ma, limit);
	if (ret == 0 || ret == MTK_ADAPTER_REJECT) {
		pe4->vbus = vbus;
		pe4->watt = watt;
		pe4->ibus = vbus ? watt / vbus : 0;
		pe4->state = PE4_RUN;
		pe4->cc_poll = 10;
		return 0;
	}
	PE4_LOG(0, "%s: request init watt failed:%d\n", __func__, ret);
	goto fail;

output_fail:
	PE4_LOG(0, "%s: get ta output failed:%d\n", __func__, ret);
	pe4_hal_force_disable_powerpath(alg, 0, false);
fail:
	mtk_pe40_reset(alg);
	PE4_LOG(0, "%s: %d\n", "mtk_pe40_end", 2);
	return 0;
}

static int mtk_pe40_cc_state(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal = to_hal(alg);
	bool mivr1_state = false, mivr2_state = false, chg2_en = false, chg2_chip = false;
	u32 mivr1 = 0, mivr2 = 0, ibus_ua = 0;
	int vbat, ibat, ibus, vbus, lim, lim2, watt = 0, old_vbus, code;
	int ta_ma = 0, ibus_out = 0, ibus_limit = 0, delta, ret;
	u32 ma;

	vbat = pe4_hal_get_vbat(alg);
	ibat = pe4_hal_get_ibat(alg);
	if (charger_dev_get_ibus(hal->chg1_dev, &ibus_ua) < 0)
		PE4_LOG(0, "%s: failed, ret = %d\n", "pe4_hal_get_ibus", -1);
	ibus = ibus_ua / 1000;
	charger_dev_get_mivr_state(hal->chg1_dev, &mivr1_state);
	charger_dev_get_mivr(hal->chg1_dev, &mivr1);
	if (alg->config == DUAL_CHARGERS_IN_SERIES) {
		chg2_chip = pe4_hal_chg2_chip_enabled(alg);
		if (hal->chg2_dev)
			charger_dev_is_enabled(hal->chg2_dev, &chg2_en);
		if (chg2_chip) {
			charger_dev_get_mivr_state(hal->chg2_dev, &mivr2_state);
			charger_dev_get_mivr(hal->chg2_dev, &mivr2);
		}
	}

	vbus = pe4_hal_get_vbus(alg);
	lim2 = ((100 - pe4->ibus_err) * (pe4->max_ibus / 1000)) / 100;
	lim = min(pe4->max_ibus_now, lim2);
	PE4_LOG(0, "%s: vbus:%d ibus:%d ibat:%d lim:%d vbat:%d mivr:%d,%d\n", __func__, vbus,
		ibus, ibat, lim, vbat, mivr1_state, mivr2_state);

	old_vbus = pe4->vbus;
	if (mivr1_state) {
		if (vbus < mivr1 / 1000 - 500)
			goto end1;
		goto chk2;
	} else if (mivr2_state) {
chk2:
		if (mivr2_state && vbus < mivr2 / 1000 - 500)
			goto end1;
		pe4->vbus += 50;
		watt = (old_vbus + 100) * lim2;
	} else if (lim - 100 <= ibus || ibus <= lim - 200) {
		if (ibus < lim - 100) {
			if (!chg2_en || mivr2 >= 5000000 ||
			    mivr2 / 1000 + 100 <= vbus - 50) {
				watt = pe4->ibus * old_vbus - 500000;
				pe4->vbus -= 50;
			} else {
				watt = ibus * old_vbus;
			}
		} else {
			pe4->vbus += 50;
			watt = ibus * (old_vbus + 100);
		}
	} else {
		pe4->cc_poll = 10;
		goto safety;
	}

	code = mtk_pe40_get_setting_by_watt(alg, &pe4->vbus, &ta_ma, &ibus_out, watt, &ibus_limit);
	if (code != 4 && lim - 100 <= ibus)
		pe4->cc_poll = 3;
	if (pe4->vbus < 5001)
		pe4->vbus = 5000;
	delta = abs(pe4->vbus - old_vbus);
	ma = ibus_out;
	if (delta >= 50) {
		ret = mtk_pe40_pd_request(alg, &pe4->vbus, &ma, ibus_limit);
		if (ret != 0 && ret != MTK_ADAPTER_REJECT) {
			PE4_LOG(0, "%s: request failed:%d\n", __func__, ret);
			goto end2;
		}
	}
	msleep(100);
	pe4_hal_get_vbat(alg);
	pe4_hal_get_ibat(alg);
	pe4_hal_get_ibus(alg);
	pe4->vbat = pe4_hal_get_vbat(alg);
	ibus = pe4_hal_get_ibus(alg) / 1000;
	pe4->ibus = ibus;
	pe4->watt = pe4->vbus * ibus;

safety:
	ret = mtk_pe40_safety_check(alg);
	if (ret == 1) {
		mtk_pe40_end(alg, 0);
		return 0;
	}
	if (ret == -1) {
		PE4_LOG(0, "%s: safety check failed\n", __func__);
		goto end2;
	}
	if (pe4_hal_get_uisoc(alg) >= 81 && pe4->vbus * ibus <= 5000000)
		goto end1;
	return 0;

end1:
	mtk_pe40_end(alg, 1);
	return 0;
end2:
	mtk_pe40_end(alg, 2);
	return 0;
}

/* ------------------------------------------------------------ alg ops */

static int _pe4_get_status(struct chg_alg_device *alg, enum chg_alg_props s, int *value)
{
	pr_notice("%s\n", "_pe4_get_status");
	if (s == ALG_MAX_VBUS)
		*value = 10000;
	else
		pr_notice("%s does not support prop:%d\n", "_pe4_get_status", s);
	return 0;
}

static int _pe4_set_setting(struct chg_alg_device *alg, struct chg_limit_setting *setting)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);

	PE4_LOG(2, "%s cv:%d icl:%d,%d cc:%d,%d 6pin:%d\n", __func__, setting->cv,
		setting->input_current_limit1, setting->input_current_limit2,
		setting->charging_current_limit1, setting->charging_current_limit2,
		setting->vbat_mon_en);
	mutex_lock(&pe4->access_lock);
	__pm_stay_awake(pe4->suspend_lock);
	pe4->cv = setting->cv;
	pe4->vbat_mon_en = setting->vbat_mon_en;
	pe4->icl1 = setting->input_current_limit1;
	pe4->icl2 = setting->input_current_limit2;
	pe4->cc1 = setting->charging_current_limit1;
	pe4->cc2 = setting->charging_current_limit2;
	__pm_relax(pe4->suspend_lock);
	mutex_unlock(&pe4->access_lock);
	return 0;
}

static int _pe4_set_prop(struct chg_alg_device *alg, enum chg_alg_props s, int value)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);

	pr_notice("%s %d %d\n", "_pe4_set_prop", s, value);
	if (s == ALG_LOG_LEVEL)
		pe4_dbg_level = value;
	else if (s == ALG_REF_VBAT)
		pe4->ref_vbat = value;
	return 0;
}

static int _pe4_init_algo(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct mtk_charger *info;
	struct pe4_hal *hal;
	int cnt;

	PE4_LOG(2, "%s\n", __func__);
	mutex_lock(&pe4->access_lock);
	if (pe4_hal_init_hardware(alg) == 0) {
		pe4->state = PE4_HW_READY;
	} else {
		pe4->state = PE4_HW_FAIL;
		PE4_LOG(0, "%s: init hw fail\n", __func__);
	}
	mtk_pe40_reset(alg);

	if (alg->config == DUAL_CHARGERS_IN_SERIES) {
		hal = to_hal(alg);
		cnt = hal->chg2_dev ? (hal->chg1_dev ? 2 : 1) : (hal->chg1_dev ? 1 : 0);
		alg->config = cnt == 2 ? DUAL_CHARGERS_IN_SERIES : SINGLE_CHARGER;
	} else {
		if (alg->config == 2)
			PE4_LOG(0, "%s: dvchg is not supported\n", __func__);
		alg->config = SINGLE_CHARGER;
	}

	info = get_mtk_charger();
	if (!info) {
		PE4_LOG(0, "%s info is NULL\n", "pe4_hal_get_log_level");
		pr_notice("%s: log_level=%d\n", __func__, -1);
	} else {
		pr_notice("%s: log_level=%d\n", __func__, info->log_level);
		if (info->log_level > 0)
			pe4_dbg_level = info->log_level;
	}
	mutex_unlock(&pe4->access_lock);
	return 0;
}

/* is the battery in the window where PE4.0 is allowed */
static bool pe4_conditions_ok(struct mtk_pe4 *pe4, int uisoc, int temp)
{
	return pe4->icl1 == -1 && pe4->cc1 == -1 && pe4->icl2 == -1 && pe4->cc2 == -1 &&
	       (uisoc != -1 || pe4->ref_vbat <= pe4->vbat_threshold) &&
	       uisoc <= pe4->stop_battery_soc &&
	       temp <= pe4->high_temp_to_enter && pe4->low_temp_to_enter <= temp;
}

static int _pe4_is_algo_ready(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	int state, ret, uisoc, temp;

	mutex_lock(&pe4->access_lock);
	__pm_stay_awake(pe4->suspend_lock);
	state = pe4->state;
	switch (state) {
	case PE4_HW_READY:
	case PE4_INIT:
		pe4_hal_get_uisoc(alg);
		ret = pe4_hal_is_pd_adapter_ready(alg);
		if (ret == ALG_TA_NOT_SUPPORT) {
			pe4->state = PE4_TA_NOT_SUPPORT;
		} else if (ret == ALG_READY) {
			uisoc = pe4_hal_get_uisoc(alg);
			temp = pe4_hal_get_battery_temperature(alg);
			PE4_LOG(0, "%s: icl:%d cc:%d soc:%d stop:%d temp:%d (%d, %d) ref:%d\n",
				__func__, pe4->icl1, pe4->cc1, uisoc, pe4->stop_battery_soc, temp,
				pe4->high_temp_to_enter, pe4->low_temp_to_enter, pe4->ref_vbat);
			ret = pe4_conditions_ok(pe4, uisoc, temp) ? ALG_READY : ALG_NOT_READY;
		}
		break;
	case PE4_TA_NOT_SUPPORT:
		ret = ALG_TA_NOT_SUPPORT;
		break;
	case PE4_RUN:
	case PE4_TUNING:
	case PE4_POSTCC:
		ret = ALG_RUNNING;
		break;
	default:
		ret = ALG_INIT_FAIL;
		break;
	}
	PE4_LOG(2, "%s state:%s->%s ret:%d\n", __func__, pe4_state_to_str(state),
		pe4_state_to_str(pe4->state), ret);
	__pm_relax(pe4->suspend_lock);
	mutex_unlock(&pe4->access_lock);
	return ret;
}

/* set the charger(s) according to the limits, then run the cc state */
static void pe4_apply(struct chg_alg_device *alg, struct mtk_pe4 *pe4)
{
	struct pe4_hal *hal = to_hal(alg);
	u32 min_icl = -1, min_cc = -1;
	int lim, lim2;
	bool chip_en;

	if (alg->config == DUAL_CHARGERS_IN_SERIES) {
		if (!pe4->icl1 || !pe4->cc1 || !pe4->cc2) {
			pr_notice("%s: limit is zero\n", "pe4_dcs_set_charger");
			goto cc;
		}
		mutex_lock(&pe4->data_lock);
		lim = pe4->dcs_input_current;
		if (pe4->ibus_limit_cable != -1)
			lim = min(lim, pe4->ibus_limit_cable);
		if (pe4->ibus_limit_ta != -1)
			lim = min(lim, pe4->ibus_limit_ta);
		if (pe4->icl1 == -1 || lim <= pe4->icl1) {
			pe4->chg1_icl = lim;
		} else {
			pe4->chg1_icl = pe4->icl1;
			charger_dev_get_min_input_current(hal->chg1_dev, &min_icl);
			PE4_LOG(2, "%s idx:%d %d\n", "pe4_hal_get_min_input_current", 0, min_icl);
			if (pe4->icl1 < (int)min_icl)
				pe4->chg1_icl = 0;
		}
		lim = pe4->dcs_chg1_charger_current;
		if (pe4->cc1 == -1 || lim <= pe4->cc1) {
			pe4->chg1_cc = lim;
		} else {
			pe4->chg1_cc = pe4->cc1;
			charger_dev_get_min_charging_current(hal->chg1_dev, &min_cc);
			if (pe4->cc1 < (int)min_cc)
				pe4->chg1_cc = 0;
		}
		if (pe4->state == PE4_RUN)
			pe4->chg2_cc = pe4->dcs_chg2_charger_current;
		if (pe4->cc2 != -1 && pe4->cc2 < pe4->chg2_cc) {
			pe4->chg2_cc = pe4->cc2;
			charger_dev_get_min_charging_current(hal->chg2_dev, &min_cc);
			PE4_LOG(2, "%s idx:%d %d\n", "pe4_hal_get_min_charging_current", 1, min_cc);
			if (pe4->cc2 < (int)min_cc)
				pe4->chg2_cc = 0;
		}
		mutex_unlock(&pe4->data_lock);

		if (!pe4->chg1_icl || !pe4->chg1_cc || !pe4->chg2_cc) {
			PE4_LOG(0, "%s: zero limit icl:%d cc1:%d cc2:%d\n", __func__, pe4->chg1_icl,
				pe4->chg1_cc, pe4->chg2_cc);
			if (hal->chg2_dev)
				charger_dev_enable(hal->chg2_dev, false);
			pe4_hal_chg2_enable_chip(alg, false);
			goto cc;
		}

		chip_en = pe4_hal_chg2_chip_enabled(alg);
		PE4_LOG(0, "%s: chg2 en:%d state:%d\n", __func__, chip_en, pe4->state);
		switch (pe4->state) {
		case PE4_POSTCC:
			pe4_hal_set_eoc_current(alg, 0, 150000);
			if (charger_dev_reset_eoc_state(hal->chg1_dev))
				PE4_LOG(0, "%s: failed\n", "pe4_hal_reset_eoc_state");
			pe4_hal_enable_termination(alg, 0, true);
			break;
		case PE4_TUNING:
			if (!chip_en)
				pe4_hal_chg2_enable_chip(alg, true);
			charger_dev_enable(hal->chg2_dev, true);
			pe4_hal_set_eoc_current(alg, 0, pe4->dual_polling_ieoc);
			pe4_hal_enable_termination(alg, 0, false);
			charger_dev_safety_check(hal->chg1_dev, pe4->dual_polling_ieoc);
			break;
		case PE4_RUN:
			if (!chip_en)
				pe4_hal_chg2_enable_chip(alg, true);
			charger_dev_enable(hal->chg2_dev, true);
			charger_dev_set_constant_voltage(hal->chg2_dev, pe4->cv + 200000);
			charger_dev_set_input_current(hal->chg2_dev, pe4->chg2_cc);
			charger_dev_set_charging_current(hal->chg2_dev, pe4->chg2_cc);
			pe4_hal_set_eoc_current(alg, 0, pe4->dual_polling_ieoc);
			pe4_hal_enable_termination(alg, 0, false);
			charger_dev_safety_check(hal->chg1_dev, pe4->dual_polling_ieoc);
			break;
		default:
			PE4_LOG(0, "%s: wrong state\n", "pe4_dcs_set_charger");
			goto cc;
		}
		charger_dev_set_charging_current(hal->chg1_dev, pe4->chg1_cc);
		charger_dev_set_input_current(hal->chg1_dev, pe4->chg1_icl);
		charger_dev_set_constant_voltage(hal->chg1_dev, pe4->cv);
		PE4_LOG(2, "%s: cfg:%d state:%d cv:%d icl:%d cc1:%d cc2:%d\n", "pe4_dcs_set_charger",
			alg->config, pe4->state, pe4->cv, pe4->chg1_icl, pe4->chg1_cc, pe4->chg2_cc);
	} else {
		if (!pe4->icl1 || !pe4->cc1) {
			PE4_LOG(0, "%s: limit is zero\n", "pe4_sc_set_charger");
			goto cc;
		}
		mutex_lock(&pe4->data_lock);
		lim = pe4->sc_charger_current;
		if (pe4->cc1 == -1) {
			pe4->chg1_cc = lim;
		} else {
			if (pe4->cc1 < lim)
				pe4->chg1_cc = pe4->cc1;
			charger_dev_get_min_charging_current(hal->chg1_dev, &min_cc);
			PE4_LOG(2, "%s idx:%d %d\n", "pe4_hal_get_min_charging_current", 0, min_cc);
			if (pe4->cc1 < (int)min_cc)
				pe4->chg1_cc = 0;
		}
		lim = pe4->sc_input_current;
		if (pe4->ibus_limit_cable != -1)
			lim = min(lim, pe4->ibus_limit_cable);
		if (pe4->ibus_limit_ta != -1)
			lim = min(lim, pe4->ibus_limit_ta);
		lim2 = pe4->icl1;
		if (lim2 == -1 || lim <= lim2) {
			pe4->chg1_icl = lim;
		} else {
			pe4->chg1_icl = lim2;
			charger_dev_get_min_input_current(hal->chg1_dev, &min_icl);
			PE4_LOG(2, "%s idx:%d %d\n", "pe4_hal_get_min_input_current", 0, min_icl);
			if (pe4->icl1 < (int)min_icl)
				pe4->chg1_icl = 0;
		}
		mutex_unlock(&pe4->data_lock);

		if (!pe4->chg1_icl || !pe4->chg1_cc) {
			PE4_LOG(0, "%s: zero limit icl:%d cc:%d\n", __func__, pe4->chg1_icl,
				pe4->chg1_cc);
			goto cc;
		}
		charger_dev_set_charging_current(hal->chg1_dev, pe4->chg1_cc);
		charger_dev_set_input_current(hal->chg1_dev, pe4->chg1_icl);

		if (!pe4->old_cv || pe4->old_cv != pe4->cv || !pe4->vbat_mon_en) {
			pe4_hal_vbat_mon_en(alg, false);
			charger_dev_set_constant_voltage(hal->chg1_dev, pe4->cv);
			if (pe4->vbat_mon_en && pe4->stop_6pin_re_en != 1)
				pe4_hal_vbat_mon_en(alg, true);
			PE4_LOG(2, "%s: old_cv:%d cv:%d 6pin:%d\n", "pe4_sc_set_charger", pe4->old_cv,
				pe4->cv, pe4->vbat_mon_en);
			pe4->old_cv = pe4->cv;
		} else if (pe4->stop_6pin_re_en != 1) {
			pe4->stop_6pin_re_en = 1;
			pe4_hal_vbat_mon_en(alg, true);
		}
		PE4_LOG(2, "%s: cfg:%d state:%d cv:%d icl:%d cc:%d 6pin:%d,%d\n", "pe4_sc_set_charger",
			alg->config, pe4->state, pe4->cv, pe4->chg1_icl, pe4->chg1_cc,
			pe4->vbat_mon_en, pe4->stop_6pin_re_en);
	}
cc:
	mtk_pe40_cc_state(alg);
}

static int _pe4_start_algo(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal = to_hal(alg);
	int ret = 0, loop = 0, uisoc, temp;

	mutex_lock(&pe4->access_lock);
	__pm_stay_awake(pe4->suspend_lock);

	for (;;) {
		PE4_LOG(1, "%s state:%d %s %d\n", __func__, pe4->state,
			pe4_state_to_str(pe4->state), loop);
		if (pe4->state != PE4_INIT)
			break;
		charger_dev_set_charging_current(hal->chg1_dev, pe4->chg1_cc);
		mtk_pe40_init_state(alg);
		loop = 1;
	}

	switch (pe4->state) {
	case PE4_HW_READY:
		pe4_hal_get_uisoc(alg);
		ret = pe4_hal_is_pd_adapter_ready(alg);
		if (ret == ALG_READY) {
			uisoc = pe4_hal_get_uisoc(alg);
			temp = pe4_hal_get_battery_temperature(alg);
			if (pe4_conditions_ok(pe4, uisoc, temp)) {
				pe4->state = PE4_INIT;
				loop = 1;
				ret = ALG_READY;
				/* go through INIT right away */
				charger_dev_set_charging_current(hal->chg1_dev, pe4->chg1_cc);
				mtk_pe40_init_state(alg);
				if (pe4->state == PE4_RUN || pe4->state == PE4_TUNING ||
				    pe4->state == PE4_POSTCC)
					pe4_apply(alg, pe4);
				break;
			}
			PE4_LOG(1, "%s: not ok icl:%d cc:%d soc:%d stop:%d temp:%d,%d ref:%d\n",
				__func__, pe4->icl1, pe4->cc1, uisoc, pe4->stop_battery_soc,
				pe4->high_temp_to_enter, pe4->low_temp_to_enter, pe4->ref_vbat);
			ret = ALG_NOT_READY;
		} else if (ret == ALG_TA_NOT_SUPPORT) {
			pe4->state = PE4_TA_NOT_SUPPORT;
		}
		break;
	case PE4_TA_NOT_SUPPORT:
		ret = ALG_TA_NOT_SUPPORT;
		break;
	case PE4_RUN:
	case PE4_TUNING:
	case PE4_POSTCC:
		charger_dev_set_charging_current(hal->chg1_dev, pe4->chg1_cc);
		pe4_apply(alg, pe4);
		break;
	default:
		PE4_LOG(0, "%s: unknown state\n", __func__);
		ret = 0;
		break;
	}

	__pm_relax(pe4->suspend_lock);
	mutex_unlock(&pe4->access_lock);
	return ret;
}

static bool _pe4_is_algo_running(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);

	PE4_LOG(2, "%s\n", __func__);
	return pe4->state >= PE4_INIT && pe4->state <= PE4_POSTCC;
}

static int _pe4_stop_algo(struct chg_alg_device *alg)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);

	PE4_LOG(2, "%s state:%d\n", __func__, pe4->state);
	if (pe4->state >= PE4_INIT && pe4->state <= PE4_POSTCC)
		mtk_pe40_end(alg, 0);
	return 0;
}

static int _pe4_notifier_call(struct chg_alg_device *alg, struct chg_alg_notify *notify)
{
	struct mtk_pe4 *pe4 = to_pe4(alg);
	struct pe4_hal *hal = to_hal(alg);
	bool chg2_en = false, chg2_chip;
	u32 cc = 0, min_cc = 0;

	PE4_LOG(0, "%s evt:%d state:%s\n", __func__, notify->evt, pe4_state_to_str(pe4->state));
	switch (notify->evt) {
	case EVT_BATPRO_DONE:
		pe4->vbat_mon_en = 0;
		return 0;
	case EVT_FULL:
		pe4->stop_6pin_re_en = 1;
		if (pe4->state < PE4_RUN || pe4->state > PE4_POSTCC)
			return 0;
		if (alg->config == DUAL_CHARGERS_IN_SERIES) {
			charger_dev_is_enabled(hal->chg2_dev, &chg2_en);
			chg2_chip = pe4_hal_chg2_chip_enabled(alg);
			if (chg2_en && chg2_chip) {
				charger_dev_get_charging_current(hal->chg2_dev, &cc);
				charger_dev_get_min_charging_current(hal->chg2_dev, &min_cc);
				PE4_LOG(0, "%s: chg2 cc:%d min:%d state:%d\n", __func__, cc, min_cc,
					pe4->state);
				if ((int)min_cc < (int)cc - 500000) {
					pe4->state = PE4_TUNING;
					mutex_lock(&pe4->data_lock);
					if (pe4->chg2_cc >= 500000)
						pe4->chg2_cc = cc - 500000;
					charger_dev_set_charging_current(hal->chg2_dev, pe4->chg2_cc);
					mutex_unlock(&pe4->data_lock);
				} else {
					pe4->state = PE4_POSTCC;
					charger_dev_enable(hal->chg2_dev, false);
					pe4_hal_set_eoc_current(alg, 0, 150000);
					if (charger_dev_reset_eoc_state(hal->chg1_dev))
						PE4_LOG(0, "%s: failed\n", "pe4_hal_reset_eoc_state");
					pe4_hal_enable_termination(alg, 0, true);
				}
				return 1;
			}
			pe4->state = PE4_HW_READY;
			PE4_LOG(0, "%s: chg2 en:%d chip:%d\n", "pe4_full_evt", chg2_en, chg2_chip);
			return !alg->is_polling_mode;
		}
		if (pe4->state == PE4_RUN) {
			PE4_LOG(0, "%s: single charger full\n", "pe4_full_evt");
			pe4->state = PE4_HW_READY;
		}
		return 0;
	case EVT_PLUG_OUT:
		pe4->stop_6pin_re_en = 0;
		if (pe4->state >= PE4_INIT && pe4->state <= PE4_POSTCC) {
			mtk_pe40_end(alg, 3);
			return 0;
		}
		if (pe4->state == PE4_TA_NOT_SUPPORT)
			pe4->state = PE4_HW_READY;
		return 0;
	default:
		return -EINVAL;
	}
}

static struct chg_alg_ops pe4_alg_ops = {
	.init_algo = _pe4_init_algo,
	.is_algo_ready = _pe4_is_algo_ready,
	.start_algo = _pe4_start_algo,
	.is_algo_running = _pe4_is_algo_running,
	.stop_algo = _pe4_stop_algo,
	.notifier_call = _pe4_notifier_call,
	.get_prop = _pe4_get_status,
	.set_prop = _pe4_set_prop,
	.set_current_limit = _pe4_set_setting,
};

/* ------------------------------------------------------------- driver */

static void pe4_read_u32(struct device_node *np, const char *name, int *val, int def)
{
	u32 v;

	if (of_property_read_u32(np, name, &v) < 0) {
		PE4_LOG(0, "use default %s:%d\n", name, def);
		*val = def;
	} else {
		*val = v;
	}
}

static int mtk_pe4_probe(struct platform_device *pdev)
{
	struct mtk_pe4 *pe4;
	struct device_node *np = pdev->dev.of_node;

	pr_notice("%s: starts\n", "mtk_pe4_probe");
	pe4 = devm_kzalloc(&pdev->dev, sizeof(*pe4), GFP_KERNEL);
	if (!pe4)
		return -ENOMEM;
	platform_set_drvdata(pdev, pe4);
	pe4->pdev = pdev;
	mutex_init(&pe4->access_lock);
	mutex_init(&pe4->data_lock);
	pe4->suspend_lock = wakeup_source_register(NULL, "PE4.0 suspend wakelock");

	pe4_read_u32(np, "pe40_max_vbus", &pe4->max_vbus, PE4_MAX_VBUS);
	pe4_read_u32(np, "pe40_max_ibus", &pe4->max_ibus, PE4_MAX_IBUS);
	pe4_read_u32(np, "min_charger_voltage", &pe4->min_charger_voltage,
		     PE4_MIN_CHARGER_VOLTAGE);
	pe4_read_u32(np, "pe40_stop_battery_soc", &pe4->stop_battery_soc, PE4_STOP_BATTERY_SOC);
	pe4_read_u32(np, "high_temp_to_leave_pe40", &pe4->high_temp_to_leave,
		     PE4_HIGH_TEMP_TO_LEAVE);
	pe4_read_u32(np, "high_temp_to_enter_pe40", &pe4->high_temp_to_enter,
		     PE4_HIGH_TEMP_TO_ENTER);
	pe4_read_u32(np, "low_temp_to_leave_pe40", &pe4->low_temp_to_leave,
		     PE4_LOW_TEMP_TO_LEAVE);
	pe4_read_u32(np, "low_temp_to_enter_pe40", &pe4->low_temp_to_enter,
		     PE4_LOW_TEMP_TO_ENTER);
	pe4_read_u32(np, "ibus_err", &pe4->ibus_err, PE4_IBUS_ERR);
	pe4_read_u32(np, "pe40_r_cable_1a_lower", &pe4->r_cable_1a_lower, PE4_R_CABLE_1A_LOWER);
	pe4_read_u32(np, "pe40_r_cable_2a_lower", &pe4->r_cable_2a_lower, PE4_R_CABLE_2A_LOWER);
	pe4_read_u32(np, "pe40_r_cable_3a_lower", &pe4->r_cable_3a_lower, PE4_R_CABLE_3A_LOWER);
	pe4_read_u32(np, "sc_input_current", &pe4->sc_input_current, PE4_SC_INPUT_CURRENT);
	pe4_read_u32(np, "sc_charger_current", &pe4->sc_charger_current, PE4_SC_CHARGER_CURRENT);
	pe4_read_u32(np, "dcs_input_current", &pe4->dcs_input_current, PE4_DCS_INPUT_CURRENT);
	pe4_read_u32(np, "dcs_chg1_charger_current", &pe4->dcs_chg1_charger_current,
		     PE4_DCS_CHG1_CHARGER_CURRENT);
	pe4_read_u32(np, "dcs_chg2_charger_current", &pe4->dcs_chg2_charger_current,
		     PE4_DCS_CHG2_CHARGER_CURRENT);
	pe4_read_u32(np, "dual_polling_ieoc", &pe4->dual_polling_ieoc, PE4_DUAL_POLLING_IEOC);
	pe4_read_u32(np, "slave_mivr_diff", &pe4->slave_mivr_diff, PE4_SLAVE_MIVR_DIFF);
	pe4_read_u32(np, "vbat_threshold", &pe4->vbat_threshold, -1);

	pe4->bat_psy = devm_power_supply_get_by_phandle(&pdev->dev, "gauge");
	if (IS_ERR_OR_NULL(pe4->bat_psy))
		PE4_LOG(0, "%s: devm power fail to get bat_psy\n", "mtk_pe4_probe");

	pe4->alg = chg_alg_device_register("pe4", &pdev->dev, pe4, &pe4_alg_ops, NULL);
	return 0;
}

static void mtk_pe4_remove(struct platform_device *pdev)
{
}

static void mtk_pe4_shutdown(struct platform_device *pdev)
{
}

static const struct of_device_id mtk_pe4_of_match[] = {
	{ .compatible = "mediatek,charger,pe4" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_pe4_of_match);

static struct platform_driver mtk_pe4_driver = {
	.probe = mtk_pe4_probe,
	.remove = mtk_pe4_remove,
	.shutdown = mtk_pe4_shutdown,
	.driver = {
		.name = "pe4",
		.of_match_table = mtk_pe4_of_match,
	},
};
module_platform_driver(mtk_pe4_driver);

MODULE_AUTHOR("wy.chuang <wy.chuang@mediatek.com>");
MODULE_DESCRIPTION("MTK Pump Express 4 algorithm Driver");
MODULE_LICENSE("GPL");
