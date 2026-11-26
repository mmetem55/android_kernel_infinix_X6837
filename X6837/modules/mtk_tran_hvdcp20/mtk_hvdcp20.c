// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion hvdcp20 fast charging algorithm: a two level (5V / 9V) TA protocol
 * switched through the usb_control tran_device.
 *
 * Reconstructed from mtk_tran_hvdcp20.ko (derived from the MediaTek pe2 algorithm).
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

#define HVDCP20_VBUS_5V			5000000
#define HVDCP20_VBUS_8V5			8500000
#define HVDCP20_VBUS_6V5			6500000
#define HVDCP20_PROFILE_SIZE		10
#define HVDCP20_ICHG_LEAVE_THRESHOLD	1000000
#define HVDCP20_TA_START_BATTERY_SOC	0
#define HVDCP20_TA_STOP_BATTERY_SOC		85
#define HVDCP20_V_CHARGER_MIN		4600000
#define HVDCP20_CABLE_IMP_THRESHOLD		699
#define HVDCP20_VBAT_CABLE_IMP_THRESHOLD	3900000
#define HVDCP20_SC_INPUT_CURRENT		3200000
#define HVDCP20_SC_CHARGER_CURRENT		3000000
#define HVDCP20_DCS_INPUT_CURRENT		3200000
#define HVDCP20_DCS_CHG1_CHARGER_CURRENT	1500000
#define HVDCP20_DCS_CHG2_CHARGER_CURRENT	1500000
#define HVDCP20_SLAVE_MIVR_DIFF		100000
#define HVDCP20_DUAL_POLLING_IEOC		1200000

#define HVDCP20_LOG(fmt, ...) \
do { \
	if (hvdcp20_dbg_level > 0) \
		pr_notice(fmt, ##__VA_ARGS__); \
} while (0)

static int hvdcp20_dbg_level = 1;

enum hvdcp20_state_enum {
	HVDCP20_HW_UNINIT = 0,
	HVDCP20_HW_FAIL,
	HVDCP20_HW_READY,
	HVDCP20_TA_NOT_SUPPORT,
	HVDCP20_RUN,
	HVDCP20_TUNING,
	HVDCP20_POSTCC,
};

static const char *hvdcp20_state_to_str(int state)
{
	static const char * const names[] = {
		"HVDCP20_HW_UNINIT", "HVDCP20_HW_FAIL", "HVDCP20_HW_READY", "HVDCP20_TA_NOT_SUPPORT",
		"HVDCP20_RUN", "HVDCP20_TUNING", "HVDCP20_POSTCC",
	};

	if (state >= 0 && state < ARRAY_SIZE(names))
		return names[state];
	pr_notice("%s unknown state:%d\n", "hvdcp20_state_to_str", state);
	return "HVDCP20_UNKNOWN";
}

/* charger devices and the usb_control switch handed over through alg->driver_hal_data */
struct hvdcp20_hal {
	struct charger_device *chg1_dev;
	struct charger_device *chg2_dev;
	struct charger_device *boost_chg_dev;	/* "hvdcp20_chg" */
	struct tran_device *usb_ctl;
};

struct mtk_hvdcp20 {
	struct platform_device *pdev;
	struct chg_alg_device *alg;
	struct mutex access_lock;
	struct wakeup_source *suspend_lock;
	struct mutex cable_out_lock;
	struct mutex data_lock;
	bool is_cable_out_occur;
	struct power_supply *bat_psy;
	int reset_vchr;			/* voltage the TA is reset to (5V) */
	int ta_vchr_target;		/* voltage currently requested from the TA */
	int idx;
	int vbus_prev;
	int vbat_threshold;
	int ref_vbat;
	int vbus_after_reset;
	int ichg_level_threshold;
	int ta_start_battery_soc;
	int ta_stop_battery_soc;
	int min_charger_voltage;
	int switch_5v_current;
	int sc_input_current;
	int sc_charger_current;
	int dcs_input_current;
	int dcs_chg1_charger_current;
	int dcs_chg2_charger_current;
	int dual_polling_ieoc;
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
	enum hvdcp20_state_enum state;
};

static int hvdcp20_safety_check_eoc_cnt;
static struct power_supply *get_pmic_vbus_chg_psy;

/* ---- hal ---------------------------------------------------------------------- */

static int hvdcp20_hal_init_hardware(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	struct hvdcp20_hal *hal;

	HVDCP20_LOG("%s\n", __func__);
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
	if (!hal->chg1_dev) {
		pr_notice("%s: Error : can't find primary charger\n", __func__);
		return -ENODEV;
	}
	hal->chg2_dev = get_charger_by_name("secondary_chg");
	if (!hal->chg2_dev)
		HVDCP20_LOG("%s: Error : can't find secondary charger\n", __func__);
	else
		HVDCP20_LOG("%s: Found secondary charger\n", __func__);
	hal->boost_chg_dev = get_charger_by_name("hvdcp20_chg");
	if (!hal->boost_chg_dev)
		HVDCP20_LOG("%s: Error : can't find hvdcp20_chg charger\n", __func__);
	else
		HVDCP20_LOG("%s: Found hvdcp20_chg charger\n", __func__);
	if (!hal->usb_ctl)
		hal->usb_ctl = tran_get_by_name("usb_control");
	return 0;
}

static struct hvdcp20_hal *to_hal(struct chg_alg_device *alg)
{
	return alg->driver_hal_data;
}

static int hvdcp20_hal_get_vbat(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	union power_supply_propval prop = {};

	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		HVDCP20_LOG("%s retry to get pe2->bat_psy\n", __func__);
		pe2->bat_psy = devm_power_supply_get_by_phandle(&pe2->pdev->dev, "gauge");
	}
	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		HVDCP20_LOG("%s Couldn't get bat_psy\n", __func__);
		return 3999;
	}
	power_supply_get_property(pe2->bat_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop);
	return prop.intval;
}

static int hvdcp20_hal_get_uisoc(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (!pe2)
		return -ENODEV;
	if (IS_ERR_OR_NULL(pe2->bat_psy))
		pe2->bat_psy = devm_power_supply_get_by_phandle(&pe2->pdev->dev, "gauge");
	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		HVDCP20_LOG("%s Couldn't get bat_psy\n", __func__);
		return 50;
	}
	power_supply_get_property(pe2->bat_psy, POWER_SUPPLY_PROP_CAPACITY, &prop);
	HVDCP20_LOG("%s:%d\n", __func__, prop.intval);
	return prop.intval;
}

static int hvdcp20_hal_get_ibat(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	union power_supply_propval prop = {};

	if (!alg)
		return -EINVAL;
	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		HVDCP20_LOG("%s retry to get pe2->bat_psy\n", __func__);
		pe2->bat_psy = devm_power_supply_get_by_phandle(&pe2->pdev->dev, "gauge");
	}
	if (IS_ERR_OR_NULL(pe2->bat_psy)) {
		HVDCP20_LOG("%s Couldn't get bat_psy\n", __func__);
		return 0;
	}
	power_supply_get_property(pe2->bat_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &prop);
	return prop.intval;
}

/* uV */
static int hvdcp20_hal_get_vbus(struct chg_alg_device *alg)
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
		HVDCP20_LOG("%s Couldn't get chg_psy\n", "get_pmic_vbus");
		ret = -1;
	} else {
		ret = power_supply_get_property(get_pmic_vbus_chg_psy,
						POWER_SUPPLY_PROP_VOLTAGE_NOW, &prop);
	}
	HVDCP20_LOG("%s vbus:%d\n", "get_pmic_vbus", prop.intval);
	vbus = prop.intval * 1000;
	if (ret < 0)
		HVDCP20_LOG("%s: get vbus failed: %d\n", __func__, ret);
	return vbus;
}

static int hvdcp20_hal_get_charger_type(struct chg_alg_device *alg)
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
	HVDCP20_LOG("%s online:%d type:%d\n", __func__, online.intval, type.intval);
	return type.intval;
}

static int hvdcp20_hal_set_mivr(struct chg_alg_device *alg, int uV)
{
	struct hvdcp20_hal *hal;
	bool en = false;
	int ret;

	if (!alg)
		return -EINVAL;
	hal = to_hal(alg);
	ret = charger_dev_set_mivr(hal->chg1_dev, uV);
	if (ret < 0)
		HVDCP20_LOG("%s: failed, ret = %d\n", __func__, ret);
	if (hal->chg2_dev) {
		charger_dev_is_chip_enabled(hal->chg2_dev, &en);
		if (en) {
			ret = charger_dev_set_mivr(hal->chg2_dev, uV);
			if (ret < 0)
				HVDCP20_LOG("%s: chg2 failed, ret = %d\n", __func__, ret);
		}
	}
	return ret;
}

static int hvdcp20_hal_get_charger_cnt(struct chg_alg_device *alg)
{
	struct hvdcp20_hal *hal;

	if (!alg)
		return -EINVAL;
	hal = to_hal(alg);
	return (hal->chg1_dev ? 1 : 0) + (hal->chg2_dev ? 1 : 0);
}

static bool hvdcp20_hal_is_chip_enable(struct chg_alg_device *alg, int idx)
{
	struct hvdcp20_hal *hal;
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

static void hvdcp20_hal_enable_charger(struct chg_alg_device *alg, int idx, bool en)
{
	struct hvdcp20_hal *hal = to_hal(alg);
	struct charger_device *chg = idx == 0 ? hal->chg1_dev : idx == 1 ? hal->chg2_dev : NULL;

	if (chg)
		charger_dev_enable(chg, en);
	HVDCP20_LOG("%s idx:%d %d\n", __func__, idx, en);
}

static void hvdcp20_hal_charger_enable_chip(struct chg_alg_device *alg, int idx, bool en)
{
	struct hvdcp20_hal *hal = to_hal(alg);
	struct charger_device *chg = idx == 0 ? hal->chg1_dev : idx == 1 ? hal->chg2_dev : NULL;

	HVDCP20_LOG("%s idx:%d %d test\n", __func__, idx, en);
	if (chg)
		charger_dev_enable_chip(chg, en);
	HVDCP20_LOG("%s idx:%d %d %d\n", __func__, idx, en, chg != NULL);
}

/* 30% / 50% smart-charging current scaling, from the tran extension */
static int hvdcp20_hal_get_bypass_energy(struct chg_alg_device *alg)
{
	struct mtk_charger *info;

	if (!alg)
		return -EINVAL;
	info = get_mtk_charger();
	if (!info) {
		HVDCP20_LOG("%s info is NULL\n", __func__);
		return -1;
	}
	HVDCP20_LOG("%s prop.intval=%d\n", __func__, info->tran.ai_disable_soc);
	return info->tran.ai_disable_soc;
}

static void hvdcp20_hal_vbat_mon_en(struct chg_alg_device *alg, bool en)
{
	int ret = charger_dev_enable_6pin_battery_charging(to_hal(alg)->chg1_dev, en);

	HVDCP20_LOG("%s en=%d ret=%d\n", __func__, en, ret);
}

static int hvdcp20_hal_safety_check(struct chg_alg_device *alg, int polling_ieoc)
{
	struct hvdcp20_hal *hal;
	int ret;

	if (!alg)
		return -EINVAL;
	hal = to_hal(alg);
	ret = charger_dev_safety_check(hal->chg1_dev, polling_ieoc);
	if (ret == -EOPNOTSUPP) {
		int ibat = hvdcp20_hal_get_ibat(alg);

		hvdcp20_safety_check_eoc_cnt = ibat <= polling_ieoc ? hvdcp20_safety_check_eoc_cnt + 1 : 0;
		HVDCP20_LOG("%s: polling_ieoc = %d, ibat = %d\n", __func__, polling_ieoc, ibat);
		if (hvdcp20_safety_check_eoc_cnt == 3) {
			charger_dev_notify(hal->chg1_dev, CHARGER_DEV_NOTIFY_EOC);
			hvdcp20_safety_check_eoc_cnt = 0;
		}
	}
	return 0;
}

/* ---- ta control ---------------------------------------------------------------- */

/* usb_control prop: 0 reset, 1 handshake, 2 switch to 5V, 3 switch to the boosted voltage */
#define HVDCP20_USB_CTL_PROP	0xd
#define HVDCP20_USB_QC3_PROP	0x12

static int ta_dev_set_usb_ctrl(struct chg_alg_device *alg, int val)
{
	struct hvdcp20_hal *hal;
	union com_propval pv = { .intval = val };

	if (!alg)
		return -EINVAL;
	hal = to_hal(alg);
	if (!hal->usb_ctl)
		hal->usb_ctl = tran_get_by_name("usb_control");
	return tran_dev_set_prop(hal->usb_ctl, (enum tran_common_prop)HVDCP20_USB_CTL_PROP, &pv);
}

static int hvdcp20_reset_ta_vchr(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	struct hvdcp20_hal *hal = to_hal(alg);
	int ret, ret_value = 0, vbus = 0, delta = 0, i;
	bool ok = false;

	HVDCP20_LOG("%s: starts\n", __func__);
	if (!alg) {
		pe2->reset_vchr = HVDCP20_VBUS_5V;
		ret_value = -EINVAL;
	} else {
		if (ta_dev_set_usb_ctrl(alg, 0) < 0)
			ret_value = -EINVAL;
		ret = hvdcp20_hal_set_mivr(alg, pe2->min_charger_voltage);
		if (ret < 0)
			HVDCP20_LOG("%s:set mivr fail, ret:%d\n", __func__, ret);
		charger_dev_set_input_current(hal->chg1_dev, pe2->sc_input_current);
		pe2->reset_vchr = HVDCP20_VBUS_5V;
		if (hal->chg2_dev && hal->chg1_dev && alg->config == DUAL_CHARGERS_IN_SERIES &&
		    hvdcp20_hal_is_chip_enable(alg, 1))
			hvdcp20_hal_enable_charger(alg, 1, false);
	}

	for (i = 0; i < 3; i++) {
		vbus = hvdcp20_hal_get_vbus(alg);
		HVDCP20_LOG("%s: ori_vbus:%d vbus:%d\n", __func__, pe2->reset_vchr, vbus);
		delta = abs(vbus - pe2->reset_vchr);
		if (delta <= 1000000) {
			ok = true;
			break;
		}
		if (alg->config == DUAL_CHARGERS_IN_SERIES && hal->chg2_dev && hal->chg1_dev &&
		    hvdcp20_hal_is_chip_enable(alg, 1))
			hvdcp20_hal_enable_charger(alg, 1, false);
	}
	if (ok) {
		pe2->idx = -1;
		pe2->vbus_prev = vbus;
	}

	hvdcp20_hal_vbat_mon_en(alg, false);
	pe2->old_cv = 0;
	pe2->stop_6pin_re_en = 0;
	if (ok) {
		pe2->vbus_after_reset = hvdcp20_hal_get_vbus(alg);
		HVDCP20_LOG("%s: OK\n", __func__);
	} else {
		ret = hvdcp20_hal_set_mivr(alg, pe2->ta_vchr_target - 800000);
		ret_value = -2;
		if (ret < 0)
			HVDCP20_LOG("%s:set mivr fail, ret:%d\n", __func__, ret);
	}
	return ret_value;
}

static void hvdcp20_leave(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	int ret;

	HVDCP20_LOG("%s: starts\n", __func__);
	ret = hvdcp20_reset_ta_vchr(alg);
	if (ret)
		HVDCP20_LOG("%s: failed, state = %d, ret = %d\n", __func__, pe2->state, ret);
	mtk_chg_enable_vbus_ovp(true);
	hvdcp20_hal_set_mivr(alg, pe2->min_charger_voltage);
	HVDCP20_LOG("%s: OK\n", __func__);
}

/*
 * Ask the TA for <chr_volt>. <flag> = 0: start the handshake, 1: only switch
 * the voltage. 0 on success, -1 cable out, -2 failure.
 */
/*
 * QC3.0 continuous mode, automatic: the QC2.0 handshake always comes first (every QC3.0 source speaks
 * it).  Once the source sits at 9V the boosted step is not 9V but qc3_mv (default 7.6V: 18W-class
 * sources give ~2.4A there, with less buck loss and heat than 9V/2A).  The source answers every pulse
 * with a 200 mV move; the result is checked against VBUS, and on any failure the request falls back
 * to plain QC2.0 9V for the rest of this plug-in (qc3_failed).
 *   echo 0 > /sys/module/mtk_tran_hvdcp20/parameters/qc3_mv    -> QC2.0 only
 */
static unsigned int qc3_mv = 7600;
module_param(qc3_mv, uint, 0644);
MODULE_PARM_DESC(qc3_mv, "QC3.0 continuous-mode target in mV (5200..8800), 0 = QC2.0 9V only");

static bool qc3_failed;

static u32 hvdcp20_boost_target(void)
{
	if (!qc3_failed && qc3_mv >= 5200 && qc3_mv <= 8800)
		return round_down(qc3_mv, 200) * 1000;
	return 9000000;
}

static int hvdcp20_qc3_goto(struct chg_alg_device *alg, u32 chr_volt)
{
	struct hvdcp20_hal *hal = to_hal(alg);
	union com_propval pv = { .intval = 0 };
	int i, vbus, diff, n, ret;

	if (!hal->usb_ctl)
		hal->usb_ctl = tran_get_by_name("usb_control");
	ret = tran_dev_set_prop(hal->usb_ctl, (enum tran_common_prop)HVDCP20_USB_QC3_PROP, &pv);
	if (ret < 0)
		return ret;
	for (i = 0; i < 15; i++) {
		vbus = hvdcp20_hal_get_vbus(alg);
		diff = ((int)chr_volt - vbus) / 200000;
		if (abs((int)chr_volt - vbus) <= 300000)
			return 0;
		n = clamp(diff, -10, 10);
		if (!n)
			n = chr_volt > vbus ? 1 : -1;
		pv.intval = n;
		ret = tran_dev_set_prop(hal->usb_ctl, (enum tran_common_prop)HVDCP20_USB_QC3_PROP, &pv);
		if (ret < 0)
			return ret;
		msleep(40);
	}
	return -ETIMEDOUT;
}

static int hvdcp20_set_ta_vchr(struct chg_alg_device *alg, u32 chr_volt, u32 flag)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	struct hvdcp20_hal *hal = to_hal(alg);
	int in1 = 0, in2 = 0, ret, vchr_before, vchr_after, delta;

	HVDCP20_LOG("%s: starts, target:%d\n", __func__, chr_volt / 1000);
	if (hal) {
		charger_dev_get_input_current(hal->chg1_dev, &in1);
		if (hal->chg2_dev)
			charger_dev_get_input_current(hal->chg2_dev, &in2);
		charger_dev_set_input_current(hal->chg1_dev, 1000000);
		if (hal->chg2_dev)
			charger_dev_set_input_current(hal->chg2_dev, 200000);
	}

	vchr_before = hvdcp20_hal_get_vbus(alg);
	if (pe2->is_cable_out_occur) {
		HVDCP20_LOG("%s: failed, cable out\n", __func__);
		ret = -1;
	} else {
		if (alg->config == DUAL_CHARGERS_IN_SERIES && hal->chg2_dev && hal->chg1_dev &&
		    hvdcp20_hal_is_chip_enable(alg, 1))
			hvdcp20_hal_enable_charger(alg, 1, false);
		if (!(flag & 1)) {
			ret = ta_dev_set_usb_ctrl(alg, 1);
			if (ret < 0)
				HVDCP20_LOG("%s: set usb ctrl failed, ret = %d\n", __func__, ret);
			else {
				msleep(250);
				ret = 0;
			}
		} else if (chr_volt == 9000000 || chr_volt == hvdcp20_boost_target()) {
			ret = ta_dev_set_usb_ctrl(alg, 3);
			if (ret < 0)
				HVDCP20_LOG("%s: hvdcp20 switch 9v failed, ret = %d\n", __func__, ret);
			else {
				msleep(250);
				ret = 0;
				if (chr_volt != 9000000) {
					ret = hvdcp20_qc3_goto(alg, chr_volt);
					if (ret < 0) {
						HVDCP20_LOG("%s: qc3 to %dmV failed(%d), back to qc2 9v\n",
							    __func__, chr_volt / 1000, ret);
						qc3_failed = true;
						ta_dev_set_usb_ctrl(alg, 3);
						msleep(250);
						chr_volt = 9000000;
						pe2->ta_vchr_target = 9000000;
						ret = 0;
					}
				}
			}
		} else if (chr_volt == HVDCP20_VBUS_5V) {
			ret = ta_dev_set_usb_ctrl(alg, 2);
			if (ret < 0)
				HVDCP20_LOG("%s: hvdcp20 switch 5v failed, ret = %d\n", __func__, ret);
			else {
				msleep(250);
				ret = 0;
			}
		} else {
			msleep(250);
			ret = 0;
		}
	}

	vchr_after = hvdcp20_hal_get_vbus(alg);
	delta = abs(vchr_after - (int)chr_volt);
	if (ret == 0 && delta < 1000000) {
		ret = 0;
		HVDCP20_LOG("%s: OK, vchr = (%d, %d), vchr_target = %dmV\n", __func__,
			vchr_before / 1000, vchr_after / 1000, chr_volt / 1000);
	} else {
		if (!(flag & 1))
			ta_dev_set_usb_ctrl(alg, 0);
		hvdcp20_hal_set_mivr(alg, pe2->min_charger_voltage);
		if (!pe2->is_cable_out_occur) {
			hvdcp20_hal_get_charger_type(alg);
			ret = -2;
		} else {
			ret = -1;
		}
		HVDCP20_LOG("%s: failed, vchr_org = %dmV, vchr_after = %dmV, target_vchr = %dmV\n",
			__func__, pe2->reset_vchr / 1000, vchr_after / 1000, chr_volt / 1000);
	}

	if (hal) {
		if (in1)
			charger_dev_set_input_current(hal->chg1_dev, in1);
		if (in2 && hal->chg2_dev)
			charger_dev_set_input_current(hal->chg2_dev, in2);
	}
	return ret;
}

/* ---- charging current / cv ------------------------------------------------------ */

static void hvdcp20_apply_cv(struct chg_alg_device *alg, struct mtk_hvdcp20 *pe2)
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

static void hvdcp20_set_chg1(struct chg_alg_device *alg, struct mtk_hvdcp20 *pe2)
{
	struct charger_device *chg1 = to_hal(alg)->chg1_dev;

	charger_dev_set_charging_current(chg1, pe2->charging_current1);
	charger_dev_set_input_current(chg1, pe2->input_current1);
	charger_dev_set_constant_voltage(chg1, pe2->cv);
}

/* pick 5V or the boosted voltage from the total charging current and switch the TA */
static int hvdcp20_switch_voltage(struct chg_alg_device *alg, struct mtk_hvdcp20 *pe2)
{
	int total = pe2->charging_current2 + pe2->charging_current1;
	int target;

	if (pe2->switch_5v_current < total) {
		if (total < pe2->switch_5v_current + 300000)
			target = pe2->ta_vchr_target;
		else
			target = hvdcp20_boost_target();
	} else {
		target = HVDCP20_VBUS_5V;
	}

	if (pe2->ta_vchr_target != target) {
		pe2->ta_vchr_target = target;
		hvdcp20_hal_set_mivr(alg, pe2->min_charger_voltage);
		if (hvdcp20_set_ta_vchr(alg, pe2->ta_vchr_target, 1)) {
			hvdcp20_leave(alg);
			return 2;
		}
		hvdcp20_hal_set_mivr(alg, pe2->ta_vchr_target - 800000);
	}
	return 0;
}

/*
 * Compute the limits for the running states. Returns the start_algo return
 * code (0 keep running, 7 leave).
 */
static int hvdcp20_run_single(struct chg_alg_device *alg, struct mtk_hvdcp20 *pe2)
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

	bypass = hvdcp20_hal_get_bypass_energy(alg);
	if (bypass == 30 || bypass == 50) {
		int v = pe2->charging_current1 * bypass;

		pe2->charging_current1 = v >= 50000000 ? v / 100 : 500000;
	}
	if (hvdcp20_switch_voltage(alg, pe2))
		return 2;
	charger_dev_set_charging_current(chg1, pe2->charging_current1);
	charger_dev_set_input_current(chg1, pe2->input_current1);
	hvdcp20_apply_cv(alg, pe2);
	return 0;
}

static int hvdcp20_run_dual(struct chg_alg_device *alg, struct mtk_hvdcp20 *pe2)
{
	struct hvdcp20_hal *hal = to_hal(alg);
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
	if (pe2->state == HVDCP20_RUN) {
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

	bypass = hvdcp20_hal_get_bypass_energy(alg);
	if (bypass == 30 || bypass == 50) {
		int v = pe2->charging_current1 * bypass;

		if (pe2->state == HVDCP20_RUN) {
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

	if (hvdcp20_switch_voltage(alg, pe2))
		return 2;
	charger_dev_is_chip_enabled(chg2, &chip_en);
	switch (pe2->state) {
	case HVDCP20_POSTCC:
		charger_dev_enable_termination(chg1, true);
		hvdcp20_set_chg1(alg, pe2);
		return 0;
	case HVDCP20_TUNING:
	case HVDCP20_RUN:
		if (!chip_en)
			charger_dev_enable_chip(chg2, true);
		charger_dev_enable(chg2, true);
		if (pe2->state == HVDCP20_RUN) {
			charger_dev_set_input_current(chg2, pe2->input_current2);
			charger_dev_set_charging_current(chg2, pe2->charging_current2);
		}
		charger_dev_set_eoc_current(chg1, pe2->dual_polling_ieoc);
		charger_dev_enable_termination(chg1, false);
		hvdcp20_hal_safety_check(alg, pe2->dual_polling_ieoc);
		hvdcp20_set_chg1(alg, pe2);
		return 0;
	default:
		return 7;
	}
}

/* ---- algorithm ops ----------------------------------------------------------------- */

static int _hvdcp20_init_algo(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	struct mtk_charger *info;
	int ret, cnt;

	mutex_lock(&pe2->access_lock);
	if (hvdcp20_hal_init_hardware(alg) == 0) {
		pe2->state = HVDCP20_HW_READY;
	} else {
		pe2->state = HVDCP20_HW_FAIL;
		HVDCP20_LOG("%s:init hw fail\n", __func__);
	}

	hvdcp20_hal_vbat_mon_en(alg, false);
	pe2->old_cv = 0;
	pe2->stop_6pin_re_en = 0;
	pe2->is_ta_ready = false;

	if (alg->config == DUAL_CHARGERS_IN_SERIES) {
		cnt = hvdcp20_hal_get_charger_cnt(alg);
		alg->config = cnt == 2 ? DUAL_CHARGERS_IN_SERIES : SINGLE_CHARGER;
		goto log_level;
	}
	if (alg->config == DUAL_CHARGERS_IN_PARALLEL)
		HVDCP20_LOG("%s does not support DUAL_CHARGERS_IN_PARALLEL\n", __func__);
	alg->config = SINGLE_CHARGER;

log_level:
	info = get_mtk_charger();
	if (!info) {
		pr_notice("%s: log_level=%d", __func__, -1);
	} else {
		ret = info->log_level;
		pr_notice("%s: log_level=%d", __func__, ret);
		if (ret > 0)
			hvdcp20_dbg_level = ret;
	}
	mutex_unlock(&pe2->access_lock);
	HVDCP20_LOG("%s config:%d\n", __func__, alg->config);
	return 0;
}

static int _hvdcp20_is_algo_ready(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	int ret_value, uisoc;

	mutex_lock(&pe2->access_lock);
	__pm_stay_awake(pe2->suspend_lock);
	HVDCP20_LOG("%s state:%s\n", __func__, hvdcp20_state_to_str(pe2->state));

	switch (pe2->state) {
	case HVDCP20_RUN:
	case HVDCP20_TUNING:
	case HVDCP20_POSTCC:
		ret_value = ALG_RUNNING;
		break;
	case HVDCP20_HW_READY:
		uisoc = hvdcp20_hal_get_uisoc(alg);
		if (hvdcp20_hal_get_charger_type(alg) == POWER_SUPPLY_TYPE_USB_DCP) {
			if ((uisoc < pe2->ta_start_battery_soc &&
			     pe2->vbat_threshold < pe2->ref_vbat) ||
			    uisoc >= pe2->ta_stop_battery_soc ||
			    (alg->config == DUAL_CHARGERS_IN_SERIES && pe2->limit_cc2 != -1))
				ret_value = ALG_NOT_READY;
			else
				ret_value = ALG_READY;
			break;
		}
		ret_value = ALG_TA_NOT_SUPPORT;
		break;
	case HVDCP20_TA_NOT_SUPPORT:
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

/* HW_READY: decide whether to start the TA protocol and, if so, bring it up. */
static int hvdcp20_ready_state(struct chg_alg_device *alg, struct mtk_hvdcp20 *pe2, int *next_state)
{
	struct tran_device *sc;
	union com_propval blk = {};
	struct mtk_charger *info;
	int uisoc, ret;

	uisoc = hvdcp20_hal_get_uisoc(alg);
	HVDCP20_LOG("%s: %d %d %d\n", __func__, uisoc, pe2->ta_start_battery_soc,
		pe2->ta_stop_battery_soc);
	if (hvdcp20_hal_get_charger_type(alg) != POWER_SUPPLY_TYPE_USB_DCP || pe2->is_cable_out_occur)
		goto not_support;

	if (!((uisoc >= pe2->ta_start_battery_soc || pe2->ref_vbat >= pe2->vbat_threshold) &&
	      uisoc < pe2->ta_stop_battery_soc))
		goto skip;

	sc = tran_get_by_name("smart_charging");
	if (IS_ERR_OR_NULL(sc))
		HVDCP20_LOG("%s: get smartchg_dev fail\n", "hvdcp20_hal_get_bypass_status");
	else {
		tran_dev_get_prop(sc, (enum tran_common_prop)TRAN_PROP_SC_BLOCK_ALG, &blk);
		if (blk.intval == 1)
			goto skip;
	}

	if (hvdcp20_reset_ta_vchr(alg))
		goto not_support;
	if (pe2->is_cable_out_occur)
		goto not_support;

	info = get_mtk_charger();
	mtk_chg_enable_vbus_ovp(false);
	qc3_failed = false;
	pe2->ta_vchr_target = 9000000;
	ret = hvdcp20_set_ta_vchr(alg, 9000000, 0);
	if (ret < 0) {
		ta_dev_set_usb_ctrl(alg, 0);
		mtk_chg_enable_vbus_ovp(true);
		goto not_support;
	}
	hvdcp20_hal_set_mivr(alg, pe2->ta_vchr_target - 800000);
	if (info)
		mtk_chgstat_pump(info);
	pe2->is_ta_ready = true;
	*next_state = HVDCP20_RUN;
	return 5;

skip:
	hvdcp20_reset_ta_vchr(alg);
	return 1;
not_support:
	hvdcp20_reset_ta_vchr(alg);
	*next_state = HVDCP20_TA_NOT_SUPPORT;
	return 2;
}

static int hvdcp20_run_state(struct chg_alg_device *alg, struct mtk_hvdcp20 *pe2)
{
	int vbat, vbus, ibat, uisoc, vbus_now, ret;

	if (pe2->is_cable_out_occur)
		return 2;

	vbat = hvdcp20_hal_get_vbat(alg);
	vbus = hvdcp20_hal_get_vbus(alg);
	ibat = hvdcp20_hal_get_ibat(alg);
	pe2->vbus_prev = vbus;
	vbus_now = hvdcp20_hal_get_vbus(alg);
	HVDCP20_LOG("%s: vbat:%d vbus:%d ibat:%d\n", __func__, vbat, vbus, ibat);

	/* the TA dropped out of the requested mode */
	if (abs(vbus_now - pe2->ta_vchr_target) >= 1000001) {
		hvdcp20_leave(alg);
		return 1;
	}

	ibat = hvdcp20_hal_get_ibat(alg);
	uisoc = hvdcp20_hal_get_uisoc(alg);
	if (!(ibat < 1 || uisoc <= pe2->ta_stop_battery_soc || pe2->ichg_level_threshold <= ibat)) {
		hvdcp20_leave(alg);
		return 7;
	}

	if (alg->config != DUAL_CHARGERS_IN_SERIES)
		ret = hvdcp20_run_single(alg, pe2);
	else
		ret = hvdcp20_run_dual(alg, pe2);
	if (ret == 7)
		hvdcp20_leave(alg);
	return ret;
}

static int _hvdcp20_start_algo(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	int ret = 0, next = 0;

	mutex_lock(&pe2->access_lock);
	__pm_stay_awake(pe2->suspend_lock);

	while (1) {
		HVDCP20_LOG("%s state:%d %s\n", __func__, pe2->state, hvdcp20_state_to_str(pe2->state));
		switch (pe2->state) {
		case HVDCP20_RUN:
		case HVDCP20_TUNING:
		case HVDCP20_POSTCC:
			ret = hvdcp20_run_state(alg, pe2);
			if (ret == 1) {
				pe2->state = HVDCP20_HW_READY;
				continue;
			}
			if (ret == 7)
				pe2->state = HVDCP20_HW_READY;
			else if (ret == 2)
				pe2->state = HVDCP20_TA_NOT_SUPPORT;
			goto out;
		case HVDCP20_HW_READY:
			ret = hvdcp20_ready_state(alg, pe2, &next);
			if (ret == 5) {
				pe2->state = next;
				continue;
			}
			if (ret == 2)
				pe2->state = HVDCP20_TA_NOT_SUPPORT;
			goto out;
		case HVDCP20_TA_NOT_SUPPORT:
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

static bool _hvdcp20_is_algo_running(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);

	HVDCP20_LOG("%s\n", __func__);
	return pe2->state >= HVDCP20_RUN && pe2->state <= HVDCP20_POSTCC;
}

static int _hvdcp20_stop_algo(struct chg_alg_device *alg)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);

	HVDCP20_LOG("%s %d\n", __func__, pe2->state);
	if (pe2->state >= HVDCP20_RUN && pe2->state <= HVDCP20_POSTCC) {
		hvdcp20_reset_ta_vchr(alg);
		pe2->state = HVDCP20_HW_READY;
		if (alg->config == DUAL_CHARGERS_IN_SERIES && alg->driver_hal_data) {
			hvdcp20_hal_enable_charger(alg, 1, false);
			hvdcp20_hal_charger_enable_chip(alg, 1, false);
		}
	}
	return 0;
}

static int _hvdcp20_notifier_call(struct chg_alg_device *alg, struct chg_alg_notify *notify)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);
	struct hvdcp20_hal *hal;
	int ret = -EINVAL;

	HVDCP20_LOG("%s evt:%d state:%s\n", __func__, notify->evt, hvdcp20_state_to_str(pe2->state));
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
		case HVDCP20_HW_UNINIT:
		case HVDCP20_HW_FAIL:
			ret = 0;
			break;
		case HVDCP20_HW_READY:
			mutex_lock(&pe2->cable_out_lock);
			pe2->is_cable_out_occur = true;
			mutex_unlock(&pe2->cable_out_lock);
			ret = 0;
			break;
		case HVDCP20_TA_NOT_SUPPORT:
			pe2->state = HVDCP20_HW_READY;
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
			pe2->idx = -1;
			pe2->vbus_prev = HVDCP20_VBUS_5V;
			hvdcp20_hal_vbat_mon_en(alg, false);
			pe2->old_cv = 0;
			pe2->stop_6pin_re_en = 0;
			pe2->is_ta_ready = false;
			mtk_chg_enable_vbus_ovp(true);
			hvdcp20_hal_set_mivr(alg, pe2->min_charger_voltage);
			if (alg->config == DUAL_CHARGERS_IN_SERIES && alg->driver_hal_data) {
				hvdcp20_hal_enable_charger(alg, 1, false);
				hvdcp20_hal_charger_enable_chip(alg, 1, false);
			}
			ta_dev_set_usb_ctrl(alg, 0);
			pe2->state = HVDCP20_HW_READY;
			mutex_unlock(&pe2->access_lock);
			ret = 0;
			break;
		}
		break;
	case EVT_FULL:
		pe2->stop_6pin_re_en = 1;
		ret = 0;
		if (pe2->state < HVDCP20_RUN)
			break;
		if (pe2->state <= HVDCP20_POSTCC) {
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
							pe2->state = HVDCP20_TUNING;
							mutex_lock(&pe2->data_lock);
							if (pe2->charging_current2 >= 500000)
								pe2->charging_current2 = cur - 500000;
							if (hal->chg2_dev)
								charger_dev_set_charging_current(hal->chg2_dev,
												 pe2->charging_current2);
							mutex_unlock(&pe2->data_lock);
							ret = 1;
						} else {
							pe2->state = HVDCP20_POSTCC;
							if (hal->chg2_dev)
								charger_dev_enable(hal->chg2_dev, false);
							if (hal->chg1_dev)
								charger_dev_enable_termination(hal->chg1_dev, true);
							ret = 1;
						}
						break;
					}
				}
				pe2->state = HVDCP20_HW_READY;
				hvdcp20_leave(alg);
				ret = !alg->is_polling_mode;
				break;
			}
			if (pe2->state == HVDCP20_RUN) {
				hvdcp20_leave(alg);
				pe2->state = HVDCP20_HW_READY;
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

static int _hvdcp20_get_prop(struct chg_alg_device *alg, enum chg_alg_props s, int *value)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);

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

static int _hvdcp20_set_prop(struct chg_alg_device *alg, enum chg_alg_props s, int value)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);

	pr_notice("%s %d %d\n", __func__, s, value);
	switch ((int)s) {
	case 3:
		pe2->is_ta_ready = value != 0;
		break;
	case ALG_REF_VBAT:
		pe2->ref_vbat = value;
		break;
	case ALG_LOG_LEVEL:
		hvdcp20_dbg_level = value;
		break;
	}
	return 0;
}

static int _hvdcp20_set_setting(struct chg_alg_device *alg, struct chg_limit_setting *setting)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);

	HVDCP20_LOG("%s cv:%d icl:%d,%d cc:%d,%d, 6pin_en:%d\n", __func__, setting->cv,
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

static int hvdcp20_set_sc_pcb_current(struct chg_alg_device *alg, int cur)
{
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);

	pe2->sc_charger_current = cur;
	pr_err("%s %d %d\n", __func__, cur, cur);
	return 0;
}

static int hvdcp20_set_dcs_pcb_current(struct chg_alg_device *alg, int cur1, int cur2)
{
	static bool is_first;
	static int dcs_chg1_curr_max, dcs_chg2_curr_max;
	struct mtk_hvdcp20 *pe2 = dev_get_drvdata(&alg->dev);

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

static struct chg_alg_ops hvdcp20_alg_ops = {
	.init_algo = _hvdcp20_init_algo,
	.is_algo_ready = _hvdcp20_is_algo_ready,
	.start_algo = _hvdcp20_start_algo,
	.is_algo_running = _hvdcp20_is_algo_running,
	.stop_algo = _hvdcp20_stop_algo,
	.notifier_call = _hvdcp20_notifier_call,
	.get_prop = _hvdcp20_get_prop,
	.set_prop = _hvdcp20_set_prop,
	.set_sc_pcb_current = hvdcp20_set_sc_pcb_current,
	.set_dcs_pcb_current = hvdcp20_set_dcs_pcb_current,
	.set_current_limit = _hvdcp20_set_setting,
};

static void hvdcp20_read_u32(struct device_node *np, const char *name, int *val, int def)
{
	u32 v;

	if (of_property_read_u32(np, name, &v) < 0)
		*val = def;
	else
		*val = v;
}

static int mtk_hvdcp20_probe(struct platform_device *pdev)
{
	struct mtk_hvdcp20 *pe2;
	struct device_node *np = pdev->dev.of_node;

	pe2 = devm_kzalloc(&pdev->dev, sizeof(*pe2), GFP_KERNEL);
	if (!pe2)
		return -ENOMEM;
	platform_set_drvdata(pdev, pe2);
	pe2->pdev = pdev;
	pe2->suspend_lock = wakeup_source_register(NULL, "hvdcp20 suspend wakelock");
	mutex_init(&pe2->access_lock);

	hvdcp20_read_u32(np, "ta_start_battery_soc", &pe2->ta_start_battery_soc, 0);
	hvdcp20_read_u32(np, "ta_stop_battery_soc", &pe2->ta_stop_battery_soc, 90);
	hvdcp20_read_u32(np, "min_charger_voltage", &pe2->min_charger_voltage, 4600000);
	hvdcp20_read_u32(np, "cable_imp_threshold", &pe2->cable_imp_threshold, 699);
	hvdcp20_read_u32(np, "vbat_cable_imp_threshold", &pe2->vbat_cable_imp_threshold, 3900000);
	hvdcp20_read_u32(np, "sc_input_current", &pe2->sc_input_current, 3200000);
	hvdcp20_read_u32(np, "sc_charger_current", &pe2->sc_charger_current, 3000000);
	hvdcp20_read_u32(np, "dcs_input_current", &pe2->dcs_input_current, 3200000);
	hvdcp20_read_u32(np, "dcs_chg1_charger_current", &pe2->dcs_chg1_charger_current, 1500000);
	hvdcp20_read_u32(np, "dcs_chg2_charger_current", &pe2->dcs_chg2_charger_current, 1500000);
	hvdcp20_read_u32(np, "dual_polling_ieoc", &pe2->dual_polling_ieoc, 1200000);
	hvdcp20_read_u32(np, "vbat_threshold", &pe2->vbat_threshold, -1);
	hvdcp20_read_u32(np, "hvdcp20_ichg_level_threshold", &pe2->ichg_level_threshold, 1000000);
	hvdcp20_read_u32(np, "hvdcp20_switch_5v_current", &pe2->switch_5v_current, 1500000);

	pe2->reset_vchr = HVDCP20_VBUS_5V;
	pe2->ta_vchr_target = HVDCP20_VBUS_5V;
	pe2->idx = -1;
	pe2->vbus_prev = HVDCP20_VBUS_5V;
	pe2->bat_psy = devm_power_supply_get_by_phandle(&pdev->dev, "gauge");
	if (IS_ERR_OR_NULL(pe2->bat_psy))
		HVDCP20_LOG("%s: devm power fail to get bat_psy\n", __func__);

	pe2->alg = chg_alg_device_register("hvdcp20", &pdev->dev, pe2, &hvdcp20_alg_ops, NULL);
	return 0;
}

static void mtk_hvdcp20_remove(struct platform_device *pdev)
{
}

static void mtk_hvdcp20_shutdown(struct platform_device *pdev)
{
}

static const struct of_device_id mtk_hvdcp20_of_match[] = {
	{ .compatible = "mediatek,charger,hvdcp20" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_hvdcp20_of_match);

static struct platform_driver mtk_hvdcp20_driver = {
	.probe = mtk_hvdcp20_probe,
	.remove = mtk_hvdcp20_remove,
	.shutdown = mtk_hvdcp20_shutdown,
	.driver = {
		.name = "hvdcp20",
		.of_match_table = mtk_hvdcp20_of_match,
	},
};
module_platform_driver(mtk_hvdcp20_driver);

MODULE_AUTHOR("wy.chuang <wy.chuang@mediatek.com>");
MODULE_DESCRIPTION("MTK Pump Express 2 algorithm Driver");
MODULE_LICENSE("GPL");
