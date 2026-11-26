// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek Pump Express 5.0 (PD PPS direct charge) algorithm, Transsion build.
 *
 * Reconstructed from mtk_pep50.ko.  On top of the stock algorithm this one
 * handles several adapters (PD, RFC, wireless), per-adapter thermal tables,
 * dynamic cable resistance, smart charging / bypass scaling, FFC voltages
 * selected by battery cycle, the DV2 "abnormal" restart bookkeeping and the
 * tran_auto_test hooks.
 */

#include <linux/alarmtimer.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/sched.h>
#include <linux/workqueue.h>

#include "adapter_class.h"
#include "charger_class.h"
#include "mtk_charger.h"
#include "mtk_charger_algorithm_class.h"
#include "prop_ta_class.h"
#include "tran_auto_test.h"
#include "tran_common_class.h"
#include "tran_mtk_charger.h"
#include "tran_pe5.h"
#include "thermal_interface.h"
#include "mtk_disp_notify.h"
#include "pe50_desc_tbl.h"

#define PE50_AUTO_TEST_RFC_PROP		0x2f
#define PE50_STAT_DUR_FULL_POWER	0x18c
#define PE50_ITA_PWR_LMT_FULL		32000000
#define PE50_ITA_PWR_LMT_LIMITED	22400000

/* tran_device property ids used here */
#define TRAN_PROP_BATTERY_ID		0x20
#define TRAN_PROP_SC_TYPE		5
#define TRAN_PROP_SC_POWER		6
#define TRAN_PROP_USB_SWITCH		0xf

/* chg_alg properties exposed by this algorithm */
enum pe50_prop {
	PE50_PROP_MAX_VBUS = 0,
	PE50_PROP_LOG_LEVEL,
	PE50_PROP_REF_VBAT,
	PE50_PROP_TA_READY,
	PE50_PROP_AI_DISABLE,
	PE50_PROP_STATUS,
	PE50_PROP_TAPER,
	PE50_PROP_POWER_OK,
	PE50_PROP_TA_TEMP,
	PE50_PROP_CHG_IN,
	PE50_PROP_RFC_DCP_TA,
	PE50_PROP_AUTO_TEST_IBUSUCP,
	PE50_PROP_CHG_TYPE,
	PE50_PROP_PPS_MAX_W,
	PE50_PROP_ADAPTER_MAX_W,
	PE50_PROP_WIRELESS_POWER,
};

static int log_level = 1;
module_param(log_level, int, 0644);
MODULE_PARM_DESC(log_level, "pe50 log level");

static bool pe50_lcd_on;
static bool lcd_on_state;
static int lcd_on_time_limit;
static struct notifier_block pe50_fb_notifier;
static struct delayed_work pe50_fb_work;

static const char * const pe50_algo_state_name[] = {
	"PE50_ALGO_INIT", "PE50_ALGO_MEASURE_R", "PE50_ALGO_SS_SWCHG", "PE50_ALGO_SS_DVCHG",
	"PE50_ALGO_CC_CV", "PE50_ALGO_STOP",
};

static const char * const pe50_dvchg_role_name[] = { "master", "slave" };

int pe50_get_log_level(void)
{
	return log_level;
}
EXPORT_SYMBOL(pe50_get_log_level);

static bool pe50_is_wireless_ta(struct pe50_algo_data *data)
{
	return data->adapter_name && !strcmp(data->adapter_name, "wireless_adapter");
}

/* 0: wireless not online, 1: online, <0: error */
static int pe50_is_wireless_online(void)
{
	struct power_supply *psy = power_supply_get_by_name("wireless");
	union power_supply_propval prop = {};
	int ret;

	if (!psy) {
		PE50_ERR("%s %s: get wireless power supply failed\n", __func__, __func__);
		return -ENODEV;
	}
	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_ONLINE, &prop);
	if (ret < 0) {
		PE50_ERR("get wireless online fail(%d)\n", ret);
		return -EINVAL;
	}
	if (!prop.intval)
		PE50_ERR("%s wireless already plug out\n", __func__);
	return prop.intval;
}

static int pe5_hal_get_bypass_energy(struct chg_alg_device *alg)
{
	struct mtk_charger *mtk;

	if (!alg)
		return -EINVAL;
	mtk = get_mtk_charger();
	if (!mtk) {
		PE50_ERR("%s Couldn't get chg_psy\n", __func__);
		return -1;
	}
	PE50_INFO("prop.intval=%d\n", mtk->tran.ai_disable_soc);
	return mtk->tran.ai_disable_soc;
}

/* swap the low temperature FFC set for the one that fits the battery cycle count */
static int tran_pe5_set_bat_cycle_cv(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct mtk_charger *mtk;
	const int *thr;
	int cycle;

	if (!info)
		return -EINVAL;
	mtk = get_mtk_charger();
	if (!mtk) {
		PE50_ERR("%s Couldn't get chg_psy\n", __func__);
		return -1;
	}
	cycle = mtk->tran.cycle_test;
	thr = mtk->tran.cycle_thr_test;
	if (!cycle && !thr[0]) {
		cycle = mtk->tran.bat_cycle;
		thr = mtk->tran.cycle_thr_dt;
	}
	if (cycle >= thr[2])
		desc->ffc_lt = desc->ffc_gera[0];
	else if (cycle >= thr[1])
		desc->ffc_lt = desc->ffc_gera[1];
	else if (cycle >= thr[0])
		desc->ffc_lt = desc->ffc_gera[2];
	PE50_INFO("cycle:%d thr:%d\n", mtk->tran.cycle_test, mtk->tran.bat_cycle);
	return 0;
}

static int pe50_get_prop(struct chg_alg_device *alg, enum chg_alg_props s, int *value)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_data *data = info->data;
	struct prop_ta_classdev *rfc_ta = prop_ta_device_get_by_name("rfc_ta");
	struct pe50_hal *hal;
	union power_supply_propval prop = {};
	struct adapter_status sta = {};
	struct adapter_power_cap cap;
	int ret, i, max = 0;

	switch ((int)s) {
	case PE50_PROP_TA_READY:
		*value = data->ta_ready;
		break;
	case PE50_PROP_STATUS:
		*value = data->status;
		break;
	case PE50_PROP_TAPER:
		*value = data->taper;
		break;
	case PE50_PROP_POWER_OK:
		*value = data->ta_auth_data.pdp;
		break;
	case PE50_PROP_TA_TEMP:
		hal = alg->driver_hal_data;
		ret = adapter_dev_get_status(hal->adapter, &sta);
		if (ret < 0) {
			PE50_ERR("get ta status fail(%d)\n", ret);
			*value = -1;
		} else {
			*value = sta.temperature ? sta.temperature : 25;
		}
		break;
	case PE50_PROP_CHG_TYPE:
		*value = data->algo_num;
		break;
	case PE50_PROP_PPS_MAX_W:
		ret = prop_ta_device_get_power_limit(rfc_ta, value);
		if (ret < 0)
			*value = -1;
		break;
	case PE50_PROP_ADAPTER_MAX_W:
		hal = alg->driver_hal_data;
		memset(&cap, 0, sizeof(cap));
		adapter_dev_get_cap(hal->adapter, MTK_PD_APDO, &cap);
		for (i = 0; i < cap.nr && i < ADAPTER_CAP_MAX_NR; i++)
			max = max(max, cap.maxwatt[i]);
		*value = max / 1000000;
		break;
	case PE50_PROP_WIRELESS_POWER: {
		struct power_supply *psy = power_supply_get_by_name("wireless");

		if (!psy) {
			PE50_ERR("%s: get wireless power supply failed\n", "pe50_wireless_get_adapter_power");
			*value = -1;
			break;
		}
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN, &prop);
		if (ret < 0) {
			PE50_ERR("%s:Cannot get wls pmax, ret = %d\n", "pe50_wireless_get_adapter_power", ret);
			*value = -1;
		} else {
			*value = prop.intval / 10;
		}
		break;
	}
	default:
		return 0;
	}
	return 0;
}

static int pe50_set_prop(struct chg_alg_device *alg, enum chg_alg_props s, int value)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_data *data = info->data;

	pr_notice("%s %d %d\n", __func__, s, value);
	switch ((int)s) {
	case PE50_PROP_LOG_LEVEL:
		log_level = value;
		break;
	case PE50_PROP_REF_VBAT:
		data->ref_vbat = value;
		break;
	case PE50_PROP_AI_DISABLE:
		data->ai_disable = value;
		if (value == 1)
			PE50_INFO("ai discharger: disable pe50\n");
		else
			data->run_once = false;
		break;
	case PE50_PROP_STATUS:
		data->status = value;
		break;
	case PE50_PROP_TAPER:
		data->taper = value;
		break;
	case PE50_PROP_CHG_IN:
		data->rfc_ta_det_done = value;
		break;
	case PE50_PROP_RFC_DCP_TA:
		data->rfc_dcp_ta = value;
		break;
	case PE50_PROP_AUTO_TEST_IBUSUCP:
		data->auto_test_ibusucp = value;
		break;
	}
	return 0;
}

/* update data->chg_in from the "charger" psy; true when the charger type is PE5 capable */
static bool pe5_get_charger_type(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data;
	union power_supply_propval type = {}, usb_type = {};

	if (IS_ERR_OR_NULL(info)) {
		PE50_ERR("%s info error\n", __func__);
		return false;
	}
	data = info->data;
	if (IS_ERR_OR_NULL(info->psy)) {
		PE50_ERR("%s retry to get info->chg_psy\n", __func__);
		info->psy = devm_power_supply_get_by_phandle(info->dev, "charger");
	}
	if (IS_ERR_OR_NULL(info->psy)) {
		PE50_ERR("%s Couldn't get info->chg_psy\n", __func__);
	} else {
		power_supply_get_property(info->psy, POWER_SUPPLY_PROP_TYPE, &type);
		power_supply_get_property(info->psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
	}
	PE50_ERR("%s type:%d usb_type:%d,info->chg_in=%d\n", __func__, type.intval,
		 usb_type.intval, info->chg_in);

	if (type.intval == POWER_SUPPLY_TYPE_USB || type.intval == POWER_SUPPLY_TYPE_UNKNOWN) {
		if (usb_type.intval == 0) {
			data->chg_in = true;
			data->ai_disable = 0;
		} else {
			data->chg_in = false;
		}
	} else {
		data->chg_in = false;
		if ((type.intval == POWER_SUPPLY_TYPE_WIRELESS ||
		     type.intval == POWER_SUPPLY_TYPE_USB_DCP) && usb_type.intval == 2)
			return true;
	}
	return false;
}

static void pe50_stop(struct pe50_algo_info *info, struct pe50_stop_info *sinfo);
static int pe50_plugout_reset(struct chg_alg_device *alg);
static int pe50_set_dvchg_protection(struct pe50_algo_info *info, bool dual);
static int pe50_set_ta_cap_cv(struct pe50_algo_info *info, u32 vta, u32 ita);
static int pe50_set_ta_cap_cc(struct pe50_algo_info *info, u32 vta, u32 ita);
static int pe50_set_ta_cap_cc_by_cali_vta(struct pe50_algo_info *info, u32 ita);
static u32 pe50_get_ita_lmt(struct pe50_algo_info *info);

/*
 * ADC read of the algorithm: aborts with -EIO once a stop was requested.  IBUS is
 * the sum of everything that draws from the TA (dvchg and, when enabled, swchg),
 * IBAT comes from the battery power supply.
 */
static int pe50_get_adc(struct pe50_algo_info *info, enum pe50_adc_channel chan, int *val)
{
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	struct pe50_algo_data *data = info->data;
	struct pe50_hal *hal;
	static struct power_supply *batt_psy;
	union power_supply_propval prop = {};
	int ibus, ret;

	if (atomic_read(&data->stop_algo)) {
		PE50_INFO("stop algo\n");
		pe50_stop(info, &sinfo);
		return -EIO;
	}
	*val = 0;
	if (chan == PE50_ADCCHAN_IBAT) {
		batt_psy = power_supply_get_by_name("battery");
		if (!batt_psy) {
			pr_err("%s Couldn't get batt_psy\n", "pe50_get_ibat_by_gauge");
			*val = 0;
		} else {
			power_supply_get_property(batt_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &prop);
			*val = prop.intval / 1000;
		}
		return 0;
	}
	if (chan != PE50_ADCCHAN_IBUS)
		return pe50_hal_get_adc(info->alg, DVCHG1, chan, val);

	hal = info->alg->driver_hal_data;
	if (data->is_dvchg_en[PE50_DVCHG_MASTER]) {
		ret = charger_dev_get_adc(hal->chgs[1], ADC_CHANNEL_IBUS, &ibus, &ibus);
		if (ret < 0)
			goto dvchg_fail;
		*val += micro_to_milli(ibus);
	}
	if (data->is_dvchg_en[PE50_DVCHG_SLAVE]) {
		ret = charger_dev_get_adc(hal->chgs[2], ADC_CHANNEL_IBUS, &ibus, &ibus);
		if (ret < 0)
			goto dvchg_fail;
		*val += micro_to_milli(ibus);
	}
	if (data->is_dvchg_en[2]) {
		ret = charger_dev_get_adc(hal->chgs[2], ADC_CHANNEL_IBUS, &ibus, &ibus);
		if (ret < 0)
			goto dvchg_fail;
		*val += micro_to_milli(ibus);
	}
	if (!data->is_swchg_en)
		return 0;
	ret = charger_dev_get_adc(hal->chgs[0], ADC_CHANNEL_IBUS, &ibus, &ibus);
	if (ret < 0) {
		PE50_ERR("get swchg ibus fail(%d)\n", ret);
		return ret;
	}
	*val += ibus < 0 ? -1 : micro_to_milli(ibus);
	return 0;
dvchg_fail:
	PE50_ERR("get dvchg ibus fail(%d)\n", ret);
	return ret;
}

static void pe50_wakeup_algo_thread(struct pe50_algo_data *data)
{
	PE50_DBG("++\n");
	atomic_set(&data->wakeup_thread, 1);
	wake_up(&data->wq);
}

static void pe50_notify_stop(struct pe50_algo_info *info)
{
	struct chg_alg_notify notify = { .evt = EVT_ALGO_STOP, .value = 0 };

	srcu_notifier_call_chain(&info->alg->evt_nh, EVT_ALGO_STOP, &notify);
}

static int pe50_enable_swchg_charging(struct pe50_algo_info *info, bool en)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	int ret;

	PE50_INFO("en = %d\n", en);
	if (en) {
		ret = pe50_hal_enable_charging(info->alg, CHG1, true);
		if (ret < 0) {
			PE50_ERR("en swchg fail(%d)\n", ret);
			return ret;
		}
		ret = pe50_hal_enable_hz(info->alg, CHG1, false);
	} else {
		ret = pe50_hal_enable_hz(info->alg, CHG1, true);
		if (ret >= 0) {
			ret = pe50_hal_enable_charging(info->alg, CHG1, false);
			if (ret < 0) {
				PE50_ERR("en swchg fail(%d)\n", ret);
				return ret;
			}
		}
	}
	if (ret < 0) {
		PE50_ERR("disable hz fail(%d)\n", ret);
		return ret;
	}
	data->is_swchg_en = en;
	ret = pe50_hal_set_vbatovp_alarm(info->alg, DVCHG1,
					 en ? desc->swchg_off_vbat : desc->vbat_cv);
	if (ret < 0)
		PE50_ERR("set vbatovp alarm fail(%d)\n", ret);
	return ret < 0 ? ret : 0;
}

static int pe50_enable_dvchg_master(struct pe50_algo_info *info, bool en)
{
	struct pe50_algo_data *data = info->data;
	int ret;

	if (!data->is_dvchg_exist[PE50_DVCHG_MASTER])
		return -ENODEV;
	if (data->is_dvchg_en[PE50_DVCHG_MASTER] == en)
		return 0;
	PE50_INFO("en[%s] = %d\n", "master", en);
	ret = pe50_hal_enable_charging(info->alg, DVCHG1, en);
	if (ret < 0) {
		PE50_ERR("en chg fail(%d)\n", ret);
		return ret;
	}
	data->is_dvchg_en[PE50_DVCHG_MASTER] = en;
	return 0;
}

static int pe50_enable_dvchg_slave(struct pe50_algo_info *info, bool en)
{
	struct pe50_algo_data *data = info->data;
	int ret;

	if (!data->is_dvchg_exist[PE50_DVCHG_SLAVE])
		return -ENODEV;
	if (data->is_dvchg_en[PE50_DVCHG_SLAVE] == en)
		return 0;
	PE50_INFO("en[%s] = %d\n", "slave", en);
	ret = pe50_hal_enable_charging(info->alg, DVCHG2, en);
	if (ret < 0) {
		PE50_ERR("en chg fail(%d)\n", ret);
		return ret;
	}
	data->is_dvchg_en[PE50_DVCHG_SLAVE] = en;
	return 0;
}

static int pe50_set_dvchg_charging(struct pe50_algo_info *info, bool en)
{
	struct pe50_algo_data *data = info->data;
	int ret;

	if (!data->is_dvchg_exist[PE50_DVCHG_MASTER])
		return -ENODEV;
	PE50_INFO("en = %d\n", en);

	if (en) {
		if (!pe50_is_wireless_ta(data)) {
			ret = pe50_hal_enable_hz(info->alg, CHG1, true);
			if (ret < 0) {
				PE50_ERR("set swchg hz fail(%d)\n", ret);
				return ret;
			}
		}
		ret = pe50_set_dvchg_protection(info, false);
		if (ret < 0) {
			PE50_ERR("set protection fail(%d)\n", ret);
			return ret;
		}
	}

	ret = pe50_enable_dvchg_master(info, en);
	if (ret < 0)
		return ret;
	if (en)
		return 0;
	ret = pe50_hal_enable_hz(info->alg, CHG1, false);
	if (ret < 0)
		PE50_ERR("disable swchg hz fail(%d)\n", ret);
	return ret < 0 ? ret : 0;
}

static int pe50_enable_ta_charging(struct pe50_algo_info *info, bool en, int mV, int mA)
{
	struct pe50_algo_data *data = info->data;
	u32 wdt = info->desc->polling_interval << 1;
	int ret;

	if (wdt < 10001)
		wdt = 10000;
	PE50_INFO("en = %d\n", en);
	if (en) {
		ret = pe50_hal_set_ta_wdt(info->alg, wdt);
		if (ret < 0) {
			PE50_ERR("set ta wdt fail(%d)\n", ret);
			return ret;
		}
		ret = pe50_hal_enable_ta_wdt(info->alg, true);
		if (ret < 0) {
			PE50_ERR("en ta wdt fail(%d)\n", ret);
			return ret;
		}
	}
	ret = pe50_hal_enable_ta_charging(info->alg, en, mV, mA);
	if (ret < 0) {
		PE50_ERR("en ta charging fail(%d)\n", ret);
		return ret;
	}
	if (!en) {
		ret = pe50_hal_enable_ta_wdt(info->alg, false);
		if (ret < 0)
			PE50_ERR("disable ta wdt fail(%d)\n", ret);
	}
	data->vta_setting = mV;
	data->ita_setting = mA;
	return ret < 0 ? ret : 0;
}

/* percent() weights used by the protection thresholds */
static u32 pe50_protect_weight(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;

	if (pe50_is_wireless_ta(data))
		return info->desc->wireless_en_dual ? 440 : 210;
	return data->is_dvchg_en[PE50_DVCHG_MASTER] ? 202 : 215;
}

static int pe50_set_dvchg_protection(struct pe50_algo_info *info, bool dual)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 vbusovp, ibusocp, vbatovp, ibatocp, ita_ref;
	int ret;

	ret = pe50_hal_set_vbatovp_alarm(info->alg, DVCHG1, desc->vbat_cv);
	if (ret < 0) {
		PE50_ERR("set vbatovp alarm fail(%d)\n", ret);
		return ret;
	}

	/* vbus = vbat + the cable/switch drop at idvchg_cc, with 10% margin */
	vbusovp = percent(percent(desc->vbat_cv + precise_div(data->idvchg_cc * data->r_sw * 2, 1000),
				  pe50_protect_weight(info)), 110);
	vbusovp = min(vbusovp, (u32)data->ta_auth_data.vcap_max);
	if (pe50_is_wireless_ta(data))
		vbusovp = desc->wireless_vbus_max_ovp;
	ret = pe50_hal_set_vbusovp(info->alg, DVCHG1, vbusovp);
	if (ret < 0) {
		PE50_ERR("set vbusovp fail(%d)\n", ret);
		return ret;
	}
	data->vbusovp = vbusovp;
	if (!data->ta_auth_data.support_cc) {
		ret = pe50_hal_set_vbusovp_alarm(info->alg, DVCHG1, vbusovp);
		if (ret < 0) {
			PE50_ERR("set vbusovp alarm fail(%d)\n", ret);
			return ret;
		}
	}

	if (pe50_is_wireless_ta(data))
		ita_ref = data->ta_auth_data.ita_max << (desc->wireless_en_dual != 0);
	else
		ita_ref = min_t(u32, data->idvchg_cc, data->ta_auth_data.ita_max);

	if (data->is_dvchg_exist[PE50_DVCHG_SLAVE] && dual) {
		ibusocp = percent(precise_div(ita_ref, 2), 126);
		ret = pe50_hal_set_ibusocp(info->alg, DVCHG2, ibusocp);
		if (ret < 0) {
			PE50_ERR("set slave ibusocp fail(%d)\n", ret);
			return ret;
		}
	} else {
		ibusocp = percent(ita_ref, 116);
	}
	ret = pe50_hal_set_ibusocp(info->alg, DVCHG1, ibusocp);
	if (ret < 0) {
		PE50_ERR("set ibusocp fail(%d)\n", ret);
		return ret;
	}

	vbatovp = percent(desc->ircmp_vclamp + desc->vbat_cv, 110);
	ret = pe50_hal_set_vbatovp(info->alg, DVCHG1, vbatovp);
	if (ret < 0) {
		PE50_ERR("set vbatovp fail(%d)\n", ret);
		return ret;
	}
	ibatocp = percent(desc->swchg_ichg + data->idvchg_cc * 2, 130);
	ret = pe50_hal_set_ibatocp(info->alg, DVCHG1, ibatocp);
	if (ret < 0) {
		PE50_ERR("set ibatocp fail(%d)\n", ret);
		return ret;
	}
	PE50_INFO("vbusovp,ibusocp,vbatovp,ibatocp = (%d,%d,%d,%d)\n", vbusovp, ibusocp,
		  vbatovp, ibatocp);
	return 0;
}

static enum alarmtimer_restart pe50_algo_timer_cb(struct alarm *alarm, ktime_t now)
{
	struct pe50_algo_data *data = container_of(alarm, struct pe50_algo_data, timer);

	PE50_DBG("++\n");
	pe50_wakeup_algo_thread(data);
	return ALARMTIMER_NORESTART;
}

/* stop the algorithm, optionally resetting or hard-resetting the TA */
static void pe50_stop(struct pe50_algo_info *info, struct pe50_stop_info *sinfo)
{
	struct pe50_algo_data *data = info->data;
	int mV, mA;

	if (data->state == PE50_ALGO_STOP) {
		atomic_set(&data->stop_algo, 0);
		PE50_DBG("already stopped\n");
		return;
	}
	PE50_INFO("reset ta:%d, hardreset ta:%d state:%d\n", sinfo->reset_ta, sinfo->hardreset,
		  data->state);
	data->state = PE50_ALGO_STOP;
	atomic_set(&data->stop_algo, 0);
	alarm_cancel(&data->timer);
	if (data->is_swchg_en)
		pe50_enable_swchg_charging(info, false);
	pe50_set_dvchg_charging(info, false);

	if (!(data->notify & (BIT(EVT_DETACH) | BIT(EVT_HARDRESET)))) {
		if (sinfo->hardreset) {
			pe50_hal_send_ta_hardreset(info->alg);
		} else if (sinfo->reset_ta) {
			if (pe50_is_wireless_ta(data)) {
				mV = info->desc->wireless_en_dual ? 9500 : 9000;
				mA = 3000;
			} else {
				mV = data->vta_init;
				mA = data->ita_init;
			}
			adapter_dev_set_cap(((struct pe50_hal *)info->alg->driver_hal_data)->adapter,
					    MTK_PD_APDO, mV, mA);
			pe50_enable_ta_charging(info, false, mV, mA);
		}
	}
	pe50_notify_stop(info);
	if (pe50_is_wireless_ta(data))
		pe50_enable_special_function(info->alg, HVDIVCHG1, 5);
}

/* ---------------------------------------------------------------- helpers */

static bool pe50_is_hwerr_notified(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	u32 mask = data->ignore_ibusucpf ? (PE50_NOTIFY_HWERR_MASK & ~BIT(EVT_IBUSUCP_FALL)) :
					   PE50_NOTIFY_HWERR_MASK;
	u32 notify;

	mutex_lock(&data->notify_lock);
	notify = data->notify & mask;
	if (notify)
		PE50_ERR("H/W error(0x%08X)", data->notify);
	if (data->notify & BIT(EVT_IBUSUCP_FALL)) {
		if (info->desc->dv2_ab_retry_cnt < 5)
			info->desc->dv2_ab_dev[5] = 1;
		PE50_ERR("DV2_IBUS_UCP=%d dv2_ab_retry_cnt=%d", info->desc->dv2_ab_dev[5],
			 info->desc->dv2_ab_retry_cnt);
	}
	mutex_unlock(&data->notify_lock);
	return notify != 0;
}

/* max ita the TA may deliver at @vta, from its power limit */
static u32 pe50_get_ita_pwr_lmt_by_vta(struct pe50_algo_info *info, u32 vta)
{
	struct pe50_algo_data *data = info->data;
	struct pe50_ta_auth_data *auth = &data->ta_auth_data;
	u32 pwr, ita;

	if (!auth->pwr_lmt)
		return data->ita_lmt;

	pwr = data->full_power_flag ? PE50_ITA_PWR_LMT_LIMITED : PE50_ITA_PWR_LMT_FULL;
	ita = vta ? (u32)(((u64)auth->pdp * pwr / vta + 0x10) >> 5) : 0;
	PE50_INFO("full_power_flag:%d, ita_pwr_lmt:%d\n", data->full_power_flag, ita);
	if (auth->support_cc)
		ita = auth->ita_step ? ita / auth->ita_step * auth->ita_step : 0;
	return min(ita, data->ita_lmt);
}

static int pe50_set_ta_cap_cv(struct pe50_algo_info *info, u32 vta, u32 ita)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_ta_auth_data *auth = &data->ta_auth_data;
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	u32 vbus = 0, ita_meas = 0, prev_ita_meas = 0, pwr_lmt, diff, vta_lmt, ita_chk;
	int vbat = 0, ret;

	if (data->vta_setting == vta && data->ita_setting == ita)
		return 0;

	for (;;) {
		if (pe50_is_hwerr_notified(info)) {
			PE50_ERR("H/W error notified\n");
			pe50_stop(info, &sinfo);
			return -EIO;
		}
		if (atomic_read(&data->stop_algo)) {
			PE50_INFO("stop algo\n");
			pe50_stop(info, &sinfo);
			return -EIO;
		}
		if (vta > auth->vcap_max) {
			PE50_ERR("vta(%d) over capability(%d)\n", vta, auth->vcap_max);
			pe50_stop(info, &sinfo);
			return -EIO;
		}
		if (vta < auth->vcap_min) {
			PE50_ERR("vta(%d) under capability(%d)\n", vta, auth->vcap_min);
			pe50_stop(info, &sinfo);
			return -EIO;
		}

		ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
		if (ret < 0) {
			PE50_ERR("get vbat fail(%d)\n", ret);
			return ret;
		}
		if (!pe50_is_wireless_ta(data)) {
			vta_lmt = min_t(u32, percent(vbat, 250), auth->vcap_max);
			if (vta > vta_lmt) {
				PE50_INFO("vta(%d) over lmt(%d) by vbat(%d)\n", vta, vta_lmt, vbat);
				vta = vta_lmt;
				data->vta_limited_by_vbat = true;
			} else {
				data->vta_limited_by_vbat = false;
			}
		}
		if (ita < auth->ita_min) {
			PE50_INFO("ita(%d) under ita_min(%d)\n", ita, auth->ita_min);
			ita = auth->ita_min;
		}
		diff = abs((int)data->vta_setting - (int)vta);

		/* current measurement before the change */
		if (!auth->support_meas_cap) {
			ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, (int *)&vbus);
			if (ret < 0) {
				PE50_ERR("get vbus fail(%d)\n", ret);
				return ret;
			}
			ret = pe50_get_adc(info, PE50_ADCCHAN_IBUS, (int *)&prev_ita_meas);
			if (ret < 0) {
				PE50_ERR("get ta measure cap fail(%d)\n", ret);
				return ret;
			}
		} else {
			ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
						     (int *)&data->ita_measure);
			if (ret < 0) {
				PE50_ERR("get ta cap fail(%d)\n", ret);
				return ret;
			}
			vbus = data->vta_measure;
			prev_ita_meas = data->ita_measure;
		}

		pwr_lmt = pe50_get_ita_pwr_lmt_by_vta(info, vta);
		data->ita_pwr_lmt = pwr_lmt;
		if (data->vta_setting < vta && pwr_lmt < data->ita_gap_per_vstep + prev_ita_meas) {
			PE50_INFO("ita_meas(%d) + ita_gap(%d) > pwr_lmt(%d)\n", prev_ita_meas,
				  data->ita_gap_per_vstep, pwr_lmt);
			return 0;
		}

		ret = pe50_hal_set_ta_cap(info->alg, vta, ita);
		if (ret < 0) {
			PE50_ERR("set ta cap fail(%d)\n", ret);
			return ret;
		}
		if (auth->vta_step < diff || data->state != PE50_ALGO_SS_DVCHG)
			msleep(desc->ta_blanking);

		if (!auth->support_meas_cap) {
			ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, (int *)&vbus);
			if (ret < 0) {
				PE50_ERR("get vbus fail(%d)\n", ret);
				return ret;
			}
			ret = pe50_get_adc(info, PE50_ADCCHAN_IBUS, (int *)&ita_meas);
			if (ret < 0) {
				PE50_ERR("get ta measure cap fail(%d)\n", ret);
				return ret;
			}
		} else {
			ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
						     (int *)&data->ita_measure);
			if (ret < 0) {
				PE50_ERR("get ta cap fail(%d)\n", ret);
				return ret;
			}
			vbus = data->vta_measure;
			ita_meas = data->ita_measure;
		}

		if (data->is_dvchg_en[PE50_DVCHG_MASTER]) {
			u32 d_ita = ita_meas - prev_ita_meas;

			/* learn how much ita rises per voltage step */
			if (d_ita && (int)ita_meas >= (int)prev_ita_meas && vta > data->vta_setting) {
				u32 steps = precise_div(max(vta, vbus) - data->vta_setting,
							auth->vta_step ? auth->vta_step : 1);
				u32 gap = steps ? precise_div(d_ita, steps) : 0;

				if (gap >= data->ita_gap_per_vstep) {
					u32 sum = 0, cnt = PE50_ITA_GAP_WINDOW_SIZE, i;

					data->ita_gap_window_idx =
						(data->ita_gap_window_idx + 1) % PE50_ITA_GAP_WINDOW_SIZE;
					data->ita_gaps[data->ita_gap_window_idx] = gap;
					for (i = 0; i < PE50_ITA_GAP_WINDOW_SIZE; i++) {
						sum += data->ita_gaps[i];
						cnt -= !data->ita_gaps[i];
					}
					data->ita_gap_per_vstep = cnt ? precise_div(sum, cnt) : 0;
				}
				PE50_INFO("ita gap(now,updated)=(%d,%d)\n", gap, data->ita_gap_per_vstep);
			}
			if (vta > data->vta_setting) {
				PE50_INFO("up v\n");
				if ((int)prev_ita_meas < (int)ita_meas &&
				    (int)(ita_meas - prev_ita_meas) >= (int)desc->min_ita_gap) {
					PE50_INFO("reset cnt param\n");
					data->stat_cnt = 0;
				} else {
					PE50_INFO("i stable or descend\n");
					if (++data->stat_cnt > desc->ita_stable_cnt) {
						data->stat_cnt = 0;
						data->ita_meas_lmt = percent(ita_meas, 119);
						PE50_INFO("update data->ita_meas_lmt:%dmA\n",
							  data->ita_meas_lmt);
					}
				}
			}
		}

		data->ita_gap_per_vstep = 0;
		data->vta_setting = vta;
		data->ita_setting = ita;

		ita_chk = min(percent(ita, 130), ita + 150);
		if (pe50_is_wireless_ta(data))
			ita_chk += auth->reserved0;
		if (ita_meas <= ita_chk)
			break;
		vta -= auth->vta_step;
		PE50_INFO("ita_meas %dmA over setting %dmA, keep tracking...\n", ita_meas, ita);
	}

	data->ita_measure = ita_meas;
	data->vta_measure = vbus;
	PE50_INFO("vta(set,meas):(%d,%d),ita(set,meas):(%d,%d)\n", vta, vbus, ita, ita_meas);
	return 0;
}

static int pe50_force_ta_cv(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_data *data = info->data;
	u32 vta, ita;
	int ret;

	PE50_DBG("++\n");
	ret = pe50_hal_set_vbusovp_alarm(info->alg, DVCHG1, data->vbusovp);
	if (ret < 0) {
		PE50_ERR("set vbusovp alarm fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure, (int *)&data->ita_measure);
	if (ret < 0) {
		PE50_ERR("get ta cap fail\n");
		*err = true;
		return ret;
	}
	ita = min(data->ita_measure, data->ita_setting);
	vta = min(data->vta_measure, (u32)data->ta_auth_data.vcap_max);
	ret = pe50_set_ta_cap_cv(info, vta, ita);
	if (ret < 0) {
		PE50_ERR("set ta cap fail\n");
		return ret;
	}
	data->force_ta_cv = true;
	return 0;
}

static int pe50_set_ta_cap_cc(struct pe50_algo_info *info, u32 vta, u32 ita)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_ta_auth_data *auth = &data->ta_auth_data;
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	bool compensated = false, is_cc = false, err = false;
	int vbat = 0, vbus = 0, ret;
	u32 pwr_lmt, vta_c, ita_chk;

	if (data->vta_setting == vta && data->ita_setting == ita &&
	    data->state != PE50_ALGO_INIT)
		return 0;

	for (;;) {
		if (atomic_read(&data->stop_algo)) {
			PE50_INFO("stop algo\n");
			pe50_stop(info, &sinfo);
			return -EIO;
		}
		pwr_lmt = pe50_get_ita_pwr_lmt_by_vta(info, vta);
		data->ita_pwr_lmt = pwr_lmt;
		if (pwr_lmt < ita) {
			PE50_INFO("ita(%d) > ita_pwr_lmt(%d)\n", ita, pwr_lmt);
			ita = pwr_lmt;
		}
		ret = pe50_hal_set_ta_cap(info->alg, vta, ita);
		if (ret < 0) {
			PE50_ERR("set ta cap fail(%d)\n", ret);
			return ret;
		}
		msleep(desc->ta_blanking);

		if (!data->is_dvchg_en[PE50_DVCHG_MASTER]) {
			data->vta_setting = vta;
			data->ita_setting = ita;
			PE50_INFO("vta,ita = (%d,%d)\n", vta, ita);
			ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
			if (ret < 0)
				PE50_ERR("get vbus fail(%d)\n", ret);
			else
				pe50_hal_set_vbusovp_alarm(info->alg, DVCHG1, vbus + 100);
			return 0;
		}

		ret = pe50_hal_is_ta_cc(info->alg, &is_cc);
		if (ret < 0) {
			PE50_ERR("get ta cc mode fail(%d)\n", ret);
			return ret;
		}
		ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
					     (int *)&data->ita_measure);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			return ret;
		}
		PE50_DBG("vta(set,meas,comp),ita(set,meas)=(%d,%d,%d),(%d,%d)\n", vta,
			 data->vta_measure, data->vta_comp, ita, data->ita_measure);

		if (is_cc) {
			vta_c = max(percent(data->vta_measure, 103), data->vta_measure + 200);
			if (compensated || vta <= vta_c) {
				data->vta_setting = vta;
				data->ita_setting = ita;
				PE50_INFO("vta,ita = (%d,%d)\n", vta, ita);
				ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
				if (ret < 0)
					PE50_ERR("get vbus fail(%d)\n", ret);
				else
					pe50_hal_set_vbusovp_alarm(info->alg, DVCHG1, vbus + 100);
				return 0;
			}
			data->vta_comp += vta_c - vta;
			vta = vta_c;
			compensated = true;
			continue;
		}

		if (vta >= (u32)auth->vcap_max) {
			PE50_ERR("vta(%d) over capability(%d)\n", vta, auth->vcap_max);
			pe50_stop(info, &sinfo);
			return -EIO;
		}
		if (pe50_is_hwerr_notified(info)) {
			PE50_ERR("H/W error notified\n");
			pe50_stop(info, &sinfo);
			return -EIO;
		}
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
		if (ret < 0) {
			PE50_ERR("get vbat fail(%d)\n", ret);
			return ret;
		}
		if ((u32)vbat >= data->vbat_cv) {
			/* the cell is full: do not wait for the TA to go to CV by itself */
			PE50_INFO("vbat(%d), decrease ita immediately\n", vbat);
			ita -= auth->ita_step;
			continue;
		}

		PE50_INFO("Not in cc mode\n");
		ita_chk = min(percent(data->ita_setting, 130), data->ita_setting + 150);
		if (ita_chk < data->ita_measure) {
			ret = pe50_force_ta_cv(info, &err);
			if (ret < 0) {
				pe50_stop(info, &sinfo);
				return -EIO;
			}
			return 0;
		}
		vta += auth->vta_step;
		data->vta_comp += auth->vta_step;
		if (vta >= (u32)auth->vcap_max)
			vta = auth->vcap_max;
		compensated = true;
	}
}

/* choose the weight by which the TA must be above the battery for @ita */
static int pe50_set_ta_cap_cc_by_cali_vta(struct pe50_algo_info *info, u32 ita)
{
	struct pe50_algo_data *data = info->data;
	u32 vta, ita_ch, vmeas;
	int vbat = 0, ret;

	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		PE50_ERR("get cali vta fail(%d)\n", ret);
		return ret;
	}
	ita_ch = ita;
	if (data->is_swchg_en)
		ita_ch -= data->aicr_setting;
	vta = vbat + precise_div((u64)ita_ch * data->r_sw * 2, 1000);
	vta = data->vta_comp + data->vbus_cali + percent(vta, pe50_protect_weight(info)) +
	      precise_div((u64)data->r_cable_by_swchg * ita, 1000);

	if (data->is_dvchg_en[PE50_DVCHG_MASTER]) {
		ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
					     (int *)&data->ita_measure);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			PE50_ERR("get cali vta fail(%d)\n", ret);
			return ret;
		}
		vmeas = max(percent(data->vta_measure, 103), data->vta_measure + 200);
		if (vta <= vmeas && vmeas != vta) {
			data->vta_comp += vmeas - vta;
			PE50_DBG("comp,add=(%d,%d)\n", data->vta_comp, vmeas - vta);
		}
		vta = max(vta, vmeas);
	}
	vta = min(vta, (u32)data->ta_auth_data.vcap_max);
	return pe50_set_ta_cap_cc(info, vta, ita);
}

/* ---------------------------------------------------------- measurements */

static int pe50_dump_charging_info(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	int vbus = 0, ibus_m = 0, ibus_s = 0, ibus_m_only = 0, ibus_s_only = 0, ibus_sw = 0, vbat = 0, ibat = 0, vsys = 0, tbat = 0;
	int vout_m = 0, vout_s = 0, ret;
	u32 soc = 0;

	ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
	if (ret < 0)
		PE50_ERR("get vbus fail(%d)\n", ret);

	if (data->is_dvchg_en[PE50_DVCHG_MASTER]) {
		ret = pe50_hal_get_adc(info->alg, DVCHG1, PE50_ADCCHAN_IBUS, &ibus_m);
		if (ret < 0) {
			PE50_ERR("get %s ibus fail\n", "master");
			ibus_m = 0;
		}
	}
	if (data->is_dvchg_en[PE50_DVCHG_SLAVE]) {
		ret = pe50_hal_get_adc(info->alg, DVCHG2, PE50_ADCCHAN_IBUS, &ibus_s);
		if (ret < 0) {
			PE50_ERR("get %s ibus fail\n", "slave");
			ibus_s = 0;
		}
	}
	ibus_m_only = ibus_m;
	ibus_s_only = ibus_s;
	ibus_m += ibus_s;
	if (data->is_dvchg_en[2]) {
		ret = pe50_hal_get_adc(info->alg, DVCHG2, PE50_ADCCHAN_IBUS, &ibus_s);
		if (ret >= 0)
			ibus_m += ibus_s;
		else
			PE50_ERR("get %s ibus fail\n", "slave");
	}
	data->tat_ibus = ibus_m;
	if (data->is_swchg_en) {
		ret = pe50_hal_get_adc(info->alg, CHG1, PE50_ADCCHAN_IBUS, &ibus_sw);
		if (ret < 0)
			PE50_ERR("get swchg ibus fail\n");
	}

	ret = pe50_hal_get_adc(info->alg, DVCHG1, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0)
		PE50_ERR("get vbat fail\n");
	ret = pe50_get_adc(info, PE50_ADCCHAN_IBAT, &ibat);
	if (ret < 0)
		PE50_ERR("get ibat fail\n");

	if (!data->ta_auth_data.support_meas_cap) {
		ret = pe50_hal_get_adc(info->alg, DVCHG1, PE50_ADCCHAN_VBUS, (int *)&data->vta_measure);
		if (ret < 0)
			PE50_ERR("get vbus fail(%d)\n", ret);
		ret = pe50_get_adc(info, PE50_ADCCHAN_IBUS, (int *)&data->ita_measure);
		if (ret < 0)
			PE50_ERR("get ta measure cap fail(%d)\n", ret);
	} else {
		ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
					     (int *)&data->ita_measure);
		if (ret < 0)
			PE50_ERR("get ta cap fail(%d)\n", ret);
	}

	if (data->is_dvchg_en[PE50_DVCHG_MASTER])
		pe50_hal_get_adc(info->alg, DVCHG1, PE50_ADCCHAN_VOUT, &vout_m);
	if (data->is_dvchg_en[PE50_DVCHG_SLAVE])
		pe50_hal_get_adc(info->alg, DVCHG2, PE50_ADCCHAN_VOUT, &vout_s);
	if (pe50_hal_get_adc(info->alg, CHG1, PE50_ADCCHAN_VSYS, &vsys) < 0)
		PE50_ERR("get vsys from swchg fail\n");
	pe50_hal_get_adc(info->alg, DVCHG1, PE50_ADCCHAN_TBAT, &tbat);
	if (pe50_hal_get_soc(info->alg, &soc) < 0)
		PE50_ERR("get soc fail\n");

	PE50_INFO("vbus,ibus(master,slave,sw),vbat,ibat=%d,(%d,%d,%d),%d,%d\n", vbus, ibus_m_only,
		  ibus_s_only, ibus_sw, vbat, ibat);
	PE50_INFO("vta,ita(set,meas)=(%d,%d),(%d,%d),force_cv=%d\n", data->vta_setting,
		  data->vta_measure, data->ita_setting, data->ita_measure, data->force_ta_cv);
	PE50_INFO("vout(master,slave)=(%d,%d)\n", vout_m, vout_s);
	PE50_INFO("[PE5] %d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", vbus, ibus_m_only, ibus_s_only,
		  ibus_m, vbat, ibat, tbat, vsys, soc, vout_m, vout_s);
	return 0;
}

/* average of 12 samples without the extremes: r_sw, r_bat and r_cable */
static int pe50_algo_cal_r_info_with_ta_cap(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	u32 r_sw_max = 0, r_bat_max = 0, r_cable_max = 0;
	u32 r_sw_min = 0, r_bat_min = 0, r_cable_min = 0;
	int vta = 0, ita = 0, vbus = 0, ibus = 0, vout = 0, vbat = 0, ibat = 0;
	u32 r_sw, r_bat, r_cable, cnt = 12, i = 0;
	int ret;

	data->r_sw = 0;
	data->r_bat = 0;
	data->r_cable = 0;

	while (cnt) {
		if (atomic_read(&data->stop_algo)) {
			PE50_INFO("stop algo\n");
			pe50_stop(info, &sinfo);
			return -EIO;
		}
		if (data->ta_auth_data.support_meas_cap) {
			ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
						     (int *)&data->ita_measure);
			if (ret < 0) {
				PE50_ERR("get ta cap fail(%d)\n", ret);
				*err = true;
				goto fail;
			}
			vta = data->vta_measure;
			ita = data->ita_measure;
		}
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
		if (ret < 0) {
			PE50_ERR("get vbus fail(%d)\n", ret);
			goto fail;
		}
		ret = pe50_get_adc(info, PE50_ADCCHAN_IBUS, &ibus);
		if (ret < 0) {
			PE50_ERR("get ibus fail(%d)\n", ret);
			goto fail;
		}
		ret = pe50_get_adc(info, PE50_ADCCHAN_VOUT, &vout);
		if (ret < 0) {
			PE50_ERR("get vout fail(%d)\n", ret);
			goto fail;
		}
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
		if (ret < 0) {
			PE50_ERR("get vbat fail(%d)\n", ret);
			goto fail;
		}
		/* the battery current is not sampled here: r_sw and r_bat stay at their floor */
		ibat = 0;
		PE50_DBG("vta:%d,ita:%d,vbus:%d,ibus:%d,vout:%d,vbat:%d,ibat:%d\n", vta, ita, vbus,
			 ibus, vout, vbat, ibat);

		if (!ita) {
			PE50_ERR("ita == 0 fail\n");
			*err = true;
			ret = -EINVAL;
			goto fail;
		}
		if ((ita < 251 || data->auto_test_ibusucp) && (data->notify & BIT(EVT_IBUSUCP_FALL))) {
			if (desc->dv2_ab_retry_cnt < 5)
				desc->dv2_ab_dev[5] = 1;
			PE50_ERR("DV2_IBUS_UCP=%d dv2_ab_retry_cnt=%d", desc->dv2_ab_dev[5],
				 desc->dv2_ab_retry_cnt);
			PE50_ERR("ibus ucp occured, retry pe50");
			pe50_stop(info, &sinfo);
			return -EIO;
		}
		if ((u32)ita < data->idvchg_term && data->vbat_cv <= (u32)vbat) {
			PE50_INFO("finish PE5.0 charging\n");
			return -EINVAL;
		}

		if (!ibat) {
			r_sw = desc->rsw_min;
			r_bat = 0;
		} else {
			r_bat = min_t(u32, precise_div((u64)abs(vbat - (int)data->zcv) * 1000, abs(ibat)),
				      desc->ircmp_rbat);
			r_sw = max_t(u32, precise_div((u64)abs(vout - vbat) * 1000, abs(ibat)),
				     desc->rsw_min);
		}
		r_cable = precise_div((u64)abs(vta - data->vbus_cali - vbus) * 1000, abs(ita));
		PE50_INFO("r_sw:%d, r_bat:%d, r_cable:%d\n", r_sw, r_bat, r_cable);

		if (cnt == 12) {
			r_sw_max = r_sw_min = r_sw;
			r_bat_max = r_bat_min = r_bat;
			r_cable_max = r_cable_min = r_cable;
		} else {
			r_sw_max = max(r_sw_max, r_sw);
			r_bat_max = max(r_bat_max, r_bat);
			r_cable_max = max(r_cable_max, r_cable);
			r_sw_min = min(r_sw_min, r_sw);
			r_bat_min = min(r_bat_min, r_bat);
			r_cable_min = min(r_cable_min, r_cable);
		}
		data->r_bat += r_bat;
		data->r_sw += r_sw;
		data->r_cable += r_cable;
		i++;
		cnt--;
	}
	data->r_bat = precise_div(data->r_bat - r_bat_max - r_bat_min, 10);
	data->r_sw = precise_div(data->r_sw - r_sw_max - r_sw_min, 10);
	data->r_cable = precise_div(data->r_cable - r_cable_max - r_cable_min, 10);
	data->r_total = data->r_sw + data->r_bat + data->r_cable;
	PE50_INFO("end:r_sw:%d, r_bat:%d, r_cable:%d r_total:%d\n", data->r_sw, data->r_bat,
		  data->r_cable, data->r_total);
	return 0;
fail:
	PE50_ERR("get r info fail(%d)\n", ret);
	return ret;
}

/* input current limit chosen by the measured cable resistance */
static int pe50_select_ita_lmt_by_r(struct pe50_algo_info *info, bool dual)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	const u32 *ita_lvl = dual ? desc->ita_level_dual : desc->ita_level;
	const u32 *r_lvl = dual ? desc->rcable_level_dual : desc->rcable_level;
	u32 ita, lmt;
	int i;

	if (!data->ta_auth_data.support_meas_cap || pe50_is_wireless_ta(data)) {
		ita = ita_lvl[0];
	} else {
		for (i = 0; i < PE50_RCABLE_MAX; i++)
			if (data->r_cable <= r_lvl[i])
				break;
		if (i == PE50_RCABLE_MAX) {
			PE50_ERR("r_cable(%d) too worse\n", data->r_cable);
			return -EINVAL;
		}
		ita = ita_lvl[i];
		PE50_ERR("r_cable: %d\n", data->r_cable);
	}
	PE50_INFO("ita limited by r = %d\n", ita);

	data->ita_lmt = min_t(u32, ita, data->ta_auth_data.ita_max);
	data->ita_pwr_lmt = pe50_get_ita_pwr_lmt_by_vta(info, data->vta_setting);
	if (data->adapter_name) {
		PE50_INFO("adapter_name:%s\n", data->adapter_name);
		if (pe50_is_wireless_ta(data))
			data->ita_lmt = min(data->ita_lmt, desc->wireless_curlmt);
	}
	lmt = pe50_get_ita_lmt(info);
	PE50_INFO("data->ita_lmt:%d ita_pwr_lmt:%d ita_lmt:%d\n", data->ita_lmt, data->ita_pwr_lmt,
		  lmt);
	if (lmt < data->idvchg_term) {
		PE50_ERR("ita_lmt(%d) < dvchg_term(%d)\n", lmt, data->idvchg_term);
		return -EINVAL;
	}
	return 0;
}

/* pick the FFC set for the battery temperature and the ibat step for the battery voltage */
static u32 pe50_ffc_select(struct pe50_algo_info *info, int vbat, int tbat)
{
	struct pe50_algo_desc *desc = info->desc;
	const struct pe50_ffc_set *mint = &desc->ffc_mint, *lt = &desc->ffc_lt, *norm = &desc->ffc_normal;
	bool mint_ok = mint->vbat[0] && mint->ibat[0];
	bool lt_ok = lt->vbat[0] && lt->ibat[0];
	bool norm_ok = norm->vbat[0] && norm->ibat[0];
	const struct pe50_ffc_set *sel = NULL;
	u32 ibat;

	if (!desc->allow_mint_ffc) {
		if (!lt_ok || tbat > 34) {
			if (norm_ok && tbat > 34)
				sel = norm;
		} else {
			sel = lt;
		}
	} else if (mint_ok && tbat < desc->dv2_ffc_temp_level_def[0]) {
		sel = mint;
	} else if (lt_ok && tbat >= desc->dv2_ffc_temp_level_def[0] &&
		   tbat <= desc->dv2_ffc_temp_level_def[1]) {
		sel = lt;
	} else if (norm_ok && tbat > desc->dv2_ffc_temp_level_def[1]) {
		sel = norm;
	}
	if (sel) {
		desc->ffc = *sel;
		PE50_INFO("FFC(%d %d %d %d %d)\n", desc->ffc.vbat[0], desc->ffc.vbat[1],
			  desc->ffc.vbat[2], desc->ffc.vbat[3], desc->ffc.vbat[4]);
	}

	/* ibat steps with a 50mV hysteresis on the way down */
	if (desc->ffc.vbat[0] - desc->ffc_gap_lo < vbat) {
		if (vbat < desc->ffc.vbat[1] - desc->ffc_gap_hi) {
			ibat = desc->ffc.ibat[1];
			desc->ffc_gap_lo = 50;
			desc->ffc_gap_hi = 0;
		} else {
			ibat = desc->ffc.ibat[2];
			desc->ffc_gap_hi = 50;
		}
	} else {
		ibat = desc->ffc.ibat[0];
		desc->ffc_gap_lo = 0;
	}
	return ibat;
}

/* every limit on the input current of the TA, the lowest wins */
static u32 pe50_get_ita_lmt(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct tran_device *sc;
	union com_propval sc_type = {}, sc_power = {};
	bool wl = pe50_is_wireless_ta(data);
	int vbat[3] = {}, vbat_avg, tbat = 35, bypass, i, ret;
	u32 org = data->ita_lmt, ita, lmt;
	/* amount of ita taken away per level, twice as much with two dvchg */
	int mult = data->tried_dual_dvchg ? 2 : 1;
	const int *tm_cur = wl ? desc->wireless_tmachine_sel_curlmt : desc->tmachine_sel_curlmt;
	const int *tb_cur = wl ? desc->wireless_tbat_curlmt : desc->tbat_curlmt;
	const int *tp_cur = wl ? desc->wireless_tpcb_curlmt : desc->tpcb_curlmt;

	mutex_lock(&data->ext_lock);

	lmt = org;
	if (data->thermal_ita_lmt >= 0)
		lmt = min_t(u32, lmt, data->thermal_ita_lmt);
	if (data->ita_pwr_lmt && lmt >= data->ita_pwr_lmt)
		lmt = data->ita_pwr_lmt;

	if (desc->sys_power_curlmt[data->tsys_power_level] > 0)
		lmt = min_t(u32, lmt, desc->sys_power_curlmt[data->tsys_power_level]);

	lmt = min_t(int, lmt, (int)org - desc->tta_curlmt[data->tta_level] * mult);
	lmt = min_t(int, lmt, (int)org - desc->tdvchg_curlmt[data->tdvchg_level] * mult);
	lmt = min_t(int, lmt, (int)org - tb_cur[data->tbat_level] * mult);
	lmt = min_t(int, lmt, (int)org - tp_cur[data->tpcb_level] * mult);
	if (tm_cur[data->tmachine_level] > 0)
		lmt = min_t(int, lmt, (int)org - tm_cur[data->tmachine_level] * mult);

	/* vbat averaged over three samples selects the FFC step */
	for (i = 0; i < 3; i++) {
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat[i]);
		if (ret < 0) {
			PE50_ERR("__dv2_get_ita_lmt get vbat fail so(%d)\n", ret);
			vbat[i] = desc->ffc.vbat[0];
		}
	}
	vbat_avg = (vbat[0] + vbat[1] + vbat[2]) / 3;
	ret = pe50_hal_get_adc(info->alg, DVCHG1, PE50_ADCCHAN_TBAT, &tbat);
	if (ret < 0) {
		PE50_ERR("get tbat fail(%d)\n", ret);
		tbat = 35;
	}
	lmt = min(lmt, pe50_ffc_select(info, vbat_avg, tbat));

	if (pe50_lcd_on && data->state == PE50_ALGO_CC_CV) {
		lmt = min(lmt, desc->lcd_on_ita);
		PE50_INFO("ita = %d,lcd_on_ita = %d,pe50_lcd_on = %d\n", lmt, desc->lcd_on_ita,
			  pe50_lcd_on);
	}

	/* smart charging / ai charging scale the limit in the CC_CV state */
	bypass = pe5_hal_get_bypass_energy(info->alg);
	if ((bypass == 50 || bypass == 30) && data->state == PE50_ALGO_CC_CV) {
		lmt = min(lmt, data->ita_lmt * bypass / 100);
	} else {
		sc = tran_get_by_name("smart_charging");
		if (IS_ERR_OR_NULL(sc)) {
			if (chr_get_debug_level() > 2)
				pr_err("%s: get smartchg_dev fail\n", __func__);
		} else {
			tran_dev_get_prop(sc, (enum tran_common_prop)TRAN_PROP_SC_TYPE, &sc_type);
			tran_dev_get_prop(sc, (enum tran_common_prop)TRAN_PROP_SC_POWER, &sc_power);
			if (sc_power.intval > 0 && data->state == PE50_ALGO_CC_CV)
				lmt = min(lmt, data->ita_lmt * sc_power.intval / 100);
		}
	}

	/* a limit of 0 means "none" for the two measured ones */
	if (data->ita_meas_lmt && lmt >= (u32)data->ita_meas_lmt)
		lmt = data->ita_meas_lmt;
	if (data->dyn_r_cable && lmt >= (u32)data->dyn_r_cable)
		lmt = data->dyn_r_cable;

	ita = max(lmt, desc->idvchg_pps_term);
	ita = max(ita, data->ita_lmt * 5 / 100 + data->idvchg_term);

	PE50_INFO("ita(org,tta,tbat,tdvchg,tpcb,prlmt,throt,ita_meas,dynamic_r_cable,tmachine,dynamic_sys_power)=%d(%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d)\n",
		  ita, data->ita_lmt, desc->tta_curlmt[data->tta_level],
		  tb_cur[data->tbat_level], desc->tdvchg_curlmt[data->tdvchg_level],
		  tp_cur[data->tpcb_level], data->ita_pwr_lmt, data->thermal_ita_lmt,
		  data->ita_meas_lmt, data->dyn_r_cable, tm_cur[data->tmachine_level],
		  desc->sys_power_curlmt[data->tsys_power_level]);
	mutex_unlock(&data->ext_lock);
	return ita;
}

/* ------------------------------------------------------ swchg / dvchg cap */

static void pe50_init_algo_data(struct pe50_algo_info *info);

static int pe50_earily_restart(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	int ret;

	if (!data->is_dvchg_exist[PE50_DVCHG_SLAVE]) {
		ret = -ENODEV;
		goto slave_fail;
	}
	ret = pe50_enable_dvchg_slave(info, false);
	if (ret < 0) {
slave_fail:
		PE50_ERR("disable slave dvchg fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_enable_dvchg_master(info, false);
	if (ret < 0) {
		PE50_ERR("disable master dvchg fail(%d)\n", ret);
		return ret;
	}
	if (data->ta_auth_data.support_cc) {
		ret = pe50_set_ta_cap_cc(info, data->vta_init, data->ita_init);
		if (ret < 0) {
			PE50_ERR("set ta cap fail(%d)\n", ret);
			return ret;
		}
	}
	ret = pe50_enable_ta_charging(info, false, data->vta_init, data->ita_init);
	if (ret < 0) {
		PE50_ERR("disable ta charging fail(%d)\n", ret);
		return ret;
	}
	pe50_init_algo_data(info);
	return 0;
}

static void pe50_init_algo_data(struct pe50_algo_info *info);

static int pe50_set_swchg_cap(struct pe50_algo_info *info, u32 aicr)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	int vbus = 0, vbat = 0, ret;
	u32 ichg;

	if (data->aicr_setting != aicr) {
		ret = pe50_hal_set_aicr(info->alg, CHG1, aicr);
		if (ret < 0) {
			PE50_ERR("set aicr fail(%d)\n", ret);
			return ret;
		}
		data->aicr_setting = aicr;
	}
	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
	if (ret < 0) {
		PE50_ERR("get vbus fail(%d)\n", ret);
		return ret;
	}
	/* ichg follows what the aicr can deliver at the vbat/vbus ratio (efficiency 90%) */
	ichg = vbat ? precise_div((u64)percent(vbus * aicr, 90), vbat) : 0;
	ichg = min(ichg, desc->swchg_ichg);
	if (ichg != data->ichg_setting) {
		ret = pe50_hal_set_ichg(info->alg, CHG1, ichg);
		if (ret < 0) {
			PE50_ERR("set_ichg fail(%d)\n", ret);
			return ret;
		}
		data->ichg_setting = ichg;
		PE50_INFO("AICR = %d, ICHG = %d\n", aicr, ichg);
	}
	return 0;
}

static int pe50_check_swchg_off(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 aicr = data->aicr_setting;
	int vbat = 0, ret;

	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		return ret;
	}
	if (!data->is_swchg_en)
		return 0;
	if ((u32)vbat < desc->swchg_off_vbat &&
	    desc->tswchg_curlmt[data->tswchg_level] < 1 && aicr <= data->aicr_lmt)
		return 0;

	PE50_INFO("vbat(%d),swchg_off_vbat(%d),aicr_lmt(%d)\n", vbat, desc->swchg_off_vbat,
		  data->aicr_lmt);
	if ((u32)vbat >= desc->swchg_off_vbat)
		aicr -= desc->swchg_aicr_ss_step;
	aicr = min(aicr, data->aicr_lmt);
	if (aicr < desc->swchg_aicr_ss_init)
		aicr = 0;
	ret = pe50_set_ta_cap_cc_by_cali_vta(info, data->ita_setting + aicr - data->aicr_setting);
	if (ret < 0) {
		PE50_ERR("set ta cap fail(%d)\n", ret);
		*err = true;
		return ret;
	}
	if (aicr < desc->swchg_aicr_ss_init)
		return pe50_enable_swchg_charging(info, false);
	return pe50_set_swchg_cap(info, aicr);
}

static int pe50_check_force_ta_cv(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_data *data = info->data;
	int vbat = 0, ret;

	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		return ret;
	}
	if ((u32)vbat <= info->desc->force_ta_cv_vbat - 1U || data->is_swchg_en)
		return 0;
	ret = pe50_force_ta_cv(info, err);
	if (ret < 0)
		PE50_ERR("force ta cv fail(%d)\n", ret);
	return ret < 0 ? ret : 0;
}

static int pe50_check_slave_dvchg_off(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	int ret;

	data->idvchg_cc = desc->ita_level[0] - desc->swchg_aicr;
	data->idvchg_term = desc->idvchg_term;
	data->tried_dual_dvchg = false;
	if (!data->is_dvchg_exist[PE50_DVCHG_SLAVE]) {
		ret = -ENODEV;
		goto fail;
	}
	ret = pe50_enable_dvchg_slave(info, false);
	if (ret < 0) {
fail:
		PE50_ERR("disable slave dvchg fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_select_ita_lmt_by_r(info, false);
	if (ret < 0) {
		PE50_ERR("select dvchg ita lmt fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_set_dvchg_protection(info, false);
	if (ret < 0)
		PE50_ERR("dvchg protection fail(%d)\n", ret);
	return ret < 0 ? ret : 0;
}

/* ------------------------------------------------------------ safety checks */

static bool pe50_check_ta_status(struct pe50_algo_info *info, struct pe50_stop_info *sinfo)
{
	struct pe50_algo_data *data = info->data;
	struct pe50_ta_status sta = {};
	int ret;

	if (!data->ta_auth_data.support_status)
		return info->desc->allow_not_check_ta_status;
	ret = pe50_hal_get_ta_status(info->alg, &sta);
	if (ret < 0) {
		PE50_ERR("get ta status fail(%d)\n", ret);
		sinfo->hardreset = true;
		return false;
	}
	PE50_INFO("temp = %d, (OVP,OCP,OTP) = (%d,%d,%d)\n", sta.temperature, sta.ovp, sta.ocp,
		  sta.otp);
	if (sta.ocp || sta.otp || sta.ovp) {
		sinfo->hardreset = true;
		return false;
	}
	return true;
}

static bool pe50_check_dvchg_vbusovp(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	int vbus = 0, ret, i;
	u32 ita = data->ita_setting, vbusovp;
	static const enum chg_idx idx[] = { DVCHG1, DVCHG2, DVCHG2 };

	if (data->is_swchg_en)
		ita -= data->aicr_setting;
	vbusovp = percent(percent(info->desc->vbat_cv + precise_div((u64)ita * data->r_sw * 2, 1000),
				  pe50_protect_weight(info)), 110);
	vbusovp = min(vbusovp, data->vbusovp);

	for (i = 0; i < 3; i++) {
		if (!data->is_dvchg_en[i])
			continue;
		ret = pe50_hal_get_adc(info->alg, idx[i], PE50_ADCCHAN_VBUS, &vbus);
		if (ret < 0) {
			PE50_ERR("get vbus fail(%d)\n", ret);
			return false;
		}
		PE50_INFO("(%s)vbus(%dmV), vbusovp(%dmV)\n", i < 2 ? pe50_dvchg_role_name[i] : NULL,
			  vbus, vbusovp);
		if ((u32)vbus > vbusovp) {
			PE50_ERR("(%s)vbus(%dmV) > vbusovp(%dmV)\n",
				 pe50_dvchg_role_name[min(i, 1)], vbus, vbusovp);
			return false;
		}
	}
	return true;
}

static bool pe50_check_dvchg_ibusocp(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	static const enum chg_idx idx[] = { DVCHG1, DVCHG2, DVCHG2 };
	int ibus, acc = 0, ret, i;
	u32 ita, ibusocp;
	bool dual = data->is_dvchg_en[PE50_DVCHG_SLAVE];

	if (!data->is_dvchg_en[PE50_DVCHG_MASTER])
		return true;
	ita = data->ita_setting;
	if (data->is_swchg_en)
		ita -= data->aicr_setting;
	if (dual)
		ita = precise_div(ita, 2);
	ibusocp = percent(ita, dual ? 126 : 116);

	for (i = 0; i < 3; i++) {
		if (!data->is_dvchg_en[i])
			continue;
		if (pe50_hal_get_adc_accuracy(info->alg, idx[i], PE50_ADCCHAN_IBUS, &acc) < 0)
			acc = 0;
		ret = pe50_hal_get_adc(info->alg, idx[i], PE50_ADCCHAN_IBUS, &ibus);
		if (ret < 0) {
			PE50_ERR("get ibus fail(%d)\n", ret);
			return false;
		}
		PE50_INFO("(%s)ibus(%d+-%dmA), ibusocp(%dmA)\n", i < 2 ? pe50_dvchg_role_name[i] : NULL,
			  ibus, acc, ibusocp);
		if (ibus > acc)
			ibus -= acc;
		if ((u32)ibus > ibusocp) {
			PE50_ERR("(%s)ibus(%dmA) > ibusocp(%dmA)\n",
				 pe50_dvchg_role_name[min(i, 1)], ibus, ibusocp);
			return false;
		}
	}
	return true;
}

static bool pe50_check_ta_ibusocp(struct pe50_algo_info *info, struct pe50_stop_info *sinfo)
{
	struct pe50_algo_data *data = info->data;
	u32 itaocp;
	int ret;

	if (!data->ta_auth_data.support_meas_cap || pe50_is_wireless_ta(data))
		return true;
	ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
				     (int *)&data->ita_measure);
	if (ret < 0) {
		PE50_ERR("get ta cap fail(%d)\n", ret);
		sinfo->hardreset = true;
		return false;
	}
	itaocp = percent(data->ita_setting, 130);
	PE50_INFO("ita(%dmA), itaocp(%dmA)\n", data->ita_measure, itaocp);
	if (itaocp < data->ita_measure) {
		PE50_ERR("ita(%dmA) > itaocp(%dmA)\n", data->ita_measure, itaocp);
		if (!pe50_check_dvchg_ibusocp(info)) {
			sinfo->hardreset = true;
			return false;
		}
	}
	return true;
}

/*
 * One temperature against one level table.  The level moves up when the
 * temperature crosses the next boundary and comes back down once it is
 * recovery_area below; a level that has no current limit is skipped.
 */
static bool pe50_check_thermal_level(struct pe50_algo_info *info, struct pe50_thermal_desc *t)
{
	const int *def = t->level_def, *lmt = t->curlmt;
	int temp = t->temp, rec = t->recovery_area;
	enum pe50_thermal_level new_level;

	if (def[8] <= temp) {
		if (lmt[8] == 0)
			return true;
		PE50_ERR("%s(%d) is over max(%d)\n", t->name, temp, def[8]);
		goto fail;
	}
	if (temp <= def[0]) {
		if (lmt[0] == 0)
			return true;
		PE50_ERR("%s(%d) is under min(%d)\n", t->name, temp, def[0]);
		goto fail;
	}

	switch (*t->level) {
	case PE50_THERMAL_COLD:
		if (temp < rec + def[1])
			goto out;
		new_level = PE50_THERMAL_VERY_COOL;
		break;
	case PE50_THERMAL_VERY_COOL:
		if (temp >= rec + def[2]) {
			new_level = PE50_THERMAL_COOL;
		} else {
			if (def[1] < temp || lmt[1] < 1)
				goto out;
			new_level = PE50_THERMAL_COLD;
		}
		break;
	case PE50_THERMAL_COOL:
		if (temp >= rec + def[3]) {
			new_level = PE50_THERMAL_NORMAL;
		} else {
			if (def[2] < temp || lmt[2] < 1)
				goto out;
			new_level = PE50_THERMAL_VERY_COOL;
		}
		break;
	case PE50_THERMAL_NORMAL:
		if (temp >= def[5] && lmt[5] >= 1) {
			new_level = PE50_THERMAL_WARM;
		} else {
			if (def[3] < temp || lmt[3] < 1)
				goto out;
			new_level = PE50_THERMAL_COOL;
		}
		break;
	case PE50_THERMAL_WARM:
		if (temp <= def[5] - rec) {
			new_level = PE50_THERMAL_NORMAL;
		} else {
			if (temp < def[6] || lmt[6] < 1)
				goto out;
			new_level = PE50_THERMAL_VERY_WARM;
		}
		break;
	case PE50_THERMAL_VERY_WARM:
		if (temp <= def[6] - rec) {
			new_level = PE50_THERMAL_WARM;
		} else {
			if (temp < def[7] || lmt[7] < 1)
				goto out;
			new_level = PE50_THERMAL_HOT;
		}
		break;
	case PE50_THERMAL_HOT:
		if (def[7] - rec < temp)
			goto out;
		new_level = PE50_THERMAL_VERY_WARM;
		break;
	default:
		PE50_ERR("NO SUCH STATE\n");
		return false;
	}
	*t->level = new_level;
out:
	PE50_INFO("%s(%d,%d)\n", t->name, temp, *t->level);
	return true;
fail:
	if (!strcmp(t->name, "tbat"))
		info->desc->dv2_ab_dev[0] = 1;
	PE50_INFO("DV2_TBAT=%d", info->desc->dv2_ab_dev[0]);
	return false;
}

static bool pe50_check_tbat_level(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	bool wl = pe50_is_wireless_ta(data);
	struct pe50_thermal_desc t = {
		.name = "tbat",
		.level = &data->tbat_level,
		.level_def = wl ? desc->wireless_tbat_level_def : desc->tbat_level_def,
		.curlmt = wl ? desc->wireless_tbat_curlmt : desc->tbat_curlmt,
		.recovery_area = desc->tbat_recovery_area,
	};
	int ret;

	ret = pe50_hal_get_adc(info->alg, DVCHG1, PE50_ADCCHAN_TBAT, &t.temp);
	if (ret < 0) {
		PE50_ERR("get tbat fail(%d)\n", ret);
		return false;
	}
	return pe50_check_thermal_level(info, &t);
}

static bool pe50_check_vbatovp(struct pe50_algo_info *info)
{
	int vbat = 0, ret;
	u32 vbatovp = percent(info->desc->ircmp_vclamp + info->desc->vbat_cv, 110);

	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		return false;
	}
	PE50_INFO("vbat(%dmV), vbatovp(%dmV)\n", vbat, vbatovp);
	if ((u32)vbat <= vbatovp)
		return true;
	PE50_ERR("vbat(%dmV) > vbatovp(%dmV)\n", vbat, vbatovp);
	return false;
}

static bool pe50_check_tta_level(struct pe50_algo_info *info, struct pe50_stop_info *sinfo)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_thermal_desc t = {
		.name = "tta",
		.level = &data->tta_level,
		.level_def = desc->tta_level_def,
		.curlmt = desc->tta_curlmt,
		.recovery_area = desc->tta_recovery_area,
	};
	struct pe50_ta_status sta = {};
	int ret;

	if (!data->ta_auth_data.support_status)
		return desc->allow_not_check_ta_status;
	ret = pe50_hal_get_ta_status(info->alg, &sta);
	if (ret < 0) {
		PE50_ERR("get tta fail(%d)\n", ret);
		sinfo->hardreset = true;
		return false;
	}
	t.temp = sta.temperature ? sta.temperature : 25;
	return pe50_check_thermal_level(info, &t);
}

static bool pe50_check_tdvchg_level(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	static const enum chg_idx idx[] = { DVCHG1, DVCHG2, DVCHG2 };
	char name[16];
	struct pe50_thermal_desc t = {
		.name = name,
		.level = &data->tdvchg_level,
		.level_def = desc->tdvchg_level_def,
		.curlmt = desc->tdvchg_curlmt,
		.recovery_area = desc->tdvchg_recovery_area,
	};
	int i, ret;

	for (i = 0; i < 3; i++) {
		if (!data->is_dvchg_en[i])
			continue;
		ret = pe50_hal_get_adc(info->alg, idx[i], PE50_ADCCHAN_TCHG, &t.temp);
		if (ret < 0) {
			PE50_ERR("get tdvchg fail(%d)\n", ret);
			return false;
		}
		snprintf(name, sizeof(name), "tdvchg_%s", i < 2 ? pe50_dvchg_role_name[i] : "");
		if (!pe50_check_thermal_level(info, &t))
			return false;
	}
	return true;
}

static bool pe50_check_tswchg_level(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_thermal_desc t = {
		.name = "tswchg",
		.level = &data->tswchg_level,
		.level_def = desc->tswchg_level_def,
		.curlmt = desc->tswchg_curlmt,
		.recovery_area = desc->tswchg_recovery_area,
	};
	int ret;

	if (!data->is_swchg_en)
		return true;
	ret = pe50_hal_get_adc(info->alg, CHG1, PE50_ADCCHAN_TCHG, &t.temp);
	if (ret < 0) {
		PE50_ERR("get tswchg fail(%d)\n", ret);
		return false;
	}
	if (!pe50_check_thermal_level(info, &t))
		return false;
	data->aicr_lmt = min_t(u32, data->aicr_lmt,
			       data->aicr_init_lmt - desc->tswchg_curlmt[data->tswchg_level]);
	return true;
}

static bool pe50_check_tpcb_level(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	bool wl = pe50_is_wireless_ta(data);
	struct pe50_thermal_desc t = {
		.name = "tpcb",
		.level = &data->tpcb_level,
		.level_def = wl ? desc->wireless_tpcb_level_def : desc->tpcb_level_def,
		.curlmt = wl ? desc->wireless_tpcb_curlmt : desc->tpcb_curlmt,
		.recovery_area = desc->tpcb_recovery_area,
	};
	int temp = thermal_get_ap_ntc_temp();

	if (temp == -127) {
		PE50_ERR("get tpcb fail(%d)\n", temp);
		return false;
	}
	t.temp = temp / 1000;
	PE50_ERR("tpcb %d\n", t.temp);
	return pe50_check_thermal_level(info, &t);
}

/* the cable resistance measured while charging limits ita for rfc adapters */
static bool pe50_check_dynamic_r_cable_level(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	const u32 *ita_lvl, *r_lvl;
	int en_num, i;

	if (!data->adapter_name || strcmp(data->adapter_name, "rfc_adapter") ||
	    data->state != PE50_ALGO_CC_CV)
		return true;
	en_num = data->is_dvchg_en[0] + data->is_dvchg_en[1] + data->is_dvchg_en[2];
	if (en_num < 2) {
		ita_lvl = desc->ita_level;
		r_lvl = desc->rcable_level;
	} else {
		ita_lvl = desc->ita_level_dual;
		r_lvl = desc->rcable_level_dual;
	}
	for (i = 0; i < PE50_RCABLE_MAX; i++)
		if (data->dyn_r_cable_raw <= r_lvl[i])
			break;
	if (i == PE50_RCABLE_MAX) {
		PE50_ERR("dynamic_r_cable:%d, too worse\n", data->dyn_r_cable_raw);
		return false;
	}
	data->dyn_r_cable = ita_lvl[i];
	PE50_INFO("dynamic_r_cable:%d,dvchg_en_num=%d\n", data->dyn_r_cable_raw, en_num);
	return true;
}

static bool pe50_check_tran_flags(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;

	PE50_INFO("data->pe50_ai_discharger:%d state:%d\n", data->ai_disable, data->state);
	return !(data->ai_disable == 1 && data->state != PE50_ALGO_STOP);
}

/* after the full power time is over the TA power limit drops to the lower figure */
static bool pe50_check_charging_duration(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;

	if (data->charging_time.tv_sec > (long)data->ta_auth_data.reserved1 && data->pe50_over_power &&
	    !data->full_power_flag) {
		data->full_power_flag = true;
		data->ita_pwr_lmt = pe50_get_ita_pwr_lmt_by_vta(info, data->vta_setting);
		PE50_INFO("check run time, now run time:%lld > full_power_run_time:%d\n",
			  (long long)data->charging_time.tv_sec, data->ta_auth_data.reserved1);
	}
	return true;
}

/* ----------------------------------------------------------- notify handlers */

static void pe50_plugout_state_reset(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;

	PE50_DBG("++\n");
	data->ta_ready = false;
	data->run_once = false;
	data->ta_auth_data.pdp = 0;
	desc->dv2_ab_retry_cnt = 0;
	desc->dv2_ab_dev[0] = 0;
	desc->dv2_ab_dev[1] = 0;
	desc->ffc_gap_hi = 0;
	desc->ffc_gap_lo = 0;
	pe50_hal_reset_param(info->alg);
}

static int pe50_notify_detach_hdlr(struct pe50_algo_info *info)
{
	struct pe50_stop_info sinfo = {};

	PE50_INFO("++\n");
	pe50_plugout_state_reset(info);
	pe50_stop(info, &sinfo);
	return 0;
}

static int pe50_notify_hardreset_hdlr(struct pe50_algo_info *info)
{
	struct pe50_stop_info sinfo = {};

	PE50_INFO("++\n");
	if (info->data->rfc_dcp_ta == 0) {
		PE50_INFO("%s:++ PD hard reset rfc_dcp_ta=%d\n", __func__, 0);
		pe50_plugout_state_reset(info);
		pe50_stop(info, &sinfo);
	} else {
		PE50_INFO("%s:++ rfc_dcp_ta=%d\n", __func__, info->data->rfc_dcp_ta);
	}
	return 0;
}

static int pe50_notify_hwerr_hdlr(struct pe50_algo_info *info)
{
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };

	PE50_INFO("++\n");
	pe50_stop(info, &sinfo);
	return 0;
}

static int pe50_notify_ibusucpf_hdlr(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	int ibus = 0, ret;

	if (data->ignore_ibusucpf) {
		PE50_INFO("ignore ibusucpf\n");
		data->ignore_ibusucpf = false;
		return 0;
	}
	if (!data->is_dvchg_en[PE50_DVCHG_MASTER]) {
		PE50_INFO("master dvchg is off\n");
		return 0;
	}
	ret = pe50_get_adc(info, PE50_ADCCHAN_IBUS, &ibus);
	if (ret < 0) {
		PE50_ERR("get dvchg ibus fail(%d)\n", ret);
	} else {
		if (desc->dv2_ab_retry_cnt < 5)
			desc->dv2_ab_dev[5] = 1;
		PE50_ERR("DV2_IBUS_UCP=%d dv2_ab_retry_cnt=%d", desc->dv2_ab_dev[5],
			 desc->dv2_ab_retry_cnt);
		if (ibus >= 250 && !data->auto_test_ibusucp) {
			PE50_INFO("recheck ibus and it is not ucp\n");
			return 0;
		}
		PE50_ERR("ibus(%d) < recheck(%d) or pe50_auto_test_ibusucp is true(%d)\n", ibus, 250,
			 data->auto_test_ibusucp);
	}
	PE50_INFO("++\n");
	pe50_stop(info, &sinfo);
	return 0;
}

static int pe50_notify_vbatovp_alarm_hdlr(struct pe50_algo_info *info)
{
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	int ret;

	if (info->data->state == PE50_ALGO_STOP)
		return 0;
	PE50_INFO("++\n");
	ret = pe50_hal_reset_vbatovp_alarm(info->alg, DVCHG1);
	if (ret < 0) {
		PE50_ERR("reset vbatovp alarm fail(%d)\n", ret);
		pe50_stop(info, &sinfo);
	}
	return 0;
}

static int pe50_notify_vbusovp_alarm_hdlr(struct pe50_algo_info *info)
{
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	int ret;

	if (info->data->state == PE50_ALGO_STOP)
		return 0;
	PE50_INFO("++\n");
	ret = pe50_hal_reset_vbusovp_alarm(info->alg, DVCHG1);
	if (ret < 0) {
		PE50_ERR("reset vbusovp alarm fail(%d)\n", ret);
		pe50_stop(info, &sinfo);
	}
	return 0;
}

/* handlers by event number; pre = before the state machine, post = after it */
static int (* const pe50_notify_pre_hdlr[EVT_MAX])(struct pe50_algo_info *) = {
	[EVT_DETACH] = pe50_notify_detach_hdlr,
	[EVT_HARDRESET] = pe50_notify_hardreset_hdlr,
	[EVT_VBUSOVP] = pe50_notify_hwerr_hdlr,
	[EVT_IBUSOCP] = pe50_notify_hwerr_hdlr,
	[EVT_IBUSUCP_FALL] = pe50_notify_ibusucpf_hdlr,
	[EVT_VBATOVP] = pe50_notify_hwerr_hdlr,
	[EVT_IBATOCP] = pe50_notify_hwerr_hdlr,
	[EVT_VOUTOVP] = pe50_notify_hwerr_hdlr,
	[EVT_VDROVP] = pe50_notify_hwerr_hdlr,
	[EVT_VBATOVP_ALARM] = pe50_notify_vbatovp_alarm_hdlr,
};

static int (* const pe50_notify_post_hdlr[EVT_MAX])(struct pe50_algo_info *) = {
	[EVT_DETACH] = pe50_notify_detach_hdlr,
	[EVT_HARDRESET] = pe50_notify_hardreset_hdlr,
	[EVT_VBUSOVP] = pe50_notify_hwerr_hdlr,
	[EVT_IBUSOCP] = pe50_notify_hwerr_hdlr,
	[EVT_IBUSUCP_FALL] = pe50_notify_ibusucpf_hdlr,
	[EVT_VBATOVP] = pe50_notify_hwerr_hdlr,
	[EVT_IBATOCP] = pe50_notify_hwerr_hdlr,
	[EVT_VOUTOVP] = pe50_notify_hwerr_hdlr,
	[EVT_VDROVP] = pe50_notify_hwerr_hdlr,
	[EVT_VBATOVP_ALARM] = pe50_notify_vbatovp_alarm_hdlr,
	[EVT_VBUSOVP_ALARM] = pe50_notify_vbusovp_alarm_hdlr,
};

static void pe50_handle_notify_evt(struct pe50_algo_info *info,
				   int (* const hdlr[])(struct pe50_algo_info *), int last)
{
	struct pe50_algo_data *data = info->data;
	int evt;

	mutex_lock(&data->notify_lock);
	PE50_DBG("0x%08X\n", data->notify);
	for (evt = PE50_NOTIFY_EVT_FIRST; evt <= last; evt++) {
		if (!(data->notify & BIT(evt)) || !hdlr[evt])
			continue;
		data->notify &= ~BIT(evt);
		mutex_unlock(&data->notify_lock);
		hdlr[evt](info);
		mutex_lock(&data->notify_lock);
	}
	mutex_unlock(&data->notify_lock);
}

/* ------------------------------------------------------- per cycle bookkeeping */

/* ibat * rbat compensation of the battery voltage limit */
static void pe50_calculate_vbat_ircmp(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 ircmp, vclamp = desc->ircmp_vclamp, v;
	int ibat = 0, ret;

	if (!data->is_dvchg_en[PE50_DVCHG_MASTER]) {
		data->vbat_ircmp = 0;
		return;
	}
	ret = pe50_get_adc(info, PE50_ADCCHAN_IBAT, &ibat);
	if (ret < 0) {
		PE50_ERR("get ibat fail(%d)\n", ret);
		return;
	}
	ircmp = max(precise_div((u64)data->r_bat * ibat, 1000), vclamp);
	v = ircmp;
	if (data->state == PE50_ALGO_CC_CV)
		v = min(ircmp, data->vbat_ircmp);
	data->vbat_ircmp = min(vclamp, v);
	PE50_INFO("vbat_ircmp(vclamp,ibat,rbat)=%d(%d,%d,%d)\n", data->vbat_ircmp, vclamp, ibat,
		  data->r_bat);
}

static void pe50_select_vbat_cv(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 cv = desc->vbat_cv, new_cv;
	int ret;

	mutex_lock(&data->ext_lock);
	if (data->cv_limit > 0)
		cv = min_t(u32, cv, data->cv_limit);
	data->vbat_cv_no_ircmp = cv;
	new_cv = data->vbat_ircmp + cv;
	if (new_cv != data->vbat_cv) {
		ret = pe50_hal_set_vbatovp_alarm(info->alg, DVCHG1, new_cv);
		if (ret < 0) {
			PE50_ERR("set vbatovp alarm fail(%d)\n", ret);
		} else {
			data->vbat_cv = new_cv;
			data->cv_lower_bound = new_cv - 50;
		}
	}
	PE50_INFO("vbat_cv(org,limit,no_ircmp,low_bound)=%d(%d,%d,%d,%d)\n", data->vbat_cv,
		  desc->vbat_cv, data->cv_limit, data->vbat_cv_no_ircmp, data->cv_lower_bound);
	mutex_unlock(&data->ext_lock);
}

/* 12 back to back samples of the dynamic cable resistance / system power */
static void pe50_dynamic_cal_info(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	int vta, ita, vbus = 0, ibus = 0, vbat = 0, ibat = 0, i, ret;
	u32 r, p, r_sum = 0, p_sum = 0, r_max = 0, r_min = 0, p_max = 0, p_min = 0;

	for (i = 0; i < 12; i++) {
		if (pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus) < 0 ||
		    pe50_get_adc(info, PE50_ADCCHAN_IBUS, &ibus) < 0 ||
		    pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat) < 0 ||
		    pe50_get_adc(info, PE50_ADCCHAN_IBAT, &ibat) < 0) {
			PE50_ERR("cal meas info failed:%d\n", -EIO);
			return;
		}
		if (data->ta_auth_data.support_meas_cap) {
			ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
						     (int *)&data->ita_measure);
			if (ret < 0) {
				PE50_ERR("get ta cap fail(%d)\n", ret);
				return;
			}
			vta = data->vta_measure;
			ita = data->ita_measure;
			if (!ita) {
				PE50_ERR("ita == 0 fail\n");
				return;
			}
			if ((u32)ita < data->idvchg_term) {
				PE50_INFO("check r_cable finish pe50 charging\n");
				return;
			}
			r = precise_div((u64)abs(vta - data->vbus_cali - vbus) * 1000, abs(ita));
		} else {
			r = 0;
		}
		p = max(1, (int)percent(vbus * ibus / 1000, 98) - (int)(ibat * vbat / 1000));
		PE50_INFO("dynamic r_cable:%d, sys_power:%d\n", r, p);
		if (!i) {
			r_max = r_min = r;
			p_max = p_min = p;
		} else {
			r_max = max(r_max, r);
			r_min = min(r_min, r);
			p_max = max(p_max, p);
			p_min = min(p_min, p);
		}
		r_sum += r;
		p_sum += p;
	}
	data->dyn_r_cable_raw = precise_div(r_sum - r_max - r_min, 10);
	data->dyn_sys_power = precise_div(p_sum - p_max - p_min, 10);
	PE50_INFO("dynamic_r_cable:%d, dynamic_sys_power:%d\n", data->dyn_r_cable_raw,
		  data->dyn_sys_power);
}

/* (re)initialise everything the algorithm keeps between runs */
static void pe50_init_algo_data(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 ita_max = data->ta_auth_data.ita_max, v;
	const char *name;

	tran_auto_test_set_property(PE50_AUTO_TEST_RFC_PROP, 2);

	data->ita_pwr_lmt = 0;
	v = min(desc->ita_level[0], ita_max);
	data->ita_lmt = v;
	data->idvchg_ss_init = min(max(data->idvchg_ss_init, (u32)data->ta_auth_data.ita_min), v);
	data->idvchg_cc = desc->ita_level[0] - desc->swchg_aicr;
	data->idvchg_term = desc->idvchg_term;
	data->is_swchg_en = false;
	data->is_dvchg_en[PE50_DVCHG_MASTER] = false;
	data->is_dvchg_en[PE50_DVCHG_SLAVE] = false;
	data->ignore_ibusucpf = false;
	data->force_ta_cv = false;
	data->vta_stuck = false;
	data->err_retry_cnt = 0;

	data->vta_init = max(data->ta_auth_data.vta_min, 5300);
	data->vta_setting = data->vta_init;
	data->ita_init = min(ita_max, 3000U);
	data->ita_setting = data->ita_init;

	data->ichg_setting = 0;
	data->aicr_setting = 0;
	data->full_power_flag = false;
	data->is_vbat_over_cv = false;
	data->zcv = 0;
	memset(data->ita_gaps, 0, sizeof(data->ita_gaps));
	data->ita_gap_per_vstep = 0;
	data->ita_gap_window_idx = 0;

	data->vbat_cv = desc->vbat_cv;
	data->vbat_cv_no_ircmp = desc->vbat_cv;
	data->vta_comp = 0;
	data->cv_lower_bound = desc->vbat_cv - 50;
	data->r_bat = desc->ircmp_rbat;
	data->r_sw = desc->rsw_min;
	data->r_cable = desc->rcable_level[0];
	data->r_cable_by_swchg = desc->rcable_level[0];
	data->tbat_level = PE50_THERMAL_NORMAL;
	data->tta_level = PE50_THERMAL_NORMAL;
	data->tdvchg_level = PE50_THERMAL_NORMAL;
	data->tswchg_level = PE50_THERMAL_NORMAL;
	data->tpcb_level = PE50_THERMAL_NORMAL;
	data->tmachine_level = PE50_THERMAL_NORMAL;
	data->tsys_power_level = PE50_THERMAL_NORMAL;
	desc->ffc_gap_lo = 0;
	desc->ffc_gap_hi = 0;
	data->stat_cnt = 0;
	data->ita_meas_lmt = 0;
	data->dyn_r_cable = 0;
	data->dyn_r_cable_raw = 0;
	data->dyn_sys_power = 0;

	name = pe50_hal_get_adapter_name(info->alg);
	data->adapter_name = name;
	if (name && !strcmp(name, "pd_adapter")) {
		data->pe50_over_power = false;
		data->idvchg_term = desc->idvchg_term;
		PE50_INFO("PPS idvchg_term=%d idvchg_pps_term=%d\n", data->idvchg_term,
			  desc->idvchg_pps_term);
	} else if (name && !strcmp(name, "wireless_adapter")) {
		data->idvchg_term = desc->wireless_term;
		data->pe50_over_power = false;
		PE50_INFO("Wireless idvchg_term=%d idvchg_wireless_term=%d\n", data->idvchg_term,
			  desc->wireless_term);
	} else if (name) {
		data->pe50_over_power = data->ta_auth_data.pdp <= desc->project_power;
		PE50_INFO("RFC idvchg_term=%d idvchg_pps_term=%d, pe50_over_power:%d, auth_data->vta_max:%d, auth_data->ita_max:%d, desc->project_power:%d\n",
			  data->idvchg_term, desc->idvchg_pps_term, data->pe50_over_power,
			  data->ta_auth_data.vta_max, data->ta_auth_data.ita_max, desc->project_power);
	} else {
		PE50_INFO("NULL RFC idvchg_term=%d idvchg_pps_term=%d\n", data->idvchg_term,
			  desc->idvchg_pps_term);
	}
	if (name)
		PE50_INFO("hal_adapter_name:%s\n", name);

	data->state = PE50_ALGO_INIT;
	data->run_once = true;
	mutex_lock(&data->notify_lock);
	data->notify = 0;
	mutex_unlock(&data->notify_lock);
	data->stime = ktime_get_boottime();
}

/* -------------------------------------------------------------- state machine */

static int pe50_get_ta_meas(struct pe50_algo_info *info, u32 *vta, u32 *ita)
{
	struct pe50_algo_data *data = info->data;
	int vbus = 0, ret;

	if (data->ta_auth_data.support_meas_cap) {
		ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
					     (int *)&data->ita_measure);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			return ret;
		}
	} else {
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
		if (ret < 0)
			return ret;
		data->vta_measure = vbus;
		ret = pe50_get_adc(info, PE50_ADCCHAN_IBUS, (int *)&data->ita_measure);
		if (ret < 0)
			return ret;
	}
	*vta = data->vta_measure;
	*ita = data->ita_measure;
	return 0;
}

/* ita ramp used by the soft start and the CC state, depends on the battery voltage */
static u32 pe50_ss_step(struct pe50_algo_info *info, int vbat)
{
	struct pe50_algo_desc *desc = info->desc;

	if ((u32)vbat >= desc->idvchg_ss_step2_vbat)
		return desc->idvchg_ss_step2;
	if ((u32)vbat >= desc->idvchg_ss_step1_vbat)
		return desc->idvchg_ss_step1;
	return desc->idvchg_ss_step;
}

/*
 * INIT with a TA that only offers constant voltage.  Reads the resting battery
 * voltage, brings the TA to the voltage the battery needs (VBUS/VOUT based),
 * averages ten vta / vbus / ita samples for the vbus calibration and the
 * foreign object check, enables the dvchg and ramps the voltage up 21 times.
 */
static int pe50_algo_init_with_ta_cv(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_ta_auth_data *auth = &data->ta_auth_data;
	struct pe50_hal *hal = info->alg->driver_hal_data;
	u64 vta_sum = 0, vbus_sum = 0, ita_sum = 0, vbat_sum = 0;
	int vbus = 0, vout = 0, vbat = 0, cnt, ret;
	u32 vta, vta_avg, vbus_avg, ita_avg;
	bool lowerr, wl = pe50_is_wireless_ta(data);

	PE50_DBG("++\n");
	ret = pe50_enable_ta_charging(info, true, data->vta_init, data->ita_init);
	if (ret < 0) {
		PE50_ERR("enable ta charge fail(%d)\n", ret);
		*err = true;
		return ret;
	}

	for (cnt = 0; cnt < 10; cnt++) {
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
		if (ret < 0)
			goto get_vbus_fail;
		vbat_sum += vbat;
	}
	data->zcv = precise_div(vbat_sum, 10);
	PE50_INFO("avg(vbat):(%d)\n", data->zcv);
	if (data->zcv >= desc->start_vbat_max) {
		PE50_INFO("finish PE5.0, vbat(%d) > %d\n", data->zcv, desc->start_vbat_max);
		return -EINVAL;
	}

	if (wl) {
		/* any failure here leaves the algorithm in INIT, it is retried */
		if (desc->wireless_en_dual) {
			ret = pe50_enable_special_function(info->alg, HVDIVCHG1, 3);
			if (ret < 0)
				PE50_ERR("set hvchg function fail(%d)\n", ret);
		}
		ret = charger_dev_set_input_current(hal->chgs[0], 300000);
		if (ret >= 0)
			ret = charger_dev_set_charging_current(hal->chgs[0], 800000);
		if (ret < 0) {
			PE50_ERR("set aicr fail(%d)\n", ret);
			return 0;
		}
		ret = charger_dev_enable(hal->chgs[0], true);
		if (ret < 0) {
			PE50_ERR("enable charger fail\n");
			return 0;
		}
		if (!desc->wireless_en_dual) {
			ret = pe50_set_ta_cap_cv(info, 9000, 1000);
			if (ret < 0) {
				PE50_ERR("set ta cap fail(%d)\n", ret);
				return 0;
			}
		} else {
			ret = pe50_set_ta_cap_cv(info, 9500, 1000);
			if (ret < 0) {
				PE50_ERR("set ta cap fail(%d)\n", ret);
				return 0;
			}
			ret = pe50_hal_sync_ta_volt(info->alg, 10000);
			if (ret < 0)
				PE50_ERR("set ta cap fail(%d)\n", ret);
		}
	} else {
		ret = pe50_hal_enable_hz(info->alg, CHG1, true);
		if (ret < 0) {
			PE50_ERR("set swchg hz fail(%d)\n", ret);
			return ret;
		}
		ret = pe50_hal_sync_ta_volt(info->alg, 9500);
		if (ret < 0)
			PE50_ERR("set ta cap fail(%d)\n", ret);
	}
	msleep(500);

	ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
	if (ret < 0)
		goto get_vbus_fail;
	if (!wl) {
		ret = pe50_hal_sync_ta_volt(info->alg, vbus);
		if (ret < 0 && ret != -EOPNOTSUPP) {
			PE50_ERR("sync ta setting fail(%d)\n", ret);
			return ret;
		}
	}
	ret = pe50_get_adc(info, PE50_ADCCHAN_VOUT, &vout);
	if (ret < 0) {
		PE50_ERR("get vout fail(%d)\n", ret);
		return ret;
	}
	if (wl)
		pe50_enable_special_function(info->alg, HVDIVCHG1, 4);

	vta = percent(vout, pe50_protect_weight(info));
	ret = pe50_set_ta_cap_cv(info, vta, data->idvchg_ss_init);
	if (ret < 0) {
		PE50_ERR("set ta cap fail(%d)\n", ret);
		return ret;
	}

	if (wl) {
		if (pe50_is_wireless_online() != 0) {
			cnt = 50;
			do {
				msleep(200);
				ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
							     (int *)&data->ita_measure);
				if (ret < 0) {
					PE50_ERR("get ta cap fail(%d)\n", ret);
					return ret;
				}
				PE50_INFO("vout=%d vta=%d vbus=%d wireless_cnt=%d\n", vout, vta,
					  data->vta_measure, cnt);
				if (!cnt || abs((int)vta - (int)data->vta_measure) < 600)
					goto calibrated;
				if (data->vta_measure < 2500 || data->ai_disable == 1) {
					PE50_ERR("vbus is too low\n");
					return -EINVAL;
				}
				cnt--;
			} while (pe50_is_wireless_online() != 0);
		}
		PE50_ERR("wireless already plug out\n");
		return -EINVAL;
	}

	cnt = 40;
	for (;;) {
		ret = pe50_hal_is_vbuslowerr(info->alg, DVCHG1, &lowerr);
		if (ret < 0) {
			PE50_ERR("get vbuslowerr fail(%d)\n", ret);
			return ret;
		}
		if (!lowerr || cnt < 2 || data->vta_limited_by_vbat)
			break;
		ret = pe50_set_ta_cap_cv(info, data->vta_setting + auth->vta_step,
					 data->idvchg_ss_init);
		if (ret < 0) {
			PE50_ERR("set ta cap fail(%d)\n", ret);
			return ret;
		}
		cnt--;
		if (data->ai_disable == 1) {
			PE50_ERR("aicharger disable pe50\n");
			return -EINVAL;
		}
	}

	/* a TA with measurement capability gets the vbus calibration */
	for (cnt = 0; cnt < 10 && auth->support_meas_cap; cnt++) {
		ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
					     (int *)&data->ita_measure);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			*err = true;
			return ret;
		}
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
		if (ret < 0)
			goto get_vbus_fail;
		vbus_sum += vbus;
		ita_sum += data->ita_measure;
		vta_sum += data->vta_measure;
	}
	if (auth->support_meas_cap) {
		vta_avg = precise_div(vta_sum, 10);
		vbus_avg = precise_div(vbus_sum, 10);
		ita_avg = precise_div(ita_sum, 10);
		data->vbus_cali = (int)vta_avg - (int)vbus_avg;
		PE50_INFO("avg(ita,vta,vbus):(%d,%d,%d), vbus_cali:%d\n", ita_avg, vta_avg,
			  vbus_avg, data->vbus_cali);
		if (abs(data->vbus_cali) >= 501) {
			PE50_ERR("vbus cali (%d) > (%d)\n", data->vbus_cali, 500);
			return -EINVAL;
		}
		if (ita_avg > desc->ifod_threshold) {
			PE50_ERR("foreign object detected, ita(%d) > (%d)\n", ita_avg,
				 desc->ifod_threshold);
			return -EINVAL;
		}
	}
calibrated:
	ret = pe50_set_dvchg_charging(info, true);
	if (ret < 0) {
		PE50_ERR("en dvchg fail\n");
		return ret;
	}

	/* up to 21 voltage steps until the dvchg takes more than 800mA */
	for (cnt = 0; cnt < 21 && !wl; cnt++) {
		if (data->ai_disable == 1) {
			PE50_ERR("aicharger disable pe50\n");
			return -EINVAL;
		}
		ret = pe50_get_ta_meas(info, &vta_avg, &ita_avg);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			return ret;
		}
		PE50_INFO("vat(%d) ita_measure(%d) vta_measure(%d) cnt(%d)\n", vta,
			  data->ita_measure, data->vta_measure, cnt);
		if (data->ita_measure > 800)
			break;
		ret = pe50_set_ta_cap_cv(info, data->vta_setting + auth->vta_step,
					 data->idvchg_ss_init);
		if (ret < 0) {
			PE50_ERR("set ta cap fail(%d)\n", ret);
			return ret;
		}
		msleep(50);
	}
	if (!wl) {
		ret = pe50_get_ta_meas(info, &vta_avg, &ita_avg);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			*err = auth->support_meas_cap;
			return ret;
		}
	}
	if (IS_ERR_OR_NULL(info->psy)) {
		PE50_ERR("retry to get info->psy\n");
		info->psy = devm_power_supply_get_by_phandle(info->dev, "charger");
	}
	power_supply_changed(info->psy);
	data->err_retry_cnt = 0;
	data->state = PE50_ALGO_MEASURE_R;
	return 0;
get_vbus_fail:
	PE50_ERR("get vbus fail(%d)\n", ret);
	return ret;
}

/*
 * INIT with a TA that has a constant current mode: calibrate with the swchg as a
 * load (two input current steps give r_cable), then bring up the dvchg.
 */
/* twelve vbus/ibus samples, the largest and the smallest one are dropped */
static int pe50_rcable_sample(struct pe50_algo_info *info, const char *tag, u32 *vsum, u32 *isum)
{
	int vbus, ibus, vmax = 0, vmin = 0, imax = 0, imin = 0, cnt, ret;
	int vs = 0, is = 0;

	for (cnt = 12; cnt > 0; cnt--) {
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
		if (ret < 0)
			return ret;
		ret = pe50_get_adc(info, PE50_ADCCHAN_IBUS, &ibus);
		if (ret < 0)
			return ret;
		if (cnt == 12) {
			vmax = vmin = vbus;
			imax = imin = ibus;
		} else {
			vmax = max(vmax, vbus);
			imax = max(imax, ibus);
			vmin = min(vmin, vbus);
			imin = min(imin, ibus);
		}
		vs += vbus;
		is += ibus;
		PE50_INFO("vbus=%d ibus=%d vbus(max,min)=(%d,%d) ibus(max,min)=(%d,%d) vbus%s=%d ibus%s=%d",
			  vbus, ibus, vmax, vmin, imax, imin, tag, vs, tag, is);
	}
	*vsum = vs - vmin - vmax;
	*isum = is - imin - imax;
	return 0;
}

static int pe50_calculate_rcable_by_swchg(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	u32 aicr, ichg, v1, i1, v2, i2;
	int ret, dv, di;

	ret = pe50_hal_get_aicr(info->alg, CHG1, &aicr);
	if (ret < 0) {
		PE50_ERR("get aicr fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_hal_get_ichg(info->alg, CHG1, &ichg);
	if (ret < 0) {
		PE50_ERR("get ichg fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_hal_set_aicr(info->alg, CHG1, 300);
	if (ret < 0)
		goto aicr_fail;
	ret = pe50_hal_set_ichg(info->alg, CHG1, 3000);
	if (ret < 0) {
		PE50_ERR("set ichg fail(%d)\n", ret);
		return ret;
	}
	pe50_hal_enable_charging(info->alg, CHG1, true);
	ret = pe50_rcable_sample(info, "1", &v1, &i1);
	if (ret < 0)
		return ret;
	ret = pe50_hal_set_aicr(info->alg, CHG1, 400);
	if (ret < 0)
		goto aicr_fail;
	ret = pe50_rcable_sample(info, "2", &v2, &i2);
	if (ret < 0)
		return ret;
	v1 = precise_div(v1, 10);
	i1 = precise_div(i1, 10);
	v2 = precise_div(v2, 10);
	i2 = precise_div(i2, 10);
	dv = abs((int)v2 - (int)v1);
	di = abs((int)i2 - (int)i1);
	data->r_cable_by_swchg = di ? precise_div((u64)dv * 1000, di) : 0;
	pe50_hal_enable_charging(info->alg, CHG1, false);
	ret = pe50_hal_set_aicr(info->alg, CHG1, aicr);
	if (ret < 0)
		goto aicr_fail;
	ret = pe50_hal_set_ichg(info->alg, CHG1, ichg);
	if (ret < 0) {
		PE50_ERR("set ichg fail(%d)\n", ret);
		return ret;
	}
	return 0;
aicr_fail:
	PE50_ERR("set aicr fail(%d)\n", ret);
	return ret;
}

static int pe50_algo_init_with_ta_cc(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u64 vta_sum = 0, vbus_sum = 0, ita_sum = 0, vbat_sum = 0;
	int vbus = 0, vbat = 0, ret, cnt;
	u32 ita_avg, vta_avg, vbus_avg;

	PE50_DBG("++\n");
	ret = pe50_enable_ta_charging(info, true, data->vta_init, data->ita_init);
	if (ret < 0) {
		PE50_ERR("enable ta charging fail(%d)\n", ret);
		*err = true;
		return ret;
	}
	/* battery voltage at rest */
	for (cnt = 0; cnt < 10; cnt++) {
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
		if (ret < 0)
			goto get_vbus_fail;
		vbat_sum += vbat;
	}
	data->zcv = precise_div(vbat_sum, 10);
	if (data->zcv > desc->start_vbat_max) {
		PE50_INFO("finish PE5.0, vbat(%d) > %d\n", data->zcv, desc->start_vbat_max);
		return -EINVAL;
	}
	ret = pe50_hal_set_aicr(info->alg, CHG1, 500);
	if (ret < 0) {
		/* the algorithm stays in INIT and is retried */
		PE50_ERR("set aicr fail(%d)\n", ret);
		return 0;
	}
	ret = pe50_set_ta_cap_cv(info, 8000, 1000);
	if (ret < 0) {
		PE50_ERR("set ta cap fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_calculate_rcable_by_swchg(info);
	if (ret < 0)
		PE50_ERR("calculate rcable by swchg fail(%d)\n", ret);

	ret = pe50_hal_enable_hz(info->alg, CHG1, true);
	if (ret < 0) {
		PE50_ERR("set swchg hz fail(%d)\n", ret);
		return ret;
	}
	msleep(500);
	ret = pe50_set_ta_cap_cc_by_cali_vta(info, data->idvchg_ss_init);
	if (ret < 0) {
		PE50_ERR("set ta cap by algo fail(%d)\n", ret);
		*err = true;
		return ret;
	}
	for (cnt = 0; cnt < 10; cnt++) {
		ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
					     (int *)&data->ita_measure);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			*err = true;
			return ret;
		}
		ret = pe50_get_adc(info, PE50_ADCCHAN_VBUS, &vbus);
		if (ret < 0)
			goto get_vbus_fail;
		vbus_sum += vbus;
		ita_sum += data->ita_measure;
		vta_sum += data->vta_measure;
	}
	vta_avg = precise_div(vta_sum, 10);
	vbus_avg = precise_div(vbus_sum, 10);
	ita_avg = precise_div(ita_sum, 10);
	data->vbus_cali = (int)vta_avg - (int)vbus_avg;
	PE50_INFO("avg(ita,vta,vbus,vbat):(%d, %d, %d, %d), vbus cali:%d\n", ita_avg, vta_avg,
		  vbus_avg, data->zcv, data->vbus_cali);
	if (abs(data->vbus_cali) >= 501) {
		PE50_ERR("vbus cali (%d) > (%d)\n", data->vbus_cali, 500);
		return -EINVAL;
	}
	if (ita_avg > desc->ifod_threshold) {
		PE50_ERR("foreign object detected, ita(%d) > (%d)\n", ita_avg, desc->ifod_threshold);
		return -EINVAL;
	}
	ret = pe50_set_dvchg_charging(info, true);
	if (ret < 0) {
		PE50_ERR("en dvchg fail\n");
		return ret;
	}
	ret = pe50_set_ta_cap_cc_by_cali_vta(info, data->idvchg_ss_init);
	if (ret < 0) {
		PE50_ERR("set ta cap by algo fail(%d)\n", ret);
		*err = true;
		return ret;
	}
	data->err_retry_cnt = 0;
	data->state = PE50_ALGO_MEASURE_R;
	return 0;
get_vbus_fail:
	PE50_ERR("get vbus fail(%d)\n", ret);
	return ret;
}

static u32 pe50_get_idvchg_lmt(struct pe50_algo_info *info);

/*
 * MEASURE_R with a constant current TA.  Errors that only need another
 * measurement bump err_retry_cnt and stay in this state.
 */
static int pe50_algo_measure_r_with_ta_cc(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_data *data = info->data;
	struct pe50_algo_desc *desc = info->desc;
	u32 rcable_retry_level = (data->is_dvchg_exist[PE50_DVCHG_SLAVE] &&
				  !data->tried_dual_dvchg) ?
				 desc->rcable_level_dual[0] : desc->rcable_level[0];
	u32 ita, idvchg_lmt;
	int ret;

	PE50_DBG("++\n");
	ret = pe50_algo_cal_r_info_with_ta_cap(info, err);
	if (ret < 0)
		goto retry;
	if (data->r_cable > rcable_retry_level && data->err_retry_cnt < 3) {
		PE50_INFO("rcable(%d) is worse than normal\n", data->r_cable);
		goto retry;
	}
	PE50_INFO("avg_r(sw,bat,cable):(%d,%d,%d), r_total:%d\n", data->r_sw, data->r_bat,
		  data->r_cable, data->r_total);

	/* If haven't tried dual dvchg, try it once */
	if (data->is_dvchg_exist[PE50_DVCHG_SLAVE] && !data->tried_dual_dvchg &&
	    !data->is_dvchg_en[PE50_DVCHG_SLAVE]) {
		PE50_INFO("try dual dvchg\n");
		data->tried_dual_dvchg = true;
		data->idvchg_term = desc->idvchg_term << 1;
		data->idvchg_cc = desc->ita_level_dual[0] - desc->swchg_aicr;
		ret = pe50_select_ita_lmt_by_r(info, true);
		if (ret < 0) {
			PE50_ERR("select dual dvchg ita lmt fail(%d)\n", ret);
			goto single_select;
		}
		idvchg_lmt = pe50_get_idvchg_lmt(info);
		if (idvchg_lmt < data->idvchg_term) {
			PE50_ERR("idvchg_lmt(%d) < 2 * idvchg_term(%d)\n", idvchg_lmt,
				 data->idvchg_term);
			goto single_select;
		}
		ret = pe50_enable_dvchg_master(info, false);
		if (ret < 0) {
			PE50_ERR("disable master dvchg fail(%d)\n", ret);
			goto restart;
		}
		data->ignore_ibusucpf = true;
		ret = pe50_set_dvchg_protection(info, true);
		if (ret < 0) {
			PE50_ERR("set dual dvchg protection fail(%d)\n", ret);
			goto restart;
		}
		ret = pe50_enable_dvchg_slave(info, true);
		if (ret < 0) {
			PE50_ERR("en slave dvchg fail(%d)\n", ret);
			goto restart;
		}
		ita = min(max(data->idvchg_term, data->ita_setting), idvchg_lmt);
		ret = pe50_set_ta_cap_cc_by_cali_vta(info, ita);
		if (ret < 0) {
			PE50_ERR("set ta cap fail(%d)\n", ret);
			*err = true;
			return ret;
		}
		ret = pe50_enable_dvchg_master(info, true);
		if (ret < 0) {
			PE50_ERR("en master dvchg fail(%d)\n", ret);
			goto restart;
		}
		goto ss_dvchg;
restart:
		ret = pe50_earily_restart(info);
		if (ret < 0)
			PE50_ERR("earily restart fail(%d)\n", ret);
		return ret < 0 ? ret : 0;
	}
single_select:
	data->idvchg_term = desc->idvchg_term;
	data->idvchg_cc = desc->ita_level[0] - desc->swchg_aicr;
	ret = pe50_select_ita_lmt_by_r(info, false);
	if (ret < 0) {
		PE50_ERR("select dvchg ita lmt fail(%d)\n", ret);
		return ret;
	}
ss_dvchg:
	data->err_retry_cnt = 0;
	data->state = PE50_ALGO_SS_DVCHG;
	return 0;
retry:
	if (data->err_retry_cnt < 3) {
		data->err_retry_cnt++;
		return 0;
	}
	return ret < 0 ? ret : -EINVAL;
}

/* MEASURE_R with a constant voltage TA (or one without measurement) */
static int pe50_algo_measure_r_with_ta_cv(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_data *data = info->data;
	struct pe50_algo_desc *desc = info->desc;
	u32 rcable_retry_level = (data->is_dvchg_exist[PE50_DVCHG_SLAVE] &&
				  !data->tried_dual_dvchg) ?
				 desc->rcable_level_dual[0] : desc->rcable_level[0];
	int ret;

	PE50_DBG("++\n");
	if (!data->ta_auth_data.support_meas_cap || pe50_is_wireless_ta(data)) {
		PE50_INFO("ignore measuring resistance\n");
		goto select_ita;
	}
	ret = pe50_algo_cal_r_info_with_ta_cap(info, err);
	if (ret < 0) {
		PE50_ERR("get r info fail(%d)\n", ret);
		goto retry;
	}
	if (data->r_cable > rcable_retry_level && data->err_retry_cnt < 3) {
		PE50_INFO("rcable(%d) is worse than normal\n", data->r_cable);
		goto retry;
	}
	PE50_INFO("avg_r(sw,bat,cable):(%d,%d,%d), r_total:%d\n", data->r_sw, data->r_bat,
		  data->r_cable, data->r_total);
select_ita:
	ret = pe50_select_ita_lmt_by_r(info, false);
	if (ret < 0) {
		PE50_ERR("select dvchg ita lmt fail(%d)\n", ret);
		return ret;
	}
	data->err_retry_cnt = 0;
	data->state = PE50_ALGO_SS_DVCHG;
	return 0;
retry:
	if (data->err_retry_cnt < 3) {
		data->err_retry_cnt++;
		return 0;
	}
	return ret < 0 ? ret : -EINVAL;
}

static int pe50_algo_measure_r(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_data *data = info->data;

	return (data->ta_auth_data.support_cc && !data->force_ta_cv) ?
	       pe50_algo_measure_r_with_ta_cc(info, err) :
	       pe50_algo_measure_r_with_ta_cv(info, err);
}

static int pe50_update_aicr_lmt(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 ita_lmt;

	if (!data->is_swchg_en)
		return 0;
	ita_lmt = pe50_get_ita_lmt(info);
	/* turn off swchg and use dvchg only */
	if (ita_lmt < data->idvchg_cc + desc->swchg_aicr_ss_init) {
		data->aicr_lmt = 0;
		return -EINVAL;
	}
	data->aicr_lmt = min(data->aicr_lmt, ita_lmt - data->idvchg_cc);
	if (data->aicr_lmt < desc->swchg_aicr_ss_init) {
		data->aicr_lmt = 0;
		return -EINVAL;
	}
	return 0;
}

/* SS_SWCHG: raise the swchg input current step by step while the TA follows */
static int pe50_algo_ss_swchg(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 ita = data->ita_setting, aicr = 0;
	int vbat = 0, ret;

	PE50_DBG("++\n");
	if (pe50_update_aicr_lmt(info) >= 0) {
		/* set new AICR & TA cap */
		aicr = min(data->aicr_setting + desc->swchg_aicr_ss_step, data->aicr_lmt);
		ita += aicr - data->aicr_setting;
		ret = pe50_set_swchg_cap(info, aicr);
		if (ret < 0) {
			PE50_ERR("set swchg cap fail(%d)\n", ret);
			return ret;
		}
		ret = pe50_set_ta_cap_cc_by_cali_vta(info, ita);
		if (ret < 0) {
			PE50_ERR("set ta cap fail(%d)\n", ret);
			*err = true;
			return ret;
		}
	}
	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_check_swchg_off(info, err);
	if (ret < 0) {
		PE50_ERR("check swchg off fail(%d)\n", ret);
		return ret;
	}
	if (!data->is_swchg_en || (u32)vbat >= desc->swchg_off_vbat || aicr >= data->aicr_lmt)
		data->state = PE50_ALGO_CC_CV;
	return 0;
}

/* idvchg limit: the ita limit capped by the dvchg share of the cc current */
static u32 pe50_get_idvchg_lmt(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	u32 ita_lmt = pe50_get_ita_lmt(info);
	u32 lmt = min(ita_lmt, data->idvchg_cc);

	PE50_INFO("idvchg_lmt(ita_lmt,idvchg_cc)=%d(%d,%d)\n", lmt, ita_lmt, data->idvchg_cc);
	return lmt;
}

/* wireless TA: bring up the dvchg at the voltage the wireless TA delivers */
static int pe50_ss_en_dvchg_with_cv(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	int vout = 0, cnt, ret;
	u32 vta;

	data->is_dvchg_en[PE50_DVCHG_MASTER] = false;
	ret = pe50_get_adc(info, PE50_ADCCHAN_VOUT, &vout);
	if (ret < 0) {
		PE50_ERR("get vout fail(%d)\n", ret);
		goto out;
	}
	vta = percent(vout, pe50_protect_weight(info));
	ret = pe50_set_ta_cap_cv(info, vta, data->idvchg_ss_init);
	if (ret < 0) {
		PE50_ERR("set ta cap fail(%d)\n", ret);
		goto out;
	}
	if (pe50_is_wireless_online() != 0) {
		cnt = 50;
		do {
			msleep(200);
			ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
						     (int *)&data->ita_measure);
			if (ret < 0) {
				PE50_ERR("get ta cap fail(%d)\n", ret);
				goto out;
			}
			PE50_INFO("vout=%d vta=%d vbus=%d wireless_cnt=%d\n", vout, vta,
				  data->vta_measure, cnt);
			if (!cnt || abs((int)vta - (int)data->vta_measure) < 1000) {
				ret = pe50_set_dvchg_charging(info, true);
				if (ret >= 0)
					return 0;
				PE50_ERR("en dvchg fail\n");
				goto out;
			}
			if (data->vta_measure < 2500 || data->ai_disable == 1) {
				PE50_ERR("vbus is too low\n");
				goto out;
			}
			cnt--;
		} while (pe50_is_wireless_online() != 0);
	}
	PE50_ERR("wireless already plug out\n");
out:
	pe50_stop(info, &sinfo);
	return 0;
}

/*
 * SS_DVCHG with a CV only TA: raise vta one step per ta_cv_ss_repeat_tmin, run
 * the dvchg(s) and go to CC_CV once ita has reached the limit.
 */
static int pe50_algo_ss_dvchg_with_ta_cv(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_ta_auth_data *auth = &data->ta_auth_data;
	struct pe50_hal *hal = info->alg->driver_hal_data;
	u32 gap = data->ita_gap_per_vstep ? data->ita_gap_per_vstep : auth->ita_gap_per_vstep;
	bool wl, en = false;
	u32 lmt, vta, ita, vta_m, ita_m;
	int vbat = 0, cnt = 200, ret;
	ktime_t t0;
	s64 delta;

repeat:
	PE50_DBG("++\n");
	vta = data->vta_setting;
	t0 = ktime_get();
	if (data->ai_disable == 1) {
		PE50_ERR("aicharger disable pe50\n");
		return -EINVAL;
	}
	wl = pe50_is_wireless_ta(data);
	if (wl) {
		ret = charger_dev_is_enabled(hal->chgs[1], &en);
		if (ret < 0) {
			PE50_ERR("get dvchg status fail(%d)\n", ret);
			return -EINVAL;
		}
		if (!en) {
			pe50_ss_en_dvchg_with_cv(info);
			vta = data->vta_setting;
		}
	}

	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		return -EINVAL;
	}
	ret = pe50_get_ta_meas(info, &vta_m, &ita_m);
	if (ret < 0) {
		PE50_ERR("get ta cap fail(%d)\n", ret);
		*err = auth->support_meas_cap;
		return -EINVAL;
	}
	if (wl) {
		if (abs((int)vta - (int)data->vta_measure) >= 5001) {
			PE50_INFO("low_power vta=%d vta_measure=%d\n", vta, data->vta_measure);
			return -EINVAL;
		}
		if (pe50_is_wireless_online() == 0) {
			PE50_ERR("wireless already plug out\n");
			return -EINVAL;
		}
	}

	/* Turn on slave dvchg if the measured ita allows 3 * idvchg_term */
	if (data->is_dvchg_exist[PE50_DVCHG_SLAVE] && !data->tried_dual_dvchg &&
	    !data->is_dvchg_en[PE50_DVCHG_SLAVE] && data->idvchg_term * 3 <= data->ita_measure &&
	    (!wl || desc->wireless_en_dual)) {
		PE50_INFO("try dual dvchg\n");
		data->tried_dual_dvchg = true;
		data->idvchg_term = desc->idvchg_term << 1;
		data->idvchg_cc = desc->ita_level_dual[0] - desc->swchg_aicr;
		ret = pe50_select_ita_lmt_by_r(info, true);
		if (ret >= 0) {
			ret = pe50_enable_dvchg_master(info, false);
			if (ret < 0) {
				PE50_ERR("disable master dvchg fail(%d)\n", ret);
				goto restart;
			}
			data->ignore_ibusucpf = true;
			ret = pe50_set_dvchg_protection(info, true);
			if (ret < 0) {
				PE50_ERR("set dual dvchg protection fail(%d)\n", ret);
				goto restart;
			}
			ret = pe50_enable_dvchg_slave(info, true);
			if (ret < 0) {
				PE50_ERR("en slave dvchg fail(%d)\n", ret);
				goto restart;
			}
			ret = pe50_enable_dvchg_master(info, true);
			if (ret < 0) {
				PE50_ERR("en master dvchg fail(%d)\n", ret);
				goto restart;
			}
		} else {
			PE50_ERR("select dual dvchg ita lmt fail(%d)\n", ret);
			data->idvchg_term = desc->idvchg_term;
			data->idvchg_cc = desc->ita_level[0] - desc->swchg_aicr;
			ret = pe50_select_ita_lmt_by_r(info, false);
			if (ret < 0) {
				PE50_ERR("select dvchg ita lmt fail(%d)\n", ret);
				return -EINVAL;
			}
		}
	}

	ita = data->ita_setting;
	lmt = pe50_get_idvchg_lmt(info);
	if (lmt < data->idvchg_term) {
		PE50_INFO("idvchg_lmt(%d) < idvchg_term(%d)\n", lmt, data->idvchg_term);
		return -EINVAL;
	}
	cnt--;
	if ((u32)vbat >= data->vbat_cv) {
		/* VBAT reaches the CV level */
		if (data->idvchg_term > data->ita_measure) {
			if (!data->is_dvchg_en[PE50_DVCHG_SLAVE]) {
				if ((data->ita_measure < 251 || data->auto_test_ibusucp) &&
				    (data->notify & BIT(EVT_IBUSUCP_FALL))) {
					if (desc->dv2_ab_retry_cnt < 5)
						desc->dv2_ab_dev[5] = 1;
					PE50_ERR("DV2_IBUS_UCP=%d dv2_ab_retry_cnt=%d",
						 desc->dv2_ab_dev[5], desc->dv2_ab_retry_cnt);
				}
				PE50_INFO("finish PE5.0 charging, vbat(%d), ita(%d)\n", vbat,
					  data->ita_measure);
				return -EINVAL;
			}
			ret = pe50_check_slave_dvchg_off(info);
			if (ret < 0) {
				PE50_INFO("slave off fail(%d)\n", ret);
				return -EINVAL;
			}
			(void)pe50_get_ita_lmt(info);
		}
		data->state = PE50_ALGO_CC_CV;
		ita -= gap;
		vta -= auth->vta_step;
	} else if (lmt < data->ita_measure + gap + auth->reserved0 ||
		   data->vta_setting == (u32)auth->vcap_max || cnt < 1 ||
		   data->vta_limited_by_vbat) {
		/* IBUS reaches the CC level */
		data->state = PE50_ALGO_CC_CV;
		if (data->adapter_name &&
		    !strcmp(data->adapter_name, "wireless_adapter")) {
			ret = pe50_hal_enable_hz(info->alg, CHG1, true);
			if (ret < 0) {
				PE50_ERR("set swchg hz fail(%d)\n", ret);
				return -EINVAL;
			}
		}
	} else {
		vta = min(vta + (wl ? auth->vta_step << 2 : auth->vta_step),
			  (u32)auth->vcap_max);
		ita = lmt;
	}
	ret = pe50_set_ta_cap_cv(info, vta, ita);
	if (ret < 0) {
		PE50_ERR("set ta cap fail(%d)\n", ret);
		*err = true;
		return ret;
	}
	if (data->state != PE50_ALGO_SS_DVCHG)
		return 0;
	delta = ktime_ms_delta(ktime_get(), t0);
	PE50_DBG("delta time %dms\n", (int)delta);
	if (delta < desc->ta_cv_ss_repeat_tmin)
		msleep(desc->ta_cv_ss_repeat_tmin - delta);
	goto repeat;
restart:
	ret = pe50_earily_restart(info);
	if (ret < 0)
		PE50_ERR("earily restart fail(%d)\n", ret);
	return ret < 0 ? -EINVAL : 0;
}

/* SS_DVCHG with a CC capable TA: ramp ita, bring up the swchg at the end */
static int pe50_algo_ss_dvchg_with_ta_cc(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 lmt, ita, ita_lmt;
	int vbat = 0, ret;

	PE50_DBG("++\n");
	ret = pe50_check_force_ta_cv(info, err);
	if (ret < 0) {
		PE50_ERR("check force ta cv fail(%d)\n", ret);
		return ret;
	}
	if (data->force_ta_cv) {
		PE50_INFO("force switching to ta cv mode\n");
		return 0;
	}

	ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
				     (int *)&data->ita_measure);
	if (ret < 0) {
		PE50_ERR("get ta cap fail(%d)\n", ret);
		*err = true;
		return ret;
	}
	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		return ret;
	}
	lmt = pe50_get_idvchg_lmt(info);
	if (lmt < data->idvchg_term) {
		PE50_INFO("idvchg_lmt(%d) < idvchg_term(%d)\n", lmt, data->idvchg_term);
		return -EINVAL;
	}

	/* VBAT reaches CV level */
	if ((u32)vbat >= data->vbat_cv) {
		if (data->ita_measure < data->idvchg_term) {
			if (!data->is_dvchg_en[PE50_DVCHG_SLAVE]) {
				PE50_INFO("finish PE5.0 charging, vbat(%d), ita(%d)\n", vbat,
					  data->ita_measure);
				return -EINVAL;
			}
			ret = pe50_check_slave_dvchg_off(info);
			if (ret < 0) {
				PE50_INFO("slave off fail(%d)\n", ret);
				return -EINVAL;
			}
			lmt = pe50_get_idvchg_lmt(info);
		}
		ita = min(data->ita_setting - desc->idvchg_ss_step, lmt);
		data->state = PE50_ALGO_CC_CV;
		goto set;
	}

	/* increase ita according to the vbat level */
	if (data->ita_measure < lmt && data->ita_setting < lmt) {
		ita = min(data->ita_setting + pe50_ss_step(info, vbat), lmt);
		goto set;
	}

	/* ITA reaches the CC level: the swchg joins only when the dvchg is at its maximum */
	ita_lmt = pe50_get_ita_lmt(info);
	if ((u32)vbat < desc->swchg_off_vbat && desc->swchg_aicr && desc->swchg_ichg &&
	    ita_lmt > desc->swchg_aicr_ss_init + data->idvchg_cc) {
		ret = pe50_set_swchg_cap(info, desc->swchg_aicr_ss_init);
		if (ret < 0) {
			PE50_ERR("set swchg cap fail(%d)\n", ret);
			return -EINVAL;
		}
		ret = pe50_enable_swchg_charging(info, true);
		if (ret < 0) {
			PE50_ERR("en swchg fail(%d)\n", ret);
			return -EINVAL;
		}
		data->aicr_lmt = data->aicr_init_lmt = ita_lmt - data->idvchg_cc;
		data->state = PE50_ALGO_SS_SWCHG;
		ita = desc->swchg_aicr_ss_init + lmt;
		goto set;
	}
	data->state = PE50_ALGO_CC_CV;
	ita = lmt;
set:
	ret = pe50_set_ta_cap_cc_by_cali_vta(info, ita);
	if (ret < 0) {
		PE50_ERR("set ta cap fail(%d)\n", ret);
		*err = true;
	}
	return ret;
}

static int pe50_algo_ss_dvchg(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_data *data = info->data;

	if (!data->ta_auth_data.support_cc || data->force_ta_cv)
		return pe50_algo_ss_dvchg_with_ta_cv(info, err);
	return pe50_algo_ss_dvchg_with_ta_cc(info, err);
}

/* CC_CV with a CC capable TA: the TA current follows the limit */
static int pe50_algo_cc_cv_with_ta_cc(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	u32 ita = data->ita_setting, lmt, vbat_u;
	int vbat = 0, ret;

	PE50_DBG("++\n");
	ret = pe50_check_force_ta_cv(info, err);
	if (ret < 0)
		return ret;
	if (data->force_ta_cv) {
		PE50_INFO("force switching to ta cv mode\n");
		return 0;
	}

	if (data->is_swchg_en) {
		lmt = pe50_get_ita_lmt(info);
		if (lmt < desc->swchg_aicr_ss_init + data->idvchg_cc) {
			data->aicr_lmt = 0;
		} else {
			data->aicr_lmt = min(data->aicr_lmt, lmt - data->idvchg_cc);
			if (data->aicr_lmt < desc->swchg_aicr_ss_init)
				data->aicr_lmt = 0;
		}
	}
	ret = pe50_check_swchg_off(info, err);
	if (ret < 0) {
		PE50_ERR("check swchg off fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0)
		PE50_ERR("get vbat fail(%d)\n", ret);
	vbat_u = vbat;
	ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
				     (int *)&data->ita_measure);
	if (ret < 0) {
		PE50_ERR("get ta cap fail(%d)\n", ret);
		*err = true;
		return ret;
	}

	if (data->ita_measure < data->idvchg_term) {
		if (!data->is_dvchg_en[PE50_DVCHG_SLAVE]) {
			PE50_INFO("finish PE5.0 charging\n");
			return -EINVAL;
		}
		ret = pe50_check_slave_dvchg_off(info);
		if (ret < 0)
			return ret;
	}

	lmt = pe50_get_ita_lmt(info);
	lmt = min(lmt, data->idvchg_cc + (data->is_swchg_en ? data->aicr_setting : 0));
	if (lmt < data->idvchg_term) {
		PE50_INFO("ita_lmt(%d) < idvchg_term(%d)\n", lmt, data->idvchg_term);
		return -EINVAL;
	}

	if (vbat_u < data->vbat_cv) {
		if (ita < lmt && vbat_u < desc->idvchg_ss_step1_vbat) {
			PE50_INFO("++ita(set,lmt,add)=(%d,%d,%d)\n", ita, lmt, desc->idvchg_ss_step);
			ita += desc->idvchg_ss_step;
		} else if (ita < lmt && vbat_u < desc->idvchg_ss_step2_vbat) {
			PE50_INFO("++ita(set,lmt,add)=(%d,%d,%d)\n", ita, lmt, desc->idvchg_ss_step1);
			ita += desc->idvchg_ss_step1;
		} else if (!data->is_vbat_over_cv) {
			if (ita < lmt && vbat_u <= data->cv_lower_bound) {
				PE50_INFO("++ita(set,lmt,add)=(%d,%d,%d)\n", ita, lmt,
					  desc->idvchg_step);
				ita += desc->idvchg_step;
			}
		} else {
			data->is_vbat_over_cv = false;
		}
	} else {
		ita -= desc->idvchg_step;
		data->is_vbat_over_cv = true;
	}
	ita = min(ita, lmt);
	ret = pe50_set_ta_cap_cc_by_cali_vta(info, ita);
	if (ret < 0) {
		PE50_ERR("set_ta_cap fail(%d)\n", ret);
		*err = true;
	}
	return ret;
}

/* CC_CV with a CV TA: vta and ita are moved so that vbat stays at its limit */
static int pe50_algo_cc_cv_with_ta_cv(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_ta_auth_data *auth = &data->ta_auth_data;
	u32 gap = data->ita_gap_per_vstep ? data->ita_gap_per_vstep : auth->ita_gap_per_vstep;
	u32 vta = data->vta_setting, ita = data->ita_setting, lmt, vta_m, ita_m;
	int vbat = 0, ibus = 0, ret;
	bool stepped = false;

	PE50_DBG("++\n");
	ret = pe50_get_adc(info, PE50_ADCCHAN_VBAT, &vbat);
	if (ret < 0) {
		PE50_ERR("get vbat fail(%d)\n", ret);
		return ret;
	}
	ret = pe50_get_ta_meas(info, &vta_m, &ita_m);
	if (ret < 0) {
		PE50_ERR("get ta cap fail(%d)\n", ret);
		*err = auth->support_meas_cap;
		return ret;
	}
	if (pe50_is_wireless_ta(data) && abs((int)vta - (int)data->vta_measure) > 5000) {
		PE50_INFO("low_power vta=%d vta_measure=%d\n", vta, data->vta_measure);
		return -EINVAL;
	}
	if (data->ai_disable == 1) {
		PE50_ERR("aicharger disable pe50\n");
		return -EINVAL;
	}

	if (data->ita_measure <= data->idvchg_term) {
		if (!data->is_dvchg_en[PE50_DVCHG_SLAVE]) {
			if ((data->ita_measure < 251 || data->auto_test_ibusucp) &&
			    (data->notify & BIT(EVT_IBUSUCP_FALL))) {
				if (desc->dv2_ab_retry_cnt < 5)
					desc->dv2_ab_dev[5] = 1;
				PE50_ERR("DV2_IBUS_UCP=%d dv2_ab_retry_cnt=%d", desc->dv2_ab_dev[5],
					 desc->dv2_ab_retry_cnt);
			}
			PE50_INFO("finish PE5.0 charging measure=%d term=%d\n", data->ita_measure,
				  data->idvchg_term);
			data->taper = 1;
			return -EINVAL;
		}
		ret = pe50_check_slave_dvchg_off(info);
		if (ret < 0) {
			PE50_INFO("slave off fail(%d)\n", ret);
			return -EINVAL;
		}
	}

	lmt = pe50_get_idvchg_lmt(info);
	if (lmt < data->idvchg_term) {
		PE50_INFO("idvchg_lmt(%d) < idvchg_term(%d)\n", lmt, data->idvchg_term);
		return -EINVAL;
	}

	if ((u32)vbat < data->vbat_cv) {
		if (lmt + gap + auth->reserved0 < data->ita_measure) {
			ita = max(ita - gap, lmt);
			vta -= auth->vta_step;
			PE50_INFO("--vta, ita(meas,lmt)=(%d,%d)\n", data->ita_measure, lmt);
		} else if (!data->is_vbat_over_cv) {
			if ((u32)vbat <= data->cv_lower_bound &&
			    data->ita_measure <= lmt - gap - auth->reserved0 &&
			    vta < (u32)auth->vcap_max && !data->vta_stuck) {
				vta = min(vta + auth->vta_step, (u32)auth->vcap_max);
				ita = min(ita + gap, lmt);
				stepped = ita == data->ita_setting;
				PE50_INFO("++vta, ita(meas,lmt)=(%d,%d)\n", data->ita_measure, lmt);
			}
		} else {
			data->is_vbat_over_cv = false;
		}
	} else {
		PE50_INFO("--vbat >= vbat_cv, %d > %d\n", vbat, data->vbat_cv);
		vta -= auth->vta_step;
		data->is_vbat_over_cv = true;
	}

	ret = pe50_set_ta_cap_cv(info, vta, ita);
	if (ret < 0) {
		PE50_ERR("set_ta_cap fail(%d)\n", ret);
		*err = true;
		return ret;
	}

	/* a voltage step that does not move the current is not retried every round */
	if (!auth->support_meas_cap) {
		ret = pe50_get_adc(info, PE50_ADCCHAN_IBUS, &ibus);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			return ret;
		}
		data->vta_stuck = stepped && data->ita_measure == (u32)ibus;
	} else {
		ret = pe50_hal_get_ta_output(info->alg, (int *)&data->vta_measure,
					     (int *)&data->ita_measure);
		if (ret < 0) {
			PE50_ERR("get ta cap fail(%d)\n", ret);
			*err = true;
			return ret;
		}
		data->vta_stuck = stepped;
	}
	return 0;
}

static int pe50_algo_cc_cv(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_data *data = info->data;

	if (data->ta_auth_data.support_cc && !data->force_ta_cv)
		return pe50_algo_cc_cv_with_ta_cc(info, err);
	return pe50_algo_cc_cv_with_ta_cv(info, err);
}

typedef bool (*pe50_safety_fn)(struct pe50_algo_info *, struct pe50_stop_info *);

static bool sf_ta_status(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_ta_status(i, s);
}
static bool sf_vbusovp(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_dvchg_vbusovp(i);
}
static bool sf_ibusocp(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_dvchg_ibusocp(i);
}
static bool sf_ta_ibusocp(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_ta_ibusocp(i, s);
}
static bool sf_tbat(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_tbat_level(i);
}
static bool sf_vbatovp(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_vbatovp(i);
}
static bool sf_tta(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_tta_level(i, s);
}
static bool sf_tdvchg(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_tdvchg_level(i);
}
static bool sf_tswchg(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_tswchg_level(i);
}
static bool sf_tpcb(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_tpcb_level(i);
}
static bool sf_dyn_r(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_dynamic_r_cable_level(i);
}
static bool sf_tran_flags(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_tran_flags(i);
}
static bool sf_duration(struct pe50_algo_info *i, struct pe50_stop_info *s)
{
	return pe50_check_charging_duration(i);
}

static const pe50_safety_fn pe50_safety_check_fn[] = {
	sf_ta_status, sf_vbusovp, sf_ibusocp, sf_ta_ibusocp, sf_tbat, sf_vbatovp, sf_tta,
	sf_tdvchg, sf_tswchg, sf_tpcb, sf_dyn_r, sf_tran_flags, sf_duration,
};

static void pe50_algo_run_state(struct pe50_algo_info *info, bool *err)
{
	struct pe50_algo_data *data = info->data;
	int ret = 0;

	switch (data->state) {
	case PE50_ALGO_INIT:
		if (!data->ta_auth_data.support_cc)
			ret = pe50_algo_init_with_ta_cv(info, err);
		else
			ret = pe50_algo_init_with_ta_cc(info, err);
		break;
	case PE50_ALGO_MEASURE_R:
		ret = pe50_algo_measure_r(info, err);
		break;
	case PE50_ALGO_SS_SWCHG:
		ret = pe50_algo_ss_swchg(info, err);
		break;
	case PE50_ALGO_SS_DVCHG:
		ret = pe50_algo_ss_dvchg(info, err);
		break;
	case PE50_ALGO_CC_CV:
		ret = pe50_algo_cc_cv(info, err);
		break;
	default:
		break;
	}
	if (ret < 0 && data->state != PE50_ALGO_STOP) {
		struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = !*err };

		/* an algorithm error stops PE5.0; TA errors reset the TA hard */
		sinfo.hardreset = *err;
		pe50_stop(info, &sinfo);
	}
}

static int pe50_algo_threadfn(void *priv)
{
	struct pe50_algo_info *info = priv;
	struct pe50_algo_data *data = info->data;
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };
	bool err, ok;
	u64 ms;
	int i;

	while (!kthread_should_stop()) {
		wait_event_interruptible(data->wq, atomic_read(&data->wakeup_thread) ||
					 atomic_read(&data->stop_thread) || kthread_should_stop());
		if (kthread_should_stop())
			break;
		pm_stay_awake(info->dev);
		if (atomic_read(&data->stop_thread)) {
			pm_relax(info->dev);
			continue;
		}
		atomic_set(&data->wakeup_thread, 0);
		mutex_lock(&data->lock);
		PE50_INFO("state = %s\n", pe50_algo_state_name[data->state]);

		if (atomic_read(&data->stop_algo))
			pe50_stop(info, &sinfo);
		pe50_handle_notify_evt(info, pe50_notify_pre_hdlr, EVT_VBATOVP_ALARM);

		if (data->state != PE50_ALGO_STOP) {
			struct timespec64 ts = ktime_to_timespec64(ktime_sub(ktime_get_boottime(),
									  data->stime));

			data->charging_time = ts;
			if (ts.tv_sec >= desc->chg_time_max) {
				PE50_ERR("PE5.0 algo timeout(%d, %lld)\n", desc->chg_time_max,
					 (long long)ts.tv_sec);
				pe50_stop(info, &sinfo);
			}
			if (data->is_dvchg_en[PE50_DVCHG_MASTER])
				pe50_calculate_vbat_ircmp(info);
			else
				data->vbat_ircmp = 0;
			pe50_select_vbat_cv(info);
			pe50_dump_charging_info(info);

			err = false;
			pe50_algo_run_state(info, &err);

			pe50_handle_notify_evt(info, pe50_notify_post_hdlr, EVT_VBUSOVP_ALARM);

			if (data->state != PE50_ALGO_STOP) {
				pe50_dynamic_cal_info(info);
				ok = true;
				for (i = 0; i < ARRAY_SIZE(pe50_safety_check_fn); i++) {
					sinfo.hardreset = false;
					sinfo.reset_ta = true;
					if (!pe50_safety_check_fn[i](info, &sinfo)) {
						pe50_stop(info, &sinfo);
						ok = false;
						break;
					}
				}
				if (ok) {
					pe50_dump_charging_info(info);
					ms = (data->state == PE50_ALGO_CC_CV &&
					      data->ta_auth_data.support_cc && !data->force_ta_cv) ?
					     desc->polling_interval : 200;
					alarm_start_relative(&data->timer, ms_to_ktime(ms));
				}
			}
		} else {
			pe50_handle_notify_evt(info, pe50_notify_post_hdlr, EVT_VBUSOVP_ALARM);
		}
		mutex_unlock(&data->lock);
		pm_relax(info->dev);
	}
	return 0;
}

/* -------------------------------------------------------- notifier callbacks */

static int pe5_psy_notifier_cb(struct notifier_block *nb, unsigned long event, void *v)
{
	struct pe50_algo_info *info = container_of(nb, struct pe50_algo_info, nb);

	if (event != PSY_EVENT_PROP_CHANGED)
		return NOTIFY_OK;

	if (!pe5_get_charger_type(info) || info->chg_in) {
		if (!pe5_get_charger_type(info) && info->chg_in) {
			pe50_plugout_reset(info->alg);
			info->chg_in = false;
		}
	} else {
		info->chg_in = true;
	}
	PE50_ERR("chg_in=%d\n", info->chg_in);
	return NOTIFY_DONE;
}

static int pe50_fb_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	int *blank = data;

	if (!blank) {
		PE50_INFO("not suspend or resume");
		return -1;
	}
	if (event == MTK_DISP_EARLY_EVENT_BLANK) {
		if (*blank == MTK_DISP_BLANK_POWERDOWN) {
			PE50_INFO("LCD OFF NOTIFY\n");
			lcd_on_state = false;
			cancel_delayed_work_sync(&pe50_fb_work);
			pe50_lcd_on = false;
		}
	} else if (event == MTK_DISP_EVENT_BLANK && *blank == MTK_DISP_BLANK_UNBLANK) {
		PE50_INFO("LCD ON NOTIFY\n");
		lcd_on_state = true;
		queue_delayed_work_on(WORK_CPU_UNBOUND, system_unbound_wq, &pe50_fb_work,
				      msecs_to_jiffies(lcd_on_time_limit * 1000));
	}
	return 0;
}

/* the screen has been on for lcd_on_time_limit seconds: limit the input current */
static void pe50_fb_thermal_func(struct work_struct *work)
{
	pe50_lcd_on = true;
	PE50_INFO("lcd on is over than %d seconds\n", lcd_on_time_limit);
}

/* --------------------------------------------------------------- chg_alg ops */

static int pe50_plugout_reset(struct chg_alg_device *alg)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_data *data = info->data;
	struct pe50_stop_info sinfo = {};

	mutex_lock(&data->lock);
	PE50_DBG("++\n");
	if (data->inited) {
		pe50_plugout_state_reset(info);
		pe50_stop(info, &sinfo);
		mtk_chg_enable_vbus_ovp(true);
	}
	mutex_unlock(&data->lock);
	return 0;
}

static int pe50_init_algo(struct chg_alg_device *alg)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_data *data = info->data;

	mutex_lock(&data->lock);
	PE50_DBG("++\n");
	if (data->inited) {
		PE50_INFO("already inited\n");
		goto out;
	}
	if (pe50_hal_init_hardware(alg, info->desc->support_ta, info->desc->support_ta_cnt)) {
		PE50_ERR("init hw fail\n");
		goto out;
	}
	data->inited = true;
	PE50_INFO("successfully\n");
out:
	mutex_unlock(&data->lock);
	return 0;
}

static bool pe50_algo_running(struct pe50_algo_info *info)
{
	struct pe50_algo_data *data = info->data;
	bool running;

	if (!data->inited)
		return false;
	running = data->state != PE50_ALGO_STOP;
	PE50_DBG("running = %d\n", running);
	data->status = running;
	return running;
}

static int pe50_is_ta_rdy(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct mtk_charger *mtk = get_mtk_charger();
	const char *name;

	if (data->ta_ready)
		return 1;

	data->ta_auth_data.vcap_min = desc->vta_cap_min;
	data->ta_auth_data.vcap_max = desc->vta_cap_max;
	data->ta_auth_data.icap_min = desc->ita_cap_min;
	if (pe50_hal_authenticate_ta(info->alg, &data->ta_auth_data) < 0) {
		data->ta_auth_data.pdp = 0;
		return 0;
	}
	name = pe50_hal_get_adapter_name(info->alg);
	if (!name) {
		PE50_ERR("NULL adapter\n");
		return 1;
	}
	if (!strcmp(name, "wireless_adapter"))
		data->ta_auth_data.vcap_max = desc->wireless_vta_cap_max;
	data->ta_ready = true;
	PE50_INFO("%s: adapter_name:%s\n", "pe50_get_algo_name", name);
	if (!strcmp(name, "wireless_adapter"))
		data->algo_num = PE50_ALGO_NUM_WIRELESS;
	else if (!strcmp(name, "rfc_adapter"))
		data->algo_num = PE50_ALGO_NUM_RFC;
	else if (!strcmp(name, "pd_adapter"))
		data->algo_num = PE50_ALGO_NUM_PD;
	else
		data->algo_num = PE50_ALGO_NUM_UNKNOWN;
	PE50_INFO("%s: adapter_name:algo_num:%d\n", "pe50_get_algo_name", data->algo_num);
	if (mtk)
		mtk_chgstat_pump(mtk);
	return 1;
}

static int pe50_is_algo_ready(struct chg_alg_device *alg)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	int ret = ALG_INIT_FAIL, tbat = 0;
	u32 soc = 0;

	if (!data->rfc_ta_det_done || data->ai_disable == 1) {
		PE50_INFO("rfc_ta_det_done:%d pe50_ai_discharger:%d\n", data->rfc_ta_det_done,
			  data->ai_disable);
		return ALG_TA_CHECKING;
	}
	if (pe50_algo_running(info))
		return ALG_RUNNING;

	mutex_lock(&data->lock);
	PE50_DBG("++\n");
	if (!data->inited) {
		ret = ALG_INIT_FAIL;
		goto out;
	}

	/* DV2 abnormal state bookkeeping */
	if (desc->dv2_ab_dev[0] == 1) {
		if (pe50_get_adc(info, PE50_ADCCHAN_TBAT, &tbat) < 0) {
			PE50_ERR("get tbat fail\n");
		} else {
			if (tbat < desc->rechg_ab_h[0] && tbat > desc->rechg_ab_l[0]) {
				data->ta_ready = false;
				data->run_once = false;
				desc->dv2_ab_dev[0] = 0;
				PE50_INFO("DV2_REALSE_AB\n");
			}
			PE50_DBG("DV2_TBAT=%d run_once=%d", desc->dv2_ab_dev[0], data->run_once);
		}
	}
	if (desc->dv2_ab_dev[5] == 1) {
		data->ta_ready = false;
		data->run_once = false;
		desc->dv2_ab_dev[5] = 0;
		desc->dv2_ab_retry_cnt++;
	}
	PE50_ERR("DV2_IBUS_UCP=%d run_once=%d", desc->dv2_ab_dev[5], data->run_once);
	if (desc->dv2_ab_dev[0] == 1 || desc->dv2_ab_dev[1] == 1 || desc->dv2_ab_dev[2] == 1 ||
	    desc->dv2_ab_dev[3] == 1 || desc->dv2_ab_dev[4] == 1 || desc->dv2_ab_dev[5] == 1) {
		PE50_INFO("stop in the abnormal state\n");
		ret = ALG_TA_CHECKING;
		goto out;
	}

	PE50_DBG("run once(%d)\n", data->run_once);
	if (data->run_once) {
		if (data->notify & (BIT(EVT_DETACH) | BIT(EVT_HARDRESET))) {
			mutex_lock(&data->notify_lock);
			PE50_INFO("run once but detach/hardreset happened\n");
			data->notify &= ~(BIT(EVT_DETACH) | BIT(EVT_HARDRESET));
			data->ta_ready = false;
			data->run_once = false;
			mutex_unlock(&data->notify_lock);
		} else {
			PE50_INFO("run once notify(0x%x)\n", data->notify);
			ret = ALG_NOT_READY;
			goto out;
		}
	}

	ret = pe50_hal_get_soc(alg, &soc);
	if (ret < 0) {
		PE50_ERR("get SOC fail(%d)\n", ret);
		ret = ALG_INIT_FAIL;
		goto out;
	}
	if ((soc < desc->start_soc_min && soc != 0) || soc > desc->start_soc_max) {
		PE50_INFO("soc(%d) not in range(%d~%d)\n", soc, desc->start_soc_min,
			  desc->start_soc_max);
		ret = ALG_NOT_READY;
		goto out;
	}
	if (!pe50_is_ta_rdy(info)) {
		if (data->rfc_dcp_ta)
			pe50_hal_reset_dpdm();
		ret = pe50_hal_is_pd_adapter_ready(alg);
	} else {
		ret = ALG_READY;
	}
out:
	mutex_unlock(&data->lock);
	return ret;
}

static int pe50_start_algo(struct chg_alg_device *alg)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_desc *desc = info->desc;
	struct pe50_algo_data *data = info->data;
	struct pe50_hal *hal;
	int ret, tbat = 0, i;

	if (pe50_algo_running(info))
		return ALG_RUNNING;

	mutex_lock(&data->lock);
	PE50_DBG("++\n");
	if (!data->inited || !data->ta_ready)
		goto fail;
	ret = pe50_get_adc(info, PE50_ADCCHAN_TBAT, &tbat);
	if (ret < 0) {
		PE50_ERR("get tbat fail(%d)\n", ret);
		goto fail;
	}
	if (tbat < desc->rechg_ab_h[0] && tbat > desc->rechg_ab_l[0])
		data->run_once = false;
	PE50_ERR("run_once=%d", data->run_once);
	mtk_chg_enable_vbus_ovp(false);

	PE50_DBG("++\n");
	if (data->run_once) {
		PE50_ERR("already run PE5.0 once\n");
		goto fail;
	}
	data->idvchg_ss_init = desc->idvchg_ss_init;
	hal = alg->driver_hal_data;
	data->adapter_name = pe50_hal_get_adapter_name(alg);
	if (!data->adapter_name) {
		PE50_ERR("NULL adapter\n");
		goto fail;
	}
	PE50_ERR("hal_adapter_name:%s\n", data->adapter_name);
	if (strcmp(data->adapter_name, "wireless_adapter")) {
		ret = charger_dev_enable(hal->chgs[0], false);
		if (ret < 0) {
			PE50_ERR("disable charger fail\n");
			goto fail;
		}
		msleep(1000);
	} else {
		data->idvchg_ss_init = 2000;
	}

	ret = pe50_hal_init_chip(alg, DVCHG1);
	i = 0;
	if (ret >= 0 && data->is_dvchg_exist[PE50_DVCHG_SLAVE]) {
		ret = pe50_hal_init_chip(alg, DVCHG2);
		i = 1;
	}
	if (ret >= 0 && data->is_dvchg_exist[2]) {
		ret = pe50_hal_init_chip(alg, DVCHG2);
		i = 2;
	}
	if (ret < 0) {
		PE50_ERR("(%s) init chip fail(%d)\n", pe50_dvchg_role_name[min(i, 1)], ret);
		goto fail;
	}

	mutex_lock(&data->ext_lock);
	data->thermal_ita_lmt = -1;
	data->cv_limit = -1;
	mutex_unlock(&data->ext_lock);
	data->tried_dual_dvchg = false;
	tran_pe5_set_bat_cycle_cv(info);
	pe50_init_algo_data(info);

	if (!pe50_lcd_on) {
		if (lcd_on_state) {
			cancel_delayed_work_sync(&pe50_fb_work);
			PE50_ERR("lcd on state,recall fb_work when charger plug in!!!\n");
			queue_delayed_work_on(WORK_CPU_UNBOUND, system_unbound_wq, &pe50_fb_work,
					      msecs_to_jiffies(lcd_on_time_limit * 1000));
		}
	} else {
		pe50_lcd_on = false;
		queue_delayed_work_on(WORK_CPU_UNBOUND, system_unbound_wq, &pe50_fb_work,
				      msecs_to_jiffies(lcd_on_time_limit * 1000));
	}
	alarm_start_relative(&data->timer, ms_to_ktime(200));
	mutex_unlock(&data->lock);
	return 0;
fail:
	PE50_ERR("start PE5.0 algo fail\n");
	mutex_unlock(&data->lock);
	return 0;
}

static bool pe50_is_algo_running(struct chg_alg_device *alg)
{
	return pe50_algo_running(alg->driver_data);
}

static bool pe50_is_ta_ready(struct chg_alg_device *alg)
{
	bool rdy = pe50_is_ta_rdy(alg->driver_data);

	PE50_INFO("%s -- is_rdy = %d\n", __func__, rdy);
	return rdy;
}

static int pe50_stop_algo(struct chg_alg_device *alg)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_data *data = info->data;
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };

	atomic_set(&data->stop_algo, 1);
	mutex_lock(&data->lock);
	if (data->inited)
		pe50_stop(info, &sinfo);
	mutex_unlock(&data->lock);
	return 0;
}

static int pe50_notifier_call(struct chg_alg_device *alg, struct chg_alg_notify *notify)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_data *data = info->data;
	int ret = 0;

	mutex_lock(&data->notify_lock);
	if (data->state == PE50_ALGO_STOP) {
		if ((notify->evt == EVT_DETACH || notify->evt == EVT_HARDRESET) && data->run_once) {
			PE50_INFO("detach/hardreset && run once after stop\n");
			data->notify |= BIT(notify->evt);
		}
		goto out;
	}
	PE50_INFO("%s\n", chg_alg_notify_evt_tostring(notify->evt));
	if (notify->evt < EVT_DETACH || notify->evt > EVT_VBUSOVP_ALARM) {
		ret = -EINVAL;
		goto out;
	}
	data->notify |= BIT(notify->evt);
	pe50_wakeup_algo_thread(data);
out:
	mutex_unlock(&data->notify_lock);
	return ret;
}

static int pe50_set_current_limit(struct chg_alg_device *alg, struct chg_limit_setting *setting)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_data *data = info->data;
	int cv = micro_to_milli(setting->cv);
	int ic = micro_to_milli(setting->input_current_limit_dvchg1);

	mutex_lock(&data->ext_lock);
	if (data->cv_limit != cv || data->thermal_ita_lmt != ic) {
		data->cv_limit = cv;
		data->thermal_ita_lmt = ic;
		PE50_INFO("ic = %d, cv = %d\n", ic, cv);
		pe50_wakeup_algo_thread(data);
	}
	mutex_unlock(&data->ext_lock);
	return 0;
}

static struct chg_alg_ops pe50_ops = {
	.init_algo = pe50_init_algo,
	.is_algo_ready = pe50_is_algo_ready,
	.start_algo = pe50_start_algo,
	.is_algo_running = pe50_is_algo_running,
	.is_ta_ready = pe50_is_ta_ready,
	.plugout_reset = pe50_plugout_reset,
	.stop_algo = pe50_stop_algo,
	.notifier_call = pe50_notifier_call,
	.get_prop = pe50_get_prop,
	.set_prop = pe50_set_prop,
	.set_current_limit = pe50_set_current_limit,
};

/* ---------------------------------------------------------------- debug sysfs */

static unsigned int ta_fw;

static int dcode;

static ssize_t show_pe50_thermal(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct pe50_algo_info *info = dev_get_drvdata(dev);
	struct pe50_algo_desc *d = info->desc;

	switch (dcode) {
	case 0x65:
	case 0x66:
	case 0x68:
		return sprintf(buf,
			"Please: echo [num0,num1,num2,num3,num4,num5,num6] > pe50_debug\n \t\t\t\r tbat_warm=%d,\n tbat_very_warm=%d,\n tbat_hot=%d,\n tbat_warm_cur=%d,\n tbat_very_warm_cur=%d,\n tbat_hot_cur=%d,\n \t\t\t\r tdvchg_warm=%d,\n tdvchg_very_warm=%d,\n tdvchg_hot=%d,\n tdvchg_warm_cur=%d,\n tdvchg_very_warm_cur=%d,\n tdvchg_hot_cur=%d,\n \t\t\t\r tpcb_warm=%d,\n tpcb_very_warm=%d,\n tpcb_hot=%d,\n tpcb_warm_cur=%d,\n tpcb_very_warm_cur=%d,\n tpcb_hot_cur=%d\n",
			d->tbat_level_def[5], d->tbat_level_def[6], d->tbat_level_def[7],
			d->tbat_curlmt[5], d->tbat_curlmt[6], d->tbat_curlmt[7],
			d->tdvchg_level_def[5], d->tdvchg_level_def[6], d->tdvchg_level_def[7],
			d->tdvchg_curlmt[5], d->tdvchg_curlmt[6], d->tdvchg_curlmt[7],
			d->tpcb_level_def[5], d->tpcb_level_def[6], d->tpcb_level_def[7],
			d->tpcb_curlmt[5], d->tpcb_curlmt[6], d->tpcb_curlmt[7]);
	case 0x67:
		return sprintf(buf, "TA FW:%d\n", ta_fw);
	case 0x69:
		return sprintf(buf, "show_pe50_thermal:\n lcd_on_ita:%d\n", d->lcd_on_ita);
	case 0xcc:
		return sprintf(buf,
			"Please: echo [num0,num1,num2,num3,num4,num5,num6] > dv2_debug\n \t\t\t\r wireless_tbat_warm=%d,\n wireless_tbat_very_warm=%d,\n wireless_tbat_hot=%d,\n \t\t\t\r wireless_tbat_warm_cur=%d,\n wireless_tbat_very_warm_cur=%d,\n wireless_tbat_hot_cur=%d,\n \t\t\t\r wireless_tpcb_warm=%d,\n wireless_tpcb_very_warm=%d,\n wireless_tpcb_hot=%d,\n \t\t\t\r wireless_tpcb_warm_cur=%d,\n wireless_tpcb_very_warm_cur=%d,\n wireless_tpcb_hot_cur=%d\n",
			d->wireless_tbat_level_def[5], d->wireless_tbat_level_def[6],
			d->wireless_tbat_level_def[7], d->wireless_tbat_curlmt[5],
			d->wireless_tbat_curlmt[6], d->wireless_tbat_curlmt[7],
			d->wireless_tpcb_level_def[5], d->wireless_tpcb_level_def[6],
			d->wireless_tpcb_level_def[7], d->wireless_tpcb_curlmt[5],
			d->wireless_tpcb_curlmt[6], d->wireless_tpcb_curlmt[7]);
	default:
		return sprintf(buf, "no para\n");
	}
}

static void pe50_set_levels(int *def, int *cur, const int v[7])
{
	def[5] = v[1];
	def[6] = v[2];
	def[7] = v[3];
	cur[5] = v[4];
	cur[6] = v[5];
	cur[7] = v[6];
}

static ssize_t store_pe50_thermal(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct pe50_algo_info *info = dev_get_drvdata(dev);
	struct pe50_algo_desc *d = info->desc;
	int v[7] = {};
	u8 fw[5] = {};
	int ret;

	if (!count)
		return count;
	if (count > 0x27)
		return -EINVAL;

	if (sscanf(buf, "[%d,%d,%d,%d,%d,%d,%d]", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5],
		   &v[6]) == 7) {
		PE50_ERR("store_pe50_thermal %d %d %d %d %d %d %d\n", v[0], v[1], v[2], v[3], v[4],
			  v[5], v[6]);
		switch (v[0]) {
		case 0x65:
			pe50_set_levels(d->tbat_level_def, d->tbat_curlmt, v);
			break;
		case 0x66:
			pe50_set_levels(d->tdvchg_level_def, d->tdvchg_curlmt, v);
			break;
		case 0x68:
			pe50_set_levels(d->tpcb_level_def, d->tpcb_curlmt, v);
			break;
		case 0x6c:
			pe50_set_levels(d->wireless_tbat_level_def, d->wireless_tbat_curlmt, v);
			break;
		case 0x6d:
			pe50_set_levels(d->wireless_tpcb_level_def, d->wireless_tpcb_curlmt, v);
			break;
		default:
			PE50_ERR("%s %s(no para)\n", __func__, __func__);
		}
	} else if (sscanf(buf, "[%d,%d]", &v[0], &v[1]) == 2) {
		PE50_ERR("store_dv2_debug:LINE(%d) %d\n", __LINE__, v[0]);
		if (v[0] != 0x69) {
			PE50_ERR("%s %s(no para)\n", __func__, __func__);
		} else {
			d->lcd_on_ita = v[1];
			PE50_ERR("%s %s:lcd_on_ita = %d\n", __func__, __func__, d->lcd_on_ita);
		}
	} else if (sscanf(buf, "[%d]", &v[0]) == 1) {
		PE50_ERR("store_pe50_debug %d\n", v[0]);
		if (v[0] == 0x67) {
			struct pe50_hal *hal = info->alg->driver_hal_data;

			ret = adapter_dev_get_ta_fw(hal->adapter, fw, sizeof(fw));
			if (ret < 0) {
				PE50_ERR("get ta fw fail(%d)\n", ret);
				ta_fw = 0;
			} else {
				ta_fw = fw[0];
			}
		} else if (pe50_get_log_level() > 1) {
			PE50_ERR("%s %s(no para)\n", __func__, __func__);
		}
	}
	dcode = v[0];
	return count;
}
static DEVICE_ATTR(pe50_debug, 0644, show_pe50_thermal, store_pe50_thermal);

/* ------------------------------------------------------------------ probe */

static void pe50_parse_ffc(struct device_node *np, struct pe50_ffc_set *set, const char *suffix)
{
	static const char * const lvl[] = { "low", "mid", "high", "high_ext1", "high_ext2" };
	char name[48];
	u32 v;
	int i;

	for (i = 0; i < 5; i++) {
		snprintf(name, sizeof(name), "dv2_ffc_vbat_%s%s", lvl[i], suffix);
		if (!of_property_read_u32_index(np, name, 0, &v))
			set->vbat[i] = v;
		snprintf(name, sizeof(name), "dv2_ffc_ibat_%s%s", lvl[i], suffix);
		if (!of_property_read_u32_index(np, name, 0, &v))
			set->ibat[i] = v;
	}
}

static int pe50_parse_dt(struct pe50_algo_info *info)
{
	struct pe50_algo_desc *desc = info->desc;
	struct device_node *np = info->dev->of_node;
	char name[48];
	int i, ret;

	ret = of_property_count_strings(np, "support_ta");
	if (ret < 0)
		return ret;
	desc->support_ta_cnt = ret;
	desc->support_ta = devm_kcalloc(info->dev, ret, sizeof(*desc->support_ta), GFP_KERNEL);
	if (!desc->support_ta)
		return -ENOMEM;
	for (i = 0; i < ret; i++) {
		int r = of_property_read_string_index(np, "support_ta", i, &desc->support_ta[i]);

		if (r < 0)
			return r;
		PE50_INFO("support ta(%s)\n", desc->support_ta[i]);
	}

	desc->allow_not_check_ta_status = of_property_read_bool(np, "allow_not_check_ta_status");
	desc->allow_mint_ffc = of_property_read_bool(np, "allow_mint_ffc");

	for (i = 0; i < ARRAY_SIZE(pe50_dtprops_u32); i++)
		of_property_read_u32(np, pe50_dtprops_u32[i].name,
				     (u32 *)((void *)desc + pe50_dtprops_u32[i].off));
	of_property_read_variable_u32_array(np, "ita_level", desc->ita_level, 4, 0);
	of_property_read_variable_u32_array(np, "rcable_level", desc->rcable_level, 4, 0);
	of_property_read_variable_u32_array(np, "ita_level_dual", desc->ita_level_dual, 4, 0);
	of_property_read_variable_u32_array(np, "rcable_level_dual", desc->rcable_level_dual, 4, 0);
	for (i = 0; i < ARRAY_SIZE(pe50_dtprops_arr); i++)
		of_property_read_variable_u32_array(np, pe50_dtprops_arr[i].name,
						    (u32 *)((void *)desc + pe50_dtprops_arr[i].off),
						    pe50_dtprops_arr[i].cnt, 0);

	/* the swchg is used only with both its input and charging current set */
	if (!desc->swchg_aicr || !desc->swchg_ichg)
		desc->swchg_aicr = desc->swchg_ichg = 0;

	for (i = 0; i < 4; i++) {
		snprintf(name, sizeof(name), "tmachine_level_def_%d", i);
		ret = of_property_read_variable_u32_array(np, name, desc->tmachine_level_def[i],
							  PE50_THERMAL_MAX, 0);
		if (ret < 0)
			PE50_ERR("Parse tmachine level[%d] define array failed, ret = %d\n", i, ret);
		snprintf(name, sizeof(name), "tmachine_curlmt_%d", i);
		ret = of_property_read_variable_u32_array(np, name, desc->tmachine_curlmt[i],
							  PE50_THERMAL_MAX, 0);
		if (ret < 0)
			PE50_ERR("Parse tmachine current limit array failed\n");
		snprintf(name, sizeof(name), "wireless_tmachine_level_def_%d", i);
		ret = of_property_read_variable_u32_array(np, name,
							  desc->wireless_tmachine_level_def[i],
							  PE50_THERMAL_MAX, 0);
		if (ret < 0)
			PE50_ERR("Parse wireless tmachine level[%d] define array failed, ret = %d\n", i, ret);
		snprintf(name, sizeof(name), "wireless_tmachine_curlmt_%d", i);
		ret = of_property_read_variable_u32_array(np, name,
							  desc->wireless_tmachine_curlmt[i],
							  PE50_THERMAL_MAX, 0);
		if (ret < 0)
			PE50_ERR("Parse wireless tmachine current limit array failed\n");
	}
	lcd_on_time_limit = desc->lcd_on_time_to_limit;

	if (of_property_read_u32(np, "vbat_threshold", (u32 *)&info->data->vbat_threshold) < 0) {
		pr_notice("turn off vbat_threshold checking:%d\n", -1);
		info->data->vbat_threshold = DISABLE_VBAT_THRESHOLD;
	}
	of_property_read_u32_index(np, "muti_battery_cv", 0, (u32 *)&desc->muti_battery_cv);
	pe50_parse_ffc(np, &desc->ffc_normal, "");
	pe50_parse_ffc(np, &desc->ffc_lt, "_lt");
	pe50_parse_ffc(np, &desc->ffc_mint, "_mint");
	return 0;
}

static int pe50_probe(struct platform_device *pdev)
{
	struct pe50_algo_info *info;
	struct pe50_algo_data *data;
	struct pe50_algo_desc *desc;
	int ret;

	dev_info(&pdev->dev, "%s\n", __func__);
	info = devm_kzalloc(&pdev->dev, sizeof(*info), GFP_KERNEL);
	data = devm_kzalloc(&pdev->dev, sizeof(*data), GFP_KERNEL);
	desc = devm_kzalloc(&pdev->dev, sizeof(*desc), GFP_KERNEL);
	if (!info || !data || !desc)
		return -ENOMEM;
	info->dev = &pdev->dev;
	info->data = data;
	info->desc = desc;
	platform_set_drvdata(pdev, info);
	*desc = algo_desc_defval;

	ret = pe50_parse_dt(info);
	if (ret < 0) {
		PE50_ERR("%s parse dt fail(%d)\n", __func__, ret);
		return ret;
	}

	mutex_init(&data->notify_lock);
	mutex_init(&data->lock);
	mutex_init(&data->ext_lock);
	init_waitqueue_head(&data->wq);
	atomic_set(&data->wakeup_thread, 0);
	atomic_set(&data->stop_thread, 0);
	data->state = PE50_ALGO_STOP;
	data->rfc_dcp_ta = 0;
	data->rfc_ta_det_done = 0;
	alarm_init(&data->timer, ALARM_REALTIME, pe50_algo_timer_cb);

	data->task = kthread_create(pe50_algo_threadfn, info, "pe50_algo_task");
	if (IS_ERR(data->task)) {
		ret = PTR_ERR(data->task);
		PE50_ERR("%s run task fail(%d)\n", __func__, ret);
		return ret;
	}
	wake_up_process(data->task);
	device_init_wakeup(info->dev, true);
	device_create_file(&pdev->dev, &dev_attr_pe50_debug);

	info->alg = chg_alg_device_register("pe5", info->dev, info, &pe50_ops, NULL);
	if (IS_ERR_OR_NULL(info->alg)) {
		PE50_ERR("%s reg pe5 algo fail(%d)\n", __func__, 0);
		kthread_stop(data->task);
		return info->alg ? PTR_ERR(info->alg) : -EINVAL;
	}
	info->alg->driver_data = info;

	info->psy = devm_power_supply_get_by_phandle(info->dev, "charger");
	info->nb.notifier_call = pe5_psy_notifier_cb;
	info->chg_in = false;
	power_supply_reg_notifier(&info->nb);

	pe50_fb_notifier.notifier_call = pe50_fb_notifier_callback;
	ret = mtk_disp_notifier_register("pe50", &pe50_fb_notifier);
	if (ret)
		PE50_ERR("Failed to register fb notifier client:%d", ret);
	INIT_DELAYED_WORK(&pe50_fb_work, pe50_fb_thermal_func);

	dev_info(info->dev, "%s successfully\n", __func__);
	return 0;
}

static void pe50_remove(struct platform_device *pdev)
{
	struct pe50_algo_info *info = platform_get_drvdata(pdev);
	struct pe50_algo_data *data;

	if (!info)
		return;
	data = info->data;
	atomic_set(&data->stop_thread, 1);
	pe50_wakeup_algo_thread(data);
	mtk_disp_notifier_unregister(&pe50_fb_notifier);
	kthread_stop(data->task);
	chg_alg_device_unregister(info->alg);
}

static void pe50_shutdown(struct platform_device *pdev)
{
	struct pe50_algo_info *info = platform_get_drvdata(pdev);
	struct pe50_algo_data *data;
	struct pe50_stop_info sinfo = { .hardreset = false, .reset_ta = true };

	if (!info)
		return;
	data = info->data;
	dev_info(&pdev->dev, "%s\n", __func__);
	mutex_unlock(&data->lock);
	if (data->state != PE50_ALGO_STOP)
		pe50_stop(info, &sinfo);
}

static int pe50_suspend(struct device *dev)
{
	struct pe50_algo_info *info = dev_get_drvdata(dev);

	dev_info(dev, "%s\n", __func__);
	mutex_lock(&info->data->lock);
	return 0;
}

static int pe50_resume(struct device *dev)
{
	struct pe50_algo_info *info = dev_get_drvdata(dev);

	dev_info(dev, "%s\n", __func__);
	mutex_unlock(&info->data->lock);
	return 0;
}

static const struct dev_pm_ops pe50_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pe50_suspend, pe50_resume)
};

static const struct of_device_id pe50_of_match[] = {
	{ .compatible = "mediatek,charger,pe5" },
	{ }
};
MODULE_DEVICE_TABLE(of, pe50_of_match);

static struct platform_driver pe50_platdrv = {
	.probe = pe50_probe,
	.remove = pe50_remove,
	.shutdown = pe50_shutdown,
	.driver = {
		.name = "pe5",
		.pm = &pe50_pm_ops,
		.of_match_table = pe50_of_match,
	},
};
module_platform_driver(pe50_platdrv);

MODULE_AUTHOR("ShuFanLee <shufan_lee@richtek.com>");
MODULE_DESCRIPTION("MTK Pump Express 5 Algorithm");
MODULE_LICENSE("GPL");
