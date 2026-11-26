// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

/*
 *
 * Filename:
 * ---------
 *    mtk_basic_charger.c
 *
 * Project:
 * --------
 *   Android_Software
 *
 * Description:
 * ------------
 *   This Module defines functions of Battery charging
 *
 * Author:
 * -------
 * Wy Chuang
 *
 */
#include <linux/init.h>		/* For init/exit macros */
#include <linux/module.h>	/* For MODULE_ marcros  */
#include <linux/fs.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/spinlock.h>
#include <linux/platform_device.h>
#include <linux/device.h>
#include <linux/kdev_t.h>
#include <linux/fs.h>
#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/slab.h>
#include <linux/fs.h>
#include <linux/sched.h>
#include <linux/poll.h>
#include <linux/power_supply.h>
#include <linux/pm_wakeup.h>
#include <linux/time.h>
#include <linux/mutex.h>
#include <linux/kthread.h>
#include <linux/proc_fs.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/scatterlist.h>
#include <linux/suspend.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_address.h>
#include <linux/reboot.h>

#include "mtk_charger.h"
#include "tran_mtk_charger.h"
#include "tran_usb_switch.h"
#include "tran_common_class.h"


static int _uA_to_mA(int uA)
{
	if (uA == -1)
		return -1;
	else
		return uA / 1000;
}

/* ---- charging done / ffc / cv (Transsion) ------------------------------ */

static void pe50_update_status(struct mtk_charger *info)
{
	struct chg_alg_device *alg = get_chg_alg_by_name("pe5");
	int status = 0, taper = 0;

	chg_alg_get_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_STATUS, &status);
	chg_alg_get_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_TAPER, &taper);
	info->tran.ffc_active = taper || status;
	pr_info("%s: alg_chg_status:%d, alg_taper_done:%d, ffc_status:%d\n",
		"pe50_update_status", status, taper, info->tran.ffc_active);
}

static bool check_charging_done(struct mtk_charger *info)
{
	struct tran_chg_ext *t = &info->tran;
	struct chg_alg_device *alg;
	int status = 0, taper = 0;
	bool done = false;

	if (!t->ffc_sw_eoc) {
		charger_dev_is_charging_done(info->chg1_dev, &done);
		return done;
	}

	alg = get_chg_alg_by_name("pe5");
	chg_alg_get_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_STATUS, &status);
	chg_alg_get_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_TAPER, &taper);
	pr_info("%s: alg_chg_status:%d, alg_taper_done:%d\n",
		"check_charging_done", status, taper);

	if (!taper && !status && !t->ffc_sw_eoc_done) {
		charger_dev_is_charging_done(info->chg1_dev, &done);
		return done;
	}

	if (!info->is_chg_done || !t->ffc_sw_eoc_done) {
		if (!taper) {
			t->ffc_sw_eoc_done = false;
			return false;
		}
		t->ffc_sw_eoc_done = true;
		tran_ctl_aging_capacity(info->chg1_dev, false);
		charger_dev_set_ffc_sw_eoc(info->chg1_dev, true);
		return true;
	}

	/* software eoc already reached: recharge once vbat dropped 100mV */
	if (info->data.battery_cv / 1000 - get_battery_voltage(info) > 100) {
		t->ffc_sw_eoc_done = false;
		tran_ctl_aging_capacity(info->chg1_dev, true);
		charger_dev_set_ffc_sw_eoc(info->chg1_dev, false);
		pr_info("sw eoc battery recharge\n");
		return false;
	}
	return true;
}

static void select_cv(struct mtk_charger *info)
{
	struct tran_chg_ext *t = &info->tran;
	int cv;

	if (info->enable_sw_jeita && info->sw_jeita.cv != 0) {
		cv = info->sw_jeita.cv;
		if (t->enable_ir_comp)
			cv = tran_get_cv_comp(info, cv);
		info->setting.cv = cv;
		return;
	}

	cv = info->data.battery_cv;
	if (t->enable_ir_comp)
		cv = tran_get_cv_comp(info, cv);
	info->setting.cv = cv;

	pe50_update_status(info);
	if (!t->ffc_active) {
		pr_info("%s: reset eoc & cv param\n", __func__);
		info->setting.cv -= t->recharge_gap;
		charger_dev_set_constant_voltage(info->chg1_dev, info->setting.cv);
		charger_dev_set_eoc_current(info->chg1_dev, t->eoc);
	} else {
		if (t->battery_drop_cv_en) {
			tran_switch_set_bat_cycle_cv(info);
			info->setting.cv = t->bat_cycle_cv;
		} else {
			info->setting.cv = t->cv_default;
		}
		charger_dev_set_eoc_current(info->chg1_dev, t->ffc_eoc);
		charger_dev_set_constant_voltage(info->chg1_dev, info->setting.cv);
		pr_info("%s: set ffc para, ffc_battery_cv:%d, ffc_battery_eoc:%d\n",
			"pe50_set_chg_para", info->setting.cv, t->ffc_eoc);
	}
	pr_info("%s: cv:%d\n", __func__, info->setting.cv);
}

static void tran_recharge_timer_check(struct mtk_charger *info, bool done)
{
	struct tran_chg_ext *t = &info->tran;

	if (!t->long_life_recharge_en)
		return;

	pe50_update_status(info);
	if (!t->recharge_timer_started) {
		if (done && t->ffc_active && t->bat_cycle_cv < t->cv_default) {
			mtk_start_alarm_recharger_timer(info);
			t->recharge_timer_started = true;
			t->recharge_gap = t->cv_default - t->bat_cycle_cv;
			chr_err("start alarm recharger timer\n");
		}
	} else if (t->recharge_gap_armed && done && t->recharge_gap) {
		t->recharge_gap = 0;
		chr_err("reset recharger gap\n");
	}
}

/* ---- charging current ----------------------------------------------------- */

static bool is_monkey_alg_allowed(struct chg_alg_device *alg)
{
	if (alg->alg_id != PE5_ID)
		return true;
	return monkey_flag == 0 || (monkey_flag == 6 && tran_is_aging_mode != 1);
}

static bool select_charging_current_limit(struct mtk_charger *info,
	struct chg_limit_setting *setting)
{
	struct tran_chg_ext *t = &info->tran;
	struct charger_data *pdata = &info->chg_data[CHG1_SETTING];
	struct charger_data *pdata2 = &info->chg_data[CHG2_SETTING];
	struct charger_data *pdata_dvchg = &info->chg_data[DVCHG1_SETTING];
	struct tran_device *smart;
	union com_propval blk = { .intval = 0 };
	struct chg_alg_device *alg;
	bool is_basic = true;
	u32 ichg1_min = 0, aicr1_min = 0;
	bool alg_ready = false;
	int ret, i, rp;

	if (info->usb_unlimited) {
		pdata->input_current_limit = info->data.ac_charger_input_current;
		pdata->charging_current_limit = info->data.ac_charger_current;
		goto done;
	}
	if (info->water_detected) {
		pdata->input_current_limit = info->data.usb_charger_current;
		pdata->charging_current_limit = info->data.usb_charger_current;
		goto done;
	}
	if ((info->bootmode == 1 || info->bootmode == 5) &&
	    info->enable_meta_current_limit != 0) {
		pdata->input_current_limit = 200000;
		goto done;
	}

	if (info->atm_enabled &&
	    (info->chr_type == POWER_SUPPLY_TYPE_USB ||
	     info->chr_type == POWER_SUPPLY_TYPE_USB_CDP)) {
		pdata->input_current_limit = 100000;
		goto done;
	}

	switch (info->chr_type) {
	case POWER_SUPPLY_TYPE_USB_CDP:
		pdata->input_current_limit = info->data.charging_host_charger_current;
		pdata->charging_current_limit = info->data.charging_host_charger_current;
		break;
	case POWER_SUPPLY_TYPE_USB_DCP:
		pdata->input_current_limit = info->data.ac_charger_input_current;
		pdata->charging_current_limit = info->data.ac_charger_current;
		if (info->config == DUAL_CHARGERS_IN_SERIES) {
			pdata2->input_current_limit = info->data.ac_charger_input_current;
			pdata2->charging_current_limit = 2000000;
		}
		break;
	case POWER_SUPPLY_TYPE_USB:
		if (info->usb_type == POWER_SUPPLY_USB_TYPE_DCP) {
			pdata->input_current_limit = t->non_std_ac_charger_current;
			pdata->charging_current_limit = t->non_std_ac_charger_current;
			break;
		}
		fallthrough;
	default:
		pdata->input_current_limit = info->data.usb_charger_current;
		pdata->charging_current_limit = info->data.usb_charger_current;
		break;
	}

	/* is a fast charging algorithm ready? */
	smart = tran_get_by_name("smart_charging");
	for (i = 0; i < MAX_ALG_NO; i++) {
		int state;

		if (!is_charger_exist(info))
			break;
		alg = info->alg[i];
		if (!alg || !is_monkey_alg_allowed(alg))
			continue;
		if (IS_ERR_OR_NULL(smart))
			chr_err("%s: get smartchg_dev fail\n", "support_fast_charging");
		else
			tran_dev_get_prop(smart, (enum tran_common_prop)TRAN_PROP_SC_BLOCK_ALG,
					  &blk);
		chg_alg_set_current_limit(alg, &info->setting);
		state = chg_alg_is_algo_ready(alg);
		chr_err("%s %s ret:%s\n", "support_fast_charging", dev_name(&alg->dev),
			chg_alg_state_to_str(state));
		if ((state == ALG_TA_CHECKING || state == ALG_READY ||
		     state == ALG_RUNNING) && blk.intval == 0) {
			alg_ready = true;
			pdata->input_current_limit = 500000;
			pdata->charging_current_limit = 500000;
			break;
		}
	}

	if (!alg_ready) {
		if (!info->disable_aicl)
			charger_dev_run_aicl(info->chg1_dev,
					     &pdata->input_current_limit_by_aicl);
		if (info->enable_dynamic_mivr &&
		    pdata->input_current_limit_by_aicl > info->data.max_dmivr_charger_current)
			pdata->input_current_limit_by_aicl = info->data.max_dmivr_charger_current;

		rp = adapter_dev_get_property(info->pd_adapter, TYPEC_RP_LEVEL);
		if (rp != 500 && info->pd_type == MTK_PD_CONNECT_TYPEC_ONLY_SNK &&
		    info->chr_type != POWER_SUPPLY_TYPE_USB &&
		    info->chr_type != POWER_SUPPLY_TYPE_USB_CDP) {
			rp = adapter_dev_get_property(info->pd_adapter, TYPEC_RP_LEVEL);
			if (rp == 3000) {
				pdata->input_current_limit = 3000000;
				pdata->charging_current_limit = 3000000;
			} else if (rp == 1500) {
				pdata->input_current_limit = 1500000;
				pdata->charging_current_limit = 2000000;
			} else {
				chr_err("type-C: inquire rp error\n");
				pdata->input_current_limit = 500000;
				pdata->charging_current_limit = 500000;
			}
			chr_err("type-C:%d current:%d\n", info->pd_type,
				adapter_dev_get_property(info->pd_adapter, TYPEC_RP_LEVEL));
		}
	}

	if (info->enable_sw_jeita && info->sw_jeita.sm == TEMP_T0_TO_T1) {
		pdata->input_current_limit = 500000;
		pdata->charging_current_limit = 350000;
	}

	sc_select_charging_current(info, pdata);
	info->setting.charging_current_limit1 = info->sc.sc_ibat;
	info->setting.input_current_limit1 = -1;
	info->setting.input_current_limit2 = -1;
	info->setting.charging_current_limit2 = info->sc.sc_ibat;
	set_jeita_charging_current(info, &pdata->input_current_limit);

	if (!alg_ready && pdata->input_current_limit_by_aicl != -1 &&
	    !info->charger_unlimited && !info->disable_aicl &&
	    info->chr_type != 0xc &&
	    pdata->input_current_limit_by_aicl < pdata->input_current_limit)
		pdata->input_current_limit = max(pdata->input_current_limit_by_aicl,
						 t->aicl_lower_limit);

	info->setting.input_current_limit_dvchg1 =
		pdata_dvchg->thermal_input_current_limit;
	is_basic = !alg_ready;

done:
	ret = charger_dev_get_min_charging_current(info->chg1_dev, &ichg1_min);
	if (ret != -EOPNOTSUPP && pdata->charging_current_limit < ichg1_min) {
		pdata->charging_current_limit = 0;
		chr_err("min_charging_current is too low %d %d\n",
			pdata->charging_current_limit, ichg1_min);
		is_basic = true;
	}

	ret = charger_dev_get_min_input_current(info->chg1_dev, &aicr1_min);
	if (ret != -EOPNOTSUPP && pdata->input_current_limit < aicr1_min) {
		pdata->input_current_limit = 0;
		chr_err("min_input_current is too low %d %d\n",
			pdata->input_current_limit, aicr1_min);
		is_basic = true;
	}

	/* pd30/apdo/fixed pe-ready adapters are handled by the pd algorithm */
	if (info->pd_type >= MTK_PD_CONNECT_PE_READY_SNK &&
	    info->pd_type <= MTK_PD_CONNECT_PE_READY_SNK_APDO)
		is_basic = false;

	chr_err("m:%d chg1:%d,%d,%d,%d chg2:%d,%d,%d,%d dvchg1:%d sc:%d %d %d type:%d:%d usb_unlimited:%d usbif:%d usbsm:%d aicl:%d atm:%d bm:%d b:%d\n",
		info->config,
		_uA_to_mA(pdata->thermal_input_current_limit),
		_uA_to_mA(pdata->thermal_charging_current_limit),
		_uA_to_mA(pdata->input_current_limit),
		_uA_to_mA(pdata->charging_current_limit),
		_uA_to_mA(pdata2->thermal_input_current_limit),
		_uA_to_mA(pdata2->thermal_charging_current_limit),
		_uA_to_mA(pdata2->input_current_limit),
		_uA_to_mA(pdata2->charging_current_limit),
		_uA_to_mA(pdata_dvchg->thermal_input_current_limit),
		info->sc.pre_ibat, info->sc.sc_ibat, info->sc.solution,
		info->chr_type, info->pd_type, info->usb_unlimited, 0,
		info->usb_state, pdata->input_current_limit_by_aicl,
		info->atm_enabled, info->bootmode, is_basic);

	return is_basic;
}

static void tran_basic_apply(struct mtk_charger *info)
{
	struct charger_data *pdata = &info->chg_data[CHG1_SETTING];

	charger_dev_set_input_current(info->chg1_dev, pdata->input_current_limit);
	charger_dev_set_charging_current(info->chg1_dev, pdata->charging_current_limit);
	chr_err("%s:old_cv=%d,cv=%d, vbat_mon_en=%d\n", "do_algorithm", info->old_cv,
		info->setting.cv, info->setting.vbat_mon_en);

	if (info->old_cv == 0 || info->old_cv != info->setting.cv ||
	    !info->setting.vbat_mon_en) {
		charger_dev_enable_6pin_battery_charging(info->chg1_dev, false);
		charger_dev_set_constant_voltage(info->chg1_dev, info->setting.cv);
		if (info->setting.vbat_mon_en && info->stop_6pin_re_en != 1)
			charger_dev_enable_6pin_battery_charging(info->chg1_dev, true);
		info->old_cv = info->setting.cv;
	} else if (info->stop_6pin_re_en != 1) {
		info->stop_6pin_re_en = 1;
		charger_dev_enable_6pin_battery_charging(info->chg1_dev, true);
	}

	if (info->config == DUAL_CHARGERS_IN_SERIES)
		charger_dev_enable_termination(info->chg1_dev, true);
}

static void tran_stop_hv_algs(struct mtk_charger *info, bool running_only)
{
	struct chg_alg_device *alg;
	int i, val = 0;

	for (i = 0; i < MAX_ALG_NO; i++) {
		alg = info->alg[i];
		if (!alg)
			continue;
		if (!running_only && !is_monkey_alg_allowed(alg))
			continue;
		chg_alg_get_prop(alg, ALG_MAX_VBUS, &val);
		if (val > 5000 && (!running_only || chg_alg_is_algo_running(alg)))
			chg_alg_stop_algo(alg);
		chr_err("%s: alg:%s alg_vbus:%d\n", "do_algorithm", dev_name(&alg->dev), val);
	}
}

static void tran_aging_capacity_update(struct mtk_charger *info)
{
	struct charger_data *pdata = &info->chg_data[CHG1_SETTING];
	struct chg_alg_device *pe5;
	int ret;

	if (pdata->input_current_limit == 0 || pdata->charging_current_limit == 0) {
		tran_ctl_aging_capacity(info->chg1_dev, false);
		return;
	}

	pe5 = get_chg_alg_by_name("pe5");
	ret = chg_alg_is_algo_ready(pe5);
	if (ret == ALG_RUNNING || info->tran.ffc_sw_eoc_done) {
		if ((monkey_flag == 0 || monkey_flag == 6) && tran_is_aging_mode != 1)
			return;
		chg_alg_stop_algo(pe5);
	}
	tran_ctl_aging_capacity(info->chg1_dev, true);
}

static int do_algorithm(struct mtk_charger *info)
{
	struct tran_chg_ext *t = &info->tran;
	struct charger_data *pdata = &info->chg_data[CHG1_SETTING];
	struct chg_alg_device *alg;
	bool chg_done, is_basic;
	bool go_basic = false;
	int i, ret;

	chg_done = check_charging_done(info);
	tran_recharge_timer_check(info, chg_done);
	select_cv(info);
	is_basic = select_charging_current_limit(info, &info->setting);

	if (monkey_flag != 2 && tran_is_aging_mode != 1) {
		if (info->is_chg_done != chg_done) {
			if (!chg_done) {
				charger_dev_do_event(info->chg1_dev, EVENT_RECHARGE, 0);
				chr_err("%s battery recharge\n", __func__);
			} else {
				struct chg_alg_device *pe5 = get_chg_alg_by_name("pe5");

				charger_dev_do_event(info->chg1_dev, EVENT_FULL, 0);
				chr_err("%s battery full\n", __func__);
				chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_PE5_STATUS, 0);
				chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_PE5_TAPER, 0);
			}
		}
	} else {
		chg_done = info->is_chg_done;
		chr_err("do nothing when monkey test\n");
	}
	info->is_chg_done = chg_done;

	if (chg_done) {
		chr_err("%s battery is charge done\n", __func__);
		goto dump;
	}
	chr_err("%s is_basic:%d\n", __func__, is_basic);

	if (is_basic) {
		if (!info->enable_hv_charging || !pdata->charging_current_limit ||
		    !pdata->input_current_limit)
			tran_stop_hv_algs(info, true);
		if (info->polling_interval == 3 && !info->is_chg_done)
			info->polling_interval = CHARGING_INTERVAL;
		go_basic = true;
	} else {
		bool all_error = true;

		t->alg_busy = true;
		for (i = 0; i < MAX_ALG_NO; i++) {
			if (t->alg_abort) {
				t->alg_abort = false;
				break;
			}
			if (!is_charger_exist(info)) {
				t->alg_abort = false;
				break;
			}
			alg = info->alg[i];
			if (!alg || !is_monkey_alg_allowed(alg))
				continue;

			if (!info->enable_hv_charging ||
			    !pdata->charging_current_limit ||
			    !pdata->input_current_limit) {
				int val = 0;

				chg_alg_get_prop(alg, ALG_MAX_VBUS, &val);
				if (val > 5000)
					chg_alg_stop_algo(alg);
				chr_err("%s: alg:%s alg_vbus:%d\n", __func__,
					dev_name(&alg->dev), val);
				continue;
			}

			chg_alg_set_current_limit(alg, &info->setting);
			ret = chg_alg_is_algo_ready(alg);
			chr_err("%s %s ret:%s\n", __func__, dev_name(&alg->dev),
				chg_alg_state_to_str(ret));

			if (ret == ALG_INIT_FAIL || ret == ALG_TA_NOT_SUPPORT ||
			    ret == ALG_NOT_READY) {
				continue;
			} else if (ret == ALG_TA_CHECKING || ret == ALG_DONE) {
				info->polling_interval = 3;
				t->alg_busy = false;
				go_basic = true;
				all_error = false;
				break;
			} else if (ret == ALG_READY || ret == ALG_RUNNING) {
				ret = chg_alg_start_algo(alg);
				if (info->polling_interval == 3)
					info->polling_interval = CHARGING_INTERVAL;
				if (ret != 2) {
					t->alg_busy = false;
					all_error = false;
					goto applied;
				}
				all_error = false;
			} else {
				chr_err("algorithm ret is error");
				all_error = true;
			}
		}
		t->alg_busy = false;
		if (all_error)
			go_basic = true;
	}

	if (go_basic)
		tran_basic_apply(info);
applied:
	tran_aging_capacity_update(info);
dump:
	if (info->chg1_dev != NULL)
		charger_dev_dump_registers(info->chg1_dev);
	if (info->chg2_dev != NULL)
		charger_dev_dump_registers(info->chg2_dev);
	return 0;
}

static int enable_charging(struct mtk_charger *info, bool en)
{
	int i;
	struct chg_alg_device *alg;

	chr_err("%s %d\n", __func__, en);

	if (!en) {
		for (i = 0; i < MAX_ALG_NO; i++) {
			alg = info->alg[i];
			if (!alg)
				continue;
			if (alg->alg_id == PE5_ID)
				chg_alg_set_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_DISABLE, 1);
			else
				chg_alg_stop_algo(alg);
		}
		tran_ctl_aging_capacity(info->chg1_dev, false);
		charger_dev_do_event(info->chg1_dev, EVENT_DISCHARGE, 0);
	} else {
		alg = get_chg_alg_by_name("pe5");
		if (alg && alg->alg_id == PE5_ID)
			chg_alg_set_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_DISABLE, 0);
		tran_ctl_aging_capacity(info->chg1_dev, true);
		charger_dev_do_event(info->chg1_dev, EVENT_RECHARGE, 0);
	}

	return 0;
}

static int charger_dev_event(struct notifier_block *nb, unsigned long event,
				void *v)
{
	static int is_rfc_when_pwr_loss, is_rfc_when_pwr_valid;
	struct mtk_charger *info =
			container_of(nb, struct mtk_charger, chg1_nb);
	struct chgdev_notify *data = v;
	struct tran_usb_switch *sw = tran_get_switch_device();
	int taper = 0;

	chr_err("%s %lu\n", __func__, event);

	switch (event) {
	case CHARGER_DEV_NOTIFY_VBUS_OVP:
		info->vbusov_stat = data->vbusov_stat;
		pr_info("%s: vbus ovp = %d\n", __func__, info->vbusov_stat);
		break;
	case CHARGER_DEV_NOTIFY_EOC:
		info->stop_6pin_re_en = 1;
		mtk_chg_alg_notify_call(info, EVT_FULL, 0);
		pr_info("Ibat:%d\n", get_battery_current(info));
		break;
	case CHARGER_DEV_NOTIFY_RECHG:
		pr_info("%s: recharge\n", __func__);
		break;
	case CHARGER_DEV_NOTIFY_SAFETY_TIMEOUT:
		info->safety_timeout = true;
		pr_info("%s: safety timer timeout\n", __func__);
		break;
	case CHARGER_DEV_NOTIFY_BATPRO_DONE:
		info->setting.vbat_mon_en = 0;
		info->batpro_done = true;
		mtk_chg_alg_notify_call(info, EVT_BATPRO_DONE, 0);
		pr_info("%s: batpro_done = %d\n", __func__, info->batpro_done);
		break;
	case CHARGER_DEV_NOTIFY_PWR_LOSS:
		is_rfc_when_pwr_loss = sw ? sw->rfc_dcp_ta : 0;
		chr_err("%s: pwr loss, is_rfc = %d\n", __func__, is_rfc_when_pwr_loss);
		break;
	case CHARGER_DEV_NOTIFY_PWR_VALID: {
		struct chg_alg_device *pe5 = get_chg_alg_by_name("pe5");

		is_rfc_when_pwr_valid = sw ? sw->rfc_dcp_ta : 0;
		chg_alg_get_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_PE5_TAPER, &taper);
		chr_err("%s: pwr vilid, is_rfc = %d, alg_taper_done:%d\n", __func__,
			is_rfc_when_pwr_valid, taper);
		if (!taper && pe5 && is_rfc_when_pwr_valid == 1 &&
		    is_rfc_when_pwr_loss == 1)
			chg_alg_plugout_reset(pe5);
		break;
	}
	case CHARGER_DEV_NOTIFY_PWR_CHANGED:
		pr_info("pwr changed,update charger parameter!\n");
		break;
	default:
		return NOTIFY_DONE;
	}

	if (info->chg1_dev->is_polling_mode == false)
		_wake_up_charger(info);

	return NOTIFY_DONE;
}

static int to_alg_notify_evt(unsigned long evt)
{
	switch (evt) {
	case CHARGER_DEV_NOTIFY_VBUS_OVP:
		return EVT_VBUSOVP;
	case CHARGER_DEV_NOTIFY_IBUSOCP:
		return EVT_IBUSOCP;
	case CHARGER_DEV_NOTIFY_IBUSUCP_FALL:
		return EVT_IBUSUCP_FALL;
	case CHARGER_DEV_NOTIFY_BAT_OVP:
		return EVT_VBATOVP;
	case CHARGER_DEV_NOTIFY_IBATOCP:
		return EVT_IBATOCP;
	case CHARGER_DEV_NOTIFY_VBATOVP_ALARM:
		return EVT_VBATOVP_ALARM;
	case CHARGER_DEV_NOTIFY_VBUSOVP_ALARM:
		return EVT_VBUSOVP_ALARM;
	case CHARGER_DEV_NOTIFY_VOUTOVP:
		return EVT_VOUTOVP;
	case CHARGER_DEV_NOTIFY_VDROVP:
		return EVT_VDROVP;
	default:
		return -EINVAL;
	}
}

static int dvchg1_dev_event(struct notifier_block *nb, unsigned long event,
			    void *data)
{
	struct mtk_charger *info =
		container_of(nb, struct mtk_charger, dvchg1_nb);
	int alg_evt = to_alg_notify_evt(event);

	chr_info("%s %ld", __func__, event);
	if (alg_evt < 0)
		return NOTIFY_DONE;
	mtk_chg_alg_notify_call(info, alg_evt, 0);
	return NOTIFY_OK;
}

static int dvchg2_dev_event(struct notifier_block *nb, unsigned long event,
			    void *data)
{
	struct mtk_charger *info =
		container_of(nb, struct mtk_charger, dvchg1_nb);
	int alg_evt = to_alg_notify_evt(event);

	chr_info("%s %ld", __func__, event);
	if (alg_evt < 0)
		return NOTIFY_DONE;
	mtk_chg_alg_notify_call(info, alg_evt, 0);
	return NOTIFY_OK;
}


int mtk_basic_charger_init(struct mtk_charger *info)
{

	info->algo.do_algorithm = do_algorithm;
	info->algo.enable_charging = enable_charging;
	info->algo.do_event = charger_dev_event;
	info->algo.do_dvchg1_event = dvchg1_dev_event;
	info->algo.do_dvchg2_event = dvchg2_dev_event;
	//info->change_current_setting = mtk_basic_charging_current;
	return 0;
}
