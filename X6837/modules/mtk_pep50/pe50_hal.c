// SPDX-License-Identifier: GPL-2.0
/*
 * PE5.0 (PD PPS direct charge) hardware abstraction layer.
 *
 * Reconstructed from mtk_pep50.ko.  Compared to the stock MediaTek hal this
 * one can drive several adapters ("support_ta": pd_adapter, wireless_adapter,
 * ...) and keeps the one that authenticated.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/string.h>

#include "adapter_class.h"
#include "charger_class.h"
#include "mtk_charger.h"
#include "tran_common_class.h"
#include "tran_mtk_charger.h"
#include "tran_pe5.h"
#include "prop_ta_class.h"

/* chg_idx -> index into hal->chgs[] */
static const int pe50_chg_map[] = {
	[CHG1] = 0, [CHG2] = -1, [DVCHG1] = 1, [DVCHG2] = 2, [HVDIVCHG1] = 3,
};

static struct charger_device *hal_chg(struct chg_alg_device *alg, enum chg_idx idx)
{
	struct pe50_hal *hal = alg->driver_hal_data;

	if ((unsigned int)idx >= ARRAY_SIZE(pe50_chg_map) || pe50_chg_map[idx] < 0)
		return NULL;
	return hal->chgs[pe50_chg_map[idx]];
}

#define HAL_CHG_OR_ERR(alg, idx) \
({ \
	struct charger_device *__c = hal_chg(alg, idx); \
	if (!__c) \
		return -EOPNOTSUPP; \
	__c; \
})

static struct adapter_device *hal_ta(struct chg_alg_device *alg)
{
	struct pe50_hal *hal = alg->driver_hal_data;

	return hal->adapter;
}

static int neg_abs(int ret)
{
	return ret < 0 ? ret : -ret;	/* 0 and positive codes are reported as <= 0 */
}

int pe50_hal_get_pps_power_max(struct chg_alg_device *alg, int *max_w)
{
	struct adapter_power_cap cap;
	int i, max = 0;

	memset(&cap, 0, sizeof(cap));
	adapter_dev_get_cap(hal_ta(alg), MTK_PD_APDO, &cap);
	for (i = 0; i < cap.nr && i < ADAPTER_CAP_MAX_NR; i++)
		max = max(max, cap.maxwatt[i]);
	*max_w = max / 1000000;
	return 0;
}

/* release the D+/D- switch (usb_control "reset dpdm" property) */
void pe50_hal_reset_dpdm(void)
{
	struct tran_device *usb_ctl = tran_get_by_name("usb_control");
	union com_propval val = {};

	if (IS_ERR_OR_NULL(usb_ctl))
		pr_err("DV2_SWITCH:get usb control failed");
	tran_dev_set_prop(usb_ctl, (enum tran_common_prop)0xf, &val);
	pr_info("%s succesfull!\n", __func__);
}

int pe50_hal_get_ta_fw(struct chg_alg_device *alg, u8 *buf, u32 len)
{
	return neg_abs(adapter_dev_get_ta_fw(hal_ta(alg), buf, len));
}

int pe50_hal_get_ta_output(struct chg_alg_device *alg, int *mV, int *mA)
{
	return neg_abs(adapter_dev_get_output(hal_ta(alg), mV, mA));
}
EXPORT_SYMBOL(pe50_hal_get_ta_output);

int pe50_hal_get_ta_status(struct chg_alg_device *alg, struct pe50_ta_status *status)
{
	struct adapter_status sta = {};
	int ret;

	ret = adapter_dev_get_status(hal_ta(alg), &sta);
	if (ret < 0)
		return ret;
	if (ret)
		return -ret;
	status->temperature = sta.temperature ? sta.temperature : 25;
	status->ocp = sta.ocp;
	status->otp = sta.otp;
	status->ovp = sta.ovp;
	return 0;
}

int pe50_hal_set_ta_cap(struct chg_alg_device *alg, int mV, int mA)
{
	return neg_abs(adapter_dev_set_cap(hal_ta(alg), MTK_PD_APDO, mV, mA));
}

int pe50_hal_is_ta_cc(struct chg_alg_device *alg, bool *is_cc)
{
	return neg_abs(adapter_dev_is_cc(hal_ta(alg), is_cc));
}

int pe50_hal_set_ta_wdt(struct chg_alg_device *alg, u32 ms)
{
	return neg_abs(adapter_dev_set_wdt(hal_ta(alg), ms));
}

int pe50_hal_enable_ta_wdt(struct chg_alg_device *alg, bool en)
{
	return neg_abs(adapter_dev_enable_wdt(hal_ta(alg), en));
}

int pe50_hal_enable_ta_charging(struct chg_alg_device *alg, bool en, int mV, int mA)
{
	return neg_abs(adapter_dev_set_cap(hal_ta(alg), en ? MTK_PD_APDO_START : MTK_PD_APDO_END, mV, mA));
}

int pe50_hal_sync_ta_volt(struct chg_alg_device *alg, u32 mV)
{
	return neg_abs(adapter_dev_sync_volt(hal_ta(alg), mV));
}

int pe50_hal_send_ta_hardreset(struct chg_alg_device *alg)
{
	return neg_abs(adapter_dev_send_hardreset(hal_ta(alg)));
}

/* try the supported adapters in order and keep the first that authenticates */
int pe50_hal_authenticate_ta(struct chg_alg_device *alg, struct pe50_ta_auth_data *data)
{
	struct pe50_hal *hal = alg->driver_hal_data;
	struct adapter_auth_data auth = {};
	int i, ret;

	auth.vcap_min = data->vcap_min;
	auth.vcap_max = data->vcap_max;
	auth.icap_min = data->icap_min;

	for (i = 0; i < hal->adapter_cnt; i++) {
		if (!hal->adapters[i])
			continue;
		ret = adapter_dev_authentication(hal->adapters[i], &auth);
		if (ret) {
			PE50_DBG("authenticate fail(%d)\n", ret);
			continue;
		}
		hal->adapter = hal->adapters[i];
		data->vta_min = auth.vta_min;
		if (!strcmp(dev_name(&hal->adapter->dev), "pd_adapter")) {
			/* PD adapters report the PPS limit in 20mV / 50mA steps */
			data->vta_max = auth.vta_max - 500;
			data->ita_max = percent(auth.ita_max, 80);
			data->ita_min = auth.ita_min;
			data->pwr_lmt = auth.pwr_lmt;
			data->pdp = auth.pwr_lmt ? (data->vta_max * data->ita_max) / 1000000 :
						   auth.pdp;
		} else {
			data->vta_max = auth.vta_max;
			data->ita_max = auth.ita_max;
			data->ita_min = auth.ita_min;
			data->pwr_lmt = auth.pwr_lmt;
			data->pdp = auth.pdp;
		}
		data->support_meas_cap = auth.support_meas_cap;
		data->support_status = auth.support_status;
		data->support_cc = auth.support_cc;
		data->vta_step = auth.vta_step;
		data->ita_step = auth.ita_step;
		data->ita_gap_per_vstep = auth.ita_gap_per_vstep;
		data->reserved0 = auth.ita_gap_cv_mode;
		data->reserved1 = auth.max_power_duration;
		PE50_INFO("%s: v_lmt(%d ~ %d), i_lmt(%d ~ %d), p_lmt(%d, %dW)\n",
			  dev_name(&hal->adapter->dev), data->vta_min, data->vta_max,
			  data->ita_min, data->ita_max, data->pwr_lmt, data->pdp);
		PE50_INFO("%s:lmt(%d,%dW),step(%d,%d),cc=%d,cap=%d,status=%d,gap=%d\n",
			  dev_name(&hal->adapter->dev), data->pwr_lmt, data->pdp, data->vta_step,
			  data->ita_step, data->support_cc, data->support_meas_cap,
			  data->support_status, data->ita_gap_per_vstep);
		return 0;
	}
	return -EINVAL;
}

int pe50_hal_init_hardware(struct chg_alg_device *alg, const char **support_ta, int support_ta_cnt)
{
	struct pe50_algo_info *info = alg->driver_data;
	struct pe50_algo_data *data = info->data;
	struct pe50_hal *hal;
	bool found = false;
	int i;

	if (support_ta_cnt < 1)
		return -EINVAL;

	hal = devm_kzalloc(info->dev, sizeof(*hal), GFP_KERNEL);
	if (!hal)
		return -ENOMEM;
	hal->adapters = devm_kcalloc(info->dev, support_ta_cnt, sizeof(*hal->adapters), GFP_KERNEL);
	if (!hal->adapters)
		return -ENOMEM;
	hal->adapter_cnt = support_ta_cnt;
	hal->support_ta = support_ta;

	for (i = 0; i < support_ta_cnt; i++) {
		hal->adapters[i] = get_adapter_by_name(support_ta[i]);
		if (hal->adapters[i])
			found = true;
		else
			PE50_ERR("no %s\n", support_ta[i]);
	}
	if (!found)
		return -ENODEV;

	hal->chgs[0] = get_charger_by_name("primary_chg");
	if (!hal->chgs[0]) {
		PE50_ERR("get %s fail\n", "primary_chg");
		return -ENODEV;
	}
	hal->chgs[1] = get_charger_by_name("primary_dvchg");
	if (!hal->chgs[1]) {
		PE50_ERR("get %s fail\n", "primary_dvchg");
		return -ENODEV;
	}
	hal->chgs[2] = get_charger_by_name("secondary_dvchg");
	if (!hal->chgs[2])
		PE50_ERR("get %s fail\n", "secondary_dvchg");
	hal->chgs[3] = get_charger_by_name("hv_divider_charger");
	if (!hal->chgs[3])
		PE50_ERR("get %s fail\n", "hv_divider_charger");

	data->is_dvchg_exist[PE50_DVCHG_MASTER] = true;
	if (hal->chgs[2])
		data->is_dvchg_exist[PE50_DVCHG_SLAVE] = true;
	alg->driver_hal_data = hal;
	hal->dev = info->dev;
	hal->bat_psy = devm_power_supply_get_by_phandle(info->dev, "gauge");
	hal->pd_check_ready_cnt = 0;
	PE50_INFO("successfully\n");
	return 0;
}

int pe50_hal_enable_sw_vbusovp(struct chg_alg_device *alg, bool en)
{
	mtk_chg_enable_vbus_ovp(en);
	return 0;
}

int pe50_hal_enable_charging(struct chg_alg_device *alg, enum chg_idx idx, bool en)
{
	return charger_dev_enable(HAL_CHG_OR_ERR(alg, idx), en);
}

int pe50_hal_enable_hz(struct chg_alg_device *alg, enum chg_idx idx, bool en)
{
	return charger_dev_enable_hz(HAL_CHG_OR_ERR(alg, idx), en);
}

int pe50_hal_set_vbusovp(struct chg_alg_device *alg, enum chg_idx idx, u32 mV)
{
	return charger_dev_set_vbusovp(HAL_CHG_OR_ERR(alg, idx), mV * 1000);
}

int pe50_hal_set_ibusocp(struct chg_alg_device *alg, enum chg_idx idx, u32 mA)
{
	return charger_dev_set_ibusocp(HAL_CHG_OR_ERR(alg, idx), mA * 1000);
}

int pe50_hal_set_vbatovp(struct chg_alg_device *alg, enum chg_idx idx, u32 mV)
{
	return charger_dev_set_vbatovp(HAL_CHG_OR_ERR(alg, idx), mV * 1000);
}

int pe50_hal_set_ibatocp(struct chg_alg_device *alg, enum chg_idx idx, u32 mA)
{
	return charger_dev_set_ibatocp(HAL_CHG_OR_ERR(alg, idx), mA * 1000);
}

int pe50_hal_set_vbatovp_alarm(struct chg_alg_device *alg, enum chg_idx idx, u32 mV)
{
	return charger_dev_set_vbatovp_alarm(HAL_CHG_OR_ERR(alg, idx), mV * 1000);
}

int pe50_hal_reset_vbatovp_alarm(struct chg_alg_device *alg, enum chg_idx idx)
{
	return charger_dev_reset_vbatovp_alarm(HAL_CHG_OR_ERR(alg, idx));
}

int pe50_hal_set_vbusovp_alarm(struct chg_alg_device *alg, enum chg_idx idx, u32 mV)
{
	return charger_dev_set_vbusovp_alarm(HAL_CHG_OR_ERR(alg, idx), mV * 1000);
}

int pe50_hal_reset_vbusovp_alarm(struct chg_alg_device *alg, enum chg_idx idx)
{
	return charger_dev_reset_vbusovp_alarm(HAL_CHG_OR_ERR(alg, idx));
}

static int pe50_get_tbat(struct chg_alg_device *alg)
{
	struct pe50_hal *hal = alg->driver_hal_data;
	union power_supply_propval prop = {};
	int temp;

	if (IS_ERR_OR_NULL(hal->bat_psy))
		hal->bat_psy = devm_power_supply_get_by_phandle(hal->dev, "gauge");
	if (IS_ERR_OR_NULL(hal->bat_psy)) {
		PE50_ERR("%s Couldn't get bat_psy\n", __func__);
		temp = 27;
	} else {
		power_supply_get_property(hal->bat_psy, POWER_SUPPLY_PROP_TEMP, &prop);
		temp = prop.intval / 10;
	}
	PE50_DBG("%d\n", temp);
	return temp;
}

int pe50_hal_get_adc(struct chg_alg_device *alg, enum chg_idx idx,
		     enum pe50_adc_channel chan, int *val)
{
	enum adc_channel adc;
	struct charger_device *chg;
	int ret;

	switch (chan) {
	case PE50_ADCCHAN_VBUS:
		adc = ADC_CHANNEL_VBUS;
		break;
	case PE50_ADCCHAN_IBUS:
		adc = ADC_CHANNEL_IBUS;
		break;
	case PE50_ADCCHAN_VBAT:
		adc = ADC_CHANNEL_VBAT;
		break;
	case PE50_ADCCHAN_IBAT:
		adc = ADC_CHANNEL_IBAT;
		break;
	case PE50_ADCCHAN_TBAT:
		*val = pe50_get_tbat(alg);
		return 0;
	case PE50_ADCCHAN_TCHG:
		adc = ADC_CHANNEL_TEMP_JC;
		break;
	case PE50_ADCCHAN_VOUT:
		adc = ADC_CHANNEL_VOUT;
		break;
	case PE50_ADCCHAN_VSYS:
		adc = ADC_CHANNEL_VSYS;
		break;
	default:
		return -EOPNOTSUPP;
	}

	chg = HAL_CHG_OR_ERR(alg, idx);
	ret = charger_dev_get_adc(chg, adc, val, val);
	if (ret < 0)
		return ret;
	/* voltage and current channels come in uV / uA */
	if (adc <= ADC_CHANNEL_IBAT || adc == ADC_CHANNEL_VOUT)
		*val = micro_to_milli(*val);
	return 0;
}

int pe50_hal_get_soc(struct chg_alg_device *alg, u32 *soc)
{
	struct pe50_hal *hal = alg->driver_hal_data;
	union power_supply_propval prop = {};
	int ret, val;

	if (IS_ERR_OR_NULL(hal->bat_psy))
		hal->bat_psy = devm_power_supply_get_by_phandle(hal->dev, "gauge");
	if (IS_ERR_OR_NULL(hal->bat_psy)) {
		PE50_ERR("%s Couldn't get bat_psy\n", __func__);
		val = 50;
	} else {
		ret = power_supply_get_property(hal->bat_psy, POWER_SUPPLY_PROP_CAPACITY, &prop);
		val = prop.intval;
		if (val < 0)
			return ret ? ret : -EINVAL;
	}
	*soc = val;
	PE50_DBG("%d\n", val);
	return 0;
}

/*
 * 0: not ready / unknown, 1: checking, 2: not supported, 5: ready.
 * Each call asks every adapter for its PD type; after 5 tries the TA is
 * reported as not supported.
 */
int pe50_hal_is_pd_adapter_ready(struct chg_alg_device *alg)
{
	static const int pd_type_map[] = { ALG_TA_NOT_SUPPORT, ALG_TA_NOT_SUPPORT, ALG_READY,
					   ALG_TA_NOT_SUPPORT };
	struct pe50_hal *hal;
	int i, type = 0;

	if (!alg) {
		pr_notice("%s: alg is null\n", __func__);
		return -EINVAL;
	}
	hal = alg->driver_hal_data;
	for (i = 0; i < hal->adapter_cnt; i++)
		if (hal->adapters[i])
			type = adapter_dev_get_property(hal->adapters[i], PD_TYPE);
	pr_notice("%s type:%d\n", __func__, type);
	if (hal->adapter_cnt > 0 && type < 0)
		return ALG_TA_NOT_SUPPORT;
	if (++hal->pd_check_ready_cnt > 5)
		return ALG_TA_NOT_SUPPORT;
	if (type < 2 || type > 5)
		return ALG_TA_CHECKING;
	return pd_type_map[type - 2];
}

int pe50_hal_set_ichg(struct chg_alg_device *alg, enum chg_idx idx, u32 mA)
{
	return charger_dev_set_charging_current(HAL_CHG_OR_ERR(alg, idx), mA * 1000);
}

int pe50_hal_set_aicr(struct chg_alg_device *alg, enum chg_idx idx, u32 mA)
{
	return charger_dev_set_input_current(HAL_CHG_OR_ERR(alg, idx), mA * 1000);
}

int pe50_hal_get_ichg(struct chg_alg_device *alg, enum chg_idx idx, u32 *mA)
{
	u32 uA = 0;
	int ret = charger_dev_get_charging_current(HAL_CHG_OR_ERR(alg, idx), &uA);

	*mA = micro_to_milli(uA);
	return ret;
}

int pe50_hal_get_aicr(struct chg_alg_device *alg, enum chg_idx idx, u32 *mA)
{
	u32 uA = 0;
	int ret = charger_dev_get_input_current(HAL_CHG_OR_ERR(alg, idx), &uA);

	*mA = micro_to_milli(uA);
	return ret;
}

int pe50_hal_is_vbuslowerr(struct chg_alg_device *alg, enum chg_idx idx, bool *err)
{
	return charger_dev_is_vbuslowerr(HAL_CHG_OR_ERR(alg, idx), err);
}

int pe50_hal_get_adc_accuracy(struct chg_alg_device *alg, enum chg_idx idx,
			      enum pe50_adc_channel chan, int *val)
{
	static const enum adc_channel map[] = {
		[PE50_ADCCHAN_VBUS] = ADC_CHANNEL_VBUS, [PE50_ADCCHAN_IBUS] = ADC_CHANNEL_IBUS,
		[PE50_ADCCHAN_VBAT] = ADC_CHANNEL_VBAT, [PE50_ADCCHAN_IBAT] = ADC_CHANNEL_IBAT,
		[PE50_ADCCHAN_TBAT] = ADC_CHANNEL_TBAT, [PE50_ADCCHAN_TCHG] = ADC_CHANNEL_TEMP_JC,
		[PE50_ADCCHAN_VOUT] = ADC_CHANNEL_VOUT, [PE50_ADCCHAN_VSYS] = ADC_CHANNEL_VSYS,
	};
	struct charger_device *chg = hal_chg(alg, idx);
	enum adc_channel adc;
	int ret;

	if (!chg || (unsigned int)chan >= ARRAY_SIZE(map))
		return -EOPNOTSUPP;
	adc = map[chan];
	ret = charger_dev_get_adc_accuracy(chg, adc, val, val);
	if (ret < 0)
		return ret;
	if (adc == ADC_CHANNEL_VBUS || adc == ADC_CHANNEL_VBAT || adc == ADC_CHANNEL_IBUS ||
	    adc == ADC_CHANNEL_IBAT || adc == ADC_CHANNEL_VOUT || adc == ADC_CHANNEL_VSYS)
		*val = micro_to_milli(*val);
	return 0;
}

int pe50_hal_init_chip(struct chg_alg_device *alg, enum chg_idx idx)
{
	return charger_dev_init_chip(HAL_CHG_OR_ERR(alg, idx));
}

int pe50_hal_is_chip_enabled(struct chg_alg_device *alg, enum chg_idx idx, bool *en)
{
	return charger_dev_is_enabled(HAL_CHG_OR_ERR(alg, idx), en);
}

int pe50_enable_special_function(struct chg_alg_device *alg, enum chg_idx idx, int func)
{
	return charger_dev_enable_special_function(HAL_CHG_OR_ERR(alg, idx), func);
}

const char *pe50_hal_get_adapter_name(struct chg_alg_device *alg)
{
	struct pe50_hal *hal;

	if (!alg) {
		pr_notice("%s: alg is null\n", __func__);
		return NULL;
	}
	hal = alg->driver_hal_data;
	if (IS_ERR_OR_NULL(hal->adapter)) {
		pr_info("%s:get adapter name (NULL)\n", __func__);
		return NULL;
	}
	pr_info("%s:get adapter name (%s)\n", __func__, dev_name(&hal->adapter->dev));
	return dev_name(&hal->adapter->dev);
}

void pe50_hal_reset_param(struct chg_alg_device *alg)
{
	struct pe50_hal *hal = alg->driver_hal_data;

	pr_info("%s: reset pd_check_ready_cnt:%d\n", __func__, hal->pd_check_ready_cnt);
	hal->pd_check_ready_cnt = 0;
}

int pe50_hal_init_adc(struct chg_alg_device *alg, enum chg_idx idx, bool en)
{
	struct charger_device *chg = hal_chg(alg, idx);
	int ret;

	if (!chg || !alg->driver_hal_data)
		return -EINVAL;
	ret = charger_dev_init_adc(chg, en);
	pr_info("%s:adc init done(%d)!\n", __func__, ret);
	return ret;
}

int pe50_hal_dump_register(struct chg_alg_device *alg, enum chg_idx idx)
{
	struct charger_device *chg = hal_chg(alg, idx);
	int ret;

	if (!chg || !alg->driver_hal_data)
		return -EINVAL;
	ret = charger_dev_dump_registers(chg);
	pr_info("%s:dump_registers done(%d)!\n", __func__, ret);
	return ret;
}
