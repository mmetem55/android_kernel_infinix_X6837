// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion charging auto test interface.
 *
 * Reconstructed from tran_auto_test.ko.  Registers a "tran-auto-test" power
 * supply whose sysfs group exposes live charging data (vbus, ibus, ta
 * setting, temperatures, gauge soc, ...) and a few test knobs (fixed charger
 * type, stop charging, irq injection) to the factory test tools.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>

#include "adapter_class.h"
#include "charger_class.h"
#include "mtk_charger.h"
#include "mtk_charger_algorithm_class.h"
#include "tran_common_class.h"
#include "tran_mtk_charger.h"
#include "tran_auto_test.h"
#include "tran_pe5.h"
#include "mtk_battery.h"
#include "tcpm.h"
#include "thermal_interface.h"

#define TRAN_TEST_BUF_SIZE	0x1000
#define TRAN_RUN_PATH_SIZE	10000

enum tran_test_field {
	TAT_VBUS = 0,
	TAT_IBUS,
	TAT_VBAT_CP,
	TAT_VBAT_GAUGE,
	TAT_IBAT,
	TAT_VTA_SETTING,
	TAT_ITA_SETTING,
	TAT_VTA_MEASURE,
	TAT_ITA_MEASURE,
	TAT_BAT_TEMP,
	TAT_PCB_TEMP,
	TAT_SW_TEMP,
	TAT_CP_TEMP,
	TAT_USB_TEMP,
	TAT_TA_TEMP,
	TAT_MACHINE_TEMP,
	TAT_AMBIENT_TEMP,
	TAT_PA_TEMP,
	TAT_CHG_TYPE,
	TAT_CHG_STATUS,
	TAT_SOC,
	TAT_R_CABLE,
	TAT_GAME_MODE,
	TAT_CV,
	TAT_ITERM,
	TAT_MIVR,
	TAT_ILMT,
	TAT_CC1_STATUS,
	TAT_CC2_STATUS,
	TAT_CAPACITY,
	TAT_REAL_SOC,
	TAT_TA_POWER,
	TAT_V_SOC,
	TAT_C_SOC,
	TAT_DO_C,
	TAT_DO_V,
	TAT_UI_SOC,
	TAT_AGING,
	TAT_C_CAR,
	TAT_BAT_CYCLE,
	TAT_QMAX,
	TAT_RM_CAPACITY,
	TAT_BATTERY_ID,
	TAT_FIX_CHG_TYPE,
	TAT_STOP_CHG,
	TAT_QUICK_CHG_BACK,
	TAT_IRQ_TEST,
	TAT_RUN_PATH,
};

/* fix chg type, stop charging, quick charge back: written by the test tools */
int tran_fix_chg_type;
EXPORT_SYMBOL(tran_fix_chg_type);
int tran_stop_charging;
EXPORT_SYMBOL(tran_stop_charging);
int tran_quick_chg_back;
EXPORT_SYMBOL(tran_quick_chg_back);

static char *run_path;
static int offset;

static const char * const TRAN_RFC_RUN_PATH[] = {
	"rfc_detected_work",
	"pe50_hal_authenticate_ta",
	"pe50_algo_threadfn",
};

static const char * const TRAN_USB_TYPE_TEXT[] = {
	"Unknown", "SDP", "DCP", "CDP", "TC30", "PE", "PE2", "PE4", "HVDCP", "PD",
	"PD_PPS", "RFC", "NONSTAND", "WIRELESS", "WIRELESS_PE50",
};

static const char * const TRAN_CC_STATUS_TEXT[] = {
	"TYPEC_CC_VOLT_OPEN", "TYPEC_CC_VOLT_RA", "TYPEC_CC_VOLT_RD", NULL, NULL,
	"TYPEC_CC_VOLT_SNK_DFT", "TYPEC_CC_VOLT_SNK_1_5", "TYPEC_CC_VOLT_SNK_3_0",
	NULL, NULL, NULL, NULL, NULL, NULL, NULL, "TYPEC_CC_DRP_TOGGLING",
};

static const char * const TRAN_CHG_STATUS_TEXT[] = {
	"POWER_SUPPLY_STATUS_UNKNOWN", "POWER_SUPPLY_STATUS_CHARGING",
	"POWER_SUPPLY_STATUS_DISCHARGING", "POWER_SUPPLY_STATUS_NOT_CHARGING",
	"POWER_SUPPLY_STATUS_FULL",
};

struct tran_auto_test;

struct tran_test_sysfs_field_info {
	struct device_attribute attr;
	unsigned int idx;
	int (*set)(struct tran_auto_test *tat, struct tran_test_sysfs_field_info *info, int val);
	int (*get)(struct tran_auto_test *tat, struct tran_test_sysfs_field_info *info, int *val);
};

struct tran_auto_test {
	struct device *dev;
	struct power_supply *chg_psy;
	struct power_supply *psy;
	struct power_supply_desc psy_desc;
	struct power_supply *master_psy;
	struct power_supply *batt_psy;
	struct charger_device *dvchg;
	struct charger_device *chg1;
	struct tran_test_sysfs_field_info *fields;
	struct mutex ops_lock;
	struct tcpc_device *tcpc;
	struct notifier_block pd_nb;
	int cc1;
	int cc2;
};

static int info_get(struct tran_auto_test *tat, struct tran_test_sysfs_field_info *info, int *val);
static int info_set(struct tran_auto_test *tat, struct tran_test_sysfs_field_info *info, int val);

#define TAT_FIELD(_name, _idx) \
	{ \
		.attr = __ATTR(_name, 0644, tran_sysfs_show, tran_sysfs_store), \
		.idx = _idx, \
		.set = info_set, \
		.get = info_get, \
	}

static ssize_t tran_sysfs_show(struct device *dev, struct device_attribute *attr, char *buf);
static ssize_t tran_sysfs_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count);

static struct tran_test_sysfs_field_info tran_sysfs_field_tbl[] = {
	TAT_FIELD(vbus, TAT_VBUS),
	TAT_FIELD(ibus, TAT_IBUS),
	TAT_FIELD(vbat_cp, TAT_VBAT_CP),
	TAT_FIELD(vbat_gauge, TAT_VBAT_GAUGE),
	TAT_FIELD(ibat, TAT_IBAT),
	TAT_FIELD(vta_setting, TAT_VTA_SETTING),
	TAT_FIELD(ita_setting, TAT_ITA_SETTING),
	TAT_FIELD(vta_measure, TAT_VTA_MEASURE),
	TAT_FIELD(ita_measure, TAT_ITA_MEASURE),
	TAT_FIELD(pa_temp, TAT_PA_TEMP),
	TAT_FIELD(machine_temp, TAT_MACHINE_TEMP),
	TAT_FIELD(ambient_temp, TAT_AMBIENT_TEMP),
	TAT_FIELD(bat_temp, TAT_BAT_TEMP),
	TAT_FIELD(pcb_temp, TAT_PCB_TEMP),
	TAT_FIELD(sw_temp, TAT_SW_TEMP),
	TAT_FIELD(cp_temp, TAT_CP_TEMP),
	TAT_FIELD(usb_temp, TAT_USB_TEMP),
	TAT_FIELD(ta_temp, TAT_TA_TEMP),
	TAT_FIELD(chg_type, TAT_CHG_TYPE),
	TAT_FIELD(chg_status, TAT_CHG_STATUS),
	TAT_FIELD(soc, TAT_SOC),
	TAT_FIELD(r_cable, TAT_R_CABLE),
	TAT_FIELD(game_mode, TAT_GAME_MODE),
	TAT_FIELD(cv, TAT_CV),
	TAT_FIELD(iterm, TAT_ITERM),
	TAT_FIELD(mivr, TAT_MIVR),
	TAT_FIELD(ilmt, TAT_ILMT),
	TAT_FIELD(cc1_status, TAT_CC1_STATUS),
	TAT_FIELD(cc2_status, TAT_CC2_STATUS),
	TAT_FIELD(fix_chg_type, TAT_FIX_CHG_TYPE),
	TAT_FIELD(stop_chg, TAT_STOP_CHG),
	TAT_FIELD(quick_chg_back, TAT_QUICK_CHG_BACK),
	TAT_FIELD(irq_test, TAT_IRQ_TEST),
	TAT_FIELD(capacity, TAT_CAPACITY),
	TAT_FIELD(real_soc, TAT_REAL_SOC),
	TAT_FIELD(v_soc, TAT_V_SOC),
	TAT_FIELD(c_soc, TAT_C_SOC),
	TAT_FIELD(do_c, TAT_DO_C),
	TAT_FIELD(do_v, TAT_DO_V),
	TAT_FIELD(ui_soc, TAT_UI_SOC),
	TAT_FIELD(aging, TAT_AGING),
	TAT_FIELD(c_car, TAT_C_CAR),
	TAT_FIELD(bat_cycle, TAT_BAT_CYCLE),
	TAT_FIELD(ta_power, TAT_TA_POWER),
	TAT_FIELD(qmax, TAT_QMAX),
	TAT_FIELD(rm_capacity, TAT_RM_CAPACITY),
	TAT_FIELD(battery_id, TAT_BATTERY_ID),
	TAT_FIELD(run_path, TAT_RUN_PATH),
};

/* indexed by the field number */
static struct attribute *tran_test_sysfs_attrs[ARRAY_SIZE(tran_sysfs_field_tbl) + 1];

static const struct attribute_group tran_test_sysfs_attr_group = {
	.attrs = tran_test_sysfs_attrs,
};

/* ------------------------------------------------------------ helpers */

static int tran_test_check_psy(struct tran_auto_test *tat)
{
	if (!tat->batt_psy) {
		tat->batt_psy = power_supply_get_by_name("battery");
		if (!tat->batt_psy) {
			pr_err("%s: get batt_psy failed\n", __func__);
			return -ENODEV;
		}
	}
	if (!tat->chg_psy) {
		tat->chg_psy = power_supply_get_by_name("charger");
		if (!tat->chg_psy) {
			pr_err("%s: get chg_psy failed\n", __func__);
			return -ENODEV;
		}
	}
	if (!tat->master_psy) {
		tat->master_psy = power_supply_get_by_name("mtk-master-charger");
		if (!tat->master_psy) {
			pr_err("%s: get master_charger_psy failed\n", __func__);
			return -ENODEV;
		}
	}
	if (!tat->chg1) {
		tat->chg1 = get_charger_by_name("primary_chg");
		if (!tat->chg1) {
			pr_err("%s: get primary_chg failed\n", __func__);
			return -ENODEV;
		}
	}
	if (!tat->dvchg) {
		tat->dvchg = get_charger_by_name("primary_dvchg");
		if (!tat->dvchg) {
			pr_err("%s: get primary_dvchg failed\n", __func__);
			return -ENODEV;
		}
	}
	if (!tat->tcpc) {
		tat->tcpc = tcpc_dev_get_by_name("type_c_port0");
		if (!tat->tcpc) {
			pr_err("%s get device type_c_port0 fail\n", __func__);
			return -ENODEV;
		}
	}
	return 0;
}

static struct mtk_battery *tran_get_mtk_battery(void)
{
	struct power_supply *psy = power_supply_get_by_name("mtk-gauge");
	struct mtk_gauge *gauge;

	if (!psy) {
		pr_err("[%s]psy is not rdy\n", "tran_get_mtk_battery");
		return NULL;
	}
	gauge = power_supply_get_drvdata(psy);
	if (!gauge) {
		pr_err("[%s]mtk_gauge is not rdy\n", "tran_get_mtk_battery");
		return NULL;
	}
	return gauge->gm;
}

static void tran_get_chg_type(struct tran_auto_test *tat, struct mtk_charger *info, int *type)
{
	union power_supply_propval usb_type = {}, ptype = {};
	struct chg_alg_device *alg;
	int ret, i, val = 0;

	ret = power_supply_get_property(tat->chg_psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
	if (ret < 0)
		pr_err("get chg type failed, ret = %d\n", ret);
	power_supply_get_property(tat->chg_psy, POWER_SUPPLY_PROP_TYPE, &ptype);

	switch (usb_type.intval) {
	case 0:
		*type = 0;
		return;
	case 1:
		*type = 1;
		return;
	case 2:
		*type = ptype.intval == POWER_SUPPLY_TYPE_WIRELESS ? 13 : 2;
		if (ptype.intval == POWER_SUPPLY_TYPE_WIRELESS)
			return;
		for (i = 0; i < MAX_ALG_NO; i++) {
			alg = info->alg[i];
			if (!alg)
				continue;
			ret = chg_alg_is_algo_running(alg);
			if (ret && ret != -EOPNOTSUPP) {
				pr_info("%s: alg:%s ret:%d\n", __func__,
					alg->props.alias_name ? alg->props.alias_name : dev_name(&alg->dev),
					ret);
				switch (alg->alg_id) {
				case PE_ID:
					*type = 5;
					break;
				case PE2_ID:
					*type = 6;
					break;
				case PDC_ID:
					*type = 9;
					break;
				case PE4_ID:
					*type = 7;
					break;
				case PE5_ID:
					chg_alg_get_prop(alg, (enum chg_alg_props)12, &val);
					if (val == 3)
						*type = 14;
					else if (val == 2)
						*type = 10;
					else if (val == 1)
						*type = 11;
					break;
				case 0x20:
					*type = 4;
					break;
				case 0x40:
					*type = 8;
					break;
				}
				break;
			}
			pr_info("%s: alg:%s ret:%d\n", __func__,
				alg->props.alias_name ? alg->props.alias_name : dev_name(&alg->dev), ret);
		}
		return;
	case 3:
		*type = 3;
		return;
	default:
		*type = 12;
		return;
	}
}

/* data the pe5 algorithm publishes through its info->data */
static struct pe50_algo_data *tat_pe50_data(struct chg_alg_device *alg)
{
	struct pe50_algo_info *pinfo;

	if (!alg)
		return NULL;
	pinfo = alg->driver_data;
	return pinfo ? pinfo->data : NULL;
}

/* a running pe5: the data struct, or NULL */
static struct pe50_algo_data *tat_pe50_running(void)
{
	struct chg_alg_device *alg = get_chg_alg_by_name("pe5");

	if (!alg || !chg_alg_is_algo_running(alg))
		return NULL;
	return tat_pe50_data(alg);
}

static int tran_test_get_gauge_property(int *val)
{
	struct power_supply *psy = power_supply_get_by_name("mtk-gauge");
	struct mtk_gauge *gauge;
	struct mtk_gauge_sysfs_field_info *field;
	struct mtk_battery *gm;

	if (!psy)
		return 0;
	gauge = power_supply_get_drvdata(psy);
	gm = gauge ? gauge->gm : NULL;
	if (!gm || gm->disableGM30) {
		pr_err("%s disable GM30\n", "tran_test_get_gauge_property");
		return 0;
	}
	if (!gauge->attr) {
		pr_err("%s no dev\n", "tran_test_get_gauge_property");
		return 0;
	}
	field = &gauge->attr[GAUGE_PROP_COULOMB];
	if (field->prop != GAUGE_PROP_COULOMB) {
		pr_err("%s gp:%d idx error\n", "tran_test_get_gauge_property", GAUGE_PROP_COULOMB);
		return 0;
	}
	mutex_lock(&gauge->ops_lock);
	field->get(gauge, field, val);
	mutex_unlock(&gauge->ops_lock);
	return 0;
}

static int tat_read_psy(struct power_supply *psy, enum power_supply_property psp, int *val,
			const char *msg)
{
	union power_supply_propval prop = {};
	int ret = power_supply_get_property(psy, psp, &prop);

	if (ret < 0)
		pr_err("%s, ret = %d\n", msg, ret);
	*val = prop.intval;
	return ret;
}

/* ------------------------------------------------------------- fields */

static int info_get(struct tran_auto_test *tat, struct tran_test_sysfs_field_info *info, int *val)
{
	struct pe50_algo_data *data;
	struct mtk_charger *mtkinfo;
	struct mtk_battery *gm;
	struct tran_device *tbatt, *tforecast, *tambient;
	union com_propval cprop = {};
	union power_supply_propval prop = {};
	struct chg_alg_device *pe5, *pd;
	int ret = 0, v = -1, ret2;
	u32 uv = 0;

	pe5 = get_chg_alg_by_name("pe5");
	pd = get_chg_alg_by_name("pd");
	gm = tran_get_mtk_battery();
	tbatt = tran_get_by_name("tran_batt");
	tforecast = tran_get_by_name("temp_forecast");
	tambient = tran_get_by_name("ambient_detect");

	ret = tran_test_check_psy(tat);
	if (ret) {
		pr_err("psy is not ready, ret = %d\n", ret);
		return ret;
	}
	mtkinfo = power_supply_get_drvdata(tat->master_psy);

	switch (info->idx) {
	case TAT_VBUS:
		tat_read_psy(tat->master_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &v,
			     "get vbus failed");
		break;
	case TAT_IBUS:
		data = tat_pe50_running();
		v = data ? data->tat_ibus : -1;
		break;
	case TAT_VBAT_CP:
		v = -1;
		if (pe5 && chg_alg_is_algo_running(pe5)) {
			ret = charger_dev_get_adc(tat->dvchg, ADC_CHANNEL_VBAT, &v, &v);
			if (ret < 0)
				pr_err("pe50 get vbat failed, ret = %d\n", ret);
		}
		break;
	case TAT_VBAT_GAUGE:
		v = get_battery_voltage(mtkinfo);
		break;
	case TAT_IBAT:
		tat_read_psy(tat->batt_psy, POWER_SUPPLY_PROP_CURRENT_NOW, &v, "get ibat failed");
		break;
	case TAT_VTA_SETTING:
		data = tat_pe50_running();
		v = data ? data->vta_setting : -1;
		break;
	case TAT_ITA_SETTING:
		data = tat_pe50_running();
		v = data ? data->ita_setting : -1;
		break;
	case TAT_VTA_MEASURE:
		data = tat_pe50_running();
		v = data ? data->vta_measure : -1;
		break;
	case TAT_ITA_MEASURE:
		data = tat_pe50_running();
		v = data ? data->ita_measure : -1;
		break;
	case TAT_BAT_TEMP:
		tat_read_psy(tat->batt_psy, POWER_SUPPLY_PROP_TEMP, &v, "get bat temp failed");
		break;
	case TAT_PCB_TEMP:
		v = thermal_get_ap_ntc_temp();
		break;
	case TAT_USB_TEMP:
		mtk_get_tusb_temp(&v);
		break;
	case TAT_TA_TEMP:
		v = -1;
		if (pe5 && chg_alg_is_algo_running(pe5)) {
			ret = chg_alg_get_prop(pe5, (enum chg_alg_props)8, &v);
			if (ret < 0)
				pr_err("get tta fail(%d)\n", ret);
		}
		break;
	case TAT_MACHINE_TEMP:
		if (tforecast)
			tran_dev_get_prop(tforecast, (enum tran_common_prop)0x1d, &cprop);
		v = cprop.intval;
		break;
	case TAT_AMBIENT_TEMP:
		if (tambient)
			tran_dev_get_prop(tambient, (enum tran_common_prop)0x17, &cprop);
		v = cprop.intval;
		break;
	case TAT_PA_TEMP:
		v = max(thermal_get_4g_md_pa_ntc_temp(), thermal_get_5g_md_pa_ntc_temp());
		break;
	case TAT_CHG_TYPE:
		tran_get_chg_type(tat, mtkinfo, &v);
		break;
	case TAT_CHG_STATUS:
		tat_read_psy(tat->batt_psy, POWER_SUPPLY_PROP_STATUS, &v, "get chg status failed");
		break;
	case TAT_SOC:
		v = get_uisoc(mtkinfo);
		break;
	case TAT_R_CABLE:
		data = tat_pe50_running();
		v = data ? data->r_cable : -1;
		break;
	case TAT_CV:
		ret = charger_dev_get_constant_voltage(tat->chg1, &uv);
		v = uv;
		if (ret < 0)
			pr_err("get chg_dev cv failed, ret = %d\n", ret);
		break;
	case TAT_ITERM:
		tat_read_psy(tat->chg_psy, POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT, &v,
			     "get chg_dev term cur failed");
		break;
	case TAT_MIVR:
		ret = charger_dev_get_mivr(tat->chg1, &uv);
		v = uv;
		if (ret < 0)
			pr_err("get chg_dev mivr failed, ret = %d\n", ret);
		break;
	case TAT_ILMT:
		ret = charger_dev_get_input_current(tat->chg1, &uv);
		v = uv;
		if (ret < 0)
			pr_err("get chg_dev ilim failed, ret = %d\n", ret);
		break;
	case TAT_CC1_STATUS:
		v = tat->cc1;
		break;
	case TAT_CC2_STATUS:
		v = tat->cc2;
		break;
	case TAT_CAPACITY:
		power_supply_get_property(tat->batt_psy, POWER_SUPPLY_PROP_CAPACITY, &prop);
		if (prop.intval < 0) {
			pr_err("%s uisoc:%d\n", "info_get", prop.intval);
			v = 50;
		} else {
			v = prop.intval;
		}
		break;
	case TAT_REAL_SOC:
		v = gm ? gm->soc : -1;
		break;
	case TAT_TA_POWER: {
		int type = 0;

		tran_get_chg_type(tat, mtkinfo, &type);
		switch (type) {
		case 1:
			v = 2;
			break;
		case 2:
			v = 10;
			break;
		case 3:
			v = 7;
			break;
		case 4 ... 8:
			v = 18;
			break;
		case 9:
			v = -1;
			if (pd && chg_alg_is_algo_running(pd)) {
				struct adapter_power_cap cap;
				struct adapter_device *ad = get_adapter_by_name("pd_adapter");
				int i, max = 0;

				memset(&cap, 0, sizeof(cap));
				adapter_dev_get_cap(ad, MTK_PD, &cap);
				for (i = 0; i < cap.nr && i < ADAPTER_CAP_MAX_NR; i++)
					max = max(max, cap.maxwatt[i]);
				v = max / 1000000;
			}
			break;
		case 10:
			v = -1;
			if (pe5 && chg_alg_is_algo_running(pe5))
				chg_alg_get_prop(pe5, (enum chg_alg_props)0xe, &v);
			break;
		case 11:
			v = -1;
			if (pe5 && chg_alg_is_algo_running(pe5))
				chg_alg_get_prop(pe5, (enum chg_alg_props)0xd, &v);
			break;
		case 12:
			v = 6;
			break;
		default:
			v = 0;
			break;
		}
		break;
	}
	case TAT_V_SOC:
		v = gm ? gm->fg_cust_data.v_soc : -1;
		break;
	case TAT_C_SOC:
		v = gm ? gm->fg_cust_data.c_soc : -1;
		break;
	case TAT_DO_C:
		v = gm ? gm->fg_cust_data.c_old_d0 : -1;
		break;
	case TAT_DO_V:
		v = gm ? gm->fg_cust_data.v_old_d0 : -1;
		break;
	case TAT_UI_SOC:
		v = gm ? gm->fg_cust_data.ui_old_soc : -1;
		break;
	case TAT_AGING:
		v = gm ? gm->aging_factor : -1;
		break;
	case TAT_C_CAR:
		ret2 = tran_test_get_gauge_property(&v);
		ret = ret2;
		*val = v;
		return ret;
	case TAT_BAT_CYCLE:
		v = gm ? gm->bat_cycle : -1;
		break;
	case TAT_QMAX:
		v = gm ? gm->algo.qmax_t_0ma : -1;
		break;
	case TAT_RM_CAPACITY:
		v = gm ? (gm->fg_cust_data.c_soc * gm->algo.qmax_t_0ma) / 10000 : -1;
		break;
	case TAT_BATTERY_ID:
		v = -1;
		if (tbatt) {
			tran_dev_get_prop(tbatt, (enum tran_common_prop)0x20, &cprop);
			v = cprop.intval;
		}
		break;
	case TAT_FIX_CHG_TYPE:
		v = tran_fix_chg_type;
		break;
	case TAT_STOP_CHG:
		v = tran_stop_charging;
		break;
	case TAT_QUICK_CHG_BACK:
		v = tran_quick_chg_back;
		break;
	default:
		v = -1;
		break;
	}
	*val = v;
	return 0;
}

static int info_set(struct tran_auto_test *tat, struct tran_test_sysfs_field_info *info, int val)
{
	time64_t now = ktime_get_real_seconds();
	struct chg_alg_device *alg;
	int ev = 0, n;

	tran_test_check_psy(tat);
	pr_info("%s: set prop attr->prop:%d val:%d\n", "info_set", info->idx, val);

	switch (info->idx) {
	case TAT_FIX_CHG_TYPE:
		tran_fix_chg_type = val;
		break;
	case TAT_STOP_CHG:
		tran_stop_charging = val;
		break;
	case TAT_QUICK_CHG_BACK:
		tran_quick_chg_back = val;
		break;
	case TAT_IRQ_TEST:
		if (val > 0x5a) {
			pr_info("%s: irq test cmd not support:%d\n", "info_set", val);
			break;
		}
		alg = get_chg_alg_by_name("pe5");
		switch (val) {
		case 1:
			ev = 0;
			break;
		case 2:
			ev = 8;
			break;
		case 3:
			ev = 9;
			break;
		case 4:
			ev = 1;
			break;
		case 5:
			ev = 7;
			break;
		case 6:
			ev = 5;
			break;
		case 7:
			ev = 6;
			break;
		case 8:
			ev = 10;
			break;
		case 9:
			ev = 11;
			break;
		case 0x58:
			if (alg)
				chg_alg_set_prop(alg, (enum chg_alg_props)0xb, 1);
			goto out;
		case 0x59:
			if (alg)
				chg_alg_set_prop(alg, (enum chg_alg_props)0xb, 0);
			goto out;
		default:
			goto out;
		}
		pr_info("%s: send event:%d\n", "tran_irq_test", ev);
		charger_dev_notify(tat->dvchg, ev);
		break;
	case TAT_RUN_PATH:
		if (val > 2)
			return -EINVAL;
		n = scnprintf(run_path + offset, TRAN_TEST_BUF_SIZE, "%ld, %s\n", (long)now,
			      TRAN_RFC_RUN_PATH[val]);
		offset += n;
		if ((offset >> 2) > 0x9aa) {
			pr_info("%s: reset memset, offset:%d\n", "info_set", offset);
			offset = 0;
			memset(run_path, 0, TRAN_RUN_PATH_SIZE);
		}
		break;
	}
out:
	pr_err("%s attr->prop:%d val:%d stop:%d fix:%d quick:%d\n", "info_set", info->idx, val,
	       tran_stop_charging, tran_fix_chg_type, tran_quick_chg_back);
	return 0;
}

/* ------------------------------------------------------------- sysfs */

static struct tran_auto_test *tat_from_dev(struct device *dev)
{
	struct power_supply *psy = dev_get_drvdata(dev);

	return power_supply_get_drvdata(psy);
}

static struct tran_test_sysfs_field_info *tat_field(struct device_attribute *attr)
{
	return container_of(attr, struct tran_test_sysfs_field_info, attr);
}

static ssize_t tran_sysfs_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tran_auto_test *tat = tat_from_dev(dev);
	struct tran_test_sysfs_field_info *info = tat_field(attr);
	const char *text = NULL;
	unsigned int val = 0;
	int len;

	if (info->get) {
		mutex_lock(&tat->ops_lock);
		info->get(tat, info, (int *)&val);
		mutex_unlock(&tat->ops_lock);
	}

	switch (info->idx) {
	case TAT_CHG_TYPE:
		if (val >= ARRAY_SIZE(TRAN_USB_TYPE_TEXT))
			return -EINVAL;
		text = TRAN_USB_TYPE_TEXT[val];
		break;
	case TAT_CHG_STATUS:
		if (val >= ARRAY_SIZE(TRAN_CHG_STATUS_TEXT))
			return -EINVAL;
		text = TRAN_CHG_STATUS_TEXT[val];
		break;
	case TAT_CC1_STATUS:
	case TAT_CC2_STATUS:
		if (val >= ARRAY_SIZE(TRAN_CC_STATUS_TEXT))
			return -EINVAL;
		text = TRAN_CC_STATUS_TEXT[val];
		break;
	case TAT_RUN_PATH:
		len = scnprintf(buf, TRAN_TEST_BUF_SIZE, "%s\n", run_path);
		pr_info("%s\n", "run_path read");
		memset(run_path, 0, TRAN_RUN_PATH_SIZE);
		offset = 0;
		return len;
	default:
		return scnprintf(buf, TRAN_TEST_BUF_SIZE, "%d\n", val);
	}
	return scnprintf(buf, TRAN_TEST_BUF_SIZE, "%s\n", text ? text : "Unknown");
}

static ssize_t tran_sysfs_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct tran_auto_test *tat = tat_from_dev(dev);
	struct tran_test_sysfs_field_info *info = tat_field(attr);
	int val = 0, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret < 0)
		return ret;
	if (info->set) {
		mutex_lock(&tat->ops_lock);
		info->set(tat, info, val);
		mutex_unlock(&tat->ops_lock);
	}
	return count;
}

/* test hook for other modules (pe5, rfc...): set a field by its index */
int tran_auto_test_set_property(unsigned int idx, unsigned char val)
{
	struct power_supply *psy = power_supply_get_by_name("tran-auto-test");
	struct tran_auto_test *tat;
	struct tran_test_sysfs_field_info *info;
	int ret;

	if (!psy) {
		pr_err("%s no dev\n", "tran_auto_test_set_property");
		return -ENODEV;
	}
	tat = power_supply_get_drvdata(psy);
	if (!tat->fields) {
		pr_err("%s attr =NULL\n", "tran_auto_test_set_property");
		return -ENODEV;
	}
	info = &tat->fields[idx];
	if (info->idx != idx) {
		pr_err("%s bp:%d idx error\n", "tran_auto_test_set_property", idx);
		return -ENODEV;
	}
	pr_info("%s\n", "tran_auto_test_set_property");
	mutex_lock(&tat->ops_lock);
	ret = info->set(tat, info, val);
	mutex_unlock(&tat->ops_lock);
	return ret;
}
EXPORT_SYMBOL(tran_auto_test_set_property);

/* ---------------------------------------------------------- tcpc / psy */

static int pd_tcp_notifier_call(struct notifier_block *nb, unsigned long event, void *data)
{
	struct tran_auto_test *tat = container_of(nb, struct tran_auto_test, pd_nb);
	struct tcp_notify *noti = data;
	u8 old, new;

	if (event != TCP_NOTIFY_TYPEC_STATE)
		return NOTIFY_OK;
	old = noti->typec_state.old_state;
	new = noti->typec_state.new_state;
	if (old > 7)
		return NOTIFY_OK;

	switch (old) {
	case TYPEC_UNATTACHED:
		if (new != TYPEC_ATTACHED_SNK && new != 6 && new != 7)
			return NOTIFY_OK;
		pr_info("%s USB Plug in\n", "pd_tcp_notifier_call");
		tcpm_tran_inquire_remote_cc(tat->tcpc, &tat->cc1, &tat->cc2);
		return NOTIFY_OK;
	case TYPEC_ATTACHED_SNK:
	case TYPEC_ATTACHED_AUDIO:
	case 6:
	case 7:
		if (new == TYPEC_UNATTACHED) {
			pr_info("%s USB Plug out\n", "pd_tcp_notifier_call");
			tcpm_tran_inquire_remote_cc(tat->tcpc, &tat->cc1, &tat->cc2);
		} else if (old == TYPEC_ATTACHED_SNK && new == TYPEC_ATTACHED_SRC) {
			pr_info("%s Sink_to_Source\n", "pd_tcp_notifier_call");
		}
		return NOTIFY_OK;
	case TYPEC_ATTACHED_SRC:
		if (new == TYPEC_ATTACHED_SNK)
			pr_info("%s Source_to_Sink, turn to PD Flow\n", "pd_tcp_notifier_call");
		return NOTIFY_OK;
	}
	return NOTIFY_OK;
}

static enum power_supply_property tran_psy_props[] = {
	POWER_SUPPLY_PROP_STATUS,
};

static int tran_psy_get_property(struct power_supply *psy, enum power_supply_property psp,
				 union power_supply_propval *val)
{
	return psp == POWER_SUPPLY_PROP_STATUS ? 0 : -EINVAL;
}

static int tran_psy_set_property(struct power_supply *psy, enum power_supply_property psp,
				 const union power_supply_propval *val)
{
	return 0;
}

static int tran_prop_is_writeable(struct power_supply *psy, enum power_supply_property psp)
{
	return 0;
}

static int tran_test_probe(struct platform_device *pdev)
{
	struct power_supply_config cfg = {};
	struct tran_auto_test *tat;
	int ret, i;

	pr_info("%s\n", "tran_test_probe");
	tat = devm_kzalloc(&pdev->dev, 0x100, GFP_KERNEL);
	if (!tat)
		return -ENOMEM;
	run_path = devm_kmalloc(&pdev->dev, TRAN_RUN_PATH_SIZE, GFP_KERNEL);
	if (!run_path)
		return -ENOMEM;

	tat->dev = &pdev->dev;
	tat->fields = tran_sysfs_field_tbl;
	mutex_init(&tat->ops_lock);

	tat->tcpc = tcpc_dev_get_by_name("type_c_port0");
	if (!tat->tcpc) {
		pr_err("%s get tcpc device type_c_port0 fail\n", "tran_test_probe");
		return -ENODEV;
	}

	tat->psy_desc.name = "tran-auto-test";
	tat->psy_desc.type = POWER_SUPPLY_TYPE_BATTERY;
	tat->psy_desc.properties = tran_psy_props;
	tat->psy_desc.num_properties = ARRAY_SIZE(tran_psy_props);
	tat->psy_desc.get_property = tran_psy_get_property;
	tat->psy_desc.set_property = tran_psy_set_property;
	tat->psy_desc.property_is_writeable = tran_prop_is_writeable;
	cfg.drv_data = tat;

	tat->psy = devm_power_supply_register(&pdev->dev, &tat->psy_desc, &cfg);
	if (IS_ERR(tat->psy)) {
		pr_err("Failed to register battery psy\n");
		ret = PTR_ERR(tat->psy);
		pr_err("%s: Failed to register tat psy\n", "tran_test_probe");
		return ret;
	}

	if (tran_test_check_psy(tat))
		pr_err("[%s]psy is not rdy\n", "tran_test_probe");

	for (i = 0; i < ARRAY_SIZE(tran_sysfs_field_tbl); i++)
		tran_test_sysfs_attrs[i] = &tran_sysfs_field_tbl[i].attr.attr;
	tran_test_sysfs_attrs[i] = NULL;
	ret = sysfs_create_group(&tat->psy->dev.kobj, &tran_test_sysfs_attr_group);
	if (ret)
		pr_err("%s: create sysfs group failed:%d\n", "tran_test_probe", ret);

	tat->pd_nb.notifier_call = pd_tcp_notifier_call;
	ret = register_tcp_dev_notifier(tat->tcpc, &tat->pd_nb, TCP_NOTIFY_TYPE_ALL);
	if (ret < 0) {
		pr_err("%s: register tcpc notifer fail\n", "tran_test_probe");
		return -EINVAL;
	}
	pr_info("%s done\n", "tran_test_probe");
	return 0;
}

static void tran_test_remove(struct platform_device *pdev)
{
	pr_info("%s\n", "tran_test_remove");
}

static int tran_test_suspend(struct device *dev)
{
	return 0;
}

static int tran_test_resume(struct device *dev)
{
	return 0;
}

static const struct dev_pm_ops tran_auto_test_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(tran_test_suspend, tran_test_resume)
};

static const struct of_device_id tran_auto_test_match[] = {
	{ .compatible = "tran,auto_test" },
	{ }
};
MODULE_DEVICE_TABLE(of, tran_auto_test_match);

static struct platform_driver tran_auto_test_driver = {
	.probe = tran_test_probe,
	.remove = tran_test_remove,
	.driver = {
		.name = "tran-auto-test",
		.of_match_table = tran_auto_test_match,
		.pm = &tran_auto_test_pm_ops,
	},
};
module_platform_driver(tran_auto_test_driver);

MODULE_DESCRIPTION("mt-charger-detection");
MODULE_AUTHOR("MediaTek");
MODULE_LICENSE("GPL v2");
