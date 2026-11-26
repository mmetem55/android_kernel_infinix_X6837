// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion additions to the MediaTek charger framework.
 *
 * Reconstructed from the Transsion X6837 mtk_charger_framework.ko: the
 * functions that exist only in the vendor binary (notify table, AI charging
 * upload, battery-cycle CV, recharge timer, FTM ioctl, tusb NTC, sysfs).
 */

#include <linux/alarmtimer.h>
#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/iio/consumer.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/uaccess.h>

#include "mtk_charger.h"
#include "mtk_battery.h"
#include "mtk_gauge.h"
#include "tran_mtk_charger.h"
#include "tran_usb_switch.h"
#include "tran_pe5.h"
#include "tran_common_class.h"
#include "transsion_tranlog.h"

extern bool mtk_is_charger_on(struct mtk_charger *info);

#define TRAN_RECHARGE_DELAY_S	180
#define TRAN_AICHG_TID		0xd96e64c110ULL
#define TRAN_AICHG_IMP		0xd84
#define TRAN_TUSB_PULLUP_MV	1800
#define TRAN_TUSB_PULLUP_OHM	100000
#define TRAN_TUSB_DEFAULT_TEMP	250
#define TRAN_DEF_R_BAT_COMP		0x28
#define TRAN_DEF_V_COMP_MAX		100000
#define TRAN_DEF_V_COMP_MIN_STEP	10000
#define TRAN_DEF_FFC_BATTERY_CV		0x445c00
#define TRAN_DEF_FFC_EOC		520000
#define TRAN_DEF_NON_FFC_EOC		120000
#define TRAN_DEF_TA_AC_CURRENT		3000000
#define TRAN_DEF_NON_STD_AC_CURRENT	1180000
#define TRAN_DEF_DV2_VMAX		10500000
#define TRAN_DEF_DUAL_RATIO		0x32
#define TRAN_PROP_CHG_CTRL_NAME	"tran_chg_control"

/* usb_switch psy private data: byte that says "DCP is a fast TA" */

static int adapter_capacity;
static int last_soc_tid;
static int pass_80_soc;
static int upload_current;
static int real_upload_current;
static int upload_tims;
static ktime_t aichg_begin_time;
static ktime_t aichg_end_time;

/* ntc table of the TSBUS thermistor: {temp (C), resistance (ohm)} */
static const int tran_btscharger_temperature_table[][2] = {
	{-30, 2197860}, {-25, 1583660}, {-20, 1153370}, {-15, 848600},
	{-10, 630470}, {-5, 472780}, {0, 357700}, {5, 272930},
	{10, 209950}, {15, 162770}, {20, 127130}, {25, 100000},
	{30, 79200}, {35, 63140}, {40, 50650}, {45, 40880},
	{50, 33190}, {55, 27090}, {60, 22230}, {65, 18340},
	{70, 15210}, {75, 12670}, {80, 10600}, {85, 8910},
	{90, 7520}, {95, 6370}, {100, 5420}, {105, 4630},
	{110, 3970}, {115, 3420}, {120, 2951}, {125, 2560},
};

/* ---- notify table ----------------------------------------------------- */

static void tran_notify_set(struct mtk_charger *info, int idx, u32 id,
			    bool set, bool report, bool restore,
			    const char *msg)
{
	struct tran_notify_item *item = &info->tran.notify_tbl[idx];

	if (report && msg)
		pr_info("tran notify %s trigger\n", msg);
	item->id = id;
	item->set = set;
	item->report = report;
	item->restore = restore;
}

static void tran_notify_water_detect_setting_handler(struct mtk_charger *info,
						     int idx)
{
	bool on = info->tran.tran_flags & TRAN_CTRL_WATER_DETECT;

	tran_notify_set(info, idx, 1, on, on, !on,
			on ? "TRAN_WATER_DETECT" : NULL);
}

static void tran_notify_ai_chg_setting_handler(struct mtk_charger *info,
					       int idx)
{
	bool on = info->tran.tran_flags & TRAN_CTRL_AI_CHG;

	tran_notify_set(info, idx, 2, false, on, true,
			on ? "TRAN_AI_CHG" : NULL);
}

static void tran_notify_adapter_control_setting_handler(struct mtk_charger *info,
							int idx)
{
	bool on = info->tran.tran_flags & TRAN_CTRL_AI_CHG;

	tran_notify_set(info, idx, 8, false, on, true,
			on ? "TRAN_ADAPTER_CONTROL" : NULL);
}

static void tran_notify_code_handler(struct mtk_charger *info, int idx,
				     u32 bit, const char *msg)
{
	bool on = info->notify_code & bit;

	tran_notify_set(info, idx, bit == CHG_VBUS_OV_STATUS ? 1 : bit, on, on,
			!on, on ? msg : NULL);
}

static void tran_notify_vbus_ov_setting_handler(struct mtk_charger *info,
						int idx)
{
	tran_notify_code_handler(info, idx, CHG_VBUS_OV_STATUS,
				 "CHG_VBUS_OV_STATUS");
}

static void tran_notify_bat_ht_55_setting_handler(struct mtk_charger *info,
						  int idx)
{
	tran_notify_code_handler(info, idx, TRAN_CHG_BAT_HT_55_STATUS,
				 "CHG_BAT_HT_55_STATUS");
}

static void tran_notify_bat_ht_58_setting_handler(struct mtk_charger *info,
						  int idx)
{
	tran_notify_code_handler(info, idx, TRAN_CHG_BAT_HT_58_STATUS,
				 "CHG_BAT_HT_58_STATUS");
}

static void tran_notify_bat_lt_0_setting_handler(struct mtk_charger *info,
						 int idx)
{
	tran_notify_code_handler(info, idx, TRAN_CHG_BAT_LT_0_STATUS,
				 "CHG_BAT_LT_0_STATUS");
}

static void tran_notify_bat_lt_18_setting_handler(struct mtk_charger *info,
						  int idx)
{
	tran_notify_code_handler(info, idx, TRAN_CHG_BAT_LT_18_STATUS,
				 "CHG_BAT_LT_18_STATUS");
}

static void (* const tran_notify_handlers[TRAN_NOTIFY_MAX])(struct mtk_charger *,
							    int) = {
	[TRAN_NOTIFY_WATER_DETECT]	= tran_notify_water_detect_setting_handler,
	[TRAN_NOTIFY_AI_CHG]		= tran_notify_ai_chg_setting_handler,
	[TRAN_NOTIFY_ADAPTER_CONTROL]	= tran_notify_adapter_control_setting_handler,
	[TRAN_NOTIFY_VBUS_OV]		= tran_notify_vbus_ov_setting_handler,
	[TRAN_NOTIFY_BAT_HT_55]		= tran_notify_bat_ht_55_setting_handler,
	[TRAN_NOTIFY_BAT_HT_58]		= tran_notify_bat_ht_58_setting_handler,
	[TRAN_NOTIFY_BAT_LT_0]		= tran_notify_bat_lt_0_setting_handler,
	[TRAN_NOTIFY_BAT_LT_18]		= tran_notify_bat_lt_18_setting_handler,
};

/*
 * Refresh the notify table and fold it into the three decisions the routine
 * thread acts on: stop charging (discharging), keep the charging icon
 * (icon_exist) and put the charger into HZ mode (chg_hz).
 */
void tran_charger_control_check(struct mtk_charger *info)
{
	struct tran_chg_ext *t = &info->tran;
	bool discharging = false, icon = true, hz = false;
	int i;

	if (!t->notify_tbl)
		return;

	for (i = 0; i < TRAN_NOTIFY_MAX; i++)
		tran_notify_handlers[i](info, i);

	for (i = 0; i < TRAN_NOTIFY_MAX; i++) {
		struct tran_notify_item *item = &t->notify_tbl[i];

		if (item->report)
			discharging = true;
		if (!item->restore)
			icon = false;
		if (item->set)
			hz = true;
		pr_info("%s: owner:%d tran_discharging:%d, tran_icon_exist:%d, tran_chg_hz:%d\n",
			__func__, i, item->report, item->restore, item->set);
	}
	t->discharging = discharging;
	t->icon_exist = icon;
	t->chg_hz = hz;
	pr_info("%s: tran_discharging:%d, tran_icon_exist:%d, tran_chg_hz:%d\n",
		__func__, discharging, icon, hz);
}

/* present "discharging" in the battery psy while a tran source holds charging */
void tran_battery_status_update(struct mtk_charger *info)
{
	struct tran_chg_ext *t = &info->tran;
	union power_supply_propval val = { .intval = 0 };
	struct power_supply *psy = power_supply_get_by_name("battery");
	bool changed, refresh;

	if (!psy) {
		chr_err("%s:can't get battery psy!\n", "mtk_battery_status_update");
		return;
	}
	power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &val);

	if (val.intval == POWER_SUPPLY_STATUS_CHARGING) {
		if (!t->icon_exist) {
			val.intval = POWER_SUPPLY_STATUS_DISCHARGING;
			power_supply_set_property(psy, POWER_SUPPLY_PROP_STATUS, &val);
			t->fake_discharging = true;
			refresh = true;
		} else {
			refresh = t->fake_discharging;
		}
	} else {
		refresh = false;
		if (t->fake_discharging) {
			if (!t->icon_exist) {
				refresh = true;
			} else {
				val.intval = POWER_SUPPLY_STATUS_CHARGING;
				power_supply_set_property(psy, POWER_SUPPLY_PROP_STATUS, &val);
				t->fake_discharging = false;
			}
		}
	}

	if (refresh) {
		changed = t->status_changed;
		if (!changed)
			power_supply_changed(info->psy1);
		t->status_changed = changed ? true : t->fake_discharging;
	} else {
		if (t->status_changed)
			power_supply_changed(info->psy1);
		t->status_changed = t->status_changed ? t->fake_discharging : false;
	}
	power_supply_put(psy);
	chr_err("%s: set battery charging status:%d!\n",
		"mtk_battery_status_update", val.intval);
}

void tran_chg_hz_update(struct mtk_charger *info)
{
	struct tran_chg_ext *t = &info->tran;

	if (!t->chg_hz) {
		if (t->hz_state) {
			charger_dev_enable_hz(info->chg1_dev, false);
			t->hz_state = false;
		}
	} else if (!t->hz_state) {
		charger_dev_enable_hz(info->chg1_dev, true);
		t->hz_state = true;
	}
}

/* ---- helpers ------------------------------------------------------------ */

struct mtk_charger *get_mtk_charger(void)
{
	struct power_supply *psy = power_supply_get_by_name("mtk-master-charger");
	struct mtk_charger *info;

	if (!psy) {
		chr_err("%s Couldn't get chg_psy\n", __func__);
		return NULL;
	}
	info = power_supply_get_drvdata(psy);
	power_supply_put(psy);
	return info;
}
EXPORT_SYMBOL(get_mtk_charger);

int mtk_chgstat_pump(struct mtk_charger *info)
{
	char *envp[] = { "CHGSTAT=PUMPSTAT=1", NULL };
	int ret;

	if (IS_ERR_OR_NULL(info))
		return 0;

	chr_err("%s: 0x%x\n", __func__, info->notify_code);
	ret = kobject_uevent_env(&info->pdev->dev.kobj, KOBJ_CHANGE, envp);
	if (ret)
		chr_err("%s: kobject_uevent_fail, ret=%d", __func__, ret);
	return ret;
}
EXPORT_SYMBOL(mtk_chgstat_pump);

void mtk_get_tusb_temp(int *tusb)
{
	struct mtk_charger *info = get_mtk_charger();
	int mv = 0, ret, i;
	long long r;
	int temp = TRAN_TUSB_DEFAULT_TEMP;

	if (!info) {
		chr_err("obtain mtk info failed\n");
		goto out;
	}
	if (IS_ERR_OR_NULL(info->tran.tusb_chan)) {
		chr_err("tusb channel err!\n");
		goto out;
	}

	ret = iio_read_channel_processed(info->tran.tusb_chan, &mv);
	if (ret < 0) {
		chr_err("%s: fail(%d)\n", __func__, ret);
		goto out;
	}

	/* 1.8V pull-up (100k): ntc = v * 100000 / (1800 - v) */
	r = (TRAN_TUSB_PULLUP_MV - mv) ? div_s64((s64)mv * TRAN_TUSB_PULLUP_OHM,
						  TRAN_TUSB_PULLUP_MV - mv) : 0;

	if (r >= tran_btscharger_temperature_table[0][1]) {
		temp = -30;
	} else if (r <= 2560) {
		temp = 125;
	} else {
		int n = ARRAY_SIZE(tran_btscharger_temperature_table);

		temp = 0;
		for (i = 0; i + 1 < n; i++) {
			int r0 = tran_btscharger_temperature_table[i][1];
			int r1 = tran_btscharger_temperature_table[i + 1][1];
			int t0 = tran_btscharger_temperature_table[i][0];
			int t1 = tran_btscharger_temperature_table[i + 1][0];

			if (r < r1)
				continue;
			if (r0 != r1)
				temp = (short)(((t1 * (r0 - (int)r) +
						 t0 * ((int)r - r1)) * 10) /
					       (r0 - r1));
			break;
		}
	}
	chr_err("%s val = %d, ntc = %lld TSBUS_TMP = %d\n", "adc_to_tmp", mv, r,
		temp);

	*tusb = temp;
	/* -19.9 .. 59.9 C is the plausible range */
	if (temp + 199U < 799) {
		chr_err("obtain tusb: %d\n", *tusb);
		return;
	}
	chr_err("tusb not in range %d, use default\n", *tusb);
out:
	*tusb = TRAN_TUSB_DEFAULT_TEMP;
}
EXPORT_SYMBOL(mtk_get_tusb_temp);

void pe50_reset_status(void)
{
	struct chg_alg_device *alg = get_chg_alg_by_name("pe5");

	chg_alg_set_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_STATUS, 0);
	chg_alg_set_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_TAPER, 0);
}

struct tran_usb_switch *tran_get_switch_device(void)
{
	struct power_supply *psy = power_supply_get_by_name("usb_switch");
	struct tran_usb_switch *data;

	if (!psy) {
		pr_info("%s Couldn't get switch device psy\n", __func__);
		return NULL;
	}
	data = power_supply_get_drvdata(psy);
	power_supply_put(psy);
	return data;
}

int get_rfc_switch_status(void)
{
	struct tran_usb_switch *sw = tran_get_switch_device();

	if (!sw) {
		chr_err("%s Couldn't get switch device psy\n", __func__);
		return -EINVAL;
	}
	chr_err("%s rfc_dcp_ta=%d\n", __func__, sw->rfc_dcp_ta);
	return sw->rfc_dcp_ta;
}

/* ---- CV compensation / cycle CV ----------------------------------------- */

int tran_get_cv_comp(struct mtk_charger *info, int cv)
{
	int comp = 0, v = cv, cur;

	if ((info->sw_jeita.sm & ~1) != 4 && info->chr_type == 5 &&
	    info->usb_type == 2) {
		cur = get_battery_current(info);
		v = max(cur, 0) * info->tran.cv_comp_ratio;
		comp = info->tran.cv_comp_max;
		if (v <= info->tran.cv_comp_max) {
			comp = 0;
			if (info->tran.cv_comp_min <= v)
				comp = v;
		}
		v = comp + cv;
	}
	pr_info("%s cv:%d v_comp:%d\n", __func__, cv, comp);
	return v;
}

int tran_switch_set_bat_cycle_cv(struct mtk_charger *info)
{
	struct tran_chg_ext *t = &info->tran;
	const int *thr = t->cycle_thr_test;
	int cycle = t->cycle_test;
	int cv;

	if (!cycle) {
		cycle = t->bat_cycle;
		if (!t->cycle_thr_test[0])
			thr = t->cycle_thr_dt;
	}

	if (cycle >= thr[2])
		cv = t->cv_lv[2];
	else if (cycle >= thr[1])
		cv = t->cv_lv[1];
	else if (cycle >= thr[0])
		cv = t->cv_lv[0];
	else
		cv = t->cv_default;

	t->bat_cycle_cv = cv;
	pr_info("%s:%d %d %d\n", __func__, t->cycle_test, t->bat_cycle, cv);
	return 0;
}

/* ---- AI charging upload -------------------------------------------------- */

static void upload_battery_msg(struct mtk_charger *info)
{
	char *envp[] = { "AICHG_BIGDATA=1", NULL };
	struct tranlog_msg *msg;
	int ret;

	chr_err("upload_battery_msg imp=%d,cap=%d,eoc=%d,cur=%d,soc=%d,upload_tims=%d \n",
		TRAN_AICHG_IMP, g_tran_qmax, info->tran.eoc, upload_current,
		get_uisoc(info), upload_tims);

	ret = kobject_uevent_env(&info->pdev->dev.kobj, KOBJ_CHANGE, envp);
	if (ret)
		chr_err("%s: kobject_uevent_fail, ret=%d", __func__, ret);

	msg = alloc_msg();
	if (!msg)
		return;
	msg_put_int(&msg, "imp", TRAN_AICHG_IMP);
	msg_put_int(&msg, "cap", g_tran_qmax);
	msg_put_int(&msg, "eoc", info->tran.eoc);
	msg_put_int(&msg, "cur", upload_current);
	msg_put_int(&msg, "soc", get_uisoc(info));
	msg_put_int(&msg, "sec", upload_tims);
	submit_msg(&msg, 1, TRAN_AICHG_TID, "aichg");
	pass_80_soc = 0;
	aichg_begin_time = ktime_get_boottime();
	free_msg(&msg);
}

void tran_aichg_upload(struct mtk_charger *info)
{
	if (last_soc_tid == 78 && get_uisoc(info) == 79) {
		pass_80_soc = 1;
		upload_current = get_battery_current(info);
		aichg_begin_time = ktime_get_boottime();
	}

	if (info->tran.ai_disable_charger == 0) {
		if (pass_80_soc == 1) {
			aichg_end_time = ktime_get_boottime();
			upload_tims = div_s64(ktime_to_ns(ktime_sub(aichg_end_time,
								     aichg_begin_time)),
					      NSEC_PER_SEC);
			if (!mtk_is_charger_on(info) ||
			    (last_soc_tid == 99 && get_uisoc(info) == 100))
				upload_battery_msg(info);
		} else {
			real_upload_current = get_battery_current(info);
		}
	}
	last_soc_tid = get_uisoc(info);
}

/* ---- lock charging / high temp ------------------------------------------ */

static void tran_report_lock_charging(struct mtk_charger *info, bool full)
{
	char *envp[] = { "CHGSTAT=1", NULL };
	int ret;

	if (full) {
		chr_err("high temp charger full, report uevent\n");
		info->tran.lock_charging = true;
		info->notify_code |= TRAN_CHG_LOCK_CHARGING_STATUS;
	} else {
		chr_err("high temp recharger, report uevent\n");
		info->tran.lock_charging = false;
		info->notify_code &= ~TRAN_CHG_LOCK_CHARGING_STATUS;
	}
	chr_err("%s: 0x%x\n", "mtk_chgstat_notify", info->notify_code);
	ret = kobject_uevent_env(&info->pdev->dev.kobj, KOBJ_CHANGE, envp);
	if (ret)
		chr_err("%s: kobject_uevent_fail, ret=%d", "mtk_chgstat_notify",
			ret);
}

void tran_high_temp_lock_uisoc_check(struct mtk_charger *info)
{
	int uisoc;

	if (!get_charger_type(info) || !info->tran.high_temp_lock_uisoc)
		return;

	uisoc = get_uisoc(info);
	if (info->enable_sw_jeita && uisoc < 100 && info->sw_jeita.sm >= 4) {
		if (info->tran.lock_charging)
			return;
		tran_report_lock_charging(info, true);
	} else {
		if (info->sw_jeita.sm >= 4 || !info->tran.lock_charging)
			return;
		tran_report_lock_charging(info, false);
	}
}

/* ---- recharge timer ------------------------------------------------------ */

void mtk_start_alarm_recharger_timer(struct mtk_charger *info)
{
	ktime_t end;

	if (alarm_try_to_cancel(&info->tran.recharger_alarm) < 0) {
		pr_err("%s: callback was running, skip timer\n", __func__);
		return;
	}
	end = ktime_add(ktime_get_boottime(), ktime_set(TRAN_RECHARGE_DELAY_S, 0));
	alarm_start(&info->tran.recharger_alarm, end);
	pr_info("%s: alarm hweoc timer start:%d\n", __func__, TRAN_RECHARGE_DELAY_S);
}

static enum alarmtimer_restart mtk_alarm_timer_recharger_func(struct alarm *alarm,
							      ktime_t now)
{
	struct mtk_charger *info = container_of(alarm, struct mtk_charger,
						tran.recharger_alarm);

	queue_work(system_wq, &info->tran.recharger_work);
	chr_err("%s: alarm recharger timer func run succ\n", __func__);
	return ALARMTIMER_NORESTART;
}

static void mtk_recharger_work(struct work_struct *work)
{
	struct mtk_charger *info = container_of(work, struct mtk_charger,
						tran.recharger_work);

	pr_info("start recharger\n");
	charger_dev_enable_termination(info->chg1_dev, false);
	charger_dev_enable(info->chg1_dev, false);
	msleep(200);
	charger_dev_enable(info->chg1_dev, true);
	charger_dev_enable_termination(info->chg1_dev, true);
	info->tran.recharge_pending = true;
	_wake_up_charger(info);
}

/* ---- battery cycle ------------------------------------------------------ */

static void reset_battery_cycle_work_func(struct work_struct *work)
{
	struct mtk_charger *info = get_mtk_charger();
	struct power_supply *psy;
	struct mtk_gauge *gauge;
	char buf[0x40];
	char *envp[] = { buf, NULL };

	if (!info) {
		chr_err("[%s]mtk_charger is not rdy\n", __func__);
		return;
	}
	psy = power_supply_get_by_name("mtk-gauge");
	gauge = psy ? power_supply_get_drvdata(psy) : NULL;
	if (psy)
		power_supply_put(psy);
	if (!gauge) {
		chr_err("[%s]mtk_gauge is not rdy\n", __func__);
		return;
	}

	chr_err("is_bat_plugout %d\n", gauge->hw_status.is_bat_plugout);
	if (gauge->hw_status.is_bat_plugout) {
		info->tran.reset_bat_cycle = 1;
		snprintf(buf, sizeof(buf), "RESET_BC:%d,", 1);
		kobject_uevent_env(&info->pdev->dev.kobj, KOBJ_CHANGE, envp);
	}
}

/* ---- tran_chg_control tran_device ---------------------------------------- */

static int tran_chg_control_set_property(struct tran_device *dev,
					 enum tran_common_prop prop,
					 const union com_propval *val)
{
	struct mtk_charger *info = tran_get_data(dev);

	switch ((int)prop) {
	case TRAN_CTRL_PROP_SET_FLAGS:
		info->tran.tran_flags |= val->intval;
		break;
	case TRAN_CTRL_PROP_CLR_FLAGS:
		info->tran.tran_flags &= ~val->intval;
		break;
	default:
		return -EINVAL;
	}
	_wake_up_charger(info);
	return 0;
}

static int tran_chg_control_get_property(struct tran_device *dev,
					 enum tran_common_prop prop,
					 union com_propval *val)
{
	struct mtk_charger *info = tran_get_data(dev);

	switch ((int)prop) {
	case TRAN_CTRL_PROP_BAT_TEMP:
		val->intval = get_battery_temperature(info);
		break;
	case TRAN_CTRL_PROP_BAT_CURRENT:
		val->intval = get_battery_current(info);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct tran_ops tran_chg_control_ops = {
	.set_prop = tran_chg_control_set_property,
	.get_prop = tran_chg_control_get_property,
};

static const struct tran_properties tran_chg_control_props = {
	.alias_name = TRAN_PROP_CHG_CTRL_NAME,
};

/* ---- charger_ftm character device --------------------------------------- */

#define CHARGER_FTM_MAGIC		'k'
#define CHARGER_FTM_SLAVE_CNT		_IOR(CHARGER_FTM_MAGIC, 0x0d, int)
#define CHARGER_FTM_PRIMARY_EXIST	_IOR(CHARGER_FTM_MAGIC, 0x0e, int)
#define CHARGER_FTM_PRIMARY_CURR	_IOR(CHARGER_FTM_MAGIC, 0x0f, int)

static struct mtk_charger *charger_ftm_info;
static dev_t charger_devno;
static struct cdev *charger_cdev;
static struct class *charger_ftm_class;

static long charger_ftm_ioctl(struct file *file, unsigned int cmd,
			      unsigned long arg)
{
	void __user *uarg = (void __user *)arg;
	struct charger_device *dvchg;
	u32 val = 0;
	int ret = 0, ibat;

	switch (cmd) {
	case CHARGER_FTM_PRIMARY_CURR:
		dvchg = get_charger_by_name("primary_dvchg");
		if (!dvchg) {
			chr_err("[%s] get primary_dvchg failed\n", __func__);
			return 0;
		}
		charger_dev_get_adc(dvchg, ADC_CHANNEL_IBUS, &val, &val);
		val = (int)val / 1000;
		ibat = get_battery_current(charger_ftm_info);
		ret = copy_to_user(uarg, &val, sizeof(val));
		chr_err("[%s] PRIMARY_DIVIDER_CHARGER_CURR: %d,%d\n", __func__,
			val, ibat);
		break;
	case CHARGER_FTM_PRIMARY_EXIST:
		dvchg = get_charger_by_name("primary_dvchg");
		val = dvchg != NULL;
		ret = copy_to_user(uarg, &val, sizeof(val));
		chr_err("[%s] PRIMARY_DIVIDER_EXIST: %d\n", __func__, val);
		break;
	case CHARGER_FTM_SLAVE_CNT:
		if (!get_charger_by_name("primary_dvchg"))
			val = 0;
		else
			val = get_charger_by_name("secondary_dvchg") ? 2 : 1;
		ret = copy_to_user(uarg, &val, sizeof(val));
		chr_err("[%s] SLAVE_CHARGER_EXIST,and cnt: %d\n", __func__, val);
		break;
	default:
		chr_err("[%s] Error ID\n", __func__);
		return 0;
	}
	return ret;
}

static long charger_ftm_compat_ioctl(struct file *file, unsigned int cmd,
				     unsigned long arg)
{
	if (cmd == CHARGER_FTM_SLAVE_CNT) {
		if (!file->f_op->unlocked_ioctl)
			return -ENOTTY;
		return file->f_op->unlocked_ioctl(file, cmd,
						  (unsigned long)compat_ptr(arg));
	}
	chr_err("[%s] Error ID\n", __func__);
	return 0;
}

static int charger_ftm_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int charger_ftm_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations charger_ftm_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = charger_ftm_ioctl,
	.compat_ioctl = charger_ftm_compat_ioctl,
	.open = charger_ftm_open,
	.release = charger_ftm_release,
};

static void charger_ftm_init(struct mtk_charger *info)
{
	struct device *ftm_dev;

	charger_ftm_info = info;
	if (alloc_chrdev_region(&charger_devno, 0, 1, "charger_ftm") < 0) {
		chr_err("[%s]Can't get major num for charger_ftm\n", __func__);
		return;
	}
	charger_cdev = cdev_alloc();
	if (!charger_cdev) {
		chr_err("[%s]cdev_alloc fail\n", __func__);
		goto err_region;
	}
	charger_cdev->owner = THIS_MODULE;
	charger_cdev->ops = &charger_ftm_fops;
	if (cdev_add(charger_cdev, charger_devno, 1) < 0) {
		chr_err("[%s] cdev_add failed\n", __func__);
		goto err_cdev;
	}

	charger_ftm_class = class_create("charger_ftm");
	if (IS_ERR(charger_ftm_class)) {
		chr_err("[%s] class_create failed\n", __func__);
		charger_ftm_class = NULL;
		goto err_cdev;
	}
	ftm_dev = device_create(charger_ftm_class, NULL, charger_devno, NULL,
				"charger_ftm");
	if (IS_ERR(ftm_dev)) {
		chr_err("[%s] device_create failed\n", __func__);
		class_destroy(charger_ftm_class);
		charger_ftm_class = NULL;
		goto err_cdev;
	}
	pr_info("%s done\n", __func__);
	return;

err_cdev:
	cdev_del(charger_cdev);
	charger_cdev = NULL;
err_region:
	unregister_chrdev_region(charger_devno, 1);
}

/* ---- sysfs --------------------------------------------------------------- */

static ssize_t tran_aichg_disable_charger_show(struct device *dev,
					       struct device_attribute *attr,
					       char *buf)
{
	struct mtk_charger *info = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", info->tran.ai_disable_charger);
}

static ssize_t tran_aichg_disable_charger_store(struct device *dev,
						struct device_attribute *attr,
						const char *buf, size_t count)
{
	struct mtk_charger *info = dev_get_drvdata(dev);
	struct tran_chg_ext *t = &info->tran;
	union com_propval val = { .intval = TRAN_CTRL_AI_CHG };
	unsigned int in = 0;
	int prop;

	if (buf && count) {
		if (kstrtouint(buf, 10, &in))
			in = 0;
		t->ai_disable_charger = in;
		chr_err("[%s] aichg_discharging: %d\n", __func__,
			t->ai_disable_charger);
		if (t->ai_disable_charger == 110) {
			t->ai_disable_charger = 1;
			t->ai_disable_soc = 100;
		} else if (t->ai_disable_charger - 30U < 71) {
			t->ai_disable_charger = 0;
			t->ai_disable_soc = in;
		} else if (!t->ai_disable_charger) {
			t->ai_disable_soc = 100;
		}
	}

	if (IS_ERR_OR_NULL(t->ctrl_dev)) {
		chr_err("tran chg control device is NULL, please config tran_common_class\n");
		return count;
	}
	if (t->ai_disable_charger == 0)
		prop = TRAN_CTRL_PROP_CLR_FLAGS;
	else if (t->ai_disable_charger == 1)
		prop = TRAN_CTRL_PROP_SET_FLAGS;
	else
		return count;
	tran_dev_set_prop(t->ctrl_dev, prop, &val);
	return count;
}
static DEVICE_ATTR(tran_aichg_disable_charger, 0664,
		   tran_aichg_disable_charger_show,
		   tran_aichg_disable_charger_store);

static ssize_t tran_aichg_bigdata_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct mtk_charger *info = dev_get_drvdata(dev);

	return sprintf(buf, "%d %d %d %d %d %d\n", TRAN_AICHG_IMP, g_tran_qmax,
		       info->tran.eoc, real_upload_current, get_uisoc(info),
		       upload_tims);
}
static DEVICE_ATTR(tran_aichg_bigdata, 0444, tran_aichg_bigdata_show, NULL);

static ssize_t adapter_capacity_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	u32 power = adapter_capacity;
	int ta = 0;
	struct chg_alg_device *alg;

	alg = get_chg_alg_by_name("pe5");
	chg_alg_get_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_PE5_POWER,
			 (int *)&power);
	if (power == 0) {
		static const char * const names[] = { "pe2", "pe", "hvdcp20", "tc30" };
		int i;

		for (i = 0; i < ARRAY_SIZE(names); i++) {
			alg = get_chg_alg_by_name(names[i]);
			chg_alg_get_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_TA_READY,
					 &ta);
			if (ta)
				power = 0x12;
		}
		chr_err("%s: power = %d\n", __func__, power);
	} else {
		if (power == 0x41)
			power = 0x44;
		chr_err("get pe50 power = %d\n", power);
	}
	return sprintf(buf, "%u\n", power);
}

static ssize_t adapter_capacity_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct mtk_charger *info = dev_get_drvdata(dev);
	unsigned int val = 0;

	if (buf && count) {
		if (kstrtouint(buf, 16, &val))
			val = 0;
		adapter_capacity = val;
		chr_err("[%s] adapter_capacity: %d\n", __func__, adapter_capacity);
		mtk_chgstat_pump(info);
	}
	return count;
}
static DEVICE_ATTR_RW(adapter_capacity);

static ssize_t Charger_Type_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	static const char * const names[] = { "pe2", "pe", "hvdcp20", "tc30" };
	struct mtk_charger *info = get_mtk_charger();
	struct chg_alg_device *alg;
	int fast = 0, type = 0, i;
	bool any = false;

	if (!info) {
		pr_info("[%s]: mtk charger is not ready!\n", __func__);
		return sprintf(buf, "%d\n", 0);
	}

	type = get_charger_type(info);
	if (type != 0xc && type != 5)
		return sprintf(buf, "%d\n", 0);

	alg = get_chg_alg_by_name("pe5");
	if (alg) {
		chg_alg_get_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_TA_READY, &fast);
		if (get_rfc_switch_status() && fast) {
			type = 9;
			goto done;
		}
		chr_err("%s:rfc = %d is_ta_ready = %d\n", __func__,
			get_rfc_switch_status(), fast);
	}

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		alg = get_chg_alg_by_name(names[i]);
		chg_alg_get_prop(alg, (enum chg_alg_props)TRAN_ALG_PROP_TA_READY, &fast);
		if (alg && fast)
			any = true;
	}
	if (any)
		type = 10;
	type = (type - 9U < 2) ? type : 4;
done:
	pr_info("[%s]end is_fast_chr=%d,charger_type=%d\n", __func__, fast, type);
	return sprintf(buf, "%d\n", type);
}
static DEVICE_ATTR_RO(Charger_Type);

static ssize_t reset_nv_battery_cycle_show(struct device *dev,
					   struct device_attribute *attr,
					   char *buf)
{
	struct mtk_charger *info = dev_get_drvdata(dev);

	return sprintf(buf, "%d\n", info->tran.reset_bat_cycle);
}

static ssize_t reset_nv_battery_cycle_store(struct device *dev,
					    struct device_attribute *attr,
					    const char *buf, size_t count)
{
	struct mtk_charger *info = dev_get_drvdata(dev);
	char msg[16] = {};
	char *envp[] = { msg, NULL };
	int v = 0;

	if (kstrtoint(buf, 10, &v) == 0 && v == 1) {
		info->tran.reset_bat_cycle = 1;
		snprintf(msg, sizeof(msg), "RESET_BC:%d,", 1);
		kobject_uevent_env(&info->pdev->dev.kobj, KOBJ_CHANGE, envp);
	}
	return count;
}
static DEVICE_ATTR_RW(reset_nv_battery_cycle);

void tran_send_bat_cycle_uevent(struct mtk_charger *info)
{
	struct power_supply *psy = power_supply_get_by_name("mtk-gauge");
	char msg[64] = {};
	char *envp[] = { msg, NULL };
	struct mtk_gauge *gauge;

	if (!psy)
		return;
	gauge = power_supply_get_drvdata(psy);
	power_supply_put(psy);
	if (!gauge || !gauge->gm)
		return;
	snprintf(msg, sizeof(msg), "BAT_CYCLE:%d", gauge->gm->bat_cycle);
	kobject_uevent_env(&info->pdev->dev.kobj, KOBJ_CHANGE, envp);
}

static ssize_t tran_battery_cycle_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct mtk_charger *info = dev_get_drvdata(dev);

	tran_send_bat_cycle_uevent(info);
	return sprintf(buf, "%d\n", info->tran.bat_cycle);
}

static ssize_t tran_battery_cycle_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct mtk_charger *info = dev_get_drvdata(dev);
	u32 v[2] = {};

	/* the user space daemon writes two raw native ints */
	memcpy(v, buf, min(count, sizeof(v)));
	info->tran.bat_cycle = v[0];
	chr_err("%s: cycle_cnt = %d, last_bat_cycle = %d\n", __func__, v[0], v[1]);
	return count;
}
static DEVICE_ATTR_RW(tran_battery_cycle);

static ssize_t ffc_status_cv_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct mtk_charger *info = dev_get_drvdata(dev);
	struct chg_alg_device *alg = get_chg_alg_by_name("pe5");
	struct pe50_algo_info *pe5 = alg ? alg->driver_data : NULL;
	u32 cv = info->tran.ffc_cv;
	int ffc = 0;

	if (info->tran.ffc_en) {
		ffc = info->tran.ffc_en;
		if (alg && chg_alg_is_algo_running(alg) && pe5)
			cv = pe5->data->vbat_cv;
	}
	return sprintf(buf, "%d %d\n", ffc, cv);
}
static DEVICE_ATTR_RO(ffc_status_cv);

static ssize_t cycle_test_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct mtk_charger *info = dev_get_drvdata(dev);
	struct tran_chg_ext *t = &info->tran;

	return sprintf(buf, "%d %d %d %d\n", t->cycle_test, t->cycle_thr_test[0],
		       t->cycle_thr_test[1], t->cycle_thr_test[2]);
}

static ssize_t cycle_test_store(struct device *dev,
				struct device_attribute *attr, const char *buf,
				size_t count)
{
	struct mtk_charger *info = dev_get_drvdata(dev);
	struct tran_chg_ext *t = &info->tran;
	int cyc = 0, a = 0, b = 0, c = 0;

	if (sscanf(buf, "%d %d %d %d", &cyc, &a, &b, &c) == 4) {
		t->cycle_test = cyc;
		t->cycle_thr_test[0] = a;
		t->cycle_thr_test[1] = b;
		t->cycle_thr_test[2] = c;
	}
	return count;
}
static DEVICE_ATTR_RW(cycle_test);

static struct attribute *tran_chg_attrs[] = {
	&dev_attr_tran_aichg_disable_charger.attr,
	&dev_attr_tran_aichg_bigdata.attr,
	&dev_attr_adapter_capacity.attr,
	&dev_attr_Charger_Type.attr,
	&dev_attr_reset_nv_battery_cycle.attr,
	&dev_attr_tran_battery_cycle.attr,
	&dev_attr_ffc_status_cv.attr,
	&dev_attr_cycle_test.attr,
	NULL,
};

static const struct attribute_group tran_chg_attr_group = {
	.attrs = tran_chg_attrs,
};

/* ---- probe / remove ------------------------------------------------------- */

int tran_chg_ext_probe(struct mtk_charger *info)
{
	struct device *dev = &info->pdev->dev;
	struct device_node *np = dev->of_node;
	struct tran_chg_ext *t = &info->tran;
	int ret;

	t->icon_exist = true;
	t->high_temp_lock_uisoc = of_property_read_bool(np, "enable_high_temp_lock_uisoc");
	t->ffc_sw_eoc = of_property_read_bool(np, "ffc_sw_eoc");
	t->get_vbus_by_dvchg = of_property_read_bool(np, "get_vbus_by_dvchg");
	t->long_life_recharge_en = of_property_read_bool(np, "long_life_recharge_en");
	t->battery_drop_cv_en = of_property_read_bool(np, "battery_drop_cv_en");

	t->cv_comp_ratio = TRAN_DEF_R_BAT_COMP;
	of_property_read_u32(np, "r_bat_comp", &t->cv_comp_ratio);
	t->cv_comp_max = TRAN_DEF_V_COMP_MAX;
	of_property_read_u32(np, "v_comp_max", &t->cv_comp_max);
	t->cv_comp_min = TRAN_DEF_V_COMP_MIN_STEP;
	of_property_read_u32(np, "v_comp_min_step", &t->cv_comp_min);
	t->cv_default = TRAN_DEF_FFC_BATTERY_CV;
	of_property_read_u32(np, "ffc_battery_cv", &t->cv_default);
	t->ffc_eoc = TRAN_DEF_FFC_EOC;
	of_property_read_u32(np, "ffc_eoc", &t->ffc_eoc);
	t->eoc = TRAN_DEF_NON_FFC_EOC;
	of_property_read_u32(np, "non_ffc_eoc", &t->eoc);
	t->aicl_lower_limit = 500000;
	of_property_read_u32(np, "input_current_limit_by_aicl_lower_limit",
			     &t->aicl_lower_limit);
	t->ta_ac_charger_current = TRAN_DEF_TA_AC_CURRENT;
	of_property_read_u32(np, "ta_ac_charger_current", &t->ta_ac_charger_current);
	t->non_std_ac_charger_current = TRAN_DEF_NON_STD_AC_CURRENT;
	of_property_read_u32(np, "non_std_ac_charger_current",
			     &t->non_std_ac_charger_current);
	t->dv2_charger_voltage_max = TRAN_DEF_DV2_VMAX;
	of_property_read_u32(np, "dv2_charger_voltage_max", &t->dv2_charger_voltage_max);
	t->dual_chg_ratio = TRAN_DEF_DUAL_RATIO;
	of_property_read_u32(np, "dual_chg_current_limit_raito", &t->dual_chg_ratio);
	t->pd_above_18w_support = of_property_read_bool(np, "pd_above_18w_support");
	t->enable_ir_comp = of_property_read_bool(np, "enable_ir_comp");
	if (of_property_read_variable_u32_array(np, "ambient_temp", t->ambient_temp, 5, 0) < 0)
		chr_err("parse ambient_temp failed");
	if (of_property_read_variable_u32_array(np, "target_temp_array", t->target_temp, 5, 0) < 0)
		chr_err("parse target_temp_array failed");
	of_property_read_variable_u32_array(np, "dv2_ffc_gera_cv", (u32 *)t->cv_lv, 3, 0);
	of_property_read_variable_u32_array(np, "dv2_ffc_gera_cycle",
					    (u32 *)t->cycle_thr_dt, 3, 0);

	t->tusb_chan = devm_iio_channel_get(dev, "tusb");
	if (IS_ERR(t->tusb_chan))
		chr_err("parse tusb channel failed");

	t->ctrl_dev = tran_device_register(TRAN_PROP_CHG_CTRL_NAME, dev, info,
					   &tran_chg_control_ops,
					   &tran_chg_control_props);
	if (IS_ERR_OR_NULL(t->ctrl_dev))
		chr_err("register tran chg control device failed\n");

	t->notify_tbl = devm_kcalloc(dev, TRAN_NOTIFY_MAX, sizeof(*t->notify_tbl),
				     GFP_KERNEL);
	if (!t->notify_tbl) {
		chr_err("tran notify vote malloc failed\n");
		return -ENOMEM;
	}

	if (t->battery_drop_cv_en) {
		INIT_DELAYED_WORK(&t->reset_cycle_work, reset_battery_cycle_work_func);
		queue_delayed_work(system_unbound_wq, &t->reset_cycle_work, 7500);
	}
	if (t->long_life_recharge_en) {
		alarm_init(&t->recharger_alarm, ALARM_BOOTTIME,
			   mtk_alarm_timer_recharger_func);
		INIT_WORK(&t->recharger_work, mtk_recharger_work);
		chr_err("%s: alarm recharger timer init\n", "mtk_init_recharger_timer");
	}

	ret = sysfs_create_group(&dev->kobj, &tran_chg_attr_group);
	if (ret)
		dev_err(dev, "tran sysfs create failed: %d\n", ret);

	/* only meta/factory style boots (1, 4, 5, 6) get the ftm node */
	if (info->bootmode < 7 && (BIT(info->bootmode) & 0x72))
		charger_ftm_init(info);
	return 0;
}

void tran_chg_ext_remove(struct mtk_charger *info)
{
	struct tran_chg_ext *t = &info->tran;

	if (t->long_life_recharge_en) {
		alarm_cancel(&t->recharger_alarm);
		cancel_work_sync(&t->recharger_work);
	}
	if (t->battery_drop_cv_en)
		cancel_delayed_work_sync(&t->reset_cycle_work);
	sysfs_remove_group(&info->pdev->dev.kobj, &tran_chg_attr_group);
	if (charger_cdev) {
		if (charger_ftm_class) {
			device_destroy(charger_ftm_class, charger_devno);
			class_destroy(charger_ftm_class);
		}
		cdev_del(charger_cdev);
		unregister_chrdev_region(charger_devno, 1);
	}
	if (!IS_ERR_OR_NULL(t->ctrl_dev))
		tran_device_unregister(t->ctrl_dev);
}
