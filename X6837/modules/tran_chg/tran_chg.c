// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion charging policy glue (tran,chg_fun).
 *
 * Reconstructed from tran_chg.ko.  Implements JEITA / PCB temperature based
 * current limiting on top of the MediaTek charger framework, the monkey /
 * exhibition (capacity limited) charging modes, sale-tool fuel gauge
 * accounting and a few debug nodes.  Structures owned by other drivers are
 * reached through tran_chg_layout.h.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/proc_fs.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "charger_class.h"
#include "mtk_charger_algorithm_class.h"
#include "mtk_gauge.h"
#include "mtk_pd.h"
#include "mtk_battery.h"
#include "thermal_interface.h"
#include "tran_chg.h"
#include "tran_chg_layout.h"
#include "tran_common_class.h"

/* log levels, TRAN_THERMAL_LOG > 0 enables, > 1 is verbose */
static int TRAN_THERMAL_LOG = 2;
static int TRAN_SALE_LOG = 1;

#define PCB_TEMP_INVALID	(-127000)

/* ---------------------------------------------------------------------- */
/* state                                                                   */
/* ---------------------------------------------------------------------- */

int tran_is_aging_mode;
EXPORT_SYMBOL(tran_is_aging_mode);
int monkey_flag;
EXPORT_SYMBOL(monkey_flag);
int g_tran_qmax;
EXPORT_SYMBOL(g_tran_qmax);

static int kick_to_80;
static int g_ibat_temp_cur;
static int g_pep_conn;
static bool chg;			/* "enable_pcb_tml" */
static int g_18w_conn;
static int g_max_temp_delta;
static int memtest_input_current;
static int boot_mode = 0xb;

/* debugfs-like state written through "pcb_thermal_debug" */
static unsigned int Tpcb_store_ok;
static int Tmin_curr;
static unsigned int Tpcb_step_one;
static unsigned int Tpcb_step_two;
static int Tpcb_deal_curr_one;
static int Tpcb_deal_curr_two;

/* values from the device tree (defaults are applied in probe) */
static int pcb_temp_step_one, pcb_cur_step_one, pcb_temp_step_two;
static int pcb_cur_step_two, pcb_min_chg_cur;
static int wireless_pcb_temp_step_one, wireless_pcb_cur_step_one;
static int wireless_pcb_temp_step_two, wireless_pcb_cur_step_two;
static int wireless_pcb_min_chg_cur;
static int jeita_below_t0_chg_cur, jeita_t0_to_t1_chg_cur;
static int jeita_t2_to_t3_chg_cur, jeita_t3_to_t4_chg_cur;
static int jeita_above_t4_chg_cur;
static int jeita_below_t0_input_cur, jeita_t0_to_t1_input_cur;
static int jeita_t2_to_t3_input_cur, jeita_t3_to_t4_input_cur;
static int jeita_above_t4_input_cur;
static int jeita_below_t0_topoff_voltage, jeita_t0_to_t1_topoff_voltage;
static int jeita_t1_to_t2_topoff_voltage, jeita_t2_to_t3_topoff_voltage;
static int jeita_t3_to_t4_topoff_voltage, jeita_above_t4_topoff_voltage;

/* sale tool fuel gauge accounting */
static int g_tran_addtion_time;
static int g_tran_last_fg;
static int g_tran_test_total_fg;

static struct proc_dir_entry *tran_proc_limit_current_file;

/* ---------------------------------------------------------------------- */
/* helpers                                                                 */
/* ---------------------------------------------------------------------- */

struct mtk_charger *tran_get_mtk_charger(void)
{
	struct power_supply *psy;

	psy = power_supply_get_by_name("mtk-master-charger");
	if (psy && !IS_ERR(psy))
		return power_supply_get_drvdata(psy);
	return NULL;
}

/* battery capacity from the "gauge" supply, 50 when it is not available */
static int tran_get_uisoc(struct mtk_charger *info)
{
	struct power_supply **psy = &TRAN_MC(info, struct power_supply *,
					     MC_GAUGE_PSY);
	union power_supply_propval val = { };

	if (!*psy || IS_ERR(*psy)) {
		pr_err("%s retry to get bat_psy\n", "tran_get_uisoc");
		*psy = devm_power_supply_get_by_phandle(
			&TRAN_MC(info, struct platform_device *, MC_PDEV)->dev,
			"gauge");
	}
	if (!*psy || IS_ERR(*psy)) {
		pr_err("%s Couldn't get bat_psy\n", "tran_get_uisoc");
		return 50;
	}
	power_supply_get_property(*psy, POWER_SUPPLY_PROP_CAPACITY, &val);
	return val.intval;
}

static int tran_get_battery_temperature(struct mtk_charger *info)
{
	struct power_supply *psy = TRAN_MC(info, struct power_supply *,
					   MC_GAUGE_PSY);
	union power_supply_propval val = { };
	int temp;

	if (!psy || IS_ERR(psy)) {
		pr_err("%s Couldn't get bat_psy\n", "tran_get_battery_temperature");
		temp = 27;
	} else {
		power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val);
		temp = val.intval / 10;
	}
	pr_info("%s: bat_temp = %d\n", "tran_get_battery_temperature", temp);
	return temp;
}

/* 1 when the battery is in the cold (<= 0 C) range */
static int __maybe_unused get_temp_status(struct mtk_charger *info)
{
	int temp = tran_get_battery_temperature(info);

	if (temp == -127)
		return 0;
	return temp < 1;
}

int tran_chg_get_bootmode(struct device *dev)
{
	struct device_node *np;
	const u32 *tag;

	if (boot_mode != 0xb)
		return boot_mode;

	np = of_parse_phandle(dev->of_node, "bootmode", 0);
	if (!np) {
		pr_err("%s: failed to get boot mode phandle\n", __func__);
	} else {
		tag = of_get_property(np, "atag,boot", NULL);
		if (tag) {
			if (TRAN_THERMAL_LOG > 0)
				pr_notice("%s: size:0x%x tag:0x%x bootmode:0x%x boottype:0x%x\n",
					  __func__, tag[0], tag[1], tag[2],
					  tag[3]);
			return tag[2];
		}
		pr_err("%s: failed to get atag,boot\n", __func__);
	}
	return 0xb;
}
EXPORT_SYMBOL_GPL(tran_chg_get_bootmode);

void aging_mode_setup(void)
{
	struct device_node *np;
	const char *bootargs;

	np = of_find_node_opts_by_path("/chosen", NULL);
	if (!np) {
		pr_err("liml %s failed to of_chosen\n", __func__);
		return;
	}
	bootargs = of_get_property(np, "bootargs", NULL);
	if (!bootargs) {
		pr_err("liml %s failed to get bootargs\n", __func__);
		return;
	}
	tran_is_aging_mode = strstr(bootargs, "tran_aging_mode=1") != NULL;
	pr_err("liml %s tran_is_aging_mode=%d\n", __func__, tran_is_aging_mode);
}
EXPORT_SYMBOL(aging_mode_setup);

/* ---------------------------------------------------------------------- */
/* capacity limited charging (monkey / exhibition modes)                   */
/* ---------------------------------------------------------------------- */

void tran_ctl_aging_capacity(struct charger_device *chg_dev, bool en)
{
	static struct mtk_charger *info;
	int uisoc;
	bool allow;

	if (!info) {
		struct power_supply *psy;

		psy = power_supply_get_by_name("mtk-master-charger");
		if (!psy) {
			if (TRAN_THERMAL_LOG > 0)
				pr_notice("%s : get mtk-master-charger failed\n",
					  __func__);
			return;
		}
		info = power_supply_get_drvdata(psy);
		if (!info) {
			if (TRAN_THERMAL_LOG > 0)
				pr_notice("%s : get mtk-master-charger info failed\n",
					  __func__);
			return;
		}
	}

	if (monkey_flag != 2 && tran_is_aging_mode != 1) {
		if (monkey_flag == 6) {
			charger_dev_enable(chg_dev, true);
			charger_dev_enable_hz(chg_dev, false);
			if (TRAN_THERMAL_LOG > 0)
				pr_notice("[start]charger test:%d %d %d !!\n\r",
					  monkey_flag, tran_get_uisoc(info), 1);
			return;
		}
		if (monkey_flag == 5) {
			charger_dev_enable(chg_dev, false);
			charger_dev_enable_hz(chg_dev, true);
			if (TRAN_THERMAL_LOG > 0)
				pr_notice("[stop]charger test:%d %d %d !!\n\r",
					  monkey_flag, tran_get_uisoc(info), 0);
			return;
		}
		if (monkey_flag != 4) {
			if (kick_to_80 == 1) {
				charger_dev_enable_hz(chg_dev, false);
				if (TRAN_THERMAL_LOG > 0)
					pr_notice("recovery hiz state!!\n");
			}
			kick_to_80 = 0;
			charger_dev_enable(chg_dev, en);
			return;
		}

		/* monkey_flag == 4: keep the capacity between 40 and 70 % */
		if (tran_get_uisoc(info) >= 0x46)
			kick_to_80 = 1;
		else if (tran_get_uisoc(info) < 0x29)
			kick_to_80 = 0;

		charger_dev_enable(chg_dev, kick_to_80 == 0);
		charger_dev_enable_hz(chg_dev, kick_to_80 != 0);
		if (TRAN_THERMAL_LOG > 0) {
			uisoc = tran_get_uisoc(info);
			pr_notice("[charger]charger monkey test:%d %d %d %d !!\n\r",
				  monkey_flag, kick_to_80, uisoc,
				  kick_to_80 == 0);
		}
		return;
	}

	/* exhibition mode: stop at 75 %, resume below 70 % */
	if (tran_get_uisoc(info) >= 0x4b) {
		allow = false;
		kick_to_80 = 1;
	} else if (tran_get_uisoc(info) > 0x46) {
		allow = kick_to_80 == 0;
	} else {
		kick_to_80 = 0;
		allow = true;
	}
	charger_dev_enable(chg_dev, allow);
	charger_dev_enable_hz(chg_dev, !allow);
	if (TRAN_THERMAL_LOG > 0) {
		uisoc = tran_get_uisoc(info);
		pr_notice("[charger]charger EXHIBITION test:%d %d %d %d !!\n\r",
			  monkey_flag, kick_to_80, uisoc, allow);
	}
}
EXPORT_SYMBOL_GPL(tran_ctl_aging_capacity);

/* ---------------------------------------------------------------------- */
/* current limiting                                                        */
/* ---------------------------------------------------------------------- */

/* current offered by the active adapter, 0 when no algorithm is running */
static int charger_current(struct mtk_charger *info)
{
	struct chg_alg_device *alg;
	int cur = 0, i;

	g_18w_conn = 0;
	for (i = 0; i < MC_MAX_ALG; i++) {
		alg = TRAN_MC(info, struct chg_alg_device *,
			      MC_ALG + i * sizeof(void *));
		if (!alg || !chg_alg_is_algo_running(alg))
			continue;

		g_18w_conn = 1;
		if (alg->alg_id == TRAN_ALG_ID_PD) {
			/*
			 * mtk_pd keeps its state in dev drvdata (driver_data is
			 * unused there) and its layout is the in-tree struct
			 * mtk_pd, not the stock offsets.
			 */
			struct mtk_pd *pd = dev_get_drvdata(&alg->dev);
			int idx, ma;

			if (!pd)
				continue;
			idx = pd->pd_idx;
			if (idx < 0 || idx >= PD_CAP_MAX_NR)
				idx = pd->cap.selected_cap_idx < PD_CAP_MAX_NR ?
				      pd->cap.selected_cap_idx : 0;
			ma = pd->cap.ma[idx];
			cur = ma * 1000;
			/* never ask the input for more than the board limit */
			if (pd->cap.max_mv[idx] >= 9000 && pd->sc_input_current > 0 &&
			    cur > pd->sc_input_current)
				cur = pd->sc_input_current;
			if (TRAN_THERMAL_LOG > 0) {
				pr_notice(":PD selected cap idx:%d [%d]mV [%d]mA\n",
					  idx, pd->cap.max_mv[idx], ma);
				pr_notice(":PD adapter is OK,charger_current=%d\n",
					  cur);
			}
		} else {
			cur = TRAN_MC(info, int, MC_TA_CURRENT);
			/*
			 * The field is read back as 30000 on this device (the DT
			 * says 3000000), which pins the whole charger to 30 mA
			 * as soon as TC30 reaches 7.5V.  Anything below the
			 * 500 mA USB floor is not a TA current: use the
			 * generic AC current instead.
			 */
			if (cur < 500000) {
				pr_notice_ratelimited(":ta_ac_charger_current=%d implausible, using ac_charger_current=%d\n",
						      cur,
						      TRAN_MC(info, int, MC_JEITA_BASE_CUR));
				cur = TRAN_MC(info, int, MC_JEITA_BASE_CUR);
			}
			if (TRAN_THERMAL_LOG > 0)
				pr_notice(":Normal 18W adapter is OK,ta_ac_charger_current=%d\n",
					  cur);
		}
	}

	if (g_18w_conn == 0 && TRAN_THERMAL_LOG > 0)
		pr_notice(":adapter is not OK!\n");
	return cur;
}

/* hand the limit to the first algorithm that is ready or running */
static void set_charger_current(struct mtk_charger *info, int cur)
{
	struct chg_alg_device *alg = NULL;
	int i;

	for (i = 0; i < MC_MAX_ALG; i++) {
		struct chg_alg_device *a = TRAN_MC(info, struct chg_alg_device *,
						   MC_ALG + i * sizeof(void *));
		int state;

		if (!a)
			continue;
		state = chg_alg_is_algo_ready(a);
		if (state == ALG_READY || state == ALG_RUNNING) {
			alg = a;
			break;
		}
	}
	if (!alg)
		return;

	if (TRAN_THERMAL_LOG > 0)
		pr_notice(":adapter is ok\n");
	if (TRAN_MC(info, int, MC_DCS_EN) == 1) {
		u32 part = TRAN_MC(info, int, MC_DCS_RATIO) * cur;

		chg_alg_set_dcs_pcb_current(alg, part / 100, cur - part / 100);
	} else {
		chg_alg_set_sc_pcb_current(alg, cur);
	}
}

/* extra current reduction derived from the PCB temperature */
static void change_current_by_pcb_temp(struct mtk_charger *info)
{
	int delta, d;
	int tpcb = thermal_get_ap_ntc_temp();

	if (tpcb == PCB_TEMP_INVALID)
		return;

	if (!Tpcb_store_ok) {
		int s1, c1, s2, c2;

		if (TRAN_MC(info, int, MC_CHR_TYPE) == 0xc) {
			s1 = wireless_pcb_temp_step_one;
			c1 = wireless_pcb_cur_step_one;
			s2 = wireless_pcb_temp_step_two;
			c2 = wireless_pcb_cur_step_two;
		} else {
			s1 = pcb_temp_step_one;
			c1 = pcb_cur_step_one;
			s2 = pcb_temp_step_two;
			c2 = pcb_cur_step_two;
		}
		d = tpcb - s1;
		if (d != 0 && s1 <= tpcb && tpcb <= s2) {
			delta = c1 * d;
		} else {
			d = tpcb - s2;
			if (d != 0 && s2 <= tpcb)
				delta = c1 * (s2 - s1) + c2 * d;
			else
				delta = 0;
		}
	} else {
		d = tpcb - Tpcb_step_one;
		if (Tpcb_step_one <= (unsigned int)tpcb && d != 0 &&
		    (unsigned int)tpcb <= Tpcb_step_two) {
			delta = Tpcb_deal_curr_one * d;
		} else if ((unsigned int)tpcb < Tpcb_step_two ||
			   (unsigned int)tpcb - Tpcb_step_two == 0) {
			delta = 0;
		} else {
			delta = Tpcb_deal_curr_one * (Tpcb_step_two - Tpcb_step_one) +
				Tpcb_deal_curr_two * (tpcb - Tpcb_step_two);
		}
	}

	if (delta <= 0)
		delta = 0;
	if (delta <= g_max_temp_delta)
		delta = g_max_temp_delta;
	g_max_temp_delta = delta;
	if (TRAN_THERMAL_LOG > 0)
		pr_notice("[PCB]delta_current = %d g_max_temp_delta = %d Tpcb = %d\n",
			  delta, g_max_temp_delta, tpcb);
}

static void change_current_by_temp(struct mtk_charger *info)
{
	struct tran_device *smart;
	union com_propval val = { };
	int cur, final;

	if (!info || !chg)
		return;

	change_current_by_pcb_temp(info);
	if (TRAN_THERMAL_LOG > 1)
		pr_notice("line:%d [%s] get charging current g_ibat_temp_cur = %d, g_max_temp_delta = %d\n",
			  0x17f, __func__, g_ibat_temp_cur, g_max_temp_delta);

	if (g_max_temp_delta < g_ibat_temp_cur) {
		if (g_max_temp_delta < 1)
			g_max_temp_delta = 0;
	} else {
		int floor = pcb_min_chg_cur;

		if (Tpcb_store_ok)
			floor = Tmin_curr;
		g_max_temp_delta = g_ibat_temp_cur - floor;
	}

	cur = g_ibat_temp_cur - g_max_temp_delta;
	if (TRAN_THERMAL_LOG > 1)
		pr_notice("line:%d [%s] Ibat = %d g_max_temp_delta=%d\n", 400,
			  __func__, cur, g_max_temp_delta);

	if (Tpcb_store_ok) {
		final = cur > Tmin_curr ? cur : Tmin_curr;
	} else {
		final = cur;
		if (cur < pcb_min_chg_cur) {
			final = jeita_t0_to_t1_chg_cur;
			if (TRAN_MC(info, int, MC_SW_JEITA_SM) - 1U > 1)
				final = pcb_min_chg_cur;
		}
	}
	if (TRAN_THERMAL_LOG > 0)
		pr_notice("line:%d [%s] Final current setting Ibat = %d %d\n",
			  0x1a0, __func__, final, g_max_temp_delta);

	if (g_pep_conn == 0 && TRAN_MC(info, int, MC_CHR_TYPE) != 0xc)
		TRAN_MC(info, int, MC_CHG_CURRENT) = final;

	smart = tran_get_by_name("smart_charging");
	if (!smart || IS_ERR(smart)) {
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("%s: get smartchg_dev fail\n", __func__);
	} else {
		tran_dev_get_prop(smart, TRAN_PROP_SC_CHG_CURRENT, &val);
		if (val.intval <= final)
			final = val.intval;
		if (final != 0)
			TRAN_MC(info, int, MC_CHG_CURRENT_SC) = final;
		if (TRAN_THERMAL_LOG > 0)
			pr_notice("%s:ichg=%d smartchg_current=%d\n", __func__,
				  final, val.intval);
	}

	set_charger_current(info, final);
	if (TRAN_MC(info, int, MC_CHR_TYPE) == 0xc)
		TRAN_MC(info, int, MC_CHG_CURRENT_SC) = final;
}

static void set_jeita_charging_topoff_voltage(struct mtk_charger *info)
{
	u32 uV;

	if (!info || !TRAN_MC(info, void *, MC_CV_DATA) ||
	    TRAN_MC(info, int, MC_CHR_TYPE) != 5 ||
	    !TRAN_MC(info, u8, MC_SW_JEITA_EN))
		return;

	switch (TRAN_MC(info, int, MC_SW_JEITA_SM)) {
	case 0:
		uV = jeita_below_t0_topoff_voltage;
		break;
	case 1:
	case 2:
		uV = jeita_t0_to_t1_topoff_voltage;
		break;
	case 3:
		uV = jeita_t2_to_t3_topoff_voltage;
		break;
	case 4:
		uV = jeita_t3_to_t4_topoff_voltage;
		break;
	case 5:
		uV = jeita_above_t4_topoff_voltage;
		break;
	default:
		uV = 4200000;
		break;
	}
	TRAN_MC(TRAN_MC(info, u8 *, MC_CV_DATA), u32, MC_CV_TOPOFF) = uV;
}

/*
 * @cur: [0] input current limit, [1] charging current limit, [10] copy of
 * [1] for the second charger.  Called by the charger framework after the
 * SW JEITA state machine ran.
 */
void set_jeita_charging_current(struct mtk_charger *info, int *cur)
{
	struct tran_device *pid;
	union com_propval val = { };
	int chr, tmp;

	pid = tran_get_by_name("pid_chg_algo");
	if (!info || !cur ||
	    (TRAN_MC(info, int, MC_CHR_TYPE) != 0xc &&
	     TRAN_MC(info, int, MC_CHR_TYPE) != 5) ||
	    !TRAN_MC(info, u8, MC_SW_JEITA_EN))
		return;

	g_ibat_temp_cur = TRAN_MC(info, int, MC_JEITA_BASE_CUR);
	g_pep_conn = 0;
	if (charger_current(info) != 0)
		g_ibat_temp_cur = charger_current(info);
	pr_notice("g_ibat_temp_cur:%d\n", g_ibat_temp_cur);

	chr = TRAN_MC(info, int, MC_CHR_TYPE);
	if (chr == 0xc)
		g_ibat_temp_cur = cur[1];

	switch (TRAN_MC(info, int, MC_SW_JEITA_SM)) {
	case 0:
		cur[0] = jeita_below_t0_input_cur;
		cur[1] = jeita_below_t0_chg_cur;
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("[BATTERY] TEMP_BELOW_T0 JEITA set charging current : %d %d\r\n",
				  cur[0], cur[1]);
		break;
	case 1:
	case 2:
		cur[1] = jeita_t0_to_t1_chg_cur;
		cur[0] = jeita_t0_to_t1_input_cur;
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("[BATTERY] TEMP_T1_TO_T2 JEITA set charging current : %d %d\r\n",
				  cur[0], cur[1]);
		break;
	case 3:
		tmp = g_ibat_temp_cur;
		if (g_18w_conn == 0) {
			if (chr != 0xc) {
				cur[0] = jeita_t2_to_t3_input_cur;
				tmp = jeita_t2_to_t3_chg_cur;
				cur[1] = tmp;
			} else {
				if (TRAN_THERMAL_LOG < 1)
					break;
				pr_notice("%s:wls input = %d, current = %d\r\n",
					  __func__, cur[0], cur[1]);
			}
		} else {
			cur[1] = tmp;
		}
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("[BATTERY] TEMP_T2_TO_T3 JEITA set charging current : %d %d\r\n",
				  cur[0], cur[1]);
		break;
	case 4:
		if (chr == 0xc) {
			if (TRAN_THERMAL_LOG < 2)
				break;
			pr_notice("%s:wls input = %d, current = %d\r\n", __func__,
				  cur[0], cur[1]);
		} else {
			cur[1] = jeita_t3_to_t4_chg_cur;
			cur[0] = jeita_t3_to_t4_input_cur;
		}
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("[BATTERY] TEMP_T3_TO_T4 JEITA set charging current : %d %d\r\n",
				  cur[0], cur[1]);
		break;
	case 5:
		cur[1] = jeita_above_t4_chg_cur;
		cur[0] = jeita_above_t4_input_cur;
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("[BATTERY] TEMP_ABOVE_T4 JEITA set charging current : %d %d\r\n",
				  cur[0], cur[1]);
		break;
	default:
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("[BATTERY] TEMP_POS_default JEITA set charging current : %d %d\r\n",
				  cur[0], cur[1]);
		break;
	}

	g_max_temp_delta = g_ibat_temp_cur - cur[1];
	if ((boot_mode & ~1) != 8 && TRAN_MC(info, int, MC_SW_JEITA_SM) != 0 &&
	    TRAN_MC(info, int, MC_SW_JEITA_SM) != 5)
		change_current_by_temp(info);

	set_jeita_charging_topoff_voltage(info);

	if (memtest_input_current != 0) {
		cur[0] = memtest_input_current * 1000;
		cur[1] = cur[0];
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("[BATTERY] memtest_input_current set charging current : %d %d\r\n",
				  cur[0], cur[1]);
	}

	cur[10] = cur[1];
	set_charger_current(info, cur[1]);
	if (TRAN_THERMAL_LOG > 1)
		pr_notice("final set charging_current %d\n", cur[1]);

	if (pid && !IS_ERR(pid)) {
		val.intval = cur[10];
		tran_dev_set_prop(pid, TRAN_PROP_PID_ICHG, &val);
	}
}
EXPORT_SYMBOL_GPL(set_jeita_charging_current);

/* ---------------------------------------------------------------------- */
/* sale tool fuel gauge accounting                                         */
/* ---------------------------------------------------------------------- */

void saletool_fg_accumulative(int fg)
{
	char tmpbuf[24] = { };
	int diff;

	if (TRAN_SALE_LOG > 1)
		pr_notice("sale tool fg:saletool_fg_accumulative get in !!! tran_fg_coulomb = %d \n",
			  fg);
	if (g_tran_addtion_time == 0x7fffffff)
		g_tran_addtion_time = 0x7ffffffe;
	sprintf(tmpbuf, "fg_addition%d", g_tran_addtion_time);

	diff = g_tran_last_fg - fg;
	if (diff > 0) {
		g_tran_test_total_fg += diff;
		if (TRAN_SALE_LOG > 1) {
			pr_notice("sale tool fg:short_total_fg  one minute %d,tran_tmpbuf=%s\n",
				  diff, tmpbuf);
			if (TRAN_SALE_LOG > 1)
				pr_notice("sale tool fg:for test g_tran_test_total_fg = %d\n",
					  g_tran_test_total_fg);
		}
	}
	g_tran_last_fg = fg;
}
EXPORT_SYMBOL(saletool_fg_accumulative);

int saletoll_get_addtion_time(void)
{
	return g_tran_addtion_time;
}
EXPORT_SYMBOL(saletoll_get_addtion_time);

/* ---------------------------------------------------------------------- */
/* sysfs / proc                                                            */
/* ---------------------------------------------------------------------- */

static ssize_t show_tran_cam(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	int temp = thermal_get_ap_ntc_temp();

	if (temp == PCB_TEMP_INVALID)
		temp = 0;
	if (TRAN_THERMAL_LOG > 0)
		pr_debug("[Tcam_read] PCB_temperature=%d \n", temp);
	return sprintf(buf, "%d\n", temp / 1000);
}

static ssize_t store_tran_cam(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	if (TRAN_THERMAL_LOG > 1)
		pr_notice("store_tran_cam\n");
	return count;
}

static ssize_t show_tran_pcb_thermal(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	int temp = thermal_get_ap_ntc_temp();

	if (TRAN_THERMAL_LOG > 0) {
		pr_notice("[Tpcb temp seting ] PCB_temperature=%d Tpcb_store_ok=%d\n",
			  temp == PCB_TEMP_INVALID ? 0 : temp, Tpcb_store_ok);
		if (TRAN_THERMAL_LOG > 0)
			pr_notice("[Tpcb temp seting ] [%d,%d,%d,%d,%d]\n",
				  Tpcb_step_one, Tpcb_deal_curr_one,
				  Tpcb_step_two, Tpcb_deal_curr_two, Tmin_curr);
	}
	return sprintf(buf,
		       "Please: echo [num1,num2,num3,num4,num5] > pcb_thermal_debug\n Tpcb_step_one=%d,\n Tpcb_deal_curr_one=%d,\n Tpcb_step_two=%d,\n Tpcb_deal_curr_two=%d,\n Tmin_curr=%d,\n Tpcb_store_ok=%u,\n",
		       Tpcb_step_one, Tpcb_deal_curr_one, Tpcb_step_two,
		       Tpcb_deal_curr_two, Tmin_curr, Tpcb_store_ok);
}

static ssize_t store_tran_pcb_thermal(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	if (sscanf(buf, "[%d,%d,%d,%d,%d]", &Tpcb_step_one, &Tpcb_deal_curr_one,
		   &Tpcb_step_two, &Tpcb_deal_curr_two, &Tmin_curr) == 5) {
		Tpcb_store_ok = 1;
		if (jeita_t2_to_t3_chg_cur < 2000000 ||
		    (u32)Tmin_curr > 999999) {
			if ((u32)Tmin_curr >> 8 < 0xc35)
				Tmin_curr = 800000;
		} else {
			Tmin_curr = 1000000;
		}
	} else {
		Tpcb_store_ok = 0;
		if (TRAN_THERMAL_LOG > 0) {
			pr_notice("[Tpcb temp seting ] [%d,%d,%d,%d,%d],Tpcb_store_ok=%d\n",
				  Tpcb_step_one, Tpcb_deal_curr_one,
				  Tpcb_step_two, Tpcb_deal_curr_two, Tmin_curr,
				  0);
			if (TRAN_THERMAL_LOG > 0)
				pr_notice("invalid content: '%s', length = %d\n",
					  buf, (int)count);
		}
	}
	return count;
}

static ssize_t show_tran_set_current(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct mtk_charger *info = tran_get_mtk_charger();
	int cur, cur_sc;

	if (info) {
		cur = TRAN_MC(info, int, MC_CHG_CURRENT);
		cur_sc = TRAN_MC(info, int, MC_CHG_CURRENT_SC);
	} else {
		if (TRAN_THERMAL_LOG > 0)
			pr_notice("%s: get mtk_charger fail\n",
				  "show_tran_set_current");
		cur = -1;
		cur_sc = -1;
	}
	return sprintf(buf, "%d,%d \n", cur_sc, cur);
}

static ssize_t show_tran_bat_temp(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	static struct mtk_charger *info;
	int temp, val = 0;

	if (!info) {
		struct power_supply *psy;

		psy = power_supply_get_by_name("mtk-master-charger");
		if (!psy) {
			if (TRAN_THERMAL_LOG > 0)
				pr_notice("%s : get mtk-master-charger failed\n",
					  "show_tran_bat_temp");
		} else {
			info = power_supply_get_drvdata(psy);
			if (!info && TRAN_THERMAL_LOG > 0)
				pr_notice("%s : get mtk-master-charger info failed\n",
					  "show_tran_bat_temp");
		}
	}
	if (info) {
		temp = tran_get_battery_temperature(info);
		val = temp != -127 && temp < 1;
	}
	return sprintf(buf, "%d\n", val);
}

static ssize_t store_tran_bat_temp(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	if (TRAN_THERMAL_LOG > 0)
		pr_notice("store_tran_bat_temp\n");
	return count;
}

static ssize_t show_fg_coulomb(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	static struct mtk_battery *gm;
	struct mtk_gauge_sysfs_field_info *attrs;
	struct power_supply *psy;
	struct mtk_gauge *gauge;
	int coulomb = 0;

	psy = power_supply_get_by_name("mtk-gauge");
	if (psy) {
		gauge = power_supply_get_drvdata(psy);
		gm = gauge->gm;
		if (!gm || !gm->disableGM30) {
			attrs = gauge->attr;
			if (attrs) {
				if (attrs[GAUGE_PROP_COULOMB].prop ==
				    GAUGE_PROP_COULOMB) {
					mutex_lock(&gauge->ops_lock);
					attrs[GAUGE_PROP_COULOMB].get(gauge,
						&attrs[GAUGE_PROP_COULOMB],
						&coulomb);
					mutex_unlock(&gauge->ops_lock);
				} else {
					pr_err("%s gp:%d idx error\n",
					       "tran_get_gauge_property",
					       GAUGE_PROP_COULOMB);
				}
			} else {
				pr_err("%s attr =NULL\n",
				       "tran_get_gauge_property");
			}
		} else {
			pr_err("%s disable GM30", "tran_get_gauge_property");
		}
	}
	if (TRAN_THERMAL_LOG > 1)
		pr_notice("[FG] show_fg_coulomb : %d\n", coulomb);
	return sprintf(buf, "%d\n", coulomb);
}

static ssize_t store_fg_coulomb(struct device *dev,
				struct device_attribute *attr, const char *buf,
				size_t count)
{
	return count;
}

static ssize_t show_CHG_CAPACITY_TEST(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	if (TRAN_THERMAL_LOG > 0)
		pr_notice("%s: monkey_flag = %d\n", __func__, monkey_flag);
	return sprintf(buf, "%u\n", monkey_flag);
}

static ssize_t store_CHG_CAPACITY_TEST(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	unsigned int val = 0;

	if (kstrtouint(buf, 10, &val) == 0) {
		monkey_flag = val;
		if (TRAN_THERMAL_LOG > 0)
			pr_notice("%s: monkey_flag = %d\n", __func__,
				  monkey_flag);
	}
	return count;
}

static ssize_t show_battery_qmax(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	if (TRAN_THERMAL_LOG > 0)
		pr_notice("%s: g_tran_qmax = %d\n", __func__, g_tran_qmax);
	return sprintf(buf, "%d\n", g_tran_qmax);
}

static ssize_t store_battery_qmax(struct device *dev,
				  struct device_attribute *attr, const char *buf,
				  size_t count)
{
	return count;
}

static DEVICE_ATTR(BATTERY_QMAX, 0664, show_battery_qmax, store_battery_qmax);
static DEVICE_ATTR(CHG_CAPACITY_TEST, 0664, show_CHG_CAPACITY_TEST,
		   store_CHG_CAPACITY_TEST);
static DEVICE_ATTR(fg_coulomb, 0664, show_fg_coulomb, store_fg_coulomb);
static DEVICE_ATTR(tran_bat_temp, 0664, show_tran_bat_temp, store_tran_bat_temp);
static DEVICE_ATTR(tran_set_current, 0444, show_tran_set_current, NULL);
static DEVICE_ATTR(pcb_thermal_debug, 0664, show_tran_pcb_thermal,
		   store_tran_pcb_thermal);
static DEVICE_ATTR(tran_cam, 0664, show_tran_cam, store_tran_cam);

/* /proc/tran_chg_limit_current/limit_current: write a current in mA */
static ssize_t limit_current_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	int val = 0;
	char *buf;

	buf = kmalloc(count + 1, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf[count] = '\0';

	if (copy_from_user(buf, ubuf, count)) {
		count = -EFAULT;
	} else if (kstrtoint(buf, 10, &val) == 0) {
		memtest_input_current = val;
		if (TRAN_THERMAL_LOG > 1)
			pr_notice("[BATTERY] memtest_input_current proc set : %d\r\n",
				  val);
	} else {
		count = -EINVAL;
	}
	kfree(buf);
	return count;
}

static const struct proc_ops proc_limit_current_fops = {
	.proc_write = limit_current_write,
};

/* ---------------------------------------------------------------------- */
/* platform driver                                                         */
/* ---------------------------------------------------------------------- */

static void tran_get_u32(struct device_node *np, const char *name, int *dst,
			 int def)
{
	if (of_property_read_u32(np, name, dst) < 0) {
		*dst = def;
		if (TRAN_THERMAL_LOG > 0)
			pr_notice("Get %s failed\n", name);
	}
}

static int tran_battery_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct device *dev = &pdev->dev;

	if (TRAN_THERMAL_LOG > 0)
		pr_notice("******** battery_meter_probe!! ********\n");

	boot_mode = tran_chg_get_bootmode(dev);

	device_create_file(dev, &dev_attr_BATTERY_QMAX);
	device_create_file(dev, &dev_attr_CHG_CAPACITY_TEST);
	device_create_file(dev, &dev_attr_fg_coulomb);
	device_create_file(dev, &dev_attr_tran_bat_temp);
	device_create_file(dev, &dev_attr_tran_set_current);
	device_create_file(dev, &dev_attr_pcb_thermal_debug);
	device_create_file(dev, &dev_attr_tran_cam);

	chg = of_find_property(np, "enable_pcb_tml", NULL) != NULL;

	tran_get_u32(np, "pcb_temp_step_one", &pcb_temp_step_one, 43000);
	tran_get_u32(np, "pcb_cur_step_one", &pcb_cur_step_one, 200);
	tran_get_u32(np, "pcb_temp_step_two", &pcb_temp_step_two, 43000);
	tran_get_u32(np, "pcb_cur_step_two", &pcb_cur_step_two, 200);
	tran_get_u32(np, "pcb_min_chg_cur", &pcb_min_chg_cur, 1000000);
	tran_get_u32(np, "wireless_pcb_temp_step_one",
		     &wireless_pcb_temp_step_one, 43000);
	tran_get_u32(np, "wireless_pcb_cur_step_one",
		     &wireless_pcb_cur_step_one, 200);
	tran_get_u32(np, "wireless_pcb_temp_step_two",
		     &wireless_pcb_temp_step_two, 43000);
	tran_get_u32(np, "wireless_pcb_cur_step_two",
		     &wireless_pcb_cur_step_two, 200);
	tran_get_u32(np, "wireless_pcb_min_chg_cur", &wireless_pcb_min_chg_cur,
		     1000000);
	tran_get_u32(np, "jeita_below_t0_chg_cur", &jeita_below_t0_chg_cur, 0);
	tran_get_u32(np, "jeita_t0_to_t1_chg_cur", &jeita_t0_to_t1_chg_cur,
		     1000000);
	tran_get_u32(np, "jeita_t2_to_t3_chg_cur", &jeita_t2_to_t3_chg_cur,
		     2000000);
	tran_get_u32(np, "jeita_t3_to_t4_chg_cur", &jeita_t3_to_t4_chg_cur,
		     2000000);
	tran_get_u32(np, "jeita_above_t4_chg_cur", &jeita_above_t4_chg_cur, 0);
	tran_get_u32(np, "jeita_below_t0_input_cur", &jeita_below_t0_input_cur,
		     0);
	tran_get_u32(np, "jeita_t0_to_t1_input_cur", &jeita_t0_to_t1_input_cur,
		     1000000);
	tran_get_u32(np, "jeita_t2_to_t3_input_cur", &jeita_t2_to_t3_input_cur,
		     2000000);
	tran_get_u32(np, "jeita_t3_to_t4_input_cur", &jeita_t3_to_t4_input_cur,
		     2000000);
	tran_get_u32(np, "jeita_above_t4_input_cur", &jeita_above_t4_input_cur,
		     0);
	tran_get_u32(np, "jeita_below_t0_topoff_voltage",
		     &jeita_below_t0_topoff_voltage, 4200000);
	tran_get_u32(np, "jeita_t0_to_t1_topoff_voltage",
		     &jeita_t0_to_t1_topoff_voltage, 4200000);
	tran_get_u32(np, "jeita_t1_to_t2_topoff_voltage",
		     &jeita_t1_to_t2_topoff_voltage, 4200000);
	tran_get_u32(np, "jeita_t2_to_t3_topoff_voltage",
		     &jeita_t2_to_t3_topoff_voltage, 4200000);
	tran_get_u32(np, "jeita_t3_to_t4_topoff_voltage",
		     &jeita_t3_to_t4_topoff_voltage, 4200000);
	tran_get_u32(np, "jeita_above_t4_topoff_voltage",
		     &jeita_above_t4_topoff_voltage, 4200000);

	if (TRAN_THERMAL_LOG > 0)
		pr_notice("chg tml:%d %d %d %d %d %d %d %d \n",
			  pcb_temp_step_one, pcb_cur_step_one, pcb_temp_step_two,
			  pcb_cur_step_two, chg, jeita_t2_to_t3_chg_cur,
			  jeita_t2_to_t3_input_cur, pcb_min_chg_cur);
	return 0;
}

static const struct of_device_id tran_chg_of_match[] = {
	{ .compatible = "tran,chg_fun" },
	{ }
};
MODULE_DEVICE_TABLE(of, tran_chg_of_match);

static struct platform_driver tran_battery_driver = {
	.probe = tran_battery_probe,
	.driver = {
		.name = "tran_battery",
		.of_match_table = tran_chg_of_match,
	},
};

static int __init tran_battery_driver_init(void)
{
	int ret;

	if (TRAN_THERMAL_LOG > 0)
		pr_notice("tran_battery_driver_init\n");

	ret = platform_driver_register(&tran_battery_driver);
	if (ret) {
		if (TRAN_THERMAL_LOG > 0)
			pr_notice("%s failed to driver register\n",
				  "tran_battery_driver_init");
		return ret;
	}

	tran_proc_limit_current_file = proc_mkdir("tran_chg_limit_current", NULL);
	if (!tran_proc_limit_current_file) {
		pr_alert("Error: Could not initialize /proc/tran_proc_limit_current_file\n");
		return -ENOMEM;
	}
	proc_create("limit_current", 0444, tran_proc_limit_current_file,
		    &proc_limit_current_fops);
	if (TRAN_THERMAL_LOG > 0)
		pr_notice("[tran_battery_driver_init] done\n");
	return 0;
}

static void __exit tran_battery_driver_exit(void)
{
	platform_driver_unregister(&tran_battery_driver);
	remove_proc_entry("limit_current", tran_proc_limit_current_file);
	proc_remove(tran_proc_limit_current_file);
}

module_init(tran_battery_driver_init);
module_exit(tran_battery_driver_exit);

MODULE_LICENSE("GPL v2");
