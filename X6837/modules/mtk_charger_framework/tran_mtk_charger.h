/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion additions to the MediaTek charger framework.
 *
 * Reconstructed from the Transsion X6837 mtk_charger_framework.ko.  In the
 * vendor binary these fields live inside struct mtk_charger at fixed offsets;
 * here they are grouped in struct tran_chg_ext, appended to struct mtk_charger.
 */

#ifndef __TRAN_MTK_CHARGER_H
#define __TRAN_MTK_CHARGER_H

#include "mtk_charger.h"

extern int tran_chg_ext_probe(struct mtk_charger *info);
extern void tran_chg_ext_remove(struct mtk_charger *info);
extern void tran_charger_control_check(struct mtk_charger *info);
extern void tran_battery_status_update(struct mtk_charger *info);
extern void tran_chg_hz_update(struct mtk_charger *info);
extern void tran_aichg_upload(struct mtk_charger *info);
extern void tran_high_temp_lock_uisoc_check(struct mtk_charger *info);
extern int tran_get_cv_comp(struct mtk_charger *info, int cv);
extern int tran_switch_set_bat_cycle_cv(struct mtk_charger *info);
extern void mtk_start_alarm_recharger_timer(struct mtk_charger *info);
extern struct mtk_charger *get_mtk_charger(void);
extern void mtk_get_tusb_temp(int *tusb);
extern void pe50_reset_status(void);
extern void tran_send_bat_cycle_uevent(struct mtk_charger *info);

/* chg_alg props the Transsion code reads from the "pe5" algorithm */
#define TRAN_ALG_PROP_PE5_DISABLE	4
#define TRAN_ALG_PROP_CHG_IN		9	/* a charger cable is in */
#define TRAN_ALG_PROP_RFC_TA		10	/* the adapter is a RFC ta */
#define TRAN_ALG_PROP_TA_READY	3
#define TRAN_ALG_PROP_PE5_STATUS	5
#define TRAN_ALG_PROP_PE5_TAPER		6
#define TRAN_ALG_PROP_PE5_POWER		7
/* smart_charging tran_device property: non-zero keeps fast charging off */
#define TRAN_PROP_SC_BLOCK_ALG		7

/* exported by tran_chg */
extern int monkey_flag;
extern int g_tran_qmax;
extern int tran_is_aging_mode;
extern void tran_ctl_aging_capacity(struct charger_device *chg_dev, bool en);
extern void set_jeita_charging_current(struct mtk_charger *info, int *cur);
extern int get_rfc_switch_status(void);
struct tran_usb_switch;
extern struct tran_usb_switch *tran_get_switch_device(void);
extern int mtk_chgstat_pump(struct mtk_charger *info);

#endif /* __TRAN_MTK_CHARGER_H */
