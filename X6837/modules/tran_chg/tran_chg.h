/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Interfaces exported by tran_chg.ko (Transsion charging policy glue).
 */

#ifndef TRAN_CHG_H
#define TRAN_CHG_H

#include <linux/types.h>

struct charger_device;
struct device;
struct mtk_charger;

extern int tran_is_aging_mode;
extern int monkey_flag;
extern int g_tran_qmax;

extern void aging_mode_setup(void);
extern int tran_chg_get_bootmode(struct device *dev);
extern void tran_ctl_aging_capacity(struct charger_device *chg_dev, bool en);
extern void set_jeita_charging_current(struct mtk_charger *info, int *cur);
extern void saletool_fg_accumulative(int fg);
extern int saletoll_get_addtion_time(void);

#endif /* TRAN_CHG_H */
