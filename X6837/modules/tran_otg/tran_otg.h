/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TRAN_OTG_H
#define TRAN_OTG_H

#include <linux/types.h>

/* otg modes written to the OTG_CTL attribute */
#define TRAN_OTG_OFF		0
#define TRAN_OTG_FILE_TRANS	1	/* plain boost */
#define TRAN_OTG_REVERSE_CHG	2	/* 10W/6W reverse charging */

extern int tran_set_otg_plug_in(bool plug);
extern void tran_otg_enable_vbus(int en);
extern int tran_get_otg_enable(void);
extern int emark_line_check(void);

#endif /* TRAN_OTG_H */
