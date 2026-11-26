/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TRAN_AUTO_TEST_H
#define TRAN_AUTO_TEST_H

#include <linux/types.h>

/* test hooks exported by tran_auto_test (charging auto test sysfs) */
extern int tran_auto_test_set_property(unsigned int idx, unsigned char val);
extern int tran_fix_chg_type;
extern int tran_stop_charging;
extern int tran_quick_chg_back;

#endif /* TRAN_AUTO_TEST_H */
