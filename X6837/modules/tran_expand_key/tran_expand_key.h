/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __TRAN_EXPAND_KEY_H__
#define __TRAN_EXPAND_KEY_H__

void tran_manual_hang_init(void);
void manual_hang_process(int code, short value);
void manual_hang_process_volumedown_mt6983(int hw_irq);
void lpr_trigger_mt6366(int hw_irq);
void lpr_trigger_mt6363(int hw_irq);
struct work_struct;
void lpr_work(struct work_struct *work);

#endif
