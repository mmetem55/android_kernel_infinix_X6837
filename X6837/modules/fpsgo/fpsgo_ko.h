/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _FPSGO_KO_H_
#define _FPSGO_KO_H_

extern int *xgf_ex_sub;
extern int *xgf_sp_sub;

extern int fpsgo_xgf2ko_calculate_target_fps(int pid, unsigned long long bufID,
	int *target_fps_margin, unsigned long long cur_dequeue_start_ts,
	unsigned long long cur_queue_end_ts, int eara_is_active);
extern void fpsgo_xgf2ko_do_recycle(int pid, unsigned long long bufID);

extern void fpsgo_main_trace(const char *fmt, ...);

#endif
