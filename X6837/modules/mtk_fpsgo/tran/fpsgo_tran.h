/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _FPSGO_TRAN_H_
#define _FPSGO_TRAN_H_

#include <mt-plat/tran_fre_api.h>

struct render_info;

void fbt_potential_init(void);
void fbt_potential_lock_raw(unsigned long *flags);
void fbt_potential_unlock_raw(unsigned long flags);
int fbt_potential_register_render(struct render_info *thr, int pid, int tgid);
int fbt_potential_mark_dep_locked(struct task_struct *p, struct render_info *thr);
int fbt_potential_unmark_dep_locked(struct task_struct *p, struct render_info *thr);
void fbt_potential_update_task(struct task_struct *next, struct task_struct *prev, int status);
void fbt_potential_start_frame(struct render_info *thr);
void fbt_potential_start_frame_post(struct render_info *thr);
void fbt_potential_end_frame(struct render_info *thr);
void fbt_potential_end_frame_post(struct render_info *thr);
void fbt_potential_post_feedback(struct render_info *thr, u64 ts, int ret);
int fbt_potential_predict_task(struct task_struct *p);
void fbt_potential_predict(void);
int fbt_potential_get_boost_status(void);
int fbt_potential_set_boost_status(int status);
void fbt_potential_exit_task(struct task_struct *p);
void fbt_potential_init_task(struct task_struct *p);

extern int fre_cfp_loading;

/* pnp (power & performance manager) knobs exposed to pnpmgr */
extern int g_tran_pnp_tgt_t_en;
extern int g_tran_pnp_tgt_t_offset_a;
extern int g_tran_pnp_tgt_t_offset_b;
extern int g_tran_pnp_fix_fps;
extern char g_tran_pnp_fix_fps_comm[16];

#endif /* _FPSGO_TRAN_H_ */
