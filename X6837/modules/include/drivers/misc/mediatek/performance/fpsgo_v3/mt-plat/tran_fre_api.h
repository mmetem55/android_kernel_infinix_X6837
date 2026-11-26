/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion additions to FPSGO: interface between mtk_fpsgo (fbt/fstb hooks,
 * "pnp" tuning knobs) and the FRE (frame rate engine) module tran_fre.
 */
#ifndef _TRAN_FRE_API_H_
#define _TRAN_FRE_API_H_

#include <linux/idr.h>
#include <linux/irq_work.h>
#include <linux/kthread.h>
#include <linux/sched.h>
#include <linux/types.h>

struct render_info;

#define FRE_HEAVY_THR_MAX 32

struct fre_heavy_thr {
	s32 tid;
	s32 flag;
	s32 idx;
};

/*
 * Transsion FRE per-render data, embedded in struct render_info. The first
 * block is filled by fbt_cpu at frame start, the rest is owned by tran_fre.
 */
struct fre_render_data {
	s32 target_fps;
	s64 cpu_time;		/* ns, cpu running time of the last frame */
	s64 gpu_time;		/* ns */
	s64 t_start;
	s64 t_end;
	u64 heavy_run;		/* per frame accumulators (reset at frame start) */
	s32 stat_cnt;
	s64 stat_sum;
	s32 blc_stat;		/* kept across frames */
	s32 prev_a;
	s32 cur_a;
	s32 cur_b;
	s64 acc_c;
	s32 stat_5;
	s32 stat_4;
	struct fre_heavy_thr act[FRE_HEAVY_THR_MAX];	/* threads to unmark at frame end */
	struct fre_heavy_thr heavy[FRE_HEAVY_THR_MAX];	/* heavy threads of the frame */
	s32 heavy_num;
	u32 app_idx;
	s32 rescue_blc;	/* blc applied by the last rescue (first/second jerk) */
	s32 rescue_stage;	/* 0 none, 1 first rescue, 2 second rescue; cleared at frame start */
	bool started;
};

struct fre_render_data *fre_render_data(struct render_info *thr);
int fre_render_pid(struct render_info *thr);
int fre_render_tgid(struct render_info *thr);
u64 fre_render_q2q(struct render_info *thr);

/* hooks that tran_fre registers at init (fre_init) */
struct fre_potential_ops_s {
	int (*register_render)(struct render_info *thr, int pid, int tgid);
	int (*mark_dep_locked)(struct task_struct *p, struct render_info *thr);
	int (*unmark_dep_locked)(struct task_struct *p, struct render_info *thr);
	void (*update_task)(struct task_struct *next, struct task_struct *prev, int status);
	void (*exit_task)(struct task_struct *p);
	void (*init_task)(struct task_struct *p);
	void (*start_frame)(struct render_info *thr);
	void (*start_frame_post)(struct render_info *thr);
	void (*end_frame)(struct render_info *thr);
	void (*end_frame_post)(struct render_info *thr);
	void (*post_feedback)(struct render_info *thr, u64 ts, int ret);
	int (*predict_task)(struct task_struct *p);
	void (*predict)(void);
	int (*get_boost_status)(void);
	int (*set_boost_status)(int status);
	/* vendor layout: get_db_cmd 0x78, set_db_cmd 0x80, get_db_status 0x88, set_db_status 0x90 */
	int (*get_db_cmd)(char *buf);
	int (*set_db_cmd)(const char *buf, int len);
	int (*get_db_status)(char *buf);
	int (*set_db_status)(const char *buf, int len);
};

extern struct fre_potential_ops_s fre_potential_ops;
extern int g_fre_init_ready;
extern int g_tran_pnp_forecast_resuce_en;
extern int g_fre_ml_test_mask;

/* thermal side-channel shared with tran_fre */
extern int g_fre_thm_ctl;
extern int g_fre_thm_enable;
extern int g_fre_thm_pcb_temp;
extern int g_fre_thm_cpu_temp;
extern int g_fre_thm_max_aa;
extern int g_fre_thm_max_pid;
extern int g_fre_thm_max_tfps;
extern long g_fre_thm_timer_interval;
extern void (*g_p_fre_thm_work_trigger)(void);

unsigned long fbt_potential_lock(void);
void fbt_potential_unlock(unsigned long flags);
void fbt_free_bhr(void);
void fbt_potential_add_freq_ceiling(struct render_info *thr);

int fre_register_trace(void);
u64 fre_get_time(int irq_off);
int fre_get_task_uid(struct task_struct *p);
void fre_get_task_struct(struct task_struct *p, int in_rcu);
void fre_put_task_struct(struct task_struct *p, int in_rcu);
struct task_struct *fre_get_task_struct_by_vpid(pid_t pid, int keep_rcu);
int fre_idr_alloc(struct idr *idr, void *ptr, int start, int end, gfp_t gfp);
void *fre_idr_find(struct idr *idr, unsigned long id);
void *fre_idr_remove(struct idr *idr, unsigned long id);
void *fre_idr_replace(struct idr *idr, void *ptr, unsigned long id);
void fre_idr_preload(gfp_t gfp);
void fre_idr_preload_end(void);
int fre_idr_match_ids(struct idr *idr, unsigned int id_mask);
bool fre_kthread_queue_work(struct kthread_worker *worker, struct kthread_work *work);
bool fre_irq_work_queue(struct irq_work *work);
int fre_irq_work_create(struct irq_work *work, void (*func)(struct irq_work *));
int fre_work_create(struct task_struct **task, const char *name,
		    struct kthread_worker *worker, struct kthread_work *work,
		    kthread_work_func_t func, unsigned int prio);
void fre_work_stop(struct task_struct *task, struct kthread_worker *worker);
void fre_thm_init_timer(void);
void fre_thm_enable_timer(long interval_us);
void fre_thm_disable_timer(void);
int fre_thm_get_cpu_temp(void);
int fre_thm_get_ap_temp(void);

#endif /* _TRAN_FRE_API_H_ */
