/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion FRE (frame rate engine) 3.00.001
 *
 * Learns, per application, which render/helper thread combinations make a
 * frame miss its Q2Q budget and asks fpsgo to boost early ("forecast
 * rescue"). A second part throttles the target fps of the heaviest app
 * depending on the pcb/cpu temperature (fre_thm).
 */
#ifndef _TRAN_FRE_H_
#define _TRAN_FRE_H_

#include <linux/atomic.h>
#include <linux/idr.h>
#include <linux/irq_work.h>
#include <linux/kthread.h>
#include <linux/mutex.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <mt-plat/tran_fre_api.h>

#define FRE_VERSION		"3.00.001"
#define FRE_E(fmt, ...)		pr_err("FRE:" fmt, ##__VA_ARGS__)
#define FRE_W(fmt, ...)		pr_warn("FRE:" fmt, ##__VA_ARGS__)

/* status words of gcb / app cb */
#define FRE_ST_FREE		0x6575ff00
#define FRE_ST_CREATING		0x6575ff01
#define FRE_ST_READY		0x6575ff02
#define FRE_ST_MLEARN_PREP	0x6575ff03
#define FRE_ST_ERR		0x6575ff04	/* gcb: error, app cb: unregistered */
#define FRE_ST_MLEARN		0x6575ff05
#define FRE_ST_RECLAIM		0x6575ff06

#define FRE_APP_NUM		8	/* index 0 is never used by an app */
#define FRE_APP_MAX		7
#define FRE_THR_IDX_MAX		255
#define FRE_THM_WIN		21

/* idr id: [31:28] type, [27:24] app idx, [23:0] item */
#define FRE_ID_PATTERN		0x10000000
#define FRE_ID_STAT		0x30000000
#define FRE_ID_APP(idx)		((u32)(idx) << 24)
#define FRE_ID_IS_PATTERN(id, app) \
	(((id) & 0xf000000) == FRE_ID_APP(app) && ((id) & 0xf0000000) == FRE_ID_PATTERN)

/* per task data kept in task_struct::android_oem_data1 */
struct fre_task_info {
	u32 app_magic;		/* gcb.app_tgid[idx] of the app the task belongs to */
	u32 flags;		/* FRE_TF_* */
	atomic_t refcnt;	/* non zero while the task is a dependency of a render */
	u32 heavy_idx;		/* heavy thread index, 0 if none */
	u64 total;		/* runtime accumulated over the current frame */
	u64 cur;		/* continuous runtime without sleeping */
	u64 max;		/* longest continuous runtime */
	u64 start;		/* time the current burst started */
};

#define FRE_TF_MARKED		BIT(1)	/* detected as heavy thread */
#define FRE_TF_REGISTERED	BIT(16)	/* app registration owner */
#define FRE_TF_CLEAR_MASK	0xffff

static inline struct fre_task_info *fre_ti(struct task_struct *p)
{
	BUILD_BUG_ON(sizeof(struct fre_task_info) > sizeof(p->android_oem_data1));
	return (struct fre_task_info *)&p->android_oem_data1[0];
}

/* statistics descriptors (see stat_tab in tran_fre_db.c) */
struct fre_stat_desc {
	u32 type;
	u32 base;	/* first idr item id */
	u32 nids;
	u32 max_idx;	/* last valid bucket */
	u32 div;	/* value -> bucket divisor */
};
#define FRE_STAT_TYPES		7
#define FRE_STAT_Q2Q		6	/* q2q in ms, the timeout reference */
extern const struct fre_stat_desc fre_stat_tab[FRE_STAT_TYPES];

/* pattern: one thread (chain 0), a pair (1) or a triple (2) of heavy threads */
struct fre_pattern {
	u32 id;
	u32 res0;
	u32 next;		/* idr id of the next pattern in the chain */
	u8 app;
	u8 valid;		/* member of the whitelist */
	u8 res1[2];
	u32 chain;		/* chain index, or the heavy tid for single patterns */
	u32 tgid;
	char comm[16];
	char pcomm[16];
	u64 cnt;		/* frames the pattern was seen in */
	u64 tout;		/* ... of which timed out */
	u64 btout;		/* ... of which boosted and timed out */
	u64 r_cnt;
	u64 r_in;		/* P(pattern | frame in time) scaled */
	u64 res2;
	u64 r_tout;		/* P(pattern | frame timed out) scaled */
	u64 res3;
	u64 r_p;
	u64 res4;
};

/* whitelist item: the pattern and its two likelihoods */
struct fre_wl_item {
	u32 id;
	u32 res;
	u64 r_in;
	u64 r_tout;
};

/* sorted index item of the whitelist */
struct fre_wl_sort {
	u32 key;
	u32 mask;
	u8 idx;
	u8 pad[3];
};

struct fre_thm_acc {
	u32 cnt;
	s32 pcb_temp;
	s32 cpu_temp;
	s32 sum_tfps;
	s64 sum_a;		/* heavy load accumulator */
	s64 sum_b;		/* max(cpu, gpu) time in us */
	s64 sum_c;		/* q2q in us */
	s32 sum_d;
	s32 sum_e;
};

struct fre_app_cb {
	u32 status;
	atomic_t ref;
	s32 idx;
	char main_comm[16];
	s32 main_pid;
	u32 ml_state;
	s32 reclaim_status;	/* 0 idle, 1 reclaiming, 2 retry, 3 request pending */
	spinlock_t lock;
	u64 last_ts;
	u32 pat_head[3];	/* idr id of the first single/pair/triple pattern */
	s32 thr_idx_cnt;
	s32 thr_idx_max;
	u64 rate_in;
	u64 rate_in1;
	u64 rate_tout;
	u64 rate_tout1;
	u64 q2q_sum[3];		/* samples, timeouts, boosted timeouts */
	u64 sample_cnt;
	u64 tout_cnt;
	u64 boost_cnt;
	u64 boost_tout_cnt;
	u64 first_ts;
	u64 win_cnt;
	u64 scale;
	u32 ml_cycle;
	u32 heavy_tid[FRE_HEAVY_THR_MAX];
	u8 heavy_idx[FRE_HEAVY_THR_MAX];
	s32 heavy_cnt;
	s32 heavy_prev_cnt;
	u32 wl_status;
	void *wl_tab;		/* [thr idx][5 ranges] */
	struct fre_wl_item *wl_item[3];
	struct fre_wl_sort *wl_sort[5];
	u32 wl_len[3];
	/* thermal node */
	u32 thm_status;
	spinlock_t thm_lock;
	struct fre_thm_acc thm_cur;
	struct fre_thm_acc thm_last;
};

struct fre_gcb {
	u32 status;
	atomic_t ref;
	u32 app_tgid[FRE_APP_NUM];	/* (idx | time << 4) stamp of the registered app */
	spinlock_t lock;
	s32 limited_cap;
	u32 ml_en;		/* apps whose model is ready */
	u32 predict_flag;	/* apps with a new heavy thread to check */
	u32 mlearn_flag;	/* apps with a model update pending */
	u32 boost_flag;		/* apps boosted by a prediction */
	u64 prev_boost_ts;
	u64 prev_predict_ts;
	struct irq_work predict_irq;
	struct kthread_work predict_work;
	struct kthread_worker predict_worker;
	struct task_struct *predict_task;
	bool predict_busy;
	struct mutex predict_lock;
	struct kthread_work reclaim_work;
	struct kthread_worker reclaim_worker;
	struct task_struct *reclaim_task;
	bool reclaim_busy;
	struct mutex reclaim_lock;
	struct kthread_work mlearn_work;
	struct kthread_worker mlearn_worker;
	struct task_struct *mlearn_task;
	bool mlearn_busy;
	struct mutex mlearn_lock;
	struct mutex idr_mlock;
	struct idr idr;
	/* thermal */
	u32 thm_status;
	struct fre_thm_info *thm_info[FRE_APP_NUM];
	struct mutex thm_lock;
	struct kthread_work thm_work;
	struct kthread_worker thm_worker;
	struct task_struct *thm_task;
	bool thm_busy;
};

/* the thermal governor state of one app */
struct fre_thm_info {
	u32 magic;
	s32 pcb_temp;
	s32 cpu_temp;
	s32 h_load[FRE_THM_WIN];
	s32 h_pcb[FRE_THM_WIN];
	s32 h_cpu[FRE_THM_WIN];
	s32 h_aux[FRE_THM_WIN];
	s32 a_load[3][FRE_THM_WIN];
	s32 a_pcb[3][FRE_THM_WIN];
	s32 a_cpu[3][FRE_THM_WIN];
	s32 a_aux[3][FRE_THM_WIN];
	s32 a_diff[3][FRE_THM_WIN];
	s32 s_load[3];
	s32 s_pcb[3];
	s32 s_cpu[3];
	s32 s_aux[3];
	s32 s_diff[3];
	s32 cnt[3];
	s32 idx[3];
	s32 idx_prev[3];
	s32 res[3];
	s32 learn_j, learn_k, learn_l, learn_m, learn_m1, learn_m2;
	s32 res2[10];
	s32 win[3];
	s32 ceil;
	s32 res3;
	u64 last_ts;
};

extern struct fre_gcb fre_gcb;
extern struct fre_app_cb fre_app_cb[FRE_APP_NUM];
extern int g_fre_ml_stat_rate_mask;
extern int g_fre_ml_tout_percent;
extern s64 g_fre_mode_1_max_threshold;
extern s64 g_fre_mode_1_total_threshold;
extern s64 g_fre_mode_2_max_threshold;
extern s64 g_fre_mode_2_total_threshold;

/* thermal tunables */
extern int g_fre_thm_th_temp[2];
extern int g_fre_thm_target_temp;
extern int g_fre_thm_target_temp_th;
extern int g_fre_thm_tfps_limt_min;
extern int g_fre_thm_tfps_limt_max;
extern int g_fre_thm_tfps_limt_percent[2];
extern int g_fre_thm_tfps_limt_hard[2];

static inline bool fre_gcb_ready(void)
{
	return fre_gcb.status == FRE_ST_READY;
}
static inline void fre_gcb_get(void) { atomic_inc(&fre_gcb.ref); }
static inline void fre_gcb_put(void) { atomic_dec(&fre_gcb.ref); }
static inline void fre_appcb_get(struct fre_app_cb *cb) { atomic_inc(&cb->ref); }
static inline void fre_appcb_put(struct fre_app_cb *cb) { atomic_dec(&cb->ref); }

static inline struct fre_app_cb *fre_get_app_cb(u32 idx)
{
	return idx < FRE_APP_MAX + 1 && idx ? &fre_app_cb[idx] : NULL;
}

/* tran_fre_db.c */
int fre_db_init(void);
void fre_db_exit(void);
int fre_db_register_app_idx(int tgid);
int fre_db_unregister_app_idx(u32 idx, int tgid);
int fre_db_search_add_app_idx(struct render_info *thr, int pid, int tgid);
u32 fre_runtime_get_magic_app_idx(u32 idx);
int fre_db_get_frame_heavy_thread(u32 magic, struct fre_heavy_thr *out, u32 max);
void fre_db_update_frame_all(struct render_info *thr, struct fre_heavy_thr *heavy, u32 num);
int fre_db_update_mlearn_stat_rate(int app, u32 type, u64 total, u64 *q, u64 scale);
int fre_db_get_mlearn_stat_rate(int app, u32 type, u32 val, u64 *rate_a, u64 *rate_b);
void fre_db_update_mlearn(u32 app);
int fre_db_get_db_cmd(char *buf);
int fre_db_get_db_status(char *buf);
int fre_db_set_db_cmd(const char *buf, int len);
int fre_db_set_db_status(const char *buf, int len);
void fre_db_mlearn_work(struct kthread_work *work);
void fre_db_reclaim_work(struct kthread_work *work);
void fre_db_queue_reclaim(void);

/* tran_fre.c (runtime) */
int fre_register_render(struct render_info *thr, int pid, int tgid);
int fre_mark_task_dep(struct task_struct *p, struct render_info *thr);
int fre_unmark_task_dep(struct task_struct *p, struct render_info *thr);
void fre_update_task_status(struct task_struct *next, struct task_struct *prev, int status);
void fre_task_exit(struct task_struct *p);
void fre_task_init(struct task_struct *p);
void fre_start_frame(struct render_info *thr);
void fre_start_frame_post(struct render_info *thr);
void fre_end_frame(struct render_info *thr);
int fre_potential_predict_task(struct task_struct *p);
int fre_get_boost_status(void);
int fre_set_boost_status(int status);
int fre_runtime_register_thr_idx(struct fre_app_cb *cb);
int fre_runtime_add_heavy_thr(struct fre_app_cb *cb, u32 tid, u32 idx);
int fre_runtime_notify_mark_thread(struct task_struct *p);
int fre_runtime_reset_active_thrinfo(u32 app);
int fre_runtime_update_mux_rate(struct render_info *thr);
int fre_runtime_predict_tick_work(int from_tick);
void fre_runtime_predict_work(struct kthread_work *work);
void fre_runtime_predict_irq_work(struct irq_work *work);
int fre_runtime_predict_once(struct fre_gcb *gcb, u32 app);
int fre_runtime_clear_predict_flag_once(u32 app);
int fre_runtime_clear_boost_progress_once(u32 app);

/* tran_fre_thm.c */
int fre_thm_init(void);
void fre_thm_exit(void);
void fre_thm_node_init(struct fre_app_cb *cb);
int fre_thm_register_node(struct fre_app_cb *cb);
int fre_thm_unregister_node(struct fre_app_cb *cb);
int fre_thm_reclaim_node(struct fre_app_cb *cb);
int fre_thm_update_node(struct fre_app_cb *cb, struct render_info *thr);
void fre_thm_tick_start(void);
void fre_thm_tick_stop(void);
void fre_thm_work_trigger(void);
void fre_thm_work(struct kthread_work *work);

#endif /* _TRAN_FRE_H_ */
