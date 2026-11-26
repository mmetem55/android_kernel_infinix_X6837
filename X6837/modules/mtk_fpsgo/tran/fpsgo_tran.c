// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion additions to FPSGO.
 *
 * Provides the plumbing used by the FRE (frame rate engine, tran_fre.ko):
 * the potential-hook table that fbt calls into, the task/idr/kthread helper
 * wrappers, the vendor scheduler hook probes and the FRE thermal timer.
 */
#include <linux/hrtimer.h>
#include <linux/idr.h>
#include <linux/irq_work.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/sched/signal.h>
#include <linux/sched/task.h>
#include <uapi/linux/sched/types.h>
#include <trace/hooks/sched.h>
#include <trace/hooks/mm.h>
#include <mt-plat/fpsgo_common.h>
#include <mt-plat/tran_fre_api.h>
#include <thermal_interface.h>

#include "fpsgo_base.h"

struct fre_potential_ops_s fre_potential_ops;
EXPORT_SYMBOL(fre_potential_ops);

int g_fre_init_ready;
EXPORT_SYMBOL(g_fre_init_ready);
int g_tran_pnp_forecast_resuce_en;
EXPORT_SYMBOL(g_tran_pnp_forecast_resuce_en);
int g_fre_ml_test_mask;
EXPORT_SYMBOL(g_fre_ml_test_mask);

int g_fre_thm_ctl;
EXPORT_SYMBOL(g_fre_thm_ctl);
int g_fre_thm_enable;
EXPORT_SYMBOL(g_fre_thm_enable);
int g_fre_thm_pcb_temp;
EXPORT_SYMBOL(g_fre_thm_pcb_temp);
int g_fre_thm_cpu_temp;
EXPORT_SYMBOL(g_fre_thm_cpu_temp);
int g_fre_thm_max_aa;
EXPORT_SYMBOL(g_fre_thm_max_aa);
int g_fre_thm_max_pid;
EXPORT_SYMBOL(g_fre_thm_max_pid);
int g_fre_thm_max_tfps;
EXPORT_SYMBOL(g_fre_thm_max_tfps);
long g_fre_thm_timer_interval;
EXPORT_SYMBOL(g_fre_thm_timer_interval);
void (*g_p_fre_thm_work_trigger)(void);
EXPORT_SYMBOL(g_p_fre_thm_work_trigger);

static DEFINE_RAW_SPINLOCK(fbt_potential_task_lock);
int fre_cfp_loading;

unsigned long fbt_potential_lock(void)
{
	unsigned long flags;

	raw_spin_lock_irqsave(&fbt_potential_task_lock, flags);
	return flags;
}
EXPORT_SYMBOL(fbt_potential_lock);

void fbt_potential_unlock(unsigned long flags)
{
	raw_spin_unlock_irqrestore(&fbt_potential_task_lock, flags);
}
EXPORT_SYMBOL(fbt_potential_unlock);

/* used by fbt_cpu.c / pnp code in the same module */
void fbt_potential_lock_raw(unsigned long *flags)
{
	raw_spin_lock_irqsave(&fbt_potential_task_lock, *flags);
}

void fbt_potential_unlock_raw(unsigned long flags)
{
	raw_spin_unlock_irqrestore(&fbt_potential_task_lock, flags);
}

void fbt_potential_init(void)
{
	unsigned long flags = fbt_potential_lock();

	if (!g_fre_init_ready)
		memset(&fre_potential_ops, 0, sizeof(fre_potential_ops));
	fbt_potential_unlock(flags);
	fre_cfp_loading = 0;
}

/* ---- dispatchers called from fbt/xgf (all go through fre_potential_ops) ---- */

int fbt_potential_register_render(struct render_info *thr, int pid, int tgid)
{
	if (!g_tran_pnp_forecast_resuce_en || !fre_potential_ops.register_render)
		return 0;
	return fre_potential_ops.register_render(thr, pid, tgid);
}

int fbt_potential_mark_dep_locked(struct task_struct *p, struct render_info *thr)
{
	if (!fre_potential_ops.mark_dep_locked)
		return 0;
	return fre_potential_ops.mark_dep_locked(p, thr);
}

int fbt_potential_unmark_dep_locked(struct task_struct *p, struct render_info *thr)
{
	if (!fre_potential_ops.unmark_dep_locked)
		return 0;
	return fre_potential_ops.unmark_dep_locked(p, thr);
}

void fbt_potential_update_task(struct task_struct *next, struct task_struct *prev, int status)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.update_task)
		fre_potential_ops.update_task(next, prev, status);
}

void fbt_potential_start_frame(struct render_info *thr)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.start_frame)
		fre_potential_ops.start_frame(thr);
}

void fbt_potential_start_frame_post(struct render_info *thr)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.start_frame_post)
		fre_potential_ops.start_frame_post(thr);
}

void fbt_potential_end_frame(struct render_info *thr)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.end_frame)
		fre_potential_ops.end_frame(thr);
}

void fbt_potential_end_frame_post(struct render_info *thr)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.end_frame_post)
		fre_potential_ops.end_frame_post(thr);
}

void fbt_potential_post_feedback(struct render_info *thr, u64 ts, int ret)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.post_feedback)
		fre_potential_ops.post_feedback(thr, ts, ret);
}

int fbt_potential_predict_task(struct task_struct *p)
{
	if (!g_tran_pnp_forecast_resuce_en || !fre_potential_ops.predict_task)
		return 0;
	return fre_potential_ops.predict_task(p);
}

void fbt_potential_predict(void)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.predict)
		fre_potential_ops.predict();
}

int fbt_potential_get_boost_status(void)
{
	if (!g_tran_pnp_forecast_resuce_en || !fre_potential_ops.get_boost_status)
		return 0;
	return fre_potential_ops.get_boost_status();
}

int fbt_potential_set_boost_status(int status)
{
	if (!g_tran_pnp_forecast_resuce_en || !fre_potential_ops.set_boost_status)
		return 0;
	return fre_potential_ops.set_boost_status(status);
}

void fbt_potential_exit_task(struct task_struct *p)
{
	if (g_fre_init_ready && fre_potential_ops.exit_task)
		fre_potential_ops.exit_task(p);
}

void fbt_potential_init_task(struct task_struct *p)
{
	if (g_fre_init_ready && fre_potential_ops.init_task)
		fre_potential_ops.init_task(p);
}

/* ---- pnp access to the FRE database ---- */

int pnp_fre_get_db_cmd(char *buf)
{
	unsigned long flags = fbt_potential_lock();
	int ready = g_fre_init_ready;
	int (*fn)(char *) = fre_potential_ops.get_db_cmd;

	fbt_potential_unlock(flags);
	if (ready > 0 && fn)
		return fn(buf);
	return 0;
}
EXPORT_SYMBOL(pnp_fre_get_db_cmd);

int pnp_fre_get_db_status(char *buf)
{
	unsigned long flags = fbt_potential_lock();
	int ready = g_fre_init_ready;
	int (*fn)(char *) = fre_potential_ops.get_db_status;

	fbt_potential_unlock(flags);
	if (ready > 0 && fn)
		return fn(buf);
	return 0;
}
EXPORT_SYMBOL(pnp_fre_get_db_status);

int pnp_fre_set_db_cmd(const char *buf, int len)
{
	unsigned long flags = fbt_potential_lock();
	int ready = g_fre_init_ready;
	int (*fn)(const char *, int) = fre_potential_ops.set_db_cmd;

	fbt_potential_unlock(flags);
	if (ready > 0 && fn)
		return fn(buf, len);
	return len;
}
EXPORT_SYMBOL(pnp_fre_set_db_cmd);

int pnp_fre_set_db_status(const char *buf, int len)
{
	unsigned long flags = fbt_potential_lock();
	int ready = g_fre_init_ready;
	int (*fn)(const char *, int) = fre_potential_ops.set_db_status;

	fbt_potential_unlock(flags);
	if (ready > 0 && fn)
		return fn(buf, len);
	return len;
}
EXPORT_SYMBOL(pnp_fre_set_db_status);

/* ---- helpers exported to tran_fre ---- */

u64 fre_get_time(int irq_off)
{
	u64 t;

	if (irq_off < 1)
		return sched_clock();

	preempt_disable();
	t = sched_clock();
	preempt_enable();
	return t;
}
EXPORT_SYMBOL(fre_get_time);

int fre_get_task_uid(struct task_struct *p)
{
	int uid;

	rcu_read_lock();
	uid = __kuid_val(rcu_dereference(p->cred)->uid);
	rcu_read_unlock();
	return uid;
}
EXPORT_SYMBOL(fre_get_task_uid);

/* in_rcu: enter an RCU read side section that fre_put_task_struct(p, 1) ends */
void fre_get_task_struct(struct task_struct *p, int in_rcu)
{
	if (in_rcu)
		rcu_read_lock();
	get_task_struct(p);
}
EXPORT_SYMBOL(fre_get_task_struct);

void fre_put_task_struct(struct task_struct *p, int in_rcu)
{
	put_task_struct(p);
	if (in_rcu)
		rcu_read_unlock();
}
EXPORT_SYMBOL(fre_put_task_struct);

struct task_struct *fre_get_task_struct_by_vpid(pid_t pid, int keep_rcu)
{
	struct task_struct *p;

	rcu_read_lock();
	p = find_task_by_vpid(pid);
	if (p) {
		get_task_struct(p);
		if (keep_rcu)
			return p;
	}
	rcu_read_unlock();
	return p;
}
EXPORT_SYMBOL(fre_get_task_struct_by_vpid);

int fre_idr_alloc(struct idr *idr, void *ptr, int start, int end, gfp_t gfp)
{
	return idr_alloc(idr, ptr, start, end, gfp);
}
EXPORT_SYMBOL(fre_idr_alloc);

void *fre_idr_find(struct idr *idr, unsigned long id)
{
	return idr_find(idr, id);
}
EXPORT_SYMBOL(fre_idr_find);

void *fre_idr_remove(struct idr *idr, unsigned long id)
{
	return idr_remove(idr, id);
}
EXPORT_SYMBOL(fre_idr_remove);

void *fre_idr_replace(struct idr *idr, void *ptr, unsigned long id)
{
	return idr_replace(idr, ptr, id);
}
EXPORT_SYMBOL(fre_idr_replace);

void fre_idr_preload(gfp_t gfp)
{
	idr_preload(gfp);
}
EXPORT_SYMBOL(fre_idr_preload);

void fre_idr_preload_end(void)
{
	idr_preload_end();
}
EXPORT_SYMBOL(fre_idr_preload_end);

int fre_idr_match_ids(struct idr *idr, unsigned int id_mask)
{
	unsigned int id = 0;
	int cnt = 0;
	void *node;

	for (node = idr_get_next(idr, &id); node; node = idr_get_next(idr, &id)) {
		if ((id & 0xf000000) == id_mask) {
			printk(KERN_ERR "FRE:fre_idr_match_ids:idr=%p, id_mask=%lu, id=0x%x, node=%p\n",
			       idr, (unsigned long)id_mask, id, node);
			cnt++;
		}
		id++;
	}
	return cnt;
}
EXPORT_SYMBOL(fre_idr_match_ids);

bool fre_kthread_queue_work(struct kthread_worker *worker, struct kthread_work *work)
{
	return kthread_queue_work(worker, work) & 1;
}
EXPORT_SYMBOL(fre_kthread_queue_work);

bool fre_irq_work_queue(struct irq_work *work)
{
	return irq_work_queue(work) & 1;
}
EXPORT_SYMBOL(fre_irq_work_queue);

int fre_irq_work_create(struct irq_work *work, void (*func)(struct irq_work *))
{
	if (!work || !func) {
		printk(KERN_ERR "FRE:failed to create fre irq thread, param err!\n");
		return -1;
	}
	init_irq_work(work, func);
	return 0;
}
EXPORT_SYMBOL(fre_irq_work_create);

int fre_work_create(struct task_struct **task, const char *name,
		    struct kthread_worker *worker, struct kthread_work *work,
		    kthread_work_func_t func, unsigned int prio)
{
	struct task_struct *t;

	if (!task || !name || !worker || !work || !func) {
		printk(KERN_ERR "FRE:failed to create fre thread: param err!\n");
		return -1;
	}

	kthread_init_work(work, func);
	kthread_init_worker(worker);
	t = kthread_create(kthread_worker_fn, worker, "%s", name);
	if (IS_ERR(t)) {
		printk(KERN_ERR "FRE:failed to create fre thread: %ld\n", PTR_ERR(t));
		return PTR_ERR(t);
	}

	if (prio) {
		struct sched_param param = { .sched_priority = min(prio, 99U) };
		int ret = sched_setscheduler_nocheck(t, SCHED_FIFO, &param);

		if (ret) {
			kthread_stop(t);
			printk(KERN_ERR "FRE:%s: failed to set SCHED_FIFO\n", __func__);
			return ret;
		}
	}

	*task = t;
	return 0;
}
EXPORT_SYMBOL(fre_work_create);

void fre_work_stop(struct task_struct *task, struct kthread_worker *worker)
{
	if (task && worker) {
		kthread_flush_worker(worker);
		kthread_stop(task);
	}
}
EXPORT_SYMBOL(fre_work_stop);

/* ---- scheduler vendor hook probes ---- */

static void probe_android_rvh_schedule(void *data, struct task_struct *prev,
				       struct task_struct *next, struct rq *rq)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.update_task)
		fre_potential_ops.update_task(next, prev, -1);
}

static void probe_android_vh_scheduler_tick(void *data, struct rq *rq)
{
	if (g_tran_pnp_forecast_resuce_en && fre_potential_ops.predict_task)
		fre_potential_ops.predict_task(current);
}

static void probe_android_vh_exit_mm(void *data, struct mm_struct *mm)
{
	if (g_fre_init_ready && fre_potential_ops.exit_task)
		fre_potential_ops.exit_task(current);
}

static void probe_android_rvh_sched_fork_init(void *data, struct task_struct *p)
{
	if (g_fre_init_ready && fre_potential_ops.init_task)
		fre_potential_ops.init_task(p);
}

int fre_register_trace(void)
{
	int ret;

	ret = register_trace_android_rvh_schedule(probe_android_rvh_schedule, NULL);
	if (ret)
		return ret;
	ret = register_trace_android_vh_scheduler_tick(probe_android_vh_scheduler_tick, NULL);
	if (ret)
		return ret;
	ret = register_trace_android_vh_exit_mm(probe_android_vh_exit_mm, NULL);
	if (ret)
		return ret;
	return register_trace_android_rvh_sched_fork_init(probe_android_rvh_sched_fork_init, NULL);
}
EXPORT_SYMBOL(fre_register_trace);

/* ---- FRE thermal timer ---- */

static struct hrtimer fre_thm_timer;

static enum hrtimer_restart fre_thm_timer_work(struct hrtimer *timer)
{
	long interval = g_fre_thm_timer_interval;

	if (g_p_fre_thm_work_trigger)
		g_p_fre_thm_work_trigger();

	if (interval <= 1000000)
		interval = 1000000;
	hrtimer_forward_now(timer, ns_to_ktime(interval * 1000));
	return HRTIMER_RESTART;
}

void fre_thm_init_timer(void)
{
	hrtimer_init(&fre_thm_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	fre_thm_timer.function = fre_thm_timer_work;
}
EXPORT_SYMBOL(fre_thm_init_timer);

void fre_thm_enable_timer(long interval_us)
{
	if (interval_us > 0)
		hrtimer_start_range_ns(&fre_thm_timer, ns_to_ktime(interval_us * 1000),
				       0, HRTIMER_MODE_REL);
}
EXPORT_SYMBOL(fre_thm_enable_timer);

void fre_thm_disable_timer(void)
{
	hrtimer_cancel(&fre_thm_timer);
}
EXPORT_SYMBOL(fre_thm_disable_timer);

int fre_thm_get_cpu_temp(void)
{
	int max_temp = 0;
	unsigned int cpu;

	for (cpu = 0; cpu < num_possible_cpus(); cpu++) {
		int t = get_cpu_temp(cpu);

		if (t <= 98999 && t > max_temp)
			max_temp = t;
	}
	return max_temp;
}
EXPORT_SYMBOL(fre_thm_get_cpu_temp);

int fre_thm_get_ap_temp(void)
{
	return thermal_get_ap_ntc_temp();
}
EXPORT_SYMBOL(fre_thm_get_ap_temp);

/* ---- render_info accessors for tran_fre (render_info is private to fpsgo) ---- */

struct fre_render_data *fre_render_data(struct render_info *thr)
{
	return &thr->fre;
}
EXPORT_SYMBOL(fre_render_data);

int fre_render_pid(struct render_info *thr)
{
	return thr->pid;
}
EXPORT_SYMBOL(fre_render_pid);

int fre_render_tgid(struct render_info *thr)
{
	return thr->tgid;
}
EXPORT_SYMBOL(fre_render_tgid);

u64 fre_render_q2q(struct render_info *thr)
{
	return thr->Q2Q_time;
}
EXPORT_SYMBOL(fre_render_q2q);
