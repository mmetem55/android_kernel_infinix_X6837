// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion FRE: runtime part (task accounting, heavy thread detection,
 * timeout prediction) and module entry points.
 */
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/rcupdate.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/vmalloc.h>
#include "tran_fre.h"

s64 g_fre_mode_1_max_threshold;
s64 g_fre_mode_1_total_threshold;
s64 g_fre_mode_2_max_threshold;
s64 g_fre_mode_2_total_threshold;

static u64 g_pnp_fre_cmd[4];
static u64 g_pnp_fre_status[4];

/* ---- thresholds ---- */

int fre_is_enable(int mask)
{
	return g_tran_pnp_forecast_resuce_en & mask;
}

int fre_chk_magic_size(int type)
{
	if (type != 1 && type != 2)
		return 0;
	return 0;
}

int fre_get_prebuilt_chkdata(int type, int sub_type)
{
	u32 v;

	if (type == 2)
		v = 0x1e78;
	else if (type == 1)
		v = 0x1280;
	else
		return 0;
	return sub_type == 1 ? v : 0;
}

void fre_set_mode_threshold(int mode, int kind, s64 val)
{
	unsigned long flags;

	if ((u64)(val - 1000000) >= 0x5d75c81)
		return;

	flags = fbt_potential_lock();
	if (mode == 2) {
		if (kind == 2)
			g_fre_mode_2_total_threshold = val;
		else if (kind == 1)
			g_fre_mode_2_max_threshold = val;
	} else if (mode == 1) {
		if (kind == 2)
			g_fre_mode_1_total_threshold = val;
		else if (kind == 1)
			g_fre_mode_1_max_threshold = val;
	}
	fbt_potential_unlock(flags);
}

s64 fre_get_mode_threshold(int mode, int kind)
{
	unsigned long flags;
	s64 v = 0;

	flags = fbt_potential_lock();
	if ((mode == 1 || mode == 2) && (kind == 1 || kind == 2)) {
		if (mode == 1)
			v = kind == 1 ? g_fre_mode_1_max_threshold : g_fre_mode_1_total_threshold;
		else
			v = kind == 1 ? g_fre_mode_2_max_threshold : g_fre_mode_2_total_threshold;
	}
	fbt_potential_unlock(flags);
	return v;
}

/* ---- boost status ---- */

int fre_get_boost_status(void)
{
	unsigned long flags;
	int v = 0;

	if (!g_fre_ml_test_mask && fre_gcb_ready()) {
		spin_lock_irqsave(&fre_gcb.lock, flags);
		v = fre_gcb.boost_flag;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	}
	return v;
}

int fre_set_boost_status(int status)
{
	unsigned long flags;

	if (!status) {
		if (!fre_gcb_ready())
			return -1;
		spin_lock_irqsave(&fre_gcb.lock, flags);
		fre_gcb.boost_flag = 0;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	}
	return 0;
}

int fre_runtime_boost_in_progress(void)
{
	unsigned long flags;
	int v = 0;

	if (fre_gcb_ready()) {
		spin_lock_irqsave(&fre_gcb.lock, flags);
		v = fre_gcb.boost_flag;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	}
	return v;
}

int fre_runtime_clear_boost_progress_once(u32 app)
{
	unsigned long flags;
	u32 v = 0;

	if (fre_gcb_ready()) {
		spin_lock_irqsave(&fre_gcb.lock, flags);
		fre_gcb.boost_flag &= ~BIT(app & 0x1f);
		v = fre_gcb.boost_flag;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	}
	return v;
}

int fre_runtime_reset_boost_progress(void)
{
	unsigned long flags;

	if (!fre_gcb_ready())
		return -1;
	spin_lock_irqsave(&fre_gcb.lock, flags);
	fre_gcb.boost_flag = 0;
	spin_unlock_irqrestore(&fre_gcb.lock, flags);
	return 0;
}

int fre_runtime_clear_predict_flag_once(u32 app)
{
	unsigned long flags;

	if (fre_gcb_ready()) {
		spin_lock_irqsave(&fre_gcb.lock, flags);
		fre_gcb.predict_flag &= ~BIT(app & 0x1f);
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	}
	return 0;
}

int fre_runtime_reset_predict_flag(void)
{
	unsigned long flags;

	if (!fre_gcb_ready())
		return -1;
	spin_lock_irqsave(&fre_gcb.lock, flags);
	fre_gcb.predict_flag = 0;
	spin_unlock_irqrestore(&fre_gcb.lock, flags);
	return 0;
}

/* ---- task hooks ---- */

void fre_task_init(struct task_struct *p)
{
	memset(fre_ti(p), 0, sizeof(struct fre_task_info));
}

int fre_register_render(struct render_info *thr, int pid, int tgid)
{
	return fre_db_search_add_app_idx(thr, pid, tgid);
}

/* a dependency thread of a render thread: start accounting its runtime */
int fre_mark_task_dep(struct task_struct *p, struct render_info *thr)
{
	struct fre_render_data *fre;
	struct fre_task_info *ti;
	int uid;

	if (!p || !thr)
		return 0;

	uid = fre_get_task_uid(p);
	if (((u32)(uid - 10000) >> 4) >= 0x271 || p->tgid != fre_render_tgid(thr))
		return 0;

	fre = fre_render_data(thr);
	ti = fre_ti(p);
	if (ti->app_magic != fre->app_idx) {
		ti->heavy_idx = 0;
		ti->app_magic = fre->app_idx;
	}
	ti->flags &= ~FRE_TF_CLEAR_MASK;
	if (atomic_inc_return(&ti->refcnt) == 1) {
		ti->total = 0;
		ti->max = 0;
		ti->start = 0;
	}
	return 1;
}

int fre_unmark_task_dep(struct task_struct *p, struct render_info *thr)
{
	return 0;
}

void fre_task_exit(struct task_struct *p)
{
	struct fre_task_info *ti;
	u32 magic, idx, cur;

	if (!p)
		return;

	ti = fre_ti(p);
	atomic_set(&ti->refcnt, 0);
	magic = ti->app_magic;
	idx = magic & 0xf;
	if (!idx)
		return;

	if (idx < 9 && fre_gcb_ready()) {
		fre_gcb_get();
		cur = idx < FRE_APP_NUM ? fre_gcb.app_tgid[idx] : U32_MAX;
		fre_gcb_put();
		if (cur != magic)
			return;
	} else if (magic != U32_MAX) {
		return;
	}

	if (ti->flags & FRE_TF_REGISTERED)
		fre_db_unregister_app_idx(idx, p->pid);
}

/* ---- heavy threads ---- */

int fre_runtime_add_heavy_thr(struct fre_app_cb *cb, u32 tid, u32 idx)
{
	unsigned long flags;
	int n, prev, i;
	bool found = false;

	if (!cb)
		return 0;
	if (idx - 1 > 0xfe)
		return 0;
	if (!fre_gcb_ready())
		return -1;

	fre_gcb_get();
	spin_lock_irqsave(&cb->lock, flags);
	n = cb->heavy_cnt;
	prev = cb->heavy_prev_cnt;
	for (i = 0; i < n && i < FRE_HEAVY_THR_MAX; i++) {
		if (cb->heavy_idx[i] == idx) {
			found = true;
			break;
		}
	}
	if (!found && n < FRE_HEAVY_THR_MAX) {
		cb->heavy_tid[n] = tid;
		cb->heavy_idx[n] = idx;
		cb->heavy_cnt = ++n;
	}
	spin_unlock_irqrestore(&cb->lock, flags);

	if (n > 1 && n != prev && cb->idx < 8) {
		spin_lock_irqsave(&fre_gcb.lock, flags);
		fre_gcb.predict_flag |= BIT(cb->idx);
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	}
	fre_gcb_put();
	return 0;
}

/* a task became heavy: give it a thread index of its app and report it */
int fre_runtime_notify_mark_thread(struct task_struct *p)
{
	struct fre_task_info *ti;
	struct fre_app_cb *cb;
	unsigned long flags;
	u32 magic, hidx, app, cur;
	pid_t tid;
	int n;

	if (!p)
		return -1;

	ti = fre_ti(p);
	tid = p->pid;
	magic = ti->app_magic;
	hidx = ti->heavy_idx;
	app = magic & 0xf;
	if (!app)
		return -1;

	if (app < 9 && fre_gcb_ready()) {
		fre_gcb_get();
		cur = app < FRE_APP_NUM ? fre_gcb.app_tgid[app] : U32_MAX;
		fre_gcb_put();
		if (cur != magic)
			return -1;
	} else if (magic != U32_MAX) {
		return -1;
	}

	cb = fre_get_app_cb(app);
	if (!cb || cb->status != FRE_ST_READY)
		return -1;

	fre_appcb_get(cb);
	if ((int)hidx < 1) {
		spin_lock_irqsave(&cb->lock, flags);
		n = cb->thr_idx_cnt + 1;
		if (cb->thr_idx_max < n) {
			spin_unlock_irqrestore(&cb->lock, flags);
			goto out;
		}
		cb->thr_idx_cnt = n;
		spin_unlock_irqrestore(&cb->lock, flags);
		if (n < 1)
			goto out;
		hidx = n;
	}
	ti->heavy_idx = hidx;
	fre_runtime_add_heavy_thr(cb, tid, hidx);
out:
	fre_appcb_put(cb);
	return 0;
}

int fre_runtime_reset_active_thrinfo(u32 app)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	unsigned long flags;

	if (!cb || cb->status != FRE_ST_READY)
		return -1;

	fre_appcb_get(cb);
	spin_lock_irqsave(&cb->lock, flags);
	cb->heavy_cnt = 0;
	cb->heavy_prev_cnt = 0;
	cb->heavy_idx[0] = 0;
	cb->heavy_tid[0] = 0;
	spin_unlock_irqrestore(&cb->lock, flags);
	fre_appcb_put(cb);
	return 0;
}

/* ---- scheduler accounting ---- */

static inline s64 fre_slice_runtime(struct task_struct *p)
{
	return (s64)(p->se.sum_exec_runtime - p->se.prev_sum_exec_runtime);
}

static void fre_task_check_heavy(struct task_struct *p, struct fre_task_info *ti,
				 u64 total, u64 cur)
{
	if ((s64)cur >= g_fre_mode_1_max_threshold ||
	    ((s64)total >= g_fre_mode_2_total_threshold &&
	     ((s64)cur > g_fre_mode_2_max_threshold ||
	      ti->cur > g_fre_mode_2_max_threshold ||
	      ti->max > g_fre_mode_2_max_threshold))) {
		if (!(ti->flags & FRE_TF_MARKED)) {
			ti->flags |= FRE_TF_MARKED;
			fre_runtime_notify_mark_thread(p);
			fre_runtime_predict_tick_work(1);
		}
	}
}

/* sched switch: account the slice of the task that was running */
void fre_update_task_status(struct task_struct *next, struct task_struct *prev, int status)
{
	struct fre_task_info *ti;
	u64 now, total, cur;
	s64 delta;

	if (!next || !prev)
		return;

	ti = fre_ti(prev);
	if (!atomic_read(&ti->refcnt) || !ti->app_magic || (ti->flags & FRE_TF_MARKED))
		return;

	now = fre_get_time(0);
	delta = fre_slice_runtime(prev);
	if (delta <= 0)
		return;

	if (prev == next) {
		if (!ti->start)
			total = ti->total + (delta < 4000001 ? delta : 4000000);
		else
			total = (now - ti->start) + ti->total;
		cur = ti->cur + delta;
	} else {
		ti->start = now;
		ti->cur += delta;
		ti->total += delta;
		if (ti->max < ti->cur)
			ti->max = ti->cur;
		total = ti->total;
		cur = ti->cur;
	}

	if (READ_ONCE(prev->__state)) {
		/* went to sleep: the burst is over */
		ti->cur = 0;
		ti->start = now;
		fre_task_check_heavy(prev, ti, total, cur);
		return;
	}
	fre_task_check_heavy(prev, ti, total, cur);
}

/* scheduler tick: account the running task before it gets switched out */
int fre_potential_predict_task(struct task_struct *p)
{
	struct fre_task_info *ti;
	u64 now, total, cur;
	s64 delta;

	if (!p)
		return 0;

	ti = fre_ti(p);
	if (!atomic_read(&ti->refcnt) || !ti->app_magic || (ti->flags & FRE_TF_MARKED))
		goto tick;

	now = fre_get_time(0);
	delta = fre_slice_runtime(p);

	if (delta < g_fre_mode_1_max_threshold) {
		if (delta < 1) {
			ti->total += delta;
			ti->start = now;
			goto tick;
		}
		cur = ti->cur + delta;
		if ((s64)cur > g_fre_mode_1_max_threshold) {
			ti->flags |= FRE_TF_MARKED;
			ti->cur = cur;
			ti->total += delta;
			ti->start = now;
			fre_runtime_notify_mark_thread(p);
			goto tick;
		}
		total = ti->total + delta;
		if ((s64)total >= g_fre_mode_2_total_threshold &&
		    (delta > g_fre_mode_2_max_threshold ||
		     ti->cur > g_fre_mode_2_max_threshold ||
		     ti->max > g_fre_mode_2_max_threshold)) {
			ti->cur = cur;
			ti->flags |= FRE_TF_MARKED;
			ti->total = total;
			ti->start = now;
			fre_runtime_notify_mark_thread(p);
			goto tick;
		}
		ti->total = total;
	} else {
		ti->total += delta;
		ti->cur += delta;
		if (!(ti->flags & FRE_TF_MARKED)) {
			ti->flags |= FRE_TF_MARKED;
			ti->start = now;
			fre_runtime_notify_mark_thread(p);
			goto tick;
		}
	}
	ti->start = now;
tick:
	fre_runtime_predict_tick_work(0);
	return 0;
}

/* ---- frame hooks ---- */

static u32 fre_render_app_magic(struct render_info *thr, u32 *app)
{
	u32 idx = fre_render_data(thr)->app_idx & 0xf;
	u32 magic = U32_MAX;

	*app = idx;
	if (idx < 9 && fre_gcb_ready()) {
		fre_gcb_get();
		magic = idx < FRE_APP_NUM ? fre_gcb.app_tgid[idx] : U32_MAX;
		fre_gcb_put();
	}
	return magic;
}

void fre_start_frame(struct render_info *thr)
{
	struct fre_render_data *fre;
	unsigned long flags;
	u32 app, magic, bit, boost;
	int n;

	if (!thr)
		return;
	fre = fre_render_data(thr);
	magic = fre_render_app_magic(thr, &app);
	if (!app || magic != fre->app_idx)
		return;

	if (app < 8) {
		if (fre_gcb_ready()) {
			spin_lock_irqsave(&fre_gcb.lock, flags);
			boost = fre_gcb.boost_flag;
			spin_unlock_irqrestore(&fre_gcb.lock, flags);
		} else {
			boost = 0;
		}
		bit = BIT(app);
		if (boost & bit) {
			fre->started = true;
			if (fre_gcb_ready()) {
				spin_lock_irqsave(&fre_gcb.lock, flags);
				fre_gcb.boost_flag &= ~bit;
				spin_unlock_irqrestore(&fre_gcb.lock, flags);
			}
			if (fre_gcb_ready()) {
				spin_lock_irqsave(&fre_gcb.lock, flags);
				fre_gcb.predict_flag &= ~bit;
				spin_unlock_irqrestore(&fre_gcb.lock, flags);
			}
		}
	}

	n = fre_db_get_frame_heavy_thread(magic, fre->heavy, FRE_HEAVY_THR_MAX);
	fre->heavy_num = (n >= 0 && n <= FRE_HEAVY_THR_MAX) ? n : 0;
	fre_runtime_reset_active_thrinfo(app);
}

void fre_start_frame_post(struct render_info *thr)
{
	struct fre_render_data *fre;
	u32 app, magic;

	if (!thr)
		return;
	fre = fre_render_data(thr);
	magic = fre_render_app_magic(thr, &app);

	if (!app || magic != fre->app_idx) {
		fre_db_search_add_app_idx(thr, fre_render_pid(thr), fre_render_tgid(thr));
	} else {
		fre_runtime_update_mux_rate(thr);
		if (fre->heavy_num >= 0)
			fre_db_update_frame_all(thr, fre->heavy, fre->heavy_num);
	}

	/* per frame accumulators restart */
	fre->heavy_run = 0;
	fre->stat_cnt = 0;
	fre->stat_sum = 0;
	fre->prev_a = fre->cur_a;
	fre->cur_a = 0;
	fre->cur_b = 0;
	fre->acc_c = 0;
	fre->stat_4 = 0;
	fre->rescue_stage = 0;
}

void fre_end_frame(struct render_info *thr)
{
	struct fre_render_data *fre;
	unsigned long flags;
	u32 app, magic, bit = 0, boost;
	int i;

	if (!thr)
		return;
	fre = fre_render_data(thr);
	if (!fre->app_idx)
		return;

	magic = fre_render_app_magic(thr, &app);

	/* stop accounting the dependency threads of the frame */
	for (i = 0; i < FRE_HEAVY_THR_MAX; i++) {
		struct task_struct *p;
		struct fre_task_info *ti;

		if (!fre->act[i].flag)
			break;
		fre->act[i].flag = 0;
		p = fre_get_task_struct_by_vpid(fre->act[i].tid, 0);
		if (!p)
			continue;
		ti = fre_ti(p);
		atomic_set(&ti->refcnt, 0);
		ti->total = 0;
		ti->cur = 0;
		ti->max = 0;
		ti->flags &= ~FRE_TF_CLEAR_MASK;
		ti->start = 0;
		if (magic != fre->app_idx) {
			ti->app_magic = 0;
			ti->heavy_idx = 0;
		}
		fre_put_task_struct(p, 0);
	}

	if (app > 7 || magic != fre->app_idx)
		return;

	bit = BIT(app);
	if (fre_gcb_ready()) {
		spin_lock_irqsave(&fre_gcb.lock, flags);
		boost = fre_gcb.boost_flag;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	} else {
		boost = 0;
	}

	if (boost & bit) {
		fre->started = true;
		if (fre_gcb_ready()) {
			spin_lock_irqsave(&fre_gcb.lock, flags);
			fre_gcb.boost_flag &= ~bit;
			boost = fre_gcb.boost_flag;
			spin_unlock_irqrestore(&fre_gcb.lock, flags);
			if (boost)
				goto clear;
		}
		if (!g_fre_ml_test_mask)
			fbt_potential_add_freq_ceiling(thr);
	}
clear:
	if (fre_gcb_ready()) {
		spin_lock_irqsave(&fre_gcb.lock, flags);
		fre_gcb.predict_flag &= ~bit;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	}
}

/* ---- prediction ---- */

int fre_runtime_update_mux_rate(struct render_info *thr)
{
	struct fre_render_data *fre;
	struct fre_app_cb *cb;
	unsigned long flags;
	u64 vals[7], in = 1, tout = 1;
	s64 q2q;
	u32 app, type;

	if (!thr)
		return -1;
	fre = fre_render_data(thr);
	if (!fre->app_idx)
		return -1;
	app = fre->app_idx & 0xf;
	cb = fre_get_app_cb(app);
	if (!cb || cb->status != FRE_ST_READY)
		return -1;

	fre_appcb_get(cb);
	q2q = fre_render_q2q(thr);

	if (cb->wl_status == FRE_ST_READY && cb->ml_state == FRE_ST_READY) {
		vals[0] = fre->blc_stat;
		vals[1] = div_u64(max(fre->cpu_time, fre->gpu_time), 1000);
		vals[2] = div_u64(fre->t_end - fre->t_start, 1000);
		vals[3] = fre->stat_cnt;
		vals[4] = fre->stat_4;
		vals[5] = fre->stat_5;
		vals[6] = div_u64(q2q, 1000);

		for (type = 0; type < FRE_STAT_TYPES; type++) {
			u64 ra[2], rb[2], a, b;

			if (!(g_fre_ml_stat_rate_mask & BIT(type)))
				continue;
			if (fre_db_get_mlearn_stat_rate(app, type, vals[type], ra, rb))
				goto out;
			a = ra[0] ? ra[0] : 1;
			b = rb[0] ? rb[0] : 1;
			while (((a | b) >> 32) && a > 15 && b > 15) {
				a >>= 2;
				b >>= 2;
			}
			tout *= b;
			in *= a;
			while (in >> 32) {
				tout >>= 1;
				in >>= 1;
			}
		}
		spin_lock_irqsave(&cb->lock, flags);
		cb->rate_in = in;
		cb->rate_tout = tout;
		spin_unlock_irqrestore(&cb->lock, flags);
	} else if (cb->wl_status == FRE_ST_READY) {
		spin_lock_irqsave(&cb->lock, flags);
		cb->rate_in = 100;
		cb->rate_tout = 100;
		spin_unlock_irqrestore(&cb->lock, flags);
	}
out:
	fre_appcb_put(cb);
	return 0;
}

static bool fre_thr_active(const u8 *act, int n, u32 idx)
{
	int i;

	for (i = 0; i < n; i++)
		if (act[i] == idx)
			return true;
	return false;
}

/* does the pattern (a, b) of the whitelist predict a timeout with the model of the frame? */
static bool fre_wl_hit(u64 r_in, u64 r_tout, u64 rate_in, u64 rate_tout)
{
	while (((r_in | r_tout) >> 32) && r_in > 15 && r_tout > 15) {
		r_in >>= 1;
		r_tout >>= 1;
	}
	return r_in * rate_in < r_tout * rate_tout;
}

static int cmp_u8(const void *a, const void *b)
{
	return *(const u8 *)a - *(const u8 *)b;
}

/* returns 1 if a boost should be requested for the app */
int fre_runtime_predict_once(struct fre_gcb *gcb, u32 app)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	u8 act[FRE_HEAVY_THR_MAX] = { };
	u8 newt[16] = { };
	unsigned long flags;
	u64 rate_in, rate_tout;
	int n, prev, nnew, u, ret = 0;
	u8 *tab;

	if (!gcb || !cb || cb->status != FRE_ST_READY)
		return -1;

	fre_appcb_get(cb);
	rcu_read_lock();

	spin_lock_irqsave(&cb->lock, flags);
	if (cb->wl_status != FRE_ST_READY) {
		spin_unlock_irqrestore(&cb->lock, flags);
		goto out;
	}
	n = min(cb->heavy_cnt, FRE_HEAVY_THR_MAX);
	prev = cb->heavy_prev_cnt;
	memcpy(act, cb->heavy_idx, n);
	cb->heavy_prev_cnt = n;
	tab = cb->wl_tab;
	rate_in = cb->rate_in;
	rate_tout = cb->rate_tout;
	spin_unlock_irqrestore(&cb->lock, flags);

	nnew = n - prev;
	if (nnew <= 0 || !tab || !rate_in || !rate_tout)
		goto out;
	nnew = min(nnew, 16);
	memcpy(newt, act + prev, nnew);
	sort(act, n, 1, cmp_u8, NULL);

	for (u = 0; u < nnew; u++) {
		u8 t = newt[u];
		int w;

		if (!fre_thr_active(act, n, t))
			continue;
		if (cb->wl_len[0] < t)
			goto out;

		/* triples: the new thread is byte w of the pattern */
		if (n > 2 && cb->wl_sort[2] && cb->wl_item[2]) {
			for (w = 0; w < 3; w++) {
				u8 end = tab[t * 10 + 5 + 2 * w];
				u8 pos = tab[t * 10 + 4 + 2 * w];
				struct fre_wl_sort *srt = cb->wl_sort[2 + w];
				static const int o1[3] = { 1, 0, 0 }, o2[3] = { 2, 2, 1 };

				if (!end || pos > end)
					continue;
				for (; pos <= end; pos++) {
					u32 key = srt[pos].key;
					struct fre_wl_item *it = &cb->wl_item[2][srt[pos].idx];

					if (!fre_thr_active(act, n, (key >> (8 * o1[w])) & 0xff) ||
					    !fre_thr_active(act, n, (key >> (8 * o2[w])) & 0xff))
						continue;
					if (fre_wl_hit(it->r_in, it->r_tout, rate_in, rate_tout))
						goto hit;
				}
			}
		}

		/* pairs: the new thread is byte w of the pattern */
		if (n > 1 && cb->wl_sort[0] && cb->wl_item[1]) {
			for (w = 0; w < 2; w++) {
				u8 end = tab[t * 10 + 1 + 2 * w];
				u8 pos = tab[t * 10 + 2 * w];
				struct fre_wl_sort *srt = cb->wl_sort[w];

				if (!end || pos > end)
					continue;
				for (; pos <= end; pos++) {
					u32 key = srt[pos].key;
					struct fre_wl_item *it = &cb->wl_item[1][srt[pos].idx];

					if (!fre_thr_active(act, n, (key >> (w ? 0 : 8)) & 0xff))
						continue;
					if (fre_wl_hit(it->r_in, it->r_tout, rate_in, rate_tout))
						goto hit;
				}
			}
		}
	}
	goto out;
hit:
	ret = 1;
out:
	rcu_read_unlock();
	fre_appcb_put(cb);
	return ret;
}

void fre_runtime_predict_work(struct kthread_work *work)
{
	struct fre_gcb *gcb = &fre_gcb;
	unsigned long flags;
	u32 ml, flag, boost, m;
	s32 cap;
	u64 now, prev_ts;

	if (gcb->status != FRE_ST_READY) {
		spin_lock_irqsave(&gcb->lock, flags);
		gcb->predict_busy = false;
		spin_unlock_irqrestore(&gcb->lock, flags);
		return;
	}

	fre_gcb_get();
	mutex_lock(&gcb->predict_lock);
	spin_lock_irqsave(&gcb->lock, flags);
	prev_ts = gcb->prev_predict_ts;
	spin_unlock_irqrestore(&gcb->lock, flags);

	now = fre_get_time(1);
	spin_lock_irqsave(&gcb->lock, flags);
	if ((now - prev_ts) >> 5 < 0xc35) {
		gcb->predict_busy = false;
		spin_unlock_irqrestore(&gcb->lock, flags);
		mutex_unlock(&gcb->predict_lock);
		fre_gcb_put();
		return;
	}
	cap = gcb->limited_cap;
	ml = gcb->ml_en;
	flag = gcb->predict_flag;
	gcb->predict_flag = 0;
	boost = gcb->boost_flag;
	spin_unlock_irqrestore(&gcb->lock, flags);

	m = ml & flag;
	if ((u32)(cap - 1) > 0x62 && (g_fre_thm_ctl < 4 || g_fre_thm_enable < 1) && m) {
		u32 app;

		for (app = 1; app <= FRE_APP_MAX; app++) {
			u32 bit = BIT(app);

			if (m & bit) {
				m &= ~bit;
				if (!(boost & bit) && fre_runtime_predict_once(gcb, app) == 1) {
					u32 old;

					spin_lock_irqsave(&gcb->lock, flags);
					old = gcb->boost_flag;
					gcb->boost_flag |= bit;
					spin_unlock_irqrestore(&gcb->lock, flags);
					if (!old && !g_fre_ml_test_mask)
						fbt_free_bhr();
					break;
				}
			}
			if (!m)
				break;
		}
	}

	spin_lock_irqsave(&gcb->lock, flags);
	gcb->prev_predict_ts = now;
	gcb->predict_busy = false;
	spin_unlock_irqrestore(&gcb->lock, flags);
	mutex_unlock(&gcb->predict_lock);
	fre_gcb_put();
}

void fre_runtime_predict_irq_work(struct irq_work *work)
{
	if (fre_gcb.status == FRE_ST_READY)
		fre_kthread_queue_work(&fre_gcb.predict_worker, &fre_gcb.predict_work);
}

int fre_runtime_predict_tick_work(int from_tick)
{
	unsigned long flags;

	spin_lock_irqsave(&fre_gcb.lock, flags);
	if (from_tick == 1 && fre_get_time(1) - fre_gcb.prev_predict_ts < 2000000) {
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
		return 0;
	}
	if ((fre_gcb.predict_flag & fre_gcb.ml_en) && !fre_gcb.predict_busy) {
		fre_gcb.predict_busy = true;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
		fre_irq_work_queue(&fre_gcb.predict_irq);
		return 0;
	}
	spin_unlock_irqrestore(&fre_gcb.lock, flags);
	return 0;
}

/* ---- pnp db interface ---- */

static int fre_out(char *buf, const char *tmp, int len)
{
	memcpy(buf, tmp, len);
	buf[len] = '\0';
	return len;
}

int fre_db_get_db_cmd(char *buf)
{
	char *s = vmalloc(0x400);
	unsigned long flags;
	s64 m1m, m1t, m2m, m2t;
	int len;

	if (!s) {
		memcpy(buf, "err: no memory!\n", 17);
		return 0x10;
	}
	memset(s, 0, 0x400);

	flags = fbt_potential_lock();
	m1m = g_fre_mode_1_max_threshold;
	m1t = g_fre_mode_1_total_threshold;
	m2m = g_fre_mode_2_max_threshold;
	m2t = g_fre_mode_2_total_threshold;
	fbt_potential_unlock(flags);

	len = scnprintf(s, 0x400,
		"version:%s\nfre feature:%s\nfre driver:%s\nrate_mask:0x%x\ntest_mask:0x%x\ntout_percent:%d\nm1:max=%lld,total=%lld\nm2:max=%lld,total=%lld\nthm feature:%d:%d\npcbtemp:%d cputemp:%d th1:%d th2:%d\nttemp:%d ttemp_th:%d\ntfps limit:min:%d max:%d percent:[0]%d [1]%d limt_hard:[0]%d [1]%d\nmax_aa:%d pid:%d tfps:%d\ntick period:%lld\n",
		FRE_VERSION, g_tran_pnp_forecast_resuce_en == 1 ? "enabled" : "disabled",
		g_fre_init_ready == 1 ? "done" : "not ready",
		g_fre_ml_stat_rate_mask, g_fre_ml_test_mask, g_fre_ml_tout_percent,
		m1m, m1t, m2m, m2t,
		g_fre_thm_ctl, g_fre_thm_enable, g_fre_thm_pcb_temp, g_fre_thm_cpu_temp,
		g_fre_thm_th_temp[0], g_fre_thm_th_temp[1],
		g_fre_thm_target_temp, g_fre_thm_target_temp_th,
		g_fre_thm_tfps_limt_min, g_fre_thm_tfps_limt_max,
		g_fre_thm_tfps_limt_percent[0], g_fre_thm_tfps_limt_percent[1],
		g_fre_thm_tfps_limt_hard[0], g_fre_thm_tfps_limt_hard[1],
		g_fre_thm_max_aa, g_fre_thm_max_pid, g_fre_thm_max_tfps,
		(long long)g_fre_thm_timer_interval);
	len = fre_out(buf, s, len);
	vfree(s);
	return len;
}

int fre_db_set_db_cmd(const char *buf, int len)
{
	u64 *c = g_pnp_fre_cmd;
	int test = g_fre_ml_test_mask;
	int en = g_fre_thm_enable;
	u32 i;

	sscanf(buf, "%llu,%llu,%llu,%llu", &c[0], &c[1], &c[2], &c[3]);

	switch (c[0]) {
	case 1:
		if (c[1] == 1) {
			if (c[2] == 0) {
				for (i = 0; i < 8; i++)
					fre_db_update_mlearn(i);
			} else if (c[2] < 8) {
				fre_db_update_mlearn(c[2]);
			} else {
				return len;
			}
		}
		break;
	case 2:
		if (c[1] == 3) {
			g_fre_ml_tout_percent = c[2];
			if (c[2] - 1 > 99)
				g_fre_ml_tout_percent = 100;
		} else if (c[1] == 2) {
			test = c[2];
		} else if (c[1] == 1) {
			g_fre_ml_stat_rate_mask = c[2];
		}
		break;
	case 3:
		if (c[1] - 1 < 2 && c[3] - 1000000 < 0x5d75c81)
			fre_set_mode_threshold(c[1], c[2], c[3]);
		break;
	case 4:
		switch (c[1]) {
		case 0:
			if (en != (c[2] != 0)) {
				g_fre_thm_enable = c[2] != 0;
				g_fre_thm_max_pid = 0;
				g_fre_thm_max_tfps = 0;
				g_fre_thm_max_aa = 0;
			}
			if (g_fre_thm_ctl != (c[3] != 0))
				g_fre_thm_ctl = c[3] != 0;
			if (en != (c[2] != 0)) {
				if (g_fre_thm_enable < 1)
					fre_thm_tick_stop();
				else
					fre_thm_tick_start();
			}
			break;
		case 2:
			g_fre_thm_th_temp[0] = c[2];
			g_fre_thm_th_temp[1] = c[3];
			break;
		case 3:
			g_fre_thm_target_temp = c[2];
			g_fre_thm_target_temp_th = c[3];
			break;
		case 4:
			g_fre_thm_tfps_limt_max = c[3];
			g_fre_thm_tfps_limt_min = c[2];
			break;
		case 5:
			if (c[2] > 100 || c[3] > 100)
				return len;
			g_fre_thm_tfps_limt_percent[0] = c[2];
			g_fre_thm_tfps_limt_percent[1] = c[3];
			break;
		case 6:
			g_fre_thm_tfps_limt_hard[0] = c[2] != 0;
			g_fre_thm_tfps_limt_hard[1] = c[3] != 0;
			break;
		case 7:
			if (c[2] - 1000000 < 0x895441)
				g_fre_thm_timer_interval = c[2];
			break;
		}
		break;
	}
	g_fre_ml_test_mask = test;
	return len;
}

int fre_db_get_db_status(char *buf)
{
	char *s = vmalloc(0x400);
	int len = 0;

	if (!s) {
		memcpy(buf, "err: no memory!\n", 17);
		return 0x10;
	}

	if (g_pnp_fre_status[0] == 1) {
		if (g_pnp_fre_status[1] == 2) {
			u32 idx = g_pnp_fre_status[2];

			if (idx - 1 < 7) {
				struct fre_app_cb *cb = &fre_app_cb[idx];

				if (cb->status == FRE_ST_READY) {
					unsigned long flags;
					u32 pat[3], wl[3], wl_status, ml_cycle;
					u64 smp, tout, boost, btout;
					u64 e_all, e_in, e_out;
					s64 d;
					char comm[16];
					int pid, rs, ref;

					fre_appcb_get(cb);
					memcpy(comm, cb->main_comm, sizeof(comm));
					comm[15] = 0;
					pid = cb->main_pid;
					rs = cb->reclaim_status;
					ref = atomic_read(&cb->ref);
					spin_lock_irqsave(&cb->lock, flags);
					memcpy(pat, cb->pat_head, sizeof(pat));
					memcpy(wl, cb->wl_len, sizeof(wl));
					wl_status = cb->wl_status;
					smp = cb->sample_cnt;
					tout = cb->tout_cnt;
					boost = cb->boost_cnt;
					btout = cb->boost_tout_cnt;
					ml_cycle = cb->ml_cycle;
					spin_unlock_irqrestore(&cb->lock, flags);

					d = boost - btout;
					e_all = smp ? div64_u64((d + (tout - btout)) * 10000, smp) : 0;
					e_in = smp - tout ? div64_u64(d * 10000, smp - tout) : 0;
					e_out = tout ? div64_u64((tout - btout) * 10000, tout) : 0;
					len = scnprintf(s, 0x400,
						"app_cb:%d\ncb_status:0x%x\nreference:%d\nmain_comm:%s\nmain_pid:%d\nreclaim_status:%d\npattern_id_last[3]:0x%x,0x%x,0x%x\nsample_cnt:%llu\ntimeout_cnt[0]:%llu\nwlist_status:0x%x\nwlist_len[0]=%u,wlist_len[1]=%u,wlist_len[2]=%u\nml_sample:%020llu,ml_tout:%020llu\nml_boost:%020llu,ml_boost_tout:%020llu\nml_cycle:%u,ml_err[all]:%llu,ml_err[tin]:%llu,ml_err[tout]:%llu\n",
						idx, FRE_ST_READY, ref, comm, pid, rs,
						pat[0], pat[1], pat[2], smp, tout, wl_status,
						wl[0], wl[1], wl[2], smp, tout, boost, btout,
						ml_cycle, e_all, e_in, e_out);
					fre_appcb_put(cb);
				} else {
					len = scnprintf(s, 0x400, "app_cb:%d \ncb_status:0x%x\nreference:%d",
							idx, cb->status, 0);
				}
			} else {
				len = scnprintf(s, 0x400, "app_cb:error idx\n");
			}
		} else if (g_pnp_fre_status[1] == 1) {
			if (fre_gcb_ready()) {
				unsigned long flags;
				u32 cap, en, rdy, bst;
				u64 pb;
				bool pip, rip;
				int ref;

				fre_gcb_get();
				spin_lock_irqsave(&fre_gcb.lock, flags);
				cap = fre_gcb.limited_cap;
				en = fre_gcb.ml_en;
				rdy = fre_gcb.predict_flag;
				bst = fre_gcb.boost_flag;
				pb = fre_gcb.prev_boost_ts;
				pip = fre_gcb.predict_busy;
				ref = atomic_read(&fre_gcb.ref);
				spin_unlock_irqrestore(&fre_gcb.lock, flags);
				rip = fre_gcb.reclaim_busy;
				len = scnprintf(s, 0x400,
					"fre_gcb:\ncb_status:0x%x\nreference:%d\nlimited_cap:%d\nmlearn_predict_en:0x%x\nmlearn_predict_ready:0x%x\nboost_in_progress:0x%x\nprev_boost_ts:%llu\nprev_predict_ts:%llu\npredict_in_progress:0x%x\nreclaim_in_progress:0x%x\n",
					FRE_ST_READY, ref, cap, en, rdy, bst, pb,
					fre_gcb.prev_predict_ts, pip, rip);
				fre_gcb_put();
			} else {
				len = scnprintf(s, 0x400, "fre_gcb:\ncb_status:0x%x\n", fre_gcb.status);
			}
		}
	}
	len = fre_out(buf, s, len);
	vfree(s);
	return len;
}

int fre_db_set_db_status(const char *buf, int len)
{
	u64 v[4] = { };
	int a[4] = { }, i;

	sscanf(buf, "%d,%d,%d,%d", &a[0], &a[1], &a[2], &a[3]);
	for (i = 0; i < 4; i++)
		v[i] = (u32)a[i];
	memcpy(g_pnp_fre_status, v, sizeof(v));
	return len;
}

/* ---- module ---- */

static int fre_init(void)
{
	unsigned long flags;
	int ret;

	ret = fre_db_init();
	flags = fbt_potential_lock();
	if (ret < 0) {
		g_fre_init_ready = 0;
		fbt_potential_unlock(flags);
		return ret;
	}

	g_fre_mode_1_max_threshold = 3000000;
	g_fre_mode_1_total_threshold = 99000000;
	g_fre_mode_2_max_threshold = 2000000;
	g_fre_mode_2_total_threshold = 6000000;

	fre_potential_ops.register_render = fre_register_render;
	fre_potential_ops.mark_dep_locked = fre_mark_task_dep;
	fre_potential_ops.unmark_dep_locked = fre_unmark_task_dep;
	fre_potential_ops.update_task = fre_update_task_status;
	fre_potential_ops.exit_task = fre_task_exit;
	fre_potential_ops.init_task = fre_task_init;
	fre_potential_ops.start_frame = fre_start_frame;
	fre_potential_ops.start_frame_post = fre_start_frame_post;
	fre_potential_ops.end_frame = fre_end_frame;
	fre_potential_ops.predict_task = fre_potential_predict_task;
	fre_potential_ops.get_db_cmd = fre_db_get_db_cmd;
	fre_potential_ops.set_db_cmd = fre_db_set_db_cmd;
	fre_potential_ops.get_boost_status = fre_get_boost_status;
	fre_potential_ops.set_boost_status = fre_set_boost_status;
	fre_potential_ops.get_db_status = fre_db_get_db_status;
	fre_potential_ops.set_db_status = fre_db_set_db_status;
	g_fre_init_ready = 1;
	fbt_potential_unlock(flags);

	return fre_thm_init();
}

static void fre_exit(void)
{
	unsigned long flags;

	g_tran_pnp_forecast_resuce_en = 0;
	fre_thm_exit();
	fre_db_exit();
	flags = fbt_potential_lock();
	g_fre_init_ready = 0;
	memset(&fre_potential_ops, 0, sizeof(fre_potential_ops));
	fbt_potential_unlock(flags);
}

static int __init fre_ko_init(void)
{
	int ret;

	ret = fre_register_trace();
	if (ret)
		return ret;
	ret = fre_init();
	if (ret)
		return ret;
	pr_info("FRE: init success!\n");
	return 0;
}

static void __exit fre_ko_exit(void)
{
	fre_exit();
}

module_init(fre_ko_init);
module_exit(fre_ko_exit);
MODULE_DESCRIPTION("Transsion FRE " FRE_VERSION);
MODULE_LICENSE("GPL");
