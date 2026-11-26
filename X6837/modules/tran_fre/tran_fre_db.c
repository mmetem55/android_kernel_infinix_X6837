// SPDX-License-Identifier: GPL-2.0
/*
 * FRE database: global/app control blocks, the pattern and statistics idr
 * items, the online learning (mlearn) of the timeout model and the reclaim
 * of unregistered apps.
 */
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sort.h>
#include <linux/string.h>
#include <linux/vmalloc.h>
#include "tran_fre.h"

struct fre_gcb fre_gcb;
struct fre_app_cb fre_app_cb[FRE_APP_NUM];

int g_fre_ml_stat_rate_mask;
int g_fre_ml_tout_percent;

/* base: first idr item, nids: items per type, max_idx: last bucket, div: value -> bucket */
const struct fre_stat_desc fre_stat_tab[FRE_STAT_TYPES] = {
	{ 0,  0, 10,  50,    2 },	/* blc */
	{ 1, 16, 10,  50, 1000 },	/* max(cpu, gpu) time, ms */
	{ 2, 32, 10, 100,  100 },	/* dequeue length, 0.1 ms */
	{ 3, 48, 10,  50,    1 },
	{ 4, 64, 10,  50,    2 },
	{ 5, 80, 10, 100,    1 },
	{ 6, 96, 10, 100, 1000 },	/* q2q, ms */
};

static inline void *fre_zalloc(size_t size)
{
	return kzalloc(size, size > 0x2000 ? GFP_KERNEL : GFP_ATOMIC);
}

static void *fre_idr_get(u32 id)
{
	void *p;

	mutex_lock(&fre_gcb.idr_mlock);
	p = fre_idr_find(&fre_gcb.idr, id);
	mutex_unlock(&fre_gcb.idr_mlock);
	return p;
}

static int fre_idr_add_item(void *ptr, u32 id)
{
	int ret;

	if ((int)id < 0 || !ptr)
		return -1;

	mutex_lock(&fre_gcb.idr_mlock);
	if (fre_idr_find(&fre_gcb.idr, id)) {
		ret = -ENOSPC;
	} else {
		fre_idr_preload(GFP_KERNEL);
		ret = fre_idr_alloc(&fre_gcb.idr, ptr, id, id + 1, GFP_ATOMIC);
		fre_idr_preload_end();
		if (ret < 0)
			ret = -ENOMEM;
	}
	mutex_unlock(&fre_gcb.idr_mlock);
	return ret;
}

static void fre_idr_del_item(u32 id, bool free_it)
{
	void *p;

	if ((int)id < 0)
		return;

	mutex_lock(&fre_gcb.idr_mlock);
	p = fre_idr_find(&fre_gcb.idr, id);
	mutex_unlock(&fre_gcb.idr_mlock);
	if (p && free_it)
		kfree(p);

	mutex_lock(&fre_gcb.idr_mlock);
	fre_idr_preload(GFP_KERNEL);
	fre_idr_remove(&fre_gcb.idr, id);
	fre_idr_preload_end();
	mutex_unlock(&fre_gcb.idr_mlock);
}

/* ---- gcb / app cb status ---- */

static void fre_appcb_clear_thr_info(struct fre_app_cb *cb)
{
	memset(cb->heavy_tid, 0, sizeof(cb->heavy_tid));
	memset(cb->heavy_idx, 0, sizeof(cb->heavy_idx));
	cb->heavy_cnt = 0;
	cb->heavy_prev_cnt = 0;
}

static void fre_appcb_init(struct fre_app_cb *cb, int idx)
{
	unsigned long flags;

	cb->status = FRE_ST_FREE;
	atomic_set(&cb->ref, 0);
	cb->idx = 0;
	memset(cb->main_comm, 0, sizeof(cb->main_comm));
	cb->main_pid = 0;
	cb->ml_state = FRE_ST_FREE;
	cb->reclaim_status = 0;
	spin_lock_init(&cb->lock);
	spin_lock_init(&cb->thm_lock);

	spin_lock_irqsave(&cb->lock, flags);
	cb->last_ts = 0;
	cb->thr_idx_cnt = 0;
	cb->thr_idx_max = FRE_THR_IDX_MAX;
	cb->wl_status = FRE_ST_FREE;
	spin_unlock_irqrestore(&cb->lock, flags);

	cb->rate_in = 1;
	cb->rate_tout = 1;
	cb->rate_in1 = 1;
	cb->rate_tout1 = 1;
	memset(cb->pat_head, 0, sizeof(cb->pat_head));
	memset(cb->q2q_sum, 0, sizeof(cb->q2q_sum));
	cb->wl_tab = NULL;
	memset(cb->wl_item, 0, sizeof(cb->wl_item));
	memset(cb->wl_sort, 0, sizeof(cb->wl_sort));
	memset(cb->wl_len, 0, sizeof(cb->wl_len));
	fre_appcb_clear_thr_info(cb);
	fre_thm_node_init(cb);
}

u32 fre_runtime_get_magic_app_idx(u32 idx)
{
	u32 magic = U32_MAX;

	if ((idx & 0xf) < 9 && fre_gcb_ready() && idx < FRE_APP_NUM) {
		fre_gcb_get();
		magic = fre_gcb.app_tgid[idx];
		fre_gcb_put();
	}
	return magic;
}

static u32 fre_runtime_set_magic_app_idx(u32 idx, int clear)
{
	u32 magic = U32_MAX;

	idx &= 0xf;
	if (idx < FRE_APP_NUM && fre_gcb_ready()) {
		fre_gcb_get();
		magic = clear ? 0 : (idx | (u32)fre_get_time(1) << 4);
		fre_gcb.app_tgid[idx] = magic;
		fre_gcb_put();
	}
	return magic;
}

/* ---- app registration ---- */

void fre_db_queue_reclaim(void)
{
	if (fre_gcb_ready() && !fre_gcb.reclaim_busy) {
		fre_gcb.reclaim_busy = true;
		fre_kthread_queue_work(&fre_gcb.reclaim_worker, &fre_gcb.reclaim_work);
	}
}

static void fre_task_reset(struct task_struct *p, u32 magic, u32 flags)
{
	struct fre_task_info *ti = fre_ti(p);

	ti->app_magic = magic;
	ti->flags = flags;
	ti->heavy_idx = 0;
	ti->total = 0;
	ti->cur = 0;
	ti->max = 0;
	ti->start = 0;
	atomic_set(&ti->refcnt, 0);
}

int fre_db_register_app_idx(int tgid)
{
	u64 oldest = fre_get_time(1);
	int reclaim_idx = -1;
	struct fre_app_cb *cb;
	int i;

	if (tgid < 1)
		return -1;

	/* already registered? */
	for (i = 1; i <= FRE_APP_MAX; i++) {
		cb = &fre_app_cb[i];
		fre_appcb_get(cb);
		if (cb->status != FRE_ST_FREE && cb->status != FRE_ST_RECLAIM &&
		    cb->main_pid == tgid) {
			fre_appcb_put(cb);
			return i;
		}
		fre_appcb_put(cb);
	}

	for (i = 1; i <= FRE_APP_MAX; i++) {
		struct task_struct *p;
		unsigned long flags;
		u64 ts;

		cb = &fre_app_cb[i];
		fre_appcb_get(cb);

		if (cb->status == FRE_ST_READY) {
			spin_lock_irqsave(&cb->lock, flags);
			ts = cb->last_ts;
			spin_unlock_irqrestore(&cb->lock, flags);
			if (ts && ts < oldest) {
				reclaim_idx = i;
				oldest = ts;
			}
		} else if (cb->status == FRE_ST_FREE && atomic_read(&cb->ref) < 2) {
			cb->status = FRE_ST_CREATING;
			p = fre_get_task_struct_by_vpid(tgid, 0);
			if (!p) {
				cb->status = FRE_ST_FREE;
				fre_appcb_put(cb);
				return -1;
			}
			cb->main_pid = tgid;
			cb->idx = i;
			memcpy(cb->main_comm, p->comm, sizeof(cb->main_comm));
			fre_task_reset(p, 0, FRE_TF_REGISTERED);
			fre_ti(p)->app_magic = fre_runtime_set_magic_app_idx(i, 0);
			fre_put_task_struct(p, 0);

			cb->rate_in = 1;
			cb->rate_tout = 1;
			cb->rate_in1 = 1;
			cb->rate_tout1 = 1;
			spin_lock_irqsave(&cb->lock, flags);
			cb->last_ts = fre_get_time(1);
			spin_unlock_irqrestore(&cb->lock, flags);

			if (cb->status == FRE_ST_CREATING)
				fre_thm_register_node(cb);
			cb->status = FRE_ST_READY;
			fre_appcb_put(cb);
			return i;
		}
		fre_appcb_put(cb);
	}

	/* no free slot: reclaim the least recently used app unless one is pending */
	if (reclaim_idx != -1) {
		for (i = 1; i <= FRE_APP_MAX; i++) {
			if (fre_gcb_ready() && fre_gcb.app_tgid[i] == 0) {
				reclaim_idx = -1;
				goto full;
			}
		}
		fre_db_unregister_app_idx(reclaim_idx, 0);
	}
full:
	FRE_W("fre_db_register_app_idx: app slot full! try to reclaim for tgid=%d reclaim_idx=%d\n",
	      tgid, reclaim_idx);
	return -1;
}

int fre_db_unregister_app_idx(u32 idx, int tgid)
{
	struct fre_app_cb *cb;

	if (idx >= FRE_APP_NUM)
		return -1;
	cb = fre_get_app_cb(idx);
	if (!cb) {
		FRE_E("fre_db_unregister_app_idx: null failed, tgid=%d app_idx=%d\n", tgid, idx);
		return -1;
	}

	fre_appcb_get(cb);
	if (!tgid || cb->main_pid == tgid) {
		switch (cb->status) {
		case FRE_ST_FREE:
		case FRE_ST_ERR:
		case FRE_ST_RECLAIM:
			goto out;
		default:
			cb->reclaim_status = 3;
			break;
		case FRE_ST_READY:
			if (fre_gcb_ready()) {
				fre_gcb_get();
				fre_gcb.app_tgid[idx] = 0;
				fre_gcb_put();
			}
			cb->status = FRE_ST_ERR;
			cb->reclaim_status = 2;
			fre_thm_unregister_node(cb);
			break;
		}
		fre_db_queue_reclaim();
	}
out:
	fre_appcb_put(cb);
	return 0;
}

int fre_db_search_add_app_idx(struct render_info *thr, int pid, int tgid)
{
	struct fre_render_data *fre;
	struct task_struct *p;
	u32 magic, idx, cur = U32_MAX;
	int ret;

	if (!thr || pid < 1 || tgid < 1)
		return -1;
	if (g_tran_pnp_forecast_resuce_en < 1)
		return -1;

	p = fre_get_task_struct_by_vpid(tgid, 0);
	if (!p)
		return -1;
	magic = fre_ti(p)->app_magic;
	fre_put_task_struct(p, 0);

	idx = magic & 0xf;
	cur = fre_runtime_get_magic_app_idx(idx);
	if (!magic || cur != magic || !idx) {
		int r = fre_db_register_app_idx(tgid);

		if (r <= 0)
			return 0;
		idx = r;
	}

	p = fre_get_task_struct_by_vpid(pid, 0);
	if (!p)
		return -1;

	if (p->tgid == tgid) {
		u32 m = fre_runtime_get_magic_app_idx(idx);

		fre = fre_render_data(thr);
		fre->app_idx = m;
		if (fre_ti(p)->app_magic != m)
			fre_task_reset(p, m, 0);
		ret = 0;
	} else {
		ret = -1;
	}
	fre_put_task_struct(p, 0);
	return ret;
}

int fre_runtime_register_thr_idx(struct fre_app_cb *cb)
{
	unsigned long flags;
	int n = 0;

	if (!cb)
		return 0;
	spin_lock_irqsave(&cb->lock, flags);
	n = cb->thr_idx_cnt + 1;
	if (cb->thr_idx_max < n)
		n = -1;
	else
		cb->thr_idx_cnt = n;
	spin_unlock_irqrestore(&cb->lock, flags);
	return n;
}

/* ---- pattern / statistics items ---- */

static struct fre_pattern *fre_db_register_pattern_idx(int app, u32 id, u32 pid)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	struct fre_pattern *pat;
	unsigned long flags;
	int chain;
	bool multi;
	struct task_struct *t;

	if (!cb) {
		FRE_E("fre_db_register_pattern_idx: failed idr_id=0x%x app_idx=%d, pid=%d\n",
		      id, app, pid);
		return NULL;
	}
	if (cb->status != FRE_ST_READY) {
		FRE_E("fre_db_register_pattern_idx: failed idr_id=0x%x app_idx=%d, pid=%d status=0x%x\n",
		      id, app, pid, cb->status);
		return NULL;
	}

	fre_appcb_get(cb);
	pat = fre_zalloc(sizeof(*pat));
	if (!pat) {
		FRE_E("fre_db_register_pattern_idx: alloc failed!app_idx=%d idr_id=0x%x, pid=%d, size=%u\n",
		      app, id, pid, (u32)sizeof(*pat));
		goto out;
	}

	if (!(id & 0xff)) {
		chain = -1;
		multi = false;
	} else if (!(id & 0xff00)) {
		chain = 0;
		multi = false;
	} else {
		chain = (id & 0xff0000) ? 2 : 1;
		multi = true;
	}

	pat->id = id & 0xffffff;
	pat->app = app;
	pat->valid = 0;

	if (multi) {
		pat->chain = chain;
		pat->tgid = 0;
	} else {
		pat->chain = pid;
		t = fre_get_task_struct_by_vpid(pid, 0);
		if (!t) {
			FRE_E("fre_db_register_pattern_idx: failed!app_idx=%d, pid=%d is null\n",
			      app, pid);
			goto fail;
		}
		pat->tgid = t->tgid;
		memcpy(pat->comm, t->comm, sizeof(pat->comm));
		fre_put_task_struct(t, 0);

		t = fre_get_task_struct_by_vpid(pat->tgid, 0);
		if (!t) {
			FRE_E("fre_db_register_pattern_idx: failed!app_idx=%d tgid=%d is null\n",
			      app, pat->tgid);
			goto fail;
		}
		memcpy(pat->pcomm, t->comm, sizeof(pat->pcomm));
		fre_put_task_struct(t, 0);
	}

	if (chain < 0)
		goto fail;

	if (fre_idr_add_item(pat, id) != (int)id)
		goto fail;

	spin_lock_irqsave(&cb->lock, flags);
	pat->next = cb->pat_head[chain];
	cb->pat_head[chain] = id;
	spin_unlock_irqrestore(&cb->lock, flags);
	fre_appcb_put(cb);
	return pat;

fail:
	kfree(pat);
	fre_idr_del_item(id, false);
out:
	fre_appcb_put(cb);
	return NULL;
}

static int fre_db_unregister_pattern_idx(int app, u32 id)
{
	struct fre_app_cb *cb;

	if (app >= FRE_APP_NUM || app == 8 || !fre_get_app_cb(app)) {
		FRE_E("fre_db_unregister_pattern_idx: failed! idr_id=0x%x app_idx=%d\n", id, app);
		return -1;
	}
	cb = fre_get_app_cb(app);
	if (cb->status != FRE_ST_RECLAIM) {
		FRE_E("fre_db_unregister_pattern_idx: failed!idr_id=0x%x app_idx=%d, status=0x%x\n",
		      id, app, cb->status);
		return -1;
	}
	fre_appcb_get(cb);
	fre_idr_del_item(id, true);
	fre_appcb_put(cb);
	return 0;
}

static void *fre_db_register_stat_idx(int app, u32 id, size_t size)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	void *p;
	int ret;

	if (!cb) {
		FRE_E("fre_db_register_stat_idx: failed! idr_id=0x%x app_idx=%d, size=%lu\n",
		      id, app, (unsigned long)size);
		return NULL;
	}
	if (cb->status != FRE_ST_READY && cb->status != FRE_ST_MLEARN) {
		FRE_E("fre_db_register_stat_idx: failed idr_id=0x%x app_idx=%d, size=%lu status=0x%x\n",
		      id, app, (unsigned long)size, cb->status);
		return NULL;
	}

	fre_appcb_get(cb);
	p = fre_zalloc(size);
	if (!p) {
		FRE_W("fre_db_alloc_mem: failed size=%lu!!!\n", (unsigned long)size);
		FRE_E("fre_db_register_stat_idx: alloc failed! app_idx=%d size=%u\n", app, (u32)size);
		goto out;
	}
	ret = fre_idr_add_item(p, id);
	if (ret != (int)id) {
		FRE_E("fre_db_register_stat_idx: add item failed! app_idx=%d, idr_id=0x%x, ret=0x%x\n",
		      app, id, ret);
		kfree(p);
		p = NULL;
	}
out:
	fre_appcb_put(cb);
	return p;
}

static int fre_db_unregister_stat_idx(int app, u32 id)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);

	if (!cb) {
		FRE_E("fre_db_unregister_stat_idx: failed! idr_id=0x%x app_idx=%d\n", id, app);
		return -1;
	}
	if (cb->status != FRE_ST_RECLAIM) {
		FRE_E("fre_db_unregister_stat_idx: failed! idr_id=0x%x app_idx=%d, status=0x%x\n",
		      id, app, cb->status);
		return -1;
	}
	fre_appcb_get(cb);
	fre_idr_del_item(id, true);
	fre_appcb_put(cb);
	return 0;
}

static u64 *fre_stat_item(int app, u32 id, size_t size)
{
	u64 *p = NULL;

	if (!(id & BIT(31)))
		p = fre_idr_get(id);
	if (!p)
		p = fre_db_register_stat_idx(app, id, size);
	return p;
}

static int fre_db_update_frame_stat_cnt(int app, u32 value, int *flags, u32 type)
{
	const struct fre_stat_desc *d = &fre_stat_tab[type];
	u32 base = FRE_ID_APP(app) | d->base | FRE_ID_STAT;
	size_t size = d->max_idx * 8 + 0x10;
	u64 *cnt, *tout, *btout;
	u32 b;

	if (!fre_gcb_ready())
		return -1;
	fre_gcb_get();

	cnt = fre_stat_item(app, base, size);
	if (!cnt) {
		FRE_E("fre_db_update_frame_stat_cnt: register_stat_idx failed! app_idx=%d idr_id=0x%x, size=%lu\n",
		      app, base, (unsigned long)size);
		goto err;
	}
	b = d->div ? value / d->div : 0;
	b = min(b, d->max_idx);
	cnt[b]++;

	tout = fre_stat_item(app, base + 1, size);
	if (!tout) {
		FRE_E("fre_db_update_frame_stat_cnt: register stat_idx failed! app_idx=%d idr_id=0x%x, size=%lu\n",
		      app, base + 1, (unsigned long)size);
		goto err;
	}
	if (flags[0] == 1)
		tout[b]++;

	btout = fre_stat_item(app, base + 2, size);
	if (!btout) {
		FRE_E("fre_db_update_frame_stat_cnt: register stat_idx failed! app_idx=%d idr_id=0x%x, size=%lu\n",
		      app, base + 2, (unsigned long)size);
		goto err;
	}
	if (flags[1] == 1)
		btout[b]++;

	fre_gcb_put();
	return 0;
err:
	fre_gcb_put();
	return -1;
}

static int fre_db_update_frame_pattern_cnt(int app, u32 pat, struct fre_heavy_thr *thr, int *flags)
{
	struct fre_pattern *p = NULL;
	u32 id = 0;
	u32 pid;

	if (!fre_gcb_ready())
		return -1;
	fre_gcb_get();

	if (!(pat >> 24))
		id = pat | FRE_ID_APP(app) | FRE_ID_PATTERN;

	if (!(id & BIT(31)))
		p = fre_idr_get(id);
	if (!p) {
		pid = pat < 0x100 && thr ? thr->tid : 0;
		p = fre_db_register_pattern_idx(app, id, pid);
		if (!p) {
			FRE_E("fre_db_update_frame_pattern_cnt:register failed!app_idx=%d, idr_id=0x%x\n",
			      app, id);
			fre_gcb_put();
			return -1;
		}
	}

	p->cnt++;
	if (flags[0] == 1)
		p->tout++;
	if (flags[1] == 1)
		p->btout++;
	fre_gcb_put();
	return 0;
}

static int cmp_heavy_thr(const void *a, const void *b)
{
	return ((const struct fre_heavy_thr *)a)->idx - ((const struct fre_heavy_thr *)b)->idx;
}

void fre_db_update_frame_all(struct render_info *thr, struct fre_heavy_thr *heavy, u32 num)
{
	struct fre_render_data *fre = fre_render_data(thr);
	u32 app = fre->app_idx & 0xf;
	struct fre_app_cb *cb;
	s64 cpu, gpu, t1, t2, q2q;
	int flags[2] = { 0, 0 };
	bool boosted = false;
	unsigned long irqf;
	u64 now, first_ts;
	u32 trigger = 0;
	u32 i, j, k;
	int ret = 0;
	u32 v[FRE_STAT_TYPES];

	if (app > FRE_APP_MAX)
		return;
	cb = &fre_app_cb[app];
	if (cb->status != FRE_ST_READY)
		return;

	fre_appcb_get(cb);
	now = fre_get_time(1);
	cpu = fre->cpu_time;
	gpu = fre->gpu_time;
	q2q = fre_render_q2q(thr);

	if (fre->started) {
		fre->started = false;
		if (!g_fre_ml_test_mask) {
			t1 = cpu * g_fre_ml_tout_percent / 100;
			t2 = gpu * g_fre_ml_tout_percent / 100;
		} else {
			t1 = cpu;
			t2 = gpu;
		}
		boosted = true;
	} else {
		t1 = cpu;
		t2 = gpu;
	}

	if (t1 < q2q && t2 < q2q) {
		flags[0] = 1;
		flags[1] = (fre->heavy_run > (u64)(t1 * 80 / 100) &&
			    fre->heavy_run > (u64)(t2 * 80 / 100)) ? 1 : 0;
	}

	spin_lock_irqsave(&cb->lock, irqf);
	cb->last_ts = now;
	if (cb->wl_status == FRE_ST_READY) {
		cb->sample_cnt++;
		if (flags[0] == 1) {
			cb->tout_cnt++;
			if (boosted) {
				cb->boost_cnt++;
				cb->boost_tout_cnt++;
			}
		} else if (boosted) {
			cb->boost_cnt++;
		}
	}
	cb->win_cnt++;
	if (!cb->first_ts)
		cb->first_ts = now;
	first_ts = cb->first_ts;
	spin_unlock_irqrestore(&cb->lock, irqf);

	if (num > 0) {
		if (heavy && num <= FRE_HEAVY_THR_MAX)
			sort(heavy, num, sizeof(*heavy), cmp_heavy_thr, NULL);

		for (i = 0; i < num; i++) {
			ret = fre_db_update_frame_pattern_cnt(app, heavy[i].idx & 0xff, &heavy[i], flags);
			for (j = i + 1; j < num; j++) {
				if (heavy[i].idx == heavy[j].idx)
					continue;
				ret = fre_db_update_frame_pattern_cnt(app,
					(heavy[i].idx & 0xff) | (heavy[j].idx & 0xff) << 8,
					NULL, flags);
				for (k = j + 1; k < num; k++) {
					if (heavy[j].idx == heavy[k].idx ||
					    heavy[i].idx == heavy[k].idx)
						continue;
					ret = fre_db_update_frame_pattern_cnt(app,
						(heavy[i].idx & 0xff) |
						(heavy[j].idx & 0xff) << 8 |
						(heavy[k].idx & 0xff) << 16,
						NULL, flags);
				}
			}
		}
		if (ret < 0) {
			FRE_E("fre_db_update_frame_all: update pattern failed! app_id=%d ret=%d\n",
			      app, ret);
			goto out;
		}
	}

	v[0] = fre->blc_stat;
	v[1] = div_u64(max(cpu, gpu), 1000);
	v[2] = div_u64(fre->t_end - fre->t_start, 1000);
	v[3] = fre->stat_cnt;
	v[4] = fre->stat_4;
	v[5] = fre->stat_5;
	v[6] = div_u64(q2q, 1000);

	for (i = 0; i < FRE_STAT_TYPES; i++) {
		ret = fre_db_update_frame_stat_cnt(app, v[i], flags, i);
		if (ret) {
			FRE_E("fre_db_update_frame_stat: update failed! app_idx=%d, loop: ret=%d, stat_sample[%d]=%u\n",
			      app, ret, i, v[i]);
			FRE_E("fre_db_update_frame_all: stat failed! app id:%d thr->pid:%d, thr->tgid:%d\n",
			      app, fre_render_pid(thr), fre_render_tgid(thr));
			goto out;
		}
	}

	if (!fre_gcb_ready())
		goto out;
	fre_gcb_get();

	if (cb->win_cnt > 40000 ||
	    (cb->win_cnt > 10000 && now - first_ts > 900000000000ULL)) {
		spin_lock_irqsave(&cb->lock, irqf);
		cb->first_ts = now;
		cb->win_cnt = 0;
		cb->ml_cycle++;
		spin_unlock_irqrestore(&cb->lock, irqf);
		trigger = BIT(app);
	}

	spin_lock_irqsave(&fre_gcb.lock, irqf);
	fre_gcb.limited_cap = fre->stat_5;
	if (trigger)
		fre_gcb.mlearn_flag |= trigger;
	spin_unlock_irqrestore(&fre_gcb.lock, irqf);

	if (trigger && fre_gcb_ready() && !fre_gcb.mlearn_busy) {
		fre_gcb.mlearn_busy = true;
		fre_kthread_queue_work(&fre_gcb.mlearn_worker, &fre_gcb.mlearn_work);
	}

	fre_thm_update_node(cb, thr);
	fre_gcb_put();
out:
	fre_appcb_put(cb);
}

/* collects (and consumes) the heavy threads detected for the app of a frame */
int fre_db_get_frame_heavy_thread(u32 magic, struct fre_heavy_thr *out, u32 max)
{
	u32 app = magic & 0xf;
	struct fre_app_cb *cb;
	u32 tids[FRE_HEAVY_THR_MAX];
	unsigned long flags;
	int cnt, n = 0, i;

	if (!out || max < 1 || max > FRE_HEAVY_THR_MAX || app > FRE_APP_MAX)
		return -1;
	cb = &fre_app_cb[app];
	if (cb->status != FRE_ST_READY)
		return -1;

	fre_appcb_get(cb);
	memset(out, 0, FRE_HEAVY_THR_MAX * sizeof(*out));

	spin_lock_irqsave(&cb->lock, flags);
	cnt = min(cb->heavy_cnt, FRE_HEAVY_THR_MAX);
	memcpy(tids, cb->heavy_tid, cnt * sizeof(u32));
	cb->heavy_cnt = 0;
	cb->heavy_prev_cnt = 0;
	spin_unlock_irqrestore(&cb->lock, flags);

	if (cnt == 0) {
		out[0].flag = 0;
		n = 0;
	} else {
		max = min_t(u32, max, cnt - 1);
		for (i = 0; i < cnt && i <= max; i++) {
			struct task_struct *p = fre_get_task_struct_by_vpid(tids[i], 1);

			if (!p)
				continue;
			if (fre_ti(p)->app_magic == magic) {
				out[n].tid = p->pid;
				out[n].flag = 1;
				out[n].idx = fre_ti(p)->heavy_idx;
				fre_ti(p)->flags &= ~FRE_TF_CLEAR_MASK;
				n++;
			}
			fre_put_task_struct(p, 1);
		}
	}
	fre_appcb_put(cb);
	return n;
}

/* ---- mlearn: the timeout model ---- */

static int fre_db_update_mlearn_prepare(u32 app)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	unsigned long flags;
	u64 now;
	int i;

	if (!cb)
		return -1;
	if (cb->status != FRE_ST_READY) {
		FRE_E("fre_db_update_mlearn_prepare: get cb failed app_idx=%d\n", app);
		return -1;
	}

	cb->status = FRE_ST_MLEARN_PREP;
	now = fre_get_time(1);
	for (i = 0; i < 1000; i++) {
		msleep(4);
		if (atomic_read(&cb->ref) != 0)
			continue;
		if (cb->status != FRE_ST_MLEARN_PREP || cb->reclaim_status != 0) {
			FRE_W("fre_db_update_mlearn_prepare: status failed! app_idx=%d i=%d\n", app, i);
			if (cb->status == FRE_ST_MLEARN_PREP && cb->reclaim_status == 0)
				cb->status = FRE_ST_READY;
			return -1;
		}
		fre_appcb_get(cb);
		cb->status = FRE_ST_MLEARN;
		spin_lock_irqsave(&cb->lock, flags);
		cb->last_ts = now;
		cb->wl_status = FRE_ST_MLEARN;
		cb->ml_state = FRE_ST_MLEARN;
		spin_unlock_irqrestore(&cb->lock, flags);
		return 0;
	}
	FRE_E("fre_db_update_mlearn_prepare: msleep failed! over count, app_idx=%d i=%d, app_ref=%d\n",
	      app, 1000, cb->reclaim_status);
	if (cb->status == FRE_ST_MLEARN_PREP)
		cb->status = FRE_ST_READY;
	return -1;
}

static void fre_db_update_mlearn_post(u32 app, int err)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	unsigned long flags;
	u32 bit;
	u32 st = FRE_ST_READY;

	if (!cb)
		return;

	if (cb->reclaim_status == 3) {
		cb->reclaim_status = 2;
		if (fre_gcb_ready()) {
			fre_gcb_get();
			fre_gcb.app_tgid[app] = 0;
			fre_gcb_put();
		}
		cb->status = FRE_ST_ERR;
		fre_db_queue_reclaim();
	} else if (cb->reclaim_status == 0) {
		cb->status = FRE_ST_READY;
	}

	fre_appcb_put(cb);

	spin_lock_irqsave(&cb->lock, flags);
	if (err)
		st = FRE_ST_MLEARN_PREP;
	cb->last_ts = fre_get_time(1);
	cb->wl_status = st;
	spin_unlock_irqrestore(&cb->lock, flags);

	if (fre_gcb_ready()) {
		bit = BIT(app);
		spin_lock_irqsave(&fre_gcb.lock, flags);
		if (err)
			fre_gcb.ml_en &= ~bit;
		else
			fre_gcb.ml_en |= bit;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);
	}
}

/* sums the sample counters of the q2q statistics (the reference of the model) */
static int fre_db_update_mlearn_q2qinfo(u32 app)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	u32 base = FRE_ID_APP(app) | FRE_ID_STAT | fre_stat_tab[FRE_STAT_Q2Q].base;
	u64 *item, sum[3] = { 0, 0, 0 };
	unsigned long flags;
	int i, k;

	if (!fre_gcb_ready())
		return -1;
	fre_gcb_get();
	if (!cb) {
		FRE_E("fre_db_update_mlearn_q2qinfo: null fail! app_idx=%d\n", app);
		goto err;
	}

	for (k = 0; k < 3; k++) {
		item = fre_idr_get(base + k);
		if (!item) {
			FRE_E("fre_db_update_mlearn_q2qinfo: get item failed! app_idx=%d, loop i=%d idr_id=0x%x\n",
			      app, k, base + k);
			goto err;
		}
		for (i = 0; i <= fre_stat_tab[FRE_STAT_Q2Q].max_idx; i++)
			sum[k] += item[i];
	}

	spin_lock_irqsave(&cb->lock, flags);
	cb->q2q_sum[0] = sum[0];
	cb->q2q_sum[1] = sum[1];
	cb->q2q_sum[2] = sum[2];
	spin_unlock_irqrestore(&cb->lock, flags);
	fre_gcb_put();
	return 0;
err:
	fre_gcb_put();
	return -1;
}

static u64 fre_ratio(u64 num, u64 den, u64 scale)
{
	u64 v = num * scale;

	if (v < den)
		return 1;
	return den ? div64_u64(v, den) : 0;
}

/*
 * Per bucket likelihoods of a statistic, from the three counters (all, timed
 * out, boosted+timed out) of the type:
 *   +3 P(bucket)              +4/+5 P(bucket | in time)
 *   +6/+7 P(bucket | timed out)   +8/+9 timed out share of the bucket
 */
int fre_db_update_mlearn_stat_rate(int app, u32 type, u64 total, u64 *q, u64 scale)
{
	const struct fre_stat_desc *d = &fre_stat_tab[type];
	u32 base = FRE_ID_APP(app) | FRE_ID_STAT | d->base;
	size_t rsize = (d->max_idx + 2) * 8;
	u64 *c[3], *r;
	int j, k;

	if (!fre_gcb_ready())
		return -1;
	fre_gcb_get();

	for (j = 0; j < 3; j++) {
		c[j] = fre_idr_get(base + j);
		if (!c[j]) {
			FRE_E("fre_db_update_mlearn_stat_rate: get cnt item failed! app_idx=%d, i=%d idr_id=0x%x\n",
			      app, j, base + j);
			goto err;
		}
	}

	r = fre_stat_item(app, base + 3, rsize);
	if (!r) {
		FRE_E("fre_db_update_mlearn_stat_rate: get rate item failed! app_idx=%d, i=%d idr_id=0x%x\n",
		      app, 3, base + 3);
		goto err;
	}
	for (k = 0; k <= d->max_idx; k++)
		r[k] = fre_ratio(c[0][k], total, scale);

	for (j = 0; j < 2; j++) {
		u64 *ra, *rb, *rc;

		ra = fre_stat_item(app, base + 4 + j, rsize);
		if (!ra)
			goto reg_err;
		for (k = 0; k <= d->max_idx; k++) {
			u64 den = total - q[j];
			u64 num = (c[0][k] - c[j + 1][k]) * scale;

			ra[k] = num < den ? 1 : (den ? div64_u64(num, den) : 0);
		}

		rb = fre_stat_item(app, base + 6 + j, rsize);
		if (!rb)
			goto reg_err;
		for (k = 0; k <= d->max_idx; k++)
			rb[k] = fre_ratio(c[j + 1][k], q[j], scale);

		rc = fre_stat_item(app, base + 8 + j, rsize);
		if (!rc)
			goto reg_err;
		for (k = 0; k <= d->max_idx; k++)
			rc[k] = c[0][k] ? fre_ratio(c[j + 1][k], c[0][k], scale) : 1;
	}

	fre_gcb_put();
	return 0;
reg_err:
	FRE_E("fre_db_update_mlearn_stat_rate: register stat_idx failed! app_idx=%d, i=%d idr_id=0x%x\n",
	      app, type, base);
err:
	fre_gcb_put();
	return -1;
}

int fre_db_get_mlearn_stat_rate(int app, u32 type, u32 val, u64 *rate_a, u64 *rate_b)
{
	const struct fre_stat_desc *d;
	u32 base, id, b;
	u64 *item;
	int k;

	if (!fre_gcb_ready())
		return -1;
	fre_gcb_get();

	if (app < 1 || !rate_a || !rate_b || type >= FRE_STAT_TYPES) {
		FRE_E("fre_db_get_mlearn_stat_rate: check failed! app_idx=%d, stat_type=%d\n", app, type);
		goto err;
	}
	d = &fre_stat_tab[type];
	base = FRE_ID_APP(app) | FRE_ID_STAT | d->base;
	b = d->div ? val / d->div : 0;
	b = min(b, d->max_idx);

	for (k = 0; k < 4; k++) {
		id = base + 4 + k;
		item = fre_idr_get(id);
		if (!item) {
			FRE_E("fre_db_get_mlearn_stat_rate: get item failed! app_idx=%d, idr_id=0x%x\n",
			      app, id);
			goto err;
		}
		if (!item[b]) {
			FRE_E("fre_db_get_mlearn_stat_rate: zero failed! app_idx=%d, idr_id=0x%x, curr_idx=%d\n",
			      app, id, b);
			goto err;
		}
		if (k < 2)
			rate_a[k] = item[b];
		else
			rate_b[k - 2] = item[b];
	}
	fre_gcb_put();
	return 0;
err:
	fre_gcb_put();
	return -1;
}

/*
 * Updates the likelihoods of a pattern; returns 1 if the pattern is (or, for
 * single thread patterns, may still become) useful, 0 if not, <0 on error.
 */
static int fre_db_update_mlearn_pattern_rate(u32 app, u32 id, u64 total, u64 *q, u64 scale)
{
	struct fre_pattern *p;
	u64 cnt, tout, rate_in, rate_tout, q0;
	bool single;

	if (!fre_gcb_ready())
		return -1;
	fre_gcb_get();

	if (!FRE_ID_IS_PATTERN(id, app)) {
		FRE_E("fre_db_update_mlearn_pattern_rate: get item failed! app_idx=%d, idr_id=0x%x\n", app, id);
		goto err;
	}
	p = fre_idr_get(id);
	if (!p) {
		FRE_E("fre_db_update_mlearn_pattern_rate: get item failed! app_idx=%d, idr_id=0x%x\n", app, id);
		goto err;
	}
	if (p->app != app) {
		FRE_E("fre_db_update_mlearn_pattern_rate: pattern matching failed! request app_idx=%d, curr app_idx=%d\n",
		      app, p->app);
		goto err;
	}

	cnt = p->cnt;
	tout = p->tout;
	q0 = q[0];
	single = !(id & 0xffff00);

	p->r_cnt = fre_ratio(cnt, total, scale);
	rate_in = 0;
	if (total - q0 == 0) {
		p->r_in = 1;
		rate_in = 1;
	} else {
		u64 num = (cnt - tout) * scale;

		p->r_in = div64_u64(num, total - q0);
		rate_in = p->r_in;
		if (num < total - q0) {
			rate_in = 0;
			p->r_in = 1;
		}
	}
	rate_tout = fre_ratio(tout, q0, scale);
	p->r_tout = rate_tout;

	if (!cnt) {
		p->r_tout = 1;
		p->valid = 0;
		p->cnt = 0;
		goto done;
	}

	p->r_p = div64_u64(tout * scale, cnt);
	if (!rate_tout) {
		rate_tout = 1;
		p->r_tout = 1;
	}

	if (cnt <= 10 || rate_tout <= rate_in) {
		p->valid = 0;
		if (cnt < 4) {
			p->cnt = 0;
			goto done;
		}
	} else {
		p->valid = 1;
		fre_gcb_put();
		/* decay */
		p->cnt = cnt - 3;
		p->tout = tout > 2 ? tout - 3 : 0;
		return 1;
	}
	p->cnt = cnt - 3;
	p->tout = tout > 2 ? tout - 3 : 0;
done:
	fre_gcb_put();
	return single ? 1 : 0;
err:
	fre_gcb_put();
	return -1;
}

static u32 fre_db_pattern_next(u32 app, u32 id)
{
	struct fre_pattern *p;

	if (!FRE_ID_IS_PATTERN(id, app)) {
		FRE_W("fre_db_get_pattern_next_id:id check failed! app_idx=%d, idr_id=0x%x\n", app, id);
		return 0;
	}
	p = fre_idr_get(id);
	return p ? p->next : 0;
}

static int fre_db_update_mlearn_pattern(u32 app, u64 total, u64 *q)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	unsigned long flags;
	u32 head[3];
	u64 scale;
	int k;

	if (!cb || !fre_gcb_ready())
		return -1;
	fre_gcb_get();

	spin_lock_irqsave(&cb->lock, flags);
	memcpy(head, cb->pat_head, sizeof(head));
	scale = cb->scale ? cb->scale : 1;
	spin_unlock_irqrestore(&cb->lock, flags);

	for (k = 0; k < 3; k++) {
		u32 id = head[k];
		u32 valid = 0;
		int iter = 1;

		while (id) {
			u32 next;

			if (fre_db_update_mlearn_pattern_rate(app, id, total, q, scale) == 1)
				valid++;
			next = fre_db_pattern_next(app, id);
			id = (valid < 0xff && iter < 20001) ? next : 0;
			iter++;
		}
		spin_lock_irqsave(&cb->lock, flags);
		cb->wl_len[k] = valid;
		spin_unlock_irqrestore(&cb->lock, flags);
	}
	fre_gcb_put();
	return 0;
}

static int cmp_wl_sort(const void *a, const void *b)
{
	const struct fre_wl_sort *x = a, *y = b;

	return (x->key & x->mask) - (y->key & y->mask);
}

static void fre_wl_free(struct fre_app_cb *cb)
{
	int i;

	kfree(cb->wl_tab);
	cb->wl_tab = NULL;
	for (i = 0; i < 3; i++) {
		kfree(cb->wl_item[i]);
		cb->wl_item[i] = NULL;
	}
	for (i = 0; i < 5; i++) {
		kfree(cb->wl_sort[i]);
		cb->wl_sort[i] = NULL;
	}
}

/*
 * Builds the whitelist: the patterns flagged valid, as items, as five sorted
 * index arrays (pairs by 1st/2nd thread, triples by 1st/2nd/3rd thread) and
 * the per heavy thread table of [start, end] ranges into them.
 */
static int fre_db_update_mlearn_pattern_wlist(u32 app)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	struct fre_wl_sort *sorted[5] = { };
	struct fre_wl_item *item[3] = { };
	u32 head[3], len[3];
	unsigned long flags;
	u8 *tab = NULL;
	int ret = -1;
	u32 k, i, n, key;
	static const u32 mask_tab[5] = { 0xff, 0xff00, 0xff, 0xff00, 0xff0000 };
	static const int src[5] = { 1, 1, 2, 2, 2 };
	static const int shift[5] = { 0, 8, 0, 8, 16 };

	if (!cb || cb->status != FRE_ST_MLEARN || !fre_gcb_ready())
		return -1;

	fre_appcb_get(cb);
	fre_gcb_get();

	spin_lock_irqsave(&cb->lock, flags);
	memcpy(len, cb->wl_len, sizeof(len));
	memcpy(head, cb->pat_head, sizeof(head));
	spin_unlock_irqrestore(&cb->lock, flags);

	tab = fre_zalloc((len[0] + 1) * 10);
	item[0] = fre_zalloc(sizeof(struct fre_wl_item));
	item[1] = fre_zalloc((len[1] + 1) * sizeof(struct fre_wl_item));
	item[2] = fre_zalloc((len[2] + 1) * sizeof(struct fre_wl_item));
	if (!tab || !item[0] || !item[1] || !item[2]) {
		FRE_W("fre_db_alloc_mem: failed size=%lu!!!\n", (unsigned long)(len[0] + 1) * 10);
		goto out;
	}
	for (k = 0; k < 5; k++) {
		n = len[src[k]] + 1;
		sorted[k] = fre_zalloc(n * sizeof(struct fre_wl_sort));
		if (!sorted[k]) {
			FRE_W("fre_db_alloc_mem: failed size=%lu!!!\n",
			      (unsigned long)n * sizeof(struct fre_wl_sort));
			goto out;
		}
	}

	/* collect the valid patterns of the pair and triple chains (entry 0 is a dummy) */
	for (k = 1; k < 3; k++) {
		u32 id = head[k];
		u32 cnt = 0;

		while (id && cnt < len[k]) {
			struct fre_pattern *p;

			if (!FRE_ID_IS_PATTERN(id, app))
				goto out;
			p = fre_idr_get(id);
			if (!p || p->app != app)
				goto out;
			if (p->valid == 1) {
				cnt++;
				item[k][cnt].id = p->id;
				item[k][cnt].r_in = p->r_in;
				item[k][cnt].r_tout = p->r_tout;
			}
			id = p->next;
		}
	}

	/* sorted index arrays */
	for (k = 0; k < 5; k++) {
		struct fre_wl_item *it = item[src[k]];

		n = len[src[k]] + 1;
		for (i = 0; i < n; i++) {
			sorted[k][i].key = it[i].id;
			sorted[k][i].mask = mask_tab[k];
			sorted[k][i].idx = i;
		}
		sort(sorted[k], n, sizeof(struct fre_wl_sort), cmp_wl_sort, NULL);

		/* [start, end] of every thread idx; byte (2 * (k - ...)) of tab row */
		{
			int col = (k < 2) ? k * 2 : 4 + (k - 2) * 2;
			u32 prev = 0;

			for (i = 0; i < n; i++) {
				key = (sorted[k][i].key >> shift[k]) & 0xff;
				if (key != prev && key <= len[0]) {
					tab[key * 10 + col] = i;
					tab[prev * 10 + col + 1] = i ? i - 1 : 0;
					prev = key;
				}
			}
			tab[prev * 10 + col + 1] = n - 1;
		}
	}

	spin_lock_irqsave(&cb->lock, flags);
	{
		void *old_tab = cb->wl_tab;
		struct fre_wl_item *old_item[3];
		struct fre_wl_sort *old_sort[5];

		memcpy(old_item, cb->wl_item, sizeof(old_item));
		memcpy(old_sort, cb->wl_sort, sizeof(old_sort));
		cb->wl_tab = tab;
		memcpy(cb->wl_item, item, sizeof(item));
		memcpy(cb->wl_sort, sorted, sizeof(sorted));
		spin_unlock_irqrestore(&cb->lock, flags);

		/* the previous model may still be read by the predictor: wait for it */
		synchronize_rcu();
		kfree(old_tab);
		for (k = 0; k < 3; k++)
			kfree(old_item[k]);
		for (k = 0; k < 5; k++)
			kfree(old_sort[k]);
	}
	tab = NULL;
	memset(item, 0, sizeof(item));
	memset(sorted, 0, sizeof(sorted));
	ret = 0;
out:
	kfree(tab);
	for (k = 0; k < 3; k++)
		kfree(item[k]);
	for (k = 0; k < 5; k++)
		kfree(sorted[k]);
	fre_gcb_put();
	fre_appcb_put(cb);
	return ret;
}

void fre_db_update_mlearn(u32 app)
{
	struct fre_app_cb *cb = fre_get_app_cb(app);
	u64 q[2], total, scale;
	unsigned long flags;
	int ret;

	if (fre_db_update_mlearn_prepare(app) < 0)
		return;

	ret = fre_db_update_mlearn_q2qinfo(app);
	if (ret >= 0 && cb) {
		u32 t;

		spin_lock_irqsave(&cb->lock, flags);
		q[0] = cb->q2q_sum[1] + 1;
		q[1] = cb->q2q_sum[2] + 1;
		total = cb->q2q_sum[0] + 2;
		scale = total ? div64_u64(U64_MAX, total) : 0;
		cb->scale = scale;
		spin_unlock_irqrestore(&cb->lock, flags);

		if (!scale)
			scale = 1;
		ret = 0;
		for (t = 0; t < FRE_STAT_TYPES && !ret; t++)
			ret = fre_db_update_mlearn_stat_rate(app, t, total, q, scale);

		spin_lock_irqsave(&cb->lock, flags);
		cb->ml_state = ret ? FRE_ST_ERR : FRE_ST_READY;
		spin_unlock_irqrestore(&cb->lock, flags);

		if (!ret)
			ret = fre_db_update_mlearn_pattern(app, total, q);
		if (ret >= 0)
			ret = fre_db_update_mlearn_pattern_wlist(app);
	}
	fre_db_update_mlearn_post(app, ret);
}

void fre_db_mlearn_work(struct kthread_work *work)
{
	if (fre_gcb_ready()) {
		unsigned long flags;
		u32 pending, idx;

		mutex_lock(&fre_gcb.mlearn_lock);
		fre_gcb_get();
		spin_lock_irqsave(&fre_gcb.lock, flags);
		pending = fre_gcb.mlearn_flag;
		fre_gcb.mlearn_flag = 0;
		spin_unlock_irqrestore(&fre_gcb.lock, flags);

		for (idx = 1; idx <= FRE_APP_MAX && pending; idx++) {
			if (pending & BIT(idx)) {
				fre_db_update_mlearn(idx);
				pending &= ~BIT(idx);
			}
		}
		fre_gcb_put();
		mutex_unlock(&fre_gcb.mlearn_lock);
	}
	fre_gcb.mlearn_busy = false;
}

/* ---- reclaim ---- */

static void fre_db_free_patterns(u32 app, u32 id)
{
	while (id) {
		u32 next = 0;

		if (FRE_ID_IS_PATTERN(id, app)) {
			struct fre_pattern *p = fre_idr_get(id);

			if (p)
				next = p->next;
		} else {
			FRE_W("fre_db_get_pattern_next_id:id check failed! app_idx=%d, idr_id=0x%x\n",
			      app, id);
		}
		fre_db_unregister_pattern_idx(app, id);
		id = next;
	}
}

static void fre_db_do_reclaim(struct fre_app_cb *cb)
{
	unsigned long flags;
	int app = cb->idx;
	u32 head[3];
	int t, k;

	fre_thm_reclaim_node(cb);

	spin_lock_irqsave(&cb->lock, flags);
	fre_appcb_clear_thr_info(cb);
	fre_wl_free(cb);
	memset(cb->wl_len, 0, sizeof(cb->wl_len));
	cb->rate_in = 0;
	cb->rate_in1 = 0;
	cb->rate_tout = 0;
	cb->rate_tout1 = 0;
	cb->wl_status = FRE_ST_FREE;
	spin_unlock_irqrestore(&cb->lock, flags);

	if (app && app < FRE_APP_NUM) {
		for (t = 0; t < FRE_STAT_TYPES; t++)
			for (k = 0; k < fre_stat_tab[t].nids; k++) {
				u32 id = FRE_ID_APP(app) | FRE_ID_STAT | (fre_stat_tab[t].base + k);

				if (fre_idr_get(id))
					fre_db_unregister_stat_idx(app, id);
			}
		spin_lock_irqsave(&cb->lock, flags);
		cb->ml_state = FRE_ST_FREE;
		spin_unlock_irqrestore(&cb->lock, flags);
	}

	if (app && app < FRE_APP_NUM) {
		spin_lock_irqsave(&cb->lock, flags);
		memcpy(head, cb->pat_head, sizeof(head));
		memset(cb->pat_head, 0, sizeof(cb->pat_head));
		spin_unlock_irqrestore(&cb->lock, flags);
		for (k = 0; k < 3; k++)
			fre_db_free_patterns(app, head[k]);
	}

	memset(&cb->thm_cur, 0, sizeof(cb->thm_cur));
	memset(&cb->thm_last, 0, sizeof(cb->thm_last));
	cb->idx = 0;
	cb->main_pid = 0;

	spin_lock_irqsave(&cb->lock, flags);
	cb->thr_idx_cnt = 0;
	cb->thr_idx_max = FRE_THR_IDX_MAX;
	cb->last_ts = 0;
	cb->q2q_sum[0] = cb->q2q_sum[1] = cb->q2q_sum[2] = 0;
	cb->sample_cnt = cb->tout_cnt = cb->boost_cnt = cb->boost_tout_cnt = 0;
	cb->first_ts = cb->win_cnt = cb->scale = 0;
	cb->ml_cycle = 0;
	cb->ml_state = FRE_ST_FREE;
	cb->reclaim_status = 0;
	spin_unlock_irqrestore(&cb->lock, flags);

	atomic_set(&cb->ref, 0);
	cb->status = FRE_ST_FREE;
	cb->reclaim_status = 0;
}

void fre_db_reclaim_work(struct kthread_work *work)
{
	if (fre_gcb_ready()) {
		u32 again;
		int i;

		fre_gcb_get();
		mutex_lock(&fre_gcb.reclaim_lock);
		do {
			msleep(4);
			again = 0;
			for (i = 1; i <= FRE_APP_MAX; i++) {
				struct fre_app_cb *cb = &fre_app_cb[i];

				if (cb->status == FRE_ST_ERR) {
					if (atomic_read(&cb->ref) == 0) {
						cb->status = FRE_ST_RECLAIM;
						cb->reclaim_status = 1;
						fre_db_do_reclaim(cb);
						continue;
					}
					cb->reclaim_status = 2;
					if (fre_gcb_ready()) {
						fre_gcb_get();
						fre_gcb.app_tgid[i] = 0;
						fre_gcb_put();
					}
					cb->status = FRE_ST_ERR;
					FRE_W("fre_db_do_reclaim: failed! try again:app_idx=%d \n", i);
				} else {
					if (cb->reclaim_status != 3)
						continue;
					if (atomic_read(&cb->ref) == 0) {
						cb->reclaim_status = 2;
						if (fre_gcb_ready()) {
							fre_gcb_get();
							fre_gcb.app_tgid[i] = 0;
							fre_gcb_put();
						}
						cb->status = FRE_ST_ERR;
					}
				}
				again |= BIT(i);
			}
		} while (again);
		mutex_unlock(&fre_gcb.reclaim_lock);
		fre_gcb_put();
	}
	fre_gcb.reclaim_busy = false;
}

/* ---- init / exit ---- */

static int fre_db_gcb_init(void)
{
	int i, ret;

	memset(&fre_gcb, 0, sizeof(fre_gcb));
	fre_gcb.status = FRE_ST_FREE;
	spin_lock_init(&fre_gcb.lock);
	mutex_init(&fre_gcb.idr_mlock);
	idr_init(&fre_gcb.idr);
	for (i = 0; i < FRE_APP_NUM; i++)
		fre_gcb.app_tgid[i] = 0;
	fre_gcb.status = FRE_ST_CREATING;

	ret = fre_work_create(&fre_gcb.predict_task, "fre_pwork:0", &fre_gcb.predict_worker,
			      &fre_gcb.predict_work, fre_runtime_predict_work, 0x34);
	if (ret >= 0)
		ret = fre_irq_work_create(&fre_gcb.predict_irq, fre_runtime_predict_irq_work);
	if (ret < 0) {
		FRE_E("fre_db_appcb_init: fre_runtime_predict_kthread_create failed!!!\n");
		fre_work_stop(fre_gcb.predict_task, &fre_gcb.predict_worker);
		fre_gcb.status = FRE_ST_ERR;
		return -1;
	}
	mutex_init(&fre_gcb.predict_lock);
	wake_up_process(fre_gcb.predict_task);

	ret = fre_work_create(&fre_gcb.reclaim_task, "fre_rwork:0", &fre_gcb.reclaim_worker,
			      &fre_gcb.reclaim_work, fre_db_reclaim_work, 0);
	if (ret < 0) {
		FRE_E("fre_db_appcb_init: fre_db_reclaim_kthread_create failed!!!\n");
		fre_work_stop(fre_gcb.reclaim_task, &fre_gcb.reclaim_worker);
		fre_work_stop(fre_gcb.predict_task, &fre_gcb.predict_worker);
		fre_gcb.status = FRE_ST_ERR;
		return -1;
	}
	mutex_init(&fre_gcb.reclaim_lock);
	wake_up_process(fre_gcb.reclaim_task);

	ret = fre_work_create(&fre_gcb.mlearn_task, "fre_mwork:0", &fre_gcb.mlearn_worker,
			      &fre_gcb.mlearn_work, fre_db_mlearn_work, 0);
	if (ret < 0) {
		FRE_E("fre_db_appcb_init: fre_db_mlearn_kthread_create failed!!!\n");
		fre_work_stop(fre_gcb.mlearn_task, &fre_gcb.mlearn_worker);
		fre_work_stop(fre_gcb.reclaim_task, &fre_gcb.reclaim_worker);
		fre_work_stop(fre_gcb.predict_task, &fre_gcb.predict_worker);
		fre_gcb.status = FRE_ST_ERR;
		return -1;
	}
	mutex_init(&fre_gcb.mlearn_lock);
	wake_up_process(fre_gcb.mlearn_task);

	fre_gcb.status = FRE_ST_READY;
	return 0;
}

int fre_db_init(void)
{
	int i;

	g_fre_ml_stat_rate_mask = 0x1f;
	g_fre_ml_test_mask = 0;
	g_fre_ml_tout_percent = 0x5a;

	if (fre_db_gcb_init()) {
		FRE_E("fre_db_init: init failed!!!\n");
		return -1;
	}

	memset(fre_app_cb, 0, sizeof(fre_app_cb));
	for (i = 1; i <= FRE_APP_MAX; i++)
		fre_appcb_init(&fre_app_cb[i], i);
	return 0;
}

void fre_db_exit(void)
{
	int i;

	for (i = 1; i <= FRE_APP_MAX; i++) {
		if (fre_gcb_ready())
			fre_gcb.app_tgid[i] = 0;
		fre_app_cb[i].status = FRE_ST_ERR;
	}

	if (fre_gcb_ready()) {
		irq_work_sync(&fre_gcb.predict_irq);
		fre_work_stop(fre_gcb.predict_task, &fre_gcb.predict_worker);
		fre_work_stop(fre_gcb.reclaim_task, &fre_gcb.reclaim_worker);
		fre_work_stop(fre_gcb.mlearn_task, &fre_gcb.mlearn_worker);
	}

	for (i = 1; i <= FRE_APP_MAX; i++)
		fre_wl_free(&fre_app_cb[i]);
	{
		unsigned int id = 0;
		void *p;

		mutex_lock(&fre_gcb.idr_mlock);
		for (p = idr_get_next(&fre_gcb.idr, &id); p; p = idr_get_next(&fre_gcb.idr, &id), id++)
			kfree(p);
		idr_destroy(&fre_gcb.idr);
		mutex_unlock(&fre_gcb.idr_mlock);
	}
	fre_gcb.status = FRE_ST_FREE;
}
