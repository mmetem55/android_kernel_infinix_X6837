// SPDX-License-Identifier: GPL-2.0
/*
 * FRE thermal part: collects per app frame statistics, follows the pcb/cpu
 * temperature trend over three sliding windows and derives a target fps
 * ceiling for the heaviest app (g_fre_thm_max_pid / g_fre_thm_max_tfps).
 */
#include <linux/delay.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/slab.h>
#include "tran_fre.h"

int g_fre_thm_th_temp[2];
int g_fre_thm_target_temp;
int g_fre_thm_target_temp_th;
int g_fre_thm_tfps_limt_min;
int g_fre_thm_tfps_limt_max;
int g_fre_thm_tfps_limt_percent[2];
int g_fre_thm_tfps_limt_hard[2];

/* [control level][trend]: how fast the ceiling moves (fps * 10) */
static const int g_thm_fps_up_step[6][3] = {
	{ 30, 30, 30 }, { 30, 30, 30 }, { 30, 20, 20 },
	{ 20, 10, 10 }, { 10, 10, 10 }, { 10, 10, 10 },
};
static const int g_thm_fps_down_step[6][3] = {
	{ 30, 30, 30 }, { 30, 30, 30 }, { 10, 10, 10 },
	{ 10, 20, 20 }, { 20, 20, 20 }, { 20, 30, 30 },
};

static void fre_thm_info_reset(struct fre_thm_info *info, u32 app)
{
	int i;

	memset(info, 0, sizeof(*info));
	info->magic = fre_runtime_get_magic_app_idx(app);
	info->win[0] = 5;
	info->win[1] = 10;
	info->win[2] = 20;
	for (i = 0; i < 3; i++)
		info->idx[i] = -1;
}

static void fre_thm_acc_reset(struct fre_app_cb *cb)
{
	memset(&cb->thm_cur, 0, sizeof(cb->thm_cur));
	memset(&cb->thm_last, 0, sizeof(cb->thm_last));
}

/* ---- per app thermal node ---- */

void fre_thm_node_init(struct fre_app_cb *cb)
{
	if (!cb) {
		FRE_E("fre_thm_node_init: get appcb failed, app_cb NULL err\n");
		return;
	}

	fre_appcb_get(cb);
	if (cb->status == FRE_ST_FREE) {
		fre_thm_acc_reset(cb);
		cb->thm_status = FRE_ST_FREE;
	}
	fre_appcb_put(cb);
}

int fre_thm_register_node(struct fre_app_cb *cb)
{
	u32 st;

	if (cb->status != FRE_ST_CREATING)
		return -1;

	spin_lock(&cb->thm_lock);
	st = cb->thm_status;
	if (st == FRE_ST_FREE) {
		fre_thm_acc_reset(cb);
		cb->thm_status = FRE_ST_READY;
		spin_unlock(&cb->thm_lock);
		return 0;
	}
	spin_unlock(&cb->thm_lock);
	FRE_E("fre_thm_register_app_idx:tgid=%d, init thm_node failed, as status err=%x\n",
	      cb->main_pid, st);
	return -1;
}

int fre_thm_unregister_node(struct fre_app_cb *cb)
{
	if (cb->status != FRE_ST_ERR)
		return -1;
	spin_lock(&cb->thm_lock);
	cb->thm_status = FRE_ST_ERR;
	spin_unlock(&cb->thm_lock);
	return 0;
}

int fre_thm_reclaim_node(struct fre_app_cb *cb)
{
	if (cb->status != FRE_ST_RECLAIM)
		return -1;

	spin_lock(&cb->thm_lock);
	if (cb->thm_status == FRE_ST_ERR) {
		fre_thm_acc_reset(cb);
		cb->thm_status = FRE_ST_FREE;
	}
	spin_unlock(&cb->thm_lock);
	return fre_gcb_ready() ? 0 : -1;
}

/* called per frame: adds the frame to the accumulators of the current period */
int fre_thm_update_node(struct fre_app_cb *cb, struct render_info *thr)
{
	struct fre_render_data *fre;
	s64 cpu_gpu;
	int tfps;

	if (!cb || !thr)
		return -1;
	if (cb->status != FRE_ST_READY)
		return -1;

	fre = fre_render_data(thr);
	tfps = fre->target_fps > 0 ? fre->target_fps : g_fre_thm_tfps_limt_max;
	cpu_gpu = max(fre->cpu_time, fre->gpu_time);

	spin_lock(&cb->thm_lock);
	if (cb->thm_status == FRE_ST_READY) {
		cb->thm_cur.cnt++;
		cb->thm_cur.sum_tfps += tfps;
		cb->thm_cur.sum_a += fre->stat_sum;
		cb->thm_cur.sum_c += div_u64(fre_render_q2q(thr), 1000);
		cb->thm_cur.sum_e += fre->stat_4;
		cb->thm_cur.sum_b += div_s64(cpu_gpu, 1000);
		cb->thm_cur.sum_d += fre->stat_5;
	}
	spin_unlock(&cb->thm_lock);
	return 0;
}

/* makes sure the governor state belongs to the app that currently owns the slot */
static int fre_thm_update_node_cycle(struct fre_app_cb *cb)
{
	u32 idx = cb->idx;
	struct fre_thm_info *info;
	u32 magic;

	if (idx > FRE_APP_MAX)
		return -1;
	info = fre_gcb.thm_info[idx];
	if (!info || fre_gcb.thm_status != FRE_ST_READY)
		return -1;

	magic = fre_runtime_get_magic_app_idx(idx);
	if (info->magic == magic)
		return magic != 0;

	if (idx - 1 < FRE_APP_MAX)
		fre_thm_info_reset(info, idx);

	spin_lock(&cb->thm_lock);
	if (cb->thm_status == FRE_ST_READY) {
		fre_thm_acc_reset(cb);
		cb->thm_cur.cpu_temp = g_fre_thm_cpu_temp;
		cb->thm_cur.pcb_temp = g_fre_thm_pcb_temp;
		cb->thm_last.cpu_temp = g_fre_thm_cpu_temp;
		cb->thm_last.pcb_temp = g_fre_thm_pcb_temp;
	}
	spin_unlock(&cb->thm_lock);
	return 0;
}

/* ---- governor ---- */

static inline int fre_cap_idx(int v)
{
	return v + 1 < FRE_THM_WIN ? v + 1 : v + 1 - FRE_THM_WIN;
}

static void fre_thm_windows_reset(struct fre_thm_info *info)
{
	int w;

	for (w = 0; w < 3; w++) {
		info->s_load[w] = info->s_pcb[w] = info->s_cpu[w] = 0;
		info->s_aux[w] = info->s_diff[w] = 0;
		info->cnt[w] = 0;
		info->idx[w] = -1;
		info->idx_prev[w] = 0;
	}
}

/* one governor period of one app; the thermal node values are already rotated */
static void fre_thm_govern(struct fre_app_cb *cb, struct fre_thm_info *info,
			   const struct fre_thm_acc *cur, const struct fre_thm_acc *last)
{
	int ctl_cfg = g_fre_thm_ctl;
	int level = clamp(ctl_cfg, 0, 5);
	s64 interval = g_fre_thm_timer_interval;
	u32 cnt = cur->cnt, lcnt = last->cnt;
	u64 aa, avg_c, avg_b;
	s64 tfps10;
	bool noctl = false;
	int cpu_delta, trend = -1;
	int t_a, t_b, load, w, p0, q, r;
	int i_avg_d, i_avg_e;
	int tgt_lo = g_fre_thm_tfps_limt_min * 10, tgt_hi = g_fre_thm_tfps_limt_max * 10;
	u64 aux_a, aux_b;
	int base = 0, step = 0;
	s64 cand;

	if (cnt < 2)
		cnt = 1;
	if (lcnt < 2)
		lcnt = 1;

	if (cur->sum_a < 1000) {
		noctl = true;
	} else {
		s64 dt = fre_get_time(0) - info->last_ts;

		tfps10 = div_s64(cur->sum_tfps, cnt) * 10;
		if (tfps10 < tgt_lo ||
		    (s64)cnt <= div_s64(interval, 1000000) * (g_fre_thm_tfps_limt_min - 3) ||
		    dt > interval * 3000 / 2 || dt < interval * 2000 / 3)
			noctl = true;
	}

	if (noctl) {
		tfps10 = div_s64(last->sum_tfps, lcnt) * 10;
		aa = div64_u64(last->sum_a, lcnt);
		avg_c = div64_u64(last->sum_c, lcnt);
		avg_b = div64_u64(last->sum_b, lcnt);
	} else {
		aa = div64_u64(cur->sum_a, cnt);
		avg_c = div64_u64(cur->sum_c, cnt);
		avg_b = div64_u64(cur->sum_b, cnt);
	}

	t_a = (avg_c >> 2) < 0x401 ? 0x29 : (avg_c < 0xc3b4 ? (avg_c >> 2) / 25 : 500);
	t_b = (avg_b >> 2) < 0x401 ? 0x29 : (avg_b < 0xc3b4 ? (avg_b >> 2) / 25 : 500);
	if (level < 1 || g_tran_pnp_forecast_resuce_en < 1)
		noctl = true;

	cpu_delta = info->cpu_temp - cur->cpu_temp;

	/* only the heaviest app is throttled */
	if (g_fre_thm_max_pid != cb->main_pid) {
		if (g_fre_thm_max_aa < (long)aa) {
			g_fre_thm_max_tfps = 0;
			g_fre_thm_max_pid = cb->main_pid;
			g_fre_thm_max_aa = aa;
		} else {
			noctl = true;
		}
	} else {
		g_fre_thm_max_aa = aa;
	}

	load = t_a ? div_u64(aa, t_a) : 0;
	if (load > 99)
		load = 100;
	if (load < 11)
		load = 10;
	i_avg_d = div_s64(cur->sum_d, cnt);
	i_avg_e = div_s64(cur->sum_e, cnt);
	aux_a = t_b ? 100000 / t_b : 0;
	aux_b = t_a ? 100000 / t_a : 0;

	/* feed the three windows */
	for (w = 0; w < 3; w++) {
		int n = fre_cap_idx(info->idx[w]);
		int cnt0 = info->cnt[w];
		int o = 0, cn;

		if (w == 0) {
			info->h_load[n] = load;
			info->h_pcb[n] = info->pcb_temp;
			info->h_cpu[n] = info->cpu_temp;
			info->h_aux[n] = aux_b;
		}
		info->s_load[w] += info->h_load[n];
		info->s_pcb[w] += info->h_pcb[n];
		info->s_cpu[w] += info->h_cpu[n];
		info->s_aux[w] += info->h_aux[n];

		if (cnt0 < info->win[w]) {
			cn = ++info->cnt[w];
		} else {
			o = n - info->win[w];
			if (o < 0)
				o += FRE_THM_WIN;
			info->s_load[w] -= info->h_load[o];
			info->s_pcb[w] -= info->h_pcb[o];
			info->s_cpu[w] -= info->h_cpu[o];
			info->s_aux[w] -= info->h_aux[o];
			cn = cnt0;
		}
		info->a_load[w][n] = cn ? (info->s_load[w] * 100 / cn) / 100 : 0;
		info->a_pcb[w][n] = cn ? info->s_pcb[w] / info->cnt[w] : 0;
		info->a_cpu[w][n] = cn ? info->s_cpu[w] / info->cnt[w] : 0;
		info->a_aux[w][n] = cn ? info->s_aux[w] / info->cnt[w] : 0;
		info->a_diff[w][n] = info->a_pcb[w][n] - info->a_pcb[w][info->idx_prev[w]];
		info->s_diff[w] += info->a_diff[w][n];
		if (info->win[w] <= cnt0)
			info->s_diff[w] -= info->a_diff[w][o];
		info->idx[w] = n;
		info->idx_prev[w] = n;
	}

	p0 = info->idx[0];
	q = info->idx[1];
	r = info->idx[2];
	if (p0 != -1 && q != -1 && r != -1 && info->cnt[1] >= info->win[1]) {
		int d_pcb = info->a_pcb[0][p0] - info->a_pcb[2][r];

		if (info->s_diff[1] < 101 || d_pcb < 51)
			trend = (info->s_diff[1] > -201 || d_pcb > -51) ? 1 : 0;
		else
			trend = 2;

		if (!noctl) {
			int ld = info->a_load[0][p0];
			int d_cpu = info->a_cpu[0][p0] - info->a_cpu[1][q];

			if (trend == 0) {
				if (cpu_delta < -200 && d_cpu < -500) {
					ld = min(ld, 0x4f);
					if (!info->learn_k || info->learn_k < ld)
						info->learn_k = ld;
				}
			} else if (trend == 1) {
				if (cpu_delta < 201 || d_cpu < 0x385) {
					if (cpu_delta < -200 && d_cpu < -600) {
						ld = min(ld, 0x4f);
						if (!info->learn_m || ld > info->learn_m)
							info->learn_m = ld;
					}
				} else {
					if (ld < 0x29)
						ld = 0x28;
					if (!info->learn_l || ld < info->learn_l)
						info->learn_l = ld;
				}
			} else if (trend == 2 && cpu_delta > 200 && d_cpu > 700) {
				if (ld < 0x29)
					ld = 0x28;
				if (!info->learn_m1 || ld < info->learn_m1)
					info->learn_m1 = ld;
			}
		}
	}

	/* control level from the averaged pcb temperature */
	{
		int pcb_avg = p0 == -1 ? 0 : info->a_pcb[0][p0];
		int ld_avg = p0 == -1 ? 0 : info->a_load[0][p0];
		int cpu_avg = p0 == -1 ? 0 : info->a_cpu[0][p0];
		int prev_ctl = ctl_cfg;
		int m1 = info->learn_m1, m = info->learn_m, l = info->learn_l;
		int lvl = level;
		s64 lcand, lclamp, fps10, lo, up_step, down_step;
		int t = trend < 0 ? 1 : trend;
		int L, mx;
		s64 soft, hard, ceil10, aux_avg;
		int hold = 0;

		if (pcb_avg < g_fre_thm_th_temp[1]) {
			if (lvl >= 2) {
				lvl = 1;
				step = base = 0;
				g_fre_thm_ctl = 1;
			}
			hold = lvl >= 2;
		} else if (g_fre_thm_target_temp - pcb_avg > g_fre_thm_target_temp_th) {
			if (prev_ctl >= 1 && lvl != 2) {
				g_fre_thm_ctl = 2;
				lvl = 2;
				hold = 0;
				goto lvl2;
			}
			hold = 1;
		} else if (g_fre_thm_target_temp - pcb_avg < 1) {
			if (prev_ctl >= 1 && lvl != 4) {
				g_fre_thm_ctl = 4;
				lvl = 4;
				goto lvl4;
			}
			hold = 1;
		} else {
			if (prev_ctl >= 1 && lvl != 3) {
				g_fre_thm_ctl = 3;
				lvl = 3;
				goto lvl3;
			}
			hold = 1;
		}

		if (hold) {
			if (lvl == 4)
				goto lvl4;
			if (lvl == 3)
				goto lvl3;
			if (lvl == 2)
				goto lvl2;
			base = step = 0;
		}
		goto compute;

lvl2:
		base = m1 ? m1 : 0x4f;
		if (trend != 2)
			base = 0;
		step = (base >> 1) - base;
		step = clamp(step, -8, 8);
		goto compute;

lvl4:
		if (trend == 0) {
			mx = max(m, l);
			base = mx ? mx : 0x4b;
		} else if (trend == 1) {
			mx = max(m1, l);
			base = mx ? mx : 0x46;
		} else if (trend == 2) {
			mx = min(m1, l);
			mx = mx ? mx : m1;
			base = mx ? mx : 0x41;
		} else {
			base = 0;
		}
		step = (base >> 1) - base;
		step = clamp(step, -3, 3);
		goto compute;

lvl3:
		if (trend == 1)
			base = (!m && !l) ? 0x4f : max(m, l);
		else if (trend == 2)
			base = m1 ? m1 : 0x46;
		else
			base = 0;
		step = (base >> 1) - base;
		step = clamp(step, -5, 5);

compute:
		if (ld_avg <= base)
			step = 0;
		base += step;

		if (!base)
			lcand = tgt_hi ? 100000 / tgt_hi : 0;
		else
			lcand = base ? div_s64(aa, base) : 0;
		lo = tgt_lo ? 100000 / tgt_lo : 0;
		lclamp = lcand;
		if (lcand <= lo) {
			lclamp = tgt_hi ? 100000 / tgt_hi : 0;
			if (lclamp <= lcand)
				lclamp = lcand;
		} else {
			lclamp = lo;
		}

		aux_avg = p0 == -1 ? 0 : info->a_aux[0][p0];
		mx = max_t(s64, max(aux_b, aux_a), tfps10);
		mx = max_t(s64, aux_avg, mx);
		mx = min(mx, tgt_hi);
		ceil10 = max(tgt_lo, mx);
		fps10 = lclamp ? 100000 / lclamp : 0;

		L = clamp(lvl, 0, 5);
		up_step = g_thm_fps_up_step[L][t];
		down_step = g_thm_fps_down_step[L][t];

		if (!base) {
			if (lvl < 2) {
				cand = tgt_hi;
				info->ceil = 0;
			} else if (info->ceil) {
				cand = min_t(s64, info->ceil + up_step, ceil10 + 30);
				info->ceil = cand;
			} else {
				cand = 60;
			}
		} else {
			s64 c = info->ceil;

			if (!c) {
				c = min_t(s64, tgt_hi, ceil10 + 30);
				info->ceil = c;
			}
			if (noctl) {
				cand = c + 10;
			} else {
				soft = div_s64(aux_avg * g_fre_thm_tfps_limt_percent[1], 100) +
				       g_fre_thm_tfps_limt_hard[1] * (5 - lvl);
				if (soft < fps10 - aux_avg) {
					cand = aux_avg + soft;
				} else {
					hard = div_s64(aux_avg * g_fre_thm_tfps_limt_percent[0], 100) +
					       g_fre_thm_tfps_limt_hard[0] * (lvl - 1);
					cand = fps10;
					if (fps10 - aux_avg < -hard)
						cand = aux_avg - hard;
				}
				if (c + up_step < cand) {
					if (info->cpu_temp <= 60000 || info->cpu_temp - cpu_avg < 801) {
						cand = min_t(s64, c + up_step, ceil10 + 30);
						info->ceil = cand;
					} else {
						cand = c;
					}
				} else {
					s64 nd = c - down_step;

					if (cand < nd) {
						cand = max_t(s64, nd, tgt_lo);
						info->ceil = cand;
					} else {
						info->ceil = cand;
					}
				}
			}
		}
	}

	if (g_fre_thm_max_pid == cb->main_pid)
		g_fre_thm_max_tfps = (cand - cand % 10 + (cand % 10 < 3 ? 0 : 10)) / 10;
	(void)i_avg_d;
	(void)i_avg_e;
}

void fre_thm_work(struct kthread_work *work)
{
	if (fre_gcb_ready()) {
		int idx;

		fre_gcb_get();
		mutex_lock(&fre_gcb.thm_lock);
		g_fre_thm_pcb_temp = fre_thm_get_ap_temp();
		g_fre_thm_cpu_temp = fre_thm_get_cpu_temp();

		for (idx = 1; idx <= FRE_APP_MAX; idx++) {
			struct fre_app_cb *cb = &fre_app_cb[idx];
			struct fre_thm_acc cur = { }, last = { };
			struct fre_thm_info *info;

			if (cb->status != FRE_ST_READY)
				continue;
			fre_appcb_get(cb);

			if (cb->status == FRE_ST_READY && cb->idx - 1 < FRE_APP_MAX &&
			    fre_thm_update_node_cycle(cb) > 0) {
				spin_lock(&cb->thm_lock);
				if (cb->thm_status == FRE_ST_READY) {
					cur = cb->thm_cur;
					last = cb->thm_last;
					/* rotate: the finished period becomes the previous one */
					cb->thm_last = cb->thm_cur;
					cb->thm_last.pcb_temp = cb->thm_cur.cnt ? cb->thm_cur.pcb_temp : 0;
					memset(&cb->thm_cur, 0, sizeof(cb->thm_cur));
					cb->thm_cur.cpu_temp = g_fre_thm_cpu_temp;
					cb->thm_cur.pcb_temp = g_fre_thm_pcb_temp;
				}
				spin_unlock(&cb->thm_lock);

				info = fre_gcb.thm_info[cb->idx];
				if (g_fre_thm_enable > 0 && info && fre_gcb.thm_status == FRE_ST_READY) {
					info->pcb_temp = g_fre_thm_pcb_temp;
					info->cpu_temp = g_fre_thm_cpu_temp;
					if (g_fre_thm_th_temp[0] < info->pcb_temp) {
						fre_thm_govern(cb, info, &cur, &last);
					} else {
						if (info->idx[0] != -1)
							fre_thm_windows_reset(info);
						if (g_fre_thm_max_pid == cb->main_pid) {
							info->ceil = 0;
							g_fre_thm_max_tfps = 0;
						}
					}
					info->last_ts = fre_get_time(0);
				}
			}
			fre_appcb_put(cb);
		}
		mutex_unlock(&fre_gcb.thm_lock);
		fre_gcb_put();
	}
	fre_gcb.thm_busy = false;
}

/* ---- timer / init ---- */

void fre_thm_work_trigger(void)
{
	if (!fre_gcb_ready())
		return;
	fre_gcb_get();
	if (!fre_gcb.thm_busy) {
		fre_gcb.thm_busy = true;
		fre_kthread_queue_work(&fre_gcb.thm_worker, &fre_gcb.thm_work);
	}
	fre_gcb_put();
}

void fre_thm_tick_start(void)
{
	long interval = 6000000;

	if (!fre_gcb_ready())
		return;
	fre_gcb_get();
	if (fre_gcb.thm_status == FRE_ST_READY) {
		fre_thm_disable_timer();
		if ((u64)(g_fre_thm_timer_interval - 1000000) < 0x895441)
			interval = g_fre_thm_timer_interval;
		fre_thm_enable_timer(interval);
	}
	fre_gcb_put();
}

void fre_thm_tick_stop(void)
{
	int i;

	if (!fre_gcb_ready())
		return;
	fre_gcb_get();
	fre_thm_disable_timer();
	mutex_lock(&fre_gcb.thm_lock);
	for (i = 1; i <= FRE_APP_MAX; i++)
		if (fre_gcb.thm_info[i])
			fre_thm_info_reset(fre_gcb.thm_info[i], i);
	mutex_unlock(&fre_gcb.thm_lock);
	fre_gcb_put();
}

int fre_thm_init(void)
{
	int i, ret;

	if (!fre_gcb_ready())
		return -1;

	fre_gcb_get();
	fre_gcb.thm_busy = false;
	for (i = 1; i <= FRE_APP_MAX; i++) {
		struct fre_thm_info *info = kzalloc(sizeof(*info), GFP_KERNEL);

		if (!info) {
			msleep(4);
			info = kzalloc(sizeof(*info), GFP_KERNEL);
		}
		if (!info) {
			FRE_E("fre_thm_init: thm_info alloc mem failed i=%d!!!\n", i);
			continue;
		}
		info->win[0] = 5;
		info->win[1] = 10;
		info->win[2] = 20;
		fre_gcb.thm_info[i] = info;
	}
	fre_gcb.thm_busy = false;

	mutex_init(&fre_gcb.thm_lock);
	ret = fre_work_create(&fre_gcb.thm_task, "fre_thmwork:0", &fre_gcb.thm_worker,
			      &fre_gcb.thm_work, fre_thm_work, 0);
	if (ret < 0) {
		FRE_E("fre_thm_init: fre_thm_kthread_create failed!!!\n");
		fre_work_stop(fre_gcb.thm_task, &fre_gcb.thm_worker);
		fre_gcb_put();
		return -1;
	}
	wake_up_process(fre_gcb.thm_task);

	g_fre_thm_timer_interval = 6000000;
	g_p_fre_thm_work_trigger = fre_thm_work_trigger;
	fre_thm_init_timer();
	fre_gcb_put();

	fre_gcb.thm_status = FRE_ST_READY;
	g_fre_thm_tfps_limt_max = 60;
	g_fre_thm_th_temp[0] = 40000;
	g_fre_thm_th_temp[1] = 44000;
	g_fre_thm_target_temp = 49000;
	g_fre_thm_target_temp_th = 2000;
	g_fre_thm_tfps_limt_min = 20;
	g_fre_thm_tfps_limt_percent[0] = 30;
	g_fre_thm_tfps_limt_percent[1] = 10;
	g_fre_thm_tfps_limt_hard[0] = 1;
	g_fre_thm_tfps_limt_hard[1] = 1;
	g_fre_thm_ctl = 0;
	g_fre_thm_enable = 0;
	g_fre_thm_pcb_temp = 25000;
	g_fre_thm_cpu_temp = 25000;
	g_fre_thm_max_aa = 0;
	g_fre_thm_max_pid = 0;
	g_fre_thm_max_tfps = 0;
	return 0;
}

void fre_thm_exit(void)
{
	int i;

	if (!fre_gcb_ready())
		return;

	fre_gcb_get();
	fre_gcb.thm_status = FRE_ST_ERR;
	fre_thm_disable_timer();
	g_p_fre_thm_work_trigger = NULL;
	fre_work_stop(fre_gcb.thm_task, &fre_gcb.thm_worker);
	msleep(10);
	for (i = 1; i <= FRE_APP_MAX; i++) {
		kfree(fre_gcb.thm_info[i]);
		fre_gcb.thm_info[i] = NULL;
	}
	fre_gcb_put();
}
