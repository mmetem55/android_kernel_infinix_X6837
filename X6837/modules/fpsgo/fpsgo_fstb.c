// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 *
 * FSTB target fps estimation (kernel module half).  Looks at the sched /
 * hrtimer events recorded by mtk_fpsgo to find out which thread drives the
 * frame pacing timer of a render thread, tracks the interval statistics of
 * every candidate timer thread and derives the frame rate the game wants.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/list.h>
#include <linux/slab.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include "xgf.h"
#include "fpsgo_ko.h"

#define FSTB_EV_MAX		10000
#define FSTB_MAX_QUEUE		50
#define FSTB_MAX_CAND		10
#define FSTB_MAX_RENDER_WAKE	100
#define FSTB_SWITCH_LIMIT	9

enum fstb_ko_state {
	FSTB_ST_IDLE = 0,
	FSTB_ST_STABLE_PROBE,
	FSTB_ST_WATCH,
	FSTB_ST_RESET,
};

struct fstb_cand {
	int pid;
	unsigned long long ts;
};

struct fstb_render_info {
	struct list_head list;
	int pid;
	unsigned long long bufid;
	int target_fps;
	int timer_pid;
	int render_num;
	struct fstb_cand cand[FSTB_MAX_CAND];
	int cand_num;
	int stable_cnt;
	int state;
	int no_stable_cnt;
	unsigned long long q_ts[FSTB_MAX_QUEUE];
	int q_cnt;
	int stale_cnt;
	int switch_cnt;
	int has_timer;
	unsigned long long logical_prev;
	unsigned long long logical_virtual;
	unsigned long long prev_q;
	unsigned long long prev_prev_q;
	int last_pid;
	unsigned long long last_ts;
	int last_pid_event_idx;
	int sep_pid;
	unsigned long long sep_ts;
};

struct fstb_hrtimer_info {
	struct list_head list;
	int pid;
	unsigned long long bufid;
	int timer_pid;
	int active;
	unsigned long long last_ts;
	unsigned long long times[FSTB_MAX_QUEUE];
	int count;
	unsigned long long sigma;
	int idle_cnt;
};

static LIST_HEAD(render_thread_infos);
static LIST_HEAD(hrtimer_infos);
static int heavy_UnityMain_pid;
static unsigned long long logical_head_ts;

/* --- fstb trace ring helpers (entries are 0x20 bytes, newest at idx - 1) --- */

static inline bool fstb_ev_ok(const struct fstb_trace_event *e)
{
	return e->cpu >= 0 && e->cpu < xgf_num_possible_cpus() &&
	       (e->event == SCHED_SWITCH || e->event == SCHED_WAKING ||
		e->event == HRTIMER_ENTRY || e->event == HRTIMER_EXIT);
}

static inline int fstb_prev_idx(int idx)
{
	return idx > 0 ? idx - 1 : FSTB_EV_MAX - 1;
}

static inline int fstb_next_idx(int idx)
{
	return idx + 1 < FSTB_EV_MAX ? idx + 1 : 0;
}

/* first switch-in of @pid after @idx (within 5s of @ts) */
static unsigned long long find_target_pid_switch_in(int idx, int pid,
						    unsigned long long ts)
{
	int i = fstb_next_idx(idx);

	if ((unsigned int)idx >= FSTB_EV_MAX)
		return 0;

	while (1) {
		const struct fstb_trace_event *e = &fstb_event_data[i];

		if (!fstb_ev_ok(e) || i == idx)
			return 0;
		if (e->event == SCHED_SWITCH) {
			unsigned long long ms = e->ts / 1000000;

			if (ms < ts / 1000000 || ms - ts / 1000000 > 5000)
				return 0;
			if (e->pid == pid)
				return e->ts;
		}
		i = fstb_next_idx(i);
	}
}

/* switch-out of @pid (sleeping) after it has been switched in */
static unsigned long long find_target_pid_switch_out(int idx, int pid,
						     unsigned long long ts)
{
	bool in = false;
	int i = fstb_next_idx(idx);

	if ((unsigned int)idx >= FSTB_EV_MAX)
		return 0;

	while (1) {
		const struct fstb_trace_event *e = &fstb_event_data[i];

		if (!fstb_ev_ok(e) || i == idx)
			return 0;
		if (e->event == SCHED_SWITCH) {
			unsigned long long ms = e->ts / 1000000;

			if (ms < ts / 1000000 || ms - ts / 1000000 > 5000)
				return 0;
			if (!in && e->pid == pid)
				in = true;
			else if (e->note == pid && in && e->state == 1)
				return e->ts;
		}
		i = fstb_next_idx(i);
	}
}

/* --- statistics --- */

static void calculate_mode(unsigned long long *a, unsigned int n, int *count,
			   unsigned int *mode)
{
	unsigned int i;
	int k, best_cnt = 0;
	unsigned long long best = 0;

	/* spread a long interval over the zero (missed) slots before it */
	for (k = (int)n - 1; k >= 0;) {
		int j;

		if (a[k] && k >= 1 && !a[k - 1]) {
			unsigned long long v;

			for (j = k - 2; j >= 0 && !a[j]; j--)
				;
			v = div64_u64(a[k], k - j);
			for (i = j + 1; i <= (unsigned int)k; i++)
				a[i] = v;
			k = j;
			continue;
		}
		k--;
	}

	/* snap every interval to the nearest supported fps */
	for (i = 0; i < n; i++) {
		unsigned long long fps;
		int c;

		if (!a[i] || fstb_fps_num <= 0)
			continue;
		fps = div64_u64(1000000000ULL, (unsigned int)a[i]);
		for (c = 0; c < fstb_fps_num; c++) {
			int ch = fstb_fps_choice[c];

			if (fps <= (unsigned long long)(long long)ch) {
				int d = c < 1 ? (int)(ch - fps) + 1 :
						(int)(fps - fstb_fps_choice[c - 1]);

				if (d < (int)(ch - fps))
					a[i] = fstb_fps_choice[c - 1];
				else
					a[i] = ch;
				break;
			}
		}
	}

	/* most frequent value, larger one wins a tie */
	for (i = 0; i < n; i++) {
		int cnt = 0;
		unsigned int j;

		if (!a[i])
			continue;
		for (j = 0; j < n; j++)
			if (a[j] == a[i])
				cnt++;
		if (cnt > best_cnt || (cnt == best_cnt && a[i] > best)) {
			best_cnt = cnt;
			best = a[i];
		}
	}
	*count = best_cnt;
	*mode = (unsigned int)best;
}

static unsigned long long fstb_sigma(const unsigned long long *t, int n,
				     int *valid_cnt)
{
	unsigned long long sum = 0, var, mean;
	int cnt = 0, i;

	for (i = 0; i < n; i++) {
		if (t[i]) {
			sum += t[i] / 10000;
			cnt++;
		}
	}
	*valid_cnt = cnt;
	if (!cnt)
		return ULLONG_MAX;
	mean = n ? sum / n : 0;
	var = -1ULL;
	for (i = 0; i < n; i++) {
		unsigned long long v;

		if (!t[i])
			continue;
		v = t[i] / 10000;
		v = v > mean ? v - mean : mean - v;
		var += v * v;
	}
	var /= cnt;
	return var < 2 ? var : int_sqrt64(var);
}

static int zero_slots(const unsigned long long *t, int n)
{
	int z = 0, i;

	for (i = n - 1; i >= 0; i--)
		if (!t[i])
			z++;
	return z;
}

static void hrtimer_reset_counts(struct fstb_render_info *st)
{
	struct fstb_hrtimer_info *h;

	list_for_each_entry(h, &hrtimer_infos, list)
		if (h->pid == st->pid && h->bufid == st->bufid)
			h->count = 0;
}

static void update_min_sigma_target_fps(struct fstb_render_info *st, int eara)
{
	struct fstb_hrtimer_info *h, *min_h = NULL, *cand_h = NULL, *cur_h = NULL;
	unsigned long long min_s = ULLONG_MAX, cand_s = ULLONG_MAX;
	unsigned long long qlim = 1000000000ULL;
	int fn = fstb_frame_num;
	int min_pid = -1, zero_m = 0, zero_c = 0;
	int cnt_m = 0, cnt_c = 0, cnt_sel, zero_sel;
	unsigned int mode_m = 0, mode_c = 0, mode_sel;
	bool have_cand = false;
	struct fstb_hrtimer_info *chosen;
	int thr, before_target;

	if (st->state == FSTB_ST_WATCH)
		goto out;

	list_for_each_entry(h, &hrtimer_infos, list) {
		int vc;

		if (h->pid != st->pid || h->bufid != st->bufid)
			continue;
		if (h->timer_pid == st->timer_pid)
			cur_h = h;
		if (h->count == fn && fn > 0) {
			unsigned long long s = fstb_sigma(h->times, fn, &vc);

			if (vc) {
				h->sigma = s;
				if (s < min_s) {
					cand_s = min_s;
					cand_h = min_h;
					min_s = s;
					min_h = h;
				} else if (s < cand_s) {
					cand_s = s;
					cand_h = h;
				}
				continue;
			}
		}
		h->sigma = ULLONG_MAX;
	}
	if (min_h)
		min_pid = min_h->timer_pid;

	if (cand_s / 8 > 0x270) {
		fpsgo_main_trace("[fstb][%d][0x%llx] | min:%d(%llu)\tprev:%d",
				 st->pid, st->bufid, min_pid, min_s,
				 st->timer_pid);
		have_cand = false;
	} else {
		fpsgo_main_trace("[fstb][%d][0x%llx] | min:%d(%llu)\tcandidate:%d(%llu)\tprev:%d",
				 st->pid, st->bufid, min_pid, min_s,
				 cand_h ? cand_h->timer_pid : -1, cand_s,
				 st->timer_pid);
		have_cand = true;
	}

	if (min_pid != -1) {
		if (min_pid == st->timer_pid) {
			st->switch_cnt = 0;
		} else {
			st->timer_pid = min_pid;
			st->switch_cnt++;
		}
		chosen = min_h;
	} else {
		st->switch_cnt = 0;
		chosen = cur_h;
	}
	if (!chosen)
		goto out;

	zero_m = zero_slots(chosen->times, chosen->count);
	calculate_mode(chosen->times, chosen->count, &cnt_m, &mode_m);
	fpsgo_main_trace("[fstb][%d][0x%llx] | min:[%d][%d][%d]", st->pid,
			 st->bufid, chosen->timer_pid, mode_m, cnt_m);

	thr = fstb_can_update_thr * fstb_frame_num / 100;
	cnt_sel = cnt_m;
	zero_sel = zero_m;
	mode_sel = mode_m;
	if (cand_h && have_cand) {
		zero_c = zero_slots(cand_h->times, cand_h->count);
		if (thr <= fstb_frame_num - zero_c)
			calculate_mode(cand_h->times, cand_h->count, &cnt_c,
				       &mode_c);
		fpsgo_main_trace("[fstb][%d][0x%llx] | candidate:[%d][%d][%d]",
				 st->pid, st->bufid, cand_h->timer_pid, mode_c,
				 cnt_c);
		if (cnt_c && mode_c && cnt_c > cnt_m) {
			st->timer_pid = cand_h->timer_pid;
			if (cur_h && cur_h->timer_pid == cand_h->timer_pid)
				st->switch_cnt = 0;
			else
				st->switch_cnt++;
			cnt_sel = cnt_c;
			zero_sel = zero_c;
			mode_sel = mode_c;
		}
	}

	if (st->q_cnt > 1) {
		unsigned long long n = st->q_cnt - 1;
		unsigned long long d = st->q_ts[n] - st->q_ts[0];

		if (n <= d) {
			unsigned int avg = div64_u64(d, n);
			unsigned int fps = avg ? 1000000000U / avg : 0;
			unsigned int rem = fps % 5;

			qlim = rem < 3 ? fps - rem : fps - rem + 5;
		}
	}

	before_target = st->target_fps;
	if ((unsigned long long)mode_sel < qlim ||
	    fstb_frame_num - zero_sel < thr || cnt_sel < thr ||
	    (int)mode_sel < 1 || before_target < (int)mode_sel ||
	    xgf_get_display_rate() < (int)mode_sel) {
		int v = 1;

		st->timer_pid = cur_h ? cur_h->timer_pid : -1;
		st->switch_cnt = 0;
		if (st->no_stable_cnt < fstb_no_stable_thr &&
		    st->no_stable_cnt > 0)
			v = st->no_stable_cnt + 1;
		if (eara)
			v = 0;
		st->no_stable_cnt = v;
		fpsgo_main_trace("[fstb][%d][0x%llx] | no_stable_cnt=%d (%d)(%d)",
				 st->pid, st->bufid, v, zero_sel, cnt_sel);
	} else {
		st->target_fps = mode_sel;
		st->no_stable_cnt = 0;
	}
	fpsgo_main_trace("[fstb][%d][0x%llx] | [%d] final_target_fps=%d (%d)(%d)(%d)(%d)(%d)",
			 st->pid, st->bufid, st->timer_pid, st->target_fps,
			 before_target, mode_sel, (unsigned int)qlim,
			 xgf_get_display_rate(), st->switch_cnt);
out:
	hrtimer_reset_counts(st);
	if (st->state == FSTB_ST_IDLE)
		st->q_cnt = 0;
}

/* --- bookkeeping --- */

static struct fstb_render_info *render_info_find(int pid,
						 unsigned long long bufid)
{
	struct fstb_render_info *st;

	list_for_each_entry(st, &render_thread_infos, list)
		if (st->pid == pid && st->bufid == bufid)
			return st;
	return NULL;
}

static void hrtimer_free_for(int pid, unsigned long long bufid, bool idle_only)
{
	struct fstb_hrtimer_info *h, *n;

	list_for_each_entry_safe(h, n, &hrtimer_infos, list) {
		if (h->pid != pid || h->bufid != bufid)
			continue;
		if (idle_only && h->idle_cnt < 100)
			continue;
		list_del(&h->list);
		kfree(h);
	}
}

void fpsgo_xgf2ko_do_recycle(int pid, unsigned long long bufID)
{
	struct fstb_render_info *st, *n;

	list_for_each_entry_safe(st, n, &render_thread_infos, list) {
		if (st->pid != pid || st->bufid != bufID)
			continue;
		hrtimer_free_for(pid, bufID, false);
		list_del(&st->list);
		kfree(st);
	}
}

/* push one timer wake of @cand into the interval statistics */
static void hrtimer_account(struct fstb_render_info *st, int pid,
			    unsigned long long bufid,
			    const struct fstb_cand *c)
{
	struct fstb_hrtimer_info *h;

	list_for_each_entry(h, &hrtimer_infos, list) {
		if (h->pid == pid && h->bufid == bufid &&
		    h->timer_pid == c->pid) {
			if (h->count >= FSTB_MAX_QUEUE)
				h->count = 0;
			h->times[h->count++] = c->ts - h->last_ts;
			h->active = 1;
			h->idle_cnt = 0;
			h->last_ts = c->ts;
			return;
		}
	}
	h = kzalloc(sizeof(*h), GFP_ATOMIC);
	if (!h)
		return;
	h->pid = pid;
	h->bufid = bufid;
	h->timer_pid = c->pid;
	h->active = 1;
	h->last_ts = c->ts;
	h->sigma = ULLONG_MAX;
	list_add(&h->list, &hrtimer_infos);
}

/*
 * Walk the fstb trace backwards through [prev_q, cur_q] and record every
 * thread whose hrtimer callback woke the render thread.
 */
static void fstb_scan_events(struct fstb_render_info *st,
			     unsigned long long prev_q, unsigned long long cur_q,
			     int *newest_idx)
{
	int idx = atomic_read(&fstb_event_data_idx);
	int i = idx, start = idx;

	st->cand_num = 0;
	st->render_num = 0;
	*newest_idx = idx;

	while (1) {
		const struct fstb_trace_event *e;

		i = fstb_prev_idx(i);
		e = &fstb_event_data[i];
		if (!fstb_ev_ok(e) || i == start)
			break;
		if (e->ts > cur_q)
			continue;
		if (e->ts < prev_q)
			break;
		if (e->event != SCHED_WAKING)
			continue;
		if (e->pid != st->pid) {
			if (e->pid == heavy_UnityMain_pid)
				;	/* wake of the sibling UnityMain */
			continue;
		}
		if (++st->render_num > FSTB_MAX_RENDER_WAKE)
			break;
		{
			/* is the wake issued from an hrtimer callback ? */
			int j = i, budget = 6;
			bool in_timer = false, out = false;

			while (budget--) {
				const struct fstb_trace_event *p;

				j = fstb_prev_idx(j);
				p = &fstb_event_data[j];
				if (!fstb_ev_ok(p) || j == start || p->ts > cur_q)
					break;
				if (p->cpu != e->cpu)
					continue;
				if (p->event == HRTIMER_EXIT)
					out = true;
				else if (p->event == HRTIMER_ENTRY) {
					in_timer = !out;
					break;
				}
			}
			if (in_timer || !fstb_no_r_timer_enable) {
				int c;

				for (c = 0; c < st->cand_num; c++)
					if (st->cand[c].pid == e->note)
						break;
				if (c < st->cand_num)
					st->cand[c].ts = e->ts;
				else if (st->cand_num < FSTB_MAX_CAND) {
					st->cand[st->cand_num].pid = e->note;
					st->cand[st->cand_num].ts = e->ts;
					st->cand_num++;
				}
				if (xgf_check_specific_pid(e->note) == 2)
					heavy_UnityMain_pid = e->note;
			}
		}
	}
}

int fpsgo_xgf2ko_calculate_target_fps(int pid, unsigned long long bufID,
	int *target_fps_margin, unsigned long long cur_dequeue_start_ts,
	unsigned long long cur_queue_end_ts, int eara_is_active)
{
	struct fstb_render_info *st, *o, *on;
	struct fstb_hrtimer_info *h;
	bool ready = false;
	int process_id, newest_idx, i;

	st = render_info_find(pid, bufID);
	if (!st) {
		st = kzalloc(sizeof(*st), GFP_ATOMIC);
		if (!st)
			return 0;
		st->pid = pid;
		st->bufid = bufID;
		st->target_fps = xgf_get_display_rate();
		st->timer_pid = -1;
		st->prev_q = cur_queue_end_ts;
		st->prev_prev_q = cur_queue_end_ts;
		st->last_pid = -1;
		list_add(&st->list, &render_thread_infos);
	}

	if (fstb_frame_num > FSTB_MAX_QUEUE)
		fstb_frame_num = FSTB_MAX_QUEUE;
	if (fstb_no_stable_thr < 1)
		fstb_no_stable_thr = 5;
	if (fstb_can_update_thr > 100)
		fstb_can_update_thr = 60;
	if (fstb_target_fps_margin_low_fps < 0)
		fstb_target_fps_margin_low_fps = 3;
	if (fstb_target_fps_margin_high_fps < 0)
		fstb_target_fps_margin_high_fps = 5;

	fpsgo_main_trace("[fstb][%d][0x%llx] | [%d] (%d)(%d)(%d)", st->pid,
			 st->bufid, st->timer_pid, st->target_fps,
			 xgf_get_display_rate(), eara_is_active);
	fpsgo_main_trace("[fstb][%d][0x%llx] | q:%llu, %llu, %llu", st->pid,
			 st->bufid, st->prev_prev_q, st->prev_q, cur_queue_end_ts);

	process_id = xgf_get_process_id(st->pid);
	if (st->prev_q == cur_queue_end_ts || st->prev_prev_q == st->prev_q ||
	    process_id < 0)
		goto done;

	st->render_num = 0;
	st->cand_num = 0;
	fpsgo_main_trace("[fstb][%d][0x%llx] | cur buffer:%d", st->pid,
			 st->bufid, atomic_read(&fstb_event_data_idx));
	if ((unsigned int)atomic_read(&fstb_event_data_idx) >=
	    FSTB_EV_MAX)
		goto done;

	fstb_scan_events(st, st->prev_q, cur_queue_end_ts, &newest_idx);

	/* logical render / separate runtime accounting */
	if (fstb_separate_runtime_enable == 1) {
		unsigned long long t_in, t_out, cur = 0;

		logical_head_ts = 0;
		t_in = find_target_pid_switch_in(newest_idx, st->pid, st->prev_q);
		t_out = find_target_pid_switch_out(newest_idx, st->pid,
						   st->prev_q);
		if (!t_in)
			t_in = st->prev_q;
		if (!t_out)
			t_out = cur_queue_end_ts;
		if (st->prev_q && t_out > t_in) {
			cur = t_out - t_in;
			logical_head_ts = t_in;
		}
		xgf_set_logical_render_runtime(st->pid, st->bufid, cur, 0);
		xgf_set_logical_render_info(st->pid, st->bufid, NULL, 0, NULL, 0,
					    logical_head_ts, st->prev_q);
	}

	fpsgo_main_trace("[fstb][%d][0x%llx] | render_num:%d", st->pid,
			 st->bufid, st->render_num);

	st->has_timer = 0;
	if (st->cand_num > 0) {
		for (i = 0; i < st->cand_num; i++) {
			struct fstb_cand *c = &st->cand[i];

			if (fstb_no_r_timer_enable && c->pid == st->pid)
				c->pid = -1;
			if (fstb_consider_deq && c->ts > cur_dequeue_start_ts) {
				c->pid = -1;
				continue;
			}
			if (c->pid == st->timer_pid) {
				xgf_set_timer_info(st->pid, st->bufid, c->pid, 1,
						   c->ts, st->prev_q);
				st->has_timer = 1;
			}
			fpsgo_main_trace("[fstb][%d][0x%llx] | %dth [%d][%llu]",
					 st->pid, st->bufid, i + 1, c->pid, c->ts);
		}
	}
	if (!st->has_timer)
		xgf_set_timer_info(st->pid, st->bufid, st->timer_pid, 0, 0, 0);

	for (i = 0; i < st->cand_num; i++) {
		if (st->cand[i].pid != -1 &&
		    xgf_check_main_sf_pid(st->cand[i].pid, process_id))
			hrtimer_account(st, pid, bufID, &st->cand[i]);
	}

	list_for_each_entry(h, &hrtimer_infos, list) {
		if (h->pid != pid || h->bufid != bufID)
			continue;
		if (!h->active) {
			if (h->count >= FSTB_MAX_QUEUE)
				h->count = 0;
			h->times[h->count++] = 0;
			h->idle_cnt++;
		} else {
			h->active = 0;
		}
		if (h->count >= fstb_frame_num)
			ready = true;
	}

	if (st->state == FSTB_ST_IDLE) {
		if (st->q_cnt < FSTB_MAX_QUEUE)
			st->q_ts[st->q_cnt++] = cur_queue_end_ts;
		else
			st->q_cnt = 0;

		if (st->stable_cnt >= fstb_no_stable_thr) {
			if (st->target_fps < xgf_get_display_rate()) {
				if (!eara_is_active) {
					st->state = FSTB_ST_WATCH;
					st->q_cnt = 0;
					*target_fps_margin = st->target_fps > 59 ?
						fstb_target_fps_margin_high_fps :
						fstb_target_fps_margin_low_fps;
				} else {
					st->stable_cnt = 0;
				}
				fpsgo_main_trace("[fstb][%d][0x%llx] | [%d] state=%d (%d)(%d)(%d)",
						 st->pid, st->bufid, st->timer_pid,
						 st->state,
						 *target_fps_margin + st->target_fps,
						 xgf_get_display_rate(), eara_is_active);
			} else {
				st->state = FSTB_ST_IDLE;
				st->stable_cnt = 0;
			}
		}
	} else if (st->state != FSTB_ST_WATCH) {
		/* stable probe / reset states behave like idle for stats */
	}

	if (st->state == FSTB_ST_WATCH) {
		if (st->q_cnt < 0 || st->q_cnt >= fstb_frame_num) {
			unsigned int avg = 0, fps = 0;

			if (st->q_cnt > 1)
				avg = div64_u64(st->q_ts[st->q_cnt - 1] -
						st->q_ts[0], st->q_cnt - 1);
			fps = avg ? 1000000000U / avg : 0;
			fpsgo_main_trace("[fstb][%d][0x%llx] | [%d] avg_q_fps=%llu (%d)(%d)",
					 st->pid, st->bufid, st->timer_pid,
					 (unsigned long long)fps,
					 *target_fps_margin + st->target_fps,
					 xgf_get_display_rate());
			update_min_sigma_target_fps(st, eara_is_active);
			if (!eara_is_active &&
			    (unsigned long long)(*target_fps_margin +
						 st->target_fps) <= fps) {
				st->state = FSTB_ST_RESET;
				st->target_fps = xgf_get_display_rate();
				fpsgo_main_trace("[fstb][%d][0x%llx] | [%d] state=%d (%d)(%d)",
						 st->pid, st->bufid, st->timer_pid,
						 st->state,
						 *target_fps_margin + st->target_fps,
						 xgf_get_display_rate());
			}
			*target_fps_margin = 0;
			st->state = FSTB_ST_IDLE;
			st->no_stable_cnt = 0;
			st->q_cnt = 0;
			fpsgo_main_trace("[fstb][%d][0x%llx] | [%d] state=%d (%d)(%d)",
					 st->pid, st->bufid, st->timer_pid, 0,
					 st->target_fps, xgf_get_display_rate());
		} else {
			st->q_ts[st->q_cnt++] = cur_queue_end_ts;
			if (ready)
				update_min_sigma_target_fps(st, eara_is_active);
		}
	} else if (ready) {
		update_min_sigma_target_fps(st, eara_is_active);
		if (st->switch_cnt > FSTB_SWITCH_LIMIT)
			st->target_fps = -100;
	}

	list_for_each_entry_safe(o, on, &render_thread_infos, list) {
		if (o->pid == pid && o->bufid == bufID) {
			o->stale_cnt = 0;
			hrtimer_free_for(pid, bufID, true);
		} else if (++o->stale_cnt > 149) {
			hrtimer_free_for(o->pid, o->bufid, false);
			list_del(&o->list);
			kfree(o);
		}
	}
done:
	st->prev_prev_q = st->prev_q;
	st->prev_q = cur_queue_end_ts;
	return st->target_fps;
}
