// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 *
 * XGF runtime estimation (kernel module half).  Walks the sched trace
 * ring kept by mtk_fpsgo between two frame markers, builds the "render
 * sectors" (wake-up chains that lead into the render thread) and sums the
 * time they cover.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/rbtree.h>
#include <linux/slab.h>
#include "xgf.h"
#include "fpsgo_ko.h"

#define XGF_EV_MAX 0x8000

int *xgf_ex_sub;
int *xgf_sp_sub;

struct xgf_ops {
	struct xgf_dep *(*get_dep)(pid_t tid, struct xgf_render *render,
				   int pos, int force);
	void (*clean_deps)(struct xgf_render *render, int pos);
	int (*dep_frames_mod)(struct xgf_render *render, int pos);
	bool is_xgf;
};

struct xgf_stk {
	int idx;
	int event;
	struct xgf_stk *next;
};

static void xgf_ops_lockprove(const struct xgf_ops *ops, const char *tag)
{
	if (ops->is_xgf)
		xgf_lockprove(tag);
}

/* p == 0 is the oldest event of the window, p == event_count is current */
static int xgf_ev_idx(const struct xgf_render *r, int p)
{
	int d = r->event_count - p;
	int i;

	if (d < 0)
		return -1;
	i = r->curr_index - d;
	if (d > r->curr_index)
		i += XGF_EV_MAX;
	if ((unsigned int)i >> 15)
		return -1;
	return i;
}

static void xgf_stk_free_all(struct xgf_stk *s)
{
	while (s) {
		struct xgf_stk *n = s->next;

		xgf_free(s, -1);
		s = n;
	}
}

static struct xgf_stk *xgf_stk_push(struct xgf_stk *top, int idx, int event)
{
	struct xgf_stk *n = xgf_alloc(sizeof(*n), -1);

	if (!n)
		return top;
	n->idx = idx;
	n->event = event;
	n->next = top;
	return n;
}

static struct xgf_stk *xgf_stk_pop_match(struct xgf_stk *top, int entry)
{
	/* IPI/IRQ/SOFTIRQ entry is closed by the exit one id above */
	if (top && top->event == entry + 1) {
		struct xgf_stk *n = top->next;

		xgf_free(top, -1);
		return n;
	}
	return top;
}

/*
 * Nearest older IPI_RAISE aimed at @cpu; returns its p index or 0.
 */
static int xgf_get_ipi_in_irq(struct xgf_render *r, int p, int cpu)
{
	int q;

	for (q = p - 1; q > 0; q--) {
		int i = xgf_ev_idx(r, q);

		if (i < 0)
			return 0;
		if (xgf_event_data[i].event == IPI_RAISE &&
		    xgf_event_data[i].pid == cpu)
			return xgf_event_data[i].note ? q : 0;
	}
	return 0;
}

/*
 * Look for the context the wake-up at @p came from.  Returns the p index of
 * the event that carries the waker (the wake-up itself for a plain thread
 * context, an IPI_RAISE for IPI wake-ups, an IRQ/SOFTIRQ entry when the wake
 * happened inside an interrupt) or 0 if nothing could be determined.
 */
static int xgf_get_waker_index(struct xgf_render *r, int p)
{
	const struct xgf_trace_event *w = &xgf_event_data[xgf_ev_idx(r, p)];
	struct xgf_stk *stk = NULL;
	unsigned long long first_ts = 0;
	int q, ret = 0;

	xgf_lockprove("xgf_get_waker_index");

	for (q = p - 1; q >= 0; q--) {
		const struct xgf_trace_event *e;
		int i = xgf_ev_idx(r, q);

		if (i < 0)
			break;
		e = &xgf_event_data[i];
		if (q == p - 1)
			first_ts = e->ts;
		else if (first_ts < e->ts)
			break;
		if (e->cpu != w->cpu)
			continue;

		switch (e->event) {
		case IPI_EXIT:
		case IRQ_EXIT:
		case SOFTIRQ_EXIT:
			stk = xgf_stk_push(stk, q, e->event);
			break;
		case IPI_ENTRY:
		case IRQ_ENTRY:
		case SOFTIRQ_ENTRY:
			if (stk) {
				stk = xgf_stk_pop_match(stk, e->event);
				break;
			}
			if (e->event == IPI_ENTRY)
				ret = xgf_get_ipi_in_irq(r, q, w->cpu);
			else
				ret = q;
			goto out;
		case SCHED_SWITCH:
			if (w->note) {
				ret = p;
			} else {
				ret = xgf_get_ipi_in_irq(r, p, w->cpu);
			}
			goto out;
		default:
			break;
		}
	}
out:
	xgf_stk_free_all(stk);
	return ret;
}

static struct xgf_render_sector *xgf_new_sector(struct xgf_render *r, pid_t pid,
						int *err)
{
	struct xgf_render_sector *s = xgf_alloc(0x50, XGF_RENDER_SECTOR);
	struct xgf_pid_rec *rec;

	if (!s) {
		*err = -ENOMEM;
		return NULL;
	}
	rec = xgf_alloc(sizeof(*rec), XGF_PID_REC);
	if (!rec) {
		xgf_free(s, XGF_RENDER_SECTOR);
		*err = -ENOMEM;
		return NULL;
	}
	memset(s, 0, sizeof(*s));
	rec->pid = pid;
	INIT_HLIST_HEAD(&s->path_head);
	hlist_add_head(&rec->hlist, &s->path_head);
	s->sector_id = r->sector_nr++;
	s->counted = 1;
	return s;
}

static int xgf_sp_render_sectors_gen(const struct xgf_ops *ops, pid_t pid,
		struct xgf_render *r, const struct xgf_trace_event *e,
		int p, int tail, unsigned long long curr_ts, int create,
		int spwake)
{
	struct xgf_render_sector *s;
	int err = 0, prev_tail = tail;

	xgf_ops_lockprove(ops, "xgf_sp_render_sectors_gen");

	if (e->event == SCHED_WAKEUP && spwake != 1 && r->sector_nr) {
		struct hlist_node *n;

		hlist_for_each_entry_safe(s, n, &r->sector_head, hlist) {
			int raw_head;

			if (!s->special_rs)
				continue;
			raw_head = s->raw_head_index;
			if (p < raw_head && prev_tail < p && raw_head) {
				xgf_trace("Wrong BH xgf_render_sectors_gen index:%d",
					  prev_tail);
				raw_head = s->raw_head_index;
			}
			if (!raw_head || (prev_tail < p && p < raw_head)) {
				s->head_index = p;
				s->raw_head_index = p;
				s->head_ts = e->ts;
				s->got_next_index = 1;
				if (s->special_rs != -1)
					return 0;
			}
			prev_tail = s->raw_tail_index;
		}
		xgf_trace("Double wakeup at render:%d index:%d", r->render, p);
	}

	if (!create)
		return r->sector_nr;

	s = xgf_new_sector(r, pid, &err);
	if (!s)
		return err;
	if (*xgf_sp_sub == 0)
		ops->get_dep(pid, r, INNER_DEPS, 1);

	if (e->event == SCHED_WAKEUP) {
		s->head_index = p;
		s->tail_index = tail;
		s->raw_head_index = p;
		s->raw_tail_index = tail;
		s->got_next_index = 1;
		s->stop_at_irq = 0;
		s->head_ts = e->ts;
		s->tail_ts = curr_ts;
		s->special_rs = *xgf_sp_sub == 1 ? -1 : 1;
	}
	if (e->event == SCHED_SWITCH) {
		s->head_ts = 0;
		s->head_index = 0;
		s->raw_head_index = 0;
		s->got_next_index = 0;
		s->stop_at_irq = 0;
		s->tail_index = p;
		s->raw_tail_index = p;
		s->tail_ts = e->ts;
		s->special_rs = *xgf_sp_sub == 1 ? -1 : 1;
	}
	if (spwake == 1 && e->event == SCHED_WAKEUP) {
		s->head_ts = 0;
		s->head_index = 0;
		s->raw_head_index = 0;
		s->got_next_index = 0;
		s->stop_at_irq = 0;
		s->tail_index = p;
		s->raw_tail_index = p;
		s->tail_ts = e->ts;
		s->special_rs = *xgf_sp_sub == 1 ? -1 : 1;
	}
	hlist_add_head(&s->hlist, &r->sector_head);
	return r->sector_nr;
}

/* ---- normal sector generation ---- */

static int xgf_render_sectors_gen(const struct xgf_ops *ops, pid_t rpid,
		struct xgf_render *r, const struct xgf_trace_event *e, int p,
		int tail, unsigned long long curr_ts)
{
	struct xgf_render_sector *s;
	int err = 0, prev_tail = tail;

	xgf_ops_lockprove(ops, "xgf_render_sectors_gen");

	if (e->event == SCHED_WAKEUP && r->sector_nr) {
		struct hlist_node *n;

		hlist_for_each_entry_safe(s, n, &r->sector_head, hlist) {
			int raw_head;

			if (s->special_rs == -1 || s->special_rs == 1)
				continue;
			raw_head = s->raw_head_index;
			if (p < raw_head && prev_tail < p && raw_head) {
				xgf_trace("Wrong BH xgf_render_sectors_gen index:%d",
					  prev_tail);
				raw_head = s->raw_head_index;
			}
			if (!raw_head || (prev_tail < p && p < raw_head)) {
				s->head_ts = e->ts;
				s->head_index = p;
				s->raw_head_index = p;
				s->got_next_index = 1;
				return 0;
			}
			prev_tail = s->raw_tail_index;
		}
		xgf_trace("Double wakeup at render:%d index:%d", r->render, p);
	}

	s = xgf_new_sector(r, rpid, &err);
	if (!s)
		return err;
	ops->get_dep(rpid, r, INNER_DEPS, 1);

	if (e->event == SCHED_WAKEUP) {
		s->head_ts = e->ts;
		s->tail_ts = curr_ts;
		s->head_index = p;
		s->tail_index = tail;
		s->raw_head_index = p;
		s->raw_tail_index = tail;
		s->got_next_index = 1;
		s->stop_at_irq = 0;
		s->special_rs = 0;
	}
	if (e->event == SCHED_SWITCH) {
		s->head_ts = 0;
		s->head_index = 0;
		s->raw_head_index = 0;
		s->got_next_index = 0;
		s->stop_at_irq = 0;
		s->tail_ts = e->ts;
		s->tail_index = p;
		s->raw_tail_index = p;
		s->special_rs = 0;
	}
	hlist_add_head(&s->hlist, &r->sector_head);
	return 0;
}

static int xgf_update_render_sectors(const struct xgf_ops *ops,
		struct xgf_render *r, const struct xgf_trace_event *e, int p,
		unsigned long long curr_ts)
{
	struct xgf_render_sector *s;
	struct hlist_node *n;
	int tail = r->event_count > 0 ? r->event_count - 1 : 0;

	xgf_ops_lockprove(ops, "xgf_update_render_sectors");

	hlist_for_each_entry_safe(s, n, &r->sector_head, hlist) {
		struct xgf_pid_rec *first;
		const struct xgf_trace_event *we;
		int q, wi;

		if (s->special_rs == -1 || s->special_rs == 1)
			continue;
		first = hlist_entry(s->path_head.first, struct xgf_pid_rec, hlist);

		if (e->pid != first->pid)
			continue;
		if (p < s->head_index && !s->got_next_index && !s->stop_at_irq) {
			int i = xgf_ev_idx(r, p);

			if (i < 0)
				return -ENOMEM;
			s->head_index = p;
			s->got_next_index = 1;
			s->head_ts = xgf_event_data[i].ts;
		}
		if (s->head_index != p || s->stop_at_irq)
			continue;

		q = xgf_get_waker_index(r, p);
		if (!q) {
			struct xgf_pid_rec *rec;

			if (!e->note)
				continue;
			wi = xgf_ev_idx(r, 0);
			if (wi < 0)
				return -ENOMEM;
			rec = xgf_alloc(sizeof(*rec), XGF_PID_REC);
			if (!rec)
				return -ENOMEM;
			rec->pid = e->note;
			hlist_add_head(&rec->hlist, &s->path_head);
			ops->get_dep(rec->pid, r, INNER_DEPS, 1);
			s->head_index = p;
			s->head_ts = xgf_event_data[wi].ts;
			s->got_next_index = 1;
			s->stop_at_irq = 0;
			if (*xgf_sp_sub == 1 && e->note == r->spid) {
				if (xgf_sp_render_sectors_gen(ops, e->note, r, e, p,
						tail, curr_ts, 1, 1) < 0)
					return -ENOMEM;
			}
			continue;
		}

		wi = xgf_ev_idx(r, q);
		if (wi < 0)
			return -ENOMEM;
		we = &xgf_event_data[wi];
		if ((we->event | 2) == IRQ_EXIT + 1) {
			/* IRQ/SOFTIRQ entry: path ends at the interrupt */
			s->stop_at_irq = 1;
		} else {
			struct xgf_pid_rec *rec = xgf_alloc(sizeof(*rec),
							    XGF_PID_REC);

			if (!rec)
				return -ENOMEM;
			rec->pid = we->note;
			if (first->pid == r->render && we->note == r->parent)
				r->u_wake_r = 1;
			hlist_add_head(&rec->hlist, &s->path_head);
			ops->get_dep(rec->pid, r, INNER_DEPS, 1);
			s->got_next_index = 0;
			if (*xgf_sp_sub == 1 && e->note == r->spid) {
				if (xgf_sp_render_sectors_gen(ops, e->note, r, we, p,
						tail, curr_ts, 1, 1) < 0)
					return -ENOMEM;
			}
		}
	}
	return 0;
}

static void xgf_last_update_render_sectors(const struct xgf_ops *ops,
		struct xgf_render *r, bool special)
{
	struct xgf_render_sector *s;
	struct hlist_node *n;
	int i;

	xgf_ops_lockprove(ops, special ? "xgf_last_update_sp_render_sectors" :
			  "xgf_last_update_render_sectors");

	hlist_for_each_entry_safe(s, n, &r->sector_head, hlist) {
		bool skip = special ? !s->special_rs :
			(s->special_rs == -1 || s->special_rs == 1);

		if (skip || s->got_next_index || s->stop_at_irq)
			continue;
		i = xgf_ev_idx(r, 0);
		if (i < 0)
			return;
		s->head_index = 0;
		s->head_ts = xgf_event_data[i].ts;
		s->got_next_index = 1;
	}
}

/* ---- runtime accounting ---- */

static void xgf_rt_merge_add(struct hlist_head *head,
			     unsigned long long start, unsigned long long end)
{
	struct xgf_runtime_sect *n = xgf_alloc(sizeof(*n), XGF_RUNTIME_SECT);
	struct xgf_runtime_sect *it;
	struct hlist_node *tmp;

	if (!n)
		return;
	n->start_ts = start;
	n->end_ts = end;

	hlist_for_each_entry_safe(it, tmp, head, hlist) {
		if (it->end_ts <= it->start_ts || it->end_ts <= n->start_ts ||
		    n->end_ts <= n->start_ts || n->end_ts <= it->start_ts)
			break;
		if (it->start_ts < n->start_ts)
			n->start_ts = it->start_ts;
		if (n->end_ts < it->end_ts)
			n->end_ts = it->end_ts;
		hlist_del(&it->hlist);
		xgf_free(it, XGF_RUNTIME_SECT);
	}
	hlist_add_head(&n->hlist, head);
}

/*
 * Time [s, e] shares with *sub (a sub section of the frame); the overlap is
 * consumed from *sub so it is not accounted twice.
 */
static unsigned long long xgf_sub_overlap(unsigned long long *sub_s,
		unsigned long long *sub_e, unsigned long long s,
		unsigned long long e)
{
	unsigned long long lo, hi;

	if (!(*sub_s < e && *sub_s && s < *sub_e))
		return 0;
	if (*sub_s < s) {
		lo = s;
		hi = min(*sub_e, e);
		*sub_e = s;
	} else {
		lo = *sub_s;
		if (*sub_e < e) {
			hi = *sub_e;
			*sub_s = *sub_e;
		} else {
			hi = e;
			*sub_s = e;
		}
	}
	return lo < hi ? hi - lo : 0;
}

static unsigned long long xgf_span(unsigned long long a, unsigned long long b)
{
	return a <= b ? b - a : 0;
}

static void xgf_q2q_time_cal(const struct xgf_ops *ops, struct xgf_render *r,
		unsigned long long *run, unsigned long long *dq,
		unsigned long long *qq)
{
	xgf_ops_lockprove(ops, "xgf_q2q_time_cal");
	*run = xgf_span(r->prev_ts, r->curr_ts);
	*dq = xgf_span(r->deque.start_ts, r->deque.end_ts);
	*qq = xgf_span(r->queue.start_ts, r->queue.end_ts);
}

static int xgf_run_time_cal(const struct xgf_ops *ops, pid_t rpid,
		struct xgf_render *r, unsigned long long *out)
{
	HLIST_HEAD(rt_head);	/* normal sectors */
	HLIST_HEAD(sp_head);	/* special (sub) sectors */
	struct xgf_render_sector *s;
	struct xgf_runtime_sect *it;
	struct hlist_node *n;
	unsigned long long run = 0, dq = 0, qq = 0, sp_sub_t = 0, tmp;
	int normal = 0, special = 0;
	bool have_spid_dep = false;

	xgf_ops_lockprove(ops, "xgf_run_time_cal");

	if (hlist_empty(&r->sector_head)) {
		xgf_q2q_time_cal(ops, r, &run, &dq, &qq);
		xgf_trace("xgf ko no r_sects r:%d", rpid);
		goto fin;
	}

	hlist_for_each_entry(s, &r->sector_head, hlist) {
		if (!s->counted || s->special_rs == -1)
			continue;
		if (s->special_rs == 1)
			special++;
		else
			normal++;
		xgf_rt_merge_add(&rt_head, s->head_ts, s->tail_ts);
	}
	hlist_for_each_entry(s, &r->sector_head, hlist) {
		if (!s->counted || s->special_rs != -1)
			continue;
		xgf_rt_merge_add(&sp_head, s->head_ts, s->tail_ts);
	}

	hlist_for_each_entry_safe(it, n, &rt_head, hlist) {
		unsigned long long st = it->start_ts, ed = it->end_ts;

		if (st <= ed && ed - st) {
			if (*xgf_ex_sub == 1) {
				dq += xgf_sub_overlap(&r->deque.start_ts,
						      &r->deque.end_ts, st, ed);
				qq += xgf_sub_overlap(&r->queue.start_ts,
						      &r->queue.end_ts, st, ed);
			}
		}
		run += ed - st;
		if (*xgf_sp_sub == 1) {
			struct xgf_runtime_sect *sp;

			hlist_for_each_entry(sp, &sp_head, hlist)
				sp_sub_t += xgf_sub_overlap(&sp->start_ts,
							    &sp->end_ts, st, ed);
		}
		hlist_del(&it->hlist);
		xgf_free(it, XGF_RUNTIME_SECT);
	}
	hlist_for_each_entry_safe(it, n, &sp_head, hlist) {
		hlist_del(&it->hlist);
		xgf_free(it, XGF_RUNTIME_SECT);
	}

	if (r->spid)
		have_spid_dep = ops->get_dep(r->spid, r, INNER_DEPS, 0) != NULL;
	if (!normal || (!special && have_spid_dep && r->spid &&
			*xgf_sp_sub != 1)) {
		xgf_q2q_time_cal(ops, r, &run, &dq, &qq);
		if (!normal)
			xgf_trace("xgf ko no normal r_sects r:%d", rpid);
		else
			xgf_trace("xgf ko no sp r_sects has spid:%d r:%d",
				  r->spid, rpid);
	}
fin:
	xgf_trace("xgf ko r:%d run_t:%llu, s_deque_t:%llu, s_queue_t:%llu",
		  rpid, run, dq, qq);
	tmp = dq + qq;
	if (tmp < run) {
		if (*xgf_ex_sub != 1)
			tmp = 0;
		run -= tmp;
	}
	if (*xgf_sp_sub == 1) {
		xgf_trace("xgf ko raw runtime : %llu and sub time : %llu",
			  run, sp_sub_t);
		run -= sp_sub_t;
	}
	*out = run;
	return 0;
}

/* ---- main estimator ---- */

static void xgf_update_curr_index(const struct xgf_ops *ops,
		struct xgf_render *r, unsigned long long ts, int *err)
{
	unsigned long long curr_ts, diff;
	int idx, cur;

	xgf_ops_lockprove(ops, "xgf_update_curr_index");
	idx = xgf_atomic_read(xgf_event_index);

	if (!xgf_trace_enable) {
		xgf_trace_enable = 1;
		xgf_trace("xgf%s render|%d|anchorage at index:%d",
			  ops->is_xgf ? "" : "f", r->render, idx);
		xgf_trace_enable = 0;
	} else {
		xgf_trace("xgf%s render|%d|anchorage at index:%d",
			  ops->is_xgf ? "" : "f", r->render, idx);
	}

	cur = idx ? idx - 1 : XGF_EV_MAX - 1;
	if ((unsigned int)cur >> 15) {
		*err = XGF_BUFFER_ERR;
		return;
	}
	curr_ts = xgf_event_data[cur].ts;
	r->curr_index = cur;
	r->curr_ts = curr_ts;

	if (ts && ts <= curr_ts && curr_ts - ts > 500000) {
		int i = cur;

		diff = curr_ts - ts;
		if (ts < curr_ts) {
			while (1) {
				int cand = i < 4 ? 0x1fff : (i >> 2) - 1;
				unsigned long long t = xgf_event_data[cand << 2].ts;

				if (curr_ts < t)
					break;
				if (t <= ts)
					break;
				if (t < curr_ts && curr_ts - t > 100000000)
					break;
				i = cand << 2;
			}
		}
		curr_ts = xgf_event_data[i].ts;
		if (curr_ts < ts || curr_ts == ts)
			xgf_trace("xgf ko qs ts diff:%llu > buffer overwrite", diff);
		else
			xgf_trace("xgf ko qs ts diff:%llu > %llu", diff,
				  curr_ts - ts);
		r->curr_index = i;
		r->curr_ts = curr_ts;
	}
}

static bool xgf_buffer_overwritten(const struct xgf_ops *ops,
				   struct xgf_render *r)
{
	xgf_ops_lockprove(ops, "xgf_buffer_overwritten");
	return !((unsigned int)r->prev_index >> 15 == 0 &&
		 r->prev_ts == xgf_event_data[r->prev_index].ts);
}

static void xgf_update_deps_list(const struct xgf_ops *ops,
				 struct xgf_render *r)
{
	struct rb_node *rb;
	int frame = ops->dep_frames_mod(r, PREVI_DEPS);

	xgf_ops_lockprove(ops, "xgf_update_deps_list");

	rb = rb_first(&r->prev_deps_list);
	while (rb) {
		struct xgf_dep *d;

		for (;;) {
			d = rb_entry(rb, struct xgf_dep, rb_node);
			if (d->frame_idx == frame)
				break;
			rb = rb_next(rb);
			if (!rb)
				goto copy;
		}
		rb_erase(rb, &r->prev_deps_list);
		xgf_free(d, XGF_DEP);
		rb = rb_first(&r->prev_deps_list);
	}
copy:
	for (rb = rb_first(&r->out_deps_list); rb; rb = rb_next(rb)) {
		struct xgf_dep *o = rb_entry(rb, struct xgf_dep, rb_node);
		struct xgf_dep *d = ops->get_dep(o->tid, r, PREVI_DEPS, 0);

		if (d)
			d->frame_idx = frame;
		else
			ops->get_dep(o->tid, r, PREVI_DEPS, 1);
	}
	ops->clean_deps(r, OUTER_DEPS);
	xgf_ops_lockprove(ops, "xgf_make_deps_list");
	for (rb = rb_first(&r->deps_list); rb; rb = rb_next(rb)) {
		struct xgf_dep *d = rb_entry(rb, struct xgf_dep, rb_node);

		ops->get_dep(d->tid, r, OUTER_DEPS, 1);
	}
}

static int __do_est_runtime(const struct xgf_ops *ops, pid_t rpid,
		struct xgf_render *r, unsigned long long *runtime,
		unsigned long long ts)
{
	unsigned long long curr_ts;
	int err = 0, ret = 0, normal_tail, p;

	xgf_ops_lockprove(ops, "__do_est_runtime");
	r->u_wake_r = 0;

	xgf_update_curr_index(ops, r, ts, &err);
	if (err)
		return err;

	if (xgf_buffer_overwritten(ops, r))
		return XGF_BUFFER_OW;

	if (r->prev_index == r->curr_index ||
	    ((unsigned int)(r->curr_index | r->prev_index) >> 15)) {
		return XGF_BUFFER_ZERO;
	} else if (r->curr_index <= r->prev_index) {
		r->event_count = r->curr_index - r->prev_index + XGF_EV_MAX + 1;
	} else {
		r->event_count = r->curr_index - r->prev_index + 1;
	}
	if (!r->event_count)
		return XGF_BUFFER_ZERO;

	ops->clean_deps(r, INNER_DEPS);
	xgf_ops_lockprove(ops, "xgf_path_determizer");

	curr_ts = xgf_event_data[r->curr_index].ts;
	normal_tail = r->event_count > 0 ? r->event_count - 1 : 0;
	xgf_trace("xgf%s ko pd r:%d c:%d", ops->is_xgf ? "" : "f", rpid,
		  r->event_count);

	for (p = r->event_count; p >= 0; p--) {
		const struct xgf_trace_event *e;
		int i = xgf_ev_idx(r, p);

		if (i < 0)
			return XGF_DEP_LIST_ERR;
		e = &xgf_event_data[i];
		if (curr_ts < e->ts)
			return XGF_BUFFER_OW;

		if ((e->event == SCHED_SWITCH && e->pid == rpid && !e->note) ||
		    (e->event == SCHED_WAKEUP && e->pid == rpid)) {
			ret = xgf_render_sectors_gen(ops, rpid, r, e, p,
						     normal_tail, curr_ts);
			if (ret < 0)
				return XGF_DEP_LIST_ERR;
		}

		if (r->spid) {
			if (e->pid == r->spid &&
			    ((e->event == SCHED_SWITCH && !e->note) ||
			     e->event == SCHED_WAKEUP) &&
			    *xgf_sp_sub != 1) {
				ret = xgf_sp_render_sectors_gen(ops, r->spid, r, e, p,
						normal_tail, curr_ts, 1, 0);
				if (ret < 0)
					return XGF_DEP_LIST_ERR;
			}
		}

		if (e->event == SCHED_WAKEUP) {
			ret = xgf_update_render_sectors(ops, r, e, p, curr_ts);
			if (ret < 0)
				return XGF_DEP_LIST_ERR;
		}

		if (r->spid && *xgf_sp_sub == 1 && e->pid == r->spid &&
		    ((e->event == SCHED_SWITCH && !e->note) ||
		     e->event == SCHED_WAKEUP)) {
			ret = xgf_sp_render_sectors_gen(ops, r->spid, r, e, p,
					normal_tail, curr_ts, 0, 0);
			if (ret < 0)
				return XGF_DEP_LIST_ERR;
		}

		if (!p) {
			xgf_last_update_render_sectors(ops, r, false);
			if (r->spid)
				xgf_last_update_render_sectors(ops, r, true);
		}
	}

	xgf_ops_lockprove(ops, "xgf_q2q_time_cal");
	xgf_run_time_cal(ops, rpid, r, runtime);

	if (ops->is_xgf)
		xgf_hw_events_update(rpid, r);
	if (xgf_buffer_overwritten(ops, r))
		return XGF_BUFFER_OW;

	xgf_update_deps_list(ops, r);
	return XGF_SLPTIME_OK;
}

static int xgf_do_est(const struct xgf_ops *ops, pid_t rpid,
		      struct xgf_render *r, unsigned long long *runtime,
		      unsigned long long ts)
{
	int ret;

	if (r->render && r->render != rpid) {
		xgf_trace("%s: %d's renderThrd=%d => %d\n",
			  ops->is_xgf ? "xgf_est_runtime" : "xgff_est_runtime",
			  r->parent, r->render, rpid);
		return -EAGAIN;
	}

	ret = __do_est_runtime(ops, rpid, r, runtime, ts);

	xgf_ops_lockprove(ops, "xgf_update_prev_index");
	r->prev_index = r->curr_index;
	r->prev_ts = r->curr_ts;

	xgf_ops_lockprove(ops, "xgf_increase_frame_count");
	if (r->frame_count == INT_MAX) {
		r->frame_count = 0;
		r->u_wake_r_count = 0;
	} else {
		r->frame_count++;
	}
	if (r->u_wake_r) {
		xgf_ops_lockprove(ops, "xgf_increase_u_wake_r_count");
		r->u_wake_r_count = r->u_wake_r_count == INT_MAX ?
				0 : r->u_wake_r_count + 1;
	}
	return ret;
}

static const struct xgf_ops xgf_default_ops = {
	.get_dep = xgf_get_dep,
	.clean_deps = xgf_clean_deps_list,
	.dep_frames_mod = xgf_dep_frames_mod,
	.is_xgf = true,
};

static const struct xgf_ops xgff_default_ops = {
	.get_dep = xgff_get_dep,
	.clean_deps = xgff_clean_deps_list,
	.dep_frames_mod = xgff_dep_frames_mod,
	.is_xgf = false,
};

int xgf_est_runtime(pid_t r_pid, struct xgf_render *render,
		    unsigned long long *runtime, unsigned long long ts)
{
	xgf_lockprove("xgf_est_runtime");
	return xgf_do_est(&xgf_default_ops, r_pid, render, runtime, ts);
}

int xgff_est_runtime(pid_t r_pid, struct xgf_render *render,
		     unsigned long long *runtime, unsigned long long ts)
{
	return xgf_do_est(&xgff_default_ops, r_pid, render, runtime, ts);
}

int xgff_update_start_prev_index(struct xgf_render *render)
{
	int idx = xgf_atomic_read(xgf_event_index);
	int cur = idx ? idx - 1 : XGF_EV_MAX - 1;
	bool ok = (unsigned int)cur >> 15 == 0;

	if (ok) {
		render->prev_index = cur;
		render->prev_ts = xgf_event_data[cur].ts;
	}
	return ok;
}
