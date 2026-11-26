// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion performance utilization monitor.
 *
 * A delayed work runs every kmonitor_delay ms and dumps the five busiest
 * processes, the per-CPU usage and the system wide user/system/iowait/irq/idle
 * split to the kernel log.
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/cpumask.h>
#include <linux/kernel_stat.h>
#include <linux/rtc.h>
#include <linux/sched.h>
#include <linux/sched/cputime.h>
#include <linux/sched/signal.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/tick.h>
#include <linux/time.h>
#include <linux/timekeeping.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#define TRAN_PERF_MAX_PID	0x8000
#define TRAN_PERF_TOP_NUM	5
#define TRAN_PERF_CPUSTAT_NUM	10
#define TRAN_PERF_MAX_CPU	8

struct tran_perf_monitor {
	struct delayed_work dwork;
	u64 *pid_total;				/* last cputime per pid (ns) */
	u64 *pid_delta;				/* cputime delta per pid (ns) */
	int *pid_list;				/* pids with a non-zero delta */
	u64 cpustat[TRAN_PERF_CPUSTAT_NUM];	/* previous all-cpu stat */
	struct task_struct **pid_task;
	int top[TRAN_PERF_TOP_NUM];
	int reserved;
};

static struct workqueue_struct *tran_perf_monitor_wq;
static int tran_util_delay_time_ms = 10000;
module_param_named(kmonitor_delay, tran_util_delay_time_ms, int, 0664);

static int check_top_malloc(struct tran_perf_monitor *m)
{
	if (m->pid_task) {
		if (m->pid_delta && m->pid_list && m->pid_total)
			return 1;
		vfree(m->pid_task);
		m->pid_task = NULL;
	}
	if (m->pid_delta) {
		vfree(m->pid_delta);
		m->pid_delta = NULL;
	}
	if (m->pid_list) {
		vfree(m->pid_list);
		m->pid_list = NULL;
	}
	if (m->pid_total) {
		vfree(m->pid_total);
		m->pid_total = NULL;
	}
	return 0;
}

/* sums the kernel cpustat of all possible CPUs, in USER_HZ units */
static void get_all_cpustat(u64 *out)
{
	u64 sum[TRAN_PERF_CPUSTAT_NUM] = {};
	int cpu, i;

	if (!out)
		return;

	for_each_possible_cpu(cpu) {
		u64 *cs = kcpustat_cpu(cpu).cpustat;
		u64 idle, iowait;

		idle = -1ULL;
		if (cpu_online(cpu)) {
			idle = get_cpu_idle_time_us(cpu, NULL);
			if (idle != -1ULL)
				idle *= NSEC_PER_USEC;
		}
		if (idle == -1ULL)
			idle = cs[CPUTIME_IDLE];

		iowait = -1ULL;
		if (cpu_online(cpu)) {
			iowait = get_cpu_iowait_time_us(cpu, NULL);
			if (iowait != -1ULL)
				iowait *= NSEC_PER_USEC;
		}
		if (iowait == -1ULL)
			iowait = cs[CPUTIME_IOWAIT];

		for (i = 0; i < TRAN_PERF_CPUSTAT_NUM; i++) {
			if (i == CPUTIME_IDLE)
				sum[i] += idle;
			else if (i == CPUTIME_IOWAIT)
				sum[i] += iowait;
			else
				sum[i] += cs[i];
		}
	}

	for (i = 0; i < TRAN_PERF_CPUSTAT_NUM; i++)
		out[i] = nsec_to_clock_t(sum[i]);
}

static void tran_perf_get_comm(struct tran_perf_monitor *m, int pid, char *name)
{
	struct task_struct *p;

	rcu_read_lock();
	for_each_process(p) {
		if (p->pid == pid) {
			strcpy(name, m->pid_task[pid]->comm);
			rcu_read_unlock();
			return;
		}
	}
	rcu_read_unlock();
	strcpy(name, "NULL");
}

static void tran_perf_show_top(struct tran_perf_monitor *m)
{
	char name[TRAN_PERF_TOP_NUM][TASK_COMM_LEN + 8] = {};
	u64 usage;
	int i;

	printk(KERN_INFO "[K]     Usage          PID        %20s          Total:%d(ms)*%d\n",
	       "Name", tran_util_delay_time_ms, num_online_cpus());

	for (i = 0; i < TRAN_PERF_TOP_NUM; i++)
		tran_perf_get_comm(m, m->top[i], name[i]);

	for (i = 0; i < TRAN_PERF_TOP_NUM; i++) {
		u64 delta = m->pid_delta[m->top[i]];

		usage = 0;
		if ((u64)tran_util_delay_time_ms)
			usage = delta / (u64)tran_util_delay_time_ms;
		printk(KERN_INFO "[K] %8llu%%        %5d        %20s          %11llu(ns)\n",
		       usage / 10000, m->top[i], name[i], delta);
	}
}

static void tran_perf_show_cpus(void)
{
	static u64 cpustat_bak[TRAN_PERF_MAX_CPU][2];	/* total, busy */
	u64 usage[TRAN_PERF_MAX_CPU] = {};
	int cpu;

	for_each_possible_cpu(cpu) {
		u64 *cs = kcpustat_cpu(cpu).cpustat;
		u64 idle, iowait, total = 0, total_clk, busy_clk, dt;
		int i;

		idle = -1ULL;
		if (cpu_online(cpu)) {
			idle = get_cpu_idle_time_us(cpu, NULL);
			if (idle != -1ULL)
				idle *= NSEC_PER_USEC;
		}
		if (idle == -1ULL)
			idle = cs[CPUTIME_IDLE];

		iowait = -1ULL;
		if (cpu_online(cpu)) {
			iowait = get_cpu_iowait_time_us(cpu, NULL);
			if (iowait != -1ULL)
				iowait *= NSEC_PER_USEC;
		}
		if (iowait == -1ULL)
			iowait = cs[CPUTIME_IOWAIT];

		for (i = 0; i < TRAN_PERF_CPUSTAT_NUM; i++) {
			if (i == CPUTIME_IDLE)
				total += idle;
			else if (i == CPUTIME_IOWAIT)
				total += iowait;
			else
				total += cs[i];
		}

		total_clk = nsec_to_clock_t(total);
		busy_clk = nsec_to_clock_t(total - idle);

		if (cpu >= TRAN_PERF_MAX_CPU)
			BUG();

		dt = total_clk - cpustat_bak[cpu][0];
		usage[cpu] = 0;
		if (dt) {
			dt &= 0xffffffff;
			if (dt)
				usage[cpu] = (busy_clk - cpustat_bak[cpu][1]) * 100 / dt;
		}
		cpustat_bak[cpu][0] = total_clk;
		cpustat_bak[cpu][1] = busy_clk;
	}

	printk(KERN_INFO "[K]  Cpus Usage [%2llu], [%2llu], [%2llu], [%2llu], [%2llu] [%2llu], [%2llu], [%2llu]\n",
	       usage[0], usage[1], usage[2], usage[3], usage[4], usage[5],
	       usage[6], usage[7]);
}

static void tran_perf_show_total(struct tran_perf_monitor *m)
{
	u64 c[TRAN_PERF_CPUSTAT_NUM];
	s64 user, sys, iowait, irq, idle;
	u64 total;

	get_all_cpustat(c);

	user = (c[0] + c[1]) - m->cpustat[0] - m->cpustat[1];
	sys = c[2] - m->cpustat[2];
	iowait = c[6] - m->cpustat[6];
	idle = 0;
	if (m->cpustat[5] <= c[5])
		idle = c[5] - m->cpustat[5];
	irq = (c[3] + c[4]) - m->cpustat[4] - m->cpustat[3];
	idle = ((idle + c[7] + c[8]) - m->cpustat[7]) - m->cpustat[8];

	total = sys + user + iowait + irq + idle;
	if (total)
		printk(KERN_INFO "[K]  user[%02d],system[%02d],iowait[%02d],irq[%02d],idle[%02d]\n",
		       (int)(((u64)user * 100) / total),
		       (int)(((u64)sys * 100) / total),
		       (int)(((u64)iowait * 100) / total),
		       (int)(((u64)irq * 100) / total),
		       (int)(((u64)idle * 100) / total));

	memcpy(m->cpustat, c, sizeof(c));
}

static void tran_perf_collect(struct tran_perf_monitor *m)
{
	struct task_struct *p;
	u64 thresh;
	int nr = 0;
	int i, k;

	memset(m->pid_delta, 0, TRAN_PERF_MAX_PID * sizeof(u64));
	memset(m->pid_task, 0, TRAN_PERF_MAX_PID * sizeof(void *));
	memset(m->pid_list, 0, TRAN_PERF_MAX_PID * sizeof(int));

	rcu_read_lock();
	for_each_process(p) {
		u64 utime = 0, stime = 0, total, delta;
		int pid = p->pid;

		thread_group_cputime_adjusted(p, &utime, &stime);
		if (pid >= TRAN_PERF_MAX_PID)
			continue;

		total = utime + stime;
		delta = total - m->pid_total[pid];
		if (total < m->pid_total[pid]) {
			printk("[K] pid: %d   new: %llu - old: %llu = %llu\n", pid,
			       total, m->pid_total[pid], delta);
			delta = total;
		}
		m->pid_delta[pid] = delta;
		m->pid_total[pid] = total;
		m->pid_task[pid] = p;
	}
	rcu_read_unlock();

	for (i = 0; i < TRAN_PERF_MAX_PID; i++)
		if (m->pid_delta[i])
			m->pid_list[nr++] = i;

	thresh = ((u64)(long)tran_util_delay_time_ms * num_online_cpus() *
		  1000000) | 1;

	for (k = 0; k < TRAN_PERF_TOP_NUM; k++) {
		int best = 0;

		m->top[k] = 0;
		for (i = 0; i < nr; i++) {
			int pid = m->pid_list[i], j;
			u64 d;

			for (j = 0; j < k; j++)
				if (m->top[j] == pid)
					break;
			if (j < k)
				continue;

			d = m->pid_delta[pid];
			if (d < thresh && m->pid_delta[best] < d) {
				m->top[k] = pid;
				best = pid;
			}
		}
	}
}

static void tran_perf_monitor_work_func(struct work_struct *work)
{
	struct tran_perf_monitor *m =
		container_of(to_delayed_work(work), struct tran_perf_monitor, dwork);
	struct timespec64 ts = {};
	struct rtc_time tm = {};

	if (!tran_perf_monitor_wq) {
		printk(KERN_INFO "[K] tran_perf_monitor_wq is unavaliable.\n");
		return;
	}

	queue_delayed_work(tran_perf_monitor_wq, &m->dwork,
			   msecs_to_jiffies(tran_util_delay_time_ms));
	ktime_get_real_ts64(&ts);
	rtc_time64_to_tm(ts.tv_sec - sys_tz.tz_minuteswest * 60, &tm);

	if (check_top_malloc(m))
		tran_perf_collect(m);

	printk(KERN_INFO "[K][Perf] TRAN Perf Statistic start (%02d-%02d %02d:%02d:%02d)\n",
	       tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);

	if (check_top_malloc(m))
		tran_perf_show_top(m);

	tran_perf_show_cpus();
	tran_perf_show_total(m);

	printk(KERN_INFO "[K][Perf] TRAN Perf Statistic done\n");
}

static int __init tran_cpu_monitor_init(void)
{
	struct tran_perf_monitor *m;

	printk("tran_cpu_monitor_init");

	if (!tran_perf_monitor_wq) {
		tran_perf_monitor_wq = alloc_workqueue("%s", WQ_MEM_RECLAIM, 1,
						       "tran_perf_monitor_wq");
		if (!tran_perf_monitor_wq)
			return 0;
	}
	printk(KERN_INFO "[K] Success to create tran_perf_monitor_wq (0x%p).\n",
	       tran_perf_monitor_wq);

	m = vzalloc(sizeof(*m));
	if (!m) {
		flush_workqueue(tran_perf_monitor_wq);
		destroy_workqueue(tran_perf_monitor_wq);
		return 0;
	}

	m->pid_total = vmalloc(TRAN_PERF_MAX_PID * sizeof(u64));
	m->pid_delta = vmalloc(TRAN_PERF_MAX_PID * sizeof(u64));
	m->pid_task = vmalloc(TRAN_PERF_MAX_PID * sizeof(void *));
	m->pid_list = vmalloc(TRAN_PERF_MAX_PID * sizeof(int));

	if (check_top_malloc(m)) {
		memset(m->pid_total, 0, TRAN_PERF_MAX_PID * sizeof(u64));
		memset(m->pid_delta, 0, TRAN_PERF_MAX_PID * sizeof(u64));
		memset(m->pid_task, 0, TRAN_PERF_MAX_PID * sizeof(void *));
		memset(m->pid_list, 0, TRAN_PERF_MAX_PID * sizeof(int));
		get_all_cpustat(m->cpustat);
		INIT_DELAYED_WORK(&m->dwork, tran_perf_monitor_work_func);
		queue_delayed_work(tran_perf_monitor_wq, &m->dwork,
				   msecs_to_jiffies(tran_util_delay_time_ms));
	}
	return 0;
}

static void __exit tran_cpu_monitor_exit(void)
{
	printk("tran_cpu_monitor_exit");
}

module_init(tran_cpu_monitor_init);
module_exit(tran_cpu_monitor_exit);
MODULE_LICENSE("GPL");
