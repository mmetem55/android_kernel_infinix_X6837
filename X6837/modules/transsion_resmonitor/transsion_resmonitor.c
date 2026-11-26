// SPDX-License-Identifier: GPL-2.0
/*
 * RLK ResourceMonitor driver (Transsion / Reallytek).
 *
 * A kernel thread samples per-process CPU time and per-CPU statistics every
 * profile_second seconds into a ring of 10 snapshots. The results are shown
 * under /proc/resource_monitor/:
 *   core_time     - /proc/stat style cpu lines in USER_HZ
 *   cpu_info      - top-20 processes + per-core usage since "count" samples ago
 *   cpu_info_lite - one line system wide usage
 *   mem_info      - per-process memory usage
 *   pid_adj       - oom_score_adj of the pid written to find_pid_adj
 *   batt_id       - placeholder battery id
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/cpumask.h>
#include <linux/cred.h>
#include <linux/delay.h>
#include <linux/kernel_stat.h>
#include <linux/kthread.h>
#include <linux/mm.h>
#include <linux/mutex.h>
#include <linux/oom.h>
#include <linux/proc_fs.h>
#include <linux/rtc.h>
#include <linux/sched.h>
#include <linux/sched/cputime.h>
#include <linux/sched/signal.h>
#include <linux/sched/task.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/tick.h>
#include <linux/timekeeping.h>
#include <linux/vmalloc.h>

#define RLK_MAX_PID		0x8000
#define RLK_MAX_CPU		16
#define RLK_SNAPSHOTS		10
#define RLK_TOP_CPU		20
#define RLK_NSTAT		10
#define RLK_NATIVE_UID		0x417

/* kernel_cpustat indexes, same layout as the per-snapshot arrays */
enum {
	RS_USER, RS_NICE, RS_SYSTEM, RS_SOFTIRQ, RS_IRQ,
	RS_IDLE, RS_IOWAIT, RS_STEAL, RS_GUEST, RS_GUEST_NICE,
};

struct rlk_pid_cpu {		/* 0x20 bytes */
	int pid;
	int uid;
	char name[TASK_COMM_LEN];
	u64 cputime;
};

struct rlk_cpu_stats {		/* 0x570 bytes */
	struct timespec64 ts;
	struct rlk_pid_cpu *pids;		/* RLK_MAX_PID entries */
	u64 total[RLK_NSTAT];
	u64 cpu[RLK_MAX_CPU][RLK_NSTAT];
	int gpu_freq;
	int gpu_load;
};

struct rlk_kernel_cpu {
	struct rlk_cpu_stats stats[RLK_SNAPSHOTS];
	int cur;
	int start;
	spinlock_t lock;
};

struct rlk_pid_mem {		/* 0x38 bytes */
	int pid;
	int uid;
	int adj;
	char name[TASK_COMM_LEN];
	u64 total_vm;
	u64 resident;
	u64 shared;
};

static int PROFILE_SECOND = 6;
static int count = 10;
static int ignore_cpu_count;
static int find_pid_adj;
static char ignore_native = 1;

module_param_named(profile_second, PROFILE_SECOND, int, 0644);
module_param(count, int, 0644);
module_param(ignore_cpu_count, int, 0644);
module_param(find_pid_adj, int, 0644);

static struct proc_dir_entry *rlk_monitor_parent;
static struct task_struct *resource_monitor;
static struct rlk_kernel_cpu *rlk_kernel_cpu;
static struct rlk_cpu_stats *curr_cpu_stats;
static struct rlk_cpu_stats *calc_cpu_stats;
static int *proc_cpu_pid;
static int *proc_mem_pid;
static struct rlk_pid_cpu *pid_cpu;
static struct rlk_pid_mem *mem_arrays;
static DEFINE_MUTEX(is_saving_proc_info);
static DEFINE_MUTEX(is_showing_cpu_info);

static u64 rs_cpu_idle(int cpu, u64 *cs)
{
	u64 v = -1ULL;

	if (cpu_online(cpu)) {
		v = get_cpu_idle_time_us(cpu, NULL);
		if (v != -1ULL)
			return v * NSEC_PER_USEC;
	}
	return cs[CPUTIME_IDLE];
}

static u64 rs_cpu_iowait(int cpu, u64 *cs)
{
	u64 v = -1ULL;

	if (cpu_online(cpu)) {
		v = get_cpu_iowait_time_us(cpu, NULL);
		if (v != -1ULL)
			return v * NSEC_PER_USEC;
	}
	return cs[CPUTIME_IOWAIT];
}

static void get_all_cpustat(struct rlk_cpu_stats *s)
{
	int cpu;

	for_each_possible_cpu(cpu) {
		u64 *cs = kcpustat_cpu(cpu).cpustat;
		u64 v[RLK_NSTAT];
		int i;

		if (cpu == RLK_MAX_CPU)
			continue;
		if (cpu > RLK_MAX_CPU)
			BUG();

		v[RS_USER] = nsec_to_clock_t(cs[CPUTIME_USER]);
		v[RS_NICE] = nsec_to_clock_t(cs[CPUTIME_NICE]);
		v[RS_SYSTEM] = nsec_to_clock_t(cs[CPUTIME_SYSTEM]);
		v[RS_SOFTIRQ] = nsec_to_clock_t(cs[CPUTIME_SOFTIRQ]);
		v[RS_IRQ] = nsec_to_clock_t(cs[CPUTIME_IRQ]);
		v[RS_IDLE] = nsec_to_clock_t(rs_cpu_idle(cpu, cs));
		v[RS_IOWAIT] = nsec_to_clock_t(rs_cpu_iowait(cpu, cs));
		v[RS_STEAL] = nsec_to_clock_t(cs[CPUTIME_STEAL]);
		v[RS_GUEST] = nsec_to_clock_t(cs[CPUTIME_GUEST]);
		v[RS_GUEST_NICE] = nsec_to_clock_t(cs[CPUTIME_GUEST_NICE]);

		for (i = 0; i < RLK_NSTAT; i++) {
			s->total[i] += v[i];
			s->cpu[cpu][i] = v[i];
		}
	}
}

static int __maybe_unused get_cpu_info(struct rlk_cpu_stats *s)
{
	get_all_cpustat(s);
	s->gpu_freq = 0;
	s->gpu_load = 0;
	return 0;
}

/* fills *e for task p (caller holds a reference), returns -1 if no cred */
static int get_proc_cpu(struct task_struct *p, struct rlk_pid_cpu *e)
{
	u64 utime = 0, stime = 0;
	const struct cred *cred;

	thread_group_cputime_adjusted(p, &utime, &stime);
	e->pid = p->tgid;
	cred = rcu_dereference(p->cred);
	if (!cred)
		return -1;
	e->uid = __kuid_val(cred->uid);
	strcpy(e->name, p->comm);
	e->cputime = utime + stime;
	return 0;
}

static void rlk_save_kernel_status(void)
{
	struct rlk_cpu_stats *curr = curr_cpu_stats;
	struct rlk_kernel_cpu *k;
	struct task_struct *p;

	mutex_lock(&is_saving_proc_info);
	ktime_get_real_ts64(&curr->ts);

	rcu_read_lock();
	for_each_process(p) {
		if (p->tgid >= RLK_MAX_PID || !p->stack || !p->signal)
			continue;
		get_task_struct(p);
		if (!get_proc_cpu(p, pid_cpu))
			curr->pids[p->tgid] = *pid_cpu;
		put_task_struct(p);
	}
	rcu_read_unlock();

	get_all_cpustat(curr);
	curr->gpu_freq = 0;
	curr->gpu_load = 0;
	mutex_unlock(&is_saving_proc_info);

	k = rlk_kernel_cpu;
	if (k) {
		unsigned long flags;
		struct rlk_cpu_stats *slot;
		int cur, next, start;

		spin_lock_irqsave(&k->lock, flags);
		cur = k->cur;
		next = (cur + 1) % RLK_SNAPSHOTS;
		slot = &k->stats[next];
		start = k->start;

		slot->ts = curr->ts;
		memcpy(slot->pids, curr->pids, RLK_MAX_PID * sizeof(struct rlk_pid_cpu));
		memcpy(slot->total, curr->total, sizeof(curr->total));
		memcpy(slot->cpu, curr->cpu, sizeof(curr->cpu));
		slot->gpu_freq = curr->gpu_freq;
		slot->gpu_load = curr->gpu_load;

		if (cur == RLK_SNAPSHOTS - 1 || cur < start) {
			k->cur = next;
			k->start = (start + 1) % RLK_SNAPSHOTS;
		} else {
			k->cur = cur + 1;
		}
		spin_unlock_irqrestore(&k->lock, flags);

		memset(curr->pids, 0, RLK_MAX_PID * sizeof(struct rlk_pid_cpu));
		memset(curr->cpu, 0, sizeof(curr->cpu));
		memset(curr->total, 0, sizeof(curr->total));
	}
}

static int rlk_rs_monitor_work_func(void *data)
{
	struct sched_param param = { .sched_priority = 0 };

	sched_setscheduler(current, SCHED_NORMAL, &param);
	msleep(PROFILE_SECOND * 10000);

	while (!kthread_should_stop()) {
		if (PROFILE_SECOND == 0) {
			msleep(1000);
		} else {
			rlk_save_kernel_status();
			msleep(PROFILE_SECOND * 1000);
		}
	}
	return 0;
}

static int show_batteryID(struct seq_file *m, void *v)
{
	seq_printf(m, "Battery ID=%d\n", 0);
	return 0;
}

static int show_battery(struct inode *inode, struct file *file)
{
	return single_open(file, show_batteryID, NULL);
}

static int show_adj_info(struct seq_file *m, void *v)
{
	struct task_struct *t;

	if (!find_pid_adj) {
		seq_puts(m, "1000\n");
		return 0;
	}

	rcu_read_lock();
	t = find_task_by_vpid(find_pid_adj);
	if (!t) {
		seq_puts(m, "1000\n");
		rcu_read_unlock();
	} else {
		rcu_read_unlock();
		seq_printf(m, "%d\n", t->signal->oom_score_adj);
		find_pid_adj = 0;
	}
	return 0;
}

static int show_adj(struct inode *inode, struct file *file)
{
	return single_open(file, show_adj_info, NULL);
}

static int get_pid_meminfo(struct task_struct *p, struct rlk_pid_mem *out)
{
	const struct cred *cred;
	struct mm_struct *mm = p->mm;
	unsigned long file, anon, shmem;
	short adj;
	int uid;

	if ((p->flags & PF_KTHREAD) || !mm || !p->signal)
		return -1;

	adj = p->signal->oom_score_adj;
	out->adj = adj;
	cred = rcu_dereference(p->cred);
	if (!cred)
		return -1;

	uid = __kuid_val(cred->uid);
	out->uid = uid;
	if (ignore_native &&
	    (uid == 0 || (adj == OOM_SCORE_ADJ_MIN && uid != RLK_NATIVE_UID)))
		return 1;

	out->pid = p->tgid;
	strcpy(out->name, p->comm);
	file = max_t(long, get_mm_counter(mm, MM_FILEPAGES), 0);
	anon = max_t(long, get_mm_counter(mm, MM_ANONPAGES), 0);
	shmem = max_t(long, get_mm_counter(mm, MM_SHMEMPAGES), 0);
	out->shared = file;
	out->resident = anon + file + shmem;
	out->total_vm = mm->total_vm;
	return 0;
}

static void show_top_mem_info(struct seq_file *m, struct rlk_pid_mem *arr,
			      int *pids, unsigned int n)
{
	unsigned int i;

	seq_puts(m, "\n==========show top mem info=============== \n");
	seq_puts(m, "Show top process mem info \n");
	seq_puts(m, "\t  PID\t  UID\t  ADJ\t            Name\t      Resident\t     Total_Vm\t      Shared\n");

	for (i = 0; i < n; i++) {
		int pid = pids[i];

		if (pid == 0)
			return;
		if (arr[pid].total_vm) {
			strreplace(arr[pid].name, ' ', '_');
			seq_printf(m, "\t%5ld\t%5d\t%5d\t%16s\t%15lld\t%15lld\t%15lld\n",
				   (long)pid, arr[pid].uid, arr[pid].adj,
				   arr[pid].name, arr[pid].resident << 2,
				   arr[pid].total_vm << 2, arr[pid].shared << 2);
		}
	}
}

/* same as the oom killer's find_lock_task_mm(), which is not exported */
static struct task_struct *rs_find_lock_task_mm(struct task_struct *p)
{
	struct task_struct *t;

	rcu_read_lock();
	for_each_thread(p, t) {
		task_lock(t);
		if (likely(t->mm))
			goto found;
		task_unlock(t);
	}
	t = NULL;
found:
	rcu_read_unlock();
	return t;
}

static int monitor_mem_info(struct seq_file *m, void *v)
{
	struct timespec64 ts = {};
	struct rtc_time tm = {};
	struct task_struct *p, *t;
	int cnt = 0;

	mutex_lock(&is_saving_proc_info);
	ktime_get_real_ts64(&ts);

	rcu_read_lock();
	for_each_process(p) {
		int pid;

		t = rs_find_lock_task_mm(p);
		if (!t)
			continue;
		pid = t->tgid;
		if (pid < RLK_MAX_PID && t->stack) {
			int ret;

			get_task_struct(t);
			ret = get_pid_meminfo(t, &mem_arrays[pid]);
			put_task_struct(t);
			task_unlock(t);
			if (ret == 0 && mem_arrays[pid].total_vm)
				proc_mem_pid[cnt++] = pid;
		} else {
			task_unlock(t);
		}
	}
	rcu_read_unlock();
	mutex_unlock(&is_saving_proc_info);

	seq_printf(m, "pid_cnt is %d\n", cnt);
	rtc_time64_to_tm(ts.tv_sec - sys_tz.tz_minuteswest * 60, &tm);
	seq_printf(m, "Current time is: (%02d-%02d %02d:%02d:%02d)\n",
		   tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
	show_top_mem_info(m, mem_arrays, proc_mem_pid, cnt);
	memset(proc_mem_pid, 0, RLK_MAX_PID * sizeof(int));
	memset(mem_arrays, 0, RLK_MAX_PID * sizeof(struct rlk_pid_mem));
	return 0;
}

static int monitor_mem(struct inode *inode, struct file *file)
{
	return single_open(file, monitor_mem_info, NULL);
}

static int rlk_save_cpu_status(int *pids, struct rlk_cpu_stats *s)
{
	struct task_struct *p;
	int n = 0;

	mutex_lock(&is_saving_proc_info);
	ktime_get_real_ts64(&s->ts);

	rcu_read_lock();
	for_each_process(p) {
		if (p->tgid >= RLK_MAX_PID)
			continue;
		if (!p->stack || !p->signal)
			continue;
		get_task_struct(p);
		if (!get_proc_cpu(p, pid_cpu)) {
			if (pid_cpu->cputime)
				pids[n++] = p->tgid;
			s->pids[p->tgid] = *pid_cpu;
		}
		put_task_struct(p);
	}
	rcu_read_unlock();

	get_all_cpustat(s);
	s->gpu_freq = 0;
	s->gpu_load = 0;
	mutex_unlock(&is_saving_proc_info);
	return n;
}

static void sort_cputime_by_pid(struct rlk_pid_cpu *pids, int *list, int nr,
				int ntop, int *top)
{
	int k, i, j;

	for (k = 0; k < ntop; k++) {
		int best = 0;

		top[k] = 0;
		for (i = 0; i < nr; i++) {
			int pid = list[i];

			for (j = 0; j < k; j++)
				if (top[j] == pid)
					break;
			if (j < k)
				continue;
			if (pids[best].cputime < pids[pid].cputime) {
				top[k] = pid;
				best = pid;
			}
		}
	}
}

static u64 rs_delta(u64 now, u64 old)
{
	return now >= old ? now - old : 0;
}

static void get_calc_cpustat(struct rlk_cpu_stats *s, struct rlk_cpu_stats *old)
{
	int cpu, i;

	for_each_possible_cpu(cpu) {
		if (cpu == RLK_MAX_CPU)
			continue;
		if (cpu > RLK_MAX_CPU)
			BUG();
		for (i = 0; i < RLK_NSTAT; i++)
			s->cpu[cpu][i] = rs_delta(s->cpu[cpu][i], old->cpu[cpu][i]);
	}
	for (i = 0; i < RLK_NSTAT; i++)
		s->total[i] = rs_delta(s->total[i], old->total[i]);
}

static u64 __maybe_unused calculate_cpustat_time(u64 *c)
{
	return c[1] + c[0] + c[2] + c[6] + c[4] + c[3] + c[5] + c[7] + c[8] + c[9];
}

static int calc_cpu_status(struct rlk_cpu_stats *s, struct rlk_cpu_stats *old,
			   int n, int *pids)
{
	int i;

	for (i = 0; i < n; i++) {
		struct rlk_pid_cpu *a = &s->pids[pids[i]];
		struct rlk_pid_cpu *b = &old->pids[pids[i]];

		if (!strcmp(a->name, b->name))
			a->cputime = rs_delta(a->cputime, b->cputime);
	}
	get_calc_cpustat(s, old);
	return 0;
}

static int tran_show_cpu_info(struct seq_file *m, struct rlk_cpu_stats *s,
			      int *top, unsigned int ntop)
{
	u64 percpu[RLK_MAX_CPU] = {};
	u32 total32;
	u64 total, u, sy, iow, irq;
	unsigned int i, ncpu = 0;
	int cpu;

	total = s->total[1] + s->total[0] + s->total[2] + s->total[3] + s->total[4] +
		s->total[5] + s->total[6] + s->total[7] + s->total[8] + s->total[9];
	total32 = total & 0xffffffff;

	seq_puts(m, "\n==========show cpu info=============== \n");
	seq_puts(m, "\nShow top 20 pid's cpu usage info \n");
	seq_puts(m, "\tPID\tUID\t\t           Name\t\t   CPU Time\tCPU Usage\n\n");

	for (i = 0; i < ntop; i++) {
		int pid = top[i];
		struct rlk_pid_cpu *e = &s->pids[pid];

		if (e->cputime) {
			u64 clk = nsec_to_clock_t(e->cputime);
			u64 pct = 0;

			if (total32)
				pct = ((total >> 1) + clk * 100) / total32;
			if (pct <= 100) {
				strreplace(e->name, ' ', '_');
				seq_printf(m, "\t%d\t%d\t\t%15s\t\t%8llu\t%5llu\n",
					   pid, e->uid, e->name, clk, pct);
			}
		}
	}

	for_each_possible_cpu(cpu) {
		u64 *c = s->cpu[cpu];
		u64 busy, all, pct = 0;
		u32 all32;

		if (cpu == RLK_MAX_CPU)
			continue;
		if (cpu > RLK_MAX_CPU - 1)
			BUG();

		busy = c[1] + c[0] + c[2] + c[6] + c[4] + c[3];
		all = busy + c[5] + c[7] + c[8] + c[9];
		if (all) {
			all32 = all & 0xffffffff;
			ncpu++;
			if (all32)
				pct = busy * 100 / all32;
		}
		percpu[cpu] = pct;
	}

	seq_puts(m, "CPU usage per core: ");
	for (i = 0; i < ncpu; i++) {
		if (i >= RLK_MAX_CPU)
			BUG();
		seq_printf(m, "[%llu] ", percpu[i]);
	}
	seq_puts(m, "\n");

	u = sy = iow = irq = 0;
	if (total32) {
		iow = s->total[RS_IOWAIT] * 100 / total32;
		sy = s->total[RS_SYSTEM] * 100 / total32;
		u = (s->total[RS_NICE] + s->total[RS_USER]) * 100 / total32;
		irq = (s->total[RS_SOFTIRQ] + s->total[RS_IRQ]) * 100 / total32;
	}
	seq_printf(m, "CPU usage info: Total_time: %llu User: %llu%%, Sys: %llu%%, IOW: %llu%%, IRQ: %llu%%\n",
		   total, u, sy, iow, irq);
	seq_printf(m, "\n(gpu_freq,gpu_load)\t(%5d,%d)\n", s->gpu_freq, s->gpu_load);
	return 0;
}

static void show_cpu_info_lite(struct seq_file *m, struct rlk_cpu_stats *s)
{
	u64 irq = s->total[RS_IRQ] + s->total[RS_SOFTIRQ];
	u32 total = (u32)(irq + s->total[0] + s->total[1] + s->total[2] +
			  s->total[5] + s->total[6] + s->total[7] +
			  s->total[8] + s->total[9]);
	u64 iow = 0, u = 0, sy = 0, i = 0;

	if (total) {
		iow = s->total[RS_IOWAIT] * 100 / total;
		u = (s->total[RS_USER] + s->total[RS_NICE]) * 100 / total;
		sy = s->total[RS_SYSTEM] * 100 / total;
		i = irq * 100 / total;
	}
	seq_printf(m, "Usr: %llu%%, Sys: %llu%%, IO: %llu%%, IRQ: %llu%%\n",
		   u, sy, iow, i);
}

static struct rlk_cpu_stats *rs_get_history(int *idx)
{
	struct rlk_kernel_cpu *k = rlk_kernel_cpu;
	unsigned long flags;

	spin_lock_irqsave(&k->lock, flags);
	*idx = ((k->cur - count) + RLK_SNAPSHOTS) % RLK_SNAPSHOTS;
	if (*idx > RLK_SNAPSHOTS)
		BUG();
	spin_unlock_irqrestore(&k->lock, flags);
	return &k->stats[*idx];
}

static void rs_reset_stats(struct rlk_cpu_stats *s)
{
	memset(s->pids, 0, RLK_MAX_PID * sizeof(struct rlk_pid_cpu));
	memset(s->cpu, 0, sizeof(s->cpu));
	memset(s->total, 0, sizeof(s->total));
}

static int monitor_cpu_info_lite(struct seq_file *m, void *v)
{
	struct rlk_cpu_stats *hist, *calc = calc_cpu_stats;
	int idx, n;

	if (!rlk_kernel_cpu)
		return 0;

	hist = rs_get_history(&idx);
	mutex_lock(&is_showing_cpu_info);
	ktime_get_real_ts64(&calc->ts);
	n = rlk_save_cpu_status(proc_cpu_pid, calc);
	calc_cpu_status(calc, hist, n, proc_cpu_pid);
	show_cpu_info_lite(m, calc);
	mutex_unlock(&is_showing_cpu_info);
	return 0;
}

static int monitor_cpu_lite(struct inode *inode, struct file *file)
{
	return single_open(file, monitor_cpu_info_lite, NULL);
}

static int monitor_cpu_info(struct seq_file *m, void *v)
{
	struct rlk_cpu_stats *hist, *calc = calc_cpu_stats;
	struct rtc_time from = {}, to = {};
	int top[RLK_TOP_CPU] = {};
	int idx, n;

	if (!rlk_kernel_cpu)
		return 0;

	hist = rs_get_history(&idx);
	mutex_lock(&is_showing_cpu_info);
	ktime_get_real_ts64(&calc->ts);
	n = rlk_save_cpu_status(proc_cpu_pid, calc);
	calc_cpu_status(calc, hist, n, proc_cpu_pid);
	sort_cputime_by_pid(calc->pids, proc_cpu_pid, n, RLK_TOP_CPU, top);

	rtc_time64_to_tm(hist->ts.tv_sec - sys_tz.tz_minuteswest * 60, &from);
	rtc_time64_to_tm(calc->ts.tv_sec - sys_tz.tz_minuteswest * 60, &to);
	seq_puts(m, "Resource Monitor info\n");
	seq_printf(m, "From (%02d-%02d %02d:%02d:%02d)\n", from.tm_mon + 1,
		   from.tm_mday, from.tm_hour, from.tm_min, from.tm_sec);
	seq_printf(m, "To (%02d-%02d %02d:%02d:%02d)\n", to.tm_mon + 1,
		   to.tm_mday, to.tm_hour, to.tm_min, to.tm_sec);
	seq_printf(m, "current total task_struct number is : %d\n", n);
	tran_show_cpu_info(m, calc, top, RLK_TOP_CPU);

	rs_reset_stats(calc);
	memset(proc_cpu_pid, 0, RLK_MAX_PID * sizeof(int));
	memset(pid_cpu, 0, sizeof(*pid_cpu));
	mutex_unlock(&is_showing_cpu_info);
	return 0;
}

static int monitor_cpu(struct inode *inode, struct file *file)
{
	return single_open(file, monitor_cpu_info, NULL);
}

static void show_core_in_us(struct seq_file *m)
{
	u64 t[RLK_NSTAT] = {};
	int cpu;

	for_each_possible_cpu(cpu) {
		u64 *cs = kcpustat_cpu(cpu).cpustat;

		if (cpu == RLK_MAX_CPU)
			continue;
		t[RS_USER] += cs[CPUTIME_USER];
		t[RS_NICE] += cs[CPUTIME_NICE];
		t[RS_SYSTEM] += cs[CPUTIME_SYSTEM];
		t[RS_IDLE] += rs_cpu_idle(cpu, cs);
		t[RS_IOWAIT] += rs_cpu_iowait(cpu, cs);
		t[RS_IRQ] += cs[CPUTIME_IRQ];
		t[RS_SOFTIRQ] += cs[CPUTIME_SOFTIRQ];
		t[RS_STEAL] += cs[CPUTIME_STEAL];
		t[RS_GUEST] += cs[CPUTIME_GUEST];
		t[RS_GUEST_NICE] += cs[CPUTIME_GUEST_NICE];
	}
	seq_puts(m, "cpu ");
	seq_printf(m, "%lld %lld %lld %lld %lld %lld %lld %lld %lld %lld",
		   t[RS_USER], t[RS_NICE], t[RS_SYSTEM], t[RS_IDLE], t[RS_IOWAIT],
		   t[RS_IRQ], t[RS_SOFTIRQ], t[RS_STEAL], t[RS_GUEST],
		   t[RS_GUEST_NICE]);
	seq_putc(m, '\n');

	for_each_online_cpu(cpu) {
		u64 *cs = kcpustat_cpu(cpu).cpustat;

		if (cpu == RLK_MAX_CPU)
			continue;
		seq_printf(m, "cpu%d ", cpu);
		seq_printf(m, "%lld %lld %lld %lld %lld %lld %lld %lld %lld %lld",
			   cs[CPUTIME_USER], cs[CPUTIME_NICE], cs[CPUTIME_SYSTEM],
			   rs_cpu_idle(cpu, cs), rs_cpu_iowait(cpu, cs),
			   cs[CPUTIME_IRQ], cs[CPUTIME_SOFTIRQ], cs[CPUTIME_STEAL],
			   cs[CPUTIME_GUEST], cs[CPUTIME_GUEST_NICE]);
		seq_putc(m, '\n');
	}
}

static int show_core_info(struct seq_file *m, void *v)
{
	show_core_in_us(m);
	return 0;
}

static int show_core(struct inode *inode, struct file *file)
{
	return single_open(file, show_core_info, NULL);
}

#define RLK_PROC_OPS(name, open_fn)			\
static const struct proc_ops name = {			\
	.proc_open	= open_fn,			\
	.proc_read	= seq_read,			\
	.proc_release	= single_release,		\
}

RLK_PROC_OPS(show_core_fops, show_core);
RLK_PROC_OPS(show_cpu_fops, monitor_cpu);
RLK_PROC_OPS(show_cpu_lite_fops, monitor_cpu_lite);
RLK_PROC_OPS(show_mem_fops, monitor_mem);
RLK_PROC_OPS(show_adj_fops, show_adj);
RLK_PROC_OPS(show_battery_fops, show_battery);

static void rs_clear_stats_cpus(struct rlk_cpu_stats *s)
{
	int cpu;

	for_each_possible_cpu(cpu) {
		if (cpu == RLK_MAX_CPU)
			continue;
		if (cpu > RLK_MAX_CPU)
			BUG();
		memset(s->cpu[cpu], 0, sizeof(s->cpu[cpu]));
	}
	memset(s->total, 0, sizeof(s->total));
}

static void rs_init_cpu(void)
{
	int i;

	rlk_kernel_cpu = vzalloc(sizeof(*rlk_kernel_cpu));
	for (i = 0; i < RLK_SNAPSHOTS; i++) {
		struct rlk_cpu_stats *s = &rlk_kernel_cpu->stats[i];

		s->pids = vzalloc(RLK_MAX_PID * sizeof(struct rlk_pid_cpu));
		rs_clear_stats_cpus(s);
	}
	spin_lock_init(&rlk_kernel_cpu->lock);

	curr_cpu_stats = vzalloc(sizeof(*curr_cpu_stats));
	calc_cpu_stats = vzalloc(sizeof(*calc_cpu_stats));
	curr_cpu_stats->pids = vzalloc(RLK_MAX_PID * sizeof(struct rlk_pid_cpu));
	calc_cpu_stats->pids = vzalloc(RLK_MAX_PID * sizeof(struct rlk_pid_cpu));
	rs_clear_stats_cpus(curr_cpu_stats);
	rs_clear_stats_cpus(calc_cpu_stats);

	proc_cpu_pid = vzalloc(RLK_MAX_PID * sizeof(int));
	pid_cpu = vzalloc(sizeof(*pid_cpu));
}

static void rs_init_mem(void)
{
	proc_mem_pid = vzalloc(RLK_MAX_PID * sizeof(int));
	mem_arrays = vzalloc(RLK_MAX_PID * sizeof(struct rlk_pid_mem));
}

static void rs_monitor_thread(void)
{
	struct task_struct *t;

	if (resource_monitor)
		return;

	t = kthread_create_on_node(rlk_rs_monitor_work_func, NULL, NUMA_NO_NODE,
				   "resource_monitor");
	if (IS_ERR(t)) {
		printk(KERN_ERR "[k][Resource Monitor] Failed to start resource monitor thread. ");
		resource_monitor = NULL;
		return;
	}
	wake_up_process(t);
	resource_monitor = t;
}

static void rs_exit_cpu(void)
{
	int i;

	for (i = 0; i < RLK_SNAPSHOTS; i++)
		vfree(rlk_kernel_cpu->stats[i].pids);
	vfree(curr_cpu_stats->pids);
	vfree(calc_cpu_stats->pids);
	vfree(rlk_kernel_cpu);
	vfree(curr_cpu_stats);
	vfree(calc_cpu_stats);
	vfree(proc_cpu_pid);
	vfree(pid_cpu);
}

static void rs_exit_mem(void)
{
	vfree(proc_mem_pid);
	vfree(mem_arrays);
}

static int __init rlk_resource_monitor_init(void)
{
	rlk_monitor_parent = proc_mkdir("resource_monitor", NULL);
	proc_create("core_time", 0, rlk_monitor_parent, &show_core_fops);
	proc_create("cpu_info", 0, rlk_monitor_parent, &show_cpu_fops);
	proc_create("cpu_info_lite", 0, rlk_monitor_parent, &show_cpu_lite_fops);
	proc_create("mem_info", 0, rlk_monitor_parent, &show_mem_fops);
	proc_create("pid_adj", 0, rlk_monitor_parent, &show_adj_fops);
	proc_create("batt_id", 0, rlk_monitor_parent, &show_battery_fops);
	rs_init_cpu();
	rs_init_mem();
	rs_monitor_thread();
	return 0;
}

static void __exit rlk_resource_monitor_exit(void)
{
	if (resource_monitor)
		kthread_stop(resource_monitor);
	remove_proc_entry("resource_monitor", NULL);
	rs_exit_cpu();
	rs_exit_mem();
}

module_init(rlk_resource_monitor_init);
module_exit(rlk_resource_monitor_exit);
MODULE_AUTHOR("yafang.mao@reallytek.com");
MODULE_DESCRIPTION("RLK ResourceMonitor driver");
MODULE_LICENSE("GPL");
