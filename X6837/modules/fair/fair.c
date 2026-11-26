// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion scheduler helper.
 *
 * User space (/proc/tran_sched/{scene,uid,key_tasks}) tells the kernel which
 * scene is running (cold launch / launcher animation) and which tasks are
 * key tasks. During a cold launch the key tasks of the launched app are
 * pinned to the big cores; during launcher animations the launcher UI /
 * RenderThread and SurfaceFlinger / RenderEngine are boosted (FIFO + bind).
 *
 * The helpers are exported so that the scheduler module can consult them.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/sched.h>
#include <linux/sched/rt.h>
#include <uapi/linux/sched/types.h>
#include <linux/cred.h>
#include <linux/cpumask.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/uaccess.h>
#include <linux/string.h>
#include <trace/hooks/vendor_hooks.h>
#include <trace/hooks/sched.h>

#define KEY_TASK_NUM		4
#define KEY_TASK_NAME_LEN	16
#define KEY_TASKS_WRITE_MAX	0x43

enum tran_scene {
	SCENE_NONE,
	SCENE_COLD_LAUNCH,
	/* 2..6 are animation scenes */
};

struct key_task {
	char name[KEY_TASK_NAME_LEN];
	int pid;
};

struct key_task key_task_list[KEY_TASK_NUM];
EXPORT_SYMBOL(key_task_list);
int global_scene;
EXPORT_SYMBOL(global_scene);
int global_uid;
EXPORT_SYMBOL(global_uid);

int g_launcher_ui_thread = -1;
int g_launcher_render_thread = -1;
int g_sf_thread = -1;
int g_render_engine_thread = -1;

static const struct sched_class *lcfr_sched_class;
static const struct sched_class *sfrt_sched_class;

static DEFINE_MUTEX(task_mutex);

static struct proc_dir_entry *d_tran_sched;
static struct proc_dir_entry *scene_node;
static struct proc_dir_entry *uid_node;
static struct proc_dir_entry *key_tasks_node;

/* big cores for the key tasks, in key_task_list order */
static const int key_task_cpu[KEY_TASK_NUM] = { 7, 6, 5, 4 };

int is_cold_launch_key_task(struct task_struct *p);
void tran_select_task_rq_fair(void *unused, struct task_struct *p, int prev_cpu,
			      int sd_flag, int wake_flags, int *target_cpu);
void tran_animation_key_task(struct task_struct *p);
int select_key_tasks_ux_cpu(struct task_struct *p);
bool is_animation_scene(void);
bool is_animation_key_task(struct task_struct *p);
unsigned long to_ratio(unsigned long period, long runtime);
void __setparam_dl(struct task_struct *p, const struct sched_attr *attr);
void set_task_to_fifo_force(int pid);
void set_task_to_normal_force(int pid);
int find_child_by_comm(struct task_struct *p, const char *comm);
void bind_cpu(int pid, unsigned long cpu);
void unbind_cpu(int pid);

static bool is_launcher_comm(const char *comm)
{
	return !strcmp(comm, "ion.XOSLauncher") ||
	       !strcmp(comm, "auncher.upgrade") ||
	       !strcmp(comm, "sion.hilauncher");
}

/* index of the key task slot named like @p, -1 if none */
static int key_task_index(struct task_struct *p)
{
	int i;

	for (i = 0; i < KEY_TASK_NUM; i++)
		if (!strcmp(key_task_list[i].name, p->comm))
			return i;

	return -1;
}

int is_cold_launch_key_task(struct task_struct *p)
{
	int uid = global_uid;
	int idx, i;

	if (global_scene != SCENE_COLD_LAUNCH)
		return 0;

	if (uid != __kuid_val(task_uid(p)))
		return 0;

	for (i = 0; i < KEY_TASK_NUM; i++)
		if (p->pid == key_task_list[i].pid)
			return 1;

	idx = key_task_index(p);
	if (idx < 0)
		return 0;

	key_task_list[idx].pid = p->pid;
	return 1;
}
EXPORT_SYMBOL(is_cold_launch_key_task);

int select_key_tasks_ux_cpu(struct task_struct *p)
{
	int idx = key_task_index(p);
	int cpu;

	if (idx < 0)
		return -1;

	cpu = key_task_cpu[idx];
	if (!cpu_online(cpu))
		cpu = -1;

	return cpu;
}
EXPORT_SYMBOL(select_key_tasks_ux_cpu);

void tran_select_task_rq_fair(void *unused, struct task_struct *p, int prev_cpu,
			      int sd_flag, int wake_flags, int *target_cpu)
{
	if (!is_cold_launch_key_task(p))
		return;

	*target_cpu = select_key_tasks_ux_cpu(p);
}
EXPORT_SYMBOL(tran_select_task_rq_fair);

bool is_animation_scene(void)
{
	return (unsigned int)(global_scene - 2) < 5;
}
EXPORT_SYMBOL(is_animation_scene);

bool is_animation_key_task(struct task_struct *p)
{
	int pid = p->pid;

	return pid == g_launcher_ui_thread || pid == g_launcher_render_thread ||
	       pid == g_sf_thread || pid == g_render_engine_thread;
}
EXPORT_SYMBOL(is_animation_key_task);

int find_child_by_comm(struct task_struct *p, const char *comm)
{
	struct task_struct *child;

	list_for_each_entry(child, &p->children, sibling)
		if (!strcmp(child->comm, comm))
			return child->pid;

	return 0;
}

/* Remember the launcher / SurfaceFlinger key threads on wakeup. */
void tran_animation_key_task(struct task_struct *p)
{
	struct task_struct *child;
	int pid;

	if (!p)
		return;

	pid = p->pid;
	if (pid == p->tgid && is_launcher_comm(p->comm)) {
		list_for_each_entry(child, &p->children, sibling) {
			if (strcmp(child->comm, "RenderThread"))
				continue;
			if (child->pid) {
				g_launcher_ui_thread = pid;
				g_launcher_render_thread = child->pid;
			}
			break;
		}
	} else if (!strcmp(p->comm, "surfaceflinger")) {
		list_for_each_entry(child, &p->children, sibling) {
			if (strcmp(child->comm, "RenderEngine"))
				continue;
			if (child->pid) {
				g_sf_thread = pid;
				g_render_engine_thread = child->pid;
			}
			break;
		}
	}

	if (pid == g_launcher_ui_thread)
		lcfr_sched_class = p->sched_class;
	else if (pid == g_sf_thread)
		sfrt_sched_class = p->sched_class;
}
EXPORT_SYMBOL(tran_animation_key_task);

#define BW_SHIFT	20
#define SCHED_DL_FLAGS	0x10000006 /* RECLAIM | DL_OVERRUN | SUGOV */

unsigned long to_ratio(unsigned long period, long runtime)
{
	if (runtime == -1)
		return 1UL << BW_SHIFT;
	if (period == 0)
		return 0;

	return div64_u64((u64)runtime << BW_SHIFT, period);
}

void __setparam_dl(struct task_struct *p, const struct sched_attr *attr)
{
	struct sched_dl_entity *dl_se = &p->dl;

	dl_se->dl_runtime = attr->sched_runtime;
	dl_se->dl_deadline = attr->sched_deadline;
	dl_se->dl_period = attr->sched_period ?: dl_se->dl_deadline;
	dl_se->flags = attr->sched_flags & SCHED_DL_FLAGS;
	dl_se->dl_bw = to_ratio(dl_se->dl_period, dl_se->dl_runtime);
	dl_se->dl_density = to_ratio(dl_se->dl_deadline, dl_se->dl_runtime);
}

/* FIFO only the launcher main thread and its RenderThread. */
static bool is_boost_target(struct task_struct *p)
{
	if (p->pid == p->tgid && is_launcher_comm(p->comm))
		return true;

	return !strcmp(p->comm, "RenderThread");
}

void set_task_to_fifo_force(int pid)
{
	struct task_struct *p;

	if (pid < 0)
		return;

	rcu_read_lock();
	p = find_task_by_vpid(pid);
	if (p) {
		get_task_struct(p);
		if (is_boost_target(p))
			sched_set_fifo_low(p);
		put_task_struct(p);
	}
	rcu_read_unlock();
}

void set_task_to_normal_force(int pid)
{
	struct task_struct *p;

	if (pid < 0)
		return;

	rcu_read_lock();
	p = find_task_by_vpid(pid);
	if (p) {
		get_task_struct(p);
		if (is_boost_target(p) && (p->policy == SCHED_FIFO || p->policy == SCHED_RR)) {
			mutex_lock(&task_mutex);
			sched_set_normal(p, -10);
			mutex_unlock(&task_mutex);
		}
		put_task_struct(p);
	}
	rcu_read_unlock();
}

void unbind_cpu(int pid)
{
	struct task_struct *p;
	struct cpumask mask;
	int cpu;

	cpumask_clear(&mask);
	for (cpu = 0; cpu < 32; cpu++)
		cpumask_set_cpu(cpu, &mask);

	rcu_read_lock();
	p = find_task_by_vpid(pid);
	if (p) {
		get_task_struct(p);
		set_cpus_allowed_ptr(p, &mask);
		put_task_struct(p);
	}
	rcu_read_unlock();
}

void bind_cpu(int pid, unsigned long cpu)
{
	struct task_struct *p;
	struct cpumask mask;

	cpumask_clear(&mask);
	cpumask_set_cpu(cpu, &mask);

	rcu_read_lock();
	p = find_task_by_vpid(pid);
	if (p) {
		get_task_struct(p);
		set_cpus_allowed_ptr(p, &mask);
		put_task_struct(p);
	}
	rcu_read_unlock();
}

/* ------------------------------------------------------------------ proc */

static ssize_t proc_key_tasks_read(struct file *file, char __user *buf,
				   size_t count, loff_t *ppos)
{
	char tmp[0x44] = {};
	int pos = 0, i;

	for (i = 0; i < KEY_TASK_NUM; i++) {
		if (!strlen(key_task_list[i].name))
			continue;
		pos += scnprintf(tmp + pos, sizeof(tmp) - pos, " %s\n",
				 key_task_list[i].name);
	}

	return simple_read_from_buffer(buf, count, ppos, tmp, pos);
}

static ssize_t proc_key_tasks_write(struct file *file, const char __user *buf,
				    size_t count, loff_t *ppos)
{
	char tmp[KEY_TASKS_WRITE_MAX + 1] = {};
	char *p, *q;
	int i;

	if (count > KEY_TASKS_WRITE_MAX)
		count = KEY_TASKS_WRITE_MAX;

	if (copy_from_user(tmp, buf, count))
		return -EFAULT;
	tmp[count] = '\0';

	memset(key_task_list, 0, sizeof(key_task_list));

	/* "<name0> <name1> <name2> <name3>\n" */
	p = tmp;
	for (i = 0; i < KEY_TASK_NUM && *p && *p != '\n'; i++) {
		size_t len;

		q = p;
		while (*q && *q != ' ' && *q != '\n')
			q++;

		len = min_t(size_t, q - p, KEY_TASK_NAME_LEN - 1);
		memcpy(key_task_list[i].name, p, len);

		p = (*q == ' ') ? q + 1 : q;
	}

	return count;
}

static ssize_t proc_uid_read(struct file *file, char __user *buf,
			     size_t count, loff_t *ppos)
{
	char tmp[0x14] = {};
	int len = snprintf(tmp, sizeof(tmp), "uid=%d\n", global_uid);

	return simple_read_from_buffer(buf, count, ppos, tmp, len);
}

static ssize_t proc_uid_write(struct file *file, const char __user *buf,
			      size_t count, loff_t *ppos)
{
	char tmp[8] = {};
	int val, ret;

	if (count > 7)
		count = 7;

	if (copy_from_user(tmp, buf, count))
		return -EFAULT;
	tmp[count] = '\0';

	ret = kstrtoint(strim(tmp), 10, &val);
	if (ret)
		return ret;

	global_uid = val;
	return count;
}

static ssize_t proc_scene_read(struct file *file, char __user *buf,
			       size_t count, loff_t *ppos)
{
	char tmp[0x14] = {};
	int len = snprintf(tmp, sizeof(tmp), "scene=%d\n", global_scene);

	return simple_read_from_buffer(buf, count, ppos, tmp, len);
}

static ssize_t proc_scene_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	char tmp[8] = {};
	int val, ret;

	if (count > 7)
		count = 7;

	if (copy_from_user(tmp, buf, count))
		return -EFAULT;
	tmp[count] = '\0';

	ret = kstrtoint(strim(tmp), 10, &val);
	if (ret)
		return ret;

	global_scene = val;
	if ((unsigned int)(val - 2) < 2 || val == 6) {
		set_task_to_fifo_force(g_launcher_ui_thread);
		set_task_to_fifo_force(g_launcher_render_thread);
		bind_cpu(g_launcher_ui_thread, 7);
		bind_cpu(g_launcher_render_thread, 7);
		bind_cpu(g_sf_thread, 6);
		bind_cpu(g_render_engine_thread, 6);
	} else if (val == SCENE_NONE) {
		global_uid = 0;
		memset(key_task_list, 0, sizeof(key_task_list));
		set_task_to_normal_force(g_launcher_ui_thread);
		set_task_to_normal_force(g_launcher_render_thread);
		unbind_cpu(g_launcher_ui_thread);
		unbind_cpu(g_launcher_render_thread);
		unbind_cpu(g_sf_thread);
		unbind_cpu(g_render_engine_thread);
	}

	return count;
}

static const struct proc_ops proc_scene_fops = {
	.proc_read	= proc_scene_read,
	.proc_write	= proc_scene_write,
};

static const struct proc_ops proc_uid_fops = {
	.proc_read	= proc_uid_read,
	.proc_write	= proc_uid_write,
};

static const struct proc_ops proc_key_tasks_fops = {
	.proc_read	= proc_key_tasks_read,
	.proc_write	= proc_key_tasks_write,
};

/* ----------------------------------------------------------------- hooks */

static void probe_android_rvh_select_task_boost(void *data, struct task_struct *p)
{
	tran_animation_key_task(p);
}

static int __init tran_sched_init(void)
{
	int ret;

	d_tran_sched = proc_mkdir("tran_sched", NULL);
	if (!d_tran_sched) {
		pr_err("create proc/tran_sched dir failed\n");
		return -ENOMEM;
	}

	scene_node = proc_create("scene", 0666, d_tran_sched, &proc_scene_fops);
	if (!scene_node) {
		pr_err("create proc/tran_sched/scene failed\n");
		ret = -ENOMEM;
		goto err_dir;
	}

	uid_node = proc_create("uid", 0666, d_tran_sched, &proc_uid_fops);
	if (!uid_node) {
		pr_err("create proc/tran_sched/uid failed\n");
		ret = -ENOMEM;
		goto err_scene;
	}

	key_tasks_node = proc_create("key_tasks", 0666, d_tran_sched, &proc_key_tasks_fops);
	if (!key_tasks_node) {
		pr_err("create proc/tran_sched/key_tasks failed\n");
		ret = -ENOMEM;
		goto err_uid;
	}

	ret = register_trace_android_rvh_try_to_wake_up(probe_android_rvh_select_task_boost,
							NULL);
	if (ret) {
		pr_err("tran sched register hooks failed, ret:%d\n", ret);
		proc_remove(key_tasks_node);
		goto err_uid;
	}

	return 0;

err_uid:
	proc_remove(uid_node);
err_scene:
	proc_remove(scene_node);
err_dir:
	proc_remove(d_tran_sched);
	return ret;
}

static void __exit tran_sched_exit(void)
{
	if (key_tasks_node)
		proc_remove(key_tasks_node);
	if (uid_node)
		proc_remove(uid_node);
	if (scene_node)
		proc_remove(scene_node);
	if (d_tran_sched)
		proc_remove(d_tran_sched);
}

module_init(tran_sched_init);
module_exit(tran_sched_exit);
MODULE_AUTHOR("Transsion Inc.");
MODULE_DESCRIPTION("Transsion scheduler");
MODULE_LICENSE("GPL");
