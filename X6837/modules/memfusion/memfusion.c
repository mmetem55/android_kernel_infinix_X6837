// SPDX-License-Identifier: GPL-2.0
/*
 * MemFusion: expand the physical ram memory!
 *
 * Copyright (C) Transsion Inc.
 *
 * Control plane of Transsion's swapfile based memory extension: the
 * /proc/memfusion/ interface, the write accounting that is reported through
 * tranlog and the kprobe used to throttle f2fs writeback for a given task.
 * The per swap device statistics live in struct memfusion_swapfile, which
 * the swap hooks fill in through memfusion_swapfile_register().
 */

#define pr_fmt(fmt) "memfusion: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include <linux/spinlock.h>
#include <linux/kprobes.h>
#include <linux/delay.h>
#include <linux/string.h>
#include <linux/sched.h>

#include "transsion_tranlog.h"
#include "memfusion.h"

#define MEMFUSION_PROC_MODE	0666
#define MEMFUSION_TLOG_ID	0xd96e64c10cULL

/* values owned by the (Transsion) zram driver on the vendor kernel */
int g_swap_kernel_write_enable;
EXPORT_SYMBOL(g_swap_kernel_write_enable);
int g_swap_fwk_write_enable;
EXPORT_SYMBOL(g_swap_fwk_write_enable);
int zram_cold_threlod;
EXPORT_SYMBOL(zram_cold_threlod);

unsigned int g_fwk_cnt;
EXPORT_SYMBOL(g_fwk_cnt);

extern int get_rom_life_time(void);

static struct proc_dir_entry *memfusion_dir;

/* tunables written from user space */
unsigned long swap_size;			/* KB */
char swapsize[8];				/* "x.xx" GB label */
unsigned long total_write_limit_mb;
unsigned int kern_fw_percent;
int average_writen_data_per_day;
int total_writen_data;
int workingset_refault_para;
int mm_users_threshold;
int mm_count_threshold;
int vma_pagefault_offset;
int vma_pamajfault_offset;
int fwk_reclaim_order_pages;

static struct memfusion_swapfile *cold_swap;
static DEFINE_SPINLOCK(cold_swap_lock);

void memfusion_swapfile_register(struct memfusion_swapfile *sf)
{
	spin_lock_init(&sf->lock);
	spin_lock(&cold_swap_lock);
	cold_swap = sf;
	spin_unlock(&cold_swap_lock);
}
EXPORT_SYMBOL(memfusion_swapfile_register);

void memfusion_swapfile_unregister(struct memfusion_swapfile *sf)
{
	spin_lock(&cold_swap_lock);
	if (cold_swap == sf)
		cold_swap = NULL;
	spin_unlock(&cold_swap_lock);
}
EXPORT_SYMBOL(memfusion_swapfile_unregister);

/* the swapfile (as opposed to the zram partition) is the "cold" device */
static struct memfusion_swapfile *memfusion_cold_swap(void)
{
	return memfusion_cold_get();
}

/* ---- swap size label ---- */

void swap_size_lookup(void)
{
	/* upper limit (KB) of each 0.5 GB bucket, starting at 0x67400 */
	static const char * const label[] = {
		"0.50", "1.00", "1.50", "2.00", "2.50", "3.00", "3.50",
		"4.00", "4.50", "5.00", "6.00", "7.00", "8.00", "9.00",
	};
	static const unsigned long limit[] = {
		0xe7400, 0x167400, 0x1e7400, 0x267400, 0x2e7400, 0x367400,
		0x3e7400, 0x467400, 0x4e7400, 0x5e7400, 0x6e7400, 0x7e7400,
		0x8e7400, ULONG_MAX,
	};
	int i;

	memset(swapsize, 0, sizeof(swapsize));
	if (swap_size < 0x67400) {
		pr_err("swap size is out of range: %luKB, please check!\n",
		       swap_size);
		strscpy(swapsize, "0.00", sizeof(swapsize));
		return;
	}
	for (i = 0; i < ARRAY_SIZE(limit); i++) {
		if (swap_size < limit[i]) {
			strscpy(swapsize, label[i], sizeof(swapsize));
			return;
		}
	}
}
EXPORT_SYMBOL(swap_size_lookup);

/* ---- helpers for the proc files ---- */


#define MEMFUSION_INT_FILE(name, var, tag, label)			\
static int name##_show(struct seq_file *m, void *v)			\
{									\
	seq_printf(m, "%s\t%d\n", label, var);				\
	return 0;							\
}									\
static int name##_open(struct inode *inode, struct file *file)		\
{									\
	return single_open(file, name##_show, NULL);			\
}									\
static ssize_t name##_write(struct file *file, const char __user *ubuf,	\
			    size_t count, loff_t *ppos)			\
{									\
	char buf[0x40] = { 0 };						\
	char *s;							\
									\
	if (count >= sizeof(buf))					\
		return count;						\
	if (copy_from_user(buf, ubuf, count))				\
		return -EFAULT;						\
	buf[count] = '\0';						\
	s = strim(buf);							\
	pr_info(tag " is %s\n", s);					\
	if (sscanf(s, "%d", &var) != 1)					\
		return -EINVAL;						\
	return count;							\
}									\
static const struct proc_ops name##_fops = {				\
	.proc_open = name##_open,					\
	.proc_read = seq_read,						\
	.proc_lseek = seq_lseek,					\
	.proc_release = single_release,					\
	.proc_write = name##_write,					\
}

MEMFUSION_INT_FILE(average_writen_data_per_day, average_writen_data_per_day,
		   "average_writen_data_per_day", "average_writen_data_per_day : ");
MEMFUSION_INT_FILE(total_writen_data, total_writen_data,
		   "total_writen_data", "total_writen_data : ");
MEMFUSION_INT_FILE(workingset_refault_para, workingset_refault_para,
		   "workingset_para", "workingset_refault_para : ");
MEMFUSION_INT_FILE(zram_drv_para, zram_cold_threlod, "zram_drv_para",
		   "zram_cold_threlod : ");
MEMFUSION_INT_FILE(fwk_reclaim_order_pages, fwk_reclaim_order_pages,
		   "fwk_reclaim_order_pages", "fwk_reclaim_order_pages : ");

/* two integers, space separated */
#define MEMFUSION_PAIR_FILE(name, var1, var2, label1, label2)		\
static int name##_show(struct seq_file *m, void *v)			\
{									\
	seq_printf(m, "%s\t%d\n", label1, var1);			\
	seq_printf(m, "%s\t%d\n", label2, var2);			\
	return 0;							\
}									\
static int name##_open(struct inode *inode, struct file *file)		\
{									\
	return single_open(file, name##_show, NULL);			\
}									\
static ssize_t name##_write(struct file *file, const char __user *ubuf,	\
			    size_t count, loff_t *ppos)			\
{									\
	char buf[0x40] = { 0 };						\
	char *p = buf, *tok;						\
	int idx = 0;							\
									\
	if (count >= sizeof(buf))					\
		return count;						\
	if (copy_from_user(buf, ubuf, count))				\
		return -EFAULT;						\
	buf[count] = '\0';						\
	pr_info("mm_para is %s\n", strim(buf));				\
	while ((tok = strsep(&p, " ")) && idx < 2) {			\
		pr_info("buf2 is %s\n", tok);				\
		if (sscanf(tok, "%d", idx ? &var2 : &var1) != 1)	\
			return -EINVAL;					\
		idx++;							\
	}								\
	return count;							\
}									\
static const struct proc_ops name##_fops = {				\
	.proc_open = name##_open,					\
	.proc_read = seq_read,						\
	.proc_lseek = seq_lseek,					\
	.proc_release = single_release,					\
	.proc_write = name##_write,					\
}

MEMFUSION_PAIR_FILE(mnt_threthold, mm_users_threshold, mm_count_threshold,
		    "mm_users_threshold : ", "mm_count_threshold : ");
MEMFUSION_PAIR_FILE(vma_para, vma_pagefault_offset, vma_pamajfault_offset,
		    "vma_pagefault_offset : ", "vma_pamajfault_offset : ");

/* ---- swap_write_enable: bit0 kernel, bit1 framework ---- */

static int swap_write_enable_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%d\n", g_swap_kernel_write_enable |
		   (g_swap_fwk_write_enable << 1));
	return 0;
}

static int swap_write_enable_open(struct inode *inode, struct file *file)
{
	return single_open(file, swap_write_enable_show, NULL);
}

static ssize_t swap_write_enable_write(struct file *file,
				       const char __user *ubuf, size_t count,
				       loff_t *ppos)
{
	char buf[4] = { 0 };
	int val = 0;

	if (count >= 4)
		return count;
	if (copy_from_user(buf, ubuf, count)) {
		pr_err("get swaps para failed, please try again!\n");
		return count;
	}
	if (sscanf(buf, "%d", &val) != 1 || val < 0 || val >= 4) {
		pr_err("Wrong arguments!\n");
		return count;
	}
	g_swap_kernel_write_enable = val & 1;
	g_swap_fwk_write_enable = val >> 1;
	pr_err("g_swap_kernel_write_enable = %d, g_swap_fwk_write_enable = %d\n",
	       g_swap_kernel_write_enable, g_swap_fwk_write_enable);
	return count;
}

static const struct proc_ops swap_write_enable_fops = {
	.proc_open = swap_write_enable_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
	.proc_write = swap_write_enable_write,
};

/* ---- swap_size ---- */

static int swap_size_show(struct seq_file *m, void *v)
{
	seq_puts(m, swapsize);
	pr_err("swap_size =%luKB( %luMB)\n", swap_size, swap_size >> 10);
	return 0;
}

static int swap_size_open(struct inode *inode, struct file *file)
{
	return single_open(file, swap_size_show, NULL);
}

static ssize_t swap_size_write(struct file *file, const char __user *ubuf,
			       size_t count, loff_t *ppos)
{
	char buf[8] = { 0 };

	if (count >= 5)
		return count;
	if (copy_from_user(buf, ubuf, count)) {
		pr_err("get swaps para failed, please try again!\n");
		return count;
	}
	buf[4] = '\0';
	memset(swapsize, 0, sizeof(swapsize));
	strncpy(swapsize, buf, 4);
	pr_err("buf = %s, swap_size =%luKB( %luMB)\n", buf, swap_size,
	       swap_size >> 10);
	return count;
}

static const struct proc_ops swap_size_fops = {
	.proc_open = swap_size_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
	.proc_write = swap_size_write,
};

/* ---- swap_write_config: "<limit_mb>,<percent>" ---- */

static int swap_write_config_show(struct seq_file *m, void *v)
{
	seq_printf(m, "total_write_limit_mb = %lu, kern_fw_percent = %u\n",
		   total_write_limit_mb, kern_fw_percent);
	return 0;
}

static int swap_write_config_open(struct inode *inode, struct file *file)
{
	return single_open(file, swap_write_config_show, NULL);
}

static ssize_t swap_write_config_write(struct file *file,
				       const char __user *ubuf, size_t count,
				       loff_t *ppos)
{
	char buf[16] = { 0 };

	if (count < 1 || count > 9)
		return count;
	if (copy_from_user(buf, ubuf, count)) {
		pr_err("get swaps para failed, please try again!\n");
		return -EFAULT;
	}
	sscanf(buf, "%lu,%u", &total_write_limit_mb, &kern_fw_percent);
	pr_err("total_write_limit_mb = %lu, kern_fw_percent = %u\n",
	       total_write_limit_mb, kern_fw_percent);
	return count;
}

static const struct proc_ops swap_write_config_fops = {
	.proc_open = swap_write_config_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
	.proc_write = swap_write_config_write,
};

/* ---- read only views of the cold swap file ---- */

static int swap_usage_show(struct seq_file *m, void *v)
{
	struct memfusion_swapfile *sf = memfusion_cold_swap();

	seq_printf(m, "%u\n", sf ? sf->inuse_pages << 2 : 0);
	return 0;
}

static int swap_write_count_show(struct seq_file *m, void *v)
{
	struct memfusion_swapfile *sf = memfusion_cold_swap();

	seq_printf(m, "%s\t%d\n", "framework", sf ? (int)(sf->fwk_write_cnt << 2) : 0);
	seq_printf(m, "%s\t%d\n", "kernel", sf ? (int)(sf->kern_write_cnt << 2) : 0);
	return 0;
}

static int writen_count_per_day_show(struct seq_file *m, void *v)
{
	struct memfusion_swapfile *sf = memfusion_cold_swap();

	seq_printf(m, "%s\t%d\n", "framework", sf ? (int)sf->fwk_per_day : 0);
	seq_printf(m, "%s\t%d\n", "kernel", sf ? (int)sf->kern_per_day : 0);
	return 0;
}

static int tlc_value_show(struct seq_file *m, void *v)
{
	int life = get_rom_life_time();
	unsigned int val;

	pr_err("get_rom_life_time: %d!\n", life);
	val = (unsigned int)life - 1U > 9 ? -1 : life * 300;
	seq_printf(m, "%s\t%u\n", "avg_erase_tlc", val);
	return 0;
}

static int dump_info_show(struct seq_file *m, void *v)
{
	struct memfusion_swapfile *sf = memfusion_cold_swap();
	const char *name = "swapfile";

	seq_puts(m, "Filename\t\t\t\tType\t\tSize\tUsed\tPriority\tRead\tWrite\tType\n");
	if (sf) {
		seq_printf(m, "%s%*s%s\t%lu\t%lu\t\t%d\t%llu\t%llu\t%s\n", name,
			   (int)(0x28 - strlen(name)), " ", "file\t",
			   (unsigned long)sf->pages << 2,
			   (unsigned long)sf->inuse_pages << 2, sf->prio,
			   (unsigned long long)sf->read_cnt << 2,
			   (unsigned long long)sf->write_cnt << 2, "Cold");
	}
	seq_printf(m, "\nSwapFile size:%s GB\n", swapsize);
	seq_printf(m, "Swap_Write_Enable:Kernel[%s], Frameworks[%s]\n",
		   g_swap_kernel_write_enable ? "On" : "Off",
		   g_swap_fwk_write_enable ? "On" : "Off");
	if (sf) {
		seq_printf(m, "%s\t%llu\n", "framework_write",
			   (unsigned long long)sf->fwk_write << 2);
		seq_printf(m, "%s\t%llu\n", "kernel_write",
			   (unsigned long long)sf->kern_write << 2);
	} else {
		seq_printf(m, "%s\t%d\n", "framework", 0);
		seq_printf(m, "%s\t%d\n", "kernel", 0);
	}
	return 0;
}

#define MEMFUSION_RO_FILE(name)						\
static int name##_open(struct inode *inode, struct file *file)		\
{									\
	return single_open(file, name##_show, NULL);			\
}

MEMFUSION_RO_FILE(swap_usage)
MEMFUSION_RO_FILE(swap_write_count)
MEMFUSION_RO_FILE(tlc_value)
MEMFUSION_RO_FILE(dump_info)
MEMFUSION_RO_FILE(writen_count_per_day)

static const struct proc_ops swap_usage_fops = {
	.proc_open = swap_usage_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static const struct proc_ops swap_write_count_fops = {
	.proc_open = swap_write_count_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static const struct proc_ops tlc_value_fops = {
	.proc_open = tlc_value_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static const struct proc_ops dump_info_fops = {
	.proc_open = dump_info_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

/*
 * writen_count_per_day: "<ignored> <user> <kernel>"; stores the numbers on
 * the cold swap file and reports them (with swapfile usage and the ROM life
 * time) to tranlog.
 */
static ssize_t writen_count_per_day_write(struct file *file,
					  const char __user *ubuf, size_t count,
					  loff_t *ppos)
{
	struct memfusion_swapfile *sf = memfusion_cold_swap();
	struct tranlog_msg *msg;
	char written[0x40], used[0x40];
	unsigned long user_cnt = 0, kern_cnt = 0;
	char *kbuf, *p, *tok;
	int idx = 0, life;
	int ret = count;

	kbuf = kvmalloc(count + 1, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;
	msg = alloc_msg();
	if (!msg) {
		kvfree(kbuf);
		return -ENOMEM;
	}

	if (copy_from_user(kbuf, ubuf, count)) {
		ret = -EFAULT;
		goto out;
	}
	kbuf[count] = '\0';
	p = strim(kbuf);
	pr_info("write_per_day is %s\n", p);

	while ((tok = strsep(&p, " ")) && idx <= 2) {
		unsigned long v;

		pr_info("buf2 is %s\n", tok);
		if (idx == 1) {
			if (sscanf(tok, "%lu", &v) == 1)
				user_cnt = v;
			pr_info("buf_user is %lu\n", user_cnt);
		} else if (idx == 2) {
			if (sscanf(tok, "%lu", &v) == 1)
				kern_cnt = v;
			pr_info("buf_kernel is %lu\n", kern_cnt);
		}
		idx++;
	}

	if (!sf)
		goto out;

	spin_lock(&sf->lock);
	sf->fwk_per_day = user_cnt;
	sf->kern_per_day = kern_cnt;
	spin_unlock(&sf->lock);

	snprintf(written, sizeof(written), "%s%s%lu%s%s%s%lu", "user", "-",
		 user_cnt, ",", "kernel", "-", kern_cnt);
	snprintf(used, sizeof(used), "%d%%",
		 sf->pages ? (int)((sf->inuse_pages * 100) / sf->pages) : 0);
	pr_info("writen_per_day is %s\n", written);
	pr_info("swapfile_used is %s\n", used);

	life = get_rom_life_time();
	pr_err("get_rom_life_time: %d!\n", life);
	msg_put_int(&msg, "avg_erase_tlc",
		    (unsigned int)life - 1U > 9 ? -1 : life * 300);
	msg_put_string(&msg, "writen_per_day", written);
	msg_put_string(&msg, "swapfile_used", used);
	submit_msg(&msg, 1, MEMFUSION_TLOG_ID, "memFusion2");
out:
	free_msg(&msg);
	kvfree(kbuf);
	return ret;
}

static const struct proc_ops writen_count_per_day_fops = {
	.proc_open = writen_count_per_day_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
	.proc_write = writen_count_per_day_write,
};

/* ---- kprobe on the f2fs writeback entry used to throttle one task ---- */

static int force_udelay;
module_param(force_udelay, int, 0644);
static int set_pid;
module_param(set_pid, int, 0644);
static char symbol_f2fs_write_pages_enter[KSYM_NAME_LEN] = "f2fs_write_data_pages";
module_param_string(symbol_f2fs_write_pages_enter,
		    symbol_f2fs_write_pages_enter,
		    sizeof(symbol_f2fs_write_pages_enter), 0644);

static int kprobe_disable;

static int handler_pre_enter(struct kprobe *p, struct pt_regs *regs)
{
	if (current->pid == set_pid && force_udelay > 0)
		udelay(force_udelay);
	return 0;
}

static struct kprobe kp_enter = {
	.pre_handler = handler_pre_enter,
};

static int kprobe_disable_show(struct seq_file *m, void *v)
{
	seq_printf(m, "%d\n", kprobe_disable);
	return 0;
}

static int kprobe_disable_open(struct inode *inode, struct file *file)
{
	return single_open(file, kprobe_disable_show, NULL);
}

static ssize_t kprobe_disable_write(struct file *file, const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	char buf[4] = { 0 };
	int tmp = 0, ret;

	if (count >= 4)
		return count;
	if (copy_from_user(buf, ubuf, count)) {
		pr_err("get swaps para failed, please try again!\n");
		return count;
	}
	if (sscanf(buf, "%d", &tmp) != 1 || tmp < 0) {
		pr_err("Wrong arguments!\n");
		return count;
	}
	pr_err("tmp = %d\n", tmp);
	if (kprobe_disable == 0 && tmp > 0) {
		unregister_kprobe(&kp_enter);
		pr_err(" unregister kprobe\n");
	} else if (kprobe_disable > 0 && tmp == 0) {
		ret = register_kprobe(&kp_enter);
		pr_err("register kprobe ret = %d\n", ret);
	} else {
		pr_err("kprobe_disable = %d, tmp = %d\n", kprobe_disable, tmp);
		return count;
	}
	kprobe_disable = tmp;
	return count;
}

static const struct proc_ops kprobe_disable_fops = {
	.proc_open = kprobe_disable_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
	.proc_write = kprobe_disable_write,
};

static int memfusion_kprobe_init(void)
{
	int ret;

	kp_enter.symbol_name = symbol_f2fs_write_pages_enter;
	ret = register_kprobe(&kp_enter);
	if (ret < 0) {
		pr_err("register kprobe ret = %d\n", ret);
		kprobe_disable = 1;
	} else {
		pr_info("Planted kprobe enter at %p\n", kp_enter.addr);
	}
	if (memfusion_dir)
		proc_create("kprobe_disable", MEMFUSION_PROC_MODE,
			    memfusion_dir, &kprobe_disable_fops);
	return 0;
}

static int __init memfusion_init(void)
{
	pr_info("memfusion.ko begin to insmod\n");

	memfusion_dir = proc_mkdir("memfusion", NULL);
	if (memfusion_dir) {
#define MF_ENT(n) proc_create(#n, MEMFUSION_PROC_MODE, memfusion_dir, &n##_fops)
		MF_ENT(swap_write_config);
		MF_ENT(swap_size);
		MF_ENT(swap_write_enable);
		MF_ENT(swap_usage);
		MF_ENT(swap_write_count);
		MF_ENT(dump_info);
		MF_ENT(tlc_value);
		MF_ENT(writen_count_per_day);
		MF_ENT(vma_para);
		MF_ENT(mnt_threthold);
		MF_ENT(zram_drv_para);
		MF_ENT(workingset_refault_para);
		MF_ENT(total_writen_data);
		MF_ENT(average_writen_data_per_day);
		MF_ENT(fwk_reclaim_order_pages);
#undef MF_ENT
	}

	memfusion_hooks_init();
	memfusion_kprobe_init();
	return 0;
}

static void __exit memfusion_exit(void)
{
	pr_info("memfusion_ko_exit\n");
	if (!kprobe_disable)
		unregister_kprobe(&kp_enter);
	memfusion_hooks_exit();
	if (memfusion_dir)
		remove_proc_subtree("memfusion", NULL);
}

module_init(memfusion_init);
module_exit(memfusion_exit);

MODULE_DESCRIPTION("MemFusion Feature: expand the physical ram memory!");
MODULE_AUTHOR("Transsion Inc");
MODULE_LICENSE("GPL");
MODULE_SOFTDEP("pre: zram");
