/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _MEMFUSION_H_
#define _MEMFUSION_H_

#include <linux/spinlock.h>
#include <linux/types.h>

/*
 * Statistics of the swap file ("Cold" device) that memfusion adds next to the
 * zram swap partition.  Page counts are in 4K pages, *_per_day in MB.
 */
struct memfusion_swapfile {
	spinlock_t lock;
	unsigned int pages;		/* swap_info_struct::pages */
	unsigned int inuse_pages;	/* swap_info_struct::inuse_pages */
	short prio;
	unsigned long long read_cnt;
	unsigned long long write_cnt;
	unsigned long long fwk_write;	/* pages written for the framework */
	unsigned long long kern_write;	/* pages written by kswapd/direct */
	unsigned long long fwk_write_cnt;
	unsigned long long kern_write_cnt;
	unsigned long fwk_per_day;
	unsigned long kern_per_day;
};

void memfusion_swapfile_register(struct memfusion_swapfile *sf);
void memfusion_swapfile_unregister(struct memfusion_swapfile *sf);
void swap_size_lookup(void);

struct memfusion_swapfile *memfusion_cold_get(void);
int memfusion_hooks_init(void);
void memfusion_hooks_exit(void);

extern unsigned long swap_size;
extern char swapsize[8];
extern unsigned long total_write_limit_mb;
extern unsigned int kern_fw_percent;
extern int g_swap_kernel_write_enable;
extern int g_swap_fwk_write_enable;
extern int workingset_refault_para;
extern int mm_users_threshold;
extern int mm_count_threshold;

#endif
