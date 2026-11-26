// SPDX-License-Identifier: GPL-2.0
/*
 * Swap vendor hook layer of MemFusion for android16-6.12.
 *
 * The 5.10 driver steered cold anonymous pages from the zram swap partition
 * to a swap *file* ("Cold" device) by patching get_swap_page / the swap slot
 * cache and tagging pages through page_ext bits.  GKI 6.12 offers dedicated
 * hooks for the same job, so the policy is rebuilt on them without touching
 * mm/:
 *
 *  - android_vh_pick_swap_device_bypass: the swap file is only visible to
 *    the allocator while the current task is doing a cold allocation, the
 *    zram device is hidden during that allocation; this also keeps the per
 *    cpu swap slot cache free of file entries.
 *  - android_vh_folio_alloc_swap_bypass: decides hot/cold for the folio and
 *    does the cold allocation itself through get_swap_pages().
 *  - android_vh_swap_writepage_end / android_vh_swapin_end: read/write
 *    accounting of the swap file.
 *  - android_vh_count_workingset_refault: refault pressure used as the
 *    "workingset_refault_para" gate.
 *
 * get_swap_pages() is not exported, its address is resolved through a
 * short-lived kprobe.
 */

#define pr_fmt(fmt) "memfusion: " fmt

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/kprobes.h>
#include <linux/swap.h>
#include <linux/swapops.h>
#include <linux/pagemap.h>
#include <linux/writeback.h>
#include <linux/blkdev.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/workqueue.h>
#include <linux/percpu.h>
#include <linux/sched.h>
#include <linux/atomic.h>
#include <trace/hooks/mm.h>

#include "memfusion.h"

static struct memfusion_swapfile cold;
static struct swap_info_struct *cold_si;
static int (*get_swap_pages_fn)(int n_goal, swp_entry_t *entries, int order);

/* tasks currently inside a cold allocation (migrate_disable is not exported) */
#define COLD_SLOTS 64
static struct task_struct *cold_tasks[COLD_SLOTS];

static int cold_task_enter(void)
{
	int i;

	for (i = 0; i < COLD_SLOTS; i++)
		if (!READ_ONCE(cold_tasks[i]) &&
		    cmpxchg(&cold_tasks[i], NULL, current) == NULL)
			return i;
	return -1;
}

static void cold_task_exit(int slot)
{
	WRITE_ONCE(cold_tasks[slot], NULL);
}

static bool cold_task_active(void)
{
	int i;

	for (i = 0; i < COLD_SLOTS; i++)
		if (READ_ONCE(cold_tasks[i]) == current)
			return true;
	return false;
}

/* per day quotas, pages */
static atomic64_t day_fwk = ATOMIC64_INIT(0);
static atomic64_t day_kern = ATOMIC64_INIT(0);
static struct delayed_work day_work;

/* refaults seen in the current one second window */
static atomic_t refault_win = ATOMIC_INIT(0);
static unsigned long refault_win_start;

static bool si_is_file(struct swap_info_struct *si)
{
	return si->swap_file && S_ISREG(file_inode(si->swap_file)->i_mode);
}

static void note_cold(struct swap_info_struct *si)
{
	if (cold_si == si)
		return;
	if (cold_si && (cold_si->flags & SWP_USED))
		return;
	cold_si = si;
	spin_lock_init(&cold.lock);
	swap_size = (unsigned long)si->max << (PAGE_SHIFT - 10);
	if (!swapsize[0])
		swap_size_lookup();
	pr_info("cold swap device type %d, %u pages\n", si->type, si->pages);
}

struct memfusion_swapfile *memfusion_cold_get(void)
{
	struct swap_info_struct *si = READ_ONCE(cold_si);

	if (!si || !(si->flags & SWP_USED))
		return NULL;
	cold.pages = si->pages;
	cold.inuse_pages = si->inuse_pages;
	cold.prio = si->prio;
	return &cold;
}

static bool in_kernel_reclaim(void)
{
	return current_is_kswapd() || (current->flags & PF_MEMALLOC);
}

static bool folio_cold_ok(struct folio *folio, bool kern)
{
	struct swap_info_struct *si = READ_ONCE(cold_si);
	unsigned long limit = total_write_limit_mb;

	if (!si || !(si->flags & SWP_WRITEOK) || si->inuse_pages >= si->pages)
		return false;
	if (!(kern ? g_swap_kernel_write_enable : g_swap_fwk_write_enable))
		return false;
	if (folio_test_large(folio) || folio_test_workingset(folio))
		return false;
	if (mm_users_threshold > 0 &&
	    folio_mapcount(folio) > mm_users_threshold)
		return false;
	if (workingset_refault_para > 0) {
		if (time_after(jiffies, refault_win_start + HZ)) {
			refault_win_start = jiffies;
			atomic_set(&refault_win, 0);
		}
		if (atomic_read(&refault_win) > workingset_refault_para)
			return false;
	}
	if (limit) {
		unsigned long kern_lim = kern_fw_percent <= 100 ?
				limit * kern_fw_percent / 100 : limit;
		unsigned long fwk_lim = limit - kern_lim;
		u64 k = atomic64_read(&day_kern) >> (20 - PAGE_SHIFT);
		u64 f = atomic64_read(&day_fwk) >> (20 - PAGE_SHIFT);

		if (kern ? k >= kern_lim : f >= fwk_lim)
			return false;
	}
	return true;
}

static void vh_pick_swap_device(void *data, swp_entry_t *entries,
				struct swap_info_struct *si, bool *bypass)
{
	bool want_cold = cold_task_active();

	if (si_is_file(si)) {
		note_cold(si);
		if (si == cold_si)
			*bypass = !want_cold;
	} else if (want_cold) {
		*bypass = true;
	}
}

static void vh_folio_alloc_swap(void *data, swp_entry_t *entry,
				struct folio *folio, bool *bypass)
{
	bool kern;
	int n, slot;

	if (!READ_ONCE(cold_si) || !get_swap_pages_fn)
		return;
	kern = in_kernel_reclaim();
	if (!folio_cold_ok(folio, kern))
		return;

	slot = cold_task_enter();
	if (slot < 0)
		return;
	n = get_swap_pages_fn(1, entry, 0);
	cold_task_exit(slot);

	if (n != 1 || !entry->val) {
		entry->val = 0;
		return;
	}
	if (swp_type(*entry) != cold_si->type) {
		/* raced with swapoff / another device: let the swap core cope */
		return;
	}
	spin_lock(&cold.lock);
	if (kern)
		cold.kern_write++;
	else
		cold.fwk_write++;
	spin_unlock(&cold.lock);
	atomic64_inc(kern ? &day_kern : &day_fwk);
	*bypass = true;
}

static void vh_swap_writepage_end(void *data, struct page *page,
				  struct writeback_control *wbc,
				  unsigned long start)
{
	struct folio *folio = page_folio(page);

	if (!cold_si || !folio_test_swapcache(folio) ||
	    swp_type(folio->swap) != cold_si->type)
		return;
	spin_lock(&cold.lock);
	cold.write_cnt += folio_nr_pages(folio);
	if (in_kernel_reclaim())
		cold.kern_write_cnt += folio_nr_pages(folio);
	else
		cold.fwk_write_cnt += folio_nr_pages(folio);
	spin_unlock(&cold.lock);
}

static void vh_swapin_end(void *data, struct folio *folio,
			  unsigned long start)
{
	if (!cold_si || !folio_test_swapcache(folio) ||
	    swp_type(folio->swap) != cold_si->type)
		return;
	spin_lock(&cold.lock);
	cold.read_cnt += folio_nr_pages(folio);
	spin_unlock(&cold.lock);
}

static void vh_count_workingset_refault(void *data, struct folio *folio)
{
	atomic_inc(&refault_win);
}

static void day_work_fn(struct work_struct *work)
{
	atomic64_set(&day_fwk, 0);
	atomic64_set(&day_kern, 0);
	schedule_delayed_work(&day_work, 24 * 60 * 60 * HZ);
}

static void *resolve_get_swap_pages(void)
{
	struct kprobe kp = { .symbol_name = "get_swap_pages" };
	void *addr;

	if (register_kprobe(&kp))
		return NULL;
	addr = kp.addr;
	unregister_kprobe(&kp);
	return addr;
}

static bool hooks_ok[5];

int memfusion_hooks_init(void)
{
	get_swap_pages_fn = resolve_get_swap_pages();
	if (!get_swap_pages_fn) {
		pr_err("get_swap_pages not found, cold swap allocation disabled\n");
		return 0;
	}
	INIT_DELAYED_WORK(&day_work, day_work_fn);
	refault_win_start = jiffies;

	hooks_ok[0] = !register_trace_android_vh_pick_swap_device_bypass(
			vh_pick_swap_device, NULL);
	hooks_ok[1] = !register_trace_android_vh_folio_alloc_swap_bypass(
			vh_folio_alloc_swap, NULL);
	hooks_ok[2] = !register_trace_android_vh_swap_writepage_end(
			vh_swap_writepage_end, NULL);
	hooks_ok[3] = !register_trace_android_vh_swapin_end(vh_swapin_end, NULL);
	hooks_ok[4] = !register_trace_android_vh_count_workingset_refault(
			vh_count_workingset_refault, NULL);
	if (!hooks_ok[0] || !hooks_ok[1])
		pr_err("register swap device/alloc hook failed\n");
	schedule_delayed_work(&day_work, 24 * 60 * 60 * HZ);
	return 0;
}

void memfusion_hooks_exit(void)
{
	if (!get_swap_pages_fn)
		return;
	if (hooks_ok[0])
		unregister_trace_android_vh_pick_swap_device_bypass(
				vh_pick_swap_device, NULL);
	if (hooks_ok[1])
		unregister_trace_android_vh_folio_alloc_swap_bypass(
				vh_folio_alloc_swap, NULL);
	if (hooks_ok[2])
		unregister_trace_android_vh_swap_writepage_end(
				vh_swap_writepage_end, NULL);
	if (hooks_ok[3])
		unregister_trace_android_vh_swapin_end(vh_swapin_end, NULL);
	if (hooks_ok[4])
		unregister_trace_android_vh_count_workingset_refault(
				vh_count_workingset_refault, NULL);
	tracepoint_synchronize_unregister();
	cancel_delayed_work_sync(&day_work);
}
