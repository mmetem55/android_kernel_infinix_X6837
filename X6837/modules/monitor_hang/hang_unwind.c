// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2021 MediaTek Inc.
 */
#include <linux/sched.h>
#include <linux/sched/task_stack.h>
#include <linux/stacktrace.h>
#include <asm/processor.h>
#include "hang_unwind.h"


unsigned int hang_kernel_trace(struct task_struct *tsk,
					unsigned long *store, unsigned int size)
{
	unsigned int store_len;

	store_len = stack_trace_save_tsk(tsk, store, size, 0);
	if (!store_len)
		pr_info("err stack:%lx\n", (unsigned long)task_pt_regs(tsk)->sp);
	return store_len;
}
EXPORT_SYMBOL(hang_kernel_trace);

#ifdef __aarch64__

const char *hang_arch_vma_name(struct vm_area_struct *vma)
{
	return NULL;
}

#else

#ifdef MODULE
const char *hang_arch_vma_name(struct vm_area_struct *vma)
{
	return NULL;
}
#else
const char *hang_arch_vma_name(struct vm_area_struct *vma)
{
	return arch_vma_name(vma);
}
#endif

#endif

EXPORT_SYMBOL(hang_arch_vma_name);
