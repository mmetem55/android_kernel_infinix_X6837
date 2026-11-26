// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include "xgf.h"
#include "fpsgo_ko.h"

#define XGF_KO_MAX_EVENTS	0x8000
#define FSTB_KO_MAX_EVENTS	10000

static struct xgf_trace_event xgf_ko_event_buf[XGF_KO_MAX_EVENTS];
static struct fstb_trace_event fstb_ko_event_buf[FSTB_KO_MAX_EVENTS];

static int xgf_ko_init(void)
{
	xgf_ex_sub = xgf_extra_sub_assign();
	xgf_sp_sub = xgf_spid_sub_assign();

	if (!xgf_event_index || !xgf_ko_enabled)
		return -1;

	xgf_event_data = xgf_ko_event_buf;
	xgf_max_events = XGF_KO_MAX_EVENTS;
	fstb_event_data = fstb_ko_event_buf;
	fstb_event_buffer_size = FSTB_KO_MAX_EVENTS;
	return 0;
}

static int __init fpsgo_ko_init(void)
{
	if (xgf_ko_init())
		return -1;

	fpsgo_xgf2ko_calculate_target_fps_fp = fpsgo_xgf2ko_calculate_target_fps;
	fpsgo_xgf2ko_do_recycle_fp = fpsgo_xgf2ko_do_recycle;
	xgff_update_start_prev_index_fp = xgff_update_start_prev_index;
	xgf_ema2_predict_fp = xgf_ema2_predict;
	xgf_est_runtime_fp = xgf_est_runtime;
	xgff_est_runtime_fp = xgff_est_runtime;
	xgf_ema2_init_fp = xgf_ema2_init;

	notify_xgf_ko_ready();
	return 0;
}

static void __exit fpsgo_ko_exit(void)
{
	xgf_est_runtime_fp = NULL;
	xgff_est_runtime_fp = NULL;
	xgf_ema2_init_fp = NULL;
	xgf_ema2_predict_fp = NULL;
	xgff_update_start_prev_index_fp = NULL;
	fpsgo_xgf2ko_calculate_target_fps_fp = NULL;
	fpsgo_xgf2ko_do_recycle_fp = NULL;
}

module_init(fpsgo_ko_init);
module_exit(fpsgo_ko_exit);

MODULE_DESCRIPTION("MediaTek FPSGO");
MODULE_AUTHOR("MediaTek Inc.");
MODULE_LICENSE("GPL");
