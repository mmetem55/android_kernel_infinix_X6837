// SPDX-License-Identifier: GPL-2.0
/*
 * fts_esdcheck.c -- ESD check worker (every 250 jiffies): reg 0x00 ack, chip id, flow counter reg 0x91,
 * LCD ESD flag reg 0xED; on failure the TP is reset and the firmware is downloaded again.
 */
#include "focaltech_core.h"

struct fts_esdcheck_data fts_esdcheck_data;

static bool tp_need_recovery;

/* an LCD ESD event (reg 0xED == 0xAA) needs an LCD reset before the TP can be recovered */
static void idc_esdcheck_lcderror(struct fts_ts_data *ts_data)
{
	u8 cmd = FTS_REG_LCD_ESD, val = 0;
	int ret;

	if (tp_need_recovery && tran_focaltech_lcd_need_reset == 0) {
		tp_need_recovery = false;
		fts_release_all_finger();
		fts_wait_tp_to_valid();
		fts_ex_mode_recovery(ts_data);
		fts_gesture_recovery(ts_data);
	}

	ret = fts_read(&cmd, 1, &val, 1);
	if (ret < 0) {
		FTS_ERROR("read reg0xED fail,ret:%d", ret);
		return;
	}
	if (val == 0xaa) {
		FTS_INFO("LCD ESD, need execute LCD reset");
		tran_focaltech_lcd_need_reset = 1;
		tp_need_recovery = true;
	}
}

static int get_chip_id(struct fts_ts_data *ts_data)
{
	u8 cmd, val = 0;
	int i, ret;

	for (i = 0; i < 3; i++) {
		cmd = FTS_REG_CHIP_ID;
		ret = fts_read(&cmd, 1, &val, 1);
		if (ret < 0) {
			FTS_ERROR("read chip id fail,ret:%d", ret);
			fts_esdcheck_data.nack_cnt++;
		} else {
			if (val == ts_data->chip_id_h || fts_check_cid(ts_data, val) == 0)
				return 0;
			FTS_DEBUG("read chip_id:%x,retry:%d", val, i);
			fts_esdcheck_data.dataerror_cnt++;
		}
		msleep(10);
	}
	FTS_ERROR("read chip id 3 times fail, need execute TP reset");
	return -EIO;
}

/* the flow counter must change; five identical readings mean the firmware is stuck */
static int get_flow_cnt(void)
{
	u8 cmd = FTS_REG_ESD_FLOW, val = 0;
	int ret = fts_read(&cmd, 1, &val, 1);

	if (ret < 0) {
		FTS_ERROR("read reg0x91 fail,ret:%d", ret);
		fts_esdcheck_data.nack_cnt++;
		return 0;
	}
	if (val == fts_esdcheck_data.flow_cnt_last) {
		FTS_DEBUG("reg0x91,val:%x,last:%x", val, val);
		fts_esdcheck_data.flow_cnt_same++;
	} else {
		fts_esdcheck_data.flow_cnt_same = 0;
	}
	fts_esdcheck_data.flow_cnt_last = val;

	if (fts_esdcheck_data.flow_cnt_same >= 5) {
		FTS_DEBUG("reg0x91 keep a value for 5 times, need execute TP reset");
		return -EIO;
	}
	return 0;
}

static void fts_esdcheck_tp_reset(struct fts_ts_data *ts_data)
{
	FTS_DEBUG("NoACK=%d, Error Data=%d, Hardware Reset=%d", fts_esdcheck_data.nack_cnt,
		  fts_esdcheck_data.dataerror_cnt, fts_esdcheck_data.hardware_reset_cnt);
	fts_esdcheck_data.hardware_reset_cnt++;
	fts_esdcheck_data.flow_cnt_same = 0;

	/* the firmware lives in RAM: a reset drops it, so download it again */
	fts_reset_proc(0);
	fts_fw_recovery();
	fts_tp_state_recovery(ts_data);
}

static void esdcheck_func(struct work_struct *work)
{
	struct fts_ts_data *ts_data = fts_data;
	u8 cmd = 0, val = 0;
	int ret;

	if (!ts_data->esdcheck_support || !fts_esdcheck_data.mode)
		return;

	idc_esdcheck_lcderror(ts_data);

	if (time_before(jiffies, ts_data->intr_jiffies + 0x32))
		goto requeue;

	if (fts_esdcheck_data.suspend) {
		FTS_DEBUG("In suspend, not check esd");
		goto requeue;
	}
	if (fts_esdcheck_data.proc_busy) {
		FTS_INFO("In apk/adb command mode, not check esd");
		goto requeue;
	}

	ret = fts_read(&cmd, 1, &val, 1);
	if (ret < 0)
		fts_esdcheck_data.nack_cnt++;

	if (get_chip_id(ts_data) < 0 || get_flow_cnt() < 0)
		fts_esdcheck_tp_reset(ts_data);

requeue:
	queue_delayed_work_on(0x20, ts_data->ts_workqueue, &ts_data->esdcheck_work, 0xfa);
}

void fts_esdcheck_switch(struct fts_ts_data *ts_data, bool enable)
{
	if (!ts_data->esdcheck_support || !fts_esdcheck_data.mode)
		return;
	if (!enable) {
		FTS_DEBUG("ESD check stop");
		cancel_delayed_work_sync(&ts_data->esdcheck_work);
		fts_esdcheck_data.stopped = 1;
	} else {
		FTS_DEBUG("ESD check start");
		fts_esdcheck_data.flow_cnt_last = 0;
		fts_esdcheck_data.flow_cnt_same = 0;
		fts_esdcheck_data.stopped = 0;
		fts_esdcheck_data.gesture_hold = 0;
		queue_delayed_work_on(0x20, ts_data->ts_workqueue, &ts_data->esdcheck_work, 0xfa);
	}
}

void fts_esdcheck_proc_busy(struct fts_ts_data *ts_data, bool proc_busy)
{
	if (ts_data->esdcheck_support)
		fts_esdcheck_data.proc_busy = proc_busy;
}

void fts_esdcheck_suspend(struct fts_ts_data *ts_data)
{
	if (!ts_data->esdcheck_support)
		return;
	fts_esdcheck_switch(ts_data, false);
	fts_esdcheck_data.gesture_hold = 0;
	fts_esdcheck_data.suspend = 1;
	fts_esdcheck_data.flow_cnt_last = 0;
}

void fts_esdcheck_resume(struct fts_ts_data *ts_data)
{
	if (!ts_data->esdcheck_support)
		return;
	fts_esdcheck_switch(ts_data, true);
	fts_esdcheck_data.suspend = 0;
	fts_esdcheck_data.proc_busy = 0;
	fts_esdcheck_data.flow_cnt_last = 0;
}

bool fts_esd_is_disable(void)
{
	return !fts_data->esdcheck_support;
}

/* ---- sysfs ---- */
static ssize_t fts_esdcheck_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));
	int n;

	mutex_lock(&ts_data->input_dev->mutex);
	n = snprintf(buf, 0x1000, "Esd check: %s\n", ts_data->esdcheck_support ? "On" : "Off");
	mutex_unlock(&ts_data->input_dev->mutex);
	return n;
}

static ssize_t fts_esdcheck_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));

	mutex_lock(&ts_data->input_dev->mutex);
	if (buf[0] == '0') {
		FTS_DEBUG("disable esdcheck");
		fts_esdcheck_switch(ts_data, false);
		ts_data->esdcheck_support = false;
	} else if (buf[0] == '1') {
		FTS_DEBUG("enable esdcheck");
		ts_data->esdcheck_support = true;
		fts_esdcheck_switch(ts_data, true);
	}
	mutex_unlock(&ts_data->input_dev->mutex);
	return count;
}

static DEVICE_ATTR(fts_esd_mode, 0644, fts_esdcheck_show, fts_esdcheck_store);

static struct attribute *fts_esd_attrs[] = {
	&dev_attr_fts_esd_mode.attr,
	NULL,
};

static struct attribute_group fts_esd_group = {
	.attrs = fts_esd_attrs,
};

int fts_esdcheck_init(struct fts_ts_data *ts_data)
{
	int ret;

	if (!ts_data->ts_workqueue) {
		FTS_ERROR("fts workqueue is NULL, can't run esd check function");
		return -EINVAL;
	}

	INIT_DELAYED_WORK(&ts_data->esdcheck_work, esdcheck_func);
	memset(&fts_esdcheck_data, 0, sizeof(fts_esdcheck_data));
	fts_esdcheck_data.mode = 1;

	ret = sysfs_create_group(&ts_data->dev->kobj, &fts_esd_group);
	if (ret) {
		FTS_ERROR("fts_create_esd_sysfs(sysfs) create fail");
		sysfs_remove_group(&ts_data->dev->kobj, &fts_esd_group);
	}

	ts_data->esdcheck_support = true;
	fts_esdcheck_switch(ts_data, true);
	return 0;
}

int fts_esdcheck_exit(struct fts_ts_data *ts_data)
{
	fts_esdcheck_data.mode = 0;
	ts_data->esdcheck_support = false;
	cancel_delayed_work_sync(&ts_data->esdcheck_work);
	sysfs_remove_group(&ts_data->dev->kobj, &fts_esd_group);
	return 0;
}
