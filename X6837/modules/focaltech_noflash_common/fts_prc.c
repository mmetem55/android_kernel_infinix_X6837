// SPDX-License-Identifier: GPL-2.0
/*
 * fts_prc.c -- point report check: if the finger was down and no new report arrived for 25 jiffies
 * after the last interrupt, release all fingers
 */
#include "focaltech_core.h"

void fts_prc_queue_work(struct fts_ts_data *ts_data)
{
	if (ts_data->prc_support && !ts_data->prc_scheduled && !ts_data->suspended) {
		queue_delayed_work_on(0x20, ts_data->ts_workqueue, &ts_data->prc_work, 0x32);
		ts_data->prc_scheduled = true;
	}
}

static void fts_prc_func(struct work_struct *work)
{
	struct fts_ts_data *ts_data = fts_data;
	bool rescheduled = false;

	if (!ts_data->suspended) {
		if (time_before(jiffies, ts_data->intr_jiffies + 0x19)) {
			queue_delayed_work_on(0x20, ts_data->ts_workqueue, &ts_data->prc_work, 0x32);
			rescheduled = true;
		} else if (ts_data->touch_point) {
			fts_release_all_finger();
			if (ts_data->log_level > 2)
				FTS_DEBUG("prc trigger interval:%dms",
					  jiffies_to_msecs(jiffies - ts_data->intr_jiffies));
		}
	}
	ts_data->prc_scheduled = rescheduled;
}

static ssize_t fts_prc_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));
	int n;

	mutex_lock(&ts_data->input_dev->mutex);
	n = snprintf(buf, 0x1000, "PRC: %s\n", ts_data->prc_support ? "Enable" : "Disable");
	mutex_unlock(&ts_data->input_dev->mutex);
	return n;
}

static ssize_t fts_prc_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));

	mutex_lock(&ts_data->input_dev->mutex);
	if (buf[0] == '0') {
		FTS_DEBUG("disable prc");
		cancel_delayed_work_sync(&ts_data->prc_work);
		ts_data->prc_support = false;
	} else if (buf[0] == '1') {
		FTS_DEBUG("enable prc");
		ts_data->prc_support = true;
	}
	mutex_unlock(&ts_data->input_dev->mutex);
	return count;
}

static DEVICE_ATTR(fts_prc, 0644, fts_prc_show, fts_prc_store);

int fts_point_report_check_init(struct fts_ts_data *ts_data)
{
	if (!ts_data->ts_workqueue) {
		FTS_ERROR("fts workqueue is NULL, can't run point report check function");
		return -EINVAL;
	}
	INIT_DELAYED_WORK(&ts_data->prc_work, fts_prc_func);
	if (device_create_file(ts_data->dev, &dev_attr_fts_prc) < 0)
		FTS_ERROR("create prc sysfs fail");
	ts_data->prc_support = false;
	return 0;
}

int fts_point_report_check_exit(struct fts_ts_data *ts_data)
{
	cancel_delayed_work_sync(&ts_data->prc_work);
	device_remove_file(ts_data->dev, &dev_attr_fts_prc);
	return 0;
}
