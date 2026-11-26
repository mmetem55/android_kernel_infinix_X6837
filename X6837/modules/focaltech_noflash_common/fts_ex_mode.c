// SPDX-License-Identifier: GPL-2.0
/*
 * fts_ex_mode.c -- glove / cover / charger mode switches (sysfs) and their recovery after a reset
 */
#include "focaltech_core.h"

static int fts_ex_mode_switch(u8 reg, bool on, const char *name)
{
	u8 cmd[2] = { reg, on };
	int ret = fts_write(cmd, 2);

	if (ret < 0)
		FTS_ERROR("%s switch to %d fail", name, on);
	return ret;
}

int fts_ex_mode_recovery(struct fts_ts_data *ts_data)
{
	if (ts_data->glove_mode)
		fts_ex_mode_switch(FTS_REG_GLOVE_MODE_EN, 1, "MODE_GLOVE");
	if (ts_data->cover_mode)
		fts_ex_mode_switch(FTS_REG_COVER_MODE_EN, 1, "MODE_COVER");
	if (ts_data->charger_mode)
		fts_ex_mode_switch(FTS_REG_CHARGER_MODE, 1, "MODE_CHARGER");
	return 0;
}

#define FTS_MODE_SHOW(fname, field, label)						\
static ssize_t fts_##fname##_mode_show(struct device *dev, struct device_attribute *a, char *buf)	\
{											\
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));		\
	int n;										\
											\
	mutex_lock(&ts_data->input_dev->mutex);						\
	n = snprintf(buf, 0x1000, label " mode:%d\n", ts_data->field);			\
	mutex_unlock(&ts_data->input_dev->mutex);					\
	return n;									\
}

#define FTS_MODE_STORE(fname, field, reg, label, name)					\
static ssize_t fts_##fname##_mode_store(struct device *dev, struct device_attribute *a,	\
					const char *buf, size_t count)			\
{											\
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));		\
											\
	mutex_lock(&ts_data->input_dev->mutex);						\
	if (buf[0] == '0') {								\
		if (ts_data->field) {							\
			FTS_DEBUG("exit " label " mode");				\
			if (fts_ex_mode_switch(reg, 0, name) >= 0)			\
				ts_data->field = false;					\
		}									\
	} else if (buf[0] == '1' && !ts_data->field) {					\
		FTS_DEBUG("enter " label " mode");					\
		if (fts_ex_mode_switch(reg, 1, name) >= 0)				\
			ts_data->field = true;						\
	}										\
	FTS_DEBUG(label " mode:%d", ts_data->field);					\
	mutex_unlock(&ts_data->input_dev->mutex);					\
	return count;									\
}

FTS_MODE_SHOW(charger, charger_mode, "charger")
FTS_MODE_STORE(charger, charger_mode, FTS_REG_CHARGER_MODE, "charger", "MODE_CHARGER")
FTS_MODE_SHOW(cover, cover_mode, "cover")
FTS_MODE_STORE(cover, cover_mode, FTS_REG_COVER_MODE_EN, "cover", "MODE_COVER")
FTS_MODE_SHOW(glove, glove_mode, "glove")
FTS_MODE_STORE(glove, glove_mode, FTS_REG_GLOVE_MODE_EN, "glove", "MODE_GLOVE")

static DEVICE_ATTR(fts_glove_mode, 0644, fts_glove_mode_show, fts_glove_mode_store);
static DEVICE_ATTR(fts_cover_mode, 0644, fts_cover_mode_show, fts_cover_mode_store);
static DEVICE_ATTR(fts_charger_mode, 0644, fts_charger_mode_show, fts_charger_mode_store);

static struct attribute *fts_touch_mode_attrs[] = {
	&dev_attr_fts_glove_mode.attr,
	&dev_attr_fts_cover_mode.attr,
	&dev_attr_fts_charger_mode.attr,
	NULL,
};

static struct attribute_group fts_touch_mode_group = {
	.attrs = fts_touch_mode_attrs,
};

int fts_ex_mode_init(struct fts_ts_data *ts_data)
{
	int ret;

	ts_data->glove_mode = false;
	ts_data->cover_mode = false;
	ts_data->charger_mode = false;

	ret = sysfs_create_group(&ts_data->dev->kobj, &fts_touch_mode_group);
	if (ret < 0) {
		FTS_ERROR("create sysfs(ex_mode) fail");
		sysfs_remove_group(&ts_data->dev->kobj, &fts_touch_mode_group);
		return ret;
	}
	FTS_DEBUG("create sysfs(ex_mode) successfully");
	return 0;
}

int fts_ex_mode_exit(struct fts_ts_data *ts_data)
{
	sysfs_remove_group(&ts_data->dev->kobj, &fts_touch_mode_group);
	return 0;
}
