// SPDX-License-Identifier: GPL-2.0
/*
 * fts_gesture.c -- gesture mode: IC enter/exit, gesture data read, sysfs nodes
 */
#include "focaltech_core.h"

#define FTS_GESTURE_POINTS_MAX	6

struct fts_gesture_st {
	u8 gesture_id;
	u8 point_num;
	u16 coordinate_x[FTS_GESTURE_POINTS_MAX];
	u16 coordinate_y[FTS_GESTURE_POINTS_MAX];
};

static struct fts_gesture_st fts_gesture_data;
static bool gesture_bm_touch;		/* gesture data is part of the touch buffer (BM touch) */

static const u8 gesture_cmds[] = { 0xd1, 0xd2, 0xd5, 0xd6, 0xd7, 0xd8 };

/* write 0xFF to each gesture-enable register and finally 0xD0 = 1 */
static void fts_gesture_write_enables(void)
{
	u8 cmd[2];
	int i;

	cmd[1] = 0xff;
	for (i = 0; i < ARRAY_SIZE(gesture_cmds); i++) {
		cmd[0] = gesture_cmds[i];
		fts_write(cmd, 2);
	}
	cmd[0] = FTS_REG_GESTURE_EN;
	cmd[1] = 0x01;
	fts_write(cmd, 2);
}

int fts_gesture_readdata(struct fts_ts_data *ts_data, u8 *data)
{
	u8 buf[0x1c] = { 0 };
	u8 cmd = FTS_REG_GESTURE_OUTPUT_ADDRESS;
	int i, ret;

	if (!ts_data->gesture_support) {
		FTS_ERROR("gesture no support");
		return -EINVAL;
	}

	if (gesture_bm_touch) {
		memcpy(buf, data + 0x3e, 0x1a);
	} else {
		ret = fts_read(&cmd, 1, buf, 0x1a);
		if (ret < 0) {
			FTS_ERROR("read gesture header data fail");
			return ret;
		}
	}

	memset(&fts_gesture_data, 0, sizeof(fts_gesture_data));
	fts_gesture_data.gesture_id = buf[0];
	fts_gesture_data.point_num = buf[1];
	FTS_DEBUG("gesture_id=%d, point_num=%d", fts_gesture_data.gesture_id, fts_gesture_data.point_num);

	for (i = 0; i < FTS_GESTURE_POINTS_MAX; i++) {
		fts_gesture_data.coordinate_x[i] = ((buf[4 * i + 2] & 0x0f) << 8) | buf[4 * i + 3];
		fts_gesture_data.coordinate_y[i] = ((buf[4 * i + 4] & 0x0f) << 8) | buf[4 * i + 5];
	}

	FTS_INFO("gesture code = 0x%x\n", fts_gesture_data.gesture_id);
	if (fts_tran_gesture_translate(fts_gesture_data.gesture_id) < 0)
		FTS_INFO("[GESTURE]gesture touch data report fail");
	return 0;
}

void fts_gesture_recovery(struct fts_ts_data *ts_data)
{
	if (ts_data->gesture_support && ts_data->suspended) {
		FTS_DEBUG("gesture recovery...");
		fts_gesture_write_enables();
	}
}

int fts_gesture_suspend(struct fts_ts_data *ts_data)
{
	u8 cmd = FTS_REG_GESTURE_EN, state = 0xff;
	int i;

	if (irq_set_irq_wake(ts_data->irq, 1))
		FTS_DEBUG("enable_irq_wake(irq:%d) fail", ts_data->irq);

	for (i = 0; i < 5; i++) {
		fts_gesture_write_enables();
		msleep(1);
		fts_read(&cmd, 1, &state, 1);
		if (state == 1) {
			FTS_INFO("Enter into gesture(suspend) successfully");
			return 0;
		}
	}
	FTS_ERROR("make IC enter into gesture(suspend) fail,state:%x", state);
	return 0;
}

int fts_gesture_resume(struct fts_ts_data *ts_data)
{
	u8 cmd[2] = { FTS_REG_GESTURE_EN, 0 }, state = 0xff;
	int i;

	if (irq_set_irq_wake(ts_data->irq, 0))
		FTS_DEBUG("disable_irq_wake(irq:%d) fail", ts_data->irq);

	for (i = 0; i < 5; i++) {
		fts_write(cmd, 2);
		msleep(1);
		fts_read(cmd, 1, &state, 1);
		if (state == 0)
			return 0;
	}
	FTS_ERROR("make IC exit gesture(resume) fail,state:%x", state);
	return 0;
}

/* ---- sysfs ---- */
#define FTS_INPUT_LOCK(ts)	mutex_lock(&(ts)->input_dev->mutex)
#define FTS_INPUT_UNLOCK(ts)	mutex_unlock(&(ts)->input_dev->mutex)

static ssize_t fts_gesture_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));
	u8 cmd = FTS_REG_GESTURE_EN, val = 0;
	int n;

	FTS_INPUT_LOCK(ts_data);
	fts_read(&cmd, 1, &val, 1);
	n = snprintf(buf, 0x1000, "Gesture Mode:%s\n", ts_data->gesture_support ? "On" : "Off");
	n += snprintf(buf + n, 0x1000, "Reg(0xD0)=%d\n", val);
	FTS_INPUT_UNLOCK(ts_data);
	return n;
}

static ssize_t fts_gesture_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));

	if (ts_data->suspended) {
		FTS_INFO("In suspend,not operation gesture mode!");
		return count;
	}
	FTS_INPUT_LOCK(ts_data);
	if (buf[0] == '1') {
		FTS_DEBUG("enable gesture");
		ts_data->gesture_support = true;
	} else if (buf[0] == '0') {
		FTS_DEBUG("disable gesture");
		ts_data->gesture_support = false;
	}
	FTS_INPUT_UNLOCK(ts_data);
	return count;
}

static ssize_t fts_gesture_buf_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));
	int i, n;

	FTS_INPUT_LOCK(ts_data);
	n = snprintf(buf, 0x1000, "Gesture ID:%d\n", fts_gesture_data.gesture_id);
	n += snprintf(buf + n, 0x1000, "Gesture PointNum:%d\n", fts_gesture_data.point_num);
	n += snprintf(buf + n, 0x1000, "Gesture Points Buffer:\n");
	for (i = 0; i < FTS_GESTURE_POINTS_MAX; i++) {
		n += snprintf(buf + n, 0x1000, "%3d(%4d,%4d) ", i, fts_gesture_data.coordinate_x[i],
			      fts_gesture_data.coordinate_y[i]);
		if (i == 3)
			n += snprintf(buf + n, 0x1000, "\n");
	}
	n += snprintf(buf + n, 0x1000, "\n");
	FTS_INPUT_UNLOCK(ts_data);
	return n;
}

static ssize_t fts_gesture_buf_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	return -EPERM;
}

static ssize_t fts_gesture_bm_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));
	int n;

	FTS_INPUT_LOCK(ts_data);
	n = snprintf(buf, 0x1000, "gesture bmode:%d\n", gesture_bm_touch);
	FTS_INPUT_UNLOCK(ts_data);
	return n;
}

static ssize_t fts_gesture_bm_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts_data = spi_get_drvdata(to_spi_device(dev));
	int val = 0xff;

	FTS_INPUT_LOCK(ts_data);
	if (sscanf(buf, "%d", &val) == 1) {
		FTS_DEBUG("gesture bmode:%d->%d", gesture_bm_touch, val);
		gesture_bm_touch = val;
	}
	FTS_INPUT_UNLOCK(ts_data);
	return count;
}

static DEVICE_ATTR(fts_gesture_mode, 0644, fts_gesture_show, fts_gesture_store);
static DEVICE_ATTR(fts_gesture_buf, 0644, fts_gesture_buf_show, fts_gesture_buf_store);
static DEVICE_ATTR(fts_gesture_bm, 0644, fts_gesture_bm_show, fts_gesture_bm_store);

static struct attribute *fts_gesture_attrs[] = {
	&dev_attr_fts_gesture_mode.attr,
	&dev_attr_fts_gesture_buf.attr,
	&dev_attr_fts_gesture_bm.attr,
	NULL,
};

static struct attribute_group fts_gesture_group = {
	.attrs = fts_gesture_attrs,
};

int fts_gesture_init(struct fts_ts_data *ts_data)
{
	struct input_dev *input = ts_data->input_dev;
	int ret;

	input_set_capability(input, EV_KEY, KEY_F13);
	input_set_capability(input, EV_KEY, KEY_POWER);
	input_set_capability(input, EV_KEY, KEY_U);
	input_set_capability(input, EV_KEY, KEY_UP);
	input_set_capability(input, EV_KEY, KEY_DOWN);
	input_set_capability(input, EV_KEY, KEY_LEFT);
	input_set_capability(input, EV_KEY, KEY_RIGHT);
	input_set_capability(input, EV_KEY, KEY_O);
	input_set_capability(input, EV_KEY, KEY_E);
	input_set_capability(input, EV_KEY, KEY_M);
	input_set_capability(input, EV_KEY, KEY_L);
	input_set_capability(input, EV_KEY, KEY_W);
	input_set_capability(input, EV_KEY, KEY_S);
	input_set_capability(input, EV_KEY, KEY_V);
	input_set_capability(input, EV_KEY, KEY_C);
	input_set_capability(input, EV_KEY, KEY_Z);

	ret = sysfs_create_group(&ts_data->dev->kobj, &fts_gesture_group);
	if (ret) {
		FTS_ERROR("gesture sys node create fail");
		sysfs_remove_group(&ts_data->dev->kobj, &fts_gesture_group);
	}

	memset(&fts_gesture_data, 0, sizeof(fts_gesture_data));
	ts_data->gesture_support = true;

	if (ts_data->bus_type == FTS_SPI_BUS && (ts_data->ic_type < 0x26 || (u16)(ts_data->ic_type - 0x87) < 2)) {
		FTS_INFO("ic type:0x%02x,GESTURE_BM_TOUCH", ts_data->ic_type);
		gesture_bm_touch = true;
		ts_data->touch_size += 0x1c;
	}
	return 0;
}

int fts_gesture_exit(struct fts_ts_data *ts_data)
{
	sysfs_remove_group(&ts_data->dev->kobj, &fts_gesture_group);
	return 0;
}
