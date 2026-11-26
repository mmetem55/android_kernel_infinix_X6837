// SPDX-License-Identifier: GPL-2.0
/*
 * fts_sysfs.c -- sysfs nodes of the FocalTech driver (fts_attribute_group) and the factory test node
 */
#include "focaltech_core.h"

#define LOCK(ts)	mutex_lock(&(ts)->input_dev->mutex)
#define UNLOCK(ts)	mutex_unlock(&(ts)->input_dev->mutex)
#define TS(dev)		((struct fts_ts_data *)spi_get_drvdata(to_spi_device(dev)))

/* ---- fw version / register dump ---- */
static ssize_t fts_tpfwver_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	u8 cmd = FTS_REG_FW_VER, val = 0;
	ssize_t n;

	LOCK(ts);
	if (fts_read(&cmd, 1, &val, 1) >= 0 && val != 0xff && val != 0)
		n = snprintf(buf, 0x1000, "%02x\n", val);
	else
		n = snprintf(buf, 0x1000, "get tp fw version fail!\n");
	UNLOCK(ts);
	return n;
}

static ssize_t fts_tpfwver_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	return -EPERM;
}

static ssize_t fts_dumpreg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	static const struct { u8 reg; const char *name; } regs[] = {
		{ 0xa5, "Power Mode" }, { 0xa6, "FW Ver" }, { 0xe4, "LCD Initcode Ver" }, { 0xb5, "Param Ver" },
		{ 0xb6, "Param status" }, { 0xa8, "Vendor ID" }, { 0xd0, "Gesture Mode" }, { 0x8b, "charge stat" },
		{ 0x8f, "INT count" }, { 0x91, "ESD count" },
	};
	struct fts_ts_data *ts = TS(dev);
	int i, n = 0;

	LOCK(ts);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u8 cmd = regs[i].reg, v = 0;

		fts_read(&cmd, 1, &v, 1);
		n += snprintf(buf + n, 0x1000, "%s:0x%02x\n", regs[i].name, v);
	}
	UNLOCK(ts);
	return n;
}

static ssize_t fts_dumpreg_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	return -EPERM;
}

/* ---- rw_reg ---- */
static int rw_op_0, rw_op_1, rw_op_2, rw_op_3, rw_op_4;
static u8 *rw_op_5;

static int fts_hex(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c >= 'a' && c <= 'z')
		return c - 'a' + 10;
	if (c >= 'A' && c <= 'Z')
		return c - 'A' + 10;
	return -EINVAL;
}

static int fts_hex2(const char *s)
{
	int h = fts_hex(s[0]), l = fts_hex(s[1]);

	if (h < 0 || l < 0)
		return -EINVAL;
	return (h << 4) | l;
}

static ssize_t fts_tprwreg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	int n, i;

	LOCK(ts);
	if (rw_op_2 < 0) {
		n = snprintf(buf, 0x1000, "Invalid cmd line\n");
	} else if (rw_op_2 == 1) {
		if (!(rw_op_0 & 1))
			n = rw_op_4 == 0 ? snprintf(buf, 0x1000, "Read %02X: %02X\n", rw_op_1, rw_op_3) :
					   snprintf(buf, 0x1000, "Read %02X failed, ret: %d\n", rw_op_1, rw_op_4);
		else
			n = rw_op_4 == 0 ? snprintf(buf, 0x1000, "Write %02X, %02X success\n", rw_op_1, rw_op_3) :
					   snprintf(buf, 0x1000, "Write %02X failed, ret: %d\n", rw_op_1, rw_op_4);
	} else if (!(rw_op_0 & 1)) {
		n = snprintf(buf, 0x1000, "Read Reg: [%02X]-[%02X]\n", rw_op_1, rw_op_1 + rw_op_2);
		n += snprintf(buf + n, 0x1000, "Result: ");
		if (rw_op_4 == 0) {
			if (rw_op_5) {
				for (i = 0; i < rw_op_2; i++)
					n += snprintf(buf + n, 0x1000, "%02X ", rw_op_5[i]);
				n += snprintf(buf + n, 0x1000, "\n");
			}
		} else {
			n += snprintf(buf + n, 0x1000, "failed, ret: %d\n", rw_op_4);
		}
	} else {
		n = snprintf(buf, 0x1000, "Write Reg: [%02X]-[%02X]\n", rw_op_1, rw_op_2 + rw_op_1 - 1);
		n += snprintf(buf + n, 0x1000, "Write Data: ");
		if (rw_op_5) {
			for (i = 1; i < rw_op_2; i++)
				n += snprintf(buf + n, 0x1000, "%02X ", rw_op_5[i]);
			n += snprintf(buf + n, 0x1000, "\n");
		}
		if (rw_op_4 == 0)
			n += snprintf(buf + n, 0x1000, "Result: success\n");
		else
			n += snprintf(buf + n, 0x1000, "Result: failed, ret: %d\n", rw_op_4);
	}
	UNLOCK(ts);
	return n;
}

/* "<reg><val>" (4 chars) writes one register, "1<reg><len>" reads len bytes, "0<reg><len><data...>" writes */
static ssize_t fts_tprwreg_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);
	long cmdlen = count - 1;
	ssize_t ret = count;
	int i;

	LOCK(ts);
	kfree(rw_op_5);
	rw_op_5 = NULL;
	FTS_DEBUG("cmd len: %ld, buf: %s", cmdlen, buf);

	if (count == 5) {
		/* two hex bytes: write one register */
		int reg = fts_hex2(buf), val = fts_hex2(buf + 2);

		rw_op_0 = 1;
		rw_op_2 = 1;
		rw_op_1 = reg < 0 ? -22 : reg;
		rw_op_3 = val < 0 ? -22 : val;
		{
			u8 w[2] = { rw_op_1, rw_op_3 };

			rw_op_4 = fts_write(w, 2);
		}
		if (rw_op_4 < 0)
			FTS_ERROR("Could not write 0x%02x", rw_op_3);
		else {
			FTS_INFO("Write 0x%02x, %d bytes successful", rw_op_3, rw_op_2);
			rw_op_4 = 0;
		}
		goto out;
	}
	if (count == 3) {
		/* one hex byte: read one register */
		int reg = fts_hex2(buf);
		u8 v = 0, cmd;

		rw_op_0 = 0;
		rw_op_2 = 1;
		rw_op_1 = reg < 0 ? -22 : reg;
		cmd = rw_op_1;
		rw_op_4 = fts_read(&cmd, 1, &v, 1);
		rw_op_3 = v;
		if (rw_op_4 < 0)
			FTS_ERROR("Could not read 0x%02x", rw_op_1);
		else {
			FTS_INFO("read 0x%02x, %d bytes successful", rw_op_1, rw_op_2);
			rw_op_4 = 0;
		}
		goto out;
	}
	if (cmdlen < 5) {
		FTS_ERROR("Invalid cmd buffer");
		ret = -EINVAL;
		goto out;
	}

	{
		int reg = fts_hex2(buf + 1), len = fts_hex2(buf + 3);

		rw_op_1 = reg < 0 ? 0xea : reg;
		len = len < 0 ? -22 : len;
		if (buf[0] != '1') {
			if ((long)(len * 2 + 5) > cmdlen) {
				pr_err("data invalided!\n");
				rw_op_2 = -22;
				FTS_ERROR("cmd buffer error!");
				goto out;
			}
			FTS_DEBUG("write %02X, %d bytes", rw_op_1, len);
			rw_op_2 = len + 1;
			rw_op_0 = 1;
		} else {
			rw_op_0 = 0;
			rw_op_2 = len;
			FTS_DEBUG("read %02X, %d bytes", rw_op_1, len);
		}
		if (rw_op_2 > 0) {
			rw_op_5 = kzalloc(rw_op_2, GFP_KERNEL);
			if (!rw_op_5) {
				FTS_ERROR("allocate memory failed!\n");
				rw_op_2 = -ENOMEM;
				FTS_ERROR("cmd buffer error!");
				goto out;
			}
			if (rw_op_0 & 1) {
				rw_op_5[0] = rw_op_1;
				FTS_DEBUG("write buffer: ");
				for (i = 1; i < rw_op_2; i++) {
					int b = fts_hex2(buf + 3 + 2 * i);

					rw_op_5[i] = b < 0 ? 0xea : b;
				}
			}
		}
	}

	if (rw_op_0 & 1) {
		rw_op_4 = fts_write(rw_op_5, rw_op_2);
		if (rw_op_4 < 0)
			FTS_ERROR("Could not write 0x%02x", rw_op_1);
		else {
			FTS_INFO("Write 0x%02x, %d bytes successful", rw_op_1, rw_op_2);
			rw_op_4 = 0;
		}
	} else {
		u8 cmd = rw_op_1;

		rw_op_4 = fts_read(&cmd, 1, rw_op_5, rw_op_2);
		if (rw_op_4 < 0)
			FTS_ERROR("Could not read 0x%02x", rw_op_1);
		else
			rw_op_4 = 0;
	}
out:
	UNLOCK(ts);
	return ret;
}

/* ---- upgrade ---- */
static ssize_t fts_fwupgradebin_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return -EPERM;
}

static ssize_t fts_fwupgradebin_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);
	char name[0x80];

	if (count < 2 || count > 0x5f + 1) {
		FTS_ERROR("fw bin name's length(%zu) fail", count);
		return -EINVAL;
	}
	snprintf(name, sizeof(name), "%s", buf);
	if (count - 1 < sizeof(name))
		name[count - 1] = '\0';
	FTS_INFO("upgrade with bin file through sysfs node");
	LOCK(ts);
	fts_upgrade_bin(name, false);
	UNLOCK(ts);
	return count;
}

static ssize_t fts_fwforceupg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return -EPERM;
}

static ssize_t fts_fwforceupg_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);
	char name[0x80];

	if (count < 2 || count > 0x5f + 1) {
		FTS_ERROR("fw bin name's length(%zu) fail", count);
		return -EINVAL;
	}
	snprintf(name, sizeof(name), "%s", buf);
	if (count - 1 < sizeof(name))
		name[count - 1] = '\0';
	FTS_INFO("force upgrade through sysfs node");
	LOCK(ts);
	fts_upgrade_bin(name, false);
	UNLOCK(ts);
	return count;
}

/* ---- info / control ---- */
static ssize_t fts_driverinfo_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	struct fts_ts_platform_data *p = ts->pdata;
	int n;

	LOCK(ts);
	n = snprintf(buf, 0x1000, "Driver Ver:%s\n", FTS_DRIVER_VERSION);
	n += snprintf(buf + n, 0x1000, "Resolution:(%d,%d)~(%d,%d)\n", p->x_min, p->y_min, p->x_max, p->y_max);
	n += snprintf(buf + n, 0x1000, "Max Touchs:%d\n", p->max_touch_number);
	n += snprintf(buf + n, 0x1000, "reset gpio:%d,int gpio:%d,irq:%d\n", p->reset_gpio, p->irq_gpio, ts->irq);
	n += snprintf(buf + n, 0x1000, "IC ID:0x%02x%02x\n", ts->chip_id_h, ts->chip_id_l);
	UNLOCK(ts);
	return n;
}

static ssize_t fts_driverinfo_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	return -EPERM;
}

static ssize_t fts_hw_reset_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	int n;

	LOCK(ts);
	fts_reset_proc(0);
	n = snprintf(buf, 0x1000, "hw reset executed\n");
	UNLOCK(ts);
	return n;
}

static ssize_t fts_hw_reset_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	return -EPERM;
}

static ssize_t fts_irq_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	struct irq_desc *desc = irq_to_desc(ts->irq);

	return snprintf(buf, 0x1000, "irq_depth:%d\n", desc ? desc->depth : -1);
}

static ssize_t fts_irq_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);

	LOCK(ts);
	if (buf[0] == '0') {
		FTS_INFO("disable irq");
		fts_irq_disable();
	} else if (buf[0] == '1') {
		FTS_INFO("enable irq");
		fts_irq_enable();
	}
	UNLOCK(ts);
	return count;
}

static ssize_t fts_bootmode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	int n;

	LOCK(ts);
	n = snprintf(buf, 0x1000, ts->boot_mode == 1 ? "tp is in fw mode\n" : "tp is in boot mode\n");
	UNLOCK(ts);
	return n;
}

static ssize_t fts_bootmode_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);

	LOCK(ts);
	if (buf[0] == '1') {
		FTS_INFO("[EX-FUN]set to boot mode");
		ts->boot_mode = 0;
	} else if (buf[0] == '0') {
		FTS_INFO("[EX-FUN]set to fw mode");
		ts->boot_mode = 1;
	}
	UNLOCK(ts);
	return count;
}

static ssize_t fts_tpbuf_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	int n, i;

	LOCK(ts);
	n = snprintf(buf, 0x1000, "touch point buffer:\n");
	for (i = 0; i < 0x3e; i++)
		n += snprintf(buf + n, 0x1000, "%02x ", ts->touch_buf[i]);
	n += snprintf(buf + n, 0x1000, "\n");
	UNLOCK(ts);
	return n;
}

static ssize_t fts_tpbuf_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	return -EPERM;
}

static ssize_t fts_log_level_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	int n;

	LOCK(ts);
	n = snprintf(buf, 0x1000, "log level:%d\n", ts->log_level);
	UNLOCK(ts);
	return n;
}

static ssize_t fts_log_level_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);
	int v = 0;

	LOCK(ts);
	sscanf(buf, "%d", &v);
	FTS_DEBUG("log level:%d->%d", ts->log_level, v);
	ts->log_level = v;
	UNLOCK(ts);
	return count;
}

static ssize_t fts_pen_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	int n;

	LOCK(ts);
	n = snprintf(buf, 0x1000, "pen event:%s\n", ts->pen_hover ? "hover" : "default");
	UNLOCK(ts);
	return n;
}

static ssize_t fts_pen_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);
	int v = 0;

	LOCK(ts);
	sscanf(buf, "%d", &v);
	FTS_DEBUG("pen event:%d->%d", ts->pen_hover, v);
	ts->pen_hover = v;
	UNLOCK(ts);
	return count;
}

static ssize_t fts_touchsize_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	int n;

	LOCK(ts);
	n = snprintf(buf, 0x1000, "touch size:%d\n", ts->touch_size);
	UNLOCK(ts);
	return n;
}

static ssize_t fts_touchsize_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);
	int v = 0;

	LOCK(ts);
	sscanf(buf, "%d", &v);
	if ((u32)(v - 3) < 0xffd) {
		FTS_DEBUG("touch size:%d->%d", ts->touch_size, v);
		ts->touch_size = v;
	} else {
		FTS_DEBUG("touch size:%d invalid", v);
	}
	UNLOCK(ts);
	return count;
}

static ssize_t fts_tamode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct fts_ts_data *ts = TS(dev);
	int n;

	LOCK(ts);
	n = snprintf(buf, 0x1000, "touch analysis:%s\n", ts->ta_mode ? "Enable" : "Disable");
	UNLOCK(ts);
	return n;
}

static ssize_t fts_tamode_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct fts_ts_data *ts = TS(dev);
	int v = 0;

	LOCK(ts);
	sscanf(buf, "%d", &v);
	ts->ta_mode = v != 0;
	FTS_DEBUG("set touch analysis:%d", v);
	UNLOCK(ts);
	return count;
}

static DEVICE_ATTR(fts_fw_version, 0644, fts_tpfwver_show, fts_tpfwver_store);
static DEVICE_ATTR(fts_rw_reg, 0644, fts_tprwreg_show, fts_tprwreg_store);
static DEVICE_ATTR(fts_dump_reg, 0644, fts_dumpreg_show, fts_dumpreg_store);
static DEVICE_ATTR(fts_upgrade_bin, 0644, fts_fwupgradebin_show, fts_fwupgradebin_store);
static DEVICE_ATTR(fts_force_upgrade, 0644, fts_fwforceupg_show, fts_fwforceupg_store);
static DEVICE_ATTR(fts_driver_info, 0644, fts_driverinfo_show, fts_driverinfo_store);
static DEVICE_ATTR(fts_hw_reset, 0644, fts_hw_reset_show, fts_hw_reset_store);
static DEVICE_ATTR(fts_irq, 0644, fts_irq_show, fts_irq_store);
static DEVICE_ATTR(fts_boot_mode, 0644, fts_bootmode_show, fts_bootmode_store);
static DEVICE_ATTR(fts_touch_point, 0644, fts_tpbuf_show, fts_tpbuf_store);
static DEVICE_ATTR(fts_log_level, 0644, fts_log_level_show, fts_log_level_store);
static DEVICE_ATTR(fts_pen, 0644, fts_pen_show, fts_pen_store);
static DEVICE_ATTR(fts_touch_size, 0644, fts_touchsize_show, fts_touchsize_store);
static DEVICE_ATTR(fts_ta_mode, 0644, fts_tamode_show, fts_tamode_store);

static struct attribute *fts_attrs[] = {
	&dev_attr_fts_fw_version.attr,
	&dev_attr_fts_rw_reg.attr,
	&dev_attr_fts_dump_reg.attr,
	&dev_attr_fts_upgrade_bin.attr,
	&dev_attr_fts_force_upgrade.attr,
	&dev_attr_fts_driver_info.attr,
	&dev_attr_fts_hw_reset.attr,
	&dev_attr_fts_irq.attr,
	&dev_attr_fts_boot_mode.attr,
	&dev_attr_fts_touch_point.attr,
	&dev_attr_fts_log_level.attr,
	&dev_attr_fts_pen.attr,
	&dev_attr_fts_touch_size.attr,
	&dev_attr_fts_ta_mode.attr,
	NULL,
};

static struct attribute_group fts_attribute_group = {
	.attrs = fts_attrs,
};

int fts_create_sysfs(struct fts_ts_data *ts_data)
{
	int ret = sysfs_create_group(&ts_data->dev->kobj, &fts_attribute_group);

	if (ret) {
		FTS_ERROR("[EX]: sysfs_create_group() failed!!");
		sysfs_remove_group(&ts_data->dev->kobj, &fts_attribute_group);
		return -ENOMEM;
	}
	FTS_INFO("[EX]: sysfs_create_group() succeeded!!");
	return 0;
}

int fts_remove_sysfs(struct fts_ts_data *ts_data)
{
	sysfs_remove_group(&ts_data->dev->kobj, &fts_attribute_group);
	return 0;
}
