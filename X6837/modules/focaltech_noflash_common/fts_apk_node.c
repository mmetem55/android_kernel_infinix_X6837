// SPDX-License-Identifier: GPL-2.0
/*
 * fts_apk_node.c -- /proc/ftxxxx-debug (apk debug channel) and /proc/fts_ta (touch analysis stream)
 */
#include "focaltech_core.h"

#define PROC_UPGRADE			0
#define PROC_READ_REGISTER		1
#define PROC_WRITE_REGISTER		2
#define PROC_WRITE_DATA			6
#define PROC_READ_DATA			7
#define PROC_SET_TEST_FLAG		8
#define PROC_SET_SLAVE_ADDR		10
#define PROC_HW_RESET			11
#define PROC_SET_BOOT_MODE		13
#define PROC_ENTER_TEST_ENVIRONMENT	14
#define PROC_WRITE_DATA_DIRECT		16
#define PROC_READ_DATA_DIRECT		17
#define PROC_CONFIGURE			18
#define PROC_CONFIGURE_INTR_LEVEL	20
#define PROC_GET_DRIVER_INFO		21

struct fts_proc_state {
	u8 opmode;			/* 0x218 */
	u8 cmd_len;			/* 0x219 */
	u8 cmd[8];			/* 0x21a */
};

static struct fts_proc_state proc_state;

static ssize_t fts_debug_write(struct file *filp, const char __user *buff, size_t count, loff_t *ppos)
{
	struct fts_ts_data *ts_data = pde_data(file_inode(filp));
	u8 *wbuf, tmp[0x100];
	int ret = 0, len;

	if (count < 1 || count > 0x1000) {
		FTS_ERROR("apk proc count(%zu) fail", count);
		return -EINVAL;
	}
	wbuf = count <= sizeof(tmp) ? tmp : kzalloc(count, GFP_KERNEL);
	if (!wbuf) {
		FTS_ERROR("apk proc wirte buf zalloc fail");
		return -ENOMEM;
	}
	if (copy_from_user(wbuf, buff, count)) {
		FTS_ERROR("[APK]: copy from user error!!");
		ret = -EFAULT;
		goto out;
	}

	proc_state.opmode = wbuf[0];
	len = count - 1;

	if (ts_data->esdcheck_support)
		fts_esdcheck_proc_busy(ts_data, true);

	switch (proc_state.opmode) {
	case PROC_READ_REGISTER:
		proc_state.cmd[0] = wbuf[1];
		break;
	case PROC_WRITE_REGISTER:
		ret = fts_write(wbuf + 1, 2);
		if (ret < 0)
			FTS_ERROR("PROC_WRITE_REGISTER write error");
		break;
	case PROC_WRITE_DATA:
		ret = fts_write(wbuf + 1, len);
		if (ret < 0)
			FTS_ERROR("PROC_WRITE_DATA write error");
		break;
	case PROC_READ_DATA:
		proc_state.cmd_len = len;
		memcpy(proc_state.cmd, wbuf + 1, min_t(int, len, sizeof(proc_state.cmd)));
		if (ts_data->bus_type == FTS_I2C_BUS && fts_write(wbuf + 1, len) < 0)
			FTS_ERROR("PROC_READ_DATA write error");
		break;
	case PROC_SET_TEST_FLAG:
		FTS_DEBUG("[APK]: PROC_SET_TEST_FLAG = %x", wbuf[1]);
		if (wbuf[1] == 0) {
			FTS_DEBUG("ESD check start");
			fts_esdcheck_switch(ts_data, true);
		} else {
			FTS_DEBUG("ESD check stop");
			fts_esdcheck_switch(ts_data, false);
		}
		break;
	case PROC_SET_SLAVE_ADDR:
		fts_bus_configure(ts_data);
		break;
	case PROC_HW_RESET:
		if (strncmp((char *)(wbuf + 1), "reset", 5) == 0) {
			FTS_INFO("APK execute HW Reset");
			fts_reset_proc(0);
		}
		break;
	case PROC_SET_BOOT_MODE:
		FTS_DEBUG("[APK]: PROC_SET_BOOT_MODE = %x", wbuf[1]);
		ts_data->boot_mode = wbuf[1] == 0 ? 0 : 1;
		break;
	case PROC_ENTER_TEST_ENVIRONMENT:
		FTS_DEBUG("[APK]: PROC_ENTER_TEST_ENVIRONMENT = %x", wbuf[1]);
		if (wbuf[1] == 0)
			fts_enter_test_environment(false);
		else
			fts_enter_test_environment(true);
		break;
	case PROC_WRITE_DATA_DIRECT:
	case PROC_READ_DATA_DIRECT:
	case PROC_CONFIGURE:
	case PROC_CONFIGURE_INTR_LEVEL:
		/* direct bus access and bus reconfiguration are not available over the shared SPI frame layer */
		break;
	default:
		break;
	}

	if (ts_data->esdcheck_support)
		fts_esdcheck_proc_busy(ts_data, false);
	ret = ret < 0 ? ret : (int)count;
out:
	if (wbuf != tmp)
		kfree(wbuf);
	return ret;
}

static ssize_t fts_debug_read(struct file *filp, char __user *buff, size_t count, loff_t *ppos)
{
	struct fts_ts_data *ts_data = pde_data(file_inode(filp));
	u8 *rbuf, tmp[0x100];
	int ret = 0, n = count;

	if (count < 1) {
		FTS_ERROR("apk proc read count(%zu) fail", count);
		return -EINVAL;
	}
	rbuf = count <= sizeof(tmp) ? tmp : kzalloc(count, GFP_KERNEL);
	if (!rbuf) {
		FTS_ERROR("apk proc buf zalloc fail");
		return -ENOMEM;
	}

	switch (proc_state.opmode) {
	case PROC_READ_REGISTER:
		ret = fts_read(&proc_state.cmd[0], 1, rbuf, 1);
		if (ret < 0)
			FTS_ERROR("PROC_READ_REGISTER read error");
		n = 1;
		ret = ret < 0 ? ret : 1;
		break;
	case PROC_READ_DATA:
		if (ts_data->bus_type == FTS_SPI_BUS) {
			ret = fts_read(proc_state.cmd, proc_state.cmd_len, rbuf, count);
			if (ret < 0)
				FTS_ERROR("PROC_READ_DATA read error");
			else
				ret = count;
		}
		break;
	case PROC_GET_DRIVER_INFO:
		if (count >= 0x40) {
			rbuf[0] = ts_data->bus_type;
			snprintf(rbuf + 0x20, count - 0x20, "%s", FTS_DRIVER_VERSION);
			ret = count;
			break;
		}
		ret = 0;
		goto out;
	default:
		ret = 0;
		goto out;
	}

	if (ret >= 0 && n > 0 && copy_to_user(buff, rbuf, n)) {
		FTS_ERROR("copy to user error");
		ret = -EFAULT;
	}
out:
	if (rbuf != tmp)
		kfree(rbuf);
	return ret;
}

static const struct proc_ops fts_proc_fops = {
	.proc_read = fts_debug_read,
	.proc_write = fts_debug_write,
};

/* ---- fts_ta: touch analysis stream ---- */
static int fts_ta_open(struct inode *inode, struct file *file)
{
	struct fts_ts_data *ts_data = pde_data(inode);

	if (ts_data->ta_mode) {
		FTS_INFO("fts_ta open");
		ts_data->ta_buf = kzalloc(0x1000, GFP_KERNEL);
		if (!ts_data->ta_buf) {
			FTS_ERROR("kzalloc for ta_buf fails");
			return -ENOMEM;
		}
	}
	return 0;
}

static ssize_t fts_ta_read(struct file *filp, char __user *buff, size_t count, loff_t *ppos)
{
	struct fts_ts_data *ts_data = pde_data(file_inode(filp));
	int n, ret;

	if (!ts_data->ta_mode || !ts_data->ta_buf) {
		FTS_ERROR("touch_analysis is disabled, or ta_buf is NULL");
		return -EINVAL;
	}

	if (!(filp->f_flags & O_NONBLOCK)) {
		ts_data->ta_flag = true;
		ret = wait_event_interruptible(ts_data->ts_waitqueue, !ts_data->ta_flag);
		if (ret)
			return ret;
	}

	n = min_t(u32, count, ts_data->ta_len);
	if (n > 0 && copy_to_user(buff, ts_data->ta_buf, n)) {
		FTS_ERROR("copy to user error");
		return -EFAULT;
	}
	return n;
}

static int fts_ta_release(struct inode *inode, struct file *file)
{
	struct fts_ts_data *ts_data = pde_data(inode);

	if (ts_data->ta_mode) {
		FTS_INFO("fts_ta close");
		ts_data->ta_flag = false;
		kfree(ts_data->ta_buf);
		ts_data->ta_buf = NULL;
	}
	return 0;
}

static const struct proc_ops fts_procta_fops = {
	.proc_open = fts_ta_open,
	.proc_read = fts_ta_read,
	.proc_release = fts_ta_release,
};

int fts_create_apk_debug_channel(struct fts_ts_data *ts_data)
{
	int ret = 0;

	ts_data->proc = proc_create_data("ftxxxx-debug", 0777, NULL, &fts_proc_fops, ts_data);
	if (!ts_data->proc) {
		FTS_ERROR("create proc entry fail");
		ret = -ENOMEM;
	} else {
		ts_data->proc_ta = proc_create_data("fts_ta", 0777, NULL, &fts_procta_fops, ts_data);
		if (!ts_data->proc_ta) {
			FTS_ERROR("create proc_ta entry fail");
			ret = -ENOMEM;
		} else {
			FTS_INFO("Create proc entry success!");
		}
	}
	return ret;
}

void fts_release_apk_debug_channel(struct fts_ts_data *ts_data)
{
	if (ts_data->proc)
		proc_remove(ts_data->proc);
	if (ts_data->proc_ta)
		proc_remove(ts_data->proc_ta);
}
