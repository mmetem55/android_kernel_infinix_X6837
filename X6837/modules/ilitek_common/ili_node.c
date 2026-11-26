// SPDX-License-Identifier: GPL-2.0
/*
 * ili_node.c -- proc nodes under /proc/ilitek
 * ilitek_common.ko (ILITEK TDDI v3.0.9.2.230412, Transsion)
 *
 * Node names, modes and text outputs follow the binary.  The ioctl/command interface covers
 * the register, reset, mode, version, ICE, wrapper and DDI commands; the benchmark/dump
 * helpers that need filp_open() are not available on GKI and print the same notice as the stock driver.
 */
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/ioctl.h>
#include <linux/compat.h>
#include "ilitek_v3.h"

char g_user_buf[0x1000];
static struct proc_dir_entry *proc_dir_ilitek;
static int ilitek_node_ioctl_i2c_rw_length;
static u8 fw_cmd_buff[0x1000 + 8];
static u8 dbg_msg_switch, dbg_all_switch;
static u8 rw_reg_buf[0x20];

struct ili_slot {
	u8 mark;
	u8 pad[7];
	u8 *buf;
};

#define ILI_NODE_BLOCK_WQ()						\
	bool wq_esd = ilits->wq_esd_on, wq_bat = ilits->wq_bat_on;	\
	do {								\
		if (wq_esd && (ilits->esd_enable || ilits->wq_bat_enable))	\
			ili_wq_ctrl(0, 0);				\
		if (wq_bat && ilits->wq_bat_enable)			\
			ili_wq_ctrl(1, 0);				\
	} while (0)

#define ILI_NODE_RESTORE_WQ()						\
	do {								\
		if (wq_esd)						\
			ili_wq_ctrl(0, 1);				\
		if (wq_bat)						\
			ili_wq_ctrl(1, 1);				\
	} while (0)

#define ILI_NODE_CHECK_RESET()						\
	do {								\
		if (atomic_read(&ilits->tp_reset) == 1) {		\
			ipio_err("ignore request! tp reset atomic is START.\n");	\
			return -EINVAL;					\
		}							\
	} while (0)

static ssize_t ili_node_send(char __user *buf, loff_t *pos, int len, const char *who)
{
	if (len < 0)
		return -EINVAL;
	if (copy_to_user(buf, g_user_buf, len))
		ipio_err("Failed to copy data to user space\n");
	*pos += len;
	return len;
}

/* ---- simple status nodes ---- */
static ssize_t ilitek_proc_fw_process_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	memset(g_user_buf, 0, sizeof(g_user_buf));
	len = snprintf(g_user_buf, sizeof(g_user_buf), "%02d\n", ilits->fw_upgrade_status);
	ipio_info("update status = %d\n", ilits->fw_upgrade_status);
	if (copy_to_user(buf, &ilits->fw_upgrade_status, len))
		ipio_err("Failed to copy data to user space\n");
	*pos = len;
	return len;
}

static ssize_t ilitek_node_fw_upgrade_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int ret, abs_ret, len;
	const char *msg = NULL;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	{
		ILI_NODE_BLOCK_WQ();

		ipio_info("Prepar to upgarde firmware\n");
		mutex_lock(&ilits->touch_mutex);
		memset(g_user_buf, 0, sizeof(g_user_buf));

		ilits->no_fw_reload = 1;
		ilits->ignore_ili_file = 1;
		ret = ili_fw_upgrade_handler();
		ilits->ignore_ili_file = 0;
		ilits->no_fw_reload = 0;

		abs_ret = ret < 0 ? -ret : ret;
		len = snprintf(g_user_buf, sizeof(g_user_buf), "%3d ", ret == 0 ? 1 : abs_ret);
		len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "%s\n",
				ret != 0 ? "Upgrade firmware = FAIL" : "Upgrade firmware = PASS");

		switch (abs_ret) {
		case 0x73: msg = "Failed to convert hex/ili file, abort!"; break;
		case 0x74: msg = "Failed to operate ice mode, abort!"; break;
		case 0x75: msg = "CRC not matched, abort!"; break;
		case 0x76: msg = "Failed to do reset, abort!"; break;
		case 0x77: msg = "Failed to erase flash, abort!"; break;
		case 0x78: msg = "Failed to program flash, abort!"; break;
		case 0x79: msg = "Failed to hex file interface no match, abort!"; break;
		case 0xc:  msg = "Failed to allocate memory, abort!"; break;
		}
		if (msg)
			len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "%s\n", msg);

		ili_node_send(buf, pos, len, __func__);
		ILI_NODE_RESTORE_WQ();
		mutex_unlock(&ilits->touch_mutex);
	}
	return len;
}

static ssize_t ilitek_proc_debug_level_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	memset(g_user_buf, 0, sizeof(g_user_buf));
	debug_en = !debug_en;
	ipio_info(" %s debug level = %x\n", debug_en ? "Disable" : "Enable", debug_en);
	len = snprintf(g_user_buf, sizeof(g_user_buf), "debug level : %s\n", debug_en ? "Enable" : "Disable");
	return ili_node_send(buf, pos, len, __func__);
}

static const char *mp_err_msg(int code)
{
	switch (code) {
	case 0x65: return "Protocol version isn't matched, abort!";
	case 0x67: return "Not found ini file, abort!";
	case 0x68: return "Failed to get timing info, abort!";
	case 0x6b: return "Failed to allocated memory, abort!";
	case 0x6f: return "Failed to switch MP mode, abort!";
	case 0x70: return "FW still upgrading, abort!";
	case 0x71: return "MP formula is null, abort!";
	case 0x72: return "Failed to get mp parameter, abort!";
	default: return NULL;
	}
}

static ssize_t ilitek_node_mp_test(char __user *buf, loff_t *pos, bool lcm_on)
{
	int ret, code, off;
	const char *m;
	ILI_NODE_BLOCK_WQ();

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;

	ipio_info("Run MP test with LCM %s\n", lcm_on ? "on" : "off");
	mutex_lock(&ilits->touch_mutex);
	ipio_err("Failed to create directory for mp_test\n");
	memset(g_user_buf, 0, sizeof(g_user_buf));
	ilits->f_80c = 0;

	ret = ili_mp_test_handler(g_user_buf, lcm_on);
	code = ret < 0 ? -ret : ret;
	ipio_info("MP TEST %s, Error code = %d\n", ret >= 0 ? "PASS" : "FAIL", code);

	g_user_buf[0] = 3;
	g_user_buf[1] = code;
	off = ilits->f_80c + 2;
	off += snprintf(g_user_buf + off, sizeof(g_user_buf) - off, "MP TEST %s\n", ret >= 0 ? "PASS" : "FAIL");
	m = mp_err_msg(g_user_buf[1]);
	if (m)
		off += snprintf(g_user_buf + off, sizeof(g_user_buf) - off, "%s\n", m);

	ili_node_send(buf, pos, off, __func__);
	ILI_NODE_RESTORE_WQ();
	mutex_unlock(&ilits->touch_mutex);
	return off;
}

static ssize_t ilitek_node_mp_lcm_on_test_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	return ilitek_node_mp_test(buf, pos, true);
}

static ssize_t ilitek_node_mp_lcm_off_test_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	return ilitek_node_mp_test(buf, pos, false);
}

static ssize_t ilitek_proc_fw_pc_counter_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	memset(g_user_buf, 0, sizeof(g_user_buf));
	ili_ic_get_pc_counter(0);
	len = snprintf(g_user_buf, sizeof(g_user_buf), "pc = 0x%x, latch = 0x%x\n", ilits->f_5d4, ilits->f_5d8);
	return ili_node_send(buf, pos, len, __func__);
}

static ssize_t ilitek_node_ver_info_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	struct ilitek_ic_info *c = ilits->chip;
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	mutex_lock(&ilits->touch_mutex);
	memset(g_user_buf, 0, sizeof(g_user_buf));
	len = snprintf(g_user_buf, sizeof(g_user_buf), "CHIP ID = %x\n", c->chip_id);
	len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "FW version = %d.%d.%d.%d\n",
			c->fw_ver >> 24, c->fw_ver >> 16 & 0xff, c->fw_ver >> 8 & 0xff, c->fw_ver & 0xff);
	len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "FW MP version = %d.%d.%d.%d\n",
			c->fw_mp_ver >> 24, c->fw_mp_ver >> 16 & 0xff, c->fw_mp_ver >> 8 & 0xff, c->fw_mp_ver & 0xff);
	if (ilits->protocol->core_ver_len == 5)
		len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "Core version = %d.%d.%d\n",
				c->core_ver >> 24, c->core_ver >> 16 & 0xff, c->core_ver >> 8 & 0xff);
	else
		len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "Core version = %d.%d.%d.%d\n",
				c->core_ver >> 24, c->core_ver >> 16 & 0xff, c->core_ver >> 8 & 0xff, c->core_ver & 0xff);
	len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "Protocol version = %d.%d.%d\n",
			ilits->protocol->ver >> 16, ilits->protocol->ver >> 8 & 0xff, ilits->protocol->ver & 0xff);
	len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "Driver version = %s\n", "3.0.9.2.230412");
	ili_node_send(buf, pos, len, __func__);
	mutex_unlock(&ilits->touch_mutex);
	return len;
}

static ssize_t ilitek_node_change_list_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	mutex_lock(&ilits->touch_mutex);
	memset(g_user_buf, 0, sizeof(g_user_buf));
	len = snprintf(g_user_buf, sizeof(g_user_buf),
		       "================= Change list =================\n[Drive version] = %s\n"
		       "========================================\n", "3.0.9.2.230412");
	ili_node_send(buf, pos, len, __func__);
	mutex_unlock(&ilits->touch_mutex);
	return len;
}

/* ---- MP result (seq_file) ---- */
static int ilitek_proc_mp_result_show(struct seq_file *m, void *v)
{
	seq_printf(m, "mp result is NULL\n");
	ipio_info("mp result is NULL\n");
	return 0;
}

static int proc_show_mp_test_result_read(struct inode *inode, struct file *file)
{
	if (atomic_read(&ilits->tp_reset) == 1) {
		ipio_err("ignore request! tp reset atomic is START.\n");
		return -EINVAL;
	}
	return single_open(file, ilitek_proc_mp_result_show, NULL);
}

/* ---- firmware command (raw wrapper access) ---- */
static ssize_t ilitek_proc_fw_cmd_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	u16 rlen = get_unaligned_be16(fw_cmd_buff), wlen = get_unaligned_be16(fw_cmd_buff + 2);
	u8 *rbuf = NULL;
	int len, i;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	mutex_lock(&ilits->touch_mutex);
	memset(g_user_buf, 0, sizeof(g_user_buf));
	ipio_info("fw_cmd read wrap_wlen = %d, wrap_rlen = %d\n", wlen, rlen);
	if (rlen > 0x1000 || wlen > 0x1000) {
		ipio_err("ERROR! R/W len is largn than ioctl buf\n");
		mutex_unlock(&ilits->touch_mutex);
		return -ERANGE;
	}
	if (rlen) {
		rbuf = kzalloc(0x1000, GFP_KERNEL);
		if (!rbuf) {
			ipio_err("Failed to allocate mem\n");
			mutex_unlock(&ilits->touch_mutex);
			return -ENOMEM;
		}
	}
	((ili_wrapper_t)ilits->wrapper)(fw_cmd_buff + 4, wlen, rbuf, rlen, ilits->ice_stat == 0, ilits->tp_mode == 1);
	ili_dump_data(fw_cmd_buff + 4, 8, wlen, 0x10, "write fw data:");
	if (!rlen) {
		memcpy(g_user_buf, "Ack", 3);
		len = 3;
	} else {
		ili_dump_data(rbuf, 8, rlen, 0x10, "read fw data:");
		for (i = 0, len = 0; i < rlen && len < 0x1000; i++)
			len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "%02X", rbuf[i]);
	}
	len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "\n");
	kfree(rbuf);
	ili_node_send(buf, pos, len, __func__);
	mutex_unlock(&ilits->touch_mutex);
	return len;
}

/* tokens are separated by ',' or whitespace; "0x.." is hex, otherwise decimal */
static int ili_node_tokens(char *s, long *tok, int max)
{
	int n = 0;
	char *p;

	while ((p = strsep(&s, ", \t\n")) != NULL && n < max) {
		if (!*p)
			continue;
		tok[n++] = (p[0] == '0' && (p[1] | 0x20) == 'x') ? (long)ili_str2hex(p) : (long)ili_katoi(p);
	}
	return n;
}

static ssize_t ilitek_proc_fw_cmd_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	long tok[0x20];
	char *kbuf;
	int cnt, i;

	if (n == 0 || n > 0x1000)
		return -EINVAL;
	kbuf = memdup_user_nul(buf, n);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);
	memset(fw_cmd_buff, 0, sizeof(fw_cmd_buff));
	/* "<read len>,<write len>,<byte0>,<byte1>,..." */
	cnt = ili_node_tokens(kbuf, tok, ARRAY_SIZE(tok));
	if (cnt >= 2) {
		put_unaligned_be16(tok[0], fw_cmd_buff);
		put_unaligned_be16(tok[1], fw_cmd_buff + 2);
		for (i = 2; i < cnt; i++)
			fw_cmd_buff[4 + i - 2] = tok[i];
	}
	kfree(kbuf);
	return n;
}

/* ---- tp register read/write ---- */
static ssize_t ilitek_proc_rw_tp_reg_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;
	u32 v = 0;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	mutex_lock(&ilits->touch_mutex);
	memset(g_user_buf, 0, sizeof(g_user_buf));
	ili_ice_mode_ctrl(true, false);
	if (ili_ice_mode_read(get_unaligned_le32(rw_reg_buf), &v, 4) < 0)
		ipio_err("Read data error\n");
	ili_ice_mode_ctrl(false, false);
	len = snprintf(g_user_buf, sizeof(g_user_buf), "reg 0x%06x = 0x%08x\n", get_unaligned_le32(rw_reg_buf), v);
	ili_node_send(buf, pos, len, __func__);
	mutex_unlock(&ilits->touch_mutex);
	return len;
}

static ssize_t ilitek_proc_rw_tp_reg_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	long tok[4];
	char *kbuf;
	int cnt;

	if (n == 0 || n > 0x100)
		return -EINVAL;
	kbuf = memdup_user_nul(buf, n);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);
	/* "<r|w>,<addr>[,<data>[,<len>]]" : only 'w' touches the IC, 'r' latches the address for the read node */
	{
		char op = kbuf[0];
		char *rest = kbuf + 1;

		cnt = ili_node_tokens(rest, tok, ARRAY_SIZE(tok));
		if (cnt >= 1)
			put_unaligned_le32(tok[0], rw_reg_buf);
		if (op == 'w' && cnt >= 2) {
			mutex_lock(&ilits->touch_mutex);
			ili_ice_mode_ctrl(true, false);
			if (ili_ice_mode_write(tok[0], tok[1], cnt >= 3 ? tok[2] : 4) < 0)
				ipio_err("Write data error\n");
			ili_ice_mode_ctrl(false, false);
			mutex_unlock(&ilits->touch_mutex);
		}
	}
	kfree(kbuf);
	return n;
}

/* ---- raw / delta frame ---- */
static ssize_t ilitek_node_read_frame(char __user *buf, loff_t *pos, u8 sub, const char *who)
{
	u8 cmd[2] = { 0xb7, sub };
	int xch = ilits->xch_num, ych = ilits->ych_num;
	int rlen = xch * ych * 2, len = 0, i, j;
	u8 *raw;
	ILI_NODE_BLOCK_WQ();

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	memset(g_user_buf, 0, sizeof(g_user_buf));

	mutex_lock(&ilits->touch_mutex);
	ipio_info("read length = %d\n", rlen + 5);
	raw = kzalloc(rlen + 6, GFP_KERNEL);
	if (!raw) {
		ipio_err("Failed to allocate rawdata mem\n");
		goto out;
	}
	if (ili_wr(cmd, 2, NULL, 0, false) < 0) {
		ipio_err("Failed to write 0xB7,0x%d command\n", sub);
		goto free;
	}
	msleep(120);
	if (ili_wr(NULL, 0, raw, rlen + 5, false) < 0) {
		ipio_err("Read debug packet header failed\n");
		goto free;
	}
	cmd[1] = 3;
	if (ili_wr(cmd, 2, NULL, 0, true) < 0)
		ipio_err("Failed to write 0xB7,0x3 command\n");

	for (i = 0; i < ych && len < 0xf00; i++) {
		for (j = 0; j < xch && len < 0xf00; j++) {
			int idx = 5 + 2 * (i * xch + j);

			len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "%5d",
					(s16)(raw[idx] << 8 | raw[idx + 1]));
		}
		len += snprintf(g_user_buf + len, sizeof(g_user_buf) - len, "\n");
	}
free:
	kfree(raw);
out:
	ili_node_send(buf, pos, len, who);
	ILI_NODE_RESTORE_WQ();
	mutex_unlock(&ilits->touch_mutex);
	return len;
}

static ssize_t ilitek_proc_fw_get_raw_data_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	return ilitek_node_read_frame(buf, pos, 2, __func__);
}

static ssize_t ilitek_proc_get_delta_data_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	return ilitek_node_read_frame(buf, pos, 1, __func__);
}

/* ---- debug mode data ---- */
static u8 dbg_mode_cmd[8];

static ssize_t ilitek_proc_get_debug_mode_data_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	mutex_lock(&ilits->touch_mutex);
	memset(g_user_buf, 0, sizeof(g_user_buf));
	len = snprintf(g_user_buf, sizeof(g_user_buf), "debug mode data type = %d, tp mode = %d, data len = %d\n",
		       ilits->f_62c, ilits->tp_mode, ilits->tp_data_len);
	ili_node_send(buf, pos, len, __func__);
	mutex_unlock(&ilits->touch_mutex);
	return len;
}

static ssize_t ilitek_proc_get_debug_mode_data_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	long tok[8];
	char *kbuf;
	int cnt, i;

	if (n == 0 || n > 0x100)
		return -EINVAL;
	kbuf = memdup_user_nul(buf, n);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);
	cnt = ili_node_tokens(kbuf, tok, ARRAY_SIZE(tok));
	kfree(kbuf);
	memset(dbg_mode_cmd, 0, sizeof(dbg_mode_cmd));
	for (i = 0; i < cnt && i < sizeof(dbg_mode_cmd); i++)
		dbg_mode_cmd[i] = tok[i];
	mutex_lock(&ilits->touch_mutex);
	ili_tp_data_mode_ctrl(dbg_mode_cmd);
	mutex_unlock(&ilits->touch_mutex);
	return n;
}

/* ---- debug message buffers ---- */
static struct ili_slot *ili_alloc_slots(void)
{
	struct ili_slot *s = kcalloc(0x100, sizeof(*s), GFP_KERNEL);
	int i;

	if (!s)
		return NULL;
	for (i = 0; i < 0x100; i++) {
		s[i].buf = kzalloc(0x1800, GFP_KERNEL);
		if (!s[i].buf) {
			while (i--)
				kfree(s[i].buf);
			kfree(s);
			return NULL;
		}
	}
	return s;
}

static void ili_free_slots(struct ili_slot **sp)
{
	int i;

	if (!*sp)
		return;
	for (i = 0; i < 0x100; i++)
		kfree((*sp)[i].buf);
	kfree(*sp);
	*sp = NULL;
}

/* enable: 1 = ping-pong buffers (debug_message), 2 = frame buffers (debug_all_message), 0 = free both */
void ilitek_debug_node_buff_control(int enable)
{
	mutex_lock(&ilits->debug_mutex);
	if (enable == 1) {
		if (!ilits->pingpong_buf)
			ilits->pingpong_buf = ili_alloc_slots();
		ilits->pingpong_idx = 0;
		ilits->pingpong_en = ilits->pingpong_buf != NULL;
	} else if (enable == 2) {
		if (!ilits->frame_buf)
			ilits->frame_buf = ili_alloc_slots();
		ilits->frame_idx = 0;
		ilits->debug_frame_mode = ilits->frame_buf != NULL;
	} else {
		ilits->pingpong_en = 0;
		ilits->debug_frame_mode = 0;
		ili_free_slots((struct ili_slot **)&ilits->pingpong_buf);
		ili_free_slots((struct ili_slot **)&ilits->frame_buf);
	}
	mutex_unlock(&ilits->debug_mutex);
}

static int ilitek_proc_debug_message_show(struct seq_file *m, void *v)
{
	struct ili_slot *s = ilits->pingpong_buf;
	int idx, i;

	if (!s || !ilits->pingpong_en)
		return 0;
	idx = ilits->pingpong_idx ? ilits->pingpong_idx - 1 : 0;
	if (!s[idx].mark)
		return 0;
	for (i = 0; i < ilits->tp_data_len && i < 0x1800; i++)
		seq_printf(m, "%02x ", s[idx].buf[i]);
	seq_putc(m, '\n');
	s[idx].mark = 0;
	return 0;
}

static int ilitek_proc_debug_all_message_show(struct seq_file *m, void *v)
{
	struct ili_slot *s = ilits->frame_buf;
	int i, k;

	if (!s || !ilits->debug_frame_mode)
		return 0;
	for (k = 0; k < 0x100; k++) {
		if (!s[k].mark)
			continue;
		for (i = 0; i < ilits->tp_data_len && i < 0x1800; i++)
			seq_printf(m, "%02x ", s[k].buf[i]);
		seq_putc(m, '\n');
		s[k].mark = 0;
	}
	return 0;
}

static int ilitek_proc_seq_debug_message_read(struct inode *inode, struct file *file)
{
	return single_open(file, ilitek_proc_debug_message_show, NULL);
}

static int ilitek_proc_seq_debug_all_message_read(struct inode *inode, struct file *file)
{
	return single_open(file, ilitek_proc_debug_all_message_show, NULL);
}

static ssize_t ilitek_proc_debug_switch_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	memset(g_user_buf, 0, sizeof(g_user_buf));
	dbg_msg_switch = !dbg_msg_switch;
	ilitek_debug_node_buff_control(dbg_msg_switch ? 1 : 0);
	len = snprintf(g_user_buf, sizeof(g_user_buf), "debug message switch : %s\n", dbg_msg_switch ? "Enable" : "Disable");
	return ili_node_send(buf, pos, len, __func__);
}

static ssize_t ilitek_proc_debug_all_switch_read(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	memset(g_user_buf, 0, sizeof(g_user_buf));
	dbg_all_switch = !dbg_all_switch;
	ilitek_debug_node_buff_control(dbg_all_switch ? 2 : 0);
	len = snprintf(g_user_buf, sizeof(g_user_buf), "debug all message switch : %s\n", dbg_all_switch ? "Enable" : "Disable");
	return ili_node_send(buf, pos, len, __func__);
}

static ssize_t ilitek_proc_sram_test_info(struct file *f, char __user *buf, size_t n, loff_t *pos)
{
	int len;

	ILI_NODE_CHECK_RESET();
	if (*pos != 0)
		return 0;
	memset(g_user_buf, 0, sizeof(g_user_buf));
	len = snprintf(g_user_buf, sizeof(g_user_buf), "sram test is not supported by this build\n");
	return ili_node_send(buf, pos, len, __func__);
}

/* ---- text command interface of the ioctl node ---- */
static ssize_t ilitek_node_ioctl_write(struct file *f, const char __user *buf, size_t n, loff_t *pos)
{
	long tok[0x40];
	char *kbuf, *cmd, *rest;
	u8 data[0x40];
	int cnt, i, ret = 0;
	bool match = true;

	ILI_NODE_CHECK_RESET();
	if (n == 0 || n > 0x1000) {
		ipio_err("ERROR! write len is largn than ioctl buf\n");
		return -EINVAL;
	}
	kbuf = memdup_user_nul(buf, n);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);

	ipio_info("size = %zu, cmd = %s\n", n, kbuf);
	rest = kbuf;
	cmd = strsep(&rest, ",\n");
	cnt = rest ? ili_node_tokens(rest, tok, ARRAY_SIZE(tok)) : 0;
	for (i = 0; i < cnt && i < ARRAY_SIZE(data); i++) {
		data[i] = tok[i];
		ipio_info("data[%d] = %x\n", i, data[i]);
	}
	ipio_info("cmd = %s\n", cmd);

	mutex_lock(&ilits->touch_mutex);

#define IS_CMD(s)	(strlen(cmd) == strlen(s) && !strncmp(cmd, s, strlen(s)))
	if (IS_CMD("hwreset")) {
		ipio_info("TP HW RST\n");
		ili_reset_ctrl(3);
		if (ili_set_tp_data_len(0, false, NULL) < 0)
			ipio_err("Failed to set tp data length\n");
	} else if (IS_CMD("icwholereset")) {
		ret = ili_reset_ctrl(0);
	} else if (IS_CMD("icwholeresetwithoutflash")) {
		ret = ili_reset_ctrl(1);
	} else if (IS_CMD("iccodereset")) {
		ret = ili_reset_ctrl(2);
	} else if (IS_CMD("enableirq")) {
		ipio_info("Enable IRQ\n");
		ili_irq_enable();
	} else if (IS_CMD("disableirq")) {
		ipio_info("Disable IRQ\n");
		ili_irq_disable();
	} else if (IS_CMD("infofromhex")) {
		ilits->info_from_hex = cnt > 0 ? data[0] : 0;
		ipio_info("info from hex = %d\n", ilits->info_from_hex);
	} else if (IS_CMD("getinfo")) {
		ili_ic_get_info();
		ili_ic_get_all_info();
		ipio_info("Driver version = %s\n", "3.0.9.2.230412");
		ipio_info("TP module = %s\n", ilits->module_name);
	} else if (IS_CMD("enableicemode")) {
		ili_ice_mode_ctrl(true, cnt > 0 && data[0]);
	} else if (IS_CMD("disableicemode")) {
		ili_ice_mode_ctrl(false, cnt > 0 && data[0]);
	} else if (IS_CMD("wqctrl")) {
		ipio_info("wq_ctrl flag= %d\n", cnt > 0 ? data[0] : 0);
		if (cnt > 0)
			ili_wq_ctrl(0, data[0]);
	} else if (IS_CMD("enablewqesd")) {
		ili_wq_ctrl(0, 1);
	} else if (IS_CMD("enablewqbat")) {
		ili_wq_ctrl(1, 1);
	} else if (IS_CMD("disablewqesd")) {
		ili_wq_ctrl(0, 0);
	} else if (IS_CMD("disablewqbat")) {
		ili_wq_ctrl(1, 0);
	} else if (IS_CMD("gesture") || IS_CMD("gestureon") || IS_CMD("gestureoff")) {
		ilits->gesture_on = IS_CMD("gestureoff") ? 0 : (cnt > 0 ? data[0] : 1);
		ipio_info("%s = %d\n", cmd, ilits->gesture_on);
	} else if (IS_CMD("esdgesture")) {
		ili_gesture_recovery();
	} else if (IS_CMD("flashesdgesture")) {
		ili_touch_esd_gesture_flash();
	} else if (IS_CMD("esdspi")) {
		atomic_set(&ilits->esd_stat, 1);
		ipio_info("Doing spi recovery\n");
		if (ili_fw_upgrade_handler() < 0)
			ipio_err("FW upgrade failed\n");
		atomic_set(&ilits->esd_stat, 0);
	} else if (IS_CMD("sleepin")) {
		ili_ic_func_ctrl("sleep", 0);
	} else if (IS_CMD("deepsleepin")) {
		ili_ic_func_ctrl("sleep", 3);
	} else if (IS_CMD("iceflag")) {
		ilits->ice_stat = cnt > 0 ? data[0] : 0;
		ipio_info("ice mode flag = %d\n", ilits->ice_stat);
	} else if (IS_CMD("gesturenormal")) {
		ili_move_gesture_code_flash(0);
	} else if (IS_CMD("gestureinfo")) {
		ili_set_gesture_symbol();
	} else if (IS_CMD("switchtestmode")) {
		ili_switch_tp_mode(1);
	} else if (IS_CMD("switchdebugmode")) {
		u8 d[2] = { 2, 3 };

		ili_tp_data_mode_ctrl(d);
	} else if (IS_CMD("switchdemomode")) {
		u8 d[2] = { 0, 3 };

		ili_tp_data_mode_ctrl(d);
	} else if (IS_CMD("switchgesturedebugmode")) {
		ili_set_tp_data_len(7, true, NULL);
	} else if (IS_CMD("dbgflag")) {
		ilits->debug_frame_mode = cnt > 0 ? data[0] : 0;
		ipio_info("debug flag message = %d\n", ilits->debug_frame_mode);
	} else if (IS_CMD("spiclk")) {
		ipio_info("spi clk num = %d\n", cnt > 0 ? data[0] : 0);
		if (cnt > 0)
			ili_core_spi_setup(data[0]);
	} else if (IS_CMD("ss")) {
		ipio_info("sense_stop = %d\n", cnt > 0 ? data[0] : 0);
		ili_ic_func_ctrl("sense", cnt > 0 ? data[0] : 0);
	} else if (IS_CMD("iow")) {
		ipio_info("w_len = %d\n", cnt);
		ili_wr(data, cnt, NULL, 0, false);
	} else if (IS_CMD("ior")) {
		u8 r[0x40] = { 0 };
		int rl = cnt > 0 ? min_t(int, data[0], 0x40) : 0;

		ipio_info("r_len = %d\n", rl);
		ili_wr(NULL, 0, r, rl, false);
		for (i = 0; i < rl; i++)
			ipio_info("read[%d] = %x\n", i, r[i]);
	} else if (IS_CMD("iowr")) {
		u8 r[0x40] = { 0 };
		int wl = cnt > 0 ? data[0] : 0, rl = cnt > 1 ? data[1] : 0, dl = cnt > 2 ? data[2] : 0;

		ipio_info("w_len = %d, r_len = %d, delay = %d\n", wl, rl, dl);
		if (wl && cnt >= 3 + wl && rl <= 0x40) {
			ili_wr(data + 3, wl, NULL, 0, false);
			if (dl)
				mdelay(dl);
			ili_wr(NULL, 0, r, rl, false);
			for (i = 0; i < rl; i++)
				ipio_info("read[%d] = %x\n", i, r[i]);
		}
	} else if (IS_CMD("getddiregdata")) {
		u8 v = 0;

		ipio_info("Get ddi reg one page: page = %x, reg = %x\n", cnt > 0 ? data[0] : 0, cnt > 1 ? data[1] : 0);
		if (cnt > 1)
			ili_ic_get_ddi_reg_onepage(data[0], data[1], &v, false);
		ipio_info("ddi_data = %x\n", v);
	} else if (IS_CMD("setddiregdata")) {
		ipio_info("Set ddi reg one page: page = %x, reg = %x, data = %x\n",
			  cnt > 0 ? data[0] : 0, cnt > 1 ? data[1] : 0, cnt > 2 ? data[2] : 0);
		if (cnt > 2)
			ili_ic_set_ddi_reg_onepage(data[0], data[1], data[2], false);
	} else if (IS_CMD("dumpiramdata")) {
		if (cnt >= 2)
			ili_fw_dump_iram_data(tok[0], tok[1], false, false);
	} else if (IS_CMD("dumpflashdata")) {
		ipio_info("Start = 0x%x, End = 0x%x, Dump Hex path = %s\n", cnt > 0 ? (u32)tok[0] : 0,
			  cnt > 1 ? (u32)tok[1] : 0, "(unsupported)");
		ipio_err("GKI version not allow drivers to use filp_open\n");
	} else if (IS_CMD("file_write")) {
		ipio_err("GKI version not allow drivers to use filp_open\n");
	} else if (IS_CMD("edge_palm_ctrl")) {
		ili_ic_func_ctrl("edge_palm", cnt > 0 ? data[0] : 0);
	} else if (IS_CMD("uart_mode_ctrl")) {
		ili_fw_uart_ctrl(cnt > 0 ? data[0] : 0);
	} else if (IS_CMD("intact")) {
		ipio_info("Set INT trigger = %x\n", cnt > 0 ? data[0] : 0);
		ili_ic_int_trigger_ctrl(cnt > 0 ? data[0] : 0);
	} else if (IS_CMD("spiw")) {
		ili_wr(data, cnt, NULL, 0, false);
	} else if (IS_CMD("spir")) {
		u8 r[0x40] = { 0 };
		int rl = cnt > 0 ? min_t(int, data[0], 0x40) : 0;

		ili_wr(NULL, 0, r, rl, false);
		for (i = 0; i < rl; i++)
			ipio_info("read[%d] = %x\n", i, r[i]);
	} else if (IS_CMD("spirw")) {
		u8 r[0x40] = { 0 };
		int wl = cnt > 0 ? data[0] : 0, rl = cnt > 1 ? min_t(int, data[1], 0x40) : 0;

		if (wl && cnt >= 2 + wl) {
			ili_wr(data + 2, wl, r, rl, false);
			for (i = 0; i < rl; i++)
				ipio_info("read[%d] = %x\n", i, r[i]);
		}
	} else {
		match = false;
		ipio_err("Unknown command: %s\n", cmd);
	}
#undef IS_CMD

	mutex_unlock(&ilits->touch_mutex);
	kfree(kbuf);
	(void)ret;
	(void)match;
	return n;
}

/* ---- ioctl ---- */
#define ILI_IOCTL_MAGIC		'd'

static long ilitek_node_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *up = (void __user *)arg;
	struct ilitek_ic_info *c = ilits->chip;
	u8 *kb;
	long ret = 0;
	u32 nr = cmd & 0xff;
	ILI_NODE_BLOCK_WQ();

	if (atomic_read(&ilits->tp_reset) == 1) {
		ipio_err("ignore request! tp reset atomic is START.\n");
		return -EINVAL;
	}
	if ((cmd & 0xff00) != 0x6400) {
		ipio_err("The Magic number doesn't match\n");
		return -ENOTTY;
	}
	if (nr > 0x26) {
		ipio_err("The number of ioctl doesn't match\n");
		return -ENOTTY;
	}
	ipio_debug("cmd = %d\n", nr);

	mutex_lock(&ilits->touch_mutex);
	kb = kzalloc(0x1000, GFP_KERNEL);
	if (!kb) {
		ipio_err("Failed to allocate mem\n");
		mutex_unlock(&ilits->touch_mutex);
		return -ENOMEM;
	}

	ret = -ENOTTY;
	switch (nr) {
	case 0x00:	/* write data */
		ipio_debug("ioctl: write len = %d\n", ilitek_node_ioctl_i2c_rw_length);
		if (ilitek_node_ioctl_i2c_rw_length > 0x1000) {
			ipio_err("ERROR! write len is largn than ioctl buf (%d, %ld)\n", ilitek_node_ioctl_i2c_rw_length, 0x1000L);
			ret = -ENOTTY;
			break;
		}
		if (copy_from_user(kb, up, ilitek_node_ioctl_i2c_rw_length)) {
			ipio_err("Failed to copy data from user space\n");
			ret = -ENOTTY;
			break;
		}
		ret = ili_wr(kb, ilitek_node_ioctl_i2c_rw_length, NULL, 0, false);
		if (ret < 0)
			ipio_err("Failed to write data\n");
		ret = 0;
		break;
	case 0x01: case 0x03: case 0x04: case 0x05: case 0x06: case 0x07: case 0x08: case 0x09:
	case 0x0f: case 0x10: case 0x13: case 0x15:
		ret = 0;
		break;
	case 0x02:	/* read data */
		ipio_debug("ioctl: read len = %d\n", ilitek_node_ioctl_i2c_rw_length);
		if (ilitek_node_ioctl_i2c_rw_length > 0x1000) {
			ipio_err("ERROR! read len is largn than ioctl buf (%d, %ld)\n", ilitek_node_ioctl_i2c_rw_length, 0x1000L);
			ret = -ENOTTY;
			break;
		}
		if (ili_wr(NULL, 0, kb, ilitek_node_ioctl_i2c_rw_length, false) < 0) {
			ipio_err("Failed to read data\n");
		} else if (copy_to_user(up, kb, ilitek_node_ioctl_i2c_rw_length)) {
			ipio_err("Failed to copy data to user space\n");
			break;
		}
		ret = 0;
		break;
	case 0x0a:
		ipio_debug("ioctl: get fw and mp version\n");
		kb[0] = c->fw_ver >> 24; kb[1] = c->fw_ver >> 16; kb[2] = c->fw_ver >> 8; kb[3] = c->fw_ver;
		kb[4] = c->fw_mp_ver >> 24; kb[5] = c->fw_mp_ver >> 16; kb[6] = c->fw_mp_ver >> 8; kb[7] = c->fw_mp_ver;
		ipio_info("Firmware version = %d.%d.%d.%d\n", kb[0], kb[1], kb[2], kb[3]);
		ipio_info("Firmware MP version = %d.%d.%d.%d\n", kb[4], kb[5], kb[6], kb[7]);
		ret = copy_to_user(up, kb, 8) ? -ENOTTY : 0;
		break;
	case 0x0b:
		ipio_debug("ioctl: get protocl version\n");
		kb[0] = ilits->protocol->ver >> 16; kb[1] = ilits->protocol->ver >> 8; kb[2] = ilits->protocol->ver;
		ipio_info("Protocol version = %d.%d.%d\n", kb[0], kb[1], kb[2]);
		ret = copy_to_user(up, kb, 3) ? -ENOTTY : 0;
		break;
	case 0x0c:
		ipio_debug("ioctl: get core version\n");
		kb[0] = c->core_ver >> 24; kb[1] = c->core_ver >> 16; kb[2] = c->core_ver >> 8; kb[3] = c->core_ver;
		ipio_info("Core version = %d.%d.%d.%d, length = %d\n", kb[0], kb[1], kb[2], kb[3], ilits->protocol->core_ver_len);
		ret = copy_to_user(up, kb, 4) ? -ENOTTY : 0;
		break;
	case 0x0d:
		ipio_debug("ioctl: get driver version\n");
		strscpy(kb, "3.0.9.2.230412", 0x20);
		ret = copy_to_user(up, kb, strlen(kb) + 1) ? -ENOTTY : 0;
		if (ret)
			ipio_err("Failed to copy driver ver to user space\n");
		break;
	case 0x0e:
		ipio_debug("ioctl: get chip id\n");
		put_unaligned_le32(c->chip_id, kb);
		ret = copy_to_user(up, kb, 4) ? -ENOTTY : 0;
		break;
	case 0x11:
		if (copy_from_user(kb, up, 1)) { ret = -ENOTTY; break; }
		ipio_info("ioctl: switch fw format = %d\n", kb[0]);
		ret = ili_tp_data_mode_ctrl(kb) < 0 ? -ENOTTY : 0;
		break;
	case 0x12:
		ipio_info("ioctl: current firmware mode = %d", ilits->f_62c);
		ret = put_user((u8)ilits->f_62c, (u8 __user *)up) ? -ENOTTY : 0;
		break;
	case 0x14:
		ret = 0;
		break;
	case 0x16:
		if (copy_from_user(kb, up, 1)) { ret = -ENOTTY; break; }
		ipio_info("ioctl: fw UART  = %d\n", kb[0]);
		ili_fw_uart_ctrl(kb[0]);
		ret = 0;
		break;
	case 0x17:
		ipio_debug("ioctl: get panel resolution\n");
		put_unaligned_le16(ilits->tp_min_x, kb); put_unaligned_le16(ilits->tp_min_y, kb + 2);
		put_unaligned_le16(ilits->tp_max_x, kb + 4); put_unaligned_le16(ilits->tp_max_y, kb + 6);
		kb[8] = ilits->xch_num; kb[9] = ilits->ych_num;
		ret = copy_to_user(up, kb, 10) ? -ENOTTY : 0;
		break;
	case 0x18:
		ipio_debug("ioctl: get tp info\n");
		kb[0] = ilits->xch_num; kb[1] = ilits->ych_num; kb[2] = ilits->stx; kb[3] = ilits->srx;
		ret = copy_to_user(up, kb, 4) ? -ENOTTY : 0;
		break;
	case 0x19: {	/* wrapper rw: wlen(4) rlen(4) flags(2) data */
		u32 wl, rl;

		if (copy_from_user(kb, up, 12)) { ret = -ENOTTY; break; }
		wl = get_unaligned_le32(kb); rl = get_unaligned_le32(kb + 4);
		ipio_debug("ioctl: wrapper rw\n");
		ipio_debug("wrap_wlen = %d\n", wl);
		ipio_debug("wrap_rlen = %d\n", rl);
		if (wl > 0x800 || rl > 0x800) { ret = -ENOTTY; break; }
		if (wl && copy_from_user(kb + 0x800, up + 12, wl)) { ret = -ENOTTY; break; }
		if (((ili_wrapper_t)ilits->wrapper)(kb + 0x800, wl, kb, rl, kb[8], kb[9]) < 0) { ret = -ENOTTY; break; }
		ret = rl && copy_to_user(up, kb, rl) ? -ENOTTY : 0;
		break;
	}
	case 0x1a: {
		if (copy_from_user(kb, up, 3)) { ret = -ENOTTY; break; }
		ipio_info("ioctl: page = %x, reg = %x, data = %x\n", kb[0], kb[1], kb[2]);
		ili_ic_set_ddi_reg_onepage(kb[0], kb[1], kb[2], false);
		ret = 0;
		break;
	}
	case 0x1b: {
		u8 v = 0;

		if (copy_from_user(kb, up, 2)) { ret = -ENOTTY; break; }
		ipio_info("ioctl: page = %x, reg = %x\n", kb[0], kb[1]);
		ili_ic_get_ddi_reg_onepage(kb[0], kb[1], &v, false);
		ipio_info("ioctl: data = %x\n", v);
		ret = put_user(v, (u8 __user *)up) ? -ENOTTY : 0;
		break;
	}
	case 0x1c:
		if (copy_from_user(kb, up, 1)) { ret = -ENOTTY; break; }
		ipio_info("ioctl: set report rate mode = %x\n", kb[0]);
		ret = ili_ic_report_rate_set(kb[0]) < 0 ? -ENOTTY : 0;
		break;
	case 0x1d:
		ret = 0;
		break;
	case 0x1e:
		if (copy_from_user(kb, up, 1)) { ret = -ENOTTY; break; }
		ili_mp_lcm_off_env_ctrl(kb[0]);
		ret = 0;
		break;
	case 0x1f:
		ipio_info("ioctl: release all touch\n");
		ili_touch_release_all_point();
		ret = 0;
		break;
	case 0x20:
		if (copy_from_user(kb, up, 1)) { ret = -ENOTTY; break; }
		ipio_info("ioctl: lcm status is %d\n", kb[0]);
		ilits->power_status = kb[0];
		ret = 0;
		break;
	case 0x23:
		ipio_info("ioctl: get interface is %d\n", ILI_BUS_SPI);
		ret = put_user((u8)ILI_BUS_SPI, (u8 __user *)up) ? -ENOTTY : 0;
		break;
	case 0x24:
		if (copy_from_user(kb, up, 1)) { ret = -ENOTTY; break; }
		ipio_info("ioctl: set ice mode flag  = %d\n", kb[0]);
		ilits->ice_stat = kb[0];
		ret = 0;
		break;
	default:
		ret = -ENOTTY;
		break;
	}

	kfree(kb);
	ILI_NODE_RESTORE_WQ();
	mutex_unlock(&ilits->touch_mutex);
	return ret;
}

static long ilitek_node_compat_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	if (!f->f_op || !f->f_op->unlocked_ioctl) {
		ipio_err("no ioctl handler\n");
	}
	return ilitek_node_ioctl(f, cmd, (unsigned long)compat_ptr(arg));
}

/* ---- proc table ---- */
#define PROC_RD(rd)	{ .proc_read = rd, .proc_lseek = default_llseek }

static const struct proc_ops proc_ioctl_fops = {
	.proc_write = ilitek_node_ioctl_write,
	.proc_lseek = default_llseek,
	.proc_ioctl = ilitek_node_ioctl,
	.proc_compat_ioctl = ilitek_node_compat_ioctl,
};
static const struct proc_ops proc_fw_process_fops = PROC_RD(ilitek_proc_fw_process_read);
static const struct proc_ops proc_fw_upgrade_fops = PROC_RD(ilitek_node_fw_upgrade_read);
static const struct proc_ops proc_debug_level_fops = PROC_RD(ilitek_proc_debug_level_read);
static const struct proc_ops proc_mp_lcm_on_test_fops = PROC_RD(ilitek_node_mp_lcm_on_test_read);
static const struct proc_ops proc_mp_lcm_off_test_fops = PROC_RD(ilitek_node_mp_lcm_off_test_read);
static const struct proc_ops proc_debug_message_fops = {
	.proc_open = ilitek_proc_seq_debug_message_read, .proc_read = seq_read,
	.proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops proc_debug_message_switch_fops = PROC_RD(ilitek_proc_debug_switch_read);
static const struct proc_ops proc_debug_all_message_fops = {
	.proc_open = ilitek_proc_seq_debug_all_message_read, .proc_read = seq_read,
	.proc_lseek = seq_lseek, .proc_release = single_release,
};
static const struct proc_ops proc_debug_all_message_switch_fops = PROC_RD(ilitek_proc_debug_all_switch_read);
static const struct proc_ops proc_fw_pc_counter_fops = PROC_RD(ilitek_proc_fw_pc_counter_read);
static const struct proc_ops proc_get_delta_data_fops = PROC_RD(ilitek_proc_get_delta_data_read);
static const struct proc_ops proc_get_raw_data_fops = PROC_RD(ilitek_proc_fw_get_raw_data_read);
static const struct proc_ops proc_get_debug_mode_data_fops = {
	.proc_read = ilitek_proc_get_debug_mode_data_read, .proc_write = ilitek_proc_get_debug_mode_data_write,
	.proc_lseek = default_llseek,
};
static const struct proc_ops proc_rw_tp_reg_fops = {
	.proc_read = ilitek_proc_rw_tp_reg_read, .proc_write = ilitek_proc_rw_tp_reg_write,
	.proc_lseek = default_llseek,
};
static const struct proc_ops proc_ver_info_fops = PROC_RD(ilitek_node_ver_info_read);
static const struct proc_ops proc_change_list_fops = PROC_RD(ilitek_node_change_list_read);
static const struct proc_ops proc_sram_test_fops = PROC_RD(ilitek_proc_sram_test_info);
static const struct proc_ops proc_fw_cmd_fops = {
	.proc_read = ilitek_proc_fw_cmd_read, .proc_write = ilitek_proc_fw_cmd_write,
	.proc_lseek = default_llseek,
};
static const struct proc_ops proc_show_mp_test_result_fops = {
	.proc_open = proc_show_mp_test_result_read, .proc_read = seq_read,
	.proc_lseek = seq_lseek, .proc_release = single_release,
};

static struct ili_proc_node {
	const char *name;
	struct proc_dir_entry *node;
	const struct proc_ops *fops;
	bool created;
} iliproc[] = {
	{ "ioctl", NULL, &proc_ioctl_fops },
	{ "fw_process", NULL, &proc_fw_process_fops },
	{ "fw_upgrade", NULL, &proc_fw_upgrade_fops },
	{ "debug_level", NULL, &proc_debug_level_fops },
	{ "mp_lcm_on_test", NULL, &proc_mp_lcm_on_test_fops },
	{ "mp_lcm_off_test", NULL, &proc_mp_lcm_off_test_fops },
	{ "debug_message", NULL, &proc_debug_message_fops },
	{ "debug_message_switch", NULL, &proc_debug_message_switch_fops },
	{ "debug_all_message", NULL, &proc_debug_all_message_fops },
	{ "debug_all_message_switch", NULL, &proc_debug_all_message_switch_fops },
	{ "fw_pc_counter", NULL, &proc_fw_pc_counter_fops },
	{ "show_delta_data", NULL, &proc_get_delta_data_fops },
	{ "show_raw_data", NULL, &proc_get_raw_data_fops },
	{ "get_debug_mode_data", NULL, &proc_get_debug_mode_data_fops },
	{ "rw_tp_reg", NULL, &proc_rw_tp_reg_fops },
	{ "ver_info", NULL, &proc_ver_info_fops },
	{ "change_list", NULL, &proc_change_list_fops },
	{ "sram_test", NULL, &proc_sram_test_fops },
	{ "fw_cmd", NULL, &proc_fw_cmd_fops },
	{ "show_mp_test_result", NULL, &proc_show_mp_test_result_fops },
};

int ili_node_init(void)
{
	int i;

	proc_dir_ilitek = proc_mkdir("ilitek", NULL);
	for (i = 0; i < ARRAY_SIZE(iliproc); i++) {
		iliproc[i].node = proc_create(iliproc[i].name, 0644, proc_dir_ilitek, iliproc[i].fops);
		if (!iliproc[i].node) {
			iliproc[i].created = false;
			ipio_err("Failed to create %s under /proc\n", iliproc[i].name);
		} else {
			iliproc[i].created = true;
			ipio_info("Succeed to create %s under /proc\n", iliproc[i].name);
		}
	}
	return 0;
}

void ili_node_exit(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(iliproc); i++)
		if (iliproc[i].created)
			remove_proc_entry(iliproc[i].name, proc_dir_ilitek);
	if (proc_dir_ilitek)
		remove_proc_entry("ilitek", NULL);
	ilitek_debug_node_buff_control(0);
}
