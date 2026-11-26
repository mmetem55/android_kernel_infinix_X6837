// SPDX-License-Identifier: GPL-2.0
/*
 * ili_mp.c -- MP (sensor) test: ini parser, test item table, CDC readout and limit comparison
 * ilitek_common.ko (ILITEK TDDI v3.0.9.2.230412, Transsion)
 *
 * The ini parser, the test item table (55 items, category and CDC command id taken from the
 * binary's `tItems`), the entry points and the result strings follow the binary.  The CDC
 * evaluation is a single generic min/max comparison per node; the benchmark/tip-ring/accuracy
 * variants of the vendor engine are not reproduced.
 */
#include "ilitek_v3.h"

#define ILI_MAX_INI_ITEMS	0x708
#define ILI_MAX_SECTIONS	0x65

struct ini_item {		/* 0x8a4 bytes in the binary */
	char section[100];
	char key[100];
	char value[2000];
	int key_len;
	int val_len;
	int sec_len;
};

enum mp_cat {
	MP_MUTUAL = 0, MP_SELF = 1, MP_KEY = 2, MP_ST = 3, MP_MUTUAL4 = 4, MP_MUTUAL5 = 5, MP_MUTUAL6 = 6,
	MP_OPEN = 7, MP_P2P = 8, MP_MUTUAL9 = 9, MP_PIN = 10, MP_MUTUALB = 11, MP_P2PC = 12,
};

struct mp_item {
	const char *name;
	int category;
	u32 cmd;
	int node_type;
	/* run time */
	bool enable;
	int frame_count;
	int max, min;
	int result;		/* 0 = not run, 1 = pass, -1 = fail */
	s32 *buf;
};

static struct mp_item tItems[] = {
#include "mp_items.inc"
};

static struct ini_item *ini_info;
static int g_ini_items;
static char seq_item[ILI_MAX_SECTIONS][100];

struct ili_core_mp {
	u32 x_len, y_len, frame_len, protocol, cdc_len;
	bool precmd;
} core_mp;

/* ---- helpers ---- */
int ili_katoi(const char *s)
{
	bool neg = false;
	int v = 0;

	if (*s == '+')
		s++;
	else if (*s == '-') {
		neg = true;
		s++;
	}
	while (*s >= '0' && *s <= '9')
		v = v * 10 + (*s++ - '0');
	return neg ? -v : v;
}

u32 ili_str2hex(const char *s)
{
	u32 v = 0;

	if (s[0] != '0' || (s[1] | 0x20) != 'x')
		return 0xffffffff;
	for (s += 2; *s; s++) {
		u32 c = *s;

		v = (v << 4) | ((c & 0xd0) == 0x40 ? (c & 0xf) + 9 : (c & 0xf));
	}
	return v;
}

static int parser_get_ini_key_value(const char *section, const char *key, char *out)
{
	int i;

	for (i = 0; i < g_ini_items; i++) {
		struct ini_item *it = &ini_info[i];

		if (strlen(section) == strlen(it->section) && !strncmp(section, it->section, strlen(section)) &&
		    strlen(key) == strlen(it->key) && !strncmp(key, it->key, strlen(key))) {
			int len = it->val_len > 1999 ? 2000 : it->val_len;

			memcpy(out, it->value, len);
			ipio_debug("(key: %s, value:%s) => (ini key: %s, val: %s)\n", key, out, it->key, it->value);
			return 0;
		}
	}
	return -1;
}

static int parser_get_int_val(const char *section, const char *key, int def)
{
	char *v = kzalloc(2000, GFP_KERNEL);
	int ret = def;

	if (!v)
		return def;
	if (parser_get_ini_key_value(section, key, v) == 0)
		ret = (v[0] == '0' && (v[1] | 0x20) == 'x') ? (int)ili_str2hex(v) : ili_katoi(v);
	kfree(v);
	return ret;
}

static bool parser_ini_has_key(const char *section, const char *key)
{
	char *v = kzalloc(2000, GFP_KERNEL);
	bool ok;

	if (!v)
		return false;
	ok = parser_get_ini_key_value(section, key, v) == 0;
	kfree(v);
	return ok;
}

/* ---- ini file parser ([section] / key=value; text is lower-cased, '#' starts a comment) ---- */
static int ilitek_tddi_mp_ini_parser(const char *name)
{
	const struct firmware *fw = NULL;
	char *buf, *line, *sect;
	int ret, size, pos = 0, sec_cnt = 0;

	ipio_err("GKI version not allow drivers to use filp_open\n");
	ipio_info("request path = %s\n", name);
	ret = request_firmware(&fw, name, ilits->dev);
	if (ret < 0) {
		ipio_err("Request ini file failed\n");
		return -EINVAL;
	}
	if (ilits->ini_fw)
		release_firmware(ilits->ini_fw);
	ilits->ini_fw = fw;

	size = fw->size;
	ipio_info("ini file size = %d\n", size);
	if (size < 1) {
		ipio_err("The size of file is invaild\n");
		return -EINVAL;
	}

	buf = vmalloc(size + 1);
	if (!buf) {
		ipio_err("Failed to allocate tmp memory, %ld\n", (long)buf);
		return -ENOMEM;
	}
	memcpy(buf, fw->data, size);
	buf[size] = 0;
	g_ini_items = 0;
	memset(ini_info, 0, sizeof(struct ini_item) * ILI_MAX_INI_ITEMS);
	{
		int i;

		for (i = 0; i < size; i++)
			buf[i] = tolower(buf[i]);
	}

	line = kzalloc(0x601, GFP_KERNEL);
	sect = kzalloc(0x601, GFP_KERNEL);
	if (!line || !sect) {
		ipio_err("Failed to allocate ini_buf memory, %ld\n", (long)line);
		ret = -ENOMEM;
		goto out;
	}
	memset(seq_item, 0, sizeof(seq_item));

	while (pos < size) {
		int n = 0, eol, len;
		char *eq, *p;
		struct ini_item *it;

		while (pos + n < size && n < 0x600 && buf[pos + n] != '\r' && buf[pos + n] != '\n') {
			line[n] = buf[pos + n];
			n++;
		}
		line[n] = 0;
		eol = n + 1;
		if (pos + n + 1 < size && (buf[pos + n + 1] == '\r' || buf[pos + n + 1] == '\n'))
			eol++;
		pos += eol;

		p = line;
		while (*p == ' ' || *p == '\t')
			p++;
		len = strlen(p);
		while (len > 0 && (p[len - 1] == ' ' || p[len - 1] == '\t'))
			p[--len] = 0;
		if (!len || *p == '#')
			continue;

		if (*p == '[') {
			if (len > 2 && p[len - 1] != ']') {
				ipio_err("Bad Section: %s\n", p);
				ret = -EINVAL;
				goto out;
			}
			if (len - 2 > 100) {
				ipio_err("MAX_KEY_NAME_LEN: Out Of Length\n");
				ret = -1;
				goto out;
			}
			if (sec_cnt == ILI_MAX_SECTIONS) {
				ipio_err("seq_item is over than its define (%d), abort\n", ILI_MAX_SECTIONS);
				ret = -1;
				goto out;
			}
			p[len - 1] = 0;
			strscpy(sect, p + 1, 100);
			strscpy(seq_item[sec_cnt], sect, 100);
			ipio_debug("Section Name: %s, Len: %d, offset = %d\n", seq_item[sec_cnt], len - 2, pos);
			sec_cnt++;
			continue;
		}

		if (g_ini_items >= ILI_MAX_INI_ITEMS) {
			ipio_err("MAX_KEY_NUM: Out of length\n");
			break;
		}

		it = &ini_info[g_ini_items];
		strscpy(it->section, sect, sizeof(it->section));
		it->sec_len = strlen(sect);

		eq = strchr(p, '=');
		if (eq && eq != p) {
			int klen = eq - p, vlen = len - klen - 1;

			while (klen > 0 && p[klen - 1] == ' ')
				klen--;
			if (klen > 100) {
				ipio_err("MAX_KEY_NAME_LEN: Out Of Length\n");
				ret = -1;
				goto out;
			}
			if (vlen > 2000) {
				ipio_err("MAX_KEY_VALUE_LEN: Out Of Length\n");
				ret = -1;
				goto out;
			}
			memcpy(it->key, p, klen);
			it->key_len = klen;
			memcpy(it->value, eq + 1, vlen);
			it->val_len = vlen;
		} else {
			/* bare tag line: stored as key with empty value (benchmark_data / node type / _precommand) */
			if (!strstr(p, "benchmark_data") && !strstr(p, "node type") && !strstr(p, "_precommand"))
				continue;
			strscpy(it->key, p, sizeof(it->key));
			it->key_len = strlen(it->key);
			it->val_len = 0;
		}
		ipio_debug("%s = %s\n", it->key, it->value);
		g_ini_items++;
	}
	ret = 0;
out:
	kfree(line);
	kfree(sect);
	vfree(buf);
	if (ret < 0)
		ipio_err("Failed to get physical ini data, ret = %d\n", ret);
	else
		ipio_info("Parsed ini file done\n");
	ipio_info("Tran:Do not release mp.ini\n");
	return ret < 0 ? ret : 0;
}

/* ---- CDC readout ---- */
/* "0xf1,0x04,..." -> bytes; returns the number of bytes */
static int parser_get_u8_array(const char *str, u8 *out, int max)
{
	int n = 0;
	const char *p = str;

	while (*p && n < max) {
		char tok[8];
		int i = 0;

		while (*p == ',' || *p == ' ')
			p++;
		while (*p && *p != ',' && *p != ' ' && i < 7)
			tok[i++] = *p++;
		tok[i] = 0;
		if (!i)
			break;
		out[n++] = ili_str2hex(tok);
	}
	return n;
}

/* the CDC command of an item is stored in the ini ([PV5_4 Command] <item name>=0xF1,...) */
static int mp_get_item_cmd(struct mp_item *it, u8 *cmd, int max)
{
	const char *key = it->name;
	char *v = kzalloc(2000, GFP_KERNEL);
	int n = 0;

	if (!v)
		return 0;
	if (it->category == MP_OPEN)
		key = "open cap1 raw";
	if (parser_get_ini_key_value("pv5_4 command", key, v) == 0)
		n = parser_get_u8_array(v, cmd, max);
	kfree(v);
	return n;
}

static int mp_read_cdc(struct mp_item *it, s32 *out)
{
	u8 cmd[16] = { 0xf1, it->cmd, 0 };
	int cmd_len = 3;
	int len = core_mp.x_len * core_mp.y_len * 2 + 2;
	u8 *raw;
	int i, ret, n;

	/* ini command: 16 bytes, the last one is the checksum which the wrapper appends again */
	n = mp_get_item_cmd(it, cmd, 16);
	if (n >= 2) {
		cmd_len = n > 15 ? 15 : n;
	} else if (it->category == MP_P2P || it->category == MP_P2PC) {
		cmd_len = 5;
		cmd[2] = (it->max >> 8) & 0xff;
		cmd[3] = it->max & 0xff;
		cmd[4] = 0;
	}

	raw = kzalloc(len, GFP_KERNEL);
	if (!raw)
		return -ENOMEM;

	if (ilits->eng_flow)
		msleep(200);
	ret = ili_wr(cmd, cmd_len, NULL, 0, false);
	if (ret < 0) {
		ipio_err("Failed to send cdc command\n");
		goto out;
	}
	ret = ili_ic_check_busy(50, 50, true);
	if (ret < 0)
		goto out;
	ret = ili_wr(cmd, 1, raw, len, false);
	if (ret < 0) {
		ipio_err("Failed to get cdc data\n");
		goto out;
	}
	ili_dump_data(raw, 8, len, 0, it->name);

	for (i = 0; i < core_mp.frame_len; i++) {
		u8 hi = raw[1 + 2 * i], lo = raw[2 + 2 * i];

		out[i] = (hi & 0x80) ? (s32)(0xffff0000 | (hi << 8) | lo) : (s32)((hi << 8) | lo);
	}
out:
	kfree(raw);
	return ret;
}

static int mp_run_item(struct mp_item *it)
{
	int f, i, ret = 0, fail = 0;
	bool p2p = it->category == MP_P2P || it->category == MP_P2PC;
	s32 *buf, *fmax = NULL, *fmin = NULL;
	int spec = parser_get_int_val(it->name, "spec", 0);

	if (it->frame_count < 1) {
		ipio_err("Frame count is zero, which is at least set as 1\n");
		it->frame_count = 1;
	}

	buf = kcalloc(core_mp.frame_len, sizeof(s32), GFP_KERNEL);
	if (p2p) {
		fmax = kcalloc(core_mp.frame_len, sizeof(s32), GFP_KERNEL);
		fmin = kcalloc(core_mp.frame_len, sizeof(s32), GFP_KERNEL);
	}
	if (!buf || (p2p && (!fmax || !fmin))) {
		ipio_err("Failed to allocate memory\n");
		kfree(buf);
		kfree(fmax);
		kfree(fmin);
		return -0x6b;
	}
	if (p2p)
		for (i = 0; i < core_mp.frame_len; i++) {
			fmax[i] = S32_MIN;
			fmin[i] = S32_MAX;
		}

	for (f = 0; f < it->frame_count; f++) {
		ret = mp_read_cdc(it, buf);
		if (ret < 0)
			break;
		for (i = 0; i < core_mp.frame_len; i++) {
			if (p2p) {
				fmax[i] = max(fmax[i], buf[i]);
				fmin[i] = min(fmin[i], buf[i]);
			} else if (buf[i] < it->min || buf[i] > it->max) {
				fail++;
				ipio_debug("%s node[%d] = %d out of [%d, %d]\n", it->name, i, buf[i], it->min, it->max);
			}
		}
	}
	if (!ret && p2p && spec > 0) {
		for (i = 0; i < core_mp.frame_len; i++)
			if (fmax[i] - fmin[i] > spec)
				fail++;
	}
	kfree(buf);
	kfree(fmax);
	kfree(fmin);

	it->result = (ret < 0 || fail) ? -1 : 1;
	return ret < 0 ? ret : (fail ? -1 : 0);
}

/* append text to the apk/result buffer */
static int mp_print(char *dst, int off, const char *fmt, ...)
{
	va_list ap;
	int n;

	if (off >= 0x1000)
		return off;
	va_start(ap, fmt);
	n = vsnprintf(dst + off, 0x1000 - off, fmt, ap);
	va_end(ap);
	return off + n;
}

int ili_mp_test_main(char *apk, bool lcm_on)
{
	struct ilitek_ic_info *c = ilits->chip;
	int i, ret = 0, fails = 0, off = 2;
	char ini_name[64];

	if (!ilits->xch_num || !ilits->ych_num) {
		ipio_err("Invalid frame length (%d, %d)\n", ilits->xch_num, ilits->ych_num);
		return -0x69;
	}

	if (!ini_info) {
		ini_info = vmalloc(sizeof(struct ini_item) * ILI_MAX_INI_ITEMS);
		if (!ini_info) {
			ipio_err("Failed to malloc ini_info\n");
			return -0x6b;
		}
	}

	memset(&core_mp, 0, sizeof(core_mp));
	core_mp.x_len = ilits->xch_num;
	core_mp.y_len = ilits->ych_num;
	core_mp.frame_len = core_mp.x_len * core_mp.y_len;
	core_mp.protocol = ilits->protocol->ver;
	core_mp.cdc_len = ilits->protocol->cdc_len;

	ipio_info("============== TP & Panel info ================\n");
	ipio_info("Driver version = %s\n", "3.0.9.2.230412");
	ipio_info("TP Module = %s\n", ilits->module_name);
	ipio_info("CHIP = 0x%x\n", c->pid_full);
	ipio_info("Firmware version = %x\n", c->fw_ver);
	ipio_info("Protocol version = %x\n", core_mp.protocol);
	ipio_info("Core version = %x\n", c->core_ver);
	ipio_info("Read CDC Length = %d\n", core_mp.cdc_len);
	ipio_info("X length = %d, Y length = %d\n", core_mp.x_len, core_mp.y_len);
	ipio_info("Frame length = %d\n", core_mp.frame_len);
	ipio_info("Check busy method = %s\n", "Interrupt");
	ipio_info("===============================================\n");

	/* the ini file name is chosen by the TP module (tran_request_ini_file has loaded it once) */
	snprintf(ini_name, sizeof(ini_name), "%s", ilits->ini_name ? ilits->ini_name : "");
	ret = ilitek_tddi_mp_ini_parser(ini_name);
	if (ret < 0) {
		ipio_err("Not found ini file, abort!\n");
		return -0x67;
	}

	for (i = 0; i < ARRAY_SIZE(tItems); i++) {
		struct mp_item *it = &tItems[i];

		it->result = 0;
		it->enable = parser_get_int_val(it->name, "enable", 0) == 1;
		if (!it->enable)
			continue;
		it->frame_count = parser_get_int_val(it->name, "frame count", 1);
		it->max = parser_get_int_val(it->name, "max", 0x7fffffff);
		it->min = parser_get_int_val(it->name, "min", (int)0x80000000);
		if (!parser_ini_has_key(it->name, "max") && !parser_ini_has_key(it->name, "min"))
			ipio_info("%s: no limits in ini, only readability is checked\n", it->name);

		switch (it->category) {
		case MP_SELF:
		case MP_ST:
		case MP_PIN:
			ipio_info("%s: not run by this build\n", it->name);
			it->result = 0;
			continue;
		default:
			break;
		}

		ipio_info("Running %s\n", it->name);
		if (mp_run_item(it) < 0) {
			fails++;
			ret = ret ? ret : -0x6a;
		}
	}

	apk[0] = 3;
	for (i = 0; i < ARRAY_SIZE(tItems); i++) {
		if (!tItems[i].enable || !tItems[i].result)
			continue;
		off = mp_print(apk, off, "%s: %s\n", tItems[i].name, tItems[i].result > 0 ? "mp_pass" : "mp_fail");
	}
	ilits->f_80c = off - 2;

	ipio_info("MP test finished: %d item(s) failed\n", fails);
	return fails ? -1 : 0;
}

int ili_mp_test_handler(char *apk, bool lcm_on)
{
	int ret;

	if (atomic_read(&ilits->fw_stat)) {
		ipio_err("fw upgrade processing, ignore\n");
		return -0x70;
	}

	atomic_set(&ilits->mp_stat, 1);
	if (ilits->tp_mode == 1 || (ret = ili_switch_tp_mode(1)) >= 0) {
		ret = ili_mp_test_main(apk, lcm_on);
	} else {
		ipio_err("Switch MP mode failed\n");
		ret = -0x6f;
	}

	if (lcm_on) {
		ilits->tp_mode = 0;
		if (ilits->fw_update_flash == 1) {
			if (ili_fw_upgrade_handler() < 0)
				ipio_err("FW upgrade failed during mp test\n");
		} else if (ili_reset_ctrl(ilits->reset_mode) < 0) {
			ipio_err("TP Reset failed during mp test\n");
		}
	}
	atomic_set(&ilits->mp_stat, 0);
	return ret;
}

/* ---- misc helpers of the debug/ioctl path ---- */
int ili_get_tp_recore_data(int mode)
{
	return 0;
}

int ili_get_tp_recore_ctrl(int cmd)
{
	int ret = 0;

	if (cmd == 0) {
		ipio_info("recore disable");
		ret = ili_ic_func_ctrl("tp_recore", 0);
	} else if (cmd == 1) {
		ipio_info("recore enable");
		ret = ili_ic_func_ctrl("tp_recore", 1);
		mdelay(200);
	} else if (cmd == 2) {
		mdelay(50);
		ipio_info("Get data");
		ret = ili_ic_func_ctrl("tp_recore", 2);
		if (ret < 0) {
			ipio_err("cmd fail\n");
		} else {
			if (ili_get_tp_recore_data(0) < 0)
				ipio_err("get data fail\n");
			ipio_info("recore reset");
			if (ili_ic_func_ctrl("tp_recore", 3) < 0)
				ipio_err("cmd fail\n");
		}
	}
	return ret;
}

static int ili_set_pen_data_len(u8 cmd, u8 mode, u8 val)
{
	u8 buf[3] = { cmd, mode, val };

	return ili_wr(buf, 3, NULL, 0, false);
}

int ili_tp_data_mode_ctrl(u8 *p)
{
	int ret = 0;
	u8 mode = p[0];

	switch (mode) {
	case 0:
		if (!ilits->suspended_by_ddi) {
			if (ilits->tp_mode == 1)
				ret = ili_switch_tp_mode(0);
			else
				ret = ili_set_tp_data_len(0, false, p + 1);
		} else {
			ret = ili_set_tp_data_len(6, false, p + 1);
		}
		if (ret < 0)
			ipio_err("Failed to switch demo mode\n");
		break;
	case 1:
		ret = ili_switch_tp_mode(1);
		if (ret < 0)
			ipio_err("Failed to switch test mode\n");
		break;
	case 2:
		if (!ilits->suspended_by_ddi && ilits->tp_mode != 0) {
			ret = ili_switch_tp_mode(0);
			if (ret < 0) {
				ipio_err("Failed to switch Debug mode\n");
				break;
			}
		}
		ret = ili_set_tp_data_len(ilits->suspended_by_ddi ? 7 : 1, false, p + 1);
		if (ret < 0)
			ipio_err("Failed to set debug len\n");
		break;
	case 3:
	case 4:
	case 5: {
		int fmt = mode == 3 ? 8 : (mode == 4 ? 9 : 10);
		int sup = ili_ic_check_debug_lite_support(fmt, false, p + 1);

		if (sup == 0) {
			ipio_info("no support DEBUG LITE mode, set to debug mode\n");
			p[0] = 2;
			return ili_tp_data_mode_ctrl(p);
		}
		if (sup != 1) {
			ipio_err("change DEBUG LITE fail\n");
			break;
		}
		ret = ili_set_tp_data_len(fmt, false, p + 1);
		if (ret < 0)
			ipio_err("Failed to set debug lite\n");
		break;
	}
	case 6:
		if (ilits->pen_type == 0) {
			ilits->pen_mode_690 = 1;
			ili_set_pen_data_len(0xf2, 6, p[1]);
		} else {
			ipio_info("no support debug pen only\n");
		}
		break;
	case 7:
		ilits->pen_mode_690 = 2;
		ili_set_pen_data_len(0xf2, 7, p[1]);
		break;
	case 8:
		ipio_info("SPI no support debug lite pen\n");
		break;
	default:
		ipio_err("Unknown TP mode ctrl\n");
		return -EINVAL;
	}
	ilits->f_62c = p[0];
	return ret < 0 ? ret : 0;
}

int ili_mp_lcm_off_env_ctrl(u8 on)
{
	ipio_info("set mp lcm off env to %d\n", on);
	if (on == 1) {
		ili_wq_ctrl(0, 1);
		return 0;
	}
	if (ilits->esd_enable || ilits->wq_bat_enable)
		ili_wq_ctrl(0, 0);
	ilits->gesture_on = 1;
	return 0;
}

/* register access of a cascade TP: only the single-IC path is reachable on this board */
int ili_cascade_rw_tp_reg(bool slave, bool write, u32 addr, u32 data, u32 len, u32 *rbuf)
{
	if (write)
		return ili_ice_mode_write(addr, data, len ? len : 4);
	ili_spi_ms_register_read(addr, rbuf, len ? len : 4, slave);
	return 0;
}
