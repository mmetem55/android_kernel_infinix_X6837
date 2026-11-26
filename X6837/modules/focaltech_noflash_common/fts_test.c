// SPDX-License-Identifier: GPL-2.0
/*
 * fts_test.c -- factory (self) test of the FT8725: ini thresholds (Conf_MultipleTest_0N.ini),
 * factory-mode raw data readout and limit comparison; sysfs node fts_test.
 *
 * Re-implemented on the primitives of the binary (enter_factory_mode / start_scan / get_rawdata /
 * read_mass_data / enter_work_mode, register map and polling counts follow the decompilation).
 * The CB, open and short evaluators of the vendor test library are not reproduced.
 */
#include "focaltech_core.h"

#define FACTORY_REG_MODE_SEL	0x00
#define FACTORY_REG_CHX_NUM	0x02
#define FACTORY_REG_CHY_NUM	0x03
#define FACTORY_REG_LINE_ADDR	0x01
#define FACTORY_REG_RAWDATA_ADDR 0x6a
#define FACTORY_REG_SCAN	0x08
#define FACTORY_REG_STATE	0xb5

struct fts_test {
	int tx_num, rx_num, node_num;
	int raw_min, raw_max, cb_min, cb_max;
	int result;			/* 1 pass, -1 fail, 0 not run */
	char *msg;
	int msg_len;
};

static struct fts_test *fts_ftest;
static DEFINE_MUTEX(fts_test_lock);

/* ---- ini ---- */
static bool ini_find_section(const char *data, size_t size, const char *section, const char **pos)
{
	size_t sl = strlen(section), i;

	for (i = 0; i + sl + 2 <= size; i++) {
		if (data[i] == '[' && !strncasecmp(data + i + 1, section, sl) && data[i + 1 + sl] == ']' &&
		    (i == 0 || data[i - 1] == '\n')) {
			*pos = data + i + sl + 2;
			return true;
		}
	}
	return false;
}

static bool ini_get_string(const struct firmware *ini, const char *section, const char *key, char *out, int outlen)
{
	const char *p, *end = (const char *)ini->data + ini->size;
	size_t kl = strlen(key);

	if (!ini_find_section((const char *)ini->data, ini->size, section, &p))
		return false;

	while (p < end && *p != '[') {
		const char *eol = memchr(p, '\n', end - p);
		size_t ll = eol ? eol - p : end - p;

		if (ll > kl && !strncasecmp(p, key, kl)) {
			const char *v = p + kl;

			while (v < p + ll && (*v == ' ' || *v == '\t'))
				v++;
			if (v < p + ll && *v == '=') {
				size_t vl;

				v++;
				while (v < p + ll && (*v == ' ' || *v == '\t'))
					v++;
				vl = p + ll - v;
				while (vl && (v[vl - 1] == '\r' || v[vl - 1] == ' '))
					vl--;
				vl = min_t(size_t, vl, outlen - 1);
				memcpy(out, v, vl);
				out[vl] = '\0';
				return true;
			}
		}
		if (!eol)
			break;
		p = eol + 1;
	}
	return false;
}

static int ini_get_int(const struct firmware *ini, const char *section, const char *key, int def)
{
	char val[32];
	long v;

	if (!ini_get_string(ini, section, key, val, sizeof(val)))
		return def;
	if (kstrtol(val, 0, &v))
		return def;
	return v;
}

/* ---- bus helpers (fts_test_read / fts_test_write: 32 byte pieces, follow-up pieces on addr+1) ---- */
static int fts_test_read(u8 addr, u8 *buf, int len)
{
	int i, n, ret;
	u8 cmd = addr;

	for (i = 0; i < len; i += 0x20) {
		n = min(len - i, 0x20);
		ret = fts_read(&cmd, 1, buf + i, n);
		if (ret < 0) {
			FTS_TEST_ERROR("read buffer fail");
			return ret;
		}
	}
	return 0;
}

static int read_mass_data(u8 addr, int byte_num, s32 *data, bool is_signed)
{
	u8 *buf;
	int i, ret;

	buf = kzalloc(byte_num, GFP_KERNEL);
	if (!buf) {
		FTS_TEST_ERROR("mass data buffer malloc fail\n");
		return -ENOMEM;
	}
	FTS_TEST_INFO("mass data len:%d", byte_num);
	ret = fts_test_read(addr, buf, byte_num);
	if (ret < 0) {
		FTS_TEST_ERROR("read mass data fail\n");
		goto out;
	}
	for (i = 0; i + 1 < byte_num; i += 2)
		data[i >> 1] = is_signed ? (s16)((buf[i] << 8) | buf[i + 1]) : (u16)((buf[i] << 8) | buf[i + 1]);
out:
	kfree(buf);
	return ret;
}

static int enter_work_mode(void)
{
	u8 mode = 0, cmd = FACTORY_REG_MODE_SEL;
	u8 w[2] = { FACTORY_REG_MODE_SEL, 0 };
	int i, j;

	FTS_TEST_DBG("Enter");
	if (fts_read(&cmd, 1, &mode, 1) >= 0 && mode == 0)
		return 0;

	for (i = 0; i < 5; i++) {
		if (fts_write(w, 2) >= 0) {
			msleep(18);
			for (j = 0; j < 20; j++) {
				if (fts_read(&cmd, 1, &mode, 1) >= 0 && mode == 0) {
					FTS_TEST_INFO("enter work mode success");
					return 0;
				}
				msleep(18);
			}
		}
		msleep(50);
	}
	FTS_TEST_ERROR("Enter work mode fail");
	return -EIO;
}

static int enter_factory_mode(void)
{
	u8 mode = 0, cmd = FACTORY_REG_MODE_SEL;
	u8 w[2] = { FACTORY_REG_MODE_SEL, 0x40 };
	int i, j;

	if (fts_read(&cmd, 1, &mode, 1) >= 0 && mode == 0x40)
		return 0;

	for (i = 0; i < 5; i++) {
		if (fts_write(w, 2) >= 0) {
			msleep(18);
			for (j = 0; j < 20; j++) {
				if (fts_read(&cmd, 1, &mode, 1) >= 0 && mode == 0x40) {
					FTS_TEST_INFO("enter factory mode success");
					msleep(200);
					return 0;
				}
				msleep(18);
			}
		}
		msleep(50);
	}
	FTS_TEST_ERROR("Enter factory mode fail");
	return -EIO;
}

/* trigger one scan (reg 0x00 |= 0x80 for non-incell) and wait for completion */
static int start_scan(void)
{
	u8 w[2] = { FACTORY_REG_MODE_SEL, 0xc0 }, cmd = FACTORY_REG_MODE_SEL, v = 0;
	int i, ret;

	ret = fts_write(w, 2);
	if (ret < 0) {
		FTS_TEST_ERROR("write start scan mode fail\n");
		return ret;
	}
	for (i = 1; i < 51; i++) {
		msleep(18);
		if (fts_read(&cmd, 1, &v, 1) >= 0 && v == 0x40)
			return 0;
		FTS_TEST_DBG("reg%x=%x,retry:%d", cmd, v, i);
	}
	FTS_TEST_ERROR("scan timeout\n");
	return -EIO;
}

static int get_tx_rx_num(struct fts_test *t)
{
	u8 cmd, v = 0;

	cmd = FACTORY_REG_CHX_NUM;
	if (fts_read(&cmd, 1, &v, 1) < 0)
		return -EIO;
	t->tx_num = v;
	cmd = FACTORY_REG_CHY_NUM;
	if (fts_read(&cmd, 1, &v, 1) < 0)
		return -EIO;
	t->rx_num = v;
	t->node_num = t->tx_num * t->rx_num;
	FTS_TEST_INFO("tx:%d rx:%d", t->tx_num, t->rx_num);
	return t->node_num > 0 ? 0 : -EINVAL;
}

static int get_rawdata(struct fts_test *t, s32 *raw)
{
	u8 w[2] = { FACTORY_REG_LINE_ADDR, 0xad };
	int ret;

	ret = enter_factory_mode();
	if (ret < 0) {
		FTS_TEST_ERROR("failed to enter factory mode,ret=%d\n", ret);
		return ret;
	}
	ret = start_scan();
	if (ret < 0) {
		FTS_TEST_ERROR("scan fail\n");
		return ret;
	}
	ret = fts_write(w, 2);
	if (ret < 0) {
		FTS_TEST_ERROR("wirte line/start addr fail\n");
		return ret;
	}
	return read_mass_data(FACTORY_REG_RAWDATA_ADDR, t->node_num * 2, raw, true);
}

static void test_msg(struct fts_test *t, const char *fmt, ...)
{
	va_list ap;

	if (t->msg_len >= 0xf00)
		return;
	va_start(ap, fmt);
	t->msg_len += vsnprintf(t->msg + t->msg_len, 0x1000 - t->msg_len, fmt, ap);
	va_end(ap);
}

static int ft8725_rawdata_test(struct fts_test *t)
{
	s32 *raw;
	int i, ret, bad = 0;

	raw = kcalloc(t->node_num, sizeof(*raw), GFP_KERNEL);
	if (!raw)
		return -ENOMEM;

	ret = get_rawdata(t, raw);
	if (ret < 0) {
		test_msg(t, "RawData Test: read fail (%d)\n", ret);
		goto out;
	}
	for (i = 0; i < t->node_num; i++) {
		if (raw[i] < t->raw_min || raw[i] > t->raw_max) {
			if (bad < 8)
				test_msg(t, "RawData node[%d,%d]=%d out of [%d,%d]\n", i / t->tx_num, i % t->tx_num,
					 raw[i], t->raw_min, t->raw_max);
			bad++;
		}
	}
	test_msg(t, "RawData Test %s (%d nodes bad)\n", bad ? "NG" : "OK", bad);
	ret = bad ? -EINVAL : 0;
out:
	kfree(raw);
	return ret;
}


/* calibrate (reg 0x04 = 4, poll for 2) */
static int chip_clb(void)
{
	u8 w[2] = { 0x04, 0x04 }, cmd = 0x04, v = 0;
	int i;

	if (fts_write(w, 2) < 0) {
		FTS_TEST_ERROR("write start clb fail\n");
		return -EIO;
	}
	for (i = 1; i < 51; i++) {
		msleep(100);
		if (fts_read(&cmd, 1, &v, 1) >= 0 && v == 0x02)
			return 0;
		FTS_TEST_DBG("reg%x=%x,retry:%d", 4, v, i);
	}
	FTS_TEST_ERROR("chip clb timeout\n");
	return -EIO;
}

/* CB values are bytes, read in 32 byte packets: addr high (0x18), addr low (0x19), data at 0x6e */
static int get_cb_incell(u16 saddr, int num, s32 *cb)
{
	u8 *buf = kzalloc(num, GFP_KERNEL);
	int i, n, ret = 0, pk = (num + 31) / 32;

	if (!buf) {
		FTS_TEST_ERROR("cb buffer malloc fail\n");
		return -ENOMEM;
	}
	FTS_TEST_INFO("cb packet:%d,remainder:%d", pk, num % 32);
	for (i = 0; i < pk; i++) {
		u16 a = saddr + 32 * i;
		u8 w[2];

		n = (i == pk - 1 && num % 32) ? num % 32 : 32;
		w[0] = 0x18; w[1] = a >> 8;
		if (fts_write(w, 2) < 0) {
			FTS_TEST_ERROR("write cb addr high fail\n");
			ret = -EIO;
			goto out;
		}
		w[0] = 0x19; w[1] = a;
		if (fts_write(w, 2) < 0) {
			FTS_TEST_ERROR("write cb addr low fail\n");
			ret = -EIO;
			goto out;
		}
		if (fts_test_read(0x6e, buf + 32 * i, n)) {
			FTS_TEST_ERROR("read cb fail\n");
			ret = -EIO;
			goto out;
		}
	}
	for (i = 0; i < num; i++)
		cb[i] = buf[i];
out:
	kfree(buf);
	return ret;
}

static int ft8725_cb_test(struct fts_test *t)
{
	s32 *cb;
	int i, ret, bad = 0;

	cb = kcalloc(t->node_num, sizeof(*cb), GFP_KERNEL);
	if (!cb)
		return -ENOMEM;

	ret = enter_factory_mode();
	if (ret < 0)
		goto out;
	ret = chip_clb();
	if (ret < 0) {
		test_msg(t, "CB Test: calibration fail\n");
		goto out;
	}
	ret = get_cb_incell(0, t->node_num, cb);
	if (ret < 0) {
		test_msg(t, "CB Test: read fail (%d)\n", ret);
		goto out;
	}
	for (i = 0; i < t->node_num; i++) {
		if (cb[i] < t->cb_min || cb[i] > t->cb_max) {
			if (bad < 8)
				test_msg(t, "CB node[%d,%d]=%d out of [%d,%d]\n", i / t->tx_num, i % t->tx_num, cb[i],
					 t->cb_min, t->cb_max);
			bad++;
		}
	}
	test_msg(t, "CB Test %s (%d nodes bad)\n", bad ? "NG" : "OK", bad);
	ret = bad ? -EINVAL : 0;
out:
	kfree(cb);
	return ret;
}

static int fts_test_entry(struct fts_test *t)
{
	const struct firmware *ini = fts_data->ini_fw;
	int ret, ok = 1;

	if (!ini) {
		test_msg(t, "ini file not found\n");
		return -ENOENT;
	}

	t->raw_min = ini_get_int(ini, "Basic_Threshold", "RawDataTest_Min",
				 ini_get_int(ini, "Basic_Threshold", "RawDataTest_Low_Min", 3000));
	t->raw_max = ini_get_int(ini, "Basic_Threshold", "RawDataTest_Max",
				 ini_get_int(ini, "Basic_Threshold", "RawDataTest_Low_Max", 15000));

	t->cb_min = ini_get_int(ini, "Basic_Threshold", "CBTest_Min", 1);
	t->cb_max = ini_get_int(ini, "Basic_Threshold", "CBTest_Max", 255);

	/* the factory scan needs the test application (second app of the image) */
	ret = fts_enter_test_environment(true);
	if (ret < 0)
		FTS_TEST_ERROR("enter test environment fail");

	ret = get_tx_rx_num(t);
	if (ret < 0) {
		test_msg(t, "get channel number fail\n");
		goto out;
	}

	if (ini_get_int(ini, "TestItem", "RAWDATA_TEST", 1)) {
		FTS_TEST_INFO("ft8725_rawdata_test");
		if (ft8725_rawdata_test(t) < 0)
			ok = 0;
	}
	if (ini_get_int(ini, "TestItem", "CB_TEST", 0)) {
		FTS_TEST_INFO("ft8725_cb_test");
		if (ft8725_cb_test(t) < 0)
			ok = 0;
	}
	ret = ok ? 0 : -EINVAL;
out:
	enter_work_mode();
	/* back to the normal application */
	fts_enter_test_environment(false);
	fts_fw_resume(true, 2);
	return ret;
}

static int fts_test_run(struct fts_test *t)
{
	struct fts_ts_data *ts = fts_data;
	int ret;

	t->msg_len = 0;
	t->result = 0;
	memset(t->msg, 0, 0x1000);

	fts_irq_disable();
	if (ts->esdcheck_support)
		fts_esdcheck_switch(ts, false);

	ret = fts_test_entry(t);
	t->result = ret ? -1 : 1;

	if (ts->esdcheck_support)
		fts_esdcheck_switch(ts, true);
	fts_irq_enable();
	return ret;
}

/* tran_touch's selftest hook: 1 = pass, -1 = fail */
int tran_fts_get_SelftestResult(void)
{
	int ret = -1;

	FTS_TEST_INFO("tran_fts_get_SelftestResult");
	if (!fts_ftest)
		return -1;

	mutex_lock(&fts_test_lock);
	ret = fts_test_run(fts_ftest);
	mutex_unlock(&fts_test_lock);
	return ret ? -1 : 1;
}

/* ---- sysfs: fts_test ---- */
static ssize_t fts_test_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	int n;

	if (!fts_ftest)
		return -ENODEV;
	mutex_lock(&fts_test_lock);
	n = snprintf(buf, 0x1000, "result:%s\n%s", fts_ftest->result > 0 ? "PASS" : (fts_ftest->result < 0 ? "FAIL" : "NA"),
		     fts_ftest->msg);
	mutex_unlock(&fts_test_lock);
	return n;
}

static ssize_t fts_test_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	if (!fts_ftest)
		return -ENODEV;
	mutex_lock(&fts_test_lock);
	fts_test_run(fts_ftest);
	mutex_unlock(&fts_test_lock);
	return count;
}

static DEVICE_ATTR(fts_test, 0644, fts_test_show, fts_test_store);

int fts_test_init(struct fts_ts_data *ts_data)
{
	fts_ftest = kzalloc(sizeof(*fts_ftest), GFP_KERNEL);
	if (!fts_ftest) {
		FTS_TEST_ERROR("malloc memory for test fail");
		return -ENOMEM;
	}
	fts_ftest->msg = kzalloc(0x1000, GFP_KERNEL);
	if (!fts_ftest->msg) {
		kfree(fts_ftest);
		fts_ftest = NULL;
		return -ENOMEM;
	}
	if (device_create_file(ts_data->dev, &dev_attr_fts_test))
		FTS_TEST_ERROR("create fts_test sysfs fail");
	return 0;
}

int fts_test_exit(struct fts_ts_data *ts_data)
{
	device_remove_file(ts_data->dev, &dev_attr_fts_test);
	if (fts_ftest) {
		kfree(fts_ftest->msg);
		kfree(fts_ftest);
		fts_ftest = NULL;
	}
	return 0;
}
