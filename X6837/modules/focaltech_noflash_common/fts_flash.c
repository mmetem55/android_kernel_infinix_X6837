// SPDX-License-Identifier: GPL-2.0
/*
 * fts_flash.c -- noflash firmware download: boot entry, pram/dram write with ECC check,
 * resume/recovery download paths, upgrade through sysfs and the initial firmware work
 */
#include "focaltech_core.h"

struct fts_upgrade *fwupgrade;

/* upgrade_setting_list[]: boot id, max_len, ecc_block, ecc_ok, boot_state, boot_delay, ... */
static const struct fts_upgrade_setting upgrade_setting_list[] = {
	{ { 0x87, 0x19 }, { 0, 0 }, 0x10000, 0x20000, 0x00, 2, 8, 1, 1, 1, 0, 0 },
	{ { 0x86, 0x22 }, { 0, 0 }, 0x10000, 0x20000, 0x00, 2, 8, 1, 1, 0, 0, 0 },
	{ { 0x87, 0x56 }, { 0, 0 }, 0x16000, 0x7ffe, 0xa5, 1, 8, 0, 2, 0, 1, 0 },
	{ { 0x80, 0x09 }, { 0, 0 }, 0x16000, 0x7ffe, 0xa5, 1, 8, 0, 2, 0, 1, 0 },
	{ { 0x86, 0x32 }, { 0, 0 }, 0x10000, 0x20000, 0xa5, 1, 12, 0, 1, 0, 0, 0 },
	{ { 0x86, 0x42 }, { 0, 0 }, 0x10000, 0x20000, 0xa5, 1, 12, 0, 1, 0, 0, 0 },
	{ { 0x87, 0x20 }, { 0, 0 }, 0x16000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 1, 0 },
	{ { 0x87, 0x22 }, { 0, 0 }, 0x16000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 1, 0 },
	{ { 0x82, 0x01 }, { 0, 0 }, 0x18000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 0, 0 },
	{ { 0xf0, 0xc6 }, { 0, 0 }, 0x15000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 1, 0 },
	{ { 0x56, 0x62 }, { 0, 0 }, 0x20000, 0x20000, 0xa5, 1, 8, 0, 4, 0, 0, 5 },
	{ { 0x82, 0x05 }, { 0, 0 }, 0x1e000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 0, 0 },
	{ { 0x80, 0x57 }, { 0, 0 }, 0x15000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 1, 0 },
	{ { 0x23, 0x89 }, { 0, 0 }, 0x16000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 1, 0 },
	{ { 0x87, 0x25 }, { 0, 0 }, 0x16000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 1, 0 },
	{ { 0x82, 0x06 }, { 0, 0 }, 0x1e000, 0x20000, 0xa5, 1, 8, 0, 2, 0, 0, 0 },
};

static inline const struct fts_upgrade_setting *set_nf(void)
{
	return fwupgrade ? fwupgrade->setting : NULL;
}

static bool fts_upg_valid(const char *who)
{
	if (!fwupgrade || !fwupgrade->ts_data || !fwupgrade->setting) {
		FTS_ERROR("upgrade/ts_data/setting_nf is null");
		return false;
	}
	return true;
}

int fts_check_bootid(void)
{
	u8 cmd = 0x90, id[2] = { 0 };
	int ret;

	if (!fts_upg_valid(__func__))
		return -EINVAL;

	ret = fts_read(&cmd, 1, id, 2);
	if (ret < 0) {
		FTS_ERROR("read boot id(0x%02x 0x%02x) fail", id[0], id[1]);
		return ret;
	}
	FTS_INFO("read boot id:0x%02x 0x%02x", id[0], id[1]);
	if (id[0] == set_nf()->id[0] && id[1] == set_nf()->id[1])
		return 0;
	return -EIO;
}

static int fts_enter_into_boot(void)
{
	const struct fts_upgrade_setting *s = set_nf();
	u8 cmd = 0x55;
	int i, t;

	if (!fts_upg_valid(__func__))
		return -EINVAL;

	FTS_INFO("enter into boot environment");
	for (i = 0; i < 0x1e; i++) {
		fts_reset_proc(0);
		mdelay(s->boot_delay + i);
		for (t = 0; t < 3; t++) {
			if (fts_write(&cmd, 1) >= 0) {
				mdelay(s->boot_delay);
				if (fts_check_bootid() == 0) {
					FTS_INFO("boot id check pass, retry=%d", i);
					return 0;
				}
			}
		}
	}
	return -EIO;
}

/* 0xAD sets the 24 bit start address, 0xAE writes up to 0x7ff0 bytes of data */
int fts_dpram_write(u32 saddr, const u8 *buf, u32 len, bool wpram)
{
	const struct fts_upgrade_setting *s = set_nf();
	u32 base = wpram ? saddr : 0xd00000 + saddr;
	u32 rounds, rem, i;
	u8 *tx;
	int ret = 0;

	FTS_INFO("dpram write");
	if (!fts_upg_valid(__func__))
		return -EINVAL;
	if (!buf) {
		FTS_ERROR("fw buf is null");
		return -EINVAL;
	}
	if (len < 0x120 || len > s->max_len) {
		FTS_ERROR("fw length(%d) fail", len);
		return -EINVAL;
	}
	tx = vzalloc(0x7ff7);
	if (!tx) {
		FTS_ERROR("malloc memory for pram write buffer fail");
		return -ENOMEM;
	}

	rounds = len / 0x7ff0;
	rem = len % 0x7ff0;
	if (rem)
		rounds++;
	FTS_INFO("write data, num:%d remainder:%d", rounds, rem);

	for (i = 0; i < rounds; i++) {
		u32 addr = base + i * 0x7ff0;
		u32 n = (i == rounds - 1 && rem) ? rem : 0x7ff0;

		tx[0] = 0xad;
		tx[1] = addr >> 16;
		tx[2] = addr >> 8;
		tx[3] = addr;
		ret = fts_write(tx, 4);
		if (ret < 0) {
			FTS_ERROR("set write address(%d) fail", i);
			break;
		}
		tx[0] = 0xae;
		memcpy(tx + 1, buf + i * 0x7ff0, n);
		ret = fts_write(tx, n + 1);
		if (ret < 0) {
			FTS_ERROR("write fw to pram(%d) fail", i);
			break;
		}
	}
	vfree(tx);
	return ret;
}

/* fast download needs reg 0xdb >= 0x18 and reg 0xf2 (6 byte command) = 0x55 */
static bool fts_check_fast_download(void)
{
	u8 reg_db = 0, f2 = 0, cmd = 0xdb;
	u8 f2cmd[6] = { 0xf2, 0x00, 0x78, 0x0a, 0x00, 0x02 };

	if (fts_read(&cmd, 1, &reg_db, 1) < 0) {
		FTS_ERROR("read 0xdb fail");
		goto no;
	}
	if (fts_read(f2cmd, 6, &f2, 1) < 0) {
		FTS_ERROR("read f2 fail");
		goto no;
	}
	FTS_INFO("0xdb = 0x%x, 0xF2 = 0x%x", reg_db, f2);
	if (reg_db >= 0x18 && f2 == 0x55) {
		FTS_INFO("IC support fast-download");
		return true;
	}
no:
	FTS_INFO("IC not support fast-download");
	return false;
}

/* 0xAE addr(3) len(2) data in one write; used when the setting has pram_direct set */
static int fts_dpram_write_pe(const u8 *buf, u32 len)
{
	const struct fts_upgrade_setting *s = set_nf();
	bool fast = true;
	u32 chunk = 0x7ff0, rounds, rem, i, off = 0;
	u8 *tx;
	int ret = 0;

	FTS_INFO("dpram write");
	if (!fts_upg_valid(__func__))
		return -EINVAL;
	if (!buf) {
		FTS_ERROR("fw buf is null");
		return -EINVAL;
	}
	if (len < 0x120 || len > s->max_len) {
		FTS_ERROR("fw length(%d) fail", len);
		return -EINVAL;
	}
	if (s->unk) {
		fast = fts_check_fast_download();
		if (!fast)
			chunk = 0xffc;
	}
	tx = vzalloc(chunk + 7);
	if (!tx) {
		FTS_ERROR("malloc memory for pram write buffer fail");
		return -ENOMEM;
	}
	rounds = len / chunk;
	rem = len - rounds * chunk;
	if (rem)
		rounds++;
	FTS_INFO("write data, num:%d remainder:%d", rounds, rem);

	tx[0] = 0xae;
	for (i = 0; i < rounds; i++) {
		u32 a = i * chunk;
		u32 n = (i == rounds - 1 && rem) ? rem : chunk;

		tx[1] = a >> 16;
		tx[2] = a >> 8;
		tx[3] = a;
		tx[4] = n >> 8;
		tx[5] = n;
		memcpy(tx + 6, buf + off, n);
		ret = fts_write(tx, n + 6);
		if (ret < 0) {
			FTS_ERROR("write fw to pram(%d) fail", i);
			break;
		}
		if (!fast)
			mdelay(3);
		off += chunk;
	}
	vfree(tx);
	return ret;
}

/* hardware ECC: 0xcc start/length, wait for ecc_ok in 0xce, compare 0xcd with the host CRC */
int fts_ecc_check(const u8 *buf, u32 len, u32 ecc_saddr)
{
	const struct fts_upgrade_setting *s = set_nf();
	u32 block = s->ecc_block ? s->ecc_block : 0x40000;
	u32 blocks = (len + block - 1) / block, off = 0, b;

	FTS_INFO("ecc check");
	for (b = 0; b < blocks; b++) {
		u32 n = (b == blocks - 1 && len % block) ? len % block : block;
		u16 ecc = 0, tp;
		u32 i, saddr = ecc_saddr + off;
		int k, tries;
		u8 cmd[7], r = 0, rd[2];

		for (i = 0; i + 1 < n; i += 2) {
			ecc ^= (buf[off + i] << 8) | buf[off + i + 1];
			for (k = 0; k < 16; k++)
				ecc = (ecc & 1) ? (ecc >> 1) ^ 0x8408 : ecc >> 1;
		}

		FTS_INFO("ecc calc in tp");
		cmd[0] = 0xcc;
		cmd[1] = saddr >> 16;
		cmd[2] = saddr >> 8;
		cmd[3] = saddr;
		cmd[4] = n >> 16;
		cmd[5] = n >> 8;
		cmd[6] = n;
		if (fts_write(cmd, 7) < 0) {
			FTS_ERROR("ecc calc cmd fail");
			return -EIO;
		}
		mdelay(2);
		if (!s->ecc_poll) {
			cmd[0] = 0xce;
			for (tries = 100; tries; tries--) {
				if (fts_read(cmd, 1, &r, 1) < 0) {
					FTS_ERROR("ecc finish cmd fail");
					return -EIO;
				}
				if (r == s->ecc_ok)
					break;
				mdelay(1);
			}
			if (!tries) {
				FTS_ERROR("ecc finish timeout");
				return -EIO;
			}
		} else {
			mdelay(s->ecc_poll);
		}
		cmd[0] = 0xcd;
		if (fts_read(cmd, 1, rd, 2) < 0) {
			FTS_ERROR("ecc read cmd fail");
			return -EIO;
		}
		tp = (rd[0] << 8) | rd[1];
		FTS_INFO("ecc in tp:%04x,host:%04x,i:%d", tp, ecc, b);
		if (tp != ecc)
			return -EIO;
		off += n;
	}
	return 0;
}

static int fts_pram_start(void)
{
	u8 cmd = 0x08;

	FTS_INFO("remap to start pram");
	if (fts_write(&cmd, 1) < 0) {
		FTS_ERROR("write start pram cmd fail");
		FTS_ERROR("pram start fail");
		return -EIO;
	}
	msleep(10);
	return 0;
}

static int fts_dram_write_ecc(const u8 *fw, u32 fw_len)
{
	const struct fts_upgrade_setting *s = set_nf();
	u32 dram_field, pram_field;
	const u8 *dram;
	u32 dram_len;
	int ret;

	FTS_INFO("begin to write dram data(bin len:%d)", fw_len);
	if (!s) {
		FTS_ERROR("upgrade/setting_nf is null");
		return -EINVAL;
	}
	dram_field = (fw[0x108] << 8) | fw[0x109];
	if (!dram_field || dram_field + ((fw[0x10a] << 8) | fw[0x10b]) != 0xffff) {
		FTS_INFO("no support dram,const len(%x %x)", dram_field, (fw[0x10a] << 8) | fw[0x10b]);
		return 0;
	}
	pram_field = (fw[0x100] << 8) | fw[0x101];
	dram = fw + pram_field * s->word_unit;
	dram_len = dram_field * s->word_unit;
	FTS_INFO("dram buf length in fact:%d,offset:%d", dram_len, pram_field * s->word_unit);

	ret = fts_dpram_write(0, dram, dram_len, false);
	if (ret < 0) {
		FTS_ERROR("write dram fail");
		return ret;
	}
	ret = fts_ecc_check(dram, dram_len, 0);
	if (ret < 0) {
		FTS_ERROR("dram ecc check fail");
		return ret;
	}
	FTS_INFO("dram data write successfully");
	return 0;
}

static int fts_pram_write_ecc(const u8 *fw, u32 fw_len)
{
	const struct fts_upgrade_setting *s = set_nf();
	u32 pram_field, pram_len;
	int ret;

	FTS_INFO("begin to write pram app(bin len:%d)", fw_len);
	if (!s) {
		FTS_ERROR("upgrade/setting_nf is null");
		return -EINVAL;
	}
	pram_field = (fw[0x100] << 8) | fw[0x101];
	if (pram_field + ((fw[0x102] << 8) | fw[0x103]) != 0xffff) {
		FTS_ERROR("pram code len(%x %x) fail", pram_field, (fw[0x102] << 8) | fw[0x103]);
		return -EINVAL;
	}
	pram_len = pram_field * s->word_unit;
	FTS_INFO("pram app length in fact:%d", pram_len);

	ret = s->pram_direct ? fts_dpram_write_pe(fw, pram_len) : fts_dpram_write(0, fw, pram_len, true);
	if (ret >= 0) {
		ret = fts_ecc_check(fw, pram_len, 0);
		if (ret < 0)
			FTS_ERROR("pram ecc check fail");
	}
	if (ret < 0) {
		FTS_ERROR("write pram fail");
		return ret;
	}
	FTS_INFO("pram app write successfully");
	return 0;
}

int fts_fw_write_start(const u8 *buf, u32 len, bool need_reset)
{
	struct fts_ts_data *ts_data;
	int ret;

	FTS_INFO("begin to write and start fw(bin len:%d)", len);
	if (!fts_upg_valid(__func__))
		return -EINVAL;
	ts_data = fwupgrade->ts_data;
	ts_data->boot_mode = 0;

	if (need_reset) {
		ret = fts_enter_into_boot();
		if (ret < 0) {
			FTS_ERROR("enter into boot environment fail");
			return ret;
		}
	}

	ret = fts_pram_write_ecc(buf, len);
	if (ret < 0)
		return ret;

	if (set_nf()->has_dram) {
		ret = fts_dram_write_ecc(buf, len);
		if (ret < 0) {
			FTS_ERROR("write dram fail");
			return ret;
		}
	}

	ret = fts_pram_start();
	if (ret < 0)
		return ret;

	ts_data->boot_mode = 1;
	FTS_INFO("fw download successfully");
	return 0;
}

/* stop the ESD worker while the firmware is (re)loaded and restart it afterwards */
static void fts_fw_esd_stop(struct fts_ts_data *ts_data)
{
	if (ts_data->esdcheck_support)
		fts_esdcheck_switch(ts_data, false);
}

static void fts_fw_esd_start(struct fts_ts_data *ts_data)
{
	if (ts_data->esdcheck_support)
		fts_esdcheck_switch(ts_data, true);
}

int fts_fw_download(const u8 *fw, u32 len)
{
	struct fts_ts_data *ts_data;
	int ret = 0, i;

	FTS_INFO("fw upgrade download function");
	if (!fts_upg_valid(__func__))
		return -EINVAL;
	if (!fw) {
		FTS_ERROR("fw/len(%d) is invalid", len);
		return -EINVAL;
	}
	ts_data = fwupgrade->ts_data;

	ts_data->fw_loading = true;
	fts_irq_disable();
	fts_fw_esd_stop(ts_data);

	for (i = 1; ; i++) {
		if (i == 4) {
			FTS_ERROR("fw download fail");
			ret = -EIO;
			break;
		}
		FTS_INFO("fw download times:%d", i);
		if (!fts_fw_write_start(fw, len, true))
			break;
	}

	if (!ret)
		fts_fw_esd_start(ts_data);
	fts_irq_enable();
	ts_data->fw_loading = false;
	return ret;
}

static void fts_fw_name(char *name, size_t sz)
{
	snprintf(name, sz, "%s_0%d.bin", "focaltech_ts_fw", fts_tran_supplier_id());
}

/* download after a power cycle / resume: re-sends the app, gesture app when going into gesture mode */
int fts_fw_resume(bool need_reset, int mode)
{
	struct fts_ts_data *ts_data;
	const struct firmware *fw = NULL;
	const u8 *buf;
	u32 len, offset;
	char name[0x80];
	int ret, i;
	bool irq_was_off;

	FTS_INFO("fw upgrade resume function");
	if (!fts_upg_valid(__func__) || !fwupgrade->fw) {
		FTS_ERROR("upg/fw is null");
		return -EINVAL;
	}
	ts_data = fwupgrade->ts_data;
	if (ts_data->fw_loading) {
		FTS_INFO("fw is loading, not download again");
		return -EINVAL;
	}

	fts_fw_name(name, sizeof(name));
	ret = request_firmware(&fw, name, ts_data->dev);
	if (ret == 0) {
		FTS_INFO("firmware(%s) request successfully", name);
		buf = fw->data;
		len = fw->size;
	} else {
		FTS_ERROR("%s:firmware(%s) request fail,ret=%d\n", __func__, name, ret);
		FTS_INFO("download fw from bootimage");
		buf = fwupgrade->fw;
		len = fwupgrade->fw_length;
	}

	if (len < 0x120 || !buf) {
		FTS_ERROR("fw/len(%d) is invalid", len);
		ret = -EINVAL;
		goto out;
	}

	if (mode == 1 || (mode == 0 && ts_data->gesture_support && ts_data->suspended)) {
		offset = set_nf()->max_len * 2;
		if (offset >= len) {
			FTS_INFO("not support gesture-app");
			ret = 0;
			goto out;
		}
	} else {
		offset = 0;
	}

	ts_data->fw_loading = true;
	irq_was_off = ts_data->irq_disabled;
	if (!irq_was_off)
		fts_irq_disable();
	fts_fw_esd_stop(ts_data);

	for (i = 1; ; i++) {
		if (i == 4) {
			FTS_ERROR("fw download fail");
			ret = -EIO;
			break;
		}
		FTS_INFO("fw download times:%d", i);
		if (!fts_fw_write_start(buf + offset, len - offset, need_reset)) {
			ret = 0;
			break;
		}
	}
	if (!ret)
		fts_fw_esd_start(ts_data);
	if (!irq_was_off)
		fts_irq_enable();
	ts_data->fw_loading = false;
out:
	if (fw)
		release_firmware(fw);
	return ret;
}

int fts_enter_gesture_fw(void)
{
	return fts_fw_resume(true, 1);
}

int fts_enter_normal_fw(void)
{
	return fts_fw_resume(true, 2);
}

/* the chip fell back to boot mode: download the firmware again */
int fts_fw_recovery(void)
{
	struct fts_ts_data *ts_data;
	u8 cmd, boot = 0, cid = 0;
	int ret;

	FTS_INFO("check if boot recovery");
	if (!fts_upg_valid(__func__)) {
		FTS_ERROR("upg/ts_data/setting_nf is null");
		return -EINVAL;
	}
	ts_data = fwupgrade->ts_data;
	if (ts_data->fw_loading) {
		FTS_INFO("fw is loading, not download again");
		return -EINVAL;
	}

	ts_data->boot_mode = 0;
	ret = fts_check_bootid();
	if (ret < 0) {
		FTS_ERROR("check boot id fail");
		ts_data->boot_mode = 1;
		return ret;
	}

	cmd = 0xd0;
	ret = fts_read(&cmd, 1, &boot, 1);
	if (ret < 0) {
		FTS_ERROR("read boot state failed, ret=%d", ret);
		ts_data->boot_mode = 1;
		return ret;
	}
	if (boot != set_nf()->boot_state) {
		FTS_INFO("not in boot mode(0x%x),exit", boot);
		ts_data->boot_mode = 1;
		return -EIO;
	}

	FTS_INFO("abnormal situation,need download fw");
	ret = fts_fw_resume(false, 0);
	if (ret < 0) {
		FTS_ERROR("fts_fw_resume fail");
		return ret;
	}
	cmd = FTS_REG_CHIP_ID;
	ret = fts_read(&cmd, 1, &cid, 1);
	FTS_INFO("read chip id:0x%02x", cid);
	fts_tp_state_recovery(ts_data);
	FTS_INFO("boot recovery pass");
	return ret;
}

/* load the test application (second app of the image) for the factory test */
int fts_enter_test_environment(bool test_state)
{
	struct fts_ts_data *ts_data;
	u32 offset;
	u8 cmd = 0xb4, v = 0;
	int i;

	FTS_INFO("fw test download function");
	if (!fts_upg_valid(__func__)) {
		FTS_ERROR("upgrade/ts_data/setting_nf is null");
		return -EINVAL;
	}
	ts_data = fwupgrade->ts_data;
	if (ts_data->fw_loading) {
		FTS_INFO("fw is loading, not download again");
		return -EINVAL;
	}

	if (!fwupgrade->fw || fwupgrade->fw_length <= set_nf()->max_len) {
		FTS_INFO("not multi-app");
		return 0;
	}

	offset = test_state ? set_nf()->max_len : 0;
	ts_data->fw_loading = true;
	for (i = 1; ; i++) {
		if (i == 4) {
			ts_data->fw_loading = false;
			FTS_ERROR("fw(addr:%x) download fail", offset);
			return -EIO;
		}
		FTS_INFO("fw download times:%d", i);
		if (!fts_fw_write_start(fwupgrade->fw + offset, fwupgrade->fw_length, true))
			break;
	}
	ts_data->fw_loading = false;
	msleep(50);
	fts_read(&cmd, 1, &v, 1);
	FTS_INFO("regb4:0x%02x", v);
	return 0;
}

/* sysfs fwupgradebin / fwforceupg: download a firmware file requested by name */
int fts_upgrade_bin(char *fw_name, bool force)
{
	const struct firmware *fw = NULL;
	u8 *buf;
	int len, ret;

	FTS_INFO("start upgrade with fw bin");
	if (!fts_upg_valid(__func__)) {
		FTS_ERROR("upgrade/ts_data/setting_nf is null");
		return -EINVAL;
	}
	if (fwupgrade->ts_data->fw_loading) {
		FTS_INFO("fw is loading, not download again");
		return -EINVAL;
	}

	ret = request_firmware(&fw, fw_name, fwupgrade->ts_data->dev);
	if (ret) {
		FTS_INFO("firmware(%s) request fail,ret=%d", fw_name, ret);
		ret = -EIO;
		goto bad;
	}
	FTS_INFO("firmware(%s) request successfully", fw_name);
	buf = vmalloc(fw->size);
	if (!buf) {
		FTS_ERROR("fw buffer vmalloc fail");
		release_firmware(fw);
		ret = -ENOMEM;
		goto bad;
	}
	memcpy(buf, fw->data, fw->size);
	len = fw->size;
	release_firmware(fw);

	if (len < 0x120) {
		ret = -EINVAL;
		vfree(buf);
		goto bad;
	}
	FTS_INFO("fw bin file len:%d", len);
	ret = fts_fw_download(buf, len);
	if (ret < 0)
		FTS_ERROR("upgrade fw bin failed");
	else
		FTS_INFO("upgrade fw bin success");
	vfree(buf);
	return ret < 0 ? ret : 0;
bad:
	if (ret == -EIO)
		FTS_INFO("not support vfs_read to get fw file");
	FTS_ERROR("read fw bin file(%s) fail, len:%d", fw_name, -EINVAL);
	return -EINVAL;
}

/* ---- init / work ---- */
static void fts_fwupg_work(struct work_struct *work)
{
	const struct firmware *fw = NULL;
	char name[0x80];
	int ret, retry;
	u8 cmd = FTS_REG_CHIP_ID, cid = 0;
	u8 *buf;
	struct fts_ts_data *ts_data;

	FTS_INFO("fw upgrade work function");
	if (!fwupgrade || !fwupgrade->ts_data) {
		FTS_ERROR("upg/ts_data is null");
		goto fail;
	}
	ts_data = fwupgrade->ts_data;

	FTS_DEBUG("get upgrade fw file");
	msleep(500);
	fts_fw_name(name, sizeof(name));
	ret = request_firmware(&fw, name, ts_data->dev);
	for (retry = 50; ret != 0 && retry; retry--) {
		FTS_INFO("firmware(%s) request fail,ret=%d", name, ret);
		msleep(200);
		ret = request_firmware(&fw, name, ts_data->dev);
	}
	if (ret != 0) {
		/* the binary falls back to the firmware linked into the module; none is available here */
		FTS_ERROR("get file fail, can't upgrade");
		goto fail;
	}
	FTS_INFO("firmware(%s) request successfully", name);

	buf = vmalloc(fw->size);
	if (!buf) {
		FTS_ERROR("fw buffer vmalloc fail");
		release_firmware(fw);
		goto fail;
	}
	memcpy(buf, fw->data, fw->size);
	fwupgrade->fw = buf;
	fwupgrade->fw_length = fw->size;
	fwupgrade->fw_from_request = true;
	ts_data->fw_ver_base = buf[0x10e];
	release_firmware(fw);

	FTS_INFO("upgrade fw file len:%d", fwupgrade->fw_length);
	if (fwupgrade->fw_length < 0x120) {
		FTS_ERROR("fw file len(%d) fail", fwupgrade->fw_length);
		FTS_ERROR("get file fail, can't upgrade");
		goto fail;
	}
	if (ts_data->fw_loading) {
		FTS_INFO("fw is loading, not download again");
		return;
	}
	if (fts_fw_download(fwupgrade->fw, fwupgrade->fw_length) < 0) {
		FTS_ERROR("fw auto download failed");
		return;
	}
	msleep(50);
	fts_read(&cmd, 1, &cid, 1);
	FTS_INFO("read chip id:0x%02x", cid);
	return;
fail:
	return;
}

/* request the factory test ini (Conf_MultipleTest_0N.ini) once at boot */
static void fts_initupg_work(struct work_struct *work)
{
	char name[0x80];
	int retry, ret;

	FTS_INFO("++++");
	snprintf(name, sizeof(name), "%s_0%d.ini", "Conf_MultipleTest", fts_tran_supplier_id());
	ret = request_firmware(&fts_data->ini_fw, name, fts_data->dev);
	for (retry = 20; ret < 0 && retry; retry--) {
		FTS_ERROR("FTS tran request firmware failed");
		msleep(100);
		ret = request_firmware(&fts_data->ini_fw, name, fts_data->dev);
	}
	FTS_INFO("----");
}

int fts_fwupg_init(struct fts_ts_data *ts_data)
{
	int i;
	const struct fts_upgrade_setting *match = NULL;

	FTS_INFO("fw upgrade init function");
	if (!ts_data || !ts_data->ts_workqueue) {
		FTS_ERROR("ts_data/workqueue is NULL, can't run upgrade function");
		return -EINVAL;
	}

	fwupgrade = kzalloc(sizeof(*fwupgrade), GFP_KERNEL);
	if (!fwupgrade) {
		FTS_ERROR("malloc memory for upgrade fail");
		return -ENOMEM;
	}

	for (i = 0; i < ARRAY_SIZE(upgrade_setting_list); i++) {
		if (upgrade_setting_list[i].id[0] == ts_data->chip_id_h &&
		    upgrade_setting_list[i].id[1] == (ts_data->chip_id_l & 0x7f)) {
			FTS_INFO("match upgrade setting,type(ID):0x%02x%02x", ts_data->chip_id_h,
				 ts_data->chip_id_l);
			match = &upgrade_setting_list[i];
		}
	}
	if (!match) {
		FTS_ERROR("no upgrade settings match, can't upgrade");
		kfree(fwupgrade);
		fwupgrade = NULL;
		return -EINVAL - 0x2a;
	}
	fwupgrade->setting = match;

	if (ts_data->esdcheck_support)
		fts_esdcheck_switch(ts_data, false);

	fwupgrade->ts_data = ts_data;
	INIT_WORK(&ts_data->fwupg_work, fts_fwupg_work);
	queue_work_on(0x20, ts_data->ts_workqueue, &ts_data->fwupg_work);
	INIT_WORK(&ts_data->initupg_work, fts_initupg_work);
	queue_work_on(0x20, ts_data->ts_workqueue, &ts_data->initupg_work);
	return 0;
}

int fts_fwupg_exit(struct fts_ts_data *ts_data)
{
	cancel_work_sync(&ts_data->fwupg_work);
	if (fwupgrade) {
		if (fwupgrade->fw_from_request) {
			vfree(fwupgrade->fw);
			fwupgrade->fw = NULL;
		}
		kfree(fwupgrade);
		fwupgrade = NULL;
	}
	return 0;
}
