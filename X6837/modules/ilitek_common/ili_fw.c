// SPDX-License-Identifier: GPL-2.0
/*
 * ili_fw.c -- firmware (hex / ILI array) loading and IRAM download
 * ilitek_common.ko (ILITEK TDDI v3.0.9.2.230412, Transsion)
 */
#include "ilitek_v3.h"

#define ILI_FW_BUF_SIZE		0x40000
#define ILI_FBI_NUM		17
#define ILI_FW_BLOCK_MAX	0x10

/* block types (fbi[].type) */
#define BLK_AP			1
#define BLK_GESTURE		4
#define BLK_MP			5

struct ilitek_block_info {
	const char *name;	/* 0x00 */
	u32 start;		/* 0x08 */
	u32 end;		/* 0x0c */
	u32 len;		/* 0x10 */
	u32 mem_start;		/* 0x14 */
	u32 fix_mem_start;	/* 0x18 */
	u32 type;		/* 0x1c */
};

static struct ilitek_block_info fbi[ILI_FBI_NUM];
static u8 *pfw;			/* decoded firmware image, 256 KiB */
static const u8 *CTPM_FW;	/* built-in ILI file */
static u32 tfd_0;		/* number of blocks in the hex */
static u32 tfd_2;		/* end address of the hex data */
static u32 tfd_3;		/* firmware version of the new image */
static bool tfd_8;		/* hex carries block tags (0xaf/0xb0) */
static bool ili_fw_upgrade_get_firmware;

/* ---- CRC ---- */
static u32 ili_crc32_msb(const u8 *p, u32 len)
{
	u32 crc = 0xffffffff;
	u32 i;
	int b;

	for (i = 0; i < len; i++) {
		crc ^= (u32)p[i] << 24;
		for (b = 0; b < 8; b++)
			crc = (crc & 0x80000000) ? (crc << 1) ^ 0x04c11db7 : crc << 1;
	}
	return crc;
}

/* validate every block of the image by its trailing CRC32 */
int ilitek_fw_calc_file_crc(u8 *fw)
{
	u32 blocks = 0;
	int i;

	for (i = 0; i < ILI_FBI_NUM; i++) {
		struct ilitek_block_info *b = &fbi[i];
		u32 file_crc, crc;

		if (b->len > 0x3ffff) {
			ipio_err("Content of fw file is invalid. (fbi[%d].len=0x%x)\n", i, b->len);
			return -1;
		}
		if (b->end <= 4)
			continue;

		if (b->start < b->start + b->len - 4)
			crc = ili_crc32_msb(fw + b->start, b->len - 4);
		else
			crc = 0xffffffff;

		file_crc = fw[b->end - 3] << 24 | fw[b->end - 2] << 16 | fw[b->end - 1] << 8 | fw[b->end];
		ipio_debug("data crc = %x, file crc = %x\n", crc, file_crc);
		if (crc != file_crc) {
			ipio_err("Content of fw file is broken. (%d, %x, %x)\n", i, crc, file_crc);
			return -1;
		}
		blocks++;
	}

	if (blocks == 0 || fbi[5].end < 0x401 || fbi[1].end < 0x401) {
		ipio_err("Content of fw file is broken. fbi[AP].end = 0x%x, fbi[MP].end = 0x%x, block_num = %d\n",
			 fbi[5].end, fbi[1].end, blocks);
		return -1;
	}
	ipio_info("Content of fw file is correct\n");
	return 0;
}

/* ---- hex file decoding ---- */
static u32 HexToDec(const u8 *s, int len)
{
	u32 v = 0;
	int i;

	for (i = 0; i < len; i++) {
		u8 c = s[i];
		u32 d;

		if (c >= '0' && c <= '9')
			d = c - '0';
		else if (c >= 'a' && c <= 'f')
			d = c - 'a' + 10;
		else if (c >= 'A' && c <= 'F')
			d = c - 'A' + 10;
		else
			d = 0;
		v = (v << 4) | d;
	}
	return v;
}

static int ilitek_tddi_fw_hex_convert(const u8 *hex, u32 size, u8 *out)
{
	u32 i = 0, ext = 0, end_addr = 0, blocks = 0;
	int eol;

	memset(fbi, 0, sizeof(fbi));
	tfd_8 = true;

	while (i < size) {
		u32 len = HexToDec(&hex[i + 1], 2);
		u32 addr = HexToDec(&hex[i + 3], 4);
		u32 type = HexToDec(&hex[i + 7], 2);
		u32 abs;

		if (type == 0x02) {
			ext = HexToDec(&hex[i + 9], 4) >> 12;
		} else if (type == 0x04) {
			ext = HexToDec(&hex[i + 9], 4);
		} else if (type == 0xaf) {
			u32 n;

			tfd_8 = true;
			n = HexToDec(&hex[i + 0x15], 2);
			if (n > ILI_FW_BLOCK_MAX) {
				ipio_err("ERROR! block num is larger than its define (%d, %d)\n", n, ILI_FW_BLOCK_MAX);
				goto fail;
			}
			fbi[n].start = HexToDec(&hex[i + 9], 6);
			fbi[n].end = HexToDec(&hex[i + 0xf], 6);
			fbi[n].fix_mem_start = 0x7fffffff;
			fbi[n].len = fbi[n].end - fbi[n].start + 1;
			ipio_debug("Block[%d]: start_addr = %x, end = %x\n", n, fbi[n].start, fbi[n].end);
			if (n == 4)
				ilits->ges_by_driver = 1;
			blocks++;
		} else if (type == 0xb0 && tfd_8) {
			u32 n = HexToDec(&hex[i + 0xf], 2);

			if (n > ILI_FW_BLOCK_MAX) {
				ipio_err("ERROR! block num is larger than its define (%d, %d)\n", n, ILI_FW_BLOCK_MAX);
				goto fail;
			}
			fbi[n].fix_mem_start = HexToDec(&hex[i + 9], 6);
			ipio_debug("Tag 0xB0: change Block[%d] to addr = 0x%x\n", n, fbi[n].fix_mem_start);
		}

		abs = addr + ext * 0x10000;
		eol = hex[i + len * 2 + 0xb] == '\r' ? 2 : 1;
		i += len * 2 + 0xb;

		if (abs > 0x3ffff) {
			ipio_err("Invalid hex format %d\n", abs);
			goto fail;
		}
		if (type == 0 && len) {
			u32 k;

			end_addr = abs + len;
			for (k = 0; k < len; k++)
				out[abs + k] = HexToDec(&hex[i - len * 2 - 2 + 2 * k], 2);
		}
		i += eol;
	}

	if (ilitek_fw_calc_file_crc(out) < 0)
		goto fail;

	tfd_2 = end_addr;
	tfd_0 = blocks;
	return 0;
fail:
	ipio_err("Convert hex file failed\n");
	tfd_2 = end_addr;
	tfd_0 = blocks;
	return -1;
}

/* the built-in ILI array: 0x100 byte header followed by the image */
static int ilitek_tddi_fw_ili_convert(u8 *out)
{
	const u8 *fw = ilits->fw_def;
	u32 size = ilits->fw_size - 0x100;
	u32 mapping;
	u8 nblocks;
	int i;
	u32 off = 0, pos = 0x89;

	CTPM_FW = fw;
	if (size > ILI_FW_BUF_SIZE) {
		ipio_err("size of ILI file is invalid\n");
		return -1;
	}
	if (fw[0x16] == 0xff && fw[0x17] == 0xff && fw[0x18] == 0xff && fw[0x19] == 0xff) {
		ipio_err("Invaild ILI format, abort!\n");
		return -1;
	}

	nblocks = fw[0x83];
	mapping = fw[0x81] << 8 | fw[0x82];
	ipio_info("Parsing ILI file, block num = %d, block mapping = %x\n", nblocks, mapping);
	if (nblocks - 1 >= ILI_FW_BLOCK_MAX || !mapping) {
		ipio_err("Number of block or block mapping is invalid, abort!\n");
		return -1;
	}

	memset(fbi, 0, sizeof(fbi));
	tfd_2 = 0;
	tfd_8 = true;

	for (i = 0; ; i++) {
		const u8 *p = fw + off;
		u32 id = p[7], mem = p[4] << 16 | p[5] << 8 | p[6];

		if (id && mem) {
			if (id > 0x10)
				BUG();
			fbi[id].fix_mem_start = mem;
		}
		if (pos == 0xe9)
			break;
		if (mapping >> (i & 0x1f) & 1) {
			const u8 *q = fw + pos;

			if (i > 0xf)
				BUG();
			fbi[i + 1].start = q[-5] << 16 | q[-4] << 8 | q[-3];
			fbi[i + 1].end = q[-2] << 16 | q[-1] << 8 | q[0];
			if (fbi[i + 1].fix_mem_start == 0)
				fbi[i + 1].fix_mem_start = 0x7fffffff;
			fbi[i + 1].len = fbi[i + 1].end - fbi[i + 1].start + 1;
			ipio_debug("Block[%d]: start_addr = %x, end = %x, fix_mem_start = 0x%x\n",
				   i + 1, fbi[i + 1].start, fbi[i + 1].end, fbi[i + 1].fix_mem_start);
			if (pos == 0x9b)
				ilits->ges_by_driver = 1;
		}
		pos += 6;
		off += 4;
	}

	memcpy(out, fw + 0x100, size);
	return ilitek_fw_calc_file_crc(out);
}

static u32 le32_at(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

/* derive the memory map and the report info from the decoded image */
static int ilitek_tddi_fw_update_block_info(u8 *fw)
{
	u32 gest_ap_end, ges_start, ges_end, ap_len;
	u32 v, res_mode, cust_off;
	u8 pen;
	const u8 *info;
	u32 end = fbi[1].end;
	struct ilitek_ic_info *c = ilits->chip;

	if (!tfd_8) {
		ipio_err("HEX TAG is invalid (0x%X)\n", 0);
		return -0x73;
	}

	fbi[1].mem_start = fbi[1].fix_mem_start != 0x7fffffff ? fbi[1].fix_mem_start : 0;
	fbi[2].mem_start = fbi[2].fix_mem_start != 0x7fffffff ? fbi[2].fix_mem_start : 0x20610;
	fbi[3].mem_start = fbi[3].fix_mem_start != 0x7fffffff ? fbi[3].fix_mem_start : fbi[2].len + fbi[2].mem_start;
	fbi[5].mem_start = fbi[5].fix_mem_start != 0x7fffffff ? fbi[5].fix_mem_start : 0;
	fbi[7].mem_start = fbi[7].fix_mem_start != 0x7fffffff ? fbi[7].fix_mem_start : 0;
	fbi[8].mem_start = fbi[8].fix_mem_start != 0x7fffffff ? fbi[8].fix_mem_start : 0;
	fbi[6].mem_start = fbi[6].fix_mem_start != 0x7fffffff ? fbi[6].fix_mem_start : 0;
	fbi[10].mem_start = fbi[10].fix_mem_start != 0x7fffffff ? fbi[10].fix_mem_start : 0;

	/* gesture loader info is stored at fixed negative offsets from the AP block end */
	fbi[4].mem_start = le32_at(fw + end - 0x37);
	gest_ap_end = le32_at(fw + end - 0x33);
	ges_start = le32_at(fw + end - 0x2f);
	ges_end = le32_at(fw + end - 0x2b);
	ap_len = gest_ap_end - fbi[4].mem_start ? gest_ap_end - fbi[4].mem_start + 1 : 0;
	if (ges_end - ges_start)
		fbi[4].len = ges_end - ges_start;
	fbi[4].start = ges_start;
	ipio_info("==== Gesture loader info ====\n");
	ipio_info("gesture move to ap addr => start = 0x%x, ap_end = 0x%x, ap_len = 0x%x\n",
		  fbi[4].mem_start, gest_ap_end, ap_len);
	ipio_info("gesture hex addr => start = 0x%x, gesture_end = 0x%x, gesture_len = 0x%x\n",
		  ges_start, ges_end, ges_end - ges_start);
	ipio_info("=============================\n");

	fbi[1].name = "AP";
	fbi[2].name = "DATA";
	fbi[3].name = "TUNING";
	fbi[5].name = "MP";
	fbi[4].name = "GESTURE";
	fbi[7].name = "TAG";
	fbi[8].name = "PARA_BACKUP";
	fbi[6].name = "DDI";
	fbi[10].name = "PEN";
	fbi[3].type = 1;
	fbi[1].type = 1;
	fbi[2].type = 1;
	fbi[10].type = 1;
	fbi[5].type = BLK_MP;
	fbi[4].type = BLK_GESTURE;

	ipio_info("Parsing hex info start addr = 0x%x\n", end - 0x4f);
	info = fw + end - 0x4f;
	memcpy(&ILF(0x6dc, u8), info, 0x48);
	ILF(0x723, u32) = le32_at(info + 0x47);
	ipio_info("Parsing hex mp ver addr = 0x%x\n", fbi[5].end - 0x1f);
	ILF(0x727, u32) = le32_at(fw + fbi[5].end - 0x1f);

	c->core_ver = swab32(ILF(0x720, u32));
	ipio_info("New FW Core version = %x\n", c->core_ver);

	tfd_3 = ILF(0x70c, u8) << 24 | ILF(0x70d, u8) << 16 | ILF(0x70e, u8) << 8 | ILF(0x70f, u8);
	ilits->base_version = ILF(0x70e, u8);

	v = ILF(0x6dc, u32);
	ILF(0x76f, u32) = v;
	res_mode = v & 0x700;
	if (c->core_ver < 0x1040700)
		res_mode = 0;
	ILF(0x76f, u32) = res_mode | (v & 0xfffff8ff);

	pen = (v >> 14) & 3;
	if ((c->core_ver >> 16) < 0x107)
		pen = 3;
	ilits->pen_type = pen;

	if ((c->core_ver >> 16) < 0x107) {
		u32 cust = v & 0xf800;

		if (c->core_ver < 0x1040700)
			cust = 0xf800;
		ILF(0x76f, u32) = cust | res_mode | (v & 0xffff00ff);
		cust_off = 0x1f;
	} else {
		ILF(0x76f, u32) = res_mode | (v & 0xffff38ff);
		cust_off = 7;
	}
	ilits->customer_type_off = cust_off;

	v = ILF(0x76f, u32);
	ipio_info("report_info_block : nReportByPixel = %d, nIsHostDownload = %d, nIsSPIICE = %d, nIsSPISLAVE = %d, nIsI2C = %d\n",
		  v & 1, v >> 1 & 1, v >> 2 & 1, v >> 3 & 1, v >> 4 & 1);
	ipio_info("report_info_block : nReserved00 = %d, nReportResolutionMode = %d, nCustomerType = %d, nReserved02 = %x,  nReserved03 = %x\n",
		  v >> 5 & 7, v >> 8 & 7, v >> 11 & 0x1f, v >> 16 & 0xff, v >> 24);
	ipio_info("PenType = 0x%x, Customer Type OFF = 0x%x\n", ilits->pen_type, ilits->customer_type_off);
	ilits->cascade_mask = (ilits->cascade_mask & 0xf0) | 1;
	ipio_info("cascade_info_block : nDisable = %d, nNum = %d\n", 1, 0);
	ipio_info("New FW ver = 0x%x\n", tfd_3);
	ipio_info("star_addr = 0x%06X, end_addr = 0x%06X, Block Num = %d\n", 0, tfd_2, tfd_0);

	if (c->core_ver > 0x10406ff && !(ILF(0x76f, u32) >> 1 & 1)) {
		ipio_err("hex file interface no match error\n");
		return -0x79;
	}
	return 0;
}

/* ---- opening the firmware file ---- */
static int ilitek_tdd_fw_hex_open(u8 method, u8 *out)
{
	const struct firmware *fw = NULL;
	int ret, retry;
	bool failed = true;

	ipio_info("Open file method = %s, path = %s\n", method ? "FILP_OPEN" : "REQUEST_FIRMWARE",
		  method ? ilits->sd_fw_path : ilits->fw_name);

	if (method == 1) {
		ipio_err("GKI version not allow drivers to use filp_open\n");
	} else if (method == 0) {
		ret = request_firmware(&fw, ilits->fw_name, ilits->dev);
		if (ret < 0) {
			for (retry = 30; retry > 0; retry--) {
				ipio_err("Request firmware failed, try again\n");
				mdelay(200);
				ret = request_firmware(&fw, ilits->fw_name, ilits->dev);
				if (ret >= 0)
					break;
			}
			if (retry == 0) {
				ipio_err("Request firmware failed after retry\n");
				goto out;
			}
		}
		ipio_info("fsize = %d\n", (int)fw->size);
		if ((int)fw->size <= 0) {
			ipio_err("The size of file is invaild\n");
			release_firmware(fw);
			goto out;
		}
		ilits->hex_size = 0;
		ilits->hex_buf = vmalloc(fw->size);
		if (!ilits->hex_buf) {
			ipio_err("Failed to allocate tp_fw by vmalloc, try again\n");
			ilits->hex_buf = vmalloc(fw->size);
			if (!ilits->hex_buf) {
				ipio_err("Failed to allocate tp_fw after retry\n");
				release_firmware(fw);
				goto out;
			}
		}
		memcpy(ilits->hex_buf, fw->data, fw->size);
		ilits->hex_size = fw->size;
		release_firmware(fw);

		if (ilits->hex_buf && ilits->hex_size) {
			if (ilitek_tddi_fw_hex_convert(ilits->hex_buf, ilits->hex_size, out) >= 0)
				failed = false;
			else
				ipio_err("Convert hex file failed\n");
		} else {
			ipio_err("fw data/size is invaild\n");
		}
	} else {
		ipio_err("Unknown open file method, %d\n", method);
	}
out:
	if (ilits->hex_buf) {
		vfree(ilits->hex_buf);
		ilits->hex_buf = NULL;
	}
	return failed ? -1 : 0;
}

/* ---- IRAM programming ---- */
static int calc_hw_dma_crc(u32 start, u32 len, u32 *crc)
{
	u32 stat = 0;
	int retry;

	if (ilits->chip->no_bk_shift) {
		ipio_debug("operate dma reset in reg after tp reset\n");
		if (ili_ice_mode_write(0x40040, 0x800000, 4) < 0)
			ipio_err("Failed to open DMA reset\n");
		if (ili_ice_mode_write(0x40040, 0, 4) < 0)
			ipio_err("Failed to close DMA reset\n");
	}

	if (ili_ice_mode_write(0x72104, start, 4) < 0)
		ipio_err("Write dma1 src1 address failed\n");
	if (ili_ice_mode_write(0x72108, 0x80000001, 4) < 0)
		ipio_err("Write dma1 src1 format failed\n");
	if (ili_ice_mode_write(0x72114, 0x2725c, 4) < 0)
		ipio_err("Write dma1 src1 format failed\n");
	if (ili_ice_mode_write(0x72118, 0x80000000, 4) < 0)
		ipio_err("Write dma1 dest format failed\n");
	if (ili_ice_mode_write(0x7211c, len, 4) < 0)
		ipio_err("Write block size (%d) failed\n", len);
	if (ili_ice_mode_write(0x41016, 0, 1) < 0)
		ipio_info("Write crc of failed\n");
	if (ili_ice_mode_write(0x41017, 3, 1) < 0)
		ipio_err("Write dma 1 crc failed\n");
	if (ili_ice_mode_write(0x41016, 1, 1) < 0)
		ipio_err("Write crc on failed\n");
	if (ili_ice_mode_write(0x72100, 0x2000000, 4) < 0)
		ipio_err("Write dma1 stop failed\n");
	if (ili_ice_mode_write(0x48006, 2, 1) < 0)
		ipio_err("Write clr int failed\n");
	if (ili_ice_mode_write(0x72100, 0x1000000, 4) < 0)
		ipio_err("Write dma1 start failed\n");

	for (retry = 51; retry > 1; retry--) {
		ili_ice_mode_read(0x48006, &stat, 1);
		ipio_debug("busy = %x\n", stat);
		if (stat & BIT(1)) {
			ili_ice_mode_read(0x4101c, crc, 4);
			return 0;
		}
		mdelay(25);
	}
	ipio_err("BIT0 is busy\n");
	*crc = 0xffffffff;
	return -1;
}

/* write one hex block into IRAM through ICE in 2 KiB packets */
static int ilitek_tddi_fw_iram_program(struct ilitek_block_info *b)
{
	u32 addr = b->mem_start, end = b->mem_start + b->len;
	u32 src = b->start;
	u32 done = 0, split = 0x800;
	bool fixed = false;
	int ret;

	while (addr < end) {
		u32 n, sent;
		bool short_last, odd;
		u8 *buf = ilits->update_buf;

		buf[0] = 0x82;
		buf[1] = 0x25;
		buf[2] = addr;
		buf[3] = addr >> 8;
		buf[4] = addr >> 16;
		n = (addr + split <= end) ? split : end - addr;
		memcpy(buf + 5, pfw + src + done, n);

		odd = end < addr + split && ((end - addr) & 3);
		short_last = fixed || odd;
		split = n;
		if (short_last) {
			u32 pad = 4 - (n & 3), k;

			ipio_info("org split_len = 0x%X\n", n);
			for (k = 1; k <= 4; k++)
				ipio_info("idev->update_buf[5 + 0x%X] = 0x%X\n", n - 4 + k - 1, buf[n + k]);
			for (k = 0; k < pad; k++) {
				buf[n + 5 + k] = 0xff;
				ipio_info("idev->update_buf[5 + 0x%X] = 0x%X\n", n + k, buf[n + 5 + k]);
			}
			ipio_info("split_len %% 4 = %d\n", n & 3);
			split = n + pad;
			ipio_info("fix split_len = 0x%X\n", split);
		}

		ret = ((ili_sw_t)ilits->spi_write_then_read)(ilits->spi, buf, split + 5, NULL, 0);
		if (ret != 0) {
			ipio_err("Failed to write data via SPI in host download (%x)\n", split + 5);
			return -1;
		}
		addr += split;
		sent = b->len ? done * 100 / b->len : 0;
		done += split;
		ilits->fw_upgrade_status = sent;
		fixed |= odd;
		sent = split;
	}
	return 0;
}

static int ilitek_tddi_fw_iram_upgrade(void)
{
	struct ilitek_dma_cfg { u32 a, b, c, d, e; } dma = { 0 };
	int ret = 0, i, crc_adj;
	u32 blk_type;
	bool readback;

	if (!ilits->iram_ice_open) {
		if (ilits->tp_mode != 0xf) {
			if (!(ilits->cascade_mask & 0xe))
				ili_reset_ctrl(ilits->reset_mode);
		}
		((int (*)(bool, bool, int))ilits->ctrl_hook)(true, false, 2);
		ilits->iram_ice_open = 0;
	}

	if (ilits->tp_mode == 1) {
		blk_type = BLK_MP;
		readback = false;
		crc_adj = 4;
	} else if (ilits->tp_mode == 0xf) {
		blk_type = BLK_GESTURE;
		((int (*)(bool, bool, int))ilits->ctrl_hook)(true, false, 2);
		/*
		 * stock: [sp+0x1c]=1 for gesture and the iram read-back block is skipped
		 * (tbz w8,#0 at 0x25218); the gesture hex carries no CRC word after the code,
		 * reading mem_start+len returns unrelated IRAM bytes.
		 */
		readback = false;
		crc_adj = 0;
	} else {
		blk_type = BLK_AP;
		readback = false;
		crc_adj = 4;
	}

	ili_get_dma1_config((void *)&dma);

	for (i = 0; i < ILI_FBI_NUM; i++) {
		struct ilitek_block_info *b = &fbi[i];
		u32 sw_crc = 0xffffffff, hw_crc = 0, iram_crc = 0, calc_len;
		bool bad = false;

		if (b->type != blk_type || b->len == 0)
			continue;

		ipio_debug("Download %s code from hex 0x%x to IRAM 0x%x, len = 0x%x\n",
			   b->name, b->start, b->mem_start, b->len);

		if (ilitek_tddi_fw_iram_program(b) < 0) {
			ipio_err("IRAM program failed\n");
			ret = -EFAULT;
			goto retry_out;
		}

		calc_len = b->len - crc_adj;
		if (b->start < b->start + calc_len)
			sw_crc = ili_crc32_msb(pfw + b->start, calc_len);

		calc_hw_dma_crc(b->mem_start, calc_len, &hw_crc);

		if (readback) {
			u8 raw[4];

			ilitek_tddi_fw_iram_read(raw, (b->mem_start - crc_adj) + b->len, 4);
			iram_crc = swab32(le32_at(raw));
			bad = iram_crc != hw_crc;
		}

		ipio_info("%s CRC is %s hex(%x) : dma(%x) : iram(%x), calculation len is 0x%x\n", b->name,
			  (sw_crc == hw_crc && !bad) ? "Correct !" : "Invalid !", sw_crc, hw_crc, iram_crc, calc_len);

		if (!(ilits->cascade_mask & 0xe)) {
			if (sw_crc != hw_crc || bad) {
				ipio_err("CRC Error! print iram data with first 16 bytes\n");
				ili_fw_dump_iram_data(0, 0xf, false, false);
				ret = -0x75;
				goto retry_out;
			}
		} else {
			u32 slave = 0;
			bool sbad;

			ipio_info("ili_mspi_read_slave_register\n");
			ili_mspi_read_slave_register(0x4101c, &slave, 4);
			if (ili_ice_mode_write(0x62084, 0, 1) < 0) {
				ipio_err("Failed to write addr: 0x%X\n", 0x62084);
				ipio_err("Failed to write MSPI_REG in ice mode\n");
			}
			sbad = slave != hw_crc;
			ipio_info("Slave %s CRC is %s hex(%x) : dma(%x) : iram(%x)\n", b->name,
				  (!bad && !sbad) ? "Correct !" : "Invalid !", slave, hw_crc, iram_crc);
			if (bad || sw_crc != hw_crc || sbad) {
				ipio_err("CRC Error! print iram data with first 16 bytes\n");
				ili_fw_dump_iram_data(0, 0xf, false, false);
				ret = -0x75;
				goto retry_out;
			}
		}
	}

	ipio_info("recovery DMA 1 parameters\n");
	ili_set_dma1_config((void *)&dma);

	if (ilits->tp_mode == 0xf) {
		ret = 0;
		if (ili_ice_mode_ctrl(false, false) < 0) {
			ipio_err("Disable ice mode failed after code reset\n");
			ret = -0x74;
		}
		return ret;
	}

	if (ili_reset_ctrl(1) < 0) {
		ipio_err("TP Whole reset without flash failed during iram programming\n");
		return -0x76;
	}
	ret = 0;
	if (ili_ice_mode_ctrl(false, false) < 0) {
		ipio_err("Disable ice mode failed after code reset\n");
		ret = -0x74;
	}
	return ret;

retry_out:
	return ret;
}

/* ---- public ---- */
int ili_fw_dump_iram_data(u32 start, u32 end, bool save, bool mcu)
{
	bool dbg = debug_en;
	int ice = ilits->ice_stat;
	int len, ret = 0, i;

	if (!ice && ili_ice_mode_ctrl(true, mcu) < 0) {
		ipio_err("Enable ice mode failed\n");
		return -1;
	}

	len = end - start + 1;
	if (len > ILI_FW_BUF_SIZE) {
		ipio_err("len is larger than buffer, abort\n");
		ret = -EINVAL;
	} else {
		for (i = 0; i < ILI_FW_BUF_SIZE; i++)
			ilits->update_buf[i] = 0xff;
		ret = ilitek_tddi_fw_iram_read(ilits->update_buf, start, len);
		if (ret < 0) {
			ipio_err("Read IRAM data failed\n");
		} else if (!save) {
			debug_en = true;
			ili_dump_data(ilits->update_buf, 8, len, 0, "IRAM");
			debug_en = dbg;
		} else {
			ipio_err("GKI version not allow drivers to use filp_open, dump IRAM data\n");
			debug_en = true;
			ili_dump_data(ilits->update_buf, 8, len, 0, "IRAM");
			ret = -ENOMEM;
			debug_en = dbg;
		}
	}

	if (!ice && ili_ice_mode_ctrl(false, mcu) < 0)
		ipio_err("Enable ice mode failed after code reset\n");
	ipio_info("Dump IRAM %s\n", ret >= 0 ? "SUCCESS" : "FAIL");
	return ret;
}

int ilitek_tddi_fw_iram_read(u8 *buf, u32 start, int len)
{
	int chunks, i, ret;
	int remain = len;

	if (!buf) {
		ipio_err("buf is null\n");
		return -ENOMEM;
	}

	chunks = len / 0xc00 + (len % 0xc00 ? 1 : 0);
	for (i = 0; i < chunks; i++) {
		u8 cmd[4];
		u32 addr = start + i * 0xc00;
		int n = remain > 0xc00 ? 0xc00 : remain;

		ilits->fw_upgrade_status = len ? (i * 0xc00 * 100) / len : 0;
		ipio_info("Reading iram data .... %d%c", ilits->fw_upgrade_status, '%');

		cmd[0] = 0x25;
		cmd[1] = addr;
		cmd[2] = addr >> 8;
		cmd[3] = addr >> 16;
		ret = ili_wr(cmd, 4, NULL, 0, false);
		if (ret < 0) {
			ipio_err("Failed to write iram data\n");
			return -EIO;
		}
		ret = ili_wr(NULL, 0, buf + i * 0xc00, n, false);
		if (ret < 0) {
			ipio_err("Failed to Read iram data\n");
			return -EIO;
		}
		remain -= n;
	}
	return 0;
}

void ili_fw_read_flash_info(void) { }
void ilitek_tddi_flash_protect(void) { }
void ili_flash_clear_dma(void) { }
void ili_flash_dma_write(void) { }
int ili_fw_dump_flash_data(void) { return 0; }

/*
 * method: 0 = request_firmware(), 1 = filp_open() (not allowed on GKI)
 * Loads the image (hex, otherwise the built-in ILI array), derives the memory map and
 * downloads the AP / MP / gesture blocks to IRAM.
 */
int ili_fw_upgrade(int method)
{
	int ret = 0, retry;

	if (!ilits->input_registered || ilits->no_fw_reload || IS_ERR_OR_NULL(pfw)) {
		ilits->ges_by_driver = 0;
		ili_fw_upgrade_get_firmware = false;

		if (!IS_ERR_OR_NULL(pfw)) {
			vfree(pfw);
			pfw = NULL;
		}
		pfw = vmalloc(ILI_FW_BUF_SIZE);
		if (IS_ERR_OR_NULL(pfw)) {
			ipio_err("Failed to allocate pfw memory, %ld\n", (long)pfw);
			if (!pfw)
				return -ENOMEM;
			vfree(pfw);
			pfw = NULL;
			return -ENOMEM;
		}
		memset(pfw, 0xff, ILI_FW_BUF_SIZE);

		if (ilitek_tdd_fw_hex_open(method, pfw) < 0) {
			ipio_err("Open hex file fail, try upgrade from ILI file\n");
			if (ilits->ignore_ili_file) {
				ipio_err("Ignore update from ILI file\n");
				vfree(pfw);
				pfw = NULL;
				return -0x73;
			}
			if (IS_ERR_OR_NULL(ilits->fw_def) || ilitek_tddi_fw_ili_convert(pfw) < 0) {
				ipio_err("Convert ILI file error\n");
				return -0x73;
			}
		}

		ret = ilitek_tddi_fw_update_block_info(pfw);
		if (ret < 0)
			return ret;
		ili_fw_upgrade_get_firmware = true;
	}

	if (!ili_fw_upgrade_get_firmware) {
		ipio_err("Convert ILI file error\n");
		return -0x73;
	}

	if (!ilits->eng_flow) {
		for (retry = 3; retry > 0; retry--) {
			ret = ilitek_tddi_fw_iram_upgrade();
			if (ret == 0)
				goto done;
			ipio_err("Upgrade failed, do retry!\n");
		}
		ipio_err("Failed to upgrade fw %d times, erasing iram\n", 0);
		if (!(ilits->cascade_mask & 0xe))
			ili_reset_ctrl(ilits->reset_mode);
		ilits->xch_num = 0;
		return ret;
	}

	ipio_err("eng_flow do reset!\n");
	if (!(ilits->cascade_mask & 0xe))
		ili_reset_ctrl(ilits->reset_mode);
	msleep(50);
	ret = 0;

done:
	if (!ilits->info_from_hex)
		ili_irq_enable();
	ili_ic_get_core_ver();
	ili_ic_get_protocl_ver();
	ili_ic_get_fw_ver();
	ili_ic_get_tp_info();
	ili_ic_get_panel_info();
	ili_ic_func_ctrl_reset();
	return ret;
}
