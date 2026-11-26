// SPDX-License-Identifier: GPL-2.0
/*
 * ili_spi.c -- SPI transport, ICE mode access and MSPI (cascade) helpers
 * ilitek_common.ko (ILITEK TDDI v3.0.9.2.230412, Transsion), source: ilitek_v3.c
 */
#include "ilitek_v3.h"

#define ILI_SPI_MAX_XFER	0x1000
#define ILI_SPI_MAX_SEGS	4

/*
 * spi_write_then_read implementation bound to ilits->spi_write_then_read.
 * Uses the DMA-safe buffers ilits->spi_tx / spi_rx (0x1800 bytes each) and splits
 * the transfer in 4 KiB spi_transfers.  Non-ICE reads come back with 2 dummy bytes and
 * the ACK byte (0xA3) in front of the payload.
 */
int ili_spi_write_then_read_split(struct spi_device *spi, u8 *txbuf, u32 wlen, u8 *rxbuf, u32 rlen)
{
	struct spi_transfer xfer[ILI_SPI_MAX_SEGS];
	struct spi_message msg;
	u32 segs, i, remain, off;
	u32 dummy;
	int ret;

	memset(xfer, 0, sizeof(xfer));
	spi_message_init(&msg);

	if (rlen > 0x1800) {
		ipio_err("Rx length is greater than spi local buf, abort\n");
		return -ENOMEM;
	}

	memset(ilits->spi_tx, 0, 0x1800);
	memset(ilits->spi_rx, 0, 0x1800);

	if (wlen == 0 || rlen == 0) {
		/* write only */
		segs = wlen >> 12;
		if (wlen & 0xfff)
			segs++;
		if (segs >= 5) {
			ipio_err("xferloop = %d > %d\n", segs, ILI_SPI_MAX_SEGS);
			return -EINVAL;
		}
		memcpy(ilits->spi_tx, txbuf, wlen);
		remain = wlen;
		for (i = 0; i < segs; i++) {
			xfer[i].len = remain > ILI_SPI_MAX_XFER ? ILI_SPI_MAX_XFER : remain;
			xfer[i].tx_buf = ilits->spi_tx + i * ILI_SPI_MAX_XFER;
			spi_message_add_tail(&xfer[i], &msg);
			remain -= xfer[i].len;
		}
		return spi_sync(spi, &msg);
	}

	/* write + read */
	if (wlen > ILI_SPI_MAX_XFER) {
		ipio_err("Tx length must be lower than dma length (%d).\n", ILI_SPI_MAX_XFER);
		return -EINVAL;
	}

	dummy = ilits->ice_stat == 0 ? 2 : 0;
	memcpy(ilits->spi_tx, txbuf, wlen);

	remain = rlen + wlen + dummy;
	segs = remain >> 12;
	if (remain & 0xfff)
		segs++;
	for (i = 0, off = 0; i < segs && i < ILI_SPI_MAX_SEGS; i++, off += ILI_SPI_MAX_XFER) {
		xfer[i].len = remain > ILI_SPI_MAX_XFER ? ILI_SPI_MAX_XFER : remain;
		xfer[i].tx_buf = ilits->spi_tx;
		xfer[i].rx_buf = ilits->spi_rx + off;
		spi_message_add_tail(&xfer[i], &msg);
		remain -= xfer[i].len;
	}

	ret = spi_sync(spi, &msg);
	if (ret) {
		ipio_err("spi read fail, status = %d\n", ret);
		return ret;
	}

	if (ilits->spi_rx[1] != 0xa3 && ilits->ice_stat == 0) {
		ipio_err("Do spi recovery: rxbuf[1] = 0x%x, ice = %d\n", ilits->spi_rx[1], ilits->ice_stat);
		return -2;
	}

	memcpy(rxbuf, ilits->spi_rx + dummy + 1, rlen);
	return 0;
}

int ili_spi_pll_clk_wakeup(void)
{
	u8 wdata[12] = { 0x82, 0x09, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3, 0xa3 };
	int ret;

	ipio_info("Write dummy to wake up spi pll clk\n");
	ret = ((ili_sw_t)ilits->spi_write_then_read)(ilits->spi, wdata, sizeof(wdata), NULL, 0);
	if (ret < 0) {
		ipio_info("spi slave write error\n");
		return ret;
	}
	usleep_range(1000, 1150);
	return 0;
}

/* MP test with FW older than 1.4.3.0 needs two prefix commands before the 0x83 read */
static int ili_spi_mp_pre_cmd(u8 cmd)
{
	u8 w[5];
	int ret;

	if (!(cmd == 0xf1 && atomic_read(&ilits->mp_stat) && ilits->chip->core_ver < 0x1040300))
		return 0;

	ipio_debug("mp test with pre commands\n");
	w[0] = 0x82; w[1] = 0x02; w[2] = 0xf6; w[3] = 0xf2;
	ret = ((ili_sw_t)ilits->spi_write_then_read)(ilits->spi, w, 5, NULL, 0);
	if (ret < 0)
		goto err;
	w[0] = 0x82; w[1] = 0x01; w[2] = 0xf2;
	ret = ((ili_sw_t)ilits->spi_write_then_read)(ilits->spi, w, 4, NULL, 0);
	if (ret < 0)
		goto err;
	return 0;
err:
	ipio_err("Failed to write pre commands\n");
	return ret;
}

/*
 * ilits->wrapper: write wdata (wlen) and/or read rlen bytes into rdata.
 * Non-ICE write framing: 0x82, len_hi, len_lo, payload;   ICE write: 0x82, payload.
 * Read: 0x83.  During MP test a 0xf1 command gets a trailing 2's complement checksum.
 */
int ili_spi_wrapper(u8 *wdata, u32 wlen, u8 *rdata, u32 rlen, bool spi_irq, bool unused)
{
	u8 txbuf[128];
	u32 off = 0, total = 0;
	int ice = ilits->ice_stat;
	int ret = 0;

	memset(txbuf, 0, sizeof(txbuf));

	if (wlen) {
		if (!wdata) {
			ipio_err("txbuf is null\n");
			return -ENOMEM;
		}
		if (wlen + 4 > 0x80) {
			ipio_err("WARNING! wlen(%d) > wdata(%d), using wdata length to transfer\n", wlen, 0x80);
			wlen = 0x7c;
		}
	} else if (!rdata && rlen) {
		ipio_err("rxbuf is null\n");
		return -ENOMEM;
	}

	ilits->int_check = ilits->int_pulse ? (void *)ili_ic_check_int_pulse : (void *)ili_ic_check_int_level;

	if (spi_irq)
		atomic_set(&ilits->cmd_int_check, 1);

	if (rlen == 0 || wlen != 0) {
		atomic_set(&ilits->ignore_report, 1);

		if (ilits->ice_wake_flag && ilits->suspended_by_ddi) {
			ret = ili_spi_pll_clk_wakeup();
			if (ret < 0) {
				ipio_err("Wakeup pll clk error\n");
				ret = -1;
				goto out;
			}
		}

		txbuf[0] = 0x82;
		if (ice == 0) {
			txbuf[1] = wlen >> 8;
			txbuf[2] = wlen & 0xff;
			off = 3;
		} else {
			off = 1;
		}
		memcpy(txbuf + off, wdata, wlen);
		total = off + wlen;

		if (atomic_read(&ilits->mp_stat) && txbuf[off] == 0xf1) {
			u8 sum = 0;
			u32 k;

			if (total >= 0x80)
				BUG();
			for (k = 0; k < wlen; k++)
				sum += wdata[k];
			txbuf[total] = -sum;
			total++;
			txbuf[1] = (total - off) >> 8;
			txbuf[2] = (total - off) & 0xff;
			ili_dump_data(txbuf, 8, total, 0, "mp cdc cmd with checksum");
		}

		ret = ((ili_sw_t)ilits->spi_write_then_read)(ilits->spi, txbuf, total, wdata, 0);
		if (ice == 0) {
			ipio_debug("send cmd delay 1ms\n");
			usleep_range(1000, 1150);
		}
		if (ret < 0) {
			ipio_err("spi-wrapper write error\n");
			goto out;
		}
		if (rlen == 0)
			goto out;
	}

	/* read phase */
	if (ice == 0 && spi_irq) {
		int (*chk)(bool) = (void *)ilits->int_check;

		if (chk(false) < 0) {
			ipio_err("ERROR! Check INT timeout\n");
			ret = -ETIME;
			goto out;
		}
	}

	if (ili_spi_mp_pre_cmd(txbuf[3]) < 0)
		ipio_err("spi-wrapper mp pre cmd error\n");

	txbuf[0] = 0x83;
	ret = ((ili_sw_t)ilits->spi_write_then_read)(ilits->spi, txbuf, 1, rdata, rlen);
	if (ret < 0)
		ipio_err("spi-wrapper read error\n");

out:
	atomic_set(&ilits->ignore_report, 0);
	if (spi_irq)
		atomic_set(&ilits->cmd_int_check, 0);
	return ret;
}

/* ---- ICE mode register access ---- */
int ili_ice_mode_write(u32 addr, u32 data, u32 len)
{
	u8 buf[4 + 4 * 15 + 4];
	u32 i;
	int ret;

	if (ilits->ice_stat == 0) {
		ipio_err("ice mode not enabled\n");
		return -1;
	}

	buf[0] = 0x25;
	buf[1] = addr & 0xff;
	buf[2] = (addr >> 8) & 0xff;
	buf[3] = (addr >> 16) & 0xff;
	for (i = 0; i < len; i++)
		buf[4 + i] = (data >> (8 * i)) & 0xff;

	ret = ili_wr(buf, len + 4, NULL, 0, false);
	if (ret < 0)
		ipio_err("Failed to write data in ice mode, ret = %d\n", ret);
	return ret;
}

int ili_ice_mode_read(u32 addr, u32 *data, u32 len)
{
	u8 buf[8] = { 0 };
	int ret;
	u32 v;

	if (len > 4) {
		ipio_err("ice mode read lenght = %d, must less than or equal to 4 bytes\n", len);
		len = 4;
	}
	if (ilits->ice_stat == 0) {
		ipio_err("ice mode not enabled\n");
		return -1;
	}

	buf[0] = 0x25;
	buf[1] = addr & 0xff;
	buf[2] = (addr >> 8) & 0xff;
	buf[3] = (addr >> 16) & 0xff;

	ret = ili_wr(buf, 4, NULL, 0, false);
	if (ret >= 0)
		ret = ili_wr(NULL, 0, buf + 4, len, false);
	if (ret < 0) {
		ipio_err("Failed to read data in ice mode, ret = %d\n", ret);
		return ret;
	}

	switch (len) {
	case 1: v = buf[4]; break;
	case 2: v = buf[4] | buf[5] << 8; break;
	case 3: v = buf[4] | buf[5] << 8 | buf[6] << 16; break;
	default: v = get_unaligned_le32(buf + 4);
	}
	*data = v;
	return ret;
}

int ili_ice_mode_write_by_mode(u32 addr, u32 data, u32 len)
{
	if (ili_ice_mode_write(addr, data, len) < 0) {
		ipio_err("Failed to write addr: 0x%X\n", addr);
		return -1;
	}
	return 1;
}

int ili_ice_mode_bit_mask_write(u32 addr, u32 mask, u32 value)
{
	u32 data = 0;
	int ret;

	ret = ili_ice_mode_read(addr, &data, 4);
	if (ret < 0) {
		ipio_err("Read data error\n");
		return -1;
	}

	data = (data & ~mask) | (value & mask);
	ipio_debug("mask value data = %x\n", data);

	ret = ili_ice_mode_write(addr, data, 4);
	if (ret < 0)
		ipio_err("Failed to re-write data in ICE mode, ret = %d\n", ret);
	return ret;
}

void ili_cascade_sync_ctrl(bool start)
{
	u8 cmd[2];
	u8 save;
	int ret;

	if (ilits->cascade_slave) {
		ipio_info("skip cascade sync, sync_mode = %d\n", start);
		return;
	}

	save = ILF(0x756, u8);
	ILF(0x756, u8) = 0;

	cmd[0] = 0x10;
	if (!start) {
		cmd[1] = 0x10;
		ret = ili_wr(cmd, 2, NULL, 0, false);
		if (ret < 0) {
			ipio_err("Failed to stop Sync Cascade\n");
		} else {
			atomic_set(&ilits->cascade_sync, 1);
			ipio_debug("Stop Sync Cascade, Set atomic sync stat = %d\n", atomic_read(&ilits->cascade_sync));
		}
		usleep_range(1000, 1150);
	} else {
		cmd[1] = 0x11;
		cmd[0] = 0x10; cmd[1] = 0x11;
		ret = ili_wr(cmd, 2, NULL, 0, false);
		if (ret < 0) {
			ipio_err("Failed to start Sync Cascade\n");
		} else {
			atomic_set(&ilits->cascade_sync, 0);
			ipio_debug("Start Sync Cascade, Set atomic sync stat = %d\n", atomic_read(&ilits->cascade_sync));
		}
	}
	ILF(0x756, u8) = save;
}

int ili_ice_mode_ctrl(bool enable, bool mcu)
{
	u32 exit_cmd = 0x1810621b;
	u32 enter_cmd = 0x18106225;
	int ret = 0;

	if (!enable) {
		if (ilits->ice_stat == 0) {
			ipio_info("ice mode already disabled\n");
			return 0;
		}
		ret = ili_wr((u8 *)&exit_cmd, 4, NULL, 0, false);
		if (ret < 0) {
			ipio_err("Exit to ICE Mode failed !!\n");
			ilits->ice_stat = 1;
		} else {
			ilits->ice_stat = 0;
			ilits->ice_wake_flag = 1;
			atomic_set(&ilits->ignore_report, 0);
		}
	} else {
		if (ilits->ice_stat != 0) {
			ipio_info("ice mode already enabled\n");
			return 0;
		}
		if (mcu)
			enter_cmd = 0x1810621f;
		ilits->ice_stat = 1;
		ret = ili_wr((u8 *)&enter_cmd, 4, NULL, 0, false);
		if (ret < 0) {
			ipio_err("write ice mode cmd error\n");
			ilits->ice_stat = 0;
		}
		ret = 0;
		ilits->ice_wake_flag = 0;
	}
	ipio_info("%s ICE mode, mcu on = %d\n", enable ? "Enable" : "Disable", mcu);
	return ret;
}

int ili_set_bypass_mode(bool mcu)
{
	if (ilits->ice_stat) {
		ipio_info("ice mode already enabled\n");
		return 0;
	}
	if (ili_ice_mode_ctrl(true, mcu) < 0)
		ipio_err("Failed to write ice mode\n");
	if (ili_ice_mode_write(0x62084, 0, 1) < 0) {
		ipio_err("Failed to write addr: 0x%X\n", 0x62084);
		ipio_err("Failed to write MSPI_REG in ice mode\n");
	}
	ili_ice_mode_write(0x6202c, 2, 1);
	ilits->ice_stat = 0;
	if (ili_ice_mode_ctrl(true, mcu) < 0)
		ipio_err("Failed to write ice mode\n");
	ipio_info("Set ByPass Mode\n");
	return 0;
}

int ili_ice_mode_ctrl_by_mode_spi(bool enable, bool mcu, int mode)
{
	int ret;

	if (ilits->cascade_mask & 0xe) {
		if (mode == 2 && enable) {
			ili_set_bypass_mode(mcu);
			return 0;
		}
		ret = ili_ice_mode_ctrl(enable, mcu);
		if (ret < 0)
			ipio_err("Failed to write ice mode\n");
		return ret;
	}
	ret = ili_ice_mode_ctrl(enable, mcu);
	if (ret < 0)
		ipio_err("Failed to write ice mode\n");
	return ret;
}

int ili_ice_mode_ctrl_by_mode_i2c(bool enable, bool mcu)
{
	int ret = ili_ice_mode_ctrl(enable, mcu);

	if (ret < 0)
		ipio_err("Failed to write ice mode\n");
	return (ilits->cascade_mask & 0xe) ? 0 : ret;
}

int ili_ice_mode_ctrl_by_mode(bool enable, bool mcu)
{
	if (ili_ice_mode_ctrl(enable, mcu) < 0)
		ipio_err("Failed to write ice mode\n");
	return 0;
}

int ili_ice_mode_read_by_mode(u32 addr, u32 *data)
{
	if (ili_ice_mode_read(addr, data, 4) < 0) {
		ipio_err("Failed to write addr: 0x%x\n", addr);
		return -1;
	}
	ipio_debug("[READ]:addr = 0x%06x, read = 0x%08x\n", addr, *data);
	return 1;
}

/* ---- MSPI (cascade master -> slave) ---- */
void ili_mspi_init(void)
{
	if (ili_ice_mode_write(0x62084, 1, 1) < 0)
		ipio_err("Write MSPI_REG failed\n");
	if (ili_ice_mode_write(0x62070, 0x101, 2) < 0)
		ipio_err("Write MSPI_TRIG_BY_DMA_ADDR failed\n");
	if (ili_ice_mode_write(0x62086, 2, 1) < 0)
		ipio_err("Write MSPI_CLOCK_ADDR failed\n");
	if (ili_ice_mode_write(0x62087, 1, 1) < 0)
		ipio_err("Write MSPI_CS_ADDR failed\n");
}

void ili_dma_write_setting(void)
{
	if (ili_ice_mode_write(0x72103, 2, 1) < 0)
		ipio_err("Write DMA_ONE_CLEAR_ADDR failed\n");
	if (ili_ice_mode_write(0x72104, 0x308d0, 3) < 0)
		ipio_err("Write SRC_ONE_ADDR failed\n");
	if (ili_ice_mode_write(0x72108, 0x82000004, 4) < 0)
		ipio_err("Write SRC_ONE_SET_ADDR failed\n");
	if (ili_ice_mode_write(0x72113, 0, 1) < 0)
		ipio_err("Write SRC_TWO_EN_ADDR failed\n");
	if (ili_ice_mode_write(0x72114, 0x6205c, 3) < 0)
		ipio_err("Write DEST_ADDR failed\n");
	if (ili_ice_mode_write(0x72118, 0x82000000, 4) < 0)
		ipio_err("Write DEST_SET_ADDR failed\n");
	if (ili_ice_mode_write(0x72102, 0xd, 1) < 0)
		ipio_err("Write TRIG_SEL_MSPI_ADDR failed\n");
	if (ili_ice_mode_write(0x72318, 0, 1) < 0)
		ipio_err("Write DMA_ONE_GROUP_ADDR failed\n");
}

void ili_trigger_mspi(void)
{
	u32 busy = 0;
	int cnt = 50;

	if (ili_ice_mode_write(0x62087, 0, 1) < 0)
		ipio_err("Write MSPI_CS_ADDR failed\n");
	if (ili_ice_mode_write(0x62084, 0xf, 1) < 0)
		ipio_err("Write MSPI_REG failed\n");
	if (ili_ice_mode_write(0x62085, 1, 1) < 0)
		ipio_err("Write WRITE_BUF_ADDR failed\n");

	do {
		if (ili_ice_mode_read(0x48028, &busy, 1) < 0)
			ipio_err("Read MSPI_DONE_FLAG_ADDR failed\n");
		if (busy & 1)
			break;
		ipio_err("MSPI Busy : 0x%X\n", busy);
		usleep_range(1000, 1150);
	} while (--cnt);

	if (ili_ice_mode_write(0x48028, 1, 1) < 0)
		ipio_err("Read MSPI_DONE_FLAG_ADDR failed\n");
	if (ili_ice_mode_write(0x62087, 1, 1) < 0)
		ipio_err("Write MSPI_CS_ADDR failed\n");
}

void ili_mspi_set_slave_to_qual_mode(void)
{
	u32 en = 0, v = 0;

	ili_mspi_init();
	if (ili_ice_mode_read(0x480c4, &en, 1) < 0)
		ipio_err("Read MSPI_INIT_EN_ADDR failed\n");
	if (ili_ice_mode_write(0x480c4, en & 0xfe, 1) < 0)
		ipio_err("Write MSPI_INIT_EN_ADDR failed\n");

	ili_dma_write_setting();

	if (ili_ice_mode_read(0x7211c, &v, 4) < 0)
		ipio_err("Read TRANSFER_CNT_ADDR failed\n");
	if (ili_ice_mode_write(0x7211c, (v & 0xfffc0000) | 0x18, 4) < 0)
		ipio_err("Write TRANSFER_CNT_ADDR failed\n");
	if (ili_ice_mode_read(0x62080, &v, 2) < 0)
		ipio_err("Read WRITE_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_write(0x62080, (v & 0xf800) | 0x18, 2) < 0)
		ipio_err("Write WRITE_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_read(0x62082, &v, 2) < 0)
		ipio_err("Read READ_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_write(0x62082, v & 0xf800, 2) < 0)
		ipio_err("Write READ_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_write(0x6205c, 0x40000040, 4) < 0)
		ipio_err("Write WRITE_BUF_ADDR failed\n");
	if (ili_ice_mode_write(0x308d0, 0x4044000, 4) < 0)
		ipio_err("Write failed\n");
	if (ili_ice_mode_write(0x308d4, 0x4000, 4) < 0)
		ipio_err("Write failed\n");
	if (ili_ice_mode_write(0x308d8, 0x4000, 4) < 0)
		ipio_err("Write failed\n");
	if (ili_ice_mode_write(0x308dc, 0x40040000, 4) < 0)
		ipio_err("Write failed\n");
	if (ili_ice_mode_write(0x308e0, 0x40000000, 4) < 0)
		ipio_err("Write failed\n");

	ili_trigger_mspi();

	if (ili_ice_mode_write(0x480c4, en, 1) < 0)
		ipio_err("Write MSPI_INIT_EN_ADDR failed\n");
	ipio_info("Backup MSPI Init EN : 0x%X\n", en);
}

int ili_mspi_write_slave_register(u32 addr, u32 data, int len)
{
	u32 en = 0, v = 0, cmd;
	int ret = 0;

	ili_mspi_init();
	if (ili_ice_mode_read(0x480c4, &en, 1) < 0)
		ipio_err("Read MSPI_INIT_EN_ADDR failed\n");
	if (ili_ice_mode_write(0x480c4, en & 0xfe, 1) < 0)
		ipio_err("Write MSPI_INIT_EN_ADDR failed\n");

	ili_dma_write_setting();

	if (ili_ice_mode_read(0x7211c, &v, 4) < 0)
		ipio_err("Read TRANSFER_CNT_ADDR failed\n");
	v = ((v & 0xfffc0000) | 5) + len;
	if (ili_ice_mode_write(0x7211c, v, 4) < 0)
		ipio_err("Write TRANSFER_CNT_ADDR failed\n");
	if (ili_ice_mode_read(0x62080, &v, 2) < 0)
		ipio_err("Read WRITE_BUF_SIZE_ADDR failed\n");
	v = ((v & 0xf800) | 5) + len;
	if (ili_ice_mode_write(0x62080, v, 2) < 0)
		ipio_err("Write WRITE_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_read(0x62082, &v, 2) < 0)
		ipio_err("Read READ_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_write(0x62082, v & 0xf800, 2) < 0)
		ipio_err("Write READ_BUF_SIZE_ADDR failed\n");

	cmd = (addr == 0x181062) ? 0x10621b82 : (addr << 16) | 0x2582;
	if (ili_ice_mode_write(0x6205c, cmd, 4) < 0)
		ipio_err("Write WRITE_BUF_ADDR failed\n");
	if (ili_ice_mode_write(0x308d0, ((addr >> 16) & 0xff) | (data << 8), 4) < 0)
		ret = -1;
	if (ili_ice_mode_write(0x308d4, data >> 24, 4) < 0)
		ret = -1;

	ili_trigger_mspi();

	if (ili_ice_mode_write(0x480c4, en, 1) < 0)
		ipio_err("Write MSPI_INIT_EN_ADDR failed\n");
	return ret;
}

void ili_mspi_read_slave_register(u32 addr, u32 *data, int len)
{
	u32 en = 0, v = 0;

	ili_mspi_write_slave_register(addr, 0, 0);

	if (ili_ice_mode_read(0x480c4, &en, 1) < 0)
		ipio_err("Read MSPI_INIT_EN_ADDR failed\n");
	if (ili_ice_mode_write(0x480c4, en & 0xfe, 1) < 0)
		ipio_err("Write MSPI_INIT_EN_ADDR failed\n");

	if (ili_ice_mode_write(0x72103, 2, 1) < 0)
		ipio_err("Write DMA_ONE_CLEAR_ADDR failed\n");
	if (ili_ice_mode_write(0x72104, 0x62060, 3) < 0)
		ipio_err("Write SRC_ONE_ADDR failed\n");
	if (ili_ice_mode_write(0x72108, 0x80000000, 4) < 0)
		ipio_err("Write SRC_ONE_SET_ADDR failed\n");
	if (ili_ice_mode_write(0x72113, 0, 1) < 0)
		ipio_err("Write SRC_TWO_EN_ADDR failed\n");
	if (ili_ice_mode_write(0x72114, 0x308d0, 3) < 0)
		ipio_err("Write DEST_ADDR failed\n");
	if (ili_ice_mode_write(0x72118, 0x80000001, 4) < 0)
		ipio_err("Write DEST_SET_ADDR failed\n");
	if (ili_ice_mode_write(0x72102, 0xe, 1) < 0)
		ipio_err("Write TRIG_SEL_MSPI_ADDR failed\n");
	if (ili_ice_mode_write(0x72318, 0, 1) < 0)
		ipio_err("Write DMA_ONE_GROUP_ADDR failed\n");
	if (ili_ice_mode_write(0x6205c, 0x83, 1) < 0)
		ipio_err("Write WRITE_BUF_ADDR failed\n");

	if (ili_ice_mode_read(0x7211c, &v, 4) < 0)
		ipio_err("Read TRANSFER_CNT_ADDR failed\n");
	if (ili_ice_mode_write(0x7211c, (v & 0xfffc0000) + len, 4) < 0)
		ipio_err("Write TRANSFER_CNT_ADDR failed\n");
	if (ili_ice_mode_read(0x62080, &v, 2) < 0)
		ipio_err("Read WRITE_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_write(0x62080, (v & 0xf800) | 1, 2) < 0)
		ipio_err("Write WRITE_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_read(0x62082, &v, 2) < 0)
		ipio_err("Read READ_BUF_SIZE_ADDR failed\n");
	if (ili_ice_mode_write(0x62082, (v & 0xf800) + len, 2) < 0)
		ipio_err("Write READ_BUF_SIZE_ADDR failed\n");

	ili_trigger_mspi();

	if (ili_ice_mode_write(0x480c4, en, 1) < 0)
		ipio_err("Write MSPI_INIT_EN_ADDR failed\n");
	if (ili_ice_mode_read(0x308d0, data, len) < 0)
		ipio_err("Read data from slave failed\n");
}

void ili_spi_ms_register_read(u32 addr, u32 *data, u32 len, bool slave)
{
	if (slave) {
		if (ili_ice_mode_write(0x62021, 0, 1) < 0)
			ipio_err("Write MSPI slave select failed\n");
		ilits->f_825 = 1;
	} else {
		if (ili_ice_mode_write(0x62021, 1, 1) < 0)
			ipio_err("Write MSPI master select failed\n");
		ilits->f_825 = 0;
	}
	ili_ice_mode_read(addr, data, len);
	ilits->f_825 = 0;
	ipio_debug("read %s addr = 0x%08x, read = 0x%08x\n", slave ? "SLAVE" : "MASTER", addr, *data);
}

void ili_spi_ice_mode_read(u32 addr, u32 *data, u32 len, bool slave)
{
	if (slave) {
		ipio_info("ili_mspi_read_slave_register\n");
		ili_mspi_read_slave_register(addr, data, len);
	} else {
		ili_ice_mode_read(addr, data, len);
	}
}
