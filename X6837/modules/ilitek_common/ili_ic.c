// SPDX-License-Identifier: GPL-2.0
/*
 * ili_ic.c -- IC level operations: function control table, reset, ICE helpers, chip/FW/panel info,
 * DDI register access, INT checking.
 * ilitek_common.ko (ILITEK TDDI v3.0.9.2.230412, Transsion)
 */
#include "ilitek_v3.h"

struct ilitek_ic_info chip = {
	.pid_addr = 0x4009c,
	.wdt_addr = 0x44008,
	.pc_counter_addr = 0x51010,
	.reset_addr = 0x40050,
	.otp_addr = 0x400a0,
	.ana_addr = 0x400a4,
};

/* protocol versions understood by the driver: lengths of the command responses */
struct ilitek_protocol_info protocol_info[8] = {
	{ 0x50000, 4, 4, 0xe, 0x1e, 5, 5, 2, 8, 3,   8 },
	{ 0x50100, 4, 3, 0xe, 0x1e, 5, 5, 3, 8, 3,   8 },
	{ 0x50200, 4, 4, 0xe, 0x1e, 5, 5, 3, 8, 3,   8 },
	{ 0x50300, 9, 4, 0xe, 0x1e, 5, 5, 3, 8, 3,   8 },
	{ 0x50400, 9, 4, 0xe, 0x1e, 5, 5, 3, 8, 0xf, 8 },
	{ 0x50500, 9, 4, 0xe, 0x1e, 5, 5, 3, 8, 0xf, 0xe },
	{ 0x50600, 9, 4, 0xe, 0x1e, 5, 5, 3, 8, 0xf, 0xe },
	{ 0x50700, 9, 4, 0xe, 0x1e, 5, 5, 3, 8, 0xf, 0xe },
};

/* ---- function control table ---- */
struct ilitek_func_ctrl {
	const char *name;
	u8 cmd[8];		/* 0x01, function, value [, extra] */
	u32 len;
	u8 def_state;		/* 0x14 */
	u8 rec_state;		/* 0x15: 0 = never touched, 1 = changed from default, 2 = ignore */
	u8 rec_cmd;		/* 0x16: last value written */
	u8 pad;
};

static struct ilitek_func_ctrl func_ctrl[] = {
	{ "sense",           { 0x01, 0x01, 0x00 },                   3, 0,    2, 0xff },
	{ "sleep",           { 0x01, 0x02, 0x00 },                   3, 0,    2, 0xff },
	{ "glove",           { 0x01, 0x06, 0x00 },                   3, 0,    0, 0xff },
	{ "stylus",          { 0x01, 0x07, 0x00 },                   3, 0,    0, 0xff },
	{ "lpwg",            { 0x01, 0x0a, 0x00 },                   3, 0,    2, 0xff },
	{ "proximity",       { 0x01, 0x10, 0x00 },                   3, 0,    0, 0xff },
	{ "plug",            { 0x01, 0x11, 0x00 },                   3, 1,    0, 0xff },
	{ "edge_palm",       { 0x01, 0x12, 0x00 },                   3, 1,    0, 0xff },
	{ "lock_point",      { 0x01, 0x13, 0x00 },                   3, 0,    0, 0xff },
	{ "active",          { 0x01, 0x14, 0x00 },                   3, 0,    2, 0xff },
	{ "idle",            { 0x01, 0x19, 0x00 },                   3, 1,    0, 0xff },
	{ "gesture_demo_en", { 0x01, 0x16, 0x00 },                   3, 0,    0, 0xff },
	{ "tp_recore",       { 0x01, 0x18, 0x00 },                   3, 0,    2, 0xff },
	{ "knock_en",        { 0x01, 0x0a, 0x08, 0x03, 0x00, 0x00 }, 6, 0xff, 0, 0xff },
	{ "int_trigger",     { 0x01, 0x1b, 0x00 },                   3, 0,    2, 0xff },
	{ "ear_phone",       { 0x01, 0x17, 0x00 },                   3, 0,    0, 0xff },
	{ "knuckle",         { 0x01, 0x0f, 0x00 },                   3, 0,    0, 0xff },
	{ "game_mode",       { 0x01, 0x13, 0x00 },                   3, 0,    0, 0xff },
};

static int ili_func_ctrl_lookup(const char *name)
{
	size_t n = strlen(name);
	int i;

	for (i = 0; i < ARRAY_SIZE(func_ctrl); i++)
		if (n == strlen(func_ctrl[i].name) && !strncmp(name, func_ctrl[i].name, n))
			return i;
	return -1;
}

/* exported entry point used by other vendor modules; takes touch_mutex */
int ili_ic_func_ctrl_export(const char *func, int ctrl)
{
	struct ilitek_func_ctrl *f;
	int idx, ret;

	if (IS_ERR_OR_NULL(ilits)) {
		ipio_err("Failed to allocate ts memory, ilits is NULL.\n");
		return -ENOMEM;
	}

	mutex_lock(&ilits->touch_mutex);
	idx = ili_func_ctrl_lookup(func);
	if (idx < 0) {
		ipio_err("Not found function ctrl, %s\n", func);
		ret = -1;
		goto out;
	}
	f = &func_ctrl[idx];

	if (ilits->protocol->ver == 0x50000) {
		ipio_err("Non support function ctrl with protocol v5.0\n");
		ret = -1;
		goto out;
	}
	if (ilits->protocol->ver >> 9 > 0x282 &&
	    (!strncmp(f->name, "phone_cover_window", 18) || !strncmp(f->name, "gesture", 7))) {
		ipio_info("Non support %s function ctrl\n", f->name);
		ret = -1;
		goto out;
	}

	f->cmd[2] = ctrl;
	ipio_info("func = %s, len = %d, cmd = 0x%x, 0%x, 0x%x\n", f->name, f->len, f->cmd[0], f->cmd[1], ctrl & 0xff);
	ret = ili_wr(f->cmd, f->len, NULL, 0, false);
	if (ret < 0)
		ipio_err("Write TP function failed\n");
	if (f->rec_state < 2) {
		f->rec_cmd = ctrl;
		f->rec_state = f->def_state != ctrl;
	}
	ipio_debug("record %s func cmd %d, rec_state %d\n", f->name, f->rec_cmd, f->rec_state);
out:
	mutex_unlock(&ilits->touch_mutex);
	return ret;
}
EXPORT_SYMBOL(ili_ic_func_ctrl_export);

int ili_ic_func_ctrl(const char *func, int ctrl)
{
	struct ilitek_func_ctrl *f;
	int idx, ret;
	u32 core;

	idx = ili_func_ctrl_lookup(func);
	if (idx < 0) {
		ipio_err("Not found function ctrl, %s\n", func);
		return -1;
	}
	f = &func_ctrl[idx];

	if (ilits->protocol->ver == 0x50000) {
		ipio_err("Non support function ctrl with protocol v5.0\n");
		return -1;
	}
	if (ilits->protocol->ver >> 9 > 0x282 &&
	    (!strncmp(f->name, "phone_cover_window", 18) || !strncmp(f->name, "gesture", 7))) {
		ipio_info("Non support %s function ctrl\n", f->name);
		return -1;
	}

	core = ilits->chip->core_ver;
	if ((core >> 16) > 0x106 && !strncmp(f->name, "sense", 5)) {
		ipio_info("Non support %s function ctrl after core ver %x\n", f->name, core);
		return -1;
	}

	f->cmd[2] = ctrl;
	ipio_info("func = %s, len = %d, cmd = 0x%x, 0x%x, 0x%x\n", f->name, f->len, f->cmd[0], f->cmd[1], ctrl & 0xff);
	ret = ili_wr(f->cmd, f->len, NULL, 0, false);
	if (ret < 0)
		ipio_err("Write TP function failed\n");
	if (f->rec_state < 2) {
		f->rec_cmd = ctrl;
		f->rec_state = f->def_state != ctrl;
	}
	ipio_debug("record %s func cmd %d, rec_state %d\n", f->name, f->rec_cmd, f->rec_state);
	return ret;
}

/* re-apply every function that was changed from its default (after a reset) */
void ili_ic_func_ctrl_reset(void)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(func_ctrl); i++) {
		if (func_ctrl[i].rec_state != 1)
			continue;
		ipio_debug("reset func ctrl %s, record status = %d, cmd = %d\n",
			   func_ctrl[i].name, 1, func_ctrl[i].rec_cmd);
		if (ili_ic_func_ctrl(func_ctrl[i].name, func_ctrl[i].rec_cmd) < 0)
			ipio_err("reset ic func ctrl %s failed\n", func_ctrl[i].name);
	}
}

void ili_ic_edge_palm_para_init(void) { }
void ili_ic_send_edge_palm_para(void) { }
void ili_ic_get_compress_info(void) { }

/* ---- reset helpers ---- */
void ili_wdt_reset_status(bool open_ice, bool close_ice)
{
	int (*ctrl)(bool, bool, int) = (void *)ilits->ctrl_hook;

	if (open_ice) {
		if (!ilits->ice_stat)
			ctrl(true, false, 2);
		else
			ipio_info("ice mode already enabled\n");
	}

	if (ili_ice_mode_write(0x4004d, 1, 1) < 0)
		ipio_err("Failed to write addr: 0x%X\n", 0x4004d);
	else
		ipio_info("Clear Master & Slave WDT Status\n");

	if (close_ice) {
		if (!ilits->ice_stat)
			ipio_info("ice mode already disabled\n");
		else
			ctrl(false, false, 2);
	}
}

int ili_ic_code_reset(bool mcu)
{
	int ret = 1;
	int ice = ilits->ice_stat;
	int (*ctrl)(bool, bool, int) = (void *)ilits->ctrl_hook;

	if (!ice)
		ctrl(true, mcu, 2);

	if (ili_ice_mode_write(0x40040, 0xae, 1) < 0) {
		ipio_err("Failed to write addr: 0x%X\n", 0x40040);
		ipio_err("ic code reset failed\n");
		ret = -1;
	}

	if (!ice)
		ctrl(false, mcu, 2);
	return ret;
}

int ili_ic_whole_reset(bool mcu, bool withflash)
{
	int ice = ilits->ice_stat;
	int (*ctrl)(bool, bool, int) = (void *)ilits->ctrl_hook;
	int ret, i;

	ilits->chip->reset_key = withflash ? 0x19878 : 0xa0019878;

	if (!ice) {
		ctrl(true, mcu, 2);
		if (ili_ice_mode_ctrl(true, mcu) < 0)
			ipio_err("Enable ice mode failed before chip reset\n");
	}

	if (!withflash) {
		if (ili_ice_mode_write(ilits->chip->reset_addr, 0xa0009878, 4) < 0)
			ipio_err("Failed to write addr: 0x%X\n", ilits->chip->reset_addr);
	}

	ipio_info("ic whole reset key = 0x%x, edge_delay = %d, withflash = %d\n",
		  ilits->chip->reset_key, ilits->rst_edge_delay, withflash);

	if (ili_ice_mode_write(ilits->chip->reset_addr, ilits->chip->reset_key, 4) < 0) {
		ipio_err("Failed to write addr: 0x%X\n", ilits->chip->reset_addr);
		ipio_err("ic whole reset failed\n");
		ret = -1;
	} else {
		for (i = 0; i < ilits->rst_edge_delay; i++)
			udelay(1000);
		ret = 1;
	}

	if (!ice && ili_ice_mode_ctrl(false, mcu) < 0)
		ipio_err("Enable ice mode failed after chip reset\n");
	return ret;
}

/* ---- DMA1 configuration ---- */
struct ilitek_dma_cfg {
	u32 src_addr, src_fmt, dest_addr, dest_fmt, block_size;
};

void ili_get_dma1_config(struct ilitek_dma_cfg *d)
{
	if (ili_ice_mode_read(0x72104, &d->src_addr, 4) < 0)
		ipio_err("read dma1 src1 address failed\n");
	if (ili_ice_mode_read(0x72108, &d->src_fmt, 4) < 0)
		ipio_err("read dma1 src1 format failed\n");
	if (ili_ice_mode_read(0x72114, &d->dest_addr, 4) < 0)
		ipio_err("read dma1 src1 format failed\n");
	if (ili_ice_mode_read(0x72118, &d->dest_fmt, 4) < 0)
		ipio_err("read dma1 dest format failed\n");
	if (ili_ice_mode_read(0x7211c, &d->block_size, 4) < 0)
		ipio_err("read block size (%d) failed\n", d->block_size);
	ipio_debug("dma.src_addr=0x%x, dma.src_fmt=0x%x, dma.dest_addr=0x%x, dma.dest_fmt=0x%x, dma.block_size=0x%x\n",
		   d->src_addr, d->src_fmt, d->dest_addr, d->dest_fmt, d->block_size);
}

void ili_set_dma1_config(struct ilitek_dma_cfg *d)
{
	ipio_debug("dma.src_addr=0x%x, dma.src_fmt=0x%x, dma.dest_addr=0x%x, dma.dest_fmt=0x%x, dma.block_size=0x%x\n",
		   d->src_addr, d->src_fmt, d->dest_addr, d->dest_fmt, d->block_size);
	if (ili_ice_mode_write(0x72104, d->src_addr, 4) < 0)
		ipio_err("Write dma1 src1 address failed\n");
	if (ili_ice_mode_write(0x72108, d->src_fmt, 4) < 0)
		ipio_err("Write dma1 src1 format failed\n");
	if (ili_ice_mode_write(0x72114, d->dest_addr, 4) < 0)
		ipio_err("Write dma1 src1 format failed\n");
	if (ili_ice_mode_write(0x72118, d->dest_fmt, 4) < 0)
		ipio_err("Write dma1 dest format failed\n");
	if (ili_ice_mode_write(0x7211c, d->block_size, 4) < 0)
		ipio_err("Write block size (%d) failed\n", d->block_size);
	if (ili_ice_mode_write(0x41014, 0, 4) < 0)
		ipio_err("Write dma CRC calc settings failed\n");
	if (ili_ice_mode_write(0x72100, 0x2040000, 4) < 0)
		ipio_err("Write dma1 stop failed\n");
	if (ili_ice_mode_write(0x48006, 2, 1) < 0)
		ipio_err("Write clr int failed\n");
	if (ili_ice_mode_write(0x72100, 0x1040000, 4) < 0)
		ipio_err("Write dma1 start failed\n");
}

/* ---- DDI register access (pack protocol through the TP) ---- */
static void ilitek_tddi_ic_wr_pack(u32 packet)
{
	u32 reg = 0;
	int retry = 100;

	while (retry-- > 0) {
		if (ili_ice_mode_read(0x73010, &reg, 1) < 0)
			ipio_err("Read 0x73010 error\n");
		if (!(reg & BIT(1)))
			break;
		mdelay(10);
	}
	if (retry > 0)
		ipio_info("check ok 0x73010 read 0x%X retry = %d\n", reg, retry);
	else
		ipio_info("check 0x73010 error read 0x%X\n", reg);

	if (ili_ice_mode_write(0x73000, packet, 4) < 0)
		ipio_err("Write %x at 0x73000\n", packet);
}

void ili_ic_set_ddi_reg_onepage(u8 page, u8 reg, u8 data, bool mcu)
{
	int ice = ilits->ice_stat;
	u32 setpage = page | 0x1fffff00;
	u32 setreg = data | (reg << 16) | 0x1f000100;

	ipio_info("setpage =  0x%X setreg = 0x%X\n", setpage, setreg);

	if (!ice && ili_ice_mode_ctrl(true, mcu) < 0)
		ipio_err("Enable ice mode failed before writing ddi reg\n");

	ilitek_tddi_ic_wr_pack(0x1fff9527);
	ilitek_tddi_ic_wr_pack(setpage);
	ilitek_tddi_ic_wr_pack(setreg);
	ilitek_tddi_ic_wr_pack(0x1fff9500);

	if (!ice && ili_ice_mode_ctrl(false, mcu) < 0)
		ipio_err("Disable ice mode failed after writing ddi reg\n");
}

void ili_ic_get_ddi_reg_onepage(u8 page, u8 reg, u8 *data, bool mcu)
{
	int ice = ilits->ice_stat;
	u32 setreg = (reg << 16) | 0x2f000100;
	u32 v = 0;
	int retry = 100;

	ipio_info("setpage = 0x%X setreg = 0x%X\n", page | 0x1fffff00, setreg);

	if (!ice && ili_ice_mode_ctrl(true, mcu) < 0)
		ipio_err("Enable ice mode failed before reading ddi reg\n");

	ilitek_tddi_ic_wr_pack(0x1fff9527);
	ilitek_tddi_ic_wr_pack(page | 0x1fffff00);
	ilitek_tddi_ic_wr_pack(0x1fff9487);
	if (ili_ice_mode_write(0x4800a, 2, 1) < 0)
		ipio_err("Write 0x2 at 0x4800A\n");
	ilitek_tddi_ic_wr_pack(setreg);

	while (retry-- > 0) {
		if (ili_ice_mode_read(0x4800a, &v, 1) < 0)
			ipio_err("Read 0x4800A error\n");
		if (v & BIT(1))
			break;
		mdelay(10);
	}
	if (retry > 0)
		ipio_info("check  ok 0x4800A read 0x%X retry = %d\n", v, retry);
	else
		ipio_info("check 0x4800A error read 0x%X\n", v);

	if (ili_ice_mode_write(0x4800a, 2, 1) < 0)
		ipio_err("Write 0x2 at 0x4800A\n");
	if (ili_ice_mode_read(0x73016, &v, 1) < 0)
		ipio_err("Read 0x73016 error\n");
	*data = v;
	ipio_info("check page = 0x%X, reg = 0x%X, read 0x%X\n", page, reg, v & 0xff);

	ilitek_tddi_ic_wr_pack(0x1fff9400);
	ilitek_tddi_ic_wr_pack(0x1fff9500);

	if (!ice && ili_ice_mode_ctrl(false, mcu) < 0)
		ipio_err("Disable ice mode failed after reading ddi reg\n");
}

/* ---- PC counter / latch ---- */
void ili_ic_get_pc_counter(int stat)
{
	int ice = ilits->ice_stat;
	u32 cnt_addr = ilits->chip->wdt_addr;
	u32 latch_addr = ilits->chip->pc_counter_addr;
	u32 counter = 0, latch = 0;

	ipio_debug("stat = %d\n", stat);

	if (!(ilits->cascade_mask & 0xe)) {
		if (!ice && ili_ice_mode_ctrl(true, (u32)(stat + 3) > 1) < 0)
			ipio_err("Enable ice mode failed while reading pc counter\n");

		if (ili_ice_mode_read(cnt_addr, &counter, 4) < 0)
			ipio_err("Read pc conter error\n");
		if (ili_ice_mode_read(latch_addr, &latch, 4) < 0)
			ipio_err("Read pc latch error\n");

		ilits->f_5d4 = counter;
		ilits->f_5d8 = latch;
		ipio_err("Read counter (addr: 0x%x) = 0x%x, latch (addr: 0x%x) = 0x%x\n",
			 cnt_addr, counter, latch_addr, latch);

		if (stat != -2) {
			if (!ice && ili_ice_mode_ctrl(false, true) < 0)
				ipio_err("Disable ice mode failed while reading pc counter\n");
			return;
		}
	} else {
		bool slave = ilits->f_753;

		ili_spi_ms_register_read(cnt_addr, &counter, 4, slave);
		ili_spi_ms_register_read(latch_addr, &latch, 4, slave);
		ilits->f_5d4 = counter;
		ilits->f_5d8 = latch;
		if (slave)
			ipio_err("Read Slave counter (addr: 0x%x) = 0x%x, latch (addr: 0x%x) = 0x%x\n",
				 cnt_addr, counter, latch_addr, latch);
		else
			ipio_err("Read Master counter (addr: 0x%x) = 0x%x, latch (addr: 0x%x) = 0x%x\n",
				 cnt_addr, counter, latch_addr, latch);
		if (stat != -2)
			return;
	}
	ilits->ice_stat = 0;
}

/* ---- INT trigger type ---- */
int ili_ic_int_trigger_ctrl(bool level)
{
	if (ili_ic_func_ctrl("int_trigger", level) < 0) {
		ipio_err("Write CMD error, set back to <%s> trigger\n", ilits->int_pulse ? "Level" : "Pulse");
		return -1;
	}
	ilits->int_pulse = !level;
	ipio_info("INT Trigger = %s\n", level ? "Level" : "Pulse");
	return 0;
}

int ili_ic_check_int_level(bool high)
{
	int cnt = 3000;

	do {
		int v = gpiod_get_raw_value(gpio_to_desc(ilits->tp_int));

		if (!high && v == 0) {
			ipio_debug("INT low detected.\n");
			return 0;
		}
		if (high && v != 0) {
			ipio_debug("INT high detected.\n");
			return 0;
		}
		udelay(1000);
	} while (--cnt);

	ipio_err("Error! INT level no detected.\n");
	return -1;
}

int ili_ic_check_int_pulse(bool unused)
{
	long left = msecs_to_jiffies(ilits->irq_timer);

	if (!left && atomic_read(&ilits->cmd_int_check))
		left = 1;
	if (atomic_read(&ilits->cmd_int_check))
		left = wait_event_interruptible_timeout(ilits->inq, !atomic_read(&ilits->cmd_int_check),
							msecs_to_jiffies(ilits->irq_timer));

	if (left == 0) {
		ipio_err("Error! INT pulse no detected. Timeout = %d ms\n", ilits->irq_timer);
		atomic_set(&ilits->cmd_int_check, 0);
		return -1;
	}
	ipio_debug("INT pulse detected.\n");
	return 0;
}

int ili_ic_check_busy(int count, int delay_us, bool irq_check)
{
	u8 cmd[2] = { 0xf6, 0xf3 };
	u8 busy = 0, want;

	if (ilits->tp_mode == 0) {
		want = 0x41;
	} else if (ilits->tp_mode == 1) {
		want = 0x51;
	} else {
		ipio_err("Unknown TP mode (0x%x)\n", ilits->tp_mode);
		return -EINVAL;
	}

	ipio_info("read u8 = %x, delay = %d\n", want, delay_us);

	do {
		long j;

		if (ili_wr(cmd, 2, NULL, 0, false) < 0)
			ipio_err("Write check busy cmd failed\n");
		if (ili_wr(&cmd[1], 1, &busy, 1, irq_check) < 0)
			ipio_err("Read check busy failed\n");
		ipio_debug("busy = 0x%x\n", busy);

		if (busy == want) {
			ipio_info("Check busy free\n");
			return 0;
		}
		for (j = 0; j < delay_us; j++)
			udelay(1000);
	} while (--count > 0);

	ipio_err("Check busy (0x%x) timeout !\n", busy);
	ili_ic_get_pc_counter(0);
	if (ilits->cascade_mask & 0xe) {
		ilits->f_753 = 1;
		ili_ic_get_pc_counter(0);
		ilits->f_753 = 0;
	}
	return -1;
}

/* ---- chip / FW info ---- */
int ili_ic_get_project_id(u8 *pdata, int size)
{
	u32 v = 0;
	int ice = ilits->ice_stat;
	int i;

	if (!pdata) {
		ipio_err("pdata is null\n");
		return -ENOMEM;
	}

	ipio_info("Read size = %d\n", size);

	if (!ice && ili_ice_mode_ctrl(true, false) < 0)
		ipio_err("Enable ice mode failed while reading project id\n");

	if (ili_ice_mode_write(0x41000, 0, 1) < 0)
		ipio_err("Pull cs low failed\n");
	if (ili_ice_mode_write(0x41004, 0x66aa55, 3) < 0)
		ipio_err("Write key failed\n");
	if (ili_ice_mode_write(0x41008, 0x03, 1) < 0)
		ipio_err("Write 0x03 at 0x041008\n");
	if (ili_ice_mode_write(0x41008, 0x01, 1) < 0)
		ipio_err("Write address failed\n");
	if (ili_ice_mode_write(0x41008, 0xe0, 1) < 0)
		ipio_err("Write address failed\n");
	if (ili_ice_mode_write(0x41008, 0x00, 1) < 0)
		ipio_err("Write address failed\n");

	for (i = 0; i < size; i++) {
		if (ili_ice_mode_write(0x41008, 0xff, 1) < 0)
			ipio_err("Write dummy failed\n");
		if (ili_ice_mode_read(0x41010, &v, 1) < 0)
			ipio_err("Read project id error\n");
		pdata[i] = v;
		ipio_info("project_id[%d] = 0x%x\n", i, v & 0xff);
	}

	if (ili_ice_mode_write(0x41000, 1, 1) < 0)
		ipio_err("Pull cs high\n");

	if (!ice && ili_ice_mode_ctrl(false, false) < 0)
		ipio_err("Disable ice mode failed while reading project id\n");
	return 0;
}

int ili_ic_get_core_ver(void)
{
	u8 cmd[2], buf[8] = { 0 };
	u32 ver;
	bool valid;
	int ret = 0;

	ilits->protocol->core_ver_len = 6;

	if (!ilits->info_from_hex) {
		cmd[0] = 0xf6; cmd[1] = 0x24;
		if (ili_wr(cmd, 2, NULL, 0, false) < 0)
			ipio_err("Write core ver cmd failed\n");
		if (ili_wr(&cmd[1], 1, buf, ilits->protocol->core_ver_len, true) < 0)
			ipio_err("Write core ver (0x%x) failed\n", cmd[1]);
		ipio_debug("header = 0x%x\n", buf[0]);

		valid = buf[0] == 0x23 || buf[0] == 0x24;
		if (!valid) {
			cmd[1] = 0x23;
			ilits->protocol->core_ver_len = 5;
			if (ili_wr(cmd, 2, NULL, 0, false) < 0)
				ipio_err("Write core ver cmd failed\n");
			if (ili_wr(&cmd[1], 1, buf, ilits->protocol->core_ver_len, true) < 0)
				ipio_err("Write core ver (0x%x) failed\n", cmd[1]);
			ipio_debug("header = 0x%x\n", buf[0]);
			valid = buf[0] == 0x23 || buf[0] == 0x24;
		}
		if (buf[0] == 0x23)
			buf[5] = 0;
		if (!valid) {
			ipio_err("Invalid header (0x%x)\n", buf[0]);
			ret = -EINVAL;
		}
	} else {
		/* values taken from the firmware hex */
		/* stock reads ilits+0x720..0x723 (was off by one) */
		buf[1] = ILF(0x720, u8);
		buf[2] = ILF(0x721, u8);
		buf[3] = ILF(0x722, u8);
		buf[4] = ILF(0x723, u8);
	}

	ipio_info("Core version = %d.%d.%d.%d\n", buf[1], buf[2], buf[3], buf[4]);
	ver = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4];
	ilits->chip->core_ver = ver;
	return ret;
}

int ili_ic_get_fw_ver(void)
{
	u8 cmd[2] = { 0xf6, 0x21 };
	u8 buf[10] = { 0 };
	int ret = 0;

	if (!ilits->info_from_hex) {
		if (ili_wr(cmd, 2, NULL, 0, false) < 0) {
			ipio_err("Write pre cmd failed\n");
			ret = -EINVAL;
		} else if (ili_wr(&cmd[1], 1, buf, ilits->protocol->fw_ver_len, true) < 0) {
			ipio_err("Write fw version cmd failed\n");
			ret = -EINVAL;
		} else if (buf[0] != 0x21) {
			ipio_err("Invalid firmware ver\n");
			ret = -1;
		}
	} else {
		buf[1] = ILF(0x70c, u8); buf[2] = ILF(0x70d, u8);
		buf[3] = ILF(0x70e, u8); buf[4] = ILF(0x70f, u8);
		buf[5] = ILF(0x727, u8); buf[6] = ILF(0x728, u8);
		buf[7] = ILF(0x729, u8); buf[8] = ILF(0x72a, u8);
	}

	ipio_info("Firmware version = %d.%d.%d.%d\n", buf[1], buf[2], buf[3], buf[4]);
	ipio_info("Firmware MP version = %d.%d.%d.%d\n", buf[5], buf[6], buf[7], buf[8]);

	ilits->chip->fw_ver = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4];
	ilits->chip->fw_mp_ver = (buf[5] << 24) | (buf[6] << 16) | (buf[7] << 8) | buf[8];
	return ret;
}

int ili_ic_get_protocl_ver(void)
{
	u8 cmd[2] = { 0xf6, 0x22 };
	u8 buf[4] = { 0 };
	u32 ver;
	int ret = 0;
	int i;

	if (!ilits->info_from_hex) {
		if (ili_wr(cmd, 2, NULL, 0, false) < 0) {
			ipio_err("Write protocol ver pre cmd failed\n");
			ret = -EINVAL;
		} else if (ili_wr(&cmd[1], 1, buf, ilits->protocol->pro_ver_len, true) < 0) {
			ipio_err("Read protocol version error\n");
			ret = -EINVAL;
		} else if (buf[0] != 0x22) {
			ipio_err("Invalid protocol ver\n");
			ret = -1;
		}
	} else {
		buf[1] = ILF(0x724, u8); buf[2] = ILF(0x725, u8); buf[3] = ILF(0x726, u8);
	}

	ver = (buf[1] << 16) | (buf[2] << 8) | buf[3];
	if (ilits->protocol->ver == ver) {
		ipio_debug("same procotol version, do nothing\n");
	} else {
		for (i = 0; i < ARRAY_SIZE(protocol_info); i++)
			if (protocol_info[i].ver == ver)
				break;
		if (i < ARRAY_SIZE(protocol_info)) {
			ilits->protocol = &protocol_info[i];
			ipio_info("update protocol version = %x\n", protocol_info[i].ver);
		} else {
			ipio_err("Not found a correct protocol version in list, use newest version\n");
			ilits->protocol = &protocol_info[7];
		}
	}

	ver = ilits->protocol->ver;
	ipio_info("Protocol version = %d.%d.%d\n", ver >> 16, (ver >> 8) & 0xff, ver & 0xff);
	return ret;
}

int ili_ic_get_tp_info(void)
{
	u8 cmd[2] = { 0xf6, 0x20 };
	u8 buf[16] = { 0 };
	int ret = 0;

	if (!ilits->info_from_hex || ilits->chip->core_ver < 0x1040100) {
		if (ili_wr(cmd, 2, NULL, 0, false) < 0) {
			ipio_err("Write tp info pre cmd failed\n");
			return -EINVAL;
		}
		ret = ili_wr(&cmd[1], 1, buf, ilits->protocol->tp_info_len, true);
		if (ret < 0)
			ipio_err("Read tp info error\n");
		else if (buf[0] != 0x20) {
			ipio_err("Invalid tp info\n");
			ret = -1;
		}
	} else {
		buf[1] = ILF(0x6e1, u8); buf[2] = ILF(0x6e3, u8);
		buf[3] = ILF(0x6e4, u8); buf[4] = ILF(0x6e5, u8);
		buf[5] = ILF(0x6e6, u8); buf[6] = ILF(0x6e7, u8);
		buf[7] = ILF(0x6e8, u8); buf[8] = ILF(0x6ea, u8);
		if ((ilits->chip->core_ver >> 16) < 0x107) {
			buf[9] = ILF(0x6e8, u8); buf[10] = ILF(0x6ea, u8);
		} else {
			buf[9] = ILF(0x6e9, u8); buf[10] = ILF(0x6eb, u8);
		}
	}

	ilits->tp_min_x = buf[1];
	ilits->tp_min_y = buf[2];
	ilits->tp_max_x = get_unaligned_le16(&buf[3]);
	ilits->tp_max_y = get_unaligned_le16(&buf[5]);
	ilits->xch_num = buf[7];
	ilits->ych_num = buf[8];
	ilits->stx = buf[9];
	ilits->srx = buf[10];

	ipio_info("TP Info: min_x = %d, min_y = %d, max_x = %d, max_y = %d\n",
		  ilits->tp_min_x, ilits->tp_min_y, ilits->tp_max_x, ilits->tp_max_y);
	ipio_info("TP Info: xch = %d, ych = %d, stx = %d, srx = %d\n",
		  ilits->xch_num, ilits->ych_num, ilits->stx, ilits->srx);
	return ret;
}

int ili_ic_get_panel_info(void)
{
	u8 cmd = 0x29;
	u8 buf[8] = { 0 };
	u8 rlen;
	u32 core = ilits->chip->core_ver;
	int ret = 0;
	u8 pen_type, cust;

	rlen = ilits->protocol->panel_info_len;
	if (ilits->info_from_hex && core > 0x10400ff) {
		ilits->panel_w = ILF(0x6ec, u16);
		ilits->panel_h = ILF(0x6ee, u16);
		ilits->trans_xy = core < 0x1040300 ? 0 : (ilits->f_76f & 1);
		goto print;
	}

	ret = ili_wr(&cmd, 1, buf, core < 0x1040300 ? rlen : 6, true);
	if (ret < 0)
		ipio_err("Read panel info error\n");

	if (buf[0] == cmd) {
		ilits->panel_w = get_unaligned_be16(&buf[1]);
		ilits->panel_h = get_unaligned_be16(&buf[3]);
		ilits->trans_xy = core > 0x10402ff && buf[5] != 0;
	} else {
		ipio_info("Invalid panel info, use default resolution\n");
		ilits->panel_w = 0x438;
		ilits->panel_h = 0x99c;
		ilits->trans_xy = 0;
	}

	if (core < 0x1040700) {
		ilits->pen_type = 3;
		ilits->f_770 = 0xf8;
		ilits->customer_type_off = 0x1f;
		pen_type = 3;
		cust = 0x1f;
	} else {
		cmd = 0x37;
		ret = ili_wr(&cmd, 1, buf, 2, true);
		if (ret < 0)
			ipio_err("Read report format info error\n");

		if (buf[0] == cmd) {
			/* f_76f: bits 0..7 low byte, 8..10 resolution format, 11..15 customer type */
			u16 fmt = (ilits->f_76f | ILF(0x770, u8) << 8);

			fmt = (fmt & 0xff) | ((buf[1] & 7) << 8);
			if (core < 0x1070000) {
				ilits->pen_type = 3;
				fmt |= (buf[1] >> 3) << 11;
				ilits->f_76f = fmt & 0xff;
				ilits->f_770 = fmt >> 8;
				ilits->customer_type_off = 0x1f;
				pen_type = 3;
				cust = 0x1f;
			} else {
				fmt |= ((buf[1] >> 3) & 7) << 11;
				ilits->f_76f = fmt & 0xff;
				ilits->f_770 = fmt >> 8;
				ilits->pen_type = buf[1] >> 6;
				ilits->customer_type_off = 7;
				pen_type = ilits->pen_type;
				cust = 7;
				if (pen_type == 0) {
					ilits->touch_num = 6;
					ili_set_tp_data_len(0, false, NULL);
					ipio_info("Panel support Pen Mode, Packet Len = %d, Touch Number = %d\n",
						  ilits->tp_data_len, ilits->touch_num);
					pen_type = ilits->pen_type;
					cust = ilits->customer_type_off;
				}
			}
		} else {
			ipio_info("Invalid report format info, use default report format resolution\n");
			ilits->f_770 = 0xf8;
			ilits->pen_type = 3;
			cust = core < 0x1070000 ? 0x1f : 7;
			ilits->customer_type_off = cust;
			pen_type = 3;
		}
	}
	ipio_info("PenType = 0x%x, Customer Type OFF = 0x%x\n", pen_type, cust);
	ilits->cascade_mask = (ilits->cascade_mask & 0xf0) | 1;

print:
	ipio_info("Panel info: width = %d, height = %d\n", ilits->panel_w, ilits->panel_h);
	ipio_info("Transfer touch coordinate = %s\n", ilits->trans_xy ? "ON" : "OFF");
	ipio_info("Customer Type = %X\n", (ilits->f_76f | ilits->f_770 << 8) >> 11 & 0x1f);
	ipio_info("Report Resolution Format Mode = %X\n", (ilits->f_76f | ilits->f_770 << 8) >> 8 & 7);
	if (ilits->chip->core_ver > 0x106ffff) {
		ipio_info("Pen Type = %X\n", ilits->pen_type);
		ipio_info("Pen Info Data, nPxRaw = %d, nPyRaw = %d, nPxVa = %d, nPyVa = %d, nPenX_MP = %d\n",
			  ilits->pen_info & 0xff, (ilits->pen_info >> 8) & 0xff, (ilits->pen_info >> 16) & 0xff,
			  ilits->pen_info >> 24, ilits->pen_x_mp);
		ipio_info("Cascade Info Data, nDisable = %d, nNum = %d\n",
			  ilits->cascade_mask & 1, (ilits->cascade_mask >> 1) & 7);
	}
	return ret;
}

int ili_ic_get_all_info(void)
{
	ili_ic_get_core_ver();
	ili_ic_get_protocl_ver();
	ili_ic_get_fw_ver();
	ili_ic_get_tp_info();
	ili_ic_get_panel_info();
	return 0;
}

int ili_ic_get_info(void)
{
	u8 v = 0;
	struct ilitek_ic_info *c = ilits->chip;
	u32 pid;

	if (!ilits->ice_stat) {
		ipio_err("ice mode doesn't enable\n");
		return -1;
	}

	if (ili_ice_mode_read(c->pid_addr, &c->pid_full, 4) < 0)
		ipio_err("Read chip pid error\n");
	if (ili_ice_mode_read(c->otp_addr, &c->otp_id, 4) < 0)
		ipio_err("Read otp id error\n");
	if (ili_ice_mode_read(c->ana_addr, &c->ana_id, 4) < 0)
		ipio_err("Read ana id error\n");

	c->type = c->pid_full >> 16 & 0xffff;
	c->pid = c->pid_full >> 8;
	c->id_h = c->pid_full;
	c->otp_id &= 0xff;
	c->ana_id &= 0xff;
	c->chip_id = c->type;

	if (c->type == 0x9882) {		/* ILI9882 family: panel dependent id */
		ili_ic_get_ddi_reg_onepage(6, 0xf3, &v, false);
		if (v == '0')
			c->chip_id = 0x2882;
	}
	ipio_info("CHIP ID = %x\n", c->chip_id);

	pid = c->pid_full;
	ipio_info("ILITEK CHIP found.\n");
	c->reset_key = 0x19878;
	c->wdt_key = 0x9881;
	c->no_bk_shift = ((pid & 0xffffff00) == 0x98811700) || ((pid & 0xffffff00) == 0x98811800);
	c->dma_reset = 0x2000;
	c->max_count = 0x1ffff;
	return 0;
}

int ili_cascade_ic_get_info(bool open_ice, bool close_ice)
{
	int (*ctrl)(bool, bool, int) = (void *)ilits->ctrl_hook;
	struct ilitek_ic_info *c = ilits->chip;
	int ret = 0;

	if (open_ice)
		ctrl(true, false, 2);

	ili_ic_get_info();

	ipio_info("ili_mspi_read_slave_register\n");
	ili_mspi_read_slave_register(0x4009c, &c->slave_pid, 4);
	if (ili_ice_mode_write(0x62084, 0, 1) < 0) {
		ipio_err("Failed to write addr: 0x%X\n", 0x62084);
		ipio_err("Failed to write MSPI_REG in ice mode\n");
	}
	if (close_ice)
		ctrl(false, false, 2);

	c->slave_id = c->pid_full >> 8 & 0xffff;
	if (c->pid_full != c->slave_pid) {
		ipio_err("Slave chip pid different from Master\n");
		ret = -1;
	}
	ipio_info("Read Slave CHIP PID = 0x%X, CHIP ID = 0x%X\n", c->slave_pid, c->slave_id);
	return ret;
}

int ili_ic_dummy_check(void)
{
	u32 rd = 0;
	int retry = 3;

	if (!ilits->ice_stat) {
		ipio_err("ice mode doesn't enable\n");
		return -1;
	}

	do {
		int i;

		if (ili_ice_mode_write(0x51024, 0xa55a5aa5, 4) < 0)
			ipio_err("Write dummy error\n");
		if (ili_ice_mode_read(0x51024, &rd, 4) < 0)
			ipio_err("Read dummy error\n");

		if (rd == (u32)-0x5aa5a55b) {
			ilits->eng_flow = 0;
			goto ok;
		}
		if (rd == 0x5aa5a55b) {
			ilits->eng_flow = 1;
			goto ok;
		}
		for (i = 0; i < 30; i++)
			udelay(1000);
	} while (--retry);

	ipio_err("Dummy check incorrect, rdata = %x wdata = %x \n", rd, 0xa55a5aa5);
	return -1;
ok:
	ipio_info("Ilitek IC check successe ilits->eng_flow = %d\n", ilits->eng_flow);
	return 0;
}

/* ---- report rate ---- */
int ili_ic_report_rate_set(u8 mode)
{
	u8 cmd[4];
	int ret = 0;

	ipio_info("current report rate mode = %x\n", ilits->f_784);
	if (ilits->f_784 == mode) {
		ipio_info("set mode = %x, same as current mode = %x\n", mode, mode);
		return 0;
	}
	cmd[0] = 0x01; cmd[1] = 0x1f; cmd[2] = 0; cmd[3] = mode;
	/* wire format: 01 1f 00 <mode> */
	cmd[2] = 0;
	ret = ili_wr(cmd, 4, NULL, 0, false);
	if (ret < 0)
		ipio_err("Write TP function failed\n");
	ilits->f_784 = mode;
	return ret;
}

int ili_ic_report_rate_get(void)
{
	u8 cmd[3] = { 0x01, 0x1f, 0x01 };
	u8 rx[4] = { 0 };
	int ret;

	ret = ili_wr(cmd, 3, rx, 4, false);
	if (ret < 0) {
		ipio_err("Write TP function failed\n");
		return ret;
	}
	ipio_info("get report rate mode = %x, rxbuf = %x %x %x %x \n", rx[3], rx[0], rx[1], rx[2], rx[3]);
	return rx[3];
}

int ili_ic_report_rate_register_set(void)
{
	int ret = ili_ice_mode_ctrl(true, false);

	if (ret < 0)
		ipio_err("Enable ice mode failed\n");
	ipio_info("current_report_rate_mode: %X when reset\n", ilits->f_784);
	ret = ili_ice_mode_write(0x4005e, ilits->f_784 | 0x5a00, 2);
	if (ret < 0)
		ipio_err("write report rate password failed\n");
	return ret;
}

/* debug-lite data type probe: returns the type the IC accepted, -1 if unsupported */
int ili_ic_check_debug_lite_support(int format, bool unused, u8 *dtype)
{
	u8 cmd[10] = { 0 };
	u8 rx[2] = { 0 };
	u8 type, sub, flag;
	int ret;

	if ((ilits->chip->core_ver >> 16) < 0x107) {
		ipio_info("no support check debug lite\n");
		return -1;
	}

	if (!dtype) {
		ipio_info("Data Type is Null, Set Single data type\n");
		type = 3;
	} else {
		type = *dtype;
		ipio_info("Set data type = 0x%X \n", type);
	}

	if (format == 10) {
		if (!dtype) {
			ipio_info("DATA_FORMAT_DEBUG_LITE_AREA error cmd\n");
			return -1;
		}
		memcpy(&cmd[4], dtype + 1, 4);
		flag = 5; sub = 3;
	} else if (format == 9) {
		flag = 5; sub = 2;
	} else if (format == 8) {
		flag = 5; sub = 1;
	} else {
		flag = 0; sub = 0;
	}

	cmd[0] = 0xf2;
	cmd[1] = flag;
	cmd[2] = type;
	cmd[3] = sub;
	cmd[9] = 10;
	ret = ili_wr(cmd, 10, rx, 2, true);
	if (ret < 0) {
		ipio_err("check debug lite function failed\n");
		return ret;
	}
	ipio_debug("check ,0x%X\n", rx[0]);
	return rx[0];
}

void ili_fw_uart_ctrl(u8 ctrl)
{
	u8 cmd[4] = { 0x40, 0x03, 0x00, 0x00 };

	if (ctrl > 1) {
		ipio_info("Unknown cmd, ignore\n");
		return;
	}
	ipio_info("%s UART mode\n", ctrl ? "Enable" : "Disable");
	cmd[2] = 0;
	cmd[3] = ctrl;
	if (ili_wr(cmd, 4, NULL, 0, false) < 0)
		ipio_info("Write fw uart cmd failed\n");
}

int ili_ic_init(void)
{
	chip.wdt_addr = 0x44008;
	chip.pc_counter_addr = 0x51010;
	chip.pid_addr = 0x4009c;
	chip.reset_addr = 0x40050;
	chip.otp_addr = 0x400a0;
	chip.ana_addr = 0x400a4;
	ilits->chip = &chip;
	ilits->protocol = &protocol_info[7];
	return 0;
}

/* ---- debug dump ---- */
void ili_dump_data(void *data, int type, int len, int row_len, const char *name)
{
	int i, row = row_len > 0 ? row_len : 32;
	u8 *p8 = data;
	u32 *p32 = data;
	char line[256];
	int n = 0;

	if (!debug_en)
		return;
	if (!data) {
		ipio_err("The data going to dump is NULL\n");
		return;
	}

	printk(KERN_INFO "\n\n");
	printk(KERN_INFO "ILITEK: Start to dump %s\n", name);
	printk(KERN_INFO "ILITEK: Length = %d\n", len);

	for (i = 0; i < len; i++) {
		if (type == 8)
			n += scnprintf(line + n, sizeof(line) - n, " %02X", p8[i]);
		else if (type == 10 || type == 32)
			n += scnprintf(line + n, sizeof(line) - n, " %d", (type == 32) ? (int)p32[i] : (int)((s8 *)data)[i]);
		if ((i + 1) % row == 0 || i == len - 1) {
			printk(KERN_INFO "ILITEK:%s\n", line);
			n = 0;
		}
	}
	printk(KERN_INFO "ILITEK: Stop dumping %s\n", name);
}

/* ---- helpers for the gesture / proximity code that tweaks the recorded state of a function ---- */
u8 ili_func_ctrl_rec_get(const char *name)
{
	int idx = ili_func_ctrl_lookup(name);

	return idx < 0 ? 0 : func_ctrl[idx].rec_state;
}

void ili_func_ctrl_rec_set(const char *name, u8 state)
{
	int idx = ili_func_ctrl_lookup(name);

	if (idx >= 0)
		func_ctrl[idx].rec_state = state;
}
