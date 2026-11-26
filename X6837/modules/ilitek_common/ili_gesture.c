// SPDX-License-Identifier: GPL-2.0
/*
 * ili_gesture.c -- gesture / proximity handling and MP code move
 * ilitek_common.ko (ILITEK TDDI v3.0.9.2.230412, Transsion)
 */
#include "ilitek_v3.h"

#define ILI_ICE_CTRL(en, mcu)	ili_ice_mode_ctrl(en, mcu)

/* ---- DMA helpers used to move MP code from flash to RAM ---- */
void dma_clear_reg_setting(void)
{
	if (ili_ice_mode_bit_mask_write(0x48080, 0x3000000, 0) < 0)
		ipio_err("Write %lu at %x failed\n", 0x3000000UL, 0x48080);
	if (ili_ice_mode_bit_mask_write(0x48008, 0x40000, 0x40000) < 0)
		ipio_err("Write %lu at %x failed\n", 0x40000UL, 0x48008);
	if (ili_ice_mode_write(0x720c4, 0, 4) < 0)
		ipio_err("Write 0x00000000 at %x failed\n", 0x720c4);
	if (ili_ice_mode_write(0x720c8, 0, 1) < 0)
		ipio_err("Write 0x0 at %x failed\n", 0x720c8);
	if (ili_ice_mode_bit_mask_write(0x720c8, 0x83000000, 0x80000000) < 0)
		ipio_err("Write %lu at %x failed\n", 0x83000000UL, 0x720c8);
	if (ili_ice_mode_bit_mask_write(0x720c0, 0xf0000, 0) < 0)
		ipio_err("Write %lu at %x failed\n", 0xf0000UL, 0x720c0);
	if (ili_ice_mode_bit_mask_write(0x48004, 0x2000000, 0x2000000) < 0)
		ipio_err("Write %lu at %x failed\n", 0x2000000UL, 0x48004);
}

void dma_trigger_reg_setting(u32 reg_addr, u32 flash_addr, u32 copy_size)
{
	u32 stat = 0;
	u8 cmd[8];
	int ret, retry;

	if (ili_ice_mode_bit_mask_write(0x720c0, 0x2000000, 0x2000000) < 0)
		ipio_err("Write %lu at %x failed\n", 0x2000000UL, 0x720c0);
	if (ili_ice_mode_write(0x720c4, 0x41010, 4) < 0)
		ipio_err("Write 0x00041010 at %x failed\n", 0x720c4);
	if (ili_ice_mode_write(0x720c8, 0, 1) < 0)
		ipio_err("Write 0x00 at %x failed\n", 0x720c8);
	if (ili_ice_mode_bit_mask_write(0x720c8, 0x83000000, 0x80000000) < 0)
		ipio_err("Write %lu at %x failed\n", 0x83000000UL, 0x720c8);
	if (ili_ice_mode_bit_mask_write(0x720d0, 0x80000000, 0) < 0)
		ipio_err("Write %lu at %x failed\n", 0x80000000UL, 0x720d0);
	if (ili_ice_mode_write(0x720d4, reg_addr, 3) < 0)
		ipio_err("Write %x at %x failed\n", reg_addr, 0x720d4);
	if (ili_ice_mode_write(0x720d8, 1, 1) < 0)
		ipio_err("Write 0x01 at %x failed\n", 0x720d8);

	/* the flash address goes out through a raw 0x25 write of 4 bytes at 0x720d8 */
	if (!ilits->ice_stat) {
		ipio_err("ice mode not enabled\n");
		ipio_err("Write %lu at %x failed\n", 0x83000000UL, 0x720d8);
	} else {
		cmd[0] = 0x25; cmd[1] = 0xd8; cmd[2] = 0x20; cmd[3] = 0x07;
		cmd[4] = flash_addr; cmd[5] = flash_addr >> 8; cmd[6] = flash_addr >> 16; cmd[7] = flash_addr >> 24;
		ret = ili_wr(cmd, 8, NULL, 0, false);
		if (ret < 0) {
			ipio_err("Failed to write data in ice mode, ret = %d\n", ret);
			ipio_err("Write %lu at %x failed\n", 0x83000000UL, 0x720d8);
		}
	}

	if (ili_ice_mode_write(0x720dc, copy_size, 4) < 0)
		ipio_err("Write %x at %x failed\n", copy_size, 0x720dc);
	if (ili_ice_mode_bit_mask_write(0x720dc, 0xf000000, 0) < 0)
		ipio_err("Write %lu at %x failed\n", 0xf000000UL, 0x720dc);
	if (ili_ice_mode_bit_mask_write(0x48084, 0x20000, 0x20000) < 0)
		ipio_err("Write %lu at %x failed\n", 0x20000UL, 0x48084);
	if (ili_ice_mode_bit_mask_write(0x720c0, 0xf0000, 0x10000) < 0)
		ipio_err("Write %lu at %x failed\n", 0xf0000UL, 0x720c0);
	if (ili_ice_mode_bit_mask_write(0x48004, 0x2010000, 0x2010000) < 0)
		ipio_err("Write %lu at %x failed\n", 0x2010000UL, 0x48004);
	if (ili_ice_mode_bit_mask_write(0x41013, 1, 1) < 0)
		ipio_err("Write %lu at %x failed\n", 1UL, 0x41013);
	if (ili_ice_mode_write(0x41010, 0xff, 1) < 0)
		ipio_err("Trigger DMA failed\n");

	for (retry = 30; retry > 0; retry--) {
		if (ili_ice_mode_read(0x48004, &stat, 4) < 0) {
			ipio_err("Read 0x%x error\n", 0x48004);
			continue;
		}
		ipio_debug("fw dma stat = %x\n", stat);
		if (stat & BIT(16))
			goto done;
		usleep_range(1000, 1000);
	}
	ipio_err("DMA fail: Regsiter = 0x%x Flash = 0x%x, Size = %d\n", reg_addr, flash_addr, copy_size);
done:
	if (ili_ice_mode_write(0x41000, 1, 1) < 0)
		ipio_err("Pull CS High failed\n");
}

/* ---- MP code ---- */
int ili_move_mp_code_flash(void)
{
	u8 info[16] = { 0 };
	u8 cmd[2];
	u32 flash_addr, mp_end, andes_size, mp_start, stat = 0;
	bool overlay;
	int ret, retry;

	cmd[0] = 0xfe;
	ret = ili_wr(cmd, 1, info, ilits->protocol->mp_info_len, true);
	ili_dump_data(info, 8, ilits->protocol->mp_info_len, 0, "MP overlay info");
	if (ret < 0) {
		ipio_err("Failed to write info cmd\n");
		return ret;
	}

	flash_addr = info[1] << 16 | info[2] << 8 | info[3];
	mp_end     = info[4] << 16 | info[5] << 8 | info[6];
	andes_size = info[7] << 16 | info[8] << 8 | info[9];
	mp_start   = info[10] << 16 | info[11] << 8 | info[12];
	overlay = info[0] == 0xfe && andes_size != 0 && mp_start != 0;
	ipio_info("MP info Overlay: Enable = %d, addr = 0x%x ~ 0x%x, flash addr = 0x%x, mp size = 0x%x\n",
		  overlay, mp_start, mp_end, flash_addr, andes_size);

	cmd[0] = (ilits->chip->core_ver >> 16) < 0x107 ? 0xf0 : 0xf2;
	cmd[1] = 0x01;
	ret = ili_wr(cmd, 2, NULL, 0, true);
	if (ret < 0)
		return ret;

	ilits->tp_mode = 0;
	ret = ili_ic_check_busy(20, 50, true);
	if (ret < 0)
		return ret;

	ilits->f_821 = 0;
	ret = ili_ice_mode_ctrl(true, false);
	if (!(ilits->cascade_mask & 0xe)) {
		ilits->f_821 = 1;
		if (ret < 0)
			return ret;
	} else {
		if (ret < 0)
			ipio_err("Failed to write ice mode\n");
		ilits->f_821 = 1;
	}

	if (overlay) {
		int mp_text = (mp_end - mp_start) + 1;

		ipio_info("MP andes init size = %d , MP text size = %d\n", andes_size, mp_text);
		dma_clear_reg_setting();
		ipio_info("[Move ANDES.INIT to DRAM]\n");
		dma_trigger_reg_setting(0, flash_addr, andes_size);
		dma_clear_reg_setting();
		ipio_info("[Move MP.TEXT to DRAM]\n");
		dma_trigger_reg_setting(mp_start, andes_size + flash_addr, mp_text);
		dma_clear_reg_setting();
	} else {
		ret = ili_ice_mode_write(0x41010, 0xff, 1);
		if (ret < 0)
			ipio_err("Trigger DMA failed\n");
		for (retry = 11; retry > 1; retry--) {
			ret = ili_ice_mode_read(0x48007, &stat, 4);
			if (ret < 0) {
				ipio_err("Read 0x%x error\n", 0x48007);
				continue;
			}
			ipio_debug("fw dma stat = 0x%x\n", stat);
			if (stat & BIT(1))
				goto dma_done;
			usleep_range(10000, 10000);
		}
		ipio_err("Polling DMA fail: Regsiter = 0x%X state = 0x%X\n", 0x48007, stat);
dma_done:
		if (ili_ice_mode_write(0x41000, 1, 1) < 0)
			ipio_err("Pull CS High failed\n");
	}

	ret = ili_reset_ctrl(1);
	if (ret < 0)
		ipio_err("IC whole reset without flash failed during moving mp code\n");
	if (ilits->cascade_mask & 0xe)
		atomic_set(&ilits->cascade_sync, 0);

	ret = ili_ice_mode_ctrl(false, false);
	if (ret < 0)
		return ret;

	ilits->tp_mode = 1;
	ret = ili_ic_check_busy(20, 50, true);
	if (ret < 0) {
		ipio_err("Check cdc timeout failed after moved mp code\n");
		return ret;
	}
	return 0;
}

int ili_move_mp_code_iram(void)
{
	ipio_info("Download MP code to iram\n");
	return ili_fw_upgrade_handler();
}

/* ---- proximity ---- */
int ili_proximity_near(int mode)
{
	int ret = 0;

	ilits->prox_near = 1;
	if (mode == 1) {
		ret = ili_ic_func_ctrl("sleep", 0);
		if (ret < 0)
			ipio_err("Write sleep in cmd failed\n");
	} else if (mode == 0) {
		ipio_info("DDI POWER OFF, do nothing\n");
	} else {
		ipio_err("Unknown mode (%d)\n", mode);
		ret = -EINVAL;
	}
	return ret;
}

int ili_proximity_far(int mode)
{
	u8 cmd[2];
	u8 type = 3;
	int ret = 0;

	if (!ilits->prox_near) {
		ipio_info("No proximity near event, break\n");
		return 0;
	}

	if (mode == 3) {
		cmd[0] = 0xf6; cmd[1] = 0x0a;
		ipio_info("write prepare gesture command 0xF6 0x0A\n");
		ret = ili_wr(cmd, 2, NULL, 0, true);
		if (ret < 0) {
			ipio_info("write prepare gesture command error\n");
		} else {
			ret = ili_set_tp_data_len(ilits->gesture_mode, true, &type);
			if (ret < 0)
				ipio_err("Switch to gesture mode failed during proximity far\n");
		}
	} else if (mode == 2) {
		int (*recover)(void) = (void *)ilits->esd_gesture;

		atomic_set(&ilits->esd_stat, 1);
		ipio_info("Doing gesture recovery\n");
		recover();
		atomic_set(&ilits->esd_stat, 0);
		ret = 0;
	} else {
		ipio_err("Unknown mode (%d)\n", mode);
		ret = -EINVAL;
	}
	ilits->prox_near = 0;
	return ret;
}

void ili_gesture_recovery(void)
{
	int (*recover)(void) = (void *)ilits->esd_gesture;

	atomic_set(&ilits->esd_stat, 1);
	ipio_info("Doing gesture recovery\n");
	recover();
	atomic_set(&ilits->esd_stat, 0);
}

/* ---- gesture ---- */
int ili_move_gesture_code_flash(u32 mode)
{
	u8 type = 3;

	ipio_info("Gesture mode = %d\n", mode);
	return ili_set_tp_data_len(mode, true, &type);
}

void ili_set_gesture_symbol(void)
{
	u8 cmd[8];

	/* wire format: f6 01 | 0a 08 <symbol lo> <symbol hi> <symbol ext> */
	cmd[0] = 0xf6; cmd[1] = 0x01;
	cmd[2] = 0x0a; cmd[3] = 0x08;
	cmd[4] = ilits->f_76c;
	cmd[5] = ilits->f_76d;
	cmd[6] = ilits->f_76e;
	ili_dump_data(cmd, 8, 7, 0, "Gesture symbol");

	if (ili_wr(cmd, 2, NULL, 0, true) < 0) {
		ipio_err("Write pre cmd failed\n");
		return;
	}
	if (ili_wr(cmd + 1, 6, NULL, 0, true) != 0) {
		ipio_err("Write gesture symbol fail\n");
		return;
	}
	if (debug_en) {
		u16 s = ilits->f_76c | ilits->f_76d << 8;

		ipio_info(" double_tap = %d\n", s & 1);
		ipio_info(" alphabet_line_2_top = %d\n", s >> 1 & 1);
		ipio_info(" alphabet_line_2_bottom = %d\n", s >> 2 & 1);
		ipio_info(" alphabet_line_2_left = %d\n", s >> 3 & 1);
		ipio_info(" alphabet_line_2_right = %d\n", s >> 4 & 1);
		ipio_info(" alphabet_w = %d\n", s >> 6 & 1);
		ipio_info(" alphabet_c = %d\n", s >> 7 & 1);
		ipio_info(" alphabet_E = %d\n", s >> 8 & 1);
		ipio_info(" alphabet_V = %d\n", s >> 9 & 1);
		ipio_info(" alphabet_O = %d\n", s >> 10 & 1);
		ipio_info(" alphabet_S = %d\n", s >> 11 & 1);
		ipio_info(" alphabet_Z = %d\n", s >> 12 & 1);
		ipio_info(" alphabet_V_down = %d\n", s >> 13 & 1);
		ipio_info(" alphabet_V_left = %d\n", s >> 14 & 1);
		ipio_info(" alphabet_V_right = %d\n", s >> 15);
		ipio_info(" alphabet_two_line_2_bottom= %d\n", ilits->f_76e & 1);
		ipio_info(" alphabet_F= %d\n", ilits->f_76e >> 1 & 1);
		ipio_info(" alphabet_AT= %d\n", ilits->f_76e >> 2 & 1);
	}
}

int ili_move_gesture_code_iram(u32 mode)
{
	u8 ready_cmd[3] = { 0x01, 0x0a, 0x00 };	/* 01 0a: read gesture ready flag */
	u8 type = 3;
	u8 cmd[2];
	u8 ready = 0;
	u8 prox_rec;
	int ret, retry;

	ready_cmd[0] = 0x01; ready_cmd[1] = 0x0a; ready_cmd[2] = 0x05;
	ipio_info("Gesture code loaded by %s\n", ilits->ges_by_driver ? "driver" : "firmware");

	if (!ilits->ges_by_driver)
		return ili_set_tp_data_len(mode, true, &type);

	cmd[0] = 0xf6; cmd[1] = 0x01;
	ret = ili_wr(cmd, 2, NULL, 0, false);
	if (ret < 0) {
		ipio_err("Write 0xF6,0x1 failed\n");
		return ret;
	}
	ret = ili_ic_func_ctrl("lpwg", 3);
	if (ret < 0) {
		ipio_err("write gesture flag failed\n");
		return ret;
	}
	ret = ili_set_tp_data_len(mode, true, &type);
	if (ret < 0) {
		ipio_err("Failed to set tp data length\n");
		return ret;
	}

	ili_irq_enable();
	cmd[0] = 0xf6; cmd[1] = 0x0a;
	ret = ili_wr(cmd, 2, NULL, 0, false);
	if (ret < 0) {
		ipio_err("Write 0xF6,0xA failed\n");
		return ret;
	}

	for (retry = 100; retry > 0; retry--) {
		ili_wr(ready_cmd, 3, &ready, 1, true);
		ipio_debug("gesture ready u8 = 0x%x\n", ready);
		if (ready == 0x91) {
			ipio_info("Ready to load gesture code\n");
			ili_irq_disable();

			prox_rec = ili_func_ctrl_rec_get("proximity");
			if (ilits->prox_mode == 1) {
				ili_func_ctrl_rec_set("proximity", 0);
				ipio_info("Doing gesture dynamic load code, Cannot reset %s CMD, rec_state %d \n",
					  "proximity", prox_rec);
				ret = ili_fw_upgrade_handler();
			} else {
				ret = ili_fw_upgrade_handler();
				prox_rec = 0;
			}
			if (ret < 0) {
				ipio_err("FW upgrade failed during moving code\n");
				return ret;
			}
			if (ilits->prox_mode == 1) {
				ili_func_ctrl_rec_set("proximity", prox_rec);
				ipio_info("Recovery %s rec_state %d \n", "proximity", prox_rec);
			}
			ret = ili_ic_func_ctrl("lpwg", 6);
			if (ilits->prox_mode == 1 && ilits->prox_face)
				ret = ili_ic_func_ctrl("lpwg", 0x21);
			if (ret < 0)
				ipio_err("write resume loader error");
			return ret;
		}
		udelay(5000);
	}

	ili_irq_disable();
	ipio_err("Gesture is not ready (0x%x), try to run its recovery\n", ready);
	ili_gesture_recovery();
	return 0;
}

void ili_gesture_fail_reason(u8 enable)
{
	u8 cmd[0x18];

	if (ili_ic_func_ctrl("knock_en", 8) < 0)
		ipio_err("set symbol failed");

	memset(cmd, 0, sizeof(cmd));
	cmd[0] = 0x01; cmd[1] = 0x0a; cmd[2] = 0x10; cmd[3] = enable;
	cmd[4] = 0xff; cmd[5] = 0xff;
	if (ili_wr(cmd, 6, NULL, 0, true) < 0)
		ipio_err("enable gesture fail reason failed");

	memset(cmd, 0xff, sizeof(cmd));
	cmd[0] = 0x01; cmd[1] = 0x0a; cmd[2] = 0x12; cmd[3] = 0x01;
	if (ili_wr(cmd, 0x18, NULL, 0, true) < 0)
		ipio_err("set gesture parameters failed");

	cmd[0] = 0x01; cmd[1] = 0x0a; cmd[2] = 0x11; cmd[3] = 0x01;
	if (ili_wr(cmd, 4, NULL, 0, true) < 0)
		ipio_err("get gesture parameters failed");
}

/* ---- ESD / gesture recovery ---- */
struct ili_ges_pwd {
	u32 addr, pwd, run, len;
};

static void ili_ges_pwd_get(struct ili_ges_pwd *p, bool iram)
{
	u32 core = ilits->chip->core_ver;

	if (core < 0x1040600) {
		p->pwd = 0xf38a94ef;
		p->run = (u32)-0x59836202;
		p->addr = (iram && core < 0x1040200) ? 0x25ff8 : 0x40054;
		p->len = 4;
	} else {
		p->pwd = 0xf38a;
		p->run = iram && ilits->ges_by_driver ? 0x5b92 : 0xa67c;
		p->addr = 0x4005c;
		p->len = 2;
	}
}

int ili_touch_esd_gesture_flash(void)
{
	struct ili_ges_pwd g;
	int (*ctrl)(bool, bool, int) = (void *)ilits->ctrl_hook;
	u8 type = 3;
	u32 v = 0;
	int ret, retry;

	ili_ges_pwd_get(&g, false);
	if (ilits->chip->core_ver >= 0x1040600)
		g.run = 0xa67c;

	if (ctrl(true, false, 2) < 0 && !(ilits->cascade_mask & 0xe)) {
		ipio_err("Enable ice mode failed during gesture recovery\n");
		return -1;
	}

	ipio_info("ESD Gesture PWD Addr = 0x%X, PWD = 0x%X, GES_RUN = 0%X, core_ver = 0x%X\n",
		  g.addr, g.pwd, g.run, ilits->chip->core_ver);

	ret = ili_ice_mode_write(g.addr, g.pwd, g.len);
	if (ret < 0) {
		ipio_err("write password failed\n");
		goto out;
	}

	ilits->tp_mode = 0;
	ret = ili_reset_ctrl(ilits->reset_mode);
	if (ret < 0) {
		ipio_err("TP Reset failed during gesture recovery\n");
		goto out;
	}

	if (ctrl(true, true, 2) < 0 && !(ilits->cascade_mask & 0xe)) {
		ipio_err("Enable ice mode failed during gesture recovery\n");
		goto out;
	}

	retry = 100;
	if (ilits->cascade_mask & 0xe) {
		do {
			if (ili_ice_mode_read(g.addr, &v, g.len) < 0) {
				ipio_err("Read Slave gesture answer error\n");
				ret = -1;
				goto out;
			}
			if (v == g.run) {
				udelay(5000);
				break;
			}
			ipio_info("ret = 0x%X, slave_answer = 0x%X\n", v, g.run);
			udelay(5000);
		} while (--retry);
	}
	do {
		if (ili_ice_mode_read(g.addr, &v, g.len) < 0) {
			ipio_err("Read Master gesture answer error\n");
			ret = -1;
			goto out;
		}
		if (v == g.run) {
			udelay(5000);
			if (retry > 0) {
				ipio_info("0x%X Enter gesture successfully\n", g.run);
				ret = 1;
				goto out;
			}
			break;
		}
		ipio_info("ret = 0x%X, slave_answer = 0x%X\n", v, g.run);
		udelay(5000);
	} while (--retry > 0);
	ipio_err("Enter gesture failed\n");
	ret = -1;

out:
	if (ctrl(false, true, 2) < 0)
		ipio_err("Disable ice mode failed during gesture recovery\n");
	if (ret >= 0) {
		ilits->tp_mode = 0xf;
		ili_set_tp_data_len(ilits->gesture_mode, false, &type);
	}
	if (ilits->prox_mode == 1 && ilits->prox_face) {
		ili_ic_func_ctrl("proximity", 1);
		ret = ili_ic_func_ctrl("lpwg", 0x21);
		if (ret < 0)
			ipio_err("Write func ctrl cmd failed\n");
	}
	return ret;
}

int ili_touch_esd_gesture_iram(void)
{
	struct ili_ges_pwd g;
	int (*ctrl)(bool, bool, int) = (void *)ilits->ctrl_hook;
	u8 type = 3;
	u32 v = 0;
	u8 prox_rec = 0;
	int ret, retry;

	ili_ges_pwd_get(&g, true);

	ipio_info("ESD Gesture PWD Addr = 0x%X, PWD = 0x%X, GES_RUN = 0x%X, core_ver = 0x%X\n",
		  g.addr, g.pwd, g.run, ilits->chip->core_ver);

	ctrl(true, false, 2);
	ret = ili_ice_mode_write(g.addr, g.pwd, g.len);
	if (ret < 0) {
		ipio_err("write password failed\n");
		goto fail;
	}

	if (ilits->prox_mode == 1) {
		prox_rec = ili_func_ctrl_rec_get("proximity");
		ili_func_ctrl_rec_set("proximity", 0);
		ipio_info("Doing gesture dynamic load code, Cannot reset %s CMD, rec_state %d \n", "proximity", prox_rec);
	}

	ilits->tp_mode = 0;
	ret = ili_fw_upgrade_handler();
	if (ret < 0) {
		ipio_err("FW upgrade failed during gesture recovery\n");
		goto fail;
	}

	if (ilits->info_from_hex || ilits->chip->core_ver > 0x10400ff)
		msleep(50);

	ret = ctrl(true, true, 2);
	if (ret < 0) {
		ipio_err("Enable ice mode failed during gesture recovery\n");
		goto fail;
	}

	retry = 100;
	if (ilits->cascade_mask & 0xe) {
		do {
			ipio_info("ili_mspi_read_slave_register\n");
			ili_mspi_read_slave_register(0x4005c, &v, 4);
			if (v == g.run) {
				udelay(5000);
				break;
			}
			ipio_info("ret = 0x%X, slave answer = 0x%X\n", v, g.run);
			udelay(5000);
		} while (--retry);
	}

	do {
		ret = ili_ice_mode_read(g.addr, &v, g.len);
		if (ret < 0) {
			ipio_err("Read gesture answer error\n");
			goto fail;
		}
		if (v == g.run) {
			udelay(5000);
			if (retry > 0) {
				bool by_driver = ilits->ges_by_driver;

				ipio_info("Enter gesture successfully\n");
				ret = ili_ice_mode_ctrl(false, true);
				if (ret < 0) {
					ipio_err("Disable ice mode failed during gesture recovery\n");
					goto fail;
				}
				ipio_info("Gesture code loaded by %s\n", by_driver ? "driver" : "firmware");
				ilits->tp_mode = 0xf;
				ili_set_tp_data_len(ilits->gesture_mode, false, &type);
				if (!by_driver)
					return ret;
				ret = ili_fw_upgrade_handler();
				if (ret < 0) {
					ipio_err("Failed to load code during gesture recovery\n");
					goto fail;
				}
				if (ilits->prox_mode == 1) {
					ili_func_ctrl_rec_set("proximity", prox_rec);
					ipio_info("Recovery %s rec_state %d \n", "proximity", prox_rec);
					ret = ili_ic_func_ctrl("lpwg", 6);
					if (ilits->prox_face) {
						ili_ic_func_ctrl("proximity", 1);
						ret = ili_ic_func_ctrl("lpwg", 0x21);
					}
				} else {
					ret = ili_ic_func_ctrl("lpwg", 6);
				}
				if (ret < 0) {
					ipio_err("write resume loader error");
					goto fail;
				}
				return ret;
			}
			break;
		}
		ipio_info("ret = 0x%X, answer = 0x%X\n", v, g.run);
		udelay(5000);
	} while (--retry > 0);

	ipio_err("Enter gesture failed\n");
	ret = -1;
fail:
	ilits->tp_mode = 0xf;
	ili_ice_mode_ctrl(false, true);
	return ret;
}
