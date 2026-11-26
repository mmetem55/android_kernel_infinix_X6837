// SPDX-License-Identifier: GPL-2.0
/*
 * ili_core.c -- core: init, reset control, workqueues, sleep handling, input devices,
 *               resume-by-DDI and firmware-upgrade thread entry.
 * Batch 2 of the ilitek_common.ko reconstruction (see ../NOTES.md, PROGRESS.md).
 *
 * Driver version string in the binary: "3.0.9.2.230412".
 */
#include <linux/kthread.h>
#include <linux/input/mt.h>
#include <linux/vmalloc.h>
#include <linux/power_supply.h>
#include "ilitek_v3.h"

static void ili_irq_wake_set(bool on);

#define ILI_DRIVER_VERSION	"3.0.9.2.230412"

struct workqueue_struct *resume_by_ddi_wq;
struct work_struct resume_by_ddi_work;

/* the stock `chip` object (static, filled in by ili_tddi_init) */

/* ------------------------------------------------------------------ */
/* Reset                                                              */
/* ------------------------------------------------------------------ */
/*
 * mode 0: whole reset, 1: whole reset without flash, 2: code reset, 3: hardware reset.
 * Afterwards the report data length is programmed again (ili_set_tp_data_len(0 = AP mode, ...)).
 */
int ili_reset_ctrl(int mode)
{
	u8 data = 3;
	int ret = 0;

	atomic_set(&ilits->tp_reset, 1);

	switch (mode) {
	case 0:
		ipio_info("TP IC whole RST\n");
		ret = ili_ic_whole_reset(false, true);
		if (ret < 0)
			ipio_err("IC whole reset failed\n");
		ilits->ice_wake_flag = true;
		ilits->ice_stat = 0;
		break;
	case 1:
		ipio_info("TP IC whole RST without flash\n");
		ret = ili_ic_whole_reset(false, false);
		if (ret < 0)
			ipio_err("IC whole reset without flash failed\n");
		ilits->ice_wake_flag = true;
		ilits->ice_stat = 0;
		break;
	case 2:
		ipio_info("TP IC Code RST \n");
		ret = ili_ic_code_reset(false);
		ilits->ice_wake_flag = false;
		if (ret < 0)
			ipio_err("IC Code reset failed\n");
		break;
	case 3:
		ipio_info("TP HW RST\n");
		ili_tp_reset();
		ilits->ice_wake_flag = true;
		ilits->ice_stat = 0;
		break;
	default:
		ipio_err("Unknown reset mode, %d\n", mode);
		ret = -EINVAL;
		break;
	}

	if (ili_set_tp_data_len(0, false, &data) < 0)
		ipio_err("Failed to set tp data length\n");

	atomic_set(&ilits->tp_reset, 0);
	return ret;
}

/* the "cascade" variants run the same reset and then clear the cascade sync state */
int ili_cascade_reset_ctrl(int mode)
{
	int ret = ili_reset_ctrl(mode);

	if (ret < 0) {
		ipio_err("TP Reset failed during init\n");
		ret = -118;				/* 0xffffff8a in the binary */
	}
	if (mode == 2 && ili_ice_mode_ctrl(false, false) < 0)
		ipio_err("Failed to write ice mode\n");
	atomic_set(&ilits->cascade_sync, 0);
	ipio_debug("Set atomic sync stat = %d\n", atomic_read(&ilits->cascade_sync));
	return ret;
}

/* common "reset the IC the way the current mode asks for" used by switch/resume paths */
static int ili_do_mode_reset(int reset_mode, const char *who)
{
	int ret;

	if (!(ilits->cascade_mask & 0xe))
		return ili_reset_ctrl(reset_mode);

	ret = ili_reset_ctrl(reset_mode);
	if (ret < 0)
		ipio_err("TP Reset failed during init\n");
	if (reset_mode == 2 && ili_ice_mode_ctrl(false, false) < 0)
		ipio_err("Failed to write ice mode\n");
	atomic_set(&ilits->cascade_sync, 0);
	ipio_debug("Set atomic sync stat = %d\n", atomic_read(&ilits->cascade_sync));
	if (ret < 0)
		ipio_err("TP Cascade Reset failed during %s\n", who);
	return ret;
}

/* ------------------------------------------------------------------ */
/* ESD / battery workqueues                                           */
/* ------------------------------------------------------------------ */
/*
 * NOTE (battery/charger polling): ilits->wq_bat_enable is 0 by default (as in the stock driver), so
 * ilitek_tddi_wq_bat_check() never runs and the charger state is not sent to the IC ("plug" func ctrl).
 * The check itself reads power_supply "battery" now.  Setting wq_bat_enable = 1 would also switch on the
 * ESD work below (type 0 tests "esd_enable || wq_bat_enable"), so decouple the two before enabling it.
 */
int ili_wq_ctrl(int type, int enable)
{
	if (type == 1) {		/* battery check */
		if (!ilits->wq_bat_enable)
			return 0;
		if (!bat_wq) {
			ipio_err("WQ BAT is null\n");
			return 0;
		}
		ilits->wq_bat_on = enable != 0;
		if (enable == 1) {
			ipio_debug("execute bat check\n");
			if (!queue_delayed_work(bat_wq, &bat_work, 500))
				ipio_debug("bat check was already on queue\n");
		} else {
			cancel_delayed_work_sync(&bat_work);
			flush_workqueue(bat_wq);
			ipio_debug("cancel bat wq\n");
		}
	} else if (type == 0) {		/* esd check */
		if (!ilits->esd_enable && !ilits->wq_bat_enable)
			return 0;
		if (!esd_wq) {
			ipio_err("wq esd is null\n");
			return 0;
		}
		ilits->wq_esd_on = enable != 0;
		if (enable == 1) {
			ipio_debug("execute esd check\n");
			if (!queue_delayed_work(esd_wq, &esd_work, 1000))
				ipio_debug("esd check was already on queue\n");
		} else {
			cancel_delayed_work_sync(&esd_work);
			flush_workqueue(esd_wq);
			ipio_debug("cancel esd wq\n");
		}
	} else {
		ipio_err("Unknown WQ type, %d\n", type);
	}
	return 0;
}

/* 0x82 read with the SPI hook; -2 (-ENOENT-like) means the bus stopped answering */
int ili_wq_esd_spi_check(void)
{
	u8 tx = 0x82, rx = 0;
	int ret;
	int (*spi_rw)(struct spi_device *, const void *, unsigned, void *, unsigned) =
		(void *)ilits->spi_write_then_read;

	ret = spi_rw(ilits->spi, &tx, 1, &rx, 1);
	ipio_debug("spi esd check = 0x%x\n", ret);
	if (ret == -2) {
		ipio_err("ret = 0x%x\n", ret);
		return -1;
	}
	return 0;
}

static void ili_spi_recovery(void)
{
	atomic_set(&ilits->esd_stat, 1);
	ipio_info("Doing spi recovery\n");
	if (ili_fw_upgrade_handler() < 0)
		ipio_err("FW upgrade failed\n");
	atomic_set(&ilits->esd_stat, 0);
}

static void ilitek_tddi_wq_esd_check(struct work_struct *work)
{
	int (*esd_check)(void) = (void *)ilits->esd_check;

	if (mutex_is_locked(&ilits->touch_mutex)) {
		ipio_info("touch is locked, ignore\n");
		return;
	}
	mutex_lock(&ilits->touch_mutex);
	if (esd_check() < 0) {
		ipio_err("SPI ACK failed, doing spi recovery\n");
		ili_spi_recovery();
	}
	mutex_unlock(&ilits->touch_mutex);
	complete_all(&ilits->esd_done);
	ili_wq_ctrl(0, 1);
}

static void ilitek_tddi_wq_bat_check(struct work_struct *work)
{
	static int charge_mode;
	char status[20] = { 0 };
	static const char * const names[] = { "Unknown", "Charging", "Discharging", "Not charging", "Full" };
	struct power_supply *psy;
	union power_supply_propval val;

	/*
	 * The stock driver tries to read /sys/class/power_supply/battery/status, which does not work on
	 * GKI ("Read power status failed" and an empty string), so it always ends up in "not charging".
	 * Here the status comes from the power_supply core.
	 */
	psy = power_supply_get_by_name("battery");
	if (psy && !power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &val) &&
	    val.intval >= 0 && val.intval < ARRAY_SIZE(names))
		strscpy(status, names[val.intval], sizeof(status));
	else
		ipio_err("Read power status failed\n");
	if (psy)
		power_supply_put(psy);
	ipio_debug("Batter Status: %s\n", status);

	if (strstr(status, "Charging") || strstr(status, "Full") || strstr(status, "Fully charged")) {
		if (charge_mode != 1) {
			ipio_debug("Charging mode\n");
			if (ili_ic_func_ctrl("plug", 0) < 0)
				ipio_err("Write plug in failed\n");
			charge_mode = 1;
		}
	} else if (charge_mode != 2) {
		ipio_debug("Not charging mode\n");
		if (ili_ic_func_ctrl("plug", 1) < 0)
			ipio_err("Write plug out failed\n");
		charge_mode = 2;
	}
	ili_wq_ctrl(1, 1);
}

/* ------------------------------------------------------------------ */
/* Touch release                                                      */
/* ------------------------------------------------------------------ */
void ili_touch_release_all_point(void)
{
	int i;

	ipio_debug("Touch Release All\n");
	for (i = 0; i < 5; i++) {
		if (!ilits->finger_num)
			ipio_info("Touch Release[resolution_multiples:%d]: id = %d, x = %d, y = %d\n",
				  0, i, 0, 0);
		input_event(ilits->input, EV_ABS, ABS_MT_TRACKING_ID, i);
		input_mt_report_slot_state(ilits->input, MT_TOOL_FINGER, false);
	}
	input_event(ilits->input, EV_KEY, BTN_TOUCH, 0);
	input_event(ilits->input, EV_KEY, BTN_TOOL_FINGER, 0);
	input_event(ilits->input, EV_SYN, SYN_REPORT, 0);
}

/* ------------------------------------------------------------------ */
/* TP mode switch                                                     */
/* ------------------------------------------------------------------ */
int ili_switch_tp_mode(u32 mode)
{
	int ret = 0;
	int (*move_gesture_code)(u32) = (void *)ilits->gesture_move_code;
	int (*move_mp_code)(void) = (void *)ilits->mp_move_code;
	u8 data = 3;
	int dbg = ilits->tp_data_fmt;

	mode &= 0xff;
	atomic_set(&ilits->tp_sw_mode, 1);
	ilits->tp_mode = mode;

	switch (mode) {
	case 0xf:
		ipio_info("Switch to Gesture mode\n");
		ilits->irq_timer = 600;
		ret = move_gesture_code(ilits->gesture_mode);
		if (ret < 0)
			ipio_err("Move gesture code failed\n");
		if (dbg == 1) {
			ipio_info("Enable gesture debug func\n");
			ili_set_tp_data_len(7, false, &data);
		}
		break;
	case 1:
		ipio_info("Switch to Test mode\n");
		ilits->irq_timer = 5000;
		ret = move_mp_code();
		if (ret < 0)
			ipio_err("Move mp code failed\n");
		break;
	case 0:
		ipio_info("Switch to AP mode\n");
		ilits->irq_timer = 600;
		if (ilits->fw_update_flash == 1) {
			ret = ili_fw_upgrade_handler();
			if (ret < 0)
				ipio_err("FW upgrade failed\n");
		} else {
			ret = ili_do_mode_reset(ilits->reset_mode, "ili_switch_tp_mode");
			if (ret < 0)
				ipio_err("TP Reset failed\n");
		}
		ret = ret < 0 ? ret : 0;
		break;
	default:
		ipio_err("Unknown TP mode: %x\n", mode);
		ret = -1;
		break;
	}

	if (ret < 0)
		ipio_err("Switch TP mode (%d) failed \n", mode);
	ipio_debug("Actual TP mode = %d\n", ilits->tp_mode);
	atomic_set(&ilits->tp_sw_mode, 0);
	return ret;
}

/* ------------------------------------------------------------------ */
/* Sleep (suspend / resume) handling: mode 0 = suspend, 1 = deep/gesture suspend, 2 = resume */
/* ------------------------------------------------------------------ */
int ili_sleep_handler(int mode)
{
	bool old_fw;
	int ret = 0;

	mutex_lock(&ilits->touch_mutex);
	atomic_set(&ilits->tp_sleep, 1);

	if (atomic_read(&ilits->fw_stat) || atomic_read(&ilits->mp_stat)) {
		ipio_info("fw upgrade or mp still running, ignore sleep requst\n");
		goto out;
	}

	ili_wq_ctrl(0, 0);
	ili_wq_ctrl(1, 0);
	ili_irq_disable();
	ipio_info("Sleep Mode = %d\n", mode);

	old_fw = ilits->core_ver_override ? true :
		 *(u32 *)((char *)ilits->chip + 0x38) < 0x1040300;

	/* ask tran_touch whether gesture wake-up is armed (ts->ops->gesture_status) */
	ilits->gesture_on = ili_tran_gesture_armed() != 0;

	if (mode == 2) {
		ili_wq_ctrl(0, 1);
		ili_wq_ctrl(1, 1);
		ili_irq_enable();
		goto out;
	}

	if (mode != 0 && mode != 1) {
		ipio_err("Unknown sleep mode, %d\n", mode);
		ret = -EINVAL;
		ili_touch_release_all_point();
		goto out;
	}

	ipio_info("TP %s suspend start\n", mode == 1 ? (ilits->gesture_on ? "gesture" : "deep") : "");
	ilits->suspended_by_ddi = true;
	ilits->power_status = false;

	if (old_fw) {
		if (ili_ic_func_ctrl("sense", 0) < 0)
			ipio_err("Write sense stop cmd failed\n");
		if (ili_ic_check_busy(0x32, 0x14, true) < 0)
			ipio_err("Check busy timeout during %ssuspend\n", mode == 1 ? "deep " : "");
	}

	if (!ilits->gesture_on && ilits->prox_mode != 1) {
		if (ili_ic_func_ctrl("sleep", mode == 1 ? 3 : 0) < 0)
			ipio_err("Write %ssleep in cmd failed\n", mode == 1 ? "deep " : "");
	} else {
		ili_switch_tp_mode(0xf);
		ili_irq_wake_set(true);
		ili_irq_enable();
	}
	ipio_info("TP %s suspend end\n", mode == 1 ? (ilits->gesture_on ? "gesture" : "deep") : "");
	ili_touch_release_all_point();

out:
	atomic_set(&ilits->tp_sleep, 0);
	mutex_unlock(&ilits->touch_mutex);
	return ret;
}

/* irq_set_irq_wake() must stay balanced: a quick off/on makes resume run twice (WARN "Unbalanced IRQ wake disable") */
static bool ili_irq_wake_on;

static void ili_irq_wake_set(bool on)
{
	if (on == ili_irq_wake_on)
		return;
	if (!irq_set_irq_wake(ilits->irq_num, on))
		ili_irq_wake_on = on;
}

/* ------------------------------------------------------------------ */
/* Resume called by the DDI (panel prepare -> tran_touch cmd 0x3ea)   */
/* ------------------------------------------------------------------ */
void ilitek_resume_by_ddi_work(struct work_struct *work)
{
	int ret = 0;

	mutex_lock(&ilits->touch_mutex);
	if (ilits->gesture_on)
		ili_irq_wake_set(false);

	ilits->tp_mode = 0;
	if (ilits->fw_update_flash == 1) {
		ili_fw_upgrade_handler();
	} else {
		ret = ili_do_mode_reset(ilits->reset_mode, "ili_resume_by_ddi_work");
		if (ret < 0)
			ipio_err("TP Reset failed during resume by ddi work\n");
	}

	if (ili_ic_func_ctrl("edge_palm", ili_tran_edge_state()) < 0)
		ipio_err("Write edge_palm failed\n");
	if (ili_ic_func_ctrl("game_mode", ili_tran_game_state() == 0) < 0)
		ipio_err("Write game_mode cmd failed\n");

	ili_irq_enable();
	ipio_info("TP resume end by wq\n");
	ili_wq_ctrl(0, 1);
	ili_wq_ctrl(1, 1);
	mutex_unlock(&ilits->touch_mutex);
}

void ili_resume_by_ddi(void)
{
	if (!resume_by_ddi_wq) {
		ipio_info("resume_by_ddi_wq is null\n");
		return;
	}

	mutex_lock(&ilits->touch_mutex);
	ipio_info("TP resume start called by ddi\n");
	ilits->suspended_by_ddi = false;
	ilits->report = true;

	if (ilits->fw_update_flash == 1) {
		if (!ilits->prox_mode) {
			atomic_set(&ilits->tp_reset, 1);
			ili_do_mode_reset(ilits->reset_mode, "ili_resume_by_ddi");
			ili_ice_mode_ctrl(true, false);
			ilits->ice_wake_flag = true;
			usleep_range(5000, 5550);
		}
		queue_work(resume_by_ddi_wq, &resume_by_ddi_work);
	} else {
		/* flash-less resume path: reset now and replay the cached function controls */
		if (ilits->gesture_on)
			ili_irq_wake_set(false);
		ilits->tp_mode = 0;
		if (ili_do_mode_reset(ilits->reset_mode, "ili_resume_by_ddi") < 0)
			ipio_err("TP Reset failed during resume by ddi\n");
		ili_ic_func_ctrl_reset();		/* replays the cached func_ctrl entries (ili_ic.c) */
		ipio_info("TP resume end by ddi\n");
	}
	mutex_unlock(&ilits->touch_mutex);
}

/* ------------------------------------------------------------------ */
/* Firmware upgrade thread entry (the upgrade itself lives in ili_fw.c, batch 7) */
/* ------------------------------------------------------------------ */
int ili_fw_upgrade_handler(void)
{
	int ret;

	atomic_set(&ilits->fw_stat, 1);
	ilits->fw_upgrade_status = 0;
	ret = ili_fw_upgrade(ilits->fw_upgrade_mode);
	if (ret == 0) {
		ipio_info("FW upgrade pass\n");
		ilits->fw_upgrade_status = 100;
	} else {
		ipio_info("FW upgrade fail\n");
		ilits->fw_upgrade_status = -1;
	}

	if (!ilits->input_registered) {
		ilits->input_registered = true;
		ipio_info("Registre touch to input subsystem\n");
		ili_input_register();
		if (!ilits->pen_type)
			ili_input_pen_register();
		ili_wq_ctrl(0, 1);
		ili_wq_ctrl(1, 1);
	}
	atomic_set(&ilits->fw_stat, 0);
	return ret;
}

static int ili_fw_upgrade_thread(void *data)
{
	return ili_fw_upgrade_handler();
}

/* ------------------------------------------------------------------ */
/* Input devices                                                      */
/* ------------------------------------------------------------------ */
int ili_input_register(void)
{
	int ret;

	ipio_info("\n");
	ilits->input = input_allocate_device();
	if (IS_ERR_OR_NULL(ilits->input)) {
		ipio_err("Failed to allocate touch input device\n");
		input_free_device(ilits->input);
		return -ENOMEM;
	}
	ili_tran_set_input(ilits->input);		/* ili7807_controller.input_dev */

	/* stock: name = hwif->name ("mtk-tpd") so /vendor/usr/keylayout/mtk-tpd.kl
	 * (key 183 WAKEUP) applies to the double-tap KEY_F13; phys = bus_name */
	ilits->input->name = ilits->hwif->name;
	ilits->input->phys = ilits->bus_name;
	ilits->input->dev.parent = ilits->dev;
	ilits->input->id.bustype = BUS_SPI;
	set_bit(INPUT_PROP_DIRECT, ilits->input->propbit);
	set_bit(EV_ABS, ilits->input->evbit);
	set_bit(EV_KEY, ilits->input->evbit);
	set_bit(EV_SYN, ilits->input->evbit);
	set_bit(BTN_TOUCH, ilits->input->keybit);
	set_bit(BTN_TOOL_FINGER, ilits->input->keybit);

	input_set_abs_params(ilits->input, ABS_MT_POSITION_X, 0, ilits->panel_w - 1, 0, 0);
	input_set_abs_params(ilits->input, ABS_MT_POSITION_Y, 0, ilits->panel_h - 1, 0, 0);
	input_set_abs_params(ilits->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ilits->input, ABS_MT_WIDTH_MAJOR, 0, 255, 0, 0);	/* stock: code 0x32, not PRESSURE */
	input_mt_init_slots(ilits->input, 5, INPUT_MT_DIRECT);

	/* gesture / wake keys */
	input_set_capability(ilits->input, EV_KEY, KEY_F13);
	input_set_capability(ilits->input, EV_KEY, KEY_POWER);
	input_set_capability(ilits->input, EV_KEY, KEY_UP);
	input_set_capability(ilits->input, EV_KEY, KEY_DOWN);
	input_set_capability(ilits->input, EV_KEY, KEY_LEFT);
	input_set_capability(ilits->input, EV_KEY, KEY_RIGHT);
	input_set_capability(ilits->input, EV_KEY, KEY_O);
	input_set_capability(ilits->input, EV_KEY, KEY_E);
	input_set_capability(ilits->input, EV_KEY, KEY_M);
	input_set_capability(ilits->input, EV_KEY, KEY_W);
	input_set_capability(ilits->input, EV_KEY, KEY_S);
	input_set_capability(ilits->input, EV_KEY, KEY_V);
	input_set_capability(ilits->input, EV_KEY, KEY_Z);
	input_set_capability(ilits->input, EV_KEY, KEY_C);
	input_set_capability(ilits->input, EV_KEY, KEY_F);

	ret = input_register_device(ilits->input);
	if (ret < 0) {
		ipio_err("Failed to register touch input device\n");
		input_unregister_device(ilits->input);
		input_free_device(ilits->input);
		return ret;
	}
	return 0;
}

int ili_input_pen_register(void)
{
	int ret;

	ilits->pen_input = input_allocate_device();
	if (IS_ERR_OR_NULL(ilits->pen_input)) {
		ipio_err("Failed to allocate touch input device\n");
		input_free_device(ilits->pen_input);
		return -ENOMEM;
	}

	ilits->pen_input->name = "ILITEK_PEN";
	ilits->pen_input->dev.parent = ilits->dev;
	ilits->pen_input->id.bustype = BUS_SPI;
	set_bit(INPUT_PROP_DIRECT, ilits->pen_input->propbit);
	set_bit(EV_ABS, ilits->pen_input->evbit);
	set_bit(EV_KEY, ilits->pen_input->evbit);
	set_bit(EV_SYN, ilits->pen_input->evbit);
	set_bit(BTN_TOUCH, ilits->pen_input->keybit);
	set_bit(BTN_TOOL_PEN, ilits->pen_input->keybit);
	set_bit(BTN_STYLUS, ilits->pen_input->keybit);
	set_bit(BTN_STYLUS2, ilits->pen_input->keybit);

	input_set_abs_params(ilits->pen_input, ABS_X, 0, ilits->panel_w, 0, 0);
	input_set_abs_params(ilits->pen_input, ABS_Y, 0, ilits->panel_h, 0, 0);
	input_set_abs_params(ilits->pen_input, ABS_PRESSURE, 0, 0xfff, 0, 0);
	input_set_abs_params(ilits->pen_input, ABS_TILT_X, -60, 60, 0, 0);
	input_set_abs_params(ilits->pen_input, ABS_TILT_Y, -60, 60, 0, 0);
	input_set_abs_params(ilits->pen_input, ABS_DISTANCE, 0, 1, 0, 0);

	ret = input_register_device(ilits->pen_input);
	if (ret < 0) {
		ipio_err("Failed to register touch input device\n");
		input_unregister_device(ilits->pen_input);
		input_free_device(ilits->pen_input);
	}
	ipio_info("Input Pen device for Single Touch\n");
	ipio_debug("Input pen Register.\n");
	return ret;
}

/* ------------------------------------------------------------------ */
/* Driver init (called from the plat probe)                           */
/* ------------------------------------------------------------------ */
/* ili_update_tp_module_info(): this build only knows the default module ("DEF") */
static int ili_update_tp_module_info(void)
{
	char *fw = vmalloc(0x1e), *ini = vmalloc(0x1e);
	u32 id = ili_tran_supplier_id();

	if (!fw || !ini)
		TPD_ERROR("request mem failed!\n");
	ipio_err("Couldn't find any tp modules, applying default settings\n");

	ilits->module_name = "DEF";
	ilits->sd_fw_path = "/sdcard/ILITEK_FW";
	sprintf(fw, "%s_0%d.bin", "ilitek_ts_fw", id);
	ilits->fw_name = fw;
	ilits->sd_ini_path = "/sdcard/mp.ini";
	sprintf(ini, "%s_0%d.ini", "mp", id);
	ilits->fw_def = NULL;			/* &CTPM_FW_DEF (248-byte default descriptor) */
	ilits->ini_name = ini;
	ilits->fw_size = 0x20040;
	ipio_info("Found %s module: ini path = %s, fw path = (%s, %s, %d)\n", ilits->module_name,
		  ilits->sd_ini_path, ilits->sd_fw_path, ilits->fw_name, ilits->fw_size);
	return 0;
}

int ili_tddi_init(void)
{
	struct task_struct *fw_boot_thread;

	ipio_info("driver version = %s\n", ILI_DRIVER_VERSION);

	mutex_init(&ilits->touch_mutex);
	mutex_init(&ilits->debug_mutex);
	mutex_init(&ilits->debug_read_mutex);
	init_waitqueue_head(&ilits->inq);
	spin_lock_init(&ilits->irq_spin);
	init_completion(&ilits->esd_done);
	atomic_set(&ilits->cascade_sync, 0);
	atomic_set(&ilits->tp_reset, 0);
	atomic_set(&ilits->fw_stat, 0);
	atomic_set(&ilits->mp_stat, 0);
	atomic_set(&ilits->tp_sleep, 0);
	atomic_set(&ilits->cmd_int_check, 0);
	atomic_set(&ilits->esd_stat, 0);
	atomic_set(&ilits->tp_sw_mode, 0);
	atomic_set(&ilits->ignore_report, 0);

	ili_ic_init();

	esd_wq = alloc_workqueue("esd_check", WQ_MEM_RECLAIM, 0);
	bat_wq = alloc_workqueue("bat_check", WQ_MEM_RECLAIM, 0);
	WARN_ON(!esd_wq);
	WARN_ON(!bat_wq);
	INIT_DELAYED_WORK(&esd_work, ilitek_tddi_wq_esd_check);
	INIT_DELAYED_WORK(&bat_work, ilitek_tddi_wq_bat_check);

	resume_by_ddi_wq = create_singlethread_workqueue("resume_by_ddi_wq");
	WARN_ON(!resume_by_ddi_wq);
	INIT_WORK(&resume_by_ddi_work, ilitek_resume_by_ddi_work);

	if (ili_reset_ctrl(ilits->reset_mode) < 0)
		ipio_err("TP Reset failed during init\n");

	ilits->tp_data_fmt = 0;
	ilits->input_registered = false;

	if (ili_ice_mode_ctrl(true, false) < 0)
		ipio_err("Failed to enable ice mode during ili_tddi_init\n");

	if (ili_ic_dummy_check() < 0) {
		ipio_err("Not found ilitek chip\n");
		return -ENODEV;
	}
	if (ili_ic_get_info() < 0)
		ipio_err("Chip info is incorrect\n");

	ili_update_tp_module_info();
	ilits->fw_upgrade_status = 0;
	ili_node_init();

	fw_boot_thread = kthread_run(ili_fw_upgrade_thread, NULL, "ili_fw_boot");
	if (IS_ERR(fw_boot_thread))
		ipio_err("Failed to create fw upgrade thread\n");

	ilits->ws = wakeup_source_register(ilits->dev, "ili_wakelock");
	if (!ilits->ws)
		ipio_err("wakeup source request failed\n");
	return 0;
}

/*
 * Select the report format of the firmware and program the packet length used by the ISR.
 * format: 0 demo, 1 debug, 2 .. 7 (raw/gesture/...), 8/9 debug-lite single/double, 10 debug-lite area
 * ice:    also program the gesture/lpwg state (set while entering gesture mode)
 * type:   data type byte (and for format 10 the 5 byte area descriptor)
 */
int ili_set_tp_data_len(int format, bool ice, u8 *type)
{
	int tp_mode = ilits->tp_mode;
	u8 cust_off = ilits->customer_type_off;
	u32 fmt_mode = (ilits->f_76f | ilits->f_770 << 8) >> 8 & 7;
	u32 cust = (ilits->f_76f | ilits->f_770 << 8) >> 11 & 0x1f;
	int len, term_a, ret = 0;
	u8 dtype, sub = 1, mode_val = 0;
	u8 cmd[11] = { 0 };
	bool new_proto = (ilits->chip->core_ver >> 16) >= 0x107;

	if (!type) {
		ipio_info("Data Type is Null, Set Single data type\n");
		dtype = 3;
	} else {
		dtype = *type;
		ipio_info("Set data type = 0x%X \n", dtype);
	}

	/* default lengths for the selected resolution mode / customer type */
	if (fmt_mode == 0 && cust == cust_off) {
		len = ilits->pen_type ? 0x2b : 0x3e;
		term_a = 0xaa;
	} else if (fmt_mode == 0) {
		len = 0x70;
		term_a = 0xaa;
	} else if (fmt_mode == 1 && cust == cust_off) {
		len = 0x48;
		term_a = 0xdd;
	} else if (fmt_mode == 1) {
		len = 0x7a;
		term_a = 0xdd;
	} else {
		len = 0;
		term_a = 0;
	}

	if (format > 10) {
		ipio_err("Unknow TP data format\n");
		return -1;
	}

	switch (format) {
	case 0:
		if (!ilits->pen_type) {
			len += 0x18;
			ilits->pen_mode_690 = 0;
			ilits->touch_num = 6;
		}
		mode_val = 0;
		break;
	case 1:
	case 7: {
		int sum, add, base;
		u32 extra = fmt_mode == 1 ? 0x2d : 0;

		if (fmt_mode == 0)
			extra = 0x23;
		if (!ilits->pen_type) {
			sum = (ilits->stx + ilits->xch_num * ilits->ych_num + ilits->srx) * 2;
			ilits->touch_num = 6;
			ilits->pen_mode_690 = 0;
			ilits->f_658 = sum + 4;
			if (dtype == 8) {
				ilits->pen_data_mode = 2;
				add = (ilits->pen_info & 0xff) * ilits->xch_num + (ilits->pen_info >> 8 & 0xff) * ilits->ych_num;
			} else {
				ilits->pen_data_mode = 1;
				add = (ilits->pen_info >> 24) * ilits->ych_num + (ilits->pen_info >> 16 & 0xff) * ilits->xch_num;
			}
			base = sum + add * 4 + 0x30;
		} else {
			base = (ilits->stx + ilits->xch_num * ilits->ych_num + ilits->srx) * 2 + 0x14;
		}
		base += extra;
		if (cust != cust_off)
			base += 0x32;
		if (format == 1)
			len = ilits->f_65d ? base + 1 : 0xffd;
		else
			len = base + 1;
		mode_val = 2;
		break;
	}
	case 2:
		len += 0x11;
		mode_val = 4;
		break;
	case 3:
		if (ilits->gesture_demo_en == 1)
			len = ilits->gesture_mode == 4 ? term_a + 4 : len + 4;
		else
			len = ilits->gesture_mode == 4 ? term_a : 8;
		ipio_info("Gesture demo mode control = %d\n", ilits->gesture_demo_en);
		ili_ic_func_ctrl("gesture_demo_en", ilits->gesture_demo_en);
		ipio_info("knock_en setting\n");
		ili_ic_func_ctrl("knock_en", 8);
		mode_val = 0;
		break;
	case 4:
		len = term_a;
		mode_val = 2;
		break;
	case 5:
		len = 8;
		mode_val = 1;
		break;
	case 6:
		mode_val = 2;
		break;
	case 8:
	case 9:
	case 10: {
		u8 area[5] = { 0 };

		sub = format == 9 ? 2 : 1;
		if (format == 10) {
			if (!type) {
				ipio_err("DATA_FORMAT_DEBUG_LITE_AREA error cmd\n");
				return -1;
			}
			sub = 3;
			if (!new_proto)
				memcpy(area, type, 4);		/* lands in bytes 3..6 of the command */
			else {
				memcpy(area, type + 1, 4);
				dtype = *type;
			}
		}
		memset(cmd, 0, sizeof(cmd));
		if (!new_proto) {
			cmd[0] = 0xf0; cmd[1] = 0x05; cmd[2] = sub;
			if (format == 10)
				memcpy(&cmd[3], type, 4);
			ret = ili_wr(cmd, 10, NULL, 0, true);
		} else {
			cmd[0] = 0xf2; cmd[1] = 0x05; cmd[2] = dtype; cmd[3] = sub;
			if (format == 10)
				memcpy(&cmd[4], area, 4);
			ret = ili_wr(cmd, 11, NULL, 0, true);
		}
		if (ret < 0 && !atomic_read(&ilits->fw_stat) && !atomic_read(&ilits->tp_sw_mode)) {
			ipio_err("switch to format %d failed\n", format);
			ili_switch_tp_mode(0);
		}
		len = 0xffd;
		goto done;
	}
	}

	if (!atomic_read(&ilits->tp_reset) &&
	    (tp_mode == 0 || (format < 8 && ((1 << format) & 0xc1)))) {
		if (!new_proto) {
			cmd[0] = 0xf0; cmd[1] = mode_val;
			ret = ili_wr(cmd, 2, NULL, 0, true);
		} else {
			cmd[0] = 0xf2; cmd[1] = mode_val; cmd[2] = dtype;
			ret = ili_wr(cmd, 3, NULL, 0, true);
		}
		if (ret < 0 && !atomic_read(&ilits->fw_stat) && !atomic_read(&ilits->tp_sw_mode)) {
			ipio_err("switch to format %d failed\n", format);
			ili_switch_tp_mode(0);
		}
	} else if (tp_mode == 0xf) {
		ili_set_gesture_symbol();
		if (ice) {
			if (!ilits->prox_face) {
				if (ilits->prox_mode == 1) {
					ilits->f_822 = 1;
					ret = ili_ic_func_ctrl("proximity", 0);
					if (ret < 0)
						ipio_err("Write proximity cmd failed\n");
				}
				ret = ili_ic_func_ctrl("lpwg", mode_val);
			} else {
				ret = ili_ic_func_ctrl("lpwg", 0x20);
				if (!ilits->ges_by_driver)
					ret = ili_ic_func_ctrl("lpwg", 0x21);
			}
			if (ret < 0)
				ipio_err("write gesture mode failed\n");
		} else {
			ret = 0;
		}
	} else {
		ret = 0;
	}

done:
	ilits->tp_data_fmt = format;
	ilits->tp_data_len = len;
	ipio_info("TP mode = %d, format = %d, len = %d\n", tp_mode, format, len);
	if (!ilits->pen_type)
		ipio_info("Pen Type = 0x%X, Max Touch Num = %d, Pen Data Mode = %d\n",
			  ilits->pen_mode_690, ilits->touch_num, ilits->pen_data_mode);
	return ret;
}
