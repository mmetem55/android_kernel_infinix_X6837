// SPDX-License-Identifier: GPL-2.0
/*
 * ilitek_transsion_glue.c -- tran_touch glue of ilitek_common.ko (ILITEK TDDI v3.0.9.2.230412)
 *
 * Reverse-engineered from ilitek_common.ko (depends: tran_touch).  Plugs the ILITEK core into
 * tran_touch: controller/ops tables, gesture map, set_ts_mode, versions, selftest, init/exit.
 * Supports ILI77600A and ILI7807S TDDI panels (see support_list).
 */
#include "ilitek_v3.h"

#define TPD_FUNC_ENTER()	printk("[tran_touch]++++++++++%s: In(%d)++++++++++\n", __func__, __LINE__)
#define TPD_FUNC_EXIT()		printk("[tran_touch]----------%s: Exit(%d)----------\n", __func__, __LINE__)

/* ---- tran_touch interface (identical to the one in focaltech_transsion_glue.c) ---- */
struct tran_ts;

struct tran_controller_ops {
	int  (*init)(void);			/* 0x00 ili_ts_spi_init */
	void (*suspend)(int arg);		/* 0x08 */
	void (*resume)(int arg);		/* 0x10 (empty: resume is driven through ext_ops->resume_by_ddi) */
	void (*set_ts_mode)(int cmd, int val);	/* 0x18 */
	int  (*get_firmware_version)(void);	/* 0x20 */
	int  (*get_base_version)(void);		/* 0x28 */
	int  (*get_ic_version)(void);		/* 0x30 (NULL) */
	int  (*tp_selftest)(void);		/* 0x38 */
	int  (*get_selftest_data)(char *buf);	/* 0x40 */
	int  (*selftest_open)(void *inode, void *file);	/* 0x48 */
};

struct tran_controller_ext_ops {
	void (*tp_reset_level)(int level);	/* 0x00 */
	void (*resume_by_ddi)(void);		/* 0x08 called by tran_touch on cmd 0x3ea (LCM prepare) */
};

struct tran_controller {
	const char *ic;				/* 0x00 */
	const char *vendor;			/* 0x08 */
	const unsigned char *gesture_map;	/* 0x10 */
	void *selftest_data;			/* 0x18 */
	const char * const *support_list;	/* 0x20 */
	struct input_dev *input_dev;		/* 0x28 */
	struct tran_controller_ops *ops;	/* 0x30 */
	struct tran_controller_ext_ops *ext_ops;/* 0x38 */
	struct tran_ts *ts;			/* 0x40 */
};

extern int register_ts_controller(struct tran_controller *controller);
extern int unregister_ts_controller(struct tran_controller *controller);

extern struct tran_controller ili7807_controller;

/* ---- access to tran_touch's state (struct tran_ts, see tran_touch.c) ---- */
#define TS_EDGE_REJECT(ts)	(*(int *)((char *)(ts) + 0x00))
#define TS_BOOT_MODE(ts)	(*(int *)((char *)(ts) + 0x04))
#define TS_GAME_STATE(ts)	(*(u8 *)((char *)(ts) + 0x20))
#define TS_FUNCTION(ts)		(*(u32 *)((char *)(ts) + 0x24))
#define TS_OPS(ts)		(*(void ***)((char *)(ts) + 0x1d0))	/* g_tpd_ops */
#define TS_SUPPLIER(ts)		(*(u32 **)((char *)(ts) + 0x1d8))	/* {id, resolution, ...} */

static struct tran_ts *ili_ts(void)
{
	return ili7807_controller.ts;
}

int ili_tran_boot_mode(void)
{
	return ili_ts() ? TS_BOOT_MODE(ili_ts()) : 0;
}

int ili_tran_res_mult(void)
{
	struct tran_ts *ts = ili_ts();

	return ts && TS_SUPPLIER(ts) ? TS_SUPPLIER(ts)[1] : 1;
}

u32 ili_tran_supplier_id(void)
{
	struct tran_ts *ts = ili_ts();

	return ts && TS_SUPPLIER(ts) ? TS_SUPPLIER(ts)[0] : 0;
}

int ili_tran_edge_state(void)
{
	return ili_ts() ? TS_EDGE_REJECT(ili_ts()) : 0;
}

int ili_tran_game_state(void)
{
	return ili_ts() ? TS_GAME_STATE(ili_ts()) : 0;
}

int ili_tran_gesture_armed(void)
{
	struct tran_ts *ts = ili_ts();
	int (*fn)(void);

	if (!ts || !TS_OPS(ts)) {
		TPD_INFO("get ops fail !\n");
		return 0;
	}
	fn = TS_OPS(ts)[0];			/* gesture_status */
	return fn() != 0;
}

void ili_tran_set_input(struct input_dev *input)
{
	ili7807_controller.input_dev = input;
}

/* g_tpd_ops->gesture_translate (ops + 0x10) */
int ili_tran_gesture_translate(u16 code)
{
	struct tran_ts *ts = ili_ts();
	int (*fn)(unsigned int);	/* kCFI: must match GestureIdTranslate(unsigned int) */

	if (!ts || !TS_OPS(ts)) {
		TPD_INFO("get ops fail !\n");
		return -1;
	}
	fn = TS_OPS(ts)[2];
	return fn(code);
}

/* tran_touch's ops table: controller_init_finish is member 5 */
void ili_notify_tran_init_finish(void)
{
	struct tran_ts *ts = ili_ts();
	void **ops = ts ? TS_OPS(ts) : NULL;

	if (!ops) {
		TPD_INFO("get ops fail !\n");
		return;
	}
	((void (*)(void))ops[5])();
}

void tran_request_ini_file(struct work_struct *work)
{
	ipio_info("start\n");
	if (request_firmware(&ilits->ini_fw, ilits->ini_name, ilits->dev) < 0)
		ipio_err("Request ini file failed\n");
}

/* ---- gesture translation: ILITEK gesture id -> tran gesture id ---- */
static const unsigned char ili_gestures_maps[] = {
	0x62, 0xbb,	/* "bb" */
	0x60, 0xba,	/* "ba" */
	0x63, 0xaa,	/* "aa" */
	0x61, 0xab,	/* "ab" */
	0x58, 0xcc,	/* "cc" */
	0x65, 0x77,	/* 'w' */
	0x69, 0x6f,	/* 'o' */
	0x64, 0x6d,	/* 'm' */
	0x67, 0x65,	/* 'e' */
	0x66, 0x63,	/* 'c' */
	0x6b, 0x7a,	/* 'z' */
	0x6a, 0x73,	/* 's' */
	0x68, 0x76,	/* 'v' */
	0x00, 0x00,
};

static const char * const support_list[] = { "ili77600a", "ili7807s", NULL };

/* ---- callbacks ---- */
static int ili_ts_spi_init(void)
{
	TPD_FUNC_ENTER();
	ipio_info("ILITEK TP driver init\n");		/* from tran_local_init() */
	ipio_info("TP Interface: %s\n", hwif.bus_type == ILI_BUS_I2C ? "I2C" : "SPI");
	if (ili_interface_dev_init(&hwif) < 0)
		ipio_err("Failed to register i2c/spi bus driver\n");
	TPD_FUNC_EXIT();
	return 0;
}

static void suspend(int arg)
{
	if (ili_sleep_handler(1) < 0)			/* TP_SUSPEND */
		ipio_err("TP suspend failed\n");
}

static void resume(int arg)
{
}

/* Drive the TP reset line directly; ilits->tp_rst is the GPIO number at ilits+0x644 */
static void tp_reset_level(int level)
{
	ipio_info("\n");				/* ilitek_reset_output() */
	if (ilits->tp_rst < 0x200)
		gpiod_direction_output_raw(gpio_to_desc(ilits->tp_rst), level);
}

static void resume_by_ddi(void)
{
	ili_resume_by_ddi();
}

/*
 * cmd values come from tran_touch:
 *   100/101  charger noise mode: handled by ILITEK's own battery-check workqueue -> no-op here
 *   0x66     game state -> func_ctrl "game_mode" (value inverted)
 *   0x67     edge reject -> func_ctrl "edge_palm"
 */
static void set_ts_mode(int cmd, int val)
{
	if (cmd == 100 || cmd == 101)
		return;

	if (cmd == 0x66) {
		if (ili_ic_func_ctrl("game_mode", val == 0) < 0)
			ipio_err("Write game_mode cmd failed\n");
	} else if (cmd == 0x67) {
		TPD_INFO("set edge reject switch: %d\n", val);
		ili_ic_func_ctrl("edge_palm", val);
	} else {
		TPD_INFO("can't find cmd=0x%x\n", cmd);
	}
}

static unsigned int ili_fwupg_get_ver_in_tp_call_transsion(void)
{
	unsigned int ver;

	if (ili_ic_get_fw_ver() == 0) {
		/* chip->fw_ver: major.minor.build.rev; the version reported to tran_touch is bytes 3..1 */
		ver = ilits->chip->fw_ver >> 8;
		ipio_info("fw version in tp:%x", ver & 0xff);
		return ver;
	}
	ipio_err("read fw ver from tp fail");		/* from ili_fwupg_get_ver_in_tp() */
	ipio_err("get fw ver in tp fail");
	return 0;
}

static int get_firmware_version(void)
{
	TPD_FUNC_ENTER();
	return ili_fwupg_get_ver_in_tp_call_transsion();
}

static int get_base_version(void)
{
	TPD_FUNC_ENTER();
	return ilits->base_version;
}

/* MP test through the regular handler with the LCM-on test; 1 = pass, -1 = fail */
static int tran_get_nvt_selftest_result(void)
{
	int ret;

	ipio_info("start\n");
	memset(g_user_buf, 0, sizeof(g_user_buf));
	ret = ili_mp_test_handler(g_user_buf, true);
	ipio_info("MP TEST %s, Error code = %d\n", ret >= 0 ? "PASS" : "FAIL", ret);
	return ret >= 0 ? 1 : -1;
}

static int tp_selftest(void)
{
	int ret;

	TPD_FUNC_ENTER();
	ret = tran_get_nvt_selftest_result();
	TPD_INFO("ili_test_result:%d.\n", ret);
	TPD_FUNC_EXIT();
	return ret;
}

static int get_selftest_data(char *buf)
{
	TPD_FUNC_ENTER();
	return 0;
}

static int tran_selftest_open(void *inode, void *file)
{
	TPD_FUNC_ENTER();
	return 0;
}

static struct tran_controller_ops controller_ops = {
	.init = ili_ts_spi_init,
	.suspend = suspend,
	.resume = resume,
	.set_ts_mode = set_ts_mode,
	.get_firmware_version = get_firmware_version,
	.get_base_version = get_base_version,
	.tp_selftest = tp_selftest,
	.get_selftest_data = get_selftest_data,
	.selftest_open = tran_selftest_open,
};

static struct tran_controller_ext_ops controller_ext_ops = {
	.tp_reset_level = tp_reset_level,
	.resume_by_ddi = resume_by_ddi,
};

struct tran_controller ili7807_controller = {
	.vendor = "ilitek",
	.gesture_map = ili_gestures_maps,
	.support_list = support_list,
	.ops = &controller_ops,
	.ext_ops = &controller_ext_ops,
};

static int __init ili_device_init(void)
{
	ipio_info("in");
	register_ts_controller(&ili7807_controller);
	ipio_info("out");
	return 0;
}

static void __exit ili_device_exit(void)
{
	ipio_info("in");
	unregister_ts_controller(&ili7807_controller);
	ipio_info("out");
}

module_init(ili_device_init);
module_exit(ili_device_exit);


MODULE_AUTHOR("ILITEK Driver Team");
MODULE_DESCRIPTION("ILITEK Touchscreen Driver");
MODULE_LICENSE("GPL");
