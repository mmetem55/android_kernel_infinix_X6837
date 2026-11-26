// SPDX-License-Identifier: GPL-2.0
/*
 * focaltech_transsion_glue.c -- tran_touch glue of focaltech_noflash_common.ko (FocalTech V4.1 20230424)
 *
 * Reverse-engineered from focaltech_noflash_common.ko (depends: tran_touch, FT8725).
 * Layouts of struct tran_controller / tran_controller_ops / tran_controller_ext_ops were verified
 * against the .data relocations of the module and against ilitek_common.ko, which fills the same structures.
 */
#include "focaltech_core.h"

#define TPD_FUNC_ENTER()	printk("[tran_touch]++++++++++%s: In(%d)++++++++++\n", __func__, __LINE__)
#define TPD_FUNC_EXIT()		printk("[tran_touch]----------%s: Exit(%d)----------\n", __func__, __LINE__)

struct tran_ts;

struct tran_controller_ops {
	int  (*init)(void);			/* 0x00 fts_ts_init: registers the SPI driver */
	void (*suspend)(int arg);		/* 0x08 */
	void (*resume)(int arg);		/* 0x10 */
	void (*set_ts_mode)(int cmd, int val);	/* 0x18 */
	int  (*get_firmware_version)(void);	/* 0x20 */
	int  (*get_base_version)(void);		/* 0x28 */
	int  (*get_ic_version)(void);		/* 0x30 (NULL here) */
	int  (*tp_selftest)(void);		/* 0x38 1 = pass, -1 = fail */
	int  (*get_selftest_data)(char *buf);	/* 0x40 */
	int  (*selftest_open)(void *inode, void *file);	/* 0x48 */
};

struct tran_controller_ext_ops {
	void (*tp_reset_level)(int level);	/* 0x00 */
	void (*resume_by_ddi)(void);		/* 0x08 NULL for FocalTech */
};

struct tran_controller {
	const char *ic;				/* 0x00 filled in by tran_touch (matched support_list entry) */
	const char *vendor;			/* 0x08 */
	const unsigned char *gesture_map;	/* 0x10 {ic gesture id, tran gesture id}, 0-terminated */
	void *selftest_data;			/* 0x18 */
	const char * const *support_list;	/* 0x20 NULL-terminated list of supported ICs */
	struct input_dev *input_dev;		/* 0x28 set by fts_input_init() */
	struct tran_controller_ops *ops;	/* 0x30 */
	struct tran_controller_ext_ops *ext_ops;/* 0x38 */
	struct tran_ts *ts;			/* 0x40 filled in by tran_touch */
};

extern int register_ts_controller(struct tran_controller *controller);
extern int unregister_ts_controller(struct tran_controller *controller);
extern struct spi_driver fts_ts_spi_driver;

int tran_focaltech_lcd_need_reset;	/* set by the panel/DDI side, checked in the ESD path */
EXPORT_SYMBOL(tran_focaltech_lcd_need_reset);

static struct tran_controller fts_noflash_controller;

/* ---- access to tran_touch's state (struct tran_ts) ---- */
#define TS_EDGE_REJECT(ts)	(*(int *)((char *)(ts) + 0x00))
#define TS_BOOT_MODE(ts)	(*(int *)((char *)(ts) + 0x04))
#define TS_GAME_STATE(ts)	(*(u8 *)((char *)(ts) + 0x20))
#define TS_OPS(ts)		(*(void ***)((char *)(ts) + 0x1d0))	/* g_tpd_ops */
#define TS_SUPPLIER(ts)		(*(u32 **)((char *)(ts) + 0x1d8))	/* {id, resolution, ...} */

static struct tran_ts *fts_ts(void)
{
	return fts_noflash_controller.ts;
}

static void **fts_tpd_ops(void)
{
	struct tran_ts *ts = fts_ts();

	if (ts && TS_OPS(ts))
		return TS_OPS(ts);
	TPD_INFO("get ops fail !\n");
	return NULL;
}

int fts_tran_boot_mode(void)
{
	return fts_ts() ? TS_BOOT_MODE(fts_ts()) : 0;
}

int fts_tran_res_mult(void)
{
	struct tran_ts *ts = fts_ts();

	return ts && TS_SUPPLIER(ts) ? TS_SUPPLIER(ts)[1] : 1;
}

u32 fts_tran_supplier_id(void)
{
	struct tran_ts *ts = fts_ts();

	return ts && TS_SUPPLIER(ts) ? TS_SUPPLIER(ts)[0] : 0;
}

int fts_tran_edge_state(void)
{
	return fts_ts() ? TS_EDGE_REJECT(fts_ts()) : 0;
}

int fts_tran_charger_state(void)
{
	return fts_ts() ? TS_GAME_STATE(fts_ts()) : 0;
}

/* g_tpd_ops->gesture_status (ops + 0x00) */
bool fts_tran_gesture_armed(void)
{
	void **ops = fts_tpd_ops();
	int (*fn)(void);

	if (!ops)
		return false;
	fn = ops[0];
	return fn() != 0;
}

void fts_tran_set_input(struct input_dev *input)
{
	fts_noflash_controller.input_dev = input;
}

/* g_tpd_ops->gesture_translate (ops + 0x10) */
int fts_tran_gesture_translate(u8 code)
{
	void **ops = fts_tpd_ops();
	int (*fn)(u8);

	if (!ops)
		return -1;
	fn = ops[2];
	return fn(code);
}

/* g_tpd_ops->controller_init_finish (ops + 0x28) */
void fts_tran_init_finish(void)
{
	void **ops = fts_tpd_ops();

	if (ops)
		((void (*)(void))ops[5])();
}

/* ---- gesture translation: FocalTech gesture id -> tran gesture id ---- */
static const unsigned char fts_gestures_maps[] = {
	0x20, 0xbb,	/* "bb" */
	0x22, 0xba,	/* "ba" */
	0x21, 0xaa,	/* "aa" */
	0x23, 0xab,	/* "ab" */
	0x24, 0xcc,	/* "cc" */
	0x31, 0x77,	/* 'w' */
	0x30, 0x6f,	/* 'o' */
	0x32, 0x6d,	/* 'm' */
	0x33, 0x65,	/* 'e' */
	0x34, 0x63,	/* 'c' */
	0x65, 0x7a,	/* 'z' */
	0x46, 0x73,	/* 's' */
	0x54, 0x76,	/* 'v' */
	0x00, 0x00,
};

static const char * const support_list[] = { "ft8725", NULL };

/* ---- controller callbacks ---- */
static int fts_ts_init(void)
{
	TPD_FUNC_ENTER();
	FTS_DEBUG("Enter");
	if (fts_spi_driver_init() != 0)
		FTS_ERROR("Focaltech touch screen driver init failed!");
	FTS_DEBUG("Exit(%d)", __LINE__);
	TPD_FUNC_EXIT();
	return 0;
}

static void tp_reset_level(int level)
{
	/* the binary only logs here; the reset pin is driven elsewhere for FocalTech */
	TPD_FUNC_ENTER();
}

static void suspend(int arg)
{
	fts_ts_suspend();
}

static void resume(int arg)
{
	fts_ts_resume();
}

/*
 * cmd values come from tran_touch:
 *   100  charger / USB noise mode (val: 0 normal, 1 high-noise) -> reg 0x8b
 *   0x65 sent after resume when the proximity sensor reports "far": no-op here
 *   0x66 game state            -> reg 0xc3
 *   0x67 edge-reject level
 */
static void set_ts_mode(int cmd, int val)
{
	u8 buf[2];

	switch (cmd) {
	case 100:
		buf[0] = FTS_REG_CHARGER_MODE;
		buf[1] = val ? 1 : 0;
		fts_write(buf, 2);
		break;
	case 0x65:
		break;
	case 0x66:
		buf[0] = FTS_REG_GAME_MODE;
		buf[1] = val != 0;
		fts_write(buf, 2);
		break;
	case 0x67:
		mutex_lock(&fts_data->bus_lock);
		fts_set_edge_reject_switch(val);
		mutex_unlock(&fts_data->bus_lock);
		break;
	default:
		TPD_INFO("can't find cmd=0x%x\n", cmd);
	}
}

static u8 fts_fwupg_get_ver_in_tp_call_transsion(void)
{
	u8 val = 0, cmd = FTS_REG_FW_VER;
	int ret;

	ret = fts_read(&cmd, 1, &val, 1);
	if (ret < 0) {
		FTS_ERROR("read fw ver from tp fail");
		FTS_ERROR("get fw ver in tp fail");
		return 0;
	}
	FTS_INFO("fw version in tp:%x", val);
	return val;
}

static int get_firmware_version(void)
{
	TPD_FUNC_ENTER();
	return fts_fwupg_get_ver_in_tp_call_transsion();
}

static int get_base_version(void)
{
	TPD_FUNC_ENTER();
	return fts_data->fw_ver_base;
}

static int tp_selftest(void)
{
	int ret;

	TPD_FUNC_ENTER();
	ret = tran_fts_get_SelftestResult();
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
	.init = fts_ts_init,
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
};

static struct tran_controller fts_noflash_controller = {
	.vendor = "focaltech",
	.gesture_map = fts_gestures_maps,
	.support_list = support_list,
	.ops = &controller_ops,
	.ext_ops = &controller_ext_ops,
};

static int __init fts_device_init(void)
{
	FTS_INFO("in");
	register_ts_controller(&fts_noflash_controller);
	FTS_INFO("out");
	return 0;
}

static void __exit fts_device_exit(void)
{
	FTS_INFO("in");
	unregister_ts_controller(&fts_noflash_controller);
	driver_unregister(&fts_ts_spi_driver.driver);
	FTS_INFO("out");
}

module_init(fts_device_init);
module_exit(fts_device_exit);

MODULE_AUTHOR("FocalTech Driver Team");
MODULE_DESCRIPTION("FocalTech Touchscreen Driver(SPI)");
MODULE_LICENSE("GPL v2");
