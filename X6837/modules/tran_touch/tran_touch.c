// SPDX-License-Identifier: GPL
/*
 * tran_touch.ko -- Transsion touch-panel framework ("Force BOOTMODE 0 -Shivelight")
 *
 * Reverse-engineered from tran_touch.ko
 *   (vermagic 5.10.177-android12-9-g528ebb790bcc-dirty, clang 12.0.5, CFI+SCS)
 *   depends: mtk_disp_notify
 *
 * What the module does:
 *  - binds to the "mediatek,touch" / "transsion,touch" platform device (driver
 *    name "tran-tpd"), parses the supplier table out of the device tree,
 *  - lets vendor touch-IC drivers register a `struct tran_controller` via
 *    register_ts_controller(), picks the one whose vendor/IC name matches the
 *    LCM name found in /chosen "atag,videolfb",
 *  - forwards display blank events (mtk_disp_notifier) and charger events to
 *    the selected controller (suspend / resume / USB noise mode),
 *  - exposes gesture, game-mode, report-rate, border suppression and
 *    selftest nodes in /proc and sysfs,
 *  - offers tran_call_tp_cmd_handle() so the panel drivers can sequence the
 *    touch IC around LCM power transitions (cmds 0x3e9/0x3ea/0x3eb).
 *
 * Structure layouts are recovered from field offsets; unnamed members are
 * padding that the binary never touches.
 */
#include <linux/completion.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <mtk_disp_notify.h>

#define TPD_INFO(fmt, ...)	printk("[tran_touch-INFO]%s %d:" fmt, __func__, __LINE__, ##__VA_ARGS__)
#define TPD_ERROR(fmt, ...)	printk(KERN_ERR "[tran_touch-ERROR]%s %d:" fmt, __func__, __LINE__, ##__VA_ARGS__)
#define TPD_DEBUG(fmt, ...)	printk("[tran_touch]%s %d:" fmt, __func__, __LINE__, ##__VA_ARGS__)
#define TPD_FUNC_ENTER()	printk("[tran_touch]++++++++++%s: In(%d)++++++++++\n", __func__, __LINE__)
#define TPD_FUNC_EXIT()		printk("[tran_touch]----------%s: Exit(%d)----------\n", __func__, __LINE__)

/* ------------------------------------------------------------------ */
/* Core mode / state machine                                          */
/* ------------------------------------------------------------------ */
enum tran_mode {
	TRAN_ACTIVE_MODE = 10,
	TRAN_SUSPEND_MODE = 11,
	TRAN_PS_SUSPEND_MODE = 12,
	TRAN_GESTURE_SUSPEND_MODE = 13,
};

/* The stock binary resumes on (MTK_DISP_EVENT_BLANK, blank == 2). 2 is MTK_DISP_BLANK_TRAN_RESUME here;
 * mtk_dsi.c sends it right after the normal UNBLANK notification. */
#define TRAN_DISP_EARLY_EVENT_BLANK	MTK_DISP_EARLY_EVENT_BLANK
#define TRAN_DISP_EVENT_BLANK		MTK_DISP_EVENT_BLANK
#define TRAN_DISP_BLANK_POWERDOWN	MTK_DISP_BLANK_POWERDOWN
#define TRAN_DISP_BLANK_UNBLANK		MTK_DISP_BLANK_TRAN_RESUME

#define TRAN_NOT_RUN_MODE	1	/* g_tran_ts.boot_mode value that blocks registration */

/* values returned by the proximity-state hook (ops->get_ps_state) */
#define TRAN_PS_NEAR		0x7d1
#define TRAN_PS_FAR		0x7d2
#define TRAN_PS_DEFAULT_FAR	2000
#define TRAN_PS_DEFAULT_NEAR	0x7d4

enum tran_trigger { TRIGGER_RESUME = 0, TRIGGER_SUSPEND = 1 };

struct ts_state_transition {		/* 16 bytes, .rodata ts_state_machine[12] */
	unsigned int trigger;
	unsigned int func_mode;		/* 0 = plain, 1 = proximity, 2 = gesture */
	unsigned int from;
	unsigned int to;
};

static const struct ts_state_transition ts_state_machine[] = {
	{ TRIGGER_RESUME,  0, TRAN_SUSPEND_MODE,         TRAN_ACTIVE_MODE },
	{ TRIGGER_RESUME,  0, TRAN_PS_SUSPEND_MODE,      TRAN_ACTIVE_MODE },
	{ TRIGGER_RESUME,  0, TRAN_GESTURE_SUSPEND_MODE, TRAN_ACTIVE_MODE },
	{ TRIGGER_RESUME,  2, TRAN_GESTURE_SUSPEND_MODE, TRAN_ACTIVE_MODE },
	{ TRIGGER_RESUME,  2, TRAN_PS_SUSPEND_MODE,      TRAN_ACTIVE_MODE },
	{ TRIGGER_RESUME,  2, TRAN_SUSPEND_MODE,         TRAN_ACTIVE_MODE },
	{ TRIGGER_RESUME,  1, TRAN_PS_SUSPEND_MODE,      TRAN_ACTIVE_MODE },
	{ TRIGGER_RESUME,  1, TRAN_GESTURE_SUSPEND_MODE, TRAN_ACTIVE_MODE },
	{ TRIGGER_RESUME,  1, TRAN_SUSPEND_MODE,         TRAN_ACTIVE_MODE },
	{ TRIGGER_SUSPEND, 0, TRAN_ACTIVE_MODE,          TRAN_SUSPEND_MODE },
	{ TRIGGER_SUSPEND, 2, TRAN_ACTIVE_MODE,          TRAN_GESTURE_SUSPEND_MODE },
	{ TRIGGER_SUSPEND, 1, TRAN_ACTIVE_MODE,          TRAN_PS_SUSPEND_MODE },
};

static const char * const tran_mode_name[] = {
	[TRAN_ACTIVE_MODE - TRAN_ACTIVE_MODE] = "TRAN_ACTIVE_MODE",
	[TRAN_SUSPEND_MODE - TRAN_ACTIVE_MODE] = "TRAN_SUSPEND_MODE",
	[TRAN_PS_SUSPEND_MODE - TRAN_ACTIVE_MODE] = "TRAN_PS_SUSPEND_MODE",
	[TRAN_GESTURE_SUSPEND_MODE - TRAN_ACTIVE_MODE] = "TRAN_GESTURE_SUSPEND_MODE",
};

static const char *tran_mode_str(unsigned int mode)
{
	if (mode - TRAN_ACTIVE_MODE < ARRAY_SIZE(tran_mode_name))
		return tran_mode_name[mode - TRAN_ACTIVE_MODE];
	return "unknow";
}

/* ------------------------------------------------------------------ */
/* Recovered structures                                               */
/* ------------------------------------------------------------------ */
struct tran_ts;

/* ts->ops (g_tpd_ops), filled in by gesture_init()/mtk_plat_init() */
struct tpd_ops {
	int (*gesture_status)(void);			/* 0x00  SetDozeStatus */
	int (*gesture_switch_status)(int type);		/* 0x08 */
	int (*gesture_translate)(unsigned int hw_id);	/* 0x10  GestureIdTranslate */
	int (*get_ps_state)(unsigned int *data);	/* 0x18  */
	int (*report_ps_event)(void);			/* 0x20 */
	void (*controller_init_finish)(void);		/* 0x28 */
};

/* controller->ops: provided by the vendor touch-IC driver */
struct tran_controller_ops {
	int (*init)(void);				/* 0x00 (kCFI: must match the glue modules' int-returning init) */
	void (*suspend)(int arg);			/* 0x08 */
	void (*resume)(int arg);			/* 0x10 */
	void (*set_ts_mode)(int cmd, int value);		/* 0x18 */
	int (*get_firmware_version)(void);			/* 0x20 */
	int (*get_base_version)(void);			/* 0x28 */
	int (*get_ic_version)(void);			/* 0x30 (goodix only) */
	int (*tp_selftest)(void);				/* 0x38 returns 1 on pass */
	int (*get_selftest_data)(char *buf);		/* 0x40 */
	int (*selftest_open)(void *inode, void *file);	/* 0x48 (kCFI: glue modules use void *) */
};

/* controller->ext_ops: LCM power hooks */
struct tran_controller_ext_ops {
	void (*tp_reset_level)(int on);			/* 0x00 (cmd 0x3e9): drive the TP reset pin */
	void (*resume_by_ddi)(void);			/* 0x08 (cmd 0x3ea): resume the TP from the LCM prepare path */
};

struct tran_controller {		/* what register_ts_controller() stores */
	const char *ic;				/* 0x00 selected IC name */
	const char *vendor;			/* 0x08 */
	const unsigned char *gesture_map;	/* 0x10 {hw_id, gtp_id} pairs, gtp_id==0 ends */
	void *selftest_data;			/* 0x18 */
	const char * const *ic_list;		/* 0x20 NULL terminated */
	struct input_dev *input_dev;		/* 0x28 */
	struct tran_controller_ops *ops;	/* 0x30 */
	struct tran_controller_ext_ops *ext_ops;/* 0x38 */
	struct tran_ts *ts;			/* 0x40 */
};

struct controller_node {		/* vmalloc(0x18) */
	struct tran_controller *controller;	/* 0x00 */
	struct list_head list;			/* 0x08 */
};

struct supplier_node {			/* vmalloc(0x28) */
	unsigned int id;			/* 0x00 */
	unsigned int resolution;		/* 0x04 */
	const char *name;			/* 0x08 */
	const char *vendor;			/* 0x10 */
	struct list_head list;			/* 0x18 */
};

struct tran_platform_ops {
	int (*init)(struct tran_ts *ts);		/* mtk_plat_init */
	int (*deinit)(struct tran_ts *ts);		/* mtk_plat_deinit */
	int (*get_lcm_name)(char *name);		/* mtk_find_lcm_name */
	int (*get_boot_mode)(void);			/* mtk_get_boot_mode */
};

struct tran_platform {
	const char *selftest_node;		/* "nvt_selftest" */
	struct tran_platform_ops *ops;
};

struct tran_ts {			/* sizeof == 0x1f0, g_tran_ts */
	int edge_reject_state;			/* 0x000 */
	int boot_mode;				/* 0x004 */
	unsigned char charger_state;		/* 0x008 USB noise mode */
	unsigned char controller_ready;		/* 0x009 "vendor_probe_result" */
	unsigned int mode;			/* 0x00c */
	unsigned int ps_far;			/* 0x010 = 2000 (g_ps_data) */
	unsigned int ps_reserved;		/* 0x014 */
	unsigned int ps_near;			/* 0x018 = 0x7d4 */
	int fod_down;				/* 0x01c */
	unsigned char game_state;		/* 0x020 */
	unsigned char transient_report_rate;	/* 0x021 */
	unsigned char report_rate;		/* 0x022 */
	unsigned char game_mode;		/* 0x023 */
	unsigned int function;			/* 0x024 bit0 psensor, bit1 gesture */
	struct platform_device *pdev;		/* 0x028 */
	struct mutex state_lock;		/* 0x030 */
	struct mutex list_lock;			/* 0x060 */
	struct completion init_done;		/* 0x090 */
	struct workqueue_struct *init_wq;	/* 0x0b0 "tpd_init_queue" */
	struct workqueue_struct *work_wq;	/* 0x0b8 "tpd_work_queue" */
	struct work_struct init_work;		/* 0x0c0 tpd_init_work_callback */
	char _pad_init_work[16];			/* keep the 5.10 sizeof(work_struct)=0x30 layout */
	struct work_struct resume_work;		/* 0x0f0 dsp_event_callback */
	char _pad_resume_work[16];			/* keep the 5.10 sizeof(work_struct)=0x30 layout */
	struct work_struct usb_work;		/* 0x120 usb_event_callback */
	char _pad_usb_work[16];			/* keep the 5.10 sizeof(work_struct)=0x30 layout */
	struct work_struct match_work;		/* 0x150 controller_match_work */
	char _pad_match_work[16];			/* keep the 5.10 sizeof(work_struct)=0x30 layout */
	struct notifier_block disp_notifier;	/* 0x180 */
	struct notifier_block psy_notifier;	/* 0x198 */
	struct list_head supplier_list;		/* 0x1b0 */
	struct list_head controller_list;	/* 0x1c0 */
	struct tpd_ops *ops;			/* 0x1d0 */
	struct supplier_node *supplier;		/* 0x1d8 */
	struct tran_controller *controller;	/* 0x1e0 */
	struct tran_platform *plat;		/* 0x1e8 */
};

/* ilitek/focaltech glue access these by raw offset (reverse engineered from 5.10) */
static_assert(offsetof(struct tran_ts, ops) == 0x1d0);
static_assert(offsetof(struct tran_ts, supplier) == 0x1d8);
static_assert(offsetof(struct tran_ts, init_done) == 0x90);

static void controller_init_finish(void);

static struct tpd_ops g_tpd_ops = {
	.controller_init_finish = controller_init_finish,
};

static struct tran_ts g_tran_ts = {
	.supplier_list = LIST_HEAD_INIT(g_tran_ts.supplier_list),
	.controller_list = LIST_HEAD_INIT(g_tran_ts.controller_list),
	.ops = &g_tpd_ops,
};

static unsigned int *g_ps_data;
static char final_ctp_firmware_version[16] = "0x1f";

/* ------------------------------------------------------------------ */
/* Controller registration                                            */
/* ------------------------------------------------------------------ */
int unregister_ts_controller(struct tran_controller *controller)
{
	return 0;
}
EXPORT_SYMBOL_GPL(unregister_ts_controller);

int register_ts_controller(struct tran_controller *controller)
{
	struct controller_node *node;

	if (!controller || g_tran_ts.boot_mode == TRAN_NOT_RUN_MODE) {
		TPD_INFO("Don't register reason %s\n",
			 controller ? "TRAN_NOT_RUN_MODE" : "controller is null");
		return -1;
	}

	node = vmalloc(sizeof(*node));
	if (!node) {
		TPD_ERROR("request controllerList mem failed\n");
		return -1;
	}
	node->controller = controller;
	INIT_LIST_HEAD(&node->list);

	mutex_lock(&g_tran_ts.list_lock);
	list_add_tail(&node->list, &g_tran_ts.controller_list);
	mutex_unlock(&g_tran_ts.list_lock);

	if (!queue_work(g_tran_ts.init_wq, &g_tran_ts.match_work))
		TPD_ERROR("touch device queue_work failed\n\n");
	return 0;
}
EXPORT_SYMBOL_GPL(register_ts_controller);

static void controller_init_finish(void)
{
	g_tran_ts.controller_ready = 1;
	complete(&g_tran_ts.init_done);
	TPD_INFO("controller load finish\n");
}

/* ------------------------------------------------------------------ */
/* Core state machine                                                 */
/* ------------------------------------------------------------------ */
static int state_change_machine(int trigger, unsigned int state)
{
	const struct ts_state_transition *t;
	int func_mode, ps;
	unsigned int i;

	if (trigger == TRIGGER_RESUME && state == TRAN_ACTIVE_MODE) {
		TPD_DEBUG("%s can't change state, current %s\n", "RESUME_TRIGER",
			  "TRAN_ACTIVE_MODE");
		return 0;
	}
	if (trigger == TRIGGER_SUSPEND && state > TRAN_ACTIVE_MODE) {
		TPD_DEBUG("%s can't change state, current %s\n", "SUSPEND_TRIGER",
			  state - TRAN_SUSPEND_MODE < 3 ?
			  tran_mode_name[state - TRAN_ACTIVE_MODE] : "unknow");
		return 0;
	}

	ps = g_tran_ts.ops->get_ps_state(NULL);
	func_mode = (g_tran_ts.ops->gesture_status() != 0) << 1;
	if (ps == TRAN_PS_NEAR)
		func_mode = 1;

	TPD_DEBUG("func mode: %d, current state: %d \n", func_mode, state);

	for (i = 0; i < ARRAY_SIZE(ts_state_machine); i++) {
		t = &ts_state_machine[i];
		if (t->trigger != trigger || t->func_mode != func_mode || t->from != state)
			continue;
		g_tran_ts.mode = t->to;
		TPD_INFO("core mode change %s --> %s\n", tran_mode_str(t->from),
			 tran_mode_str(g_tran_ts.mode));
		return 0;
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* Work callbacks / notifiers                                         */
/* ------------------------------------------------------------------ */
static void dsp_event_callback(struct work_struct *work)	/* resume */
{
	struct tran_controller *ctrl = g_tran_ts.controller;

	if (!g_tran_ts.controller_ready) {
		TPD_INFO("vendor_probe_result is false!\n");
	} else {
		ctrl->ops->resume(0);
	}
	state_change_machine(TRIGGER_RESUME, g_tran_ts.mode);

	if (g_tran_ts.ops->get_ps_state(NULL) == TRAN_PS_FAR)
		ctrl->ops->set_ts_mode(0x65, 1);

	mutex_unlock(&g_tran_ts.state_lock);
	TPD_INFO("drm notify tp resume end\n");
}

static void usb_event_callback(struct work_struct *work)
{
	unsigned char charger = g_tran_ts.charger_state;

	if (g_tran_ts.mode == TRAN_SUSPEND_MODE) {
		TPD_INFO("in suspend cancel ops\n");
		return;
	}
	if (!g_tran_ts.controller_ready) {
		TPD_INFO("controller probe is not finish!\n");
		return;
	}
	g_tran_ts.controller->ops->set_ts_mode(100, charger);
	if (charger)
		TPD_INFO("noise high mode in state = %d\n", g_tran_ts.charger_state);
	else
		TPD_INFO("noise normal mode in state = %d\n", g_tran_ts.charger_state);
}

static int nvt_disp_notifier_callback(struct notifier_block *nb, unsigned long event, void *data)
{
	int *blank = data;

	if (!data) {
		TPD_ERROR("wrong value v check notifier !!\n");
		return -1;
	}

	if (event == TRAN_DISP_EARLY_EVENT_BLANK) {
		if (*blank == TRAN_DISP_BLANK_POWERDOWN) {
			TPD_INFO("drm notify tp suspends start\n");
			mutex_lock(&g_tran_ts.state_lock);
			cancel_work_sync(&g_tran_ts.resume_work);
			if (!g_tran_ts.controller_ready) {
				TPD_INFO("vendor_probe_result is false!\n");
			} else {
				state_change_machine(TRIGGER_SUSPEND, g_tran_ts.mode);
				g_tran_ts.controller->ops->suspend(0);
			}
			mutex_unlock(&g_tran_ts.state_lock);
			TPD_INFO("drm notify tp suspends end\n");
		}
	} else if (event == TRAN_DISP_EVENT_BLANK && *blank == TRAN_DISP_BLANK_UNBLANK) {
		TPD_INFO("drm notify tp resume start\n");
		mutex_lock(&g_tran_ts.state_lock);
		queue_work(g_tran_ts.work_wq, &g_tran_ts.resume_work);
	}
	return 0;
}

static int mtk_power_misc_psy_event(struct notifier_block *nb, unsigned long event, void *data)
{
	struct power_supply *psy = data;
	union power_supply_propval val = { 0 };

	if (!strcmp(psy->desc->name, "battery")) {
		power_supply_get_property(psy, POWER_SUPPLY_PROP_STATUS, &val);
		if (val.intval == POWER_SUPPLY_STATUS_CHARGING && !g_tran_ts.charger_state) {
			TPD_INFO("notif charger mode in\n");
			g_tran_ts.charger_state = 1;
		} else if (val.intval == POWER_SUPPLY_STATUS_DISCHARGING && g_tran_ts.charger_state) {
			TPD_INFO("notif charger mode out\n");
			g_tran_ts.charger_state = 0;
		} else {
			return 0;
		}
		queue_work(system_wq, &g_tran_ts.usb_work);
	}
	return 0;
}

/* ------------------------------------------------------------------ */
/* Gestures                                                           */
/* ------------------------------------------------------------------ */
static DEFINE_MUTEX(gesture_data_mutex);
static unsigned char gesture_data[0x15d];
#define gesture_data_char	gesture_data[0xa]

static int gesturedouble_enabled, gesturemusic_enabled, gesturechar_enabled, gestureclick_enabled;
static int gesture_status;
static unsigned char g_gtp_gesture;

enum { GESTURE_DOUBLE = 0, GESTURE_MUSIC = 1, GESTURE_CHAR = 2, GESTURE_CHAR2 = 3, GESTURE_CLICK = 4 };

static int * const gesture_enable_ptr[] = {
	&gesturedouble_enabled, &gesturemusic_enabled,
	&gesturechar_enabled, &gesturechar_enabled, &gestureclick_enabled,
};

struct gesture_map {			/* 12 bytes */
	char name[2];
	unsigned char pad;
	unsigned char enabled;
	unsigned int code;
	unsigned int type;
};

static struct gesture_map gesture_maps[17] = {
	{ "al", 0, 0, 0xff, 3 }, { "cc", 0, 0, 0xcc, 0 },
	{ "aa", 0, 0, 0xaa, 1 }, { "bb", 0, 0, 0xbb, 1 },
	{ "ab", 0, 0, 0xab, 1 }, { "ba", 0, 0, 0xba, 1 },
	{ "5e", 0, 0, 0x5e, 4 }, { "3e", 0, 0, 0x3e, 4 },
	{ "fp", 0, 0, 0xbe, 4 }, { "w0", 0, 0, 0x77, 2 },
	{ "o0", 0, 0, 0x6f, 2 }, { "m0", 0, 0, 0x6d, 2 },
	{ "e0", 0, 0, 0x65, 2 }, { "c0", 0, 0, 0x63, 2 },
	{ "z0", 0, 0, 0x7a, 2 }, { "s0", 0, 0, 0x73, 2 },
	{ "v0", 0, 0, 0x76, 2 },
};

void gesture_clear_data(void)
{
	mutex_lock(&gesture_data_mutex);
	gesture_data_char = 0;
	mutex_unlock(&gesture_data_mutex);
}

static int SetDozeStatus(void)
{
	gesture_status = gesturedouble_enabled || gesturechar_enabled ||
			 gesturemusic_enabled || gestureclick_enabled;
	return gesture_status;
}

static int gesture_switch_status(int type)
{
	switch (type) {
	case 0: return gesturedouble_enabled;
	case 1: return gesturemusic_enabled;
	case 3: return gesturechar_enabled;
	case 4: return gestureclick_enabled;
	}
	return 0;
}

static int GestureIdTranslate(unsigned int hw_id)
{
	const unsigned char *map = g_tran_ts.controller->gesture_map;
	struct gesture_map *gm = NULL;
	struct input_dev *input;
	int i = 0;

	g_gtp_gesture = map[1];
	if (!g_gtp_gesture) {
		g_gtp_gesture = 0xff;
		return -1;
	}
	while (map[i * 2] != hw_id) {
		i++;
		g_gtp_gesture = map[i * 2 + 1];
		if (!g_gtp_gesture) {
			g_gtp_gesture = 0xff;
			return -1;
		}
	}

	if (g_gtp_gesture != 0x46)
		TPD_INFO("[GESTURE]g_gtp_gesture=0x%x\n", g_gtp_gesture);

	if (!g_tran_ts.controller || !g_tran_ts.controller->input_dev) {
		printk(KERN_ERR "[tran_touch-ERROR]%s %d:not find input_dev!\n", "GestureHandle", __LINE__);
		return -1;
	}
	input = g_tran_ts.controller->input_dev;

	if (g_gtp_gesture == 0xbe && gestureclick_enabled) {
		TPD_INFO("Single finger down\n");
		input_event(input, EV_KEY, 0xbe, 1);
		input_event(input, EV_SYN, SYN_REPORT, 0);
		input_event(input, EV_KEY, 0xbe, 0);
		input_event(input, EV_SYN, SYN_REPORT, 0);
		return 2;
	}

	if (g_gtp_gesture == 0x55 || g_gtp_gesture == 0x46) {
		if (g_gtp_gesture == 0x46 && g_tran_ts.fod_down == 0) {
			TPD_INFO("gesture FOD key finger down\n");
			input_event(input, EV_KEY, 0xc3, 1);
			input_event(input, EV_SYN, SYN_REPORT, 0);
			g_tran_ts.fod_down = 1;
			return 0;
		}
		if (g_gtp_gesture != 0x55 || g_tran_ts.fod_down != 1)
			return 0;
		TPD_INFO("gesture FOD key finger up\n");
		input_event(input, EV_KEY, 0xc3, 0);
		input_event(input, EV_SYN, SYN_REPORT, 0);
		g_tran_ts.fod_down = 0;
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(gesture_maps); i++) {
		if (gesture_maps[i].code == g_gtp_gesture) {
			gm = &gesture_maps[i];
			break;
		}
	}
	if (gm && (gm->type != 2 || gesturechar_enabled == 1) && gm->enabled) {
		gesture_data[0xb] = 0;
		gesture_data[0xd] = 0;
		gesture_data_char = g_gtp_gesture;
		input_event(input, EV_KEY, KEY_F13, 1);
		input_event(input, EV_SYN, SYN_REPORT, 0);
		input_event(input, EV_KEY, KEY_F13, 0);
		input_event(input, EV_SYN, SYN_REPORT, 0);
		TPD_INFO("[GESTURE]gesture report KEY_F13 done !\n");
		return 0;
	}
	TPD_INFO("[GESTURE]Sorry, this gesture has been disabled.\n");
	return 1;
}

static ssize_t show_gesture_test(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%d\n", gesture_status);
}

static ssize_t store_gesture_test(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	if (buf[0] == '1') {
		gesturedouble_enabled = 1;
		TPD_INFO("[GESTURE]gesture test on\n");
	} else if (buf[0] == '0') {
		gesturedouble_enabled = 0;
		TPD_INFO("[GESTURE]gesture test off\n");
	}
	return count;
}

static DEVICE_ATTR(gesture_test, 0664, show_gesture_test, store_gesture_test);

static struct attribute *gesture_attributes[] = {
	&dev_attr_gesture_test.attr,
	NULL
};

static struct attribute_group gesture_attribute_group = {
	.attrs = gesture_attributes,
};

/* /proc/gesture_state: list "<name> : <enabled>" */
static ssize_t gesture_status_read(struct file *file, char __user *buf, size_t size, loff_t *ppos)
{
	char *page, *p;
	int len, i;

	page = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!page)
		return -ENOMEM;

	p = page;
	for (i = 0; i < ARRAY_SIZE(gesture_maps); i++)
		p += sprintf(p, "%c%c : %d\n", gesture_maps[i].name[0], gesture_maps[i].name[1],
			     gesture_maps[i].enabled);
	len = p - page;

	if (*ppos < len) {
		int ret = copy_to_user(buf, page, len);

		*ppos += len;
		kfree(page);
		return ret ? ret : len;
	}
	kfree(page);
	return 0;
}

static ssize_t gesture_status_write(struct file *file, const char __user *buf, size_t size,
				    loff_t *ppos)
{
	return 0;
}

/* /proc/gesture_function: read last gesture char, write "<name><0|1>" */
static ssize_t gesture_data_read(struct file *file, char __user *buf, size_t size, loff_t *ppos)
{
	char *page;
	unsigned int ch;
	int len, ret;

	page = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!page)
		return -ENOMEM;

	ch = (gesture_data_char == 0xcc) ? 'f' : gesture_data_char;
	len = sprintf(page, "%c\n", ch);

	if (*ppos < len) {
		ret = copy_to_user(buf, page, len);
		*ppos += len;
		TPD_INFO("CTP gesture ret:%d ppos:%d ges:%x char:%c\n", ret, (int)*ppos,
			 gesture_data_char, page[0]);
		kfree(page);
		return ret ? ret : len;
	}
	kfree(page);
	return 0;
}

static ssize_t gesture_data_write(struct file *file, const char __user *buf, size_t size,
				  loff_t *ppos)
{
	char cmd[4] = "000";
	struct gesture_map *gm = NULL;
	int enable, i;

	if (copy_from_user(cmd, buf, 3)) {
		TPD_ERROR(" copy_from_user failed.\n");
		return -1;
	}

	/* '1' -> enable, '2' -> disable, anything else invalid (2) */
	enable = (cmd[2] != '2') << 1;
	if (cmd[2] == '1')
		enable = 1;

	for (i = 0; i < ARRAY_SIZE(gesture_maps); i++) {
		if (!strncmp(cmd, gesture_maps[i].name, 2)) {
			gm = &gesture_maps[i];
			break;
		}
	}

	if (!gm || enable == 2 || !gm->code) {
		TPD_ERROR(" bad command format 0:%c 1:%c 2:%c!!!\n", cmd[0], cmd[1], cmd[2]);
		return -1;
	}

	TPD_INFO("gesture_data_write code1[%x] enable[%d]\n", gm->code, enable);
	if (gm->type < 5 && ((0x1b >> gm->type) & 1))
		*gesture_enable_ptr[gm->type] = enable;
	gm->enabled = enable != 0;
	return size;
}

static const struct proc_ops gesture_node_ops = {
	.proc_read = gesture_data_read,
	.proc_write = gesture_data_write,
};

static const struct proc_ops gesture_state_ops = {
	.proc_read = gesture_status_read,
	.proc_write = gesture_status_write,
};


static void gesture_init(struct tran_ts *ts)
{
	TPD_FUNC_ENTER();
	mutex_init(&gesture_data_mutex);
	memset(gesture_data, 0, sizeof(gesture_data));

	ts->ops->gesture_translate = GestureIdTranslate;
	ts->ops->gesture_status = SetDozeStatus;
	ts->ops->gesture_switch_status = gesture_switch_status;

	if (!proc_create("gesture_function", 0666, NULL, &gesture_node_ops)) {
		TPD_ERROR("[GESTURE]Couldn't create proc entry[GESTURE_NODE]!\n");
		goto out;
	}
	if (!proc_create("gesture_state", 0666, NULL, &gesture_state_ops)) {
		TPD_ERROR("[GESTURE]Couldn't create proc entry[gesture_state]!\n");
		goto out;
	}
	if (sysfs_create_group(&ts->pdev->dev.kobj, &gesture_attribute_group)) {
		TPD_ERROR("sysfs_create_group() gesture failed!!\n");
		sysfs_remove_group(&ts->pdev->dev.kobj, &gesture_attribute_group);
		return;
	}
	TPD_INFO("sysfs_create_group() gesture succeeded!!\n");
out:
	TPD_FUNC_EXIT();
}

void gesture_deinit_node(void)
{
	remove_proc_entry("gesture_state", NULL);
	remove_proc_entry("gesture_function", NULL);
}

bool is_all_dead(const unsigned char *data, int len)
{
	unsigned char acc = 0;
	int i;

	for (i = 0; i < len; i++)
		acc |= data[i];
	return acc == 0;
}

/* ------------------------------------------------------------------ */
/* /proc nodes: game mode, report rate, border suppression, selftest  */
/* ------------------------------------------------------------------ */
/* Common "read single int, once" handler body used by four of the nodes. */
static ssize_t tran_proc_read_u8_once(bool *finished, unsigned char val,
				      char __user *buf, loff_t *ppos)
{
	char *page;
	int len;

	if (*finished) {
		TPD_INFO("read END\n");
		*finished = false;
		return 0;
	}
	*finished = true;

	page = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!page)
		return -ENOMEM;

	len = sprintf(page, "%d\n", val);
	if (*ppos < len) {
		if (copy_to_user(buf, page, len)) {
			kfree(page);
			return len;
		}
		*ppos += len;
		kfree(page);
		TPD_INFO("--\n");
		return len;
	}
	kfree(page);
	return 0;
}

static bool tp_game_mode_read_finished;
static bool tp_report_rate_read_finished;
static bool tp_transient_report_rate_read_finished;
static bool edge_reject_switch_proc_read_finished;

static ssize_t tp_game_mode_read(struct file *file, char __user *buf, size_t size, loff_t *ppos)
{
	return tran_proc_read_u8_once(&tp_game_mode_read_finished,
				      g_tran_ts.game_mode, buf, ppos);
}

/* write "<0..5>" to <cmd> of the controller */
static ssize_t tran_proc_write_val(const char __user *buf, size_t count, unsigned char *slot,
				   unsigned int max_excl, int cmd, const char *what,
				   const char *fn)
{
	struct tran_controller *ctrl = g_tran_ts.controller;
	char local[4] = "0";
	unsigned int val = 0;
	int ret;

	if (!ctrl) {
		TPD_ERROR("controller is null\n");
		return -EINVAL;
	}
	if (count - 1U >= 2) {
		TPD_ERROR("Invalid value! count = %zu\n", count);
		return -EINVAL;
	}
	if (copy_from_user(local, buf, 1)) {
		TPD_ERROR("copy_from_user fail.\n");
		return -1;
	}
	ret = sscanf(local, "%d", &val);
	if (ret != 1) {
		TPD_ERROR("Invalid value! ret = %d\n", ret);
		return -EINVAL;
	}
	if (val >= max_excl) {
		TPD_ERROR("Invalid value! ret = %d, %s val = %d\n", 1, what, val);
		return -EINVAL;
	}
	TPD_INFO("%s = %d\n", what, val);
	*slot = val;
	if (g_tran_ts.mode == TRAN_SUSPEND_MODE)
		TPD_ERROR("TP already suspended do not set %s\n", fn);
	else
		ctrl->ops->set_ts_mode(cmd, val);
	return count;
}

static ssize_t tp_game_mode_write(struct file *file, const char __user *buf, size_t count,
				  loff_t *ppos)
{
	return tran_proc_write_val(buf, count, &g_tran_ts.game_mode, 6, 0x68,
				   "tran_report_rate", "game_mode");
}

static ssize_t tp_report_rate_read(struct file *file, char __user *buf, size_t size, loff_t *ppos)
{
	return tran_proc_read_u8_once(&tp_report_rate_read_finished,
				      g_tran_ts.report_rate, buf, ppos);
}

static ssize_t tp_report_rate_write(struct file *file, const char __user *buf, size_t count,
				    loff_t *ppos)
{
	return tran_proc_write_val(buf, count, &g_tran_ts.report_rate, 6, 0x69,
				   "tran_report_rate", "report_rate");
}

static ssize_t tp_transient_report_rate_read(struct file *file, char __user *buf, size_t size,
					     loff_t *ppos)
{
	return tran_proc_read_u8_once(&tp_transient_report_rate_read_finished,
				      g_tran_ts.transient_report_rate, buf, ppos);
}

static ssize_t tp_transient_report_rate_write(struct file *file, const char __user *buf,
					      size_t count, loff_t *ppos)
{
	return tran_proc_write_val(buf, count, &g_tran_ts.transient_report_rate, 2, 0x6a,
				   "tran_transient_report_rate", "tran_transient_report_rate");
}

static ssize_t tp_game_state_read(struct file *file, char __user *buf, size_t size, loff_t *ppos)
{
	char *page;
	int len;

	page = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!page)
		return -ENOMEM;
	len = sprintf(page, "%d\n", g_tran_ts.game_state);
	if (*ppos < len) {
		if (!copy_to_user(buf, page, len))
			*ppos += len;
	} else {
		len = 0;
	}
	kfree(page);
	return len;
}

static ssize_t tp_game_state_write(struct file *file, const char __user *buf, size_t count,
				   loff_t *ppos)
{
	struct tran_controller *ctrl = g_tran_ts.controller;
	char local[4] = "0";
	unsigned int val = 0;
	int ret;

	if (count - 1U >= 2) {
		TPD_ERROR("Invalid value! count = %zu\n", count);
		return -EINVAL;
	}
	if (copy_from_user(local, buf, 1)) {
		TPD_ERROR("copy_from_user fail.\n");
		return -1;
	}
	ret = sscanf(local, "%d", &val);
	if (ret != 1)
		TPD_ERROR("Invalid value! ret = %d\n", ret);
	if ((int)val > 1) {
		TPD_ERROR("Invalid value! tmp = %d\n", val);
		val &= 0xff;
	}
	g_tran_ts.game_state = val;
	TPD_INFO("tp_game_state_write val = %d\n", val & 0xff);
	ctrl->ops->set_ts_mode(0x66, val & 0xff);
	return count;
}

static ssize_t edge_reject_switch_proc_read(struct file *file, char __user *buf, size_t size,
					    loff_t *ppos)
{
	TPD_INFO("++\n");
	return tran_proc_read_u8_once(&edge_reject_switch_proc_read_finished,
				      g_tran_ts.edge_reject_state, buf, ppos);
}

static ssize_t edge_reject_switch_proc_write(struct file *file, const char __user *buf,
					     size_t count, loff_t *ppos)
{
	struct tran_controller *ctrl = g_tran_ts.controller;
	char local[4] = { 0 };
	unsigned int val = 0;
	int ret;

	TPD_FUNC_ENTER();
	if (count - 1U >= 2) {
		TPD_ERROR("Invalid value! count = %zu\n", count);
		return -EINVAL;
	}
	if (copy_from_user(local, buf, 2)) {
		TPD_ERROR("copy_from_user fail.\n");
		return -1;
	}
	ret = sscanf(local, "%d", &val);
	if (ret != 1) {
		TPD_ERROR("Invalid value! ret = %d\n", ret);
		return -EINVAL;
	}
	if ((int)val >= 5) {
		TPD_ERROR("Invalid value! tmp = %d\n", val);
		return -EINVAL;
	}
	g_tran_ts.edge_reject_state = val & 0xff;
	if (g_tran_ts.mode == TRAN_SUSPEND_MODE)
		TPD_INFO("tp in sleep mode cancel this opration\n");
	else
		ctrl->ops->set_ts_mode(0x67, val & 0xff);
	return 1;
}

static const struct proc_ops tp_game_mode_fops = {
	.proc_read = tp_game_mode_read, .proc_write = tp_game_mode_write,
};
static const struct proc_ops tp_report_rate_fops = {
	.proc_read = tp_report_rate_read, .proc_write = tp_report_rate_write,
};
static const struct proc_ops tp_transient_report_rate_fops = {
	.proc_read = tp_transient_report_rate_read, .proc_write = tp_transient_report_rate_write,
};
static const struct proc_ops tp_game_state_fops = {
	.proc_read = tp_game_state_read, .proc_write = tp_game_state_write,
};
static const struct proc_ops edge_reject_switch_fops = {
	.proc_read = edge_reject_switch_proc_read, .proc_write = edge_reject_switch_proc_write,
};

/* ---- selftest ---- */
static int seq_file_demo_show(struct seq_file *m, void *v)
{
	char *data = m->private;

	if (!data) {
		TPD_INFO("selftest data is NULL;\n");
		return 0;
	}
	seq_printf(m, "%s\n", data);
	if ((int)strlen(data) <= m->count) {
		TPD_INFO("cp fac test data end free test buf\n");
		vfree(data);
	}
	return 0;
}

static int tran_selftest_data_open(struct inode *inode, struct file *file)
{
	struct tran_controller *ctrl = g_tran_ts.controller;
	void *buf;

	buf = vmalloc(0xa000);
	if (!buf) {
		TPD_ERROR("selftest_data vmalloc fail\n");
		return 0;
	}
	ctrl->selftest_data = buf;
	memset(buf, 0, 0xa000);
	ctrl->ops->get_selftest_data(buf);
	return single_open(file, seq_file_demo_show, buf);
}

static int tran_selftest_open(struct inode *inode, struct file *file)
{
	TPD_INFO("tran_selftest_open\n");
	g_tran_ts.controller->ops->selftest_open(inode, file);
	return 0;
}

static ssize_t tran_selftest_read(struct file *file, char __user *buf, size_t size, loff_t *ppos)
{
	static const char short_pass[16] = "Short Test PASS";
	static const char open_pass[15] = "Open Test PASS";
	static const char short_fail[16] = "Short Test FAIL";
	static const char open_fail[15] = "Open Test FAIL";
	const char *s, *o;
	char *page;
	int result, len;

	if (*ppos != 0)
		return 0;

	result = g_tran_ts.controller->ops->tp_selftest();
	TPD_INFO("selftest_result:%d.\n", result);

	page = kmalloc(PAGE_SIZE, GFP_KERNEL);
	if (!page)
		return -ENOMEM;

	s = (result == 1) ? short_pass : short_fail;
	o = (result == 1) ? open_pass : open_fail;
	len = sprintf(page, "%s\n%s\n", s, o);

	if (*ppos < len) {
		int ret = copy_to_user(buf, page, len);

		*ppos += len;
		kfree(page);
		return ret ? ret : len;
	}
	kfree(page);
	return 0;
}

static int tran_selftest_close(struct inode *inode, struct file *file)
{
	TPD_INFO("tran_selftest_close\n");
	return 0;
}

static const struct proc_ops tran_flash_fops = {
	.proc_open = tran_selftest_open,
	.proc_read = tran_selftest_read,
	.proc_release = tran_selftest_close,
};

static const struct proc_ops tran_fac_selftest_fops = {
	.proc_open = tran_selftest_data_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static void tran_proc_node_create(struct tran_platform *plat)
{
	TPD_FUNC_ENTER();
	if (plat && plat->selftest_node) {
		if (!proc_create(plat->selftest_node, 0666, NULL, &tran_flash_fops))
			TPD_ERROR("create selftest proc entry failed\n");
	} else if (!proc_create("tp_selftest", 0666, NULL, &tran_flash_fops)) {
		TPD_ERROR("create selftest proc entry failed\n");
	}

	if (!proc_create("tran_selftest_data", 0666, NULL, &tran_fac_selftest_fops))
		TPD_ERROR("create tran selftest proc entry failed\n");

	if (!proc_create("border_suppression", 0666, NULL, &edge_reject_switch_fops))
		TPD_ERROR("create border_suppression proc entry failed\n");

	if (!proc_create("game_state", 0666, NULL, &tp_game_state_fops))
		TPD_ERROR("Create tp game state node fail\n");
	else
		TPD_INFO("Create tp game state node success\n");

	if (!proc_create("tp_transient_report_rate_switch", 0666, NULL,
			 &tp_transient_report_rate_fops))
		TPD_ERROR("Create tp_transient_report_rate_switch node fail\n");
	else
		TPD_INFO("Create tp_transient_report_rate_switch node success\n");

	if (!proc_create("tp_report_rate_switch", 0666, NULL, &tp_report_rate_fops))
		TPD_ERROR("Create tp_report_rate_switch node fail\n");
	else
		TPD_INFO("Create tp_report_rate_switch node success\n");

	if (!proc_create("game_mode", 0666, NULL, &tp_game_mode_fops))
		TPD_ERROR("Create tp game_mode node fail\n");
	else
		TPD_INFO("Create tp game_mode node success\n");
	TPD_FUNC_EXIT();
}

static void tran_sys_node_create(void)
{
	TPD_FUNC_ENTER();
}

static void tran_node_init(struct tran_ts *ts)
{
	TPD_FUNC_ENTER();
	if (!ts->plat) {
		TPD_ERROR("tran_platform_t is NULL!\n");
		return;
	}
	tran_proc_node_create(ts->plat);
	tran_sys_node_create();
}

/* ------------------------------------------------------------------ */
/* External command interface (called from the LCM drivers)          */
/* ------------------------------------------------------------------ */
int tran_call_tp_cmd_handle(int cmd, int *arg)
{
	struct tran_controller *ctrl;

	if (!g_tran_ts.controller_ready)
		return 0;

	ctrl = g_tran_ts.controller;
	TPD_INFO("get ext cmd 0x%x\n", cmd);

	if (cmd == 0x3eb)			/* "is gesture wake enabled?" -> 0 / 2 */
		return (g_tran_ts.ops->gesture_status() != 0) << 1;

	if (cmd == 0x3ea) {			/* prepare hook */
		if (!ctrl->ext_ops->resume_by_ddi)
			return 0;
		ctrl->ext_ops->resume_by_ddi();
		return 1;
	}

	if (cmd == 0x3e9) {			/* power hook, arg: 1/2 */
		if (!arg)
			return 0;
		if (*arg == 2) {
			ctrl->ext_ops->tp_reset_level(0);
			return 1;
		}
		if (*arg == 1) {
			ctrl->ext_ops->tp_reset_level(1);
			return 1;
		}
	}
	return 0;
}
EXPORT_SYMBOL_GPL(tran_call_tp_cmd_handle);

/* ------------------------------------------------------------------ */
/* sysfs: tp_vendor / tp_firmware_version / tp_final_firmware_version */
/* ------------------------------------------------------------------ */
static ssize_t tp_final_fw_version_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	TPD_INFO("tp_final_fw_version = %s\n", final_ctp_firmware_version);
	return sprintf(buf, "%s\n", final_ctp_firmware_version);
}

static ssize_t tp_final_fw_version_store(struct device *dev, struct device_attribute *attr,
					 const char *buf, size_t count)
{
	TPD_INFO("tp_final_fw_version_store\n");
	strncpy(final_ctp_firmware_version, buf, 0xf);
	return count;
}

static ssize_t tp_vendor_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	char ic[16] = { 0 };
	size_t n, i;

	if (g_tran_ts.controller) {
		n = strlen(g_tran_ts.controller->ic);
		if (n > 15)
			n = 16;
		memcpy(ic, g_tran_ts.controller->ic, n);
		for (i = 0; i < n; i++)
			if (ic[i] >= 'a' && ic[i] <= 'z')
				ic[i] -= 0x20;

		if (g_tran_ts.supplier->vendor) {
			TPD_INFO("vendor_name:%s_%s_%02d\n", g_tran_ts.supplier->vendor, ic,
				 g_tran_ts.supplier->id);
			return sprintf(buf, "%s_%s_%02d", g_tran_ts.supplier->vendor, ic,
				       g_tran_ts.supplier->id);
		}
	}
	strcpy(buf, "UNKNOWN");
	return 7;
}

static ssize_t tp_vendor_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	TPD_FUNC_ENTER();
	return count;
}

static ssize_t tp_firmware_version_show(struct device *dev, struct device_attribute *attr,
					char *buf)
{
	struct tran_controller_ops *ops = g_tran_ts.controller->ops;
	unsigned int fw = 0, bv = 0, ic = 0;

	if (ops->get_firmware_version && ops->get_base_version) {
		fw = ops->get_firmware_version() & 0xff;
		bv = ops->get_base_version() & 0xff;
		if (ops->get_ic_version)
			ic = ops->get_ic_version();
		TPD_INFO("fw:0x%02x bv:0x%02x\n", fw, bv);
	}

	if (!strcmp("goodix", g_tran_ts.controller->vendor))
		return snprintf(buf, 0x20, "0x%02x_0x%02x,bv:0x%02x_0x%02x\n", fw, ic & 0xff,
				fw, ic & 0xff);
	return snprintf(buf, 0x20, "0x%02x,bv:0x%02x\n", fw, bv);
}

static ssize_t tp_firmware_version_store(struct device *dev, struct device_attribute *attr,
					 const char *buf, size_t count)
{
	TPD_INFO("tp_firmware_version_store\n");
	return count;
}

static DEVICE_ATTR(tp_firmware_version, 0644, tp_firmware_version_show, tp_firmware_version_store);
static DEVICE_ATTR(tp_vendor, 0644, tp_vendor_show, tp_vendor_store);
static DEVICE_ATTR(tp_final_firmware_version, 0664, tp_final_fw_version_show,
		   tp_final_fw_version_store);

static struct attribute *mtk_tp_info_attrs[] = {
	&dev_attr_tp_firmware_version.attr,
	&dev_attr_tp_vendor.attr,
	&dev_attr_tp_final_firmware_version.attr,
	NULL
};

static struct attribute_group g_mtk_paltform_group = {
	.attrs = mtk_tp_info_attrs,
};

/* ------------------------------------------------------------------ */
/* MTK platform glue                                                  */
/* ------------------------------------------------------------------ */
static int mtk_get_proximity_state(unsigned int *data)
{
	return 0;
}

static int mtk_report_proximity_event(void)
{
	return 0;
}

static int mtk_register_dsp_notify(struct tran_ts *ts)
{
	int ret;

	ts->disp_notifier.notifier_call = nvt_disp_notifier_callback;
	ret = mtk_disp_notifier_register("Tran Touch", &ts->disp_notifier);
	if (ret)
		TPD_ERROR("Failed to register disp notifier client:%d\n", ret);
	return ret;
}

static int mtk_unregister_dsp_notify(struct tran_ts *ts)
{
	int ret = mtk_disp_notifier_unregister(&ts->disp_notifier);

	if (ret)
		TPD_ERROR("Error occurred while unregistering disp_notifier.\n\n");
	return ret;
}

static int mtk_register_charger_notify(struct tran_ts *ts)
{
	ts->psy_notifier.notifier_call = mtk_power_misc_psy_event;
	power_supply_reg_notifier(&ts->psy_notifier);
	return 0;
}

static int __maybe_unused mtk_unregister_charger_notify(struct tran_ts *ts)
{
	return 0;
}

static int mtk_node_create(struct tran_ts *ts)
{
	int ret;

	TPD_FUNC_ENTER();
	ret = sysfs_create_group(&ts->pdev->dev.kobj, &g_mtk_paltform_group);
	if (ret) {
		sysfs_remove_group(&ts->pdev->dev.kobj, &g_mtk_paltform_group);
		return ret;
	}
	ret = sysfs_create_link(&platform_bus.kobj, &ts->pdev->dev.kobj, "mtk-tpd");
	TPD_FUNC_EXIT();
	return ret;
}

void proximity_init(struct tran_ts *ts)
{
	ts->ops->report_ps_event = mtk_report_proximity_event;
	g_ps_data = &ts->ps_far;
	ts->ops->get_ps_state = mtk_get_proximity_state;
	ts->ps_far = TRAN_PS_DEFAULT_FAR;
	ts->ps_near = TRAN_PS_DEFAULT_NEAR;
}

static int mtk_plat_init(struct tran_ts *ts)
{
	TPD_FUNC_ENTER();
	mtk_register_dsp_notify(ts);
	mtk_register_charger_notify(ts);
	mtk_node_create(ts);
	proximity_init(ts);
	TPD_FUNC_EXIT();
	return 0;
}

static int mtk_plat_deinit(struct tran_ts *ts)
{
	TPD_FUNC_ENTER();
	mtk_unregister_dsp_notify(ts);
	TPD_FUNC_EXIT();
	return 0;
}

/* LCM name comes from the bootloader in /chosen "atag,videolfb" */
static int mtk_find_lcm_name(char *name)
{
	struct device_node *chosen;
	const char *p;
	int len = 0;
	const char *prop;

	chosen = of_find_node_opts_by_path("/chosen", NULL);
	if (!chosen) {
		TPD_ERROR("of_chosen not found\n");
		goto fail;
	}
	prop = of_get_property(chosen, "atag,videolfb", &len);
	if (prop) {
		p = prop + 0x14;
		if (strlen(p) < 0x40)
			memcpy(name, p, strlen(p));
		if (name) {
			TPD_INFO("lcm_name=%s is find len:%d\n", p, (int)strlen(p));
			return 1;
		}
	}
	TPD_ERROR("videolfb_tag not found\n");
fail:
	TPD_ERROR("lcm name is not found.just return unknow!!!\n");
	return 0;
}

static int tran_tp_get_boot_mode(void)
{
	struct device_node *chosen;
	const unsigned int *prop;

	chosen = of_find_node_opts_by_path("/chosen", NULL);
	if (!chosen) {
		TPD_ERROR("tran_get_boot_mode error \n\n");
		return 0;
	}
	prop = of_get_property(chosen, "atag,boot", NULL);
	if (!prop) {
		TPD_ERROR("of_get_property bootmode error \n\n");
		return 0;
	}
	TPD_INFO("bootmode is %x\n", prop[2]);
	return prop[2];
}

static int mtk_get_boot_mode(void)
{
	unsigned int bootmode = tran_tp_get_boot_mode();

	if (bootmode > 9)
		return 0;
	if ((1U << bootmode) & 0x52)		/* modes 1,4,6 */
		return 0;
	if (!((1U << bootmode) & 0x304))	/* modes 2,8,9 */
		return 0;
	TPD_ERROR("bootmode=%d don't load touch !\n", bootmode);
	return 0;
}

static struct tran_platform_ops mtk_plat_ops = {
	.init = mtk_plat_init,
	.deinit = mtk_plat_deinit,
	.get_lcm_name = mtk_find_lcm_name,
	.get_boot_mode = mtk_get_boot_mode,
};

static struct tran_platform mtk_plat = {
	.selftest_node = "nvt_selftest",
	.ops = &mtk_plat_ops,
};

void init_tran_platform_info(void)
{
	g_tran_ts.plat = &mtk_plat;
}

/* ------------------------------------------------------------------ */
/* Controller matching                                                */
/* ------------------------------------------------------------------ */
static struct tran_controller *check_support_ic(struct tran_controller *ctrl, const char *name)
{
	const char * const *ic;
	int i = 0;

	if (!ctrl)
		return NULL;
	ic = ctrl->ic_list;
	if (!ic[0])
		return NULL;
	do {
		TPD_INFO("Check whether the supplier supports %s\n", ic[i]);
		if (strstr(name, ic[i])) {
			ctrl->ic = ic[i];
			ctrl->ts = &g_tran_ts;
			return ctrl;
		}
		i++;
	} while (ic[i]);
	return NULL;
}

static void match_tp_controller(void)
{
	char lcm_name[64] = { 0 };
	struct supplier_node *sup;
	struct controller_node *cn;
	struct tran_ts *ts = &g_tran_ts;

	if (ts->plat && ts->plat->ops->get_lcm_name) {
		ts->plat->ops->get_lcm_name(lcm_name);
		TPD_INFO("get_lcm_name %s\n", lcm_name);
	}

	list_for_each_entry(sup, &ts->supplier_list, list) {
		TPD_INFO("check supplier-%d %s\n", sup->id, sup->name);
		if (strstr(sup->name, lcm_name)) {
			TPD_INFO("apply supplier-%d %s\n", sup->id, sup->name);
			ts->supplier = sup;
			goto find_controller;
		}
		if (strstr(sup->name, "any")) {
			TPD_INFO("apply supplier-%d %s\n", sup->id, sup->name);
			ts->supplier = sup;
			goto find_controller;
		}
		ts->supplier = NULL;
	}
	TPD_ERROR("no supplier match!!\n");
	return;

find_controller:
	if (!ts->supplier)
		return;

	mutex_lock(&ts->list_lock);
	list_for_each_entry(cn, &ts->controller_list, list) {
		struct tran_controller *ctrl = cn->controller;

		/* original bails out here with list_lock still held */
		if (!ctrl->vendor)
			return;
		TPD_INFO("try to find %s controller\n", ctrl->vendor);
		if (strstr(sup->name, ctrl->vendor))
			ts->controller = check_support_ic(ctrl, sup->name);
	}
	mutex_unlock(&ts->list_lock);

	if (!ts->controller) {
		TPD_ERROR("no controller match exit 0\n");
		return;
	}
	TPD_INFO("start load controller vendor:%s ic:%s\n", ts->controller->vendor,
		 ts->controller->ic);
	ts->controller->ops->init();
	if (!wait_for_completion_timeout(&ts->init_done, 2000)) {
		TPD_ERROR("init controller timeout!\n");
		ts->controller = NULL;
		return;
	}
	TPD_INFO("load controller success!\n");
	ts->plat->ops->init(ts);
	gesture_init(ts);
	tran_node_init(ts);
}

static void controller_match_work(struct work_struct *work)
{
	if (g_tran_ts.controller) {
		TPD_INFO("Not allow to match controller\n");
		return;
	}
	match_tp_controller();
}

/* ------------------------------------------------------------------ */
/* Device tree / platform driver                                      */
/* ------------------------------------------------------------------ */
static void tran_parse_dt(struct device_node *np)
{
	u32 supplier_num = 0, resolution, val;
	char key[32];
	const char *name, *vendor;
	int i, ret;

	TPD_FUNC_ENTER();
	ret = of_property_read_u32(np, "supplier-num", &supplier_num);
	if (ret < 0) {
		TPD_ERROR("supplier-num: can not find!\n");
		goto exit;
	}
	TPD_INFO("supplier-num: %d\n", supplier_num);

	for (i = 0; i < (int)supplier_num; i++) {
		struct supplier_node *sup;

		memset(key, 0, sizeof(key));
		snprintf(key, 0xb, "supplier-%d", i);
		name = of_get_property(np, key, NULL);
		if (!name) {
			TPD_ERROR("supplier-%d: can not find!\n", i);
			return;
		}
		TPD_INFO("supplier-%d: %s\n", i, name);

		snprintf(key, 0x12, "supplier-vendor-%d", i);
		vendor = of_get_property(np, key, NULL);
		if (!vendor)
			TPD_INFO("supplier-vendor-%d: can not find!\n", i);
		else
			TPD_INFO("supplier-vendor-%d: %s\n", i, vendor);

		snprintf(key, 0x16, "supplier-resolution-%d", i);
		resolution = 1;
		ret = of_property_read_u32(np, key, &resolution);
		if (ret < 0) {
			TPD_ERROR("supplier-resolution-%d: can not find!\n", i);
			resolution = 1;
		}
		/* NB: the original prints the u32 with %s (format bug kept as found) */
		TPD_INFO("supplier-resolution-%d: %s\n", i, (char *)(unsigned long)resolution);

		sup = vmalloc(sizeof(*sup));
		if (!sup) {
			TPD_ERROR("request supplier_list mem failed!\n");
			goto exit;
		}
		sup->id = i;
		sup->resolution = resolution;
		sup->name = name;
		sup->vendor = vendor;
		list_add_tail(&sup->list, &g_tran_ts.supplier_list);
	}

	val = 0;
	if (of_property_read_u32(np, "psensor_function", &val) < 0)
		g_tran_ts.function &= ~1U;
	else
		g_tran_ts.function |= val;
	TPD_INFO("pesnsor_function: %s\n", (g_tran_ts.function & 1) ? "on" : "off");

	val = 0;
	ret = of_property_read_u32(np, "gesture_function", &val);
	g_tran_ts.function |= (ret >= 0) ? (val << 1) : 2;
	TPD_INFO("gesture_function: %s\n", (g_tran_ts.function & 2) ? "on" : "off");

exit:
	TPD_FUNC_EXIT();
}

static int tpd_probe(struct platform_device *pdev)
{
	TPD_FUNC_ENTER();
	if (!g_tran_ts.plat) {
		TPD_ERROR("tran platform is NULL!\n");
		TPD_FUNC_EXIT();
		return 0;
	}

	INIT_WORK(&g_tran_ts.match_work, controller_match_work);
	INIT_WORK(&g_tran_ts.resume_work, dsp_event_callback);
	INIT_WORK(&g_tran_ts.usb_work, usb_event_callback);
	init_completion(&g_tran_ts.init_done);

	tran_parse_dt(pdev->dev.of_node);

	g_tran_ts.mode = TRAN_ACTIVE_MODE;
	g_tran_ts.pdev = pdev;
	g_tran_ts.work_wq = create_singlethread_workqueue("tpd_work_queue");
	TPD_FUNC_EXIT();
	return 0;
}

static void tpd_remove(struct platform_device *pdev)
{
	struct tran_platform *plat = g_tran_ts.plat;

	if (plat && plat->ops->deinit)
		plat->ops->deinit(&g_tran_ts);
}

static void tran_shutdown(struct platform_device *pdev)
{
	struct tran_platform *plat = g_tran_ts.plat;

	TPD_FUNC_ENTER();
	if (plat && plat->ops->deinit)
		plat->ops->deinit(&g_tran_ts);
}

static const struct of_device_id touch_of_match[] = {
	{ .compatible = "mediatek,touch", },
	{ .compatible = "transsion,touch", },
	{ },
};

static const struct dev_pm_ops tpd_pm_ops = { };

static struct platform_driver tpd_driver = {
	.probe = tpd_probe,
	.remove = tpd_remove,
	.shutdown = tran_shutdown,
	.driver = {
		.name = "tran-tpd",
		.owner = THIS_MODULE,
		.of_match_table = touch_of_match,
		.pm = &tpd_pm_ops,
	},
};

static void tpd_init_work_callback(struct work_struct *work)
{
	int ret;

	TPD_FUNC_ENTER();
	ret = platform_driver_register(&tpd_driver);
	if (ret)
		TPD_ERROR("unable to register touch panel driver.\n\n");
	TPD_FUNC_EXIT();
}

static int __init tpd_device_init(void)
{
	g_tran_ts.plat = &mtk_plat;

	if (mtk_plat.ops->get_boot_mode) {
		g_tran_ts.boot_mode = mtk_plat.ops->get_boot_mode();
		if (g_tran_ts.boot_mode & ~2) {
			TPD_ERROR("bootmode don't load touch !\n");
			return 0;
		}
		TPD_INFO("bootmode %d load touch !\n", g_tran_ts.boot_mode);
	}

	g_tran_ts.init_wq = create_singlethread_workqueue("tpd_init_queue");
	INIT_WORK(&g_tran_ts.init_work, tpd_init_work_callback);
	if (!queue_work(g_tran_ts.init_wq, &g_tran_ts.init_work))
		TPD_ERROR("touch device queue_work failed res:%d\n\n", 0);
	return 0;
}

static void __exit tpd_device_exit(void)
{
	TPD_FUNC_ENTER();
	platform_driver_unregister(&tpd_driver);
	TPD_FUNC_EXIT();
}

module_init(tpd_device_init);
module_exit(tpd_device_exit);

MODULE_DESCRIPTION("Force BOOTMODE 0 -Shivelight");
MODULE_AUTHOR("<Transsion_BSP@transsion.com>");
MODULE_LICENSE("GPL");
