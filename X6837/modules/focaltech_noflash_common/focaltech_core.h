/* SPDX-License-Identifier: GPL-2.0 */
/*
 * focaltech_core.h -- FocalTech touchscreen driver (SPI, noflash) "FocalTech V4.1 20230424"
 *
 * Reconstructed from focaltech_noflash_common.ko (Transsion, FT8725).  The driver state is a plain
 * struct (the offsets of the binary's struct are not preserved).
 */
#ifndef __FOCALTECH_CORE_H__
#define __FOCALTECH_CORE_H__

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pm_wakeup.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#define FTS_DRIVER_VERSION	"FocalTech V4.1 20230424"

#define FTS_INFO(fmt, ...)	printk(KERN_INFO "[FTS_TS/I]%s:" fmt "\n", __func__, ##__VA_ARGS__)
#define FTS_ERROR(fmt, ...)	printk(KERN_ERR "[FTS_TS/E]%s:" fmt "\n", __func__, ##__VA_ARGS__)
#define FTS_DEBUG(fmt, ...)	printk("[FTS_TS]%s:" fmt "\n", __func__, ##__VA_ARGS__)
#define FTS_TEST_INFO(fmt, ...)	printk(KERN_ERR "[FTS_TS/I][TEST]%s:" fmt "\n", __func__, ##__VA_ARGS__)
#define FTS_TEST_ERROR(fmt, ...) printk(KERN_ERR "[FTS_TS/E][TEST]%s:" fmt "\n", __func__, ##__VA_ARGS__)
#define FTS_TEST_DBG(fmt, ...)	printk("[FTS_TS][TEST]%s:" fmt "\n", __func__, ##__VA_ARGS__)
#define TPD_INFO(fmt, ...)	printk("[tran_touch-INFO]%s %d:" fmt, __func__, __LINE__, ##__VA_ARGS__)

#define FTS_MAX_POINTS_SUPPORT		10
#define FTS_MAX_KEYS			4
#define FTS_MAX_COMPATIBLE_TYPE		4
#define FTS_TOUCH_DATA_LEN		0x1000
#define FTS_BUS_BUF_SIZE		0x1000
#define FTS_ONE_TCH_LEN_SPI		6	/* bus type 2: 6 bytes per point */
#define FTS_SPI_BUS			2
#define FTS_I2C_BUS			1
#define FTS_TOUCH_DOWN			0
#define FTS_TOUCH_UP			1
#define FTS_TOUCH_CONTACT		2
#define FTS_KEY_DIM			10

#define FTS_REG_CHIP_ID			0xA3
#define FTS_REG_FW_VER			0xA6
#define FTS_REG_POWER_MODE		0xA5
#define FTS_REG_GESTURE_EN		0xD0
#define FTS_REG_GESTURE_OUTPUT_ADDRESS	0xD3
#define FTS_REG_EDGE_REJECT		0x8C
#define FTS_REG_GAME_MODE		0xC3
#define FTS_REG_CHARGER_MODE		0x8B
#define FTS_REG_GLOVE_MODE_EN		0xC0
#define FTS_REG_COVER_MODE_EN		0xC1
#define FTS_REG_LCD_ESD			0xED
#define FTS_REG_ESD_FLOW		0x91
#define FTS_REG_VENDOR_ID		0xA8
#define FTS_SLEEP_IN			0x03

struct fts_ts_platform_data {
	int irq_gpio;			/* 0x00 */
	u32 irq_gpio_flags;		/* 0x04 (irq trigger flags after registration) */
	int reset_gpio;			/* 0x08 */
	u32 reset_gpio_flags;		/* 0x0c */
	bool have_key;			/* 0x10 */
	u32 key_number;			/* 0x14 */
	u32 keys[FTS_MAX_KEYS];		/* 0x18 */
	u32 key_y_coords[FTS_MAX_KEYS];	/* 0x28 */
	u32 key_x_coords[FTS_MAX_KEYS];	/* 0x38 */
	u32 x_max, y_max;		/* 0x48, 0x4c */
	u32 x_min, y_min;		/* 0x50, 0x54 */
	u32 max_touch_number;		/* 0x58 */
};

struct ts_event {
	int x;
	int y;
	int p;
	int flag;
	int id;
	int area;
	int minor;
};

struct fts_upgrade_setting {	/* upgrade_setting_list entry (0x14 bytes) */
	u8 id[2];			/* boot id */
	u8 pad[2];
	u32 max_len;
	u32 ecc_block;
	u8 ecc_ok;
	u8 boot_state;			/* value of reg 0xd0 while still in boot mode */
	u8 boot_delay;
	u8 pram_direct;
	u8 word_unit;
	u8 unk;
	u8 has_dram;
	u8 ecc_poll;
};

struct fts_upgrade {
	struct fts_ts_data *ts_data;
	const struct fts_upgrade_setting *setting;
	bool fw_from_request;		/* firmware buffer was vmalloc'ed from a request */
	u8 *fw;
	u32 fw_length;
};

struct fts_esdcheck_data {
	u8 mode:1;			/* bit0: esd check allowed */
	u8 suspend:1;			/* bit1 */
	u8 proc_busy:1;			/* bit2: apk/adb command in progress */
	u8 gesture_hold:1;		/* bit3 */
	u8 stopped:1;			/* bit4: stopped by switch/suspend */
	u8 reserved:3;
	u8 flow_cnt_last;
	u8 flow_cnt_same;
	u32 nack_cnt;
	u32 dataerror_cnt;
	u32 hardware_reset_cnt;
};

struct fts_ts_data {
	struct spi_device *spi;
	struct device *dev;
	struct input_dev *input_dev;
	struct fts_ts_platform_data *pdata;
	struct workqueue_struct *ts_workqueue;

	struct work_struct fwupg_work;
	struct work_struct initupg_work;
	struct delayed_work esdcheck_work;
	struct delayed_work prc_work;
	struct work_struct resume_work;
	wait_queue_head_t ts_waitqueue;

	struct mutex report_mutex;
	struct mutex bus_lock;
	spinlock_t irq_lock;

	/* bus */
	u8 *bus_tx_buf;
	u8 *bus_rx_buf;
	int bus_type;
	int bus_ver;
	bool dummy_byte_valid;		/* 0x30: HW reset not yet done after fw download */
	u8 *touch_buf;
	u32 touch_size;			/* bytes read per irq */
	u32 ic_info_cid[FTS_MAX_COMPATIBLE_TYPE * 2];
	u16 ic_type;

	/* chip identification */
	u8 chip_id_h, chip_id_l;
	u8 cid_type;
	u8 cid[8];			/* compatible chip ids */
	u8 fw_ver;			/* FTS_REG_FW_VER at last download */
	u8 fw_ver_base;
	u8 edge_reject_level;

	/* state */
	bool suspended;			/* 0x2d0 */
	bool fw_loading;		/* 0x2d1 */
	bool irq_disabled;		/* 0x2d2 */
	bool prc_support, prc_scheduled;
	bool glove_mode, cover_mode, charger_mode;
	bool esdcheck_support;
	bool gesture_support;
	bool ta_mode;			/* touch analysis */
	bool pen_hover;
	int irq;
	int log_level;
	int boot_mode;			/* 0 fw mode, 1 boot mode */
	int touch_point;
	int point_num;
	int key_state;
	struct ts_event events[FTS_MAX_POINTS_SUPPORT];
	int touchs;
	u8 *ta_buf;			/* copy of the touch data for the apk (touch analysis) */
	u32 ta_len;
	bool ta_flag;
	int touch_event_num;
	u32 key_mask;
	u32 point_mask;
	unsigned long intr_jiffies;
	unsigned long irq_time;

	/* proc */
	struct proc_dir_entry *proc;
	struct proc_dir_entry *proc_ta;
	const struct firmware *ini_fw;	/* Conf_MultipleTest_0N.ini */
};

extern struct fts_ts_data *fts_data;
extern struct fts_upgrade *fwupgrade;
extern struct fts_esdcheck_data fts_esdcheck_data;
extern int tran_focaltech_lcd_need_reset;

/* ---- tran_touch glue (focaltech_transsion_glue.c) ---- */
int fts_tran_boot_mode(void);
int fts_tran_res_mult(void);
u32 fts_tran_supplier_id(void);
int fts_tran_charger_state(void);
int fts_tran_edge_state(void);
bool fts_tran_gesture_armed(void);
void fts_tran_set_input(struct input_dev *input);
int fts_tran_gesture_translate(u8 code);
void fts_tran_init_finish(void);

/* ---- fts_spi.c ---- */
int fts_write(u8 *writebuf, u32 writelen);
int fts_write_reg(u8 addr, u8 value);
int fts_read(u8 *cmd, u32 cmdlen, u8 *data, u32 datalen);
int fts_read_reg(u8 addr, u8 *value);
int fts_bus_configure(struct fts_ts_data *ts_data);
int fts_spi_driver_init(void);

/* ---- fts_core.c ---- */
int fts_check_cid(struct fts_ts_data *ts_data, u8 id_h);
int fts_wait_tp_to_valid(void);
void fts_tp_state_recovery(struct fts_ts_data *ts_data);
int fts_reset_proc(int hdelayms);
void fts_irq_disable(void);
void fts_irq_enable(void);
void fts_release_all_finger(void);
int fts_ts_suspend(void);
int fts_ts_resume(void);
int fts_ts_probe_entry(struct fts_ts_data *ts_data);
int fts_ts_remove_entry(struct fts_ts_data *ts_data);
int fts_ts_probe(struct spi_device *spi);
void fts_ts_remove(struct spi_device *spi);
void fts_resume_work(struct work_struct *work);
irqreturn_t fts_irq_handler(int irq, void *data);
int fts_set_edge_reject_switch(int level);
void fts_hid2std(void);

/* ---- fts_flash.c ---- */
int fts_check_bootid(void);
int fts_dpram_write(u32 saddr, const u8 *buf, u32 len, bool wpram);
int fts_ecc_check(const u8 *buf, u32 len, u32 ecc_saddr);
int fts_fw_write_start(const u8 *buf, u32 len, bool need_reset);
int fts_fw_download(const u8 *fw, u32 len);
int fts_fw_resume(bool need_reset, int mode);
int fts_fw_recovery(void);
int fts_enter_test_environment(bool test_state);
int fts_enter_gesture_fw(void);
int fts_enter_normal_fw(void);
int fts_upgrade_bin(char *fw_name, bool force);
int fts_fwupg_init(struct fts_ts_data *ts_data);
int fts_fwupg_exit(struct fts_ts_data *ts_data);

/* ---- fts_gesture.c ---- */
int fts_gesture_readdata(struct fts_ts_data *ts_data, u8 *data);
void fts_gesture_recovery(struct fts_ts_data *ts_data);
int fts_gesture_suspend(struct fts_ts_data *ts_data);
int fts_gesture_resume(struct fts_ts_data *ts_data);
int fts_gesture_init(struct fts_ts_data *ts_data);
int fts_gesture_exit(struct fts_ts_data *ts_data);

/* ---- fts_esdcheck.c ---- */
int fts_esdcheck_init(struct fts_ts_data *ts_data);
int fts_esdcheck_exit(struct fts_ts_data *ts_data);
void fts_esdcheck_switch(struct fts_ts_data *ts_data, bool enable);
void fts_esdcheck_proc_busy(struct fts_ts_data *ts_data, bool proc_busy);
void fts_esdcheck_suspend(struct fts_ts_data *ts_data);
void fts_esdcheck_resume(struct fts_ts_data *ts_data);
bool fts_esd_is_disable(void);

/* ---- fts_ex_mode.c / fts_prc.c ---- */
int fts_ex_mode_init(struct fts_ts_data *ts_data);
int fts_ex_mode_exit(struct fts_ts_data *ts_data);
int fts_ex_mode_recovery(struct fts_ts_data *ts_data);
int fts_point_report_check_init(struct fts_ts_data *ts_data);
int fts_point_report_check_exit(struct fts_ts_data *ts_data);
void fts_prc_queue_work(struct fts_ts_data *ts_data);

/* ---- fts_sysfs.c / fts_apk_node.c ---- */
int fts_create_sysfs(struct fts_ts_data *ts_data);
int fts_remove_sysfs(struct fts_ts_data *ts_data);
int fts_create_apk_debug_channel(struct fts_ts_data *ts_data);
void fts_release_apk_debug_channel(struct fts_ts_data *ts_data);

/* ---- fts_test.c ---- */
int fts_test_init(struct fts_ts_data *ts_data);
int fts_test_exit(struct fts_ts_data *ts_data);
int tran_fts_get_SelftestResult(void);

#endif /* __FOCALTECH_CORE_H__ */
