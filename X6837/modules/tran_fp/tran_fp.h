/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion unified fingerprint driver.
 *
 * A single SPI driver probes the sensor, detects which vendor's chip is
 * fitted by reading its id with each vendor's protocol (only the vendors
 * named in the "tran_fp" dts node are tried) and then exposes the HAL
 * interface of that vendor (ioctl, uevent/netlink, sysfs) on /dev/<name>.
 */
#ifndef __TRAN_FP_H__
#define __TRAN_FP_H__

#include <linux/input.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/timer.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/completion.h>
#include <linux/proc_fs.h>
#include <linux/cpumask.h>
#include <linux/uaccess.h>

#define KEY_F28_TRAN 0xfe

#define fp_log(lvl, tag, fmt, ...) \
	printk(lvl "[Tran_FP][" tag "][%s][%d]" fmt, __func__, __LINE__, ##__VA_ARGS__)
#define fp_info(fmt, ...)  fp_log(KERN_INFO, "Info", fmt, ##__VA_ARGS__)
#define fp_dbg(fmt, ...)   fp_log(KERN_INFO, "Debug", fmt, ##__VA_ARGS__)
#define fp_err(fmt, ...)   fp_log(KERN_ERR, "Error", fmt, ##__VA_ARGS__)

/* g_fp_name_flg values (index of the detected vendor) */
enum {
	FP_VENDOR_SUNWAVE = 0,
	FP_VENDOR_FORTSENSE = 1,
	FP_VENDOR_CHIPONE = 2,
	FP_VENDOR_GOODIX = 3,
	FP_VENDOR_SILEAD = 4,
	FP_VENDOR_CDFINGER = 5,
	FP_VENDOR_OXI = 6,
	FP_VENDOR_FPC = 7,
	FP_VENDOR_FOCALTECH = 8,
	FP_VENDOR_EGIS = 9,
};

#define TRAN_FP_MISC_MINOR	228
#define TRAN_NETLINK_PROTO	30
#define TRAN_MAX_VENDOR_SPI	9

/* power supply modes (data->pwr_mode) */
enum {
	TFP_PWR_NONE = 0,
	TFP_PWR_VMCH = 1,
	TFP_PWR_GPIO = 2,
	TFP_PWR_GPIO_VQMMC = 3,
};

/* netlink messages sent to the HAL */
enum {
	TFP_MSG_IRQ = 1,
	TFP_MSG_SCREEN_OFF = 2,
	TFP_MSG_SCREEN_ON = 3,
	TFP_MSG_SILEAD_DEINIT = 5,
};

struct tran_fp_data;

struct tran_fp_key_event {
	u32 key;
	u32 value;
};

struct tran_fp_ops {
	int (*power_init)(struct tran_fp_data *d, bool on);
	int (*power_onoff)(struct tran_fp_data *d, bool on);
	int (*open_clock)(struct tran_fp_data *d);
	int (*close_clock)(struct tran_fp_data *d);
	int (*reset_sensor)(struct tran_fp_data *d, u32 low_us, u32 high_us);
	int (*shutdown_sensor)(struct tran_fp_data *d);
	void (*enable_irq)(struct tran_fp_data *d);
	void (*disable_irq)(struct tran_fp_data *d);
	int (*irq_init)(void);
	int (*proc_init)(struct tran_fp_data *d);
	int (*proc_deinit)(struct tran_fp_data *d);
	int (*customize_input)(struct tran_fp_data *d);
};

struct tran_fp_data {
	dev_t devt;
	struct spi_device *spi;
	struct platform_device *pdev;

	struct regulator *vdd;
	u32 vdd_min_uv;
	u32 vdd_max_uv;
	int pwr_gpio;
	int pwr_mode;
	int power_inited;
	int power_on;
	spinlock_t lock;
	struct list_head device_entry;

	char tee_name[0x20];
	char ic_name[0x20];

	struct input_dev *input;
	u8 *tx_buf;
	struct mutex buf_lock;
	struct mutex release_lock;
	u8 tee_affinity;
	u8 openhal_flag;
	struct sock *nl_sk;
	struct notifier_block nb;
	bool irq_enabled;
	u8 fw_info;
	u8 gf_irq_cnt;
	bool gf_inited;
	int reset_gpio;
	int irq_gpio;
	int irq;
	u32 spi_buf_size;
	struct device_node *irq_node;
	struct pinctrl *pinctrl;
	struct pinctrl_state *irq_active;
	struct pinctrl_state *reset_high;
	struct pinctrl_state *reset_low;
	struct pinctrl_state *spi_default;
	struct pinctrl_state *spi_gpio;
	int users;
	bool fp_opened;
	bool nb_registered;
	int irq_state;			/* 1: irq, 2: fp-on notify */
	struct wakeup_source *ws;
	wait_queue_head_t wq_irq_return;
	u8 screen_on;
	int report_blankon;
	bool removed;
	int cancel;
	struct miscdevice misc;
	struct work_struct work;
	struct workqueue_struct *wq;
	u32 reset_low_us;
	u32 reset_high_us;
	u32 attribute;
	struct proc_dir_entry *proc;
	int sil_irq_freed;
	int sil_resetting;
	struct completion sil_irq_done;
	struct wakeup_source *sil_ws;
	u16 sil_kmap[16];
	int sil_scr_off;
	struct proc_dir_entry *sil_proc;
	u32 sil_info[3];
	int sil_users;
	int cdf_sign_sync;
	struct timer_list cdf_timer;
	struct task_struct *cdf_thread;
	int cdf_screen_on;
	int cdf_key_mode_legacy;
	struct fasync_struct *async;
	int cdf_sign;
	int cdf_int_mode;
	int cdf_key_state;
	int cdf_mode;
	u8 fpc_wakeup_enable;
	u8 fpc_ic_exist;
	bool driver_inited;
	spinlock_t egis_lock;
	int egis_int_count;
	struct timer_list egis_timer;
	int egis_irq_flag;
	int egis_period;
	int egis_threshold;
	int egis_irq_en;
	int egis_abort;
	u32 egis_spi_clk;

	struct tran_fp_ops ops;
	const struct attribute_group *vendor_sysfs;
	int (*key_adjust)(struct tran_fp_key_event *ev, unsigned int cmd);
};

struct platform_driver;
struct platform_driver *tran_fp_platform_driver_ptr(void);
extern struct tran_fp_data *g_tran_fp_datap;
extern int g_fp_name_flg;
extern int g_tran_fp_req_irq_times;
extern u8 g_fp_vendor_id;
extern int tran_spi_speed;
extern struct mtk_chip_config tran_chip_config;
extern int tran_fp_pid;			/* HAL netlink pid */
extern u8 tran_fp_android_version;
int mtk_disp_notifier_register(const char *source, struct notifier_block *nb);
void mt_spi_enable_master_clk(struct spi_device *spidev);
void mt_spi_disable_master_clk(struct spi_device *spidev);
void set_tee_worker_threads_on_big_core(bool big_core, unsigned int mask);
cpumask_t tee_set_affinity(void);
int ff_sync_config(const void __user *arg);
void ff_log_printf(unsigned int level, const char *fmt, ...);

/* core */
int tran_fp_spi_xfer(struct tran_fp_data *d, const void *tx, void *rx, u32 len);
int tran_fp_spi_xfer2(struct tran_fp_data *d, const void *tx1, void *rx1, u32 len1,
		      const void *tx2, void *rx2, u32 len2);
int tran_fp_get_power_val(struct tran_fp_data *d, int *val);
int tran_fp_reset_sensor(struct tran_fp_data *d, u32 low_us, u32 high_us);
void tran_fp_reset_gpio_high(struct tran_fp_data *d);
int tran_fp_shutdown_sensor(struct tran_fp_data *d);
int tran_init_eint(struct tran_fp_data *d);
void tran_fp_enable_irq(struct tran_fp_data *d);
void tran_fp_disable_irq(struct tran_fp_data *d);
int tran_fp_input_init(void);
int tran_fp_report_key_nav_event(struct input_dev *dev, struct tran_fp_key_event *ev);
void tran_netlink_send(struct tran_fp_data *d, u8 msg);
int tran_get_fp_sensor_chip_id(struct tran_fp_data *d);
long tran_fp_ioctl(struct file *file, unsigned int cmd, unsigned long arg);
void tran_fasync_for_lcm_full_HBM(void);

/* per-vendor spi id readers: fill id[16] */
int gf_spi_transfer(u8 *id);
int sf_spi_transfer(u8 *id);
int cf_spi_transfer(u8 *id);
int cdf_spi_transfer(u8 *id);
int sif_spi_transfer(u8 *id);
int ftf_spi_transfer(u8 *id);
int ff_spi_transfer(u8 *id);
int of_spi_transfer(u8 *id);
int egf_spi_transfer(u8 *id);

/* vendor setup (called from chip detection) */
void tran_fp_setup_goodix(struct tran_fp_data *d, int variant);
void tran_fp_setup_sunwave(struct tran_fp_data *d, bool fortsense);
void tran_fp_setup_chipone(struct tran_fp_data *d, const u8 *id);
void tran_fp_setup_cdfinger(struct tran_fp_data *d, bool fps980);
int tran_fp_setup_fpc(struct tran_fp_data *d);
void tran_fp_setup_focaltech(struct tran_fp_data *d);
void tran_fp_setup_oxi(struct tran_fp_data *d);
void tran_fp_setup_silead(struct tran_fp_data *d, const u8 *id);
void tran_fp_setup_egis(struct tran_fp_data *d);

/* goodix */
int gf_irq_init_op(void);
irqreturn_t gf_irq(int irq, void *arg);
int gf_key_nav_adjust(struct tran_fp_key_event *ev, unsigned int cmd);
int gf_ioctl_init(struct tran_fp_data *d, void __user *arg);
/* sunwave */
irqreturn_t sf_ctl_device_irq(int irq, void *arg);
int sf_fp_irq_init(void);
int sf_key_nav_adjust(struct tran_fp_key_event *ev, unsigned int cmd);
void sf_ctl_get_version(void);
extern u8 sf_hw_ver[352];
extern char sf_ctl_version[32];
/* chipone */
irqreturn_t fpsensor_irq(int irq, void *arg);
void fpsensor_dev_cleanup(struct tran_fp_data *d);
int cf_fp_irq_deinit(void);
/* cdfinger */
void cdfinger_release_wakelock(struct tran_fp_data *d);
int cdfinger_mode_init(struct tran_fp_data *d, int mode);
void cdfinger_wake_lock(struct tran_fp_data *d, int on);
int cdf_key_nav_adjust(struct tran_fp_key_event *ev, unsigned int cmd);
int cdfinger_report_key_legacy(struct tran_fp_data *d, u8 on);
/* fpc / focaltech */
extern struct tran_fp_ff_config *ff_g_config;
int focaltech_customize_input_init(struct tran_fp_data *d);
const char *ff_ctl_get_version(void);
irqreturn_t ff_ctl_device_irq(int irq, void *arg);
/* silead */
int silfp_keyevent(struct tran_fp_data *d, struct tran_fp_key_event *ev);
void silfp_pwdn(struct tran_fp_data *d, u8 mode);
void silfp_wakelock_ctl(struct tran_fp_data *d, u8 on);
irqreturn_t silfp_irq_handler(int irq, void *arg);
int silfp_proc_create_node(struct tran_fp_data *d);
int slf_write_reg(void *cfg, u8 reg, u32 val);
extern u8 silfp_dev_init_d[0x30];
extern int sil_debug_level;
extern char sil_vendor_name[32];
/* egis */
int egisfp_interrupt_init(struct tran_fp_data *d, u32 mode, u32 period, u32 threshold);
int egisfp_interrupt_free(struct tran_fp_data *d);
int egf_key_nav_adjust(struct tran_fp_key_event *ev, unsigned int cmd);

/* focaltech driver configuration (FF_IOC_SYNC_CONFIG, 0x58 bytes) */
struct tran_fp_ff_config {
	u8 report_key_enable;		/* [0] */
	u8 pad0[3];
	u32 keycode[8];			/* +4 .. +0x20 */
	u8 no_spi_master;		/* +0x24 */
	u8 pad1[3];
	u16 spi_bus;			/* +0x28 */
	u8 pad2[0x54 - 0x2a];
	u8 log_uevent;			/* +0x54 */
	u8 pad3[3];
};

#endif /* __TRAN_FP_H__ */
