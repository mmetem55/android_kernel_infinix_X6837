/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ilitek_v3.h -- ILITEK TDDI driver (Transsion tran_touch flavour), SPI only
 *
 * Reverse-engineered from ilitek_common.ko; the binary's source path was
 * drivers/input/touchscreen/tran_touch/vendor/ilitek/ilitek_common/ilitek_v3.c
 *
 * This header grows batch by batch. Member names come from log strings where
 * possible; `0xNNN` gives the offset in the original `struct ilitek_ts_data`
 * (allocated with devm_kzalloc(spi, 0x930, GFP_KERNEL) in ilitek_spi_probe).
 */
#ifndef __ILITEK_V3_H__
#define __ILITEK_V3_H__

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/wait.h>
#include <linux/vmalloc.h>
#include <linux/unaligned.h>
#include <linux/stddef.h>
#include <linux/firmware.h>
#include <linux/workqueue.h>

#define ipio_info(fmt, ...)	printk(KERN_INFO "ILITEK: (%s, %d): " fmt, __func__, __LINE__, ##__VA_ARGS__)
#define ipio_err(fmt, ...)	printk(KERN_ERR "ILITEK: (%s, %d): " fmt, __func__, __LINE__, ##__VA_ARGS__)
#define ipio_debug(fmt, ...)						\
	do {								\
		if (debug_en)						\
			printk(KERN_INFO "ILITEK: (%s, %d): " fmt, __func__, __LINE__, ##__VA_ARGS__); \
	} while (0)

/* tran_touch glue (see ilitek_transsion_glue.c / tran_touch.c) */
struct tran_controller;
extern struct tran_controller ili7807_controller;

#define TPD_ERROR(fmt, ...)	printk(KERN_ERR "[tran_touch-ERROR]%s %d:" fmt, __func__, __LINE__, ##__VA_ARGS__)
#define TPD_INFO(fmt, ...)	printk("[tran_touch-INFO]%s %d:" fmt, __func__, __LINE__, ##__VA_ARGS__)

/* IRQ trigger helpers: irq flags are IRQF_TRIGGER_* | IRQF_ONESHOT (0x2000) */
#define ILI_IRQ_TRIGGER_RISING	1
#define ILI_IRQ_TRIGGER_FALLING	2

/* ---- bus descriptor (global `hwif` in .data) ---- */
#define ILI_BUS_I2C		0x18
#define ILI_BUS_SPI		0x1c

struct ilitek_hwif_info {
	u8 bus_type;				/* 0x00  0x1c = SPI */
	const char *name;			/* 0x08  "mtk-tpd" */
	struct module *owner;			/* 0x10 */
	const struct of_device_id *of_match_table; /* 0x18  { "tchip,ilitek" } */
	void *reserved;				/* 0x20 */
	int (*plat_probe)(void);		/* 0x28  ilitek_plat_probe */
	int (*plat_remove)(void);		/* 0x30  ilitek_plat_remove */
	struct spi_driver *bus_drv;		/* 0x38  allocated in ili_interface_dev_init */
};

/* ---- IC description (static `chip` in .data) ---- */
struct ilitek_ic_info {
	u8  pid;			/* 0x00 */
	u8  id_h;			/* 0x01 */
	u16 type;			/* 0x02 */
	u16 f_04;			/* 0x04 */
	u16 slave_id;			/* 0x06 */
	u32 slave_pid;			/* 0x08 */
	u32 pid_full;			/* 0x0c  PID read from pid_addr */
	u32 pid_addr;			/* 0x10  0x4009c */
	u32 chip_id;			/* 0x14 */
	u32 wdt_addr;			/* 0x18  0x44008 */
	u32 pc_counter_addr;		/* 0x1c  0x51010 */
	u32 reset_addr;			/* 0x20  0x40050 */
	u32 otp_addr;			/* 0x24  0x400a0 */
	u32 ana_addr;			/* 0x28  0x400a4 */
	u32 otp_id;			/* 0x2c */
	u32 ana_id;			/* 0x30 */
	u32 fw_ver;			/* 0x34  major.minor.build.rev (big endian packed) */
	u32 core_ver;			/* 0x38 */
	u32 fw_mp_ver;			/* 0x3c */
	u32 max_count;			/* 0x40  0x1ffff */
	u32 reset_key;			/* 0x44  0x19878 */
	u16 wdt_key;			/* 0x48  0x9881 */
	u32 dma_reset;			/* 0x4c  0x2000 */
	u8  no_bk_shift;		/* 0x50 */
};

/* ---- report/command lengths per protocol version (static `protocol_info[8]`) ---- */
struct ilitek_protocol_info {
	u32 ver;			/* 0x00 */
	u32 fw_ver_len;			/* 0x04 */
	u32 pro_ver_len;		/* 0x08 */
	u32 tp_info_len;		/* 0x0c */
	u32 key_info_len;		/* 0x10 */
	u32 panel_info_len;		/* 0x14 */
	u32 core_ver_len;		/* 0x18 */
	u32 func_ctrl_len;		/* 0x1c */
	u32 window_len;			/* 0x20 */
	u32 cdc_len;			/* 0x24 */
	u32 mp_info_len;		/* 0x28 */
};

#include "ilitek_state.h"

/* raw access to a not-yet-named member (offset as in the binary) */
#define ILF(off, type)	(*(type *)((char *)ilits + (off)))

typedef int (*ili_wrapper_t)(u8 *wdata, u32 wlen, u8 *rdata, u32 rlen, bool spi_irq, bool i2c_delay);
typedef int (*ili_sw_t)(struct spi_device *spi, u8 *tx, u32 wlen, u8 *rx, u32 rlen);

extern struct ilitek_ts_data *ilits;
extern struct ilitek_hwif_info hwif;
extern bool debug_en;
extern struct workqueue_struct *esd_wq, *bat_wq, *ini_wq;
extern struct delayed_work esd_work, bat_work, ini_work;

/* ---- plat layer (ili_plat.c) ---- */
int ilitek_plat_probe(void);
int ilitek_plat_remove(void);
void ilitek_reset_output(int level);
void ili_tp_reset(void);
int ili_irq_register(int type);
void ili_irq_enable(void);
void ili_irq_disable(void);
void ili_irq_unregister(void);
void ili_dev_remove(bool is_spi_remove);
int ili_tddi_init(void);
int ili_report_handler(void);
int ili_spi_pll_clk_wakeup(void);
int ili_sleep_handler(int mode);
void tran_request_ini_file(struct work_struct *work);
void ili_notify_tran_init_finish(void);	/* glue layer */
int ili_interface_dev_init(struct ilitek_hwif_info *info);
int ilitek_commmon_init(void);
int ili_ts_suspend(void);
int ili_ts_resume(void);


/* ---- tran_touch glue helpers (ilitek_transsion_glue.c) ---- */
int ili_tran_gesture_armed(void);
int ili_tran_boot_mode(void);
int ili_tran_res_mult(void);
int ili_tran_gesture_translate(u16 code);
int ili_tran_edge_state(void);
int ili_tran_game_state(void);
u32 ili_tran_supplier_id(void);
void ili_tran_set_input(struct input_dev *input);
void ili_ic_func_ctrl_reset(void);

/* ---- core (ili_core.c) ---- */
int ili_reset_ctrl(int mode);
int ili_cascade_reset_ctrl(int mode);
int ili_wq_esd_spi_check(void);
int ili_wq_ctrl(int type, int enable);
int ili_switch_tp_mode(u32 mode);
int ili_fw_upgrade_handler(void);
void ili_touch_release_all_point(void);
void ili_resume_by_ddi(void);
void ilitek_resume_by_ddi_work(struct work_struct *work);
int ili_input_register(void);
int ili_input_pen_register(void);
int ili_fw_upgrade(int mode);
int ili_ic_func_ctrl(const char *name, int ctrl);
int ili_ic_check_busy(int count, int delay, bool is_irq);
int ili_ic_dummy_check(void);
int ili_ic_get_info(void);
int ili_ic_whole_reset(bool ice_reset, bool flash);
int ili_ic_code_reset(bool ice_reset);
int ili_ice_mode_ctrl(bool enable, bool mcu);
int ili_set_tp_data_len(int format, bool ice, u8 *type);


/* ---- bus access through the hooks bound at probe ---- */
static inline int ili_wr(u8 *wdata, u32 wlen, u8 *rdata, u32 rlen, bool spi_irq)
{
	return ((ili_wrapper_t)ilits->wrapper)(wdata, wlen, rdata, rlen, spi_irq, false);
}

/* ---- ili_spi.c ---- */
int ili_spi_write_then_read_split(struct spi_device *spi, u8 *txbuf, u32 wlen, u8 *rxbuf, u32 rlen);
int ili_spi_wrapper(u8 *wdata, u32 wlen, u8 *rdata, u32 rlen, bool spi_irq, bool unused);
int ili_ice_mode_write(u32 addr, u32 data, u32 len);
int ili_ice_mode_read(u32 addr, u32 *data, u32 len);
int ili_ice_mode_write_by_mode(u32 addr, u32 data, u32 len);
int ili_ice_mode_read_by_mode(u32 addr, u32 *data);
int ili_ice_mode_bit_mask_write(u32 addr, u32 mask, u32 value);
void ili_cascade_sync_ctrl(bool start);
int ili_set_bypass_mode(bool mcu);
int ili_ice_mode_ctrl_by_mode_spi(bool enable, bool mcu, int mode);
int ili_ice_mode_ctrl_by_mode_i2c(bool enable, bool mcu);
int ili_ice_mode_ctrl_by_mode(bool enable, bool mcu);
void ili_mspi_init(void);
void ili_dma_write_setting(void);
void ili_trigger_mspi(void);
void ili_mspi_set_slave_to_qual_mode(void);
int ili_mspi_write_slave_register(u32 addr, u32 data, int len);
void ili_mspi_read_slave_register(u32 addr, u32 *data, int len);
void ili_spi_ms_register_read(u32 addr, u32 *data, u32 len, bool slave);
void ili_spi_ice_mode_read(u32 addr, u32 *data, u32 len, bool slave);

/* ---- ili_ic.c ---- */
extern struct ilitek_ic_info chip;
extern struct ilitek_protocol_info protocol_info[8];
struct ilitek_dma_cfg;
int ili_ic_func_ctrl_export(const char *func, int ctrl);
void ili_wdt_reset_status(bool open_ice, bool close_ice);
void ili_get_dma1_config(struct ilitek_dma_cfg *d);
void ili_set_dma1_config(struct ilitek_dma_cfg *d);
void ili_ic_set_ddi_reg_onepage(u8 page, u8 reg, u8 data, bool mcu);
void ili_ic_get_ddi_reg_onepage(u8 page, u8 reg, u8 *data, bool mcu);
void ili_ic_get_pc_counter(int stat);
int ili_ic_int_trigger_ctrl(bool level);
int ili_ic_check_int_level(bool high);
int ili_ic_check_int_pulse(bool unused);
int ili_ic_get_project_id(u8 *pdata, int size);
int ili_ic_get_core_ver(void);
int ili_ic_get_fw_ver(void);
int ili_ic_get_protocl_ver(void);
int ili_ic_get_tp_info(void);
int ili_ic_get_panel_info(void);
int ili_ic_get_all_info(void);
int ili_cascade_ic_get_info(bool open_ice, bool close_ice);
int ili_ic_report_rate_set(u8 mode);
int ili_ic_report_rate_get(void);
int ili_ic_report_rate_register_set(void);
int ili_ic_check_debug_lite_support(int format, bool unused, u8 *dtype);
void ili_fw_uart_ctrl(u8 ctrl);
int ili_ic_init(void);
void ili_dump_data(void *data, int type, int len, int row_len, const char *name);

/* ---- ili_report.c ---- */
int ili_calc_packet_checksum(u8 *packet, u32 len);
void ili_touch_press(u32 x, u32 y, u32 pressure, u16 id);
void ili_touch_release(u32 x, u32 y, u16 id);
void ili_report_ap_mode(u8 *buf, u32 len);
void ili_debug_mode_report_point(u8 *buf);
void ili_report_debug_mode(u8 *buf, u32 len);
void ili_report_debug_lite_mode(u8 *buf, u32 len);
void ili_report_pen_ap_mode(u8 *buf, u32 len);
void ili_report_pen_debug_mode(u8 *buf, u32 len);
void ili_pen_demo_mode_report_point(u8 *buf, u32 len, u8 sub);
void ili_pen_debug_mode_report_point(u8 *buf, u32 len, u8 sub);
void ilitek_tddi_touch_customer_data_parsing(u8 *buf);
void ilitek_tddi_touch_send_debug_data(u8 *buf, int len);
void ili_report_gesture_mode(u8 *buf, int len);
void ili_report_proximity_mode(u8 *buf);
void ili_report_i2cuart_mode(u8 *buf, int len);
void ili_demo_debug_info_id0(u8 *buf, int len);
void ili_demo_debug_info_mode(u8 *buf, int len);

/* ---- ili_gesture.c ---- */
void dma_clear_reg_setting(void);
void dma_trigger_reg_setting(u32 reg_addr, u32 flash_addr, u32 copy_size);
int ili_move_mp_code_flash(void);
int ili_move_mp_code_iram(void);
int ili_proximity_near(int mode);
int ili_proximity_far(int mode);
void ili_gesture_recovery(void);
int ili_move_gesture_code_flash(u32 mode);
int ili_move_gesture_code_iram(u32 mode);
void ili_set_gesture_symbol(void);
void ili_gesture_fail_reason(u8 enable);
int ili_touch_esd_gesture_flash(void);
int ili_touch_esd_gesture_iram(void);
u8 ili_func_ctrl_rec_get(const char *name);
void ili_func_ctrl_rec_set(const char *name, u8 state);

/* ---- ili_fw.c ---- */
int ilitek_fw_calc_file_crc(u8 *fw);
int ili_fw_dump_iram_data(u32 start, u32 end, bool save, bool mcu);
int ilitek_tddi_fw_iram_read(u8 *buf, u32 start, int len);
void ili_fw_read_flash_info(void);
void ilitek_tddi_flash_protect(void);
void ili_flash_clear_dma(void);
void ili_flash_dma_write(void);
int ili_fw_dump_flash_data(void);

/* ---- ili_mp.c ---- */
int ili_katoi(const char *s);
u32 ili_str2hex(const char *s);
int ili_mp_test_main(char *apk, bool lcm_on);
int ili_mp_test_handler(char *apk, bool lcm_on);
int ili_get_tp_recore_data(int mode);
int ili_get_tp_recore_ctrl(int cmd);
int ili_tp_data_mode_ctrl(u8 *p);
int ili_mp_lcm_off_env_ctrl(u8 on);
int ili_cascade_rw_tp_reg(bool slave, bool write, u32 addr, u32 data, u32 len, u32 *rbuf);

int ili_node_init(void);

/* ---- ili_node.c ---- */
extern char g_user_buf[0x1000];
void ilitek_debug_node_buff_control(int enable);
void ili_node_exit(void);
int ili_core_spi_setup(int num);

#endif /* __ILITEK_V3_H__ */
