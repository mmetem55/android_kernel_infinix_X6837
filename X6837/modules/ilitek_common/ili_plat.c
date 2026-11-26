// SPDX-License-Identifier: GPL-2.0
/*
 * ili_plat.c -- platform layer: GPIO/IRQ setup, ISR, SPI bus glue, probe/remove.
 * Batch 1 of the ilitek_common.ko reconstruction (see ../NOTES.md).
 */
#include "ilitek_v3.h"

struct ilitek_ts_data *ilits;
bool debug_en;
EXPORT_SYMBOL(debug_en);

struct workqueue_struct *esd_wq, *bat_wq, *ini_wq;
struct delayed_work esd_work, bat_work, ini_work;

/* "tchip,ilitek" is the only compatible; hwif.of_match_table points at it */
static const struct of_device_id tp_match_table[] = {
	{ .compatible = "tchip,ilitek", },
	{ },
};

static const struct spi_device_id tp_spi_id[] = {
	{ "mtk-tpd", 0 },
	{ },
};

/* SPI clock selection table, indexed by ili_core_spi_setup(): 1..15 MHz */
static const u32 spi_clk_table[15] = {
	1000000, 2000000, 3000000, 4000000, 5000000,
	6000000, 7000000, 8000000, 9000000, 10000000,
	11000000, 12000000, 13000000, 14000000, 15000000,
};

/* ------------------------------------------------------------------ */
/* GPIO helpers                                                       */
/* ------------------------------------------------------------------ */
void ilitek_reset_output(int level)
{
	ipio_info("\n");
	if (ilits->tp_rst < 0x200)
		gpiod_direction_output_raw(gpio_to_desc(ilits->tp_rst), level);
}

/* Hardware reset pulse: high 1 ms, low 5 ms, high, then rst_edge_delay * 1 ms */
void ili_tp_reset(void)
{
	int i;

	ipio_info("edge delay = %d\n", ilits->rst_edge_delay);

	gpiod_direction_output_raw(gpio_to_desc(ilits->tp_rst), 1);
	usleep_range(1000, 1150);
	gpiod_set_raw_value(gpio_to_desc(ilits->tp_rst), 0);
	usleep_range(5000, 5550);
	gpiod_set_raw_value(gpio_to_desc(ilits->tp_rst), 1);
	for (i = ilits->rst_edge_delay; i != 0; i--)
		usleep_range(1000, 1150);
}

/* ilitek_plat_gpio_register() was inlined into ilitek_plat_probe() */
static int ilitek_plat_gpio_register(void)
{
	struct device_node *np = ilits->dev->of_node;
	int ret = 0;

	ilits->tp_int = of_get_named_gpio(np, "touch,irq-gpio", 0);
	ilits->tp_rst = of_get_named_gpio(np, "touch,reset-gpio", 0);

	ipio_info("TP INT: %d\n", ilits->tp_int);
	ipio_info("TP RESET: %d\n", ilits->tp_rst);

	if (!gpio_is_valid(ilits->tp_int)) {
		ipio_err("Invalid INT gpio: %d\n", ilits->tp_int);
		return -EBADR;
	}
	if (!gpio_is_valid(ilits->tp_rst)) {
		ipio_err("Invalid RESET gpio: %d\n", ilits->tp_rst);
		return -EBADR;
	}

	ret = gpio_request(ilits->tp_int, "TP_INT");
	if (ret < 0) {
		ipio_err("Request IRQ GPIO failed, ret = %d\n", ret);
		gpio_free(ilits->tp_int);
		ret = gpio_request(ilits->tp_int, "TP_INT");
		if (ret < 0) {
			ipio_err("Retrying request INT GPIO still failed , ret = %d\n", ret);
			return ret;
		}
	}

	ret = gpio_request(ilits->tp_rst, "TP_RESET");
	if (ret < 0) {
		ipio_err("Request RESET GPIO failed, ret = %d\n", ret);
		gpio_free(ilits->tp_rst);
		ret = gpio_request(ilits->tp_rst, "TP_RESET");
		if (ret < 0) {
			ipio_err("Retrying request RESET GPIO still failed , ret = %d\n", ret);
			return ret;
		}
	}

	gpiod_direction_input(gpio_to_desc(ilits->tp_int));
	return ret;
}

/* ------------------------------------------------------------------ */
/* IRQ                                                                */
/* ------------------------------------------------------------------ */
static irqreturn_t ilitek_plat_isr_top_half(int irq, void *dev_id)
{
	if (irq != ilits->irq_num) {
		ipio_err("Incorrect irq number (%d)\n", irq);
		return IRQ_NONE;
	}

	if (atomic_read(&ilits->cmd_int_check) == 1) {
		atomic_set(&ilits->cmd_int_check, 0);
		ipio_debug("CMD INT detected, ignore\n");
		wake_up(&ilits->inq);
		return IRQ_HANDLED;
	}

	if (ilits->prox_near) {
		ipio_debug("Proximity event, ignore interrupt!\n");
		return IRQ_HANDLED;
	}

	ipio_debug("report: %d, rst: %d, fw: %d, switch: %d, mp: %d, sleep: %d, esd: %d, igr:%d\n",
		   ilits->report, atomic_read(&ilits->tp_reset), atomic_read(&ilits->fw_stat),
		   atomic_read(&ilits->tp_sw_mode), atomic_read(&ilits->mp_stat),
		   atomic_read(&ilits->tp_sleep), atomic_read(&ilits->esd_stat),
		   atomic_read(&ilits->ignore_report));

	if (ilits->report && !atomic_read(&ilits->tp_reset) &&
	    !atomic_read(&ilits->ignore_report) && !atomic_read(&ilits->fw_stat) &&
	    !atomic_read(&ilits->tp_sw_mode) && !atomic_read(&ilits->mp_stat) &&
	    !atomic_read(&ilits->tp_sleep) && !atomic_read(&ilits->esd_stat))
		return IRQ_WAKE_THREAD;

	ipio_debug("ignore interrupt !\n");
	return IRQ_HANDLED;
}

static irqreturn_t ilitek_plat_isr_bottom_half(int irq, void *dev_id)
{
	if (mutex_is_locked(&ilits->touch_mutex)) {
		ipio_debug("touch is locked, ignore\n");
		return IRQ_HANDLED;
	}
	mutex_lock(&ilits->touch_mutex);
	ili_report_handler();
	mutex_unlock(&ilits->touch_mutex);
	return IRQ_HANDLED;
}

void ili_irq_disable(void)
{
	unsigned long flag;

	spin_lock_irqsave(&ilits->irq_spin, flag);
	if (ilits->irq_stat != 0) {
		if (ilits->irq_num == 0) {
			ipio_err("gpio_to_irq (%d) is incorrect\n", ilits->irq_num);
		} else {
			disable_irq_nosync(ilits->irq_num);
			ilits->irq_stat = 0;
			ipio_debug("Disable irq success\n");
		}
	}
	spin_unlock_irqrestore(&ilits->irq_spin, flag);
}

void ili_irq_enable(void)
{
	unsigned long flag;

	spin_lock_irqsave(&ilits->irq_spin, flag);
	if (ilits->irq_stat != 1) {
		if (ilits->irq_num == 0) {
			ipio_err("gpio_to_irq (%d) is incorrect\n", ilits->irq_num);
		} else {
			enable_irq(ilits->irq_num);
			ilits->irq_stat = 1;
			ipio_debug("Enable irq success\n");
		}
	}
	spin_unlock_irqrestore(&ilits->irq_spin, flag);
}

void ili_irq_unregister(void)
{
	devm_free_irq(ilits->dev, ilits->irq_num, NULL);
}

int ili_irq_register(int type)
{
	static bool get_irq_pin;
	int ret = 0;

	ilits->irq_stat = 0;

	if (!get_irq_pin) {
		ilits->irq_num = gpiod_to_irq(gpio_to_desc(ilits->tp_int));
		get_irq_pin = true;
	}

	ipio_info("ilits->irq_num = %d\n", ilits->irq_num);

	ret = devm_request_threaded_irq(ilits->dev, ilits->irq_num,
					ilitek_plat_isr_top_half,
					ilitek_plat_isr_bottom_half,
					type | IRQF_ONESHOT, "ilitek", NULL);

	if (type == IRQF_TRIGGER_RISING)
		ipio_info("IRQ TYPE = IRQF_TRIGGER_RISING\n");
	if (type == IRQF_TRIGGER_FALLING)
		ipio_info("IRQ TYPE = IRQF_TRIGGER_FALLING\n");

	if (ret != 0)
		ipio_err("Failed to register irq handler, irq = %d, ret = %d\n", ilits->irq_num, ret);

	ilits->irq_stat = 1;
	return ret;
}

/* ------------------------------------------------------------------ */
/* suspend / resume entry points (called through tran_touch's ops)    */
/* ------------------------------------------------------------------ */
int ili_ts_suspend(void)
{
	int ret = ili_sleep_handler(1);

	if (ret < 0)
		ipio_err("TP suspend failed\n");
	return ret;
}

int ili_ts_resume(void)
{
	int ret = ili_sleep_handler(2);

	if (ret < 0)
		ipio_err("TP resume failed\n");
	return ret;
}

/* ------------------------------------------------------------------ */
/* platform probe / remove (hwif.plat_probe / plat_remove)            */
/* ------------------------------------------------------------------ */
int ilitek_plat_probe(void)
{
	int ret;

	ipio_info("platform probe\n");

	if (ilitek_plat_gpio_register() < 0)
		ipio_err("Register gpio failed\n");

	ili_irq_register(ilits->irq_tri_type);

	ret = ili_tddi_init();
	if (ret < 0) {
		ipio_err("ILITEK Driver probe failed\n");
		devm_free_irq(ilits->dev, ilits->irq_num, NULL);
		return -ENODEV;
	}

	/* the MP ini is requested 5 s (0x4e2 jiffies @ HZ=250) after probe */
	ini_wq = alloc_workqueue("load_ini", WQ_MEM_RECLAIM, 0);
	INIT_DELAYED_WORK(&ini_work, tran_request_ini_file);
	if (!queue_delayed_work(ini_wq, &ini_work, 0x4e2))
		ipio_info("ini request was already on queue\n");

	ilits->resume_wait = 0;
	init_completion(&ilits->resume_done);

	/* tell tran_touch the controller finished loading (ts->ops->controller_init_finish) */
	ili_notify_tran_init_finish();

	ipio_info("ILITEK Driver loaded successfully!#");
	return 0;
}

int ilitek_plat_remove(void)
{
	ipio_info("remove plat dev\n");
	if (ini_wq) {
		cancel_delayed_work_sync(&ini_work);
		flush_workqueue(ini_wq);
		destroy_workqueue(ini_wq);
	}
	ili_dev_remove(true);
	return 0;
}

/* Release everything allocated in ilitek_spi_probe() and the helper workqueues */
void ili_dev_remove(bool is_spi_remove)
{
	struct spi_driver *drv;

	ipio_info("remove ilitek dev\n");
	if (!ilits)
		return;

	gpio_free(ilits->tp_int);
	gpio_free(ilits->tp_rst);

	if (esd_wq) {
		cancel_delayed_work_sync(&esd_work);
		flush_workqueue(esd_wq);
		destroy_workqueue(esd_wq);
	}
	if (bat_wq) {
		cancel_delayed_work_sync(&bat_work);
		flush_workqueue(bat_wq);
		destroy_workqueue(bat_wq);
	}
	if (ilits->ws)
		wakeup_source_unregister(ilits->ws);

	kfree(ilits->tr_buf);
	kfree(ilits->gcoord);

	/* ili_interface_dev_exit() */
	drv = ilits->hwif->bus_drv;
	ipio_info("remove spi dev\n");
	kfree(ilits->update_buf);
	kfree(ilits->spi_tx);
	kfree(ilits->spi_rx);
	if (drv && is_spi_remove) {
		driver_unregister(&drv->driver);
		kfree(drv);
	}
}

/* ------------------------------------------------------------------ */
/* SPI bus glue                                                       */
/* ------------------------------------------------------------------ */
int ili_core_spi_setup(int num)
{
	u32 freq;
	int ret;

	if (num > 14) {
		ipio_err("Invaild clk freq, set default clk freq\n");
		num = 7;
	}
	freq = spi_clk_table[num];
	ipio_info("spi clock = %d\n", freq);

	ilits->spi->mode = SPI_MODE_0;
	ilits->spi->bits_per_word = 8;
	ilits->spi->max_speed_hz = freq;

	ret = spi_setup(ilits->spi);
	if (ret < 0) {
		ipio_err("Failed to setup spi device\n");
		return -ENODEV;
	}

	ipio_info("name = %s, bus_num = %d,cs = %d, mode = %d, speed = %d\n",
		  ilits->spi->modalias, ilits->spi->controller->bus_num,
		  spi_get_chipselect(ilits->spi, 0), ilits->spi->mode, ilits->spi->max_speed_hz);
	return 0;
}

static int ilitek_spi_probe(struct spi_device *spi)
{
	ipio_info("ilitek spi probe\n");

	if (!spi) {
		ipio_err("spi device is NULL\n");
		return -ENODEV;
	}

	ilits = devm_kzalloc(&spi->dev, sizeof(*ilits), GFP_KERNEL);
	if (IS_ERR_OR_NULL(ilits)) {
		ipio_err("Failed to allocate ts memory, %ld\n", PTR_ERR(ilits));
		return -ENOMEM;
	}

	if (spi->controller->flags & SPI_CONTROLLER_HALF_DUPLEX) {
		ipio_err("Full duplex not supported by master\n");
		return -EIO;
	}

	ilits->update_buf = kzalloc(0x40000, GFP_KERNEL | GFP_DMA);
	if (!ilits->update_buf) {
		ipio_err("fw kzalloc error\n");
		return -ENOMEM;
	}

	ilits->tr_buf = kzalloc(0x1800, GFP_KERNEL | GFP_DMA);
	if (IS_ERR_OR_NULL(ilits->tr_buf)) {
		ipio_err("failed to allocate touch report buffer\n");
		return -ENOMEM;
	}

	ilits->spi_tx = kzalloc(0x1800, GFP_KERNEL | GFP_DMA);
	if (IS_ERR_OR_NULL(ilits->spi_tx)) {
		ipio_err("Failed to allocate spi tx buffer\n");
		return -ENOMEM;
	}

	ilits->spi_rx = kzalloc(0x1800, GFP_KERNEL | GFP_DMA);
	if (IS_ERR_OR_NULL(ilits->spi_rx)) {
		ipio_err("Failed to allocate spi rx buffer\n");
		return -ENOMEM;
	}

	ilits->gcoord = kzalloc(0x38, GFP_KERNEL);
	if (IS_ERR_OR_NULL(ilits->gcoord)) {
		ipio_err("Failed to allocate gresture coordinate buffer\n");
		return -ENOMEM;
	}

	ilits->spi = spi;
	ilits->dev = &spi->dev;
	ilits->hwif = &hwif;

	/* defaults (values read from the binary) */
	ilits->bus_name = "SPI";
	ilits->spi_write_then_read = ili_spi_write_then_read_split;
	ilits->wrapper = ili_spi_wrapper;
	ilits->mp_move_code = ili_move_mp_code_iram;
	ilits->gesture_move_code = ili_move_gesture_code_iram;
	ilits->esd_check = ili_wq_esd_spi_check;
	ilits->esd_gesture = ili_touch_esd_gesture_iram;
	ilits->int_check = ili_ic_check_int_pulse;
	ilits->ctrl_hook = ili_ice_mode_ctrl_by_mode_spi;
	ilits->int_pulse = 1;
	ilits->f_762 = 0;
	ILF(0xdb, u32) = 0;
	ILF(0x101, u32) = 1;
	ilits->esd_enable = 0;
	ilits->gesture_mode = 4;
	ILF(0xc8, u32) = 2;
	ilits->irq_timer = 600;
	/* stock ilitek_spi_probe: str #2 @ +0x640 (IRQF_TRIGGER_FALLING) */
	ilits->irq_tri_type = IRQF_TRIGGER_FALLING;
	/* stock ilitek_spi_probe: str #1 @ +0x808. Resume then re-downloads the AP firmware
	 * (ilitek_resume_by_ddi_work); with 0 only a HW reset is done and the IC (gesture code still
	 * in IRAM) stays dead until the first touch triggers spi recovery, ~4 s later. */
	ilits->fw_update_flash = 1;
	ILF(0x102, u8) = 0;
	ILF(0xec, u16) = 1;
	/* stock ilitek_spi_probe: strh #1 @ +0x760 -> report = 1, gesture_on = 0 */
	ilits->report = 1;
	ilits->gesture_on = 0;
	ilits->debug_frame_mode = 0;
	ilits->pingpong_en = 0;
	ilits->info_from_hex = 1;
	ilits->f_821 = 1;
	ilits->f_65d = ilits->f_65e = 1;
	ilits->f_65f = 1;
	ILF(0x76c, u16) = 0xffff;
	ilits->f_76e |= 7;
	ilits->reset_mode = 3;
	ilits->rst_edge_delay = 10;
	ilits->tp_data_fmt = 0;
	ilits->tp_data_len = 0x2b;

	if (ili_core_spi_setup(9) < 0)
		return -EINVAL;

	return ilits->hwif->plat_probe();
}

static void ilitek_spi_remove(struct spi_device *spi)
{
	ipio_info("\n");
}

/* Register the SPI driver described by `hwif` (called from tran_touch via ops->init) */
int ili_interface_dev_init(struct ilitek_hwif_info *info)
{
	struct spi_driver *drv;

	drv = kzalloc(sizeof(*drv), GFP_KERNEL);
	if (!drv) {
		ipio_err("faied to allocate spi_driver\n");
		return -ENOMEM;
	}

	if (info->bus_type != ILI_BUS_SPI) {
		ipio_err("Not SPI dev\n");
		kfree(drv);
		return -EINVAL;
	}

	info->bus_drv = drv;
	drv->driver.name = info->name;
	drv->driver.owner = info->owner;
	drv->driver.of_match_table = info->of_match_table;
	drv->probe = ilitek_spi_probe;
	drv->remove = ilitek_spi_remove;
	drv->id_table = tp_spi_id;
	/* the stock driver also stashes `info` in the tail of the spi_driver allocation */

	return __spi_register_driver(THIS_MODULE, drv);
}

struct ilitek_hwif_info hwif = {
	.bus_type = ILI_BUS_SPI,
	.name = "mtk-tpd",
	.owner = THIS_MODULE,
	.of_match_table = tp_match_table,
	.plat_probe = ilitek_plat_probe,
	.plat_remove = ilitek_plat_remove,
};

/* ili_ts_spi_init() in the glue layer */
int ilitek_commmon_init(void)
{
	ipio_info("ILITEK TP driver init\n");
	ipio_info("TP Interface: %s\n", hwif.bus_type == ILI_BUS_I2C ? "I2C" : "SPI");
	if (ili_interface_dev_init(&hwif) < 0) {
		ipio_err("Failed to register i2c/spi bus driver\n");
		return -ENODEV;
	}
	return 0;
}
