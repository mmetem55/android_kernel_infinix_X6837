// SPDX-License-Identifier: GPL-2.0
/*
 * TRANSSION Flashlight OCP81375 driver.
 *
 * Behaviour reconstructed from the prebuilt ocp81375.ko (5.10.177 GKI) and
 * ported to the 6.12 i2c/platform driver API.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/types.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/delay.h>
#include <linux/platform_device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/i2c.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include "flashlight-core.h"
#include "flashlight-dt.h"
#include "ocp81375.h"

#include <linux/ktime.h>
#include <linux/moduleparam.h>

static bool fl_trace;
module_param(fl_trace, bool, 0644);
MODULE_PARM_DESC(fl_trace, "log per-operation timing");
#define FL_T0()  ktime_t __t0 = ktime_get()
#define FL_T1(n) do { if (fl_trace) pr_info("ocp81375 t: %s %lld us\n", n, \
			ktime_to_us(ktime_sub(ktime_get(), __t0))); } while (0)

static const int back_channel_current[OCP81375_LEVEL_NUM] = {
	32,   97,   162,  227,  292,  357,  422,  487,
	552,  617,  682,  747,  812,  877,  942,  1007,
	1072, 1137, 1202, 1267, 1332, 1397, 1462, 1527,
	1592, 1657, 1722, 1787, 1852, 1917,
};

static const int front_channel_current[OCP81375_LEVEL2_NUM] = {
	200, 550,
};

struct ocp81375_platform_data {
	u8 torch_pin_enable;
	u8 pam_sync_pin_enable;
	u8 thermal_comp_mode_enable;
	u8 strobe_pin_disable;
	u8 vout_mode_enable;
};

struct ocp81375_chip_data {
	struct i2c_client *client;
	struct ocp81375_platform_data *pdata;
	bool pdata_allocated;
	struct mutex lock;
};

struct ocp81375_channel {
	u8 level;
	u8 mode;			/* OCP81375_MODE_* */
	int current_ma;
	struct hrtimer timer;
	unsigned int timeout_ms;
	struct work_struct work;
	u8 level_num;
	const int *current_table;
};

static struct {
	int use_count;
	struct mutex lock;
	struct regulator *regulator;
	struct i2c_client *client;
	struct ocp81375_channel ch[OCP81375_CHANNEL_NUM];
} ocp81375_device;

static int ocp81375_read_reg(struct i2c_client *client, u8 reg)
{
	struct ocp81375_chip_data *chip = i2c_get_clientdata(client);
	int ret;

	mutex_lock(&chip->lock);
	ret = i2c_smbus_read_byte_data(client, reg);
	mutex_unlock(&chip->lock);
	if (ret < 0)
		pr_err("failed reading at 0x%02x\n", reg);

	return ret;
}

static int ocp81375_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	struct ocp81375_chip_data *chip = i2c_get_clientdata(client);
	int ret;

	mutex_lock(&chip->lock);
	ret = i2c_smbus_write_byte_data(client, reg, val);
	mutex_unlock(&chip->lock);
	if (ret < 0)
		pr_err("failed writing at 0x%02x\n", reg);

	return ret;
}

static u8 ocp81375_torch_code(int current_mA)
{
	if (current_mA < 10)
		return 0;

	return ((current_mA * 100 - OCP81375_TORCH_STEP_X100) /
		OCP81375_TORCH_STEP_X100) & OCP81375_LEVEL_MASK;
}

static u8 ocp81375_flash_code(int current_mA)
{
	return ((current_mA * 100 - OCP81375_FLASH_STEP_X100) /
		OCP81375_FLASH_STEP_X100) & OCP81375_LEVEL_MASK;
}

/*
 * DEVIATION(prebuilt): the original indexes the current table with the
 * unclamped level in SET_DUTY and strobe, and only clamps the upper bound in
 * GET_DUTY_CURRENT. For in-range levels the result is identical.
 */
static int ocp81375_verify_level(const struct ocp81375_channel *ch, int level)
{
	if (level < 0)
		return 0;
	if (level >= ch->level_num)
		return ch->level_num - 1;
	return level;
}

static int ocp81375_set_current(int channel, int current_mA)
{
	struct ocp81375_channel *ch;
	u8 flash_reg, torch_reg;
	FL_T0();

	if (channel == OCP81375_CHANNEL_CH1) {
		flash_reg = OCP81375_REG_FLASH_LEVEL_LED1;
		torch_reg = OCP81375_REG_TORCH_LEVEL_LED1;
	} else if (channel == OCP81375_CHANNEL_CH2) {
		flash_reg = OCP81375_REG_FLASH_LEVEL_LED2;
		torch_reg = OCP81375_REG_TORCH_LEVEL_LED2;
	} else {
		pr_info("Error channel\n");
		goto done;
	}

	ch = &ocp81375_device.ch[channel];
	if (current_mA >= OCP81375_FLASH_THRESHOLD_MA) {
		ch->mode = OCP81375_MODE_FLASH_SEL;
		ocp81375_write_reg(ocp81375_device.client, flash_reg,
				   ocp81375_flash_code(current_mA));
		ocp81375_write_reg(ocp81375_device.client, torch_reg, 0);
	} else {
		ch->mode = OCP81375_MODE_TORCH_SEL;
		ocp81375_write_reg(ocp81375_device.client, torch_reg,
				   ocp81375_torch_code(current_mA));
		ocp81375_write_reg(ocp81375_device.client, flash_reg, 0);
	}

done:
	usleep_range(OCP81375_WAIT_TIME_US, OCP81375_WAIT_TIME_US + 100);
	FL_T1("set_current");
	return 0;
}

/*
 * DEVIATION(prebuilt): a failed ENABLE read is treated as 0 here (enable and
 * disable); the original masks the negative errno, which can set bit 0.
 */
static int ocp81375_enable(int channel)
{
	struct ocp81375_channel *ch;
	int regval;
	FL_T0();

	if (channel < 0 || channel >= OCP81375_CHANNEL_NUM) {
		pr_info("Error channel\n");
		return -1;
	}

	ch = &ocp81375_device.ch[channel];

	if (ch->timeout_ms && ch->mode == OCP81375_MODE_FLASH_SEL)
		hrtimer_start(&ch->timer,
			      ktime_set(ch->timeout_ms / 1000,
					(ch->timeout_ms % 1000) * NSEC_PER_MSEC),
			      HRTIMER_MODE_REL);

	if (channel == OCP81375_CHANNEL_CH1) {
		if (ch->current_ma >= OCP81375_FLASH_THRESHOLD_MA) {
			ocp81375_write_reg(ocp81375_device.client,
					   OCP81375_REG_ENABLE,
					   OCP81375_LED1_FLASH_ON);
		} else {
			regval = ocp81375_read_reg(ocp81375_device.client,
						   OCP81375_REG_ENABLE);
			if (regval < 0)
				regval = 0;
			ocp81375_write_reg(ocp81375_device.client,
					   OCP81375_REG_ENABLE,
					   OCP81375_LED1_TORCH_ON |
					   (regval & OCP81375_ENABLE_LED2));
		}
	} else {
		if (ch->current_ma >= OCP81375_FLASH_THRESHOLD_MA) {
			ocp81375_write_reg(ocp81375_device.client,
					   OCP81375_REG_ENABLE,
					   OCP81375_LED2_FLASH_ON);
		} else {
			regval = ocp81375_read_reg(ocp81375_device.client,
						   OCP81375_REG_ENABLE);
			if (regval < 0)
				regval = 0;
			ocp81375_write_reg(ocp81375_device.client,
					   OCP81375_REG_ENABLE,
					   OCP81375_LED2_TORCH_ON |
					   (regval & OCP81375_ENABLE_LED1));
		}
	}

	FL_T1("enable");
	return 0;
}

static int ocp81375_disable(int channel)
{
	struct ocp81375_channel *ch;
	int regval;
	FL_T0();

	if (channel < 0 || channel >= OCP81375_CHANNEL_NUM) {
		pr_info("Error channel\n");
		return -1;
	}

	regval = ocp81375_read_reg(ocp81375_device.client, OCP81375_REG_ENABLE);
	if (regval < 0)
		regval = 0;

	ch = &ocp81375_device.ch[channel];

	if (ch->mode == OCP81375_MODE_FLASH_SEL)
		hrtimer_cancel(&ch->timer);

	if (channel == OCP81375_CHANNEL_CH1)
		ocp81375_write_reg(ocp81375_device.client, OCP81375_REG_ENABLE,
				   regval & ~OCP81375_ENABLE_LED1);
	else
		ocp81375_write_reg(ocp81375_device.client, OCP81375_REG_ENABLE,
				   regval & ~OCP81375_ENABLE_LED2);

	ch->mode = OCP81375_MODE_NONE;

	FL_T1("disable");
	return 0;
}

static void ocp81375_work_disable_ch1(struct work_struct *data)
{
	fl_dbg("ht work queue callback\n");
	ocp81375_disable(OCP81375_CHANNEL_CH1);
}

static void ocp81375_work_disable_ch2(struct work_struct *data)
{
	fl_dbg("lt work queue callback\n");
	ocp81375_disable(OCP81375_CHANNEL_CH2);
}

static enum hrtimer_restart ocp81375_timer_func_ch1(struct hrtimer *timer)
{
	schedule_work(&ocp81375_device.ch[OCP81375_CHANNEL_CH1].work);
	return HRTIMER_NORESTART;
}

static enum hrtimer_restart ocp81375_timer_func_ch2(struct hrtimer *timer)
{
	schedule_work(&ocp81375_device.ch[OCP81375_CHANNEL_CH2].work);
	return HRTIMER_NORESTART;
}

static int ocp81375_get_hw_fault(void)
{
	ocp81375_read_reg(ocp81375_device.client, OCP81375_REG_FLAG1);
	ocp81375_read_reg(ocp81375_device.client, OCP81375_REG_FLAG2);
	return 0;
}

static int ocp81375_init(void)
{
	struct ocp81375_channel *ch;
	int i;
	FL_T0();

	for (i = 0; i < OCP81375_CHANNEL_NUM; i++) {
		ch = &ocp81375_device.ch[i];
		ch->level = 0;
		ch->mode = OCP81375_MODE_NONE;
		ch->current_ma = 0;
	}

	fl_dbg("%s:%d start\n", __func__, __LINE__);

	if (ocp81375_device.regulator)
		(void)regulator_enable(ocp81375_device.regulator);
	usleep_range(OCP81375_WAIT_TIME_US, OCP81375_WAIT_TIME_US + 100);

	ocp81375_write_reg(ocp81375_device.client, OCP81375_REG_ENABLE, 0x00);
	ocp81375_write_reg(ocp81375_device.client, OCP81375_REG_BOOST_CONFIG,
			   OCP81375_BOOST_CONFIG_VAL);
	ocp81375_write_reg(ocp81375_device.client, OCP81375_REG_TIMING_CONFIG,
			   OCP81375_TIMING_CONFIG_VAL);
	ocp81375_write_reg(ocp81375_device.client,
			   OCP81375_REG_FLASH_LEVEL_LED2, 0x00);
	ocp81375_write_reg(ocp81375_device.client,
			   OCP81375_REG_TORCH_LEVEL_LED2, 0x00);

	FL_T1("init");
	return 0;
}

static int ocp81375_uninit(void)
{
	struct ocp81375_channel *ch;
	int i;
	FL_T0();

	fl_dbg("%s:%d start\n", __func__, __LINE__);

	for (i = 0; i < OCP81375_CHANNEL_NUM; i++) {
		ch = &ocp81375_device.ch[i];
		ch->level = 0;
		ch->mode = OCP81375_MODE_NONE;
		ch->current_ma = 0;
	}

	ocp81375_get_hw_fault();

	if (ocp81375_device.regulator)
		(void)regulator_disable(ocp81375_device.regulator);

	fl_dbg("%s:%d end\n", __func__, __LINE__);
	FL_T1("uninit");
	return 0;
}

static int ocp81375_set_driver(int set)
{
	mutex_lock(&ocp81375_device.lock);
	if (set) {
		if (!ocp81375_device.use_count)
			ocp81375_init();
		ocp81375_device.use_count++;
		fl_dbg("Set driver: %d\n", ocp81375_device.use_count);
	} else {
		ocp81375_device.use_count--;
		if (ocp81375_device.use_count == 0)
			ocp81375_uninit();
		if (ocp81375_device.use_count < 0)
			ocp81375_device.use_count = 0;
		fl_dbg("Unset driver: %d\n", ocp81375_device.use_count);
	}
	mutex_unlock(&ocp81375_device.lock);

	return 0;
}

static ssize_t ocp81375_strobe_store(struct flashlight_arg arg)
{
	struct ocp81375_channel *ch;

	if (arg.channel < 0 || arg.channel >= OCP81375_CHANNEL_NUM)
		return 0;

	ch = &ocp81375_device.ch[arg.channel];
	if (!ch->current_table)
		return 0;

	/*
	 * DEVIATION(prebuilt): the original calls a bare set_driver(0) here and
	 * never powers the chip up, then busy-waits with mdelay(dur). Take a
	 * proper reference for the duration and sleep instead (dur is up to
	 * 3000 ms).
	 */
	ocp81375_set_driver(1);

	ch->current_ma = ch->current_table[ocp81375_verify_level(ch, arg.level)];
	ocp81375_set_current(arg.channel, ch->current_ma);
	ocp81375_enable(arg.channel);
	msleep(arg.dur);
	ocp81375_disable(arg.channel);

	ocp81375_set_driver(0);

	return 0;
}

static int ocp81375_open(void)
{
	return 0;
}

static int ocp81375_release(void)
{
	fl_dbg("Release: %d\n", ocp81375_device.use_count);
	return 0;
}

static int ocp81375_ioctl(unsigned int cmd, unsigned long arg)
{
	struct flashlight_dev_arg *fl_arg = (struct flashlight_dev_arg *)arg;
	struct ocp81375_channel *ch;
	int channel = fl_arg->channel;
	int level;

	/*
	 * DEVIATION(prebuilt): the original hits a bounds-check trap (brk) on a
	 * bad channel; return -EINVAL (and -ENODEV below before probe has set up
	 * the tables) instead.
	 */
	if (channel < 0 || channel >= OCP81375_CHANNEL_NUM) {
		pr_err("No such command and arg(%d): (%d, %d)\n",
		       channel, cmd & 0xff, fl_arg->arg);
		return -EINVAL;
	}

	ch = &ocp81375_device.ch[channel];

	if (!ch->current_table)
		return -ENODEV;

	switch (cmd) {
	case FLASH_IOC_SET_TIME_OUT_TIME_MS:
		fl_dbg("FLASH_IOC_SET_TIME_OUT_TIME_MS(%d): %d\n",
			 channel, fl_arg->arg);
		ch->timeout_ms = fl_arg->arg;
		break;

	case FLASH_IOC_SET_DUTY:
		fl_dbg("FLASH_IOC_SET_DUTY(%d): %d\n", channel, fl_arg->arg);
		level = ocp81375_verify_level(ch, fl_arg->arg);
		fl_arg->arg = level;
		ch->current_ma = ch->current_table[level];
		ch->level = level;
		ocp81375_set_current(channel, ch->current_ma);
		break;

	case FLASH_IOC_SET_ONOFF:
		fl_dbg("FLASH_IOC_SET_ONOFF(%d): %d\n", channel, fl_arg->arg);
		if (fl_arg->arg == 1)
			ocp81375_enable(channel);
		else
			ocp81375_disable(channel);
		break;

	case FLASH_IOC_IS_CHARGER_READY:
		fl_dbg("FLASH_IOC_IS_CHARGER_READY(%d): %d\n",
			 channel, fl_arg->arg);
		break;

	case FLASH_IOC_SET_SCENARIO:
		fl_dbg("FLASH_IOC_SET_SCENARIO(%d): %d\n",
			 channel, fl_arg->arg);
		break;

	case FLASH_IOC_GET_DUTY_NUMBER:
		fl_dbg("FLASH_IOC_GET_DUTY_NUMBER(%d)\n", ch->level_num);
		fl_arg->arg = ch->level_num;
		break;

	case FLASH_IOC_GET_MAX_TORCH_DUTY:
		fl_dbg("FLASH_IOC_GET_MAX_TORCH_DUTY\n");
		fl_arg->arg = (channel == OCP81375_CHANNEL_CH1) ?
			      OCP81375_MAX_TORCH_DUTY_CH1 :
			      OCP81375_MAX_TORCH_DUTY_CH2;
		break;

	case FLASH_IOC_GET_DUTY_CURRENT:
		fl_dbg("FLASH_IOC_GET_DUTY_CURRENT(%d): %d\n",
			 channel, fl_arg->arg);
		fl_arg->arg = ch->current_table[
				ocp81375_verify_level(ch, fl_arg->arg)];
		break;

	case FLASH_IOC_GET_HW_FAULT:
		fl_dbg("FLASH_IOC_GET_HW_FAULT(%d)\n", channel);
		ocp81375_get_hw_fault();
		fl_arg->arg = 0;
		break;

	case OCP81375_IOC_GENERATE_DEV_PARA:
		fl_dbg("FLASH_IOC_GENERATE_DEV_PARA(%d): %d\n",
			 channel, fl_arg->arg);
		break;

	case OCP81375_IOC_SET_CURRENT:
		fl_dbg("FLASH_IOC_SET_CURRENT(%d): %d\n",
			 channel, fl_arg->arg);
		if (fl_arg->arg >= OCP81375_SET_CURRENT_MAX_MA + 1)
			fl_arg->arg = OCP81375_SET_CURRENT_MAX_MA;
		ch->current_ma = fl_arg->arg;
		ch->level = 0;
		ocp81375_set_current(channel, ch->current_ma);
		break;

	default:
		pr_err("No such command and arg(%d): (%d, %d)\n",
		       channel, cmd & 0xff, fl_arg->arg);
		return -ENOTTY;
	}

	return 0;
}

static struct flashlight_operations ocp81375_ops = {
	.flashlight_open = ocp81375_open,
	.flashlight_release = ocp81375_release,
	.flashlight_ioctl = ocp81375_ioctl,
	.flashlight_strobe_store = ocp81375_strobe_store,
	.flashlight_set_driver = ocp81375_set_driver,
};

static int ocp81375_i2c_probe(struct i2c_client *client)
{
	struct ocp81375_chip_data *chip;
	struct ocp81375_platform_data *pdata = client->dev.platform_data;
	int err, id_val;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		pr_err("Failed to check i2c functionality.\n");
		return -ENODEV;
	}

	chip = kzalloc(sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->client = client;

	if (!pdata) {
		pr_err("Platform data does not exist\n");
		pdata = kzalloc(sizeof(*pdata), GFP_KERNEL);
		if (!pdata) {
			kfree(chip);
			return -ENOMEM;
		}
		chip->pdata_allocated = true;
	}
	chip->pdata = pdata;

	i2c_set_clientdata(client, chip);
	ocp81375_device.client = client;

	mutex_init(&chip->lock);
	mutex_init(&ocp81375_device.lock);

	hrtimer_init(&ocp81375_device.ch[OCP81375_CHANNEL_CH1].timer,
		     CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	ocp81375_device.ch[OCP81375_CHANNEL_CH1].timer.function =
		ocp81375_timer_func_ch1;
	hrtimer_init(&ocp81375_device.ch[OCP81375_CHANNEL_CH2].timer,
		     CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	ocp81375_device.ch[OCP81375_CHANNEL_CH2].timer.function =
		ocp81375_timer_func_ch2;
	ocp81375_device.ch[OCP81375_CHANNEL_CH1].timeout_ms = 100;
	ocp81375_device.ch[OCP81375_CHANNEL_CH2].timeout_ms = 100;
	INIT_WORK(&ocp81375_device.ch[OCP81375_CHANNEL_CH1].work,
		  ocp81375_work_disable_ch1);
	INIT_WORK(&ocp81375_device.ch[OCP81375_CHANNEL_CH2].work,
		  ocp81375_work_disable_ch2);

	if (ocp81375_device.regulator)
		(void)regulator_enable(ocp81375_device.regulator);
	usleep_range(OCP81375_WAIT_TIME_US, OCP81375_WAIT_TIME_US + 100);

	id_val = ocp81375_read_reg(ocp81375_device.client,
				   OCP81375_REG_DEVICE_ID);
	ocp81375_write_reg(ocp81375_device.client, OCP81375_REG_ENABLE, 0x00);

	if (ocp81375_device.regulator)
		(void)regulator_disable(ocp81375_device.regulator);

	pr_info("ocp81375 read DEVICE_ID = 0x%x\n", id_val & 0xFFFF);

	if ((id_val & 0xFFFF) == OCP81375_DEVICE_ID) {
		err = flashlight_dev_register(OCP81375_NAME, &ocp81375_ops);
		if (!err) {
			ocp81375_device.ch[OCP81375_CHANNEL_CH1].current_table =
				back_channel_current;
			ocp81375_device.ch[OCP81375_CHANNEL_CH1].level_num =
				OCP81375_LEVEL_NUM;
			ocp81375_device.ch[OCP81375_CHANNEL_CH2].current_table =
				front_channel_current;
			ocp81375_device.ch[OCP81375_CHANNEL_CH2].level_num =
				OCP81375_LEVEL2_NUM;
			ocp81375_device.use_count = 0;
			return 0;
		}
		pr_err("ocp81375 flashlight_dev_register fail.\n");
	} else {
		pr_err("ocp81375 DEVICE_ID mismatch, skip.\n");
		err = -ENODEV;	/* DEVIATION(prebuilt): original returns -EFAULT */
	}

	/*
	 * DEVIATION(prebuilt): the original kfree()s pdata even when it points
	 * at client->dev.platform_data; only free what was allocated here.
	 */
	hrtimer_cancel(&ocp81375_device.ch[OCP81375_CHANNEL_CH1].timer);
	hrtimer_cancel(&ocp81375_device.ch[OCP81375_CHANNEL_CH2].timer);
	if (chip->pdata_allocated)
		kfree(chip->pdata);
	i2c_set_clientdata(client, NULL);
	ocp81375_device.client = NULL;
	kfree(chip);

	return err;
}

static void ocp81375_i2c_remove(struct i2c_client *client)
{
	struct ocp81375_chip_data *chip = i2c_get_clientdata(client);

	/*
	 * DEVIATION(prebuilt): the original only flushes the work items and
	 * leaks chip/pdata; cancel the timers and free them.
	 */
	hrtimer_cancel(&ocp81375_device.ch[OCP81375_CHANNEL_CH1].timer);
	hrtimer_cancel(&ocp81375_device.ch[OCP81375_CHANNEL_CH2].timer);
	flush_work(&ocp81375_device.ch[OCP81375_CHANNEL_CH1].work);
	flush_work(&ocp81375_device.ch[OCP81375_CHANNEL_CH2].work);
	flashlight_dev_unregister(OCP81375_NAME);

	if (chip->pdata_allocated)
		kfree(chip->pdata);
	i2c_set_clientdata(client, NULL);
	ocp81375_device.client = NULL;
	kfree(chip);
}

static const struct i2c_device_id ocp81375_i2c_id[] = {
	{OCP81375_NAME, 0},
	{}
};
MODULE_DEVICE_TABLE(i2c, ocp81375_i2c_id);

static const struct of_device_id ocp81375_i2c_of_match[] = {
	{.compatible = OCP81375_DTNAME_I2C},
	{},
};
MODULE_DEVICE_TABLE(of, ocp81375_i2c_of_match);

static struct i2c_driver ocp81375_i2c_driver = {
	.driver = {
		.name = OCP81375_NAME,
		.of_match_table = ocp81375_i2c_of_match,
	},
	.probe = ocp81375_i2c_probe,
	.remove = ocp81375_i2c_remove,
	.id_table = ocp81375_i2c_id,
};

static int ocp81375_probe(struct platform_device *pdev)
{
	ocp81375_device.regulator =
		regulator_get(&pdev->dev, OCP81375_REGULATOR_NAME);
	if (IS_ERR(ocp81375_device.regulator)) {
		pr_err("ocp81375_device.regulator get fail!\n");
		ocp81375_device.regulator = NULL;
	}

	return i2c_add_driver(&ocp81375_i2c_driver);
}

static void ocp81375_remove(struct platform_device *pdev)
{
	i2c_del_driver(&ocp81375_i2c_driver);
}

static const struct of_device_id ocp81375_of_match[] = {
	{.compatible = OCP81375_DTNAME},
	{},
};
MODULE_DEVICE_TABLE(of, ocp81375_of_match);

static struct platform_driver ocp81375_platform_driver = {
	.probe = ocp81375_probe,
	.remove = ocp81375_remove,
	.driver = {
		.name = OCP81375_NAME,
		.owner = THIS_MODULE,
		.of_match_table = ocp81375_of_match,
	},
};

static int __init flashlight_ocp81375_init(void)
{
	int ret;

	ret = platform_driver_register(&ocp81375_platform_driver);
	if (ret)
		pr_err("Failed to register platform driver\n");

	return ret;
}

static void __exit flashlight_ocp81375_exit(void)
{
	platform_driver_unregister(&ocp81375_platform_driver);
}

module_init(flashlight_ocp81375_init);
module_exit(flashlight_ocp81375_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("qinlong.lu <qinlong.lu@transsion.com>");
MODULE_DESCRIPTION("TRANSSION Flashlight OCP81375 Driver");
