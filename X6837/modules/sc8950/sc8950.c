// SPDX-License-Identifier: GPL-2.0
/*
 * Southchip SC8950 switching charger driver.
 *
 * Reconstructed from the Transsion X6837 sc8950.ko.  Register layout, retry
 * policy, log strings, PE2.0 pattern timing and the BC1.2 flow are taken from
 * the binary; names of helpers that survive in the symbol table are kept.
 *
 * Needs the Transsion flavour of charger_class (extra charger_ops members).
 */

#include <linux/module.h>
#include <linux/init.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/phy/phy.h>
#include <linux/power_supply.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

#include "charger_class.h"

/* register map */
#define SC8950_REG_00		0x00	/* HIZ, IINDPM */
#define SC8950_REG_01		0x01	/* D+/D- drive */
#define SC8950_REG_02		0x02	/* ICO, HVDCP, force DPDM, auto DPDM */
#define SC8950_REG_03		0x03	/* WDT reset, OTG, charge enable, VSYS_MIN */
#define SC8950_REG_04		0x04	/* ICHG */
#define SC8950_REG_05		0x05	/* IPRECHG, ITERM */
#define SC8950_REG_06		0x06	/* VREG, VRECHG */
#define SC8950_REG_07		0x07	/* TERM, STAT, WDT, safety timer */
#define SC8950_REG_08		0x08	/* thermal regulation */
#define SC8950_REG_09		0x09	/* BATFET reset */
#define SC8950_REG_0A		0x0a	/* BOOSTV, IBOOST */
#define SC8950_REG_0B		0x0b	/* status */
#define SC8950_REG_0C		0x0c	/* fault */
#define SC8950_REG_0D		0x0d	/* force VINDPM */
#define SC8950_REG_11		0x11
#define SC8950_REG_13		0x13	/* VDPM status */
#define SC8950_REG_14		0x14	/* reset, device id */
#define SC8950_NR_REGS		0x15
#define SC8950_REG_KEY		0x7d	/* 0x48 0x54 0x53 0x38 toggles test mode */
#define SC8950_REG_TEST		0x83

#define SC8950_PN_MASK		0x38
#define SC8950_PN		0x10

#define SC8950_I2C_RETRIES	3

/* PHY sub-modes of PHY_MODE_USB_DEVICE (mtk usb phy) */
#define SC8950_PHY_BC11_SET	1
#define SC8950_PHY_BC11_CLR	2

#define SC8950_CDP_WAIT_LOOPS	250
#define SC8950_GPIOF_DIR_IN	1	/* GPIOF_DIR_IN of the legacy gpio API */

struct sc8950_info {
	struct i2c_client *client;		/* 0x00 */
	struct device *dev;			/* 0x08 */
	struct charger_device *chg_dev;		/* 0x10 */
	struct charger_properties chg_props;	/* 0x18 */
	struct mutex i2c_lock;			/* 0x20 */
	int online;				/* 0x54, requested by the USB side */
	int chip_id;				/* 0x58, 2 when the PN matches, else -1 */
	const char *chg_name;			/* 0x60 */
	int irq;				/* 0x68 */
	int intr_gpio;				/* 0x6c */
	struct work_struct irq_work;		/* 0x70 */
	struct workqueue_struct *wq;		/* 0xa0 */
	struct power_supply_desc psy_desc;	/* 0xa8, .type changes at runtime */
	struct power_supply *psy;		/* 0x110 */
	int usb_type;				/* 0x118 */
	struct work_struct bc12_work;		/* 0x120 */
	int boost_mode;				/* 0x150 */
	int attach;				/* 0x154 */
	struct mutex attach_lock;		/* 0x158 */
	struct regulator_dev *rdev;		/* 0x188 */
	bool vbus_ovp;				/* 0x190 */
};

static const char * const sc8950_dpdm_ctrl_name[] = {
	"DPDM_CTRL_HZ", "DPDM_CTRL_0V", "DPDM_CTRL_0_6V", "DPDM_CTRL_3_3V",
};

static const u32 sc8950_otg_oc_threshold[] = {
	500000, 750000, 1200000, 1400000, 1650000, 1875000, 2150000, 2450000,
};

/* ---------------------------------------------------------------------- */
/* raw I2C access                                                          */
/* ---------------------------------------------------------------------- */

/* returns 0 on success, -1 on failure (as the vendor driver does) */
static int __sc8950_read_byte(struct sc8950_info *info, u8 reg, u8 *data)
{
	struct i2c_client *client = info->client;
	struct i2c_msg msgs[2];
	int i, ret = 0;

	for (i = 0; i < SC8950_I2C_RETRIES; i++) {
		memset(msgs, 0, sizeof(msgs));
		msgs[0].addr = client->addr;
		msgs[0].flags = 0;
		msgs[0].len = 1;
		msgs[0].buf = &reg;
		msgs[1].addr = client->addr;
		msgs[1].flags = I2C_M_RD;
		msgs[1].len = 1;
		msgs[1].buf = data;

		ret = i2c_transfer(client->adapter, msgs, 2);
		if (ret == 2)
			break;
		if (ret == -ENXIO) {
			dev_err(info->dev, "skipping non-existent adapter %s\n",
				client->adapter->name);
			break;
		}
		mdelay(10);
	}
	return ret == 2 ? 0 : -1;
}

static int sc8950_read_byte(struct sc8950_info *info, u8 reg, u8 *data)
{
	int ret;

	mutex_lock(&info->i2c_lock);
	ret = __sc8950_read_byte(info, reg, data);
	mutex_unlock(&info->i2c_lock);
	return ret;
}

/* returns 1 on success, -1 on failure (as the vendor driver does) */
static int __sc8950_write_byte(struct sc8950_info *info, u8 reg, u8 val)
{
	struct i2c_client *client = info->client;
	struct i2c_msg msg;
	u8 buf[2] = { reg, val };
	int i, ret = 0;

	for (i = 0; i < SC8950_I2C_RETRIES; i++) {
		memset(&msg, 0, sizeof(msg));
		msg.addr = client->addr;
		msg.flags = 0;
		msg.len = 2;
		msg.buf = buf;

		ret = i2c_transfer(client->adapter, &msg, 1);
		if (ret == 1)
			break;
		if (ret == -ENXIO) {
			dev_err(info->dev, "skipping non-existent adapter %s\n",
				client->adapter->name);
			break;
		}
		mdelay(10);
	}
	return ret == 1 ? 1 : -1;
}

static int sc8950_write_byte(struct sc8950_info *info, u8 reg, u8 val)
{
	int ret;

	mutex_lock(&info->i2c_lock);
	ret = __sc8950_write_byte(info, reg, val);
	mutex_unlock(&info->i2c_lock);
	return ret;
}

/* read-modify-write, then read back; returns the read-back status */
static int sc8950_update_bits(struct sc8950_info *info, u8 reg, u8 val,
			      u8 mask, u8 shift)
{
	u8 data = 0, readback = 0;
	int ret;

	mutex_lock(&info->i2c_lock);
	__sc8950_read_byte(info, reg, &data);
	data &= ~(mask << shift);
	data |= val << shift;
	__sc8950_write_byte(info, reg, data);
	ret = __sc8950_read_byte(info, reg, &readback);
	mutex_unlock(&info->i2c_lock);
	return ret;
}

static int sc8950_read_interface(struct sc8950_info *info, u8 reg, u8 *val,
				 u8 mask, u8 shift)
{
	u8 data = 0;
	int ret;

	mutex_lock(&info->i2c_lock);
	ret = __sc8950_read_byte(info, reg, &data);
	data &= mask << shift;
	*val = data >> shift;
	mutex_unlock(&info->i2c_lock);
	return ret;
}

/* ---------------------------------------------------------------------- */
/* one setter per register field (names/logs as in the vendor binary)      */
/* ---------------------------------------------------------------------- */

static int sc8950_set_rst(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s rst:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_14, val, 0x1, 7);
}

static int sc8950_set_ico(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s ico_en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_02, val, 0x1, 4);
}

static int sc8950_set_hvdcp(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s hvdcp_en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_02, val, 0x1, 3);
}

static int sc8950_set_force_dpdm(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s force_dpdm_en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_02, val, 0x1, 1);
}

static int sc8950_set_autodpdm(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s autodpdm_en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_02, val, 0x1, 0);
}

static int sc8950_set_hiz(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s hiz_en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_00, val, 0x1, 7);
}

static int sc8950_set_ibus(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s ibus:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_00, val, 0x3f, 0);
}

static int sc8950_set_dp(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s dp:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_01, val, 0x7, 5);
}

static int sc8950_set_dm(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s dm:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_01, val, 0x7, 2);
}

static int sc8950_set_wdt_rst(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s wdt_rst:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_03, val, 0x1, 6);
}

static int sc8950_set_en_otg(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s otg en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_03, val, 0x1, 5);
}

static int sc8950_set_en_charge(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s charge en:0x%x,boost_mode:%d\n", __func__, val,
		 info->boost_mode);
	return sc8950_update_bits(info, SC8950_REG_03, val, 0x1, 4);
}

static int sc8950_set_vsys_min(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s vsys_min:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_03, val, 0x7, 1);
}

static int sc8950_set_vbatlow_otg(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s vbatlow_otg:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_03, val, 0x1, 0);
}

static int sc8950_set_icc(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s icc:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_04, val, 0x7f, 0);
}

static int sc8950_set_iprechg(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s iprechg:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_05, val, 0xf, 4);
}

static int sc8950_set_iterm(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s iterm:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_05, val, 0xf, 0);
}

static int sc8950_set_vreg(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s vreg:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_06, val, 0x3f, 2);
}

static int sc8950_set_vrechg(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s vrechg:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_06, val, 0x1, 0);
}

static int sc8950_set_en_term(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s term en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_07, val, 0x1, 7);
}

static int sc8950_set_statdis(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s STAT pin function en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_07, val, 0x1, 6);
}

static int sc8950_set_watchdog_cfg(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s wtd_cfg:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_07, val, 0x3, 4);
}

static int sc8950_set_en_timer(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s safety timer en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_07, val, 0x1, 3);
}

static int sc8950_set_tchg(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s charge time:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_07, val, 0x3, 1);
}

static int sc8950_set_chg_thermal(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s chg_thermal:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_08, val, 0x3, 0);
}

static int sc8950_set_batfet_reset_en(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s batfet reset en:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_09, val, 0x1, 2);
}

static int sc8950_set_boostv(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s boostv:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_0A, val, 0xf, 4);
}

static int sc8950_set_iboost(struct sc8950_info *info, u8 val)
{
	dev_info(info->dev, "%s iboost:0x%x\n", __func__, val);
	return sc8950_update_bits(info, SC8950_REG_0A, val, 0x7, 0);
}

/* 0x7d takes 0x48 0x54 0x53 0x38 ("HTS8") to open/close the hidden regs */
static void sc8950_test_key_toggle(struct sc8950_info *info)
{
	static const u8 key[] = { 0x48, 0x54, 0x53, 0x38 };
	int i;

	for (i = 0; i < ARRAY_SIZE(key); i++)
		sc8950_write_byte(info, SC8950_REG_KEY, key[i]);
}

/* open the hidden registers when reg 0x83 can not be read yet */
static void sc8950_test_mode_open(struct sc8950_info *info)
{
	u8 data = 0;

	if (sc8950_read_byte(info, SC8950_REG_TEST, &data) < 0)
		sc8950_test_key_toggle(info);
}

/* ---------------------------------------------------------------------- */
/* force VINDPM / MIVR                                                     */
/* ---------------------------------------------------------------------- */

static int sc8950_set_force_vindpm(struct sc8950_info *info, u8 vindpm)
{
	u8 data = 0, readback = 0;
	int i, ret;

	dev_info(info->dev, "%s force vindpm:0x%x\n", __func__, vindpm);

	sc8950_read_interface(info, SC8950_REG_0D, &data, 0x1, 7);
	if (!data) {
		for (i = 0; i < 3; i++) {
			sc8950_update_bits(info, SC8950_REG_0D, 1, 0x1, 7);
			msleep(5);
			sc8950_read_interface(info, SC8950_REG_0D, &data, 0x1, 7);
			if (data)
				break;
		}
	}

	mutex_lock(&info->i2c_lock);
	__sc8950_read_byte(info, SC8950_REG_0D, &data);
	data = (data & 0x80) | vindpm;
	__sc8950_write_byte(info, SC8950_REG_0D, data);
	ret = __sc8950_read_byte(info, SC8950_REG_0D, &readback);
	mutex_unlock(&info->i2c_lock);
	return ret;
}

static int sc8950_get_mivr(struct charger_device *chg_dev, u32 *uV)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	u32 val;
	int ret = 0;

	sc8950_read_interface(info, SC8950_REG_0D, &data, 0x1, 7);
	if (data) {
		dev_info(info->dev, "%s its force vindpm!\n",
			 "sc8950_get_force_vindpm");
		ret = sc8950_read_interface(info, SC8950_REG_0D, &data, 0x7f, 0);
		val = data * 100000;
		if (val > 1600000) {
			*uV = val + 2600000;
			goto out;
		}
	} else {
		dev_info(info->dev, "%s its not force vindpm,return!\n",
			 "sc8950_get_force_vindpm");
	}
	*uV = 4200000;
out:
	dev_info(info->dev, "%s get mivr: %d uV\n", __func__, *uV);
	return ret;
}

static int sc8950_set_mivr(struct charger_device *chg_dev, u32 uV)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	if (uV > 15299999)
		uV = 15300000;
	dev_info(info->dev, "%s set %d uV\n", __func__, uV);
	return sc8950_set_force_vindpm(info, (uV - 2600000) / 100000);
}

static int sc8950_get_mivr_state(struct charger_device *chg_dev, bool *in_loop)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_13, &data, 0x1, 7);
	if (ret < 0) {
		dev_err(info->dev, "%s get mivr_state failed(%d)\n", __func__,
			ret);
	} else {
		*in_loop = data;
		dev_info(info->dev, "%s mivr_state:0x%x\n", __func__, data);
	}
	return ret;
}

/* ---------------------------------------------------------------------- */
/* charger ops                                                             */
/* ---------------------------------------------------------------------- */

static int sc8950_is_charging_done(struct charger_device *chg_dev, bool *done)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 stat = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_0B, &stat, 0x3, 3);
	if (ret < 0) {
		dev_err(info->dev, "%s get chg stat fail(%d)\n", __func__, ret);
	} else {
		*done = stat == 0x3;
		dev_info(info->dev, "%s done:%d\n", __func__, *done);
	}
	return ret;
}

static int sc8950_is_charging_enabled(struct charger_device *chg_dev, bool *en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_03, &data, 0x1, 4);
	if (ret < 0) {
		dev_err(info->dev, "%s get charge stat fail(%d)\n", __func__,
			ret);
	} else {
		*en = data;
		dev_info(info->dev, "%s en:%d\n", __func__, *en);
	}
	return ret;
}

static int sc8950_enable_charging(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	int ret = 0;

	dev_info(info->dev, "%s en:%d\n", __func__, en);
	if (!info->boost_mode || !en) {
		ret = sc8950_set_en_charge(info, en);
		if (ret < 0)
			dev_err(info->dev, "%s enable charge fail(%d)\n",
				__func__, -1);
	} else {
		dev_info(info->dev, "%s charge en:0x%x,boost_mode:%d\n",
			 "sc8950_set_en_charge", en, info->boost_mode);
	}
	return ret;
}

static int sc8950_enable_powerpath(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	dev_info(info->dev, "%s powerpath en:0x%x\n", __func__, en);
	return sc8950_set_hiz(info, !en);
}

static int sc8950_is_powerpath_enabled(struct charger_device *chg_dev, bool *en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_00, &data, 0x1, 7);
	if (ret < 0) {
		dev_err(info->dev, "%s get powerpath_enabled state failed(%d)\n",
			__func__, ret);
	} else {
		*en = !data;
		dev_info(info->dev, "%s powerpath_enabled:0x%x\n", __func__,
			 *en);
		ret = 0;
	}
	return ret;
}

static int sc8950_en_hz(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	dev_info(info->dev, "%s powerpath en:0x%x\n", __func__, en);
	return sc8950_set_hiz(info, en);
}

static int sc8950_set_ichg(struct charger_device *chg_dev, u32 uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	if (uA > 5039999)
		uA = 5040000;
	dev_info(info->dev, "%s set %d uA\n", __func__, uA);
	return sc8950_set_icc(info, uA / 60000);
}

static int sc8950_get_ichg(struct charger_device *chg_dev, u32 *uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_04, &data, 0x7f, 0);
	if (ret < 0) {
		dev_err(info->dev, "%s get icc fail(%d)\n", __func__, ret);
	} else {
		*uA = data * 60000;
		dev_info(info->dev, "%s uA:%d\n", __func__, *uA);
	}
	return ret;
}

static int sc8950_get_min_ichg(struct charger_device *chg_dev, u32 *uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	*uA = 0;
	dev_info(info->dev, "%s %d uA\n", __func__, 0);
	return 0;
}

static int sc8950_set_cv(struct charger_device *chg_dev, u32 uV)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	if (uV > 4847999)
		uV = 4848000;
	dev_info(info->dev, "%s set %d uV\n", __func__, uV);
	return sc8950_set_vreg(info, (uV - 3840000) / 16000);
}

static int sc8950_get_cv(struct charger_device *chg_dev, u32 *uV)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_06, &data, 0x3f, 2);
	if (ret < 0) {
		dev_err(info->dev, "%s get cv fail(%d)\n", __func__, ret);
	} else {
		*uV = data * 16000 + 3840000;
		dev_info(info->dev, "%s uV:%d\n", __func__, *uV);
	}
	return ret;
}

static int sc8950_set_aicr(struct charger_device *chg_dev, u32 uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u32 val = uA;

	if (val < 100001)
		val = 100000;
	if (val > 3249999)
		val = 3250000;
	val = (val - 100000) / 50000;
	dev_info(info->dev, "%s uA:%d reg_val:%d\n", __func__, uA, val);
	return sc8950_set_ibus(info, val);
}

static int sc8950_get_aicr(struct charger_device *chg_dev, u32 *uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_00, &data, 0x3f, 0);
	if (ret < 0) {
		dev_err(info->dev, "%s get ibus fail(%d)\n", __func__, ret);
	} else {
		*uA = data * 50000 + 100000;
		dev_info(info->dev, "%s uA:%d\n", __func__, *uA);
	}
	return ret;
}

static int sc8950_get_min_aicr(struct charger_device *chg_dev, u32 *uA)
{
	*uA = 100000;
	return 0;
}

static int sc8950_set_ieoc(struct charger_device *chg_dev, u32 uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 val;

	if (uA > 929999)
		uA = 930000;
	val = (uA - 30000) / 60000;
	dev_info(info->dev, "%s set %d uA reg:0x%x\n", __func__, uA, val);
	return sc8950_set_iterm(info, val);
}

static int sc8950_get_ieoc(struct charger_device *chg_dev, u32 *uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_05, &data, 0xf, 0);
	if (ret < 0) {
		dev_err(info->dev, "%s get ieoc fail(%d)\n", __func__, ret);
	} else {
		*uA = data * 60000 + 30000;
		dev_info(info->dev, "%s uA:%d\n", __func__, *uA);
	}
	return ret;
}

static int sc8950_kick_wdt(struct charger_device *chg_dev)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	return sc8950_set_wdt_rst(info, 1);
}

static int sc8950_event(struct charger_device *chg_dev, u32 event, u32 args)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	dev_info(info->dev, "%s event = %d\n", __func__, event);
	power_supply_changed(info->psy);
	return 0;
}

static int sc8950_is_safety_timer_enabled(struct charger_device *chg_dev,
					  bool *en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 data = 0;
	int ret;

	ret = sc8950_read_interface(info, SC8950_REG_07, &data, 0x1, 3);
	if (ret < 0) {
		dev_err(info->dev, "%s get safety_timer_enabled state failed(%d)\n",
			__func__, ret);
	} else {
		*en = data;
		dev_info(info->dev, "%s safety_timer_enabled:0x%x\n", __func__,
			 data);
	}
	return ret;
}

static int sc8950_enable_safety_timer(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	return sc8950_set_en_timer(info, en);
}

static int sc8950_enable_te(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	return sc8950_set_en_term(info, en);
}

static int sc8950_set_boost_current_limit(struct charger_device *chg_dev,
					  u32 uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 val;

	if (uA < 500001)
		val = 0;
	else if (uA < 750001)
		val = 1;
	else if (uA < 1200001)
		val = 2;
	else if (uA < 1400001)
		val = 3;
	else if (uA < 1650001)
		val = 4;
	else if (uA < 1875001)
		val = 5;
	else if (uA < 2150001)
		val = 6;
	else
		val = 7;
	dev_info(info->dev, "%s uA:%d reg_val:0x%x\n", __func__, uA, val);
	return sc8950_set_iboost(info, val);
}

static int sc8950_enable_chg_type_det(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	if (!info)
		return -EINVAL;

	info->online = en;
	mutex_lock(&info->attach_lock);
	queue_work(system_wq, &info->bc12_work);
	mutex_unlock(&info->attach_lock);
	return 0;
}

static int sc8950_set_pep20_efficiency_table(struct charger_device *chg_dev)
{
	return 0;
}

static int __sc8950_dump_registers(struct sc8950_info *info)
{
	u8 data = 0;
	int reg, ret;

	for (reg = 0; reg < SC8950_NR_REGS; reg++) {
		ret = sc8950_read_byte(info, reg, &data);
		if (ret < 0)
			return ret;
		dev_dbg(info->dev, "%s reg[0x%02x] = 0x%02x\n", __func__, reg,
			data);
	}

	sc8950_test_mode_open(info);
	sc8950_read_byte(info, SC8950_REG_TEST, &data);
	sc8950_test_key_toggle(info);
	dev_dbg(info->dev, "%s reg[0x%02x] = 0x%02x\n", __func__,
		SC8950_REG_TEST, data);
	return 0;
}

static int sc8950_dump_registers(struct charger_device *chg_dev)
{
	return __sc8950_dump_registers(charger_get_data(chg_dev));
}

static int sc8950_tc30_gpio_enable(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	int ret;

	dev_info(info->dev, "%s en:%d\n", __func__, en);
	sc8950_test_mode_open(info);
	sc8950_update_bits(info, SC8950_REG_TEST, en, 0x1, 5);
	ret = sc8950_write_byte(info, SC8950_REG_KEY, 0x48);
	sc8950_write_byte(info, SC8950_REG_KEY, 0x54);
	sc8950_write_byte(info, SC8950_REG_KEY, 0x53);
	ret = sc8950_write_byte(info, SC8950_REG_KEY, 0x38);

	if (!en) {
		sc8950_set_dp(info, 0);
		sc8950_set_dm(info, 0);
	}
	return ret;
}

static int sc8950_set_dp_function(struct charger_device *chg_dev,
				  enum dpdm_ctrl_status status)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	if (status > DPDM_CTRL_3_3V)
		return -EINVAL;
	dev_info(info->dev, "sc8950 set dp %s\n",
		 sc8950_dpdm_ctrl_name[status]);

	switch (status) {
	case DPDM_CTRL_HZ:
		return sc8950_set_dp(info, 0);
	case DPDM_CTRL_0V:
		return sc8950_set_dp(info, 1);
	case DPDM_CTRL_0_6V:
		return sc8950_set_dp(info, 2);
	case DPDM_CTRL_3_3V:
		return sc8950_set_dp(info, 6);
	}
	return 0;
}

static int sc8950_set_dm_function(struct charger_device *chg_dev,
				  enum dpdm_ctrl_status status)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	if (status > DPDM_CTRL_3_3V)
		return -EINVAL;
	dev_info(info->dev, "sc8950 set dm %s\n",
		 sc8950_dpdm_ctrl_name[status]);

	switch (status) {
	case DPDM_CTRL_HZ:
		return sc8950_set_dm(info, 0);
	case DPDM_CTRL_0V:
		return sc8950_set_dm(info, 1);
	case DPDM_CTRL_0_6V:
		return sc8950_set_dm(info, 2);
	case DPDM_CTRL_3_3V:
		return sc8950_set_dm(info, 6);
	}
	return 0;
}

static int sc8950_enable_dcp(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);

	dev_info(info->dev, "%s\n", __func__);
	if (en) {
		sc8950_set_dp(info, 2);
		return sc8950_set_dm(info, 2);
	}
	sc8950_set_dp(info, 0);
	return sc8950_set_dm(info, 0);
}

/*
 * Input-current discovery for adapters the fast-charge algorithms do not recognise (Tecno 7.5V/2.4A,
 * plain 5V chargers, weak/cheap adapters, car chargers ...).  The stock driver has no run_aicl op, so
 * the framework kept a fixed 2A input limit; an adapter that cannot deliver it lets VBUS sag below
 * MIVR and the input regulation loop then throttles the charge current to ~0 mA.
 *
 * 1. SC8950A datasheet 10.6: the Input Current Optimizer (ICO) finds the adapter's maximum current
 *    without entering VINDPM.  The vendor driver keeps ICO off (the fast-charge algorithms own IINDPM),
 *    so enable it only for this one-shot: ICO_EN=1 + FORCE_ICO=1, wait for ICO_STAT (REG14[6]) = 1 and
 *    read IDPM_ICO (REG13[5:0], 100mA + 50mA/LSB).
 * 2. If ICO does not finish or returns nonsense, fall back to stepping IINDPM up until VINDPM engages.
 * The result is cached for 30s so the (up to ~2s) probe does not run every charger cycle.
 */
static unsigned long sc8950_aicl_stamp;
static u32 sc8950_aicl_val;

static void sc8950_aicl_reset(void)
{
	sc8950_aicl_stamp = 0;
	sc8950_aicl_val = 0;
}

static u32 sc8950_aicl_hw_ico(struct charger_device *chg_dev, struct sc8950_info *info, u32 cap)
{
	u8 done = 0, lim = 0;
	u32 uA = 0;
	int i;

	sc8950_set_aicr(chg_dev, cap);
	sc8950_set_ico(info, 1);
	sc8950_update_bits(info, SC8950_REG_09, 1, 0x1, 7);	/* FORCE_ICO */
	for (i = 0; i < 20; i++) {
		msleep(100);
		if (sc8950_read_interface(info, SC8950_REG_14, &done, 0x1, 6) < 0)
			break;
		if (done)
			break;
	}
	if (done && sc8950_read_interface(info, SC8950_REG_13, &lim, 0x3f, 0) >= 0)
		uA = lim * 50000 + 100000;
	sc8950_set_ico(info, 0);
	dev_info(info->dev, "%s: done=%u idpm_ico=%u -> %u uA\n", __func__, done, lim, uA);
	return uA;
}

static u32 sc8950_aicl_sw_ramp(struct charger_device *chg_dev, struct sc8950_info *info, u32 cap)
{
	static const u32 steps[] = { 500000, 700000, 900000, 1100000, 1300000, 1500000, 1700000,
				     2000000, 2400000, 3000000 };
	u32 best = steps[0];
	bool in_loop = false;
	int i;

	for (i = 0; i < ARRAY_SIZE(steps) && steps[i] <= cap; i++) {
		sc8950_set_aicr(chg_dev, steps[i]);
		msleep(60);
		in_loop = false;
		if (sc8950_get_mivr_state(chg_dev, &in_loop) < 0 || in_loop)
			break;
		best = steps[i];
	}
	dev_info(info->dev, "%s: result %u uA (cap %u)\n", __func__, best, cap);
	return best;
}

static int sc8950_run_aicl(struct charger_device *chg_dev, u32 *uA)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u32 cap, best;

	/* host ports keep their spec limit: never ramp past it */
	if (info->usb_type == POWER_SUPPLY_USB_TYPE_SDP) {
		*uA = 500000;
		return 0;
	}
	if (sc8950_aicl_stamp && time_before(jiffies, sc8950_aicl_stamp + 30 * HZ)) {
		*uA = sc8950_aicl_val;
		return 0;
	}

	cap = info->usb_type == POWER_SUPPLY_USB_TYPE_CDP ? 1500000 : 3000000;
	best = sc8950_aicl_hw_ico(chg_dev, info, cap);
	if (best < 500000)
		best = sc8950_aicl_sw_ramp(chg_dev, info, cap);
	best = min(best, cap);

	sc8950_set_aicr(chg_dev, best);
	sc8950_aicl_val = best;
	sc8950_aicl_stamp = jiffies ? jiffies : 1;
	*uA = best;
	return 0;
}

static int sc8950_plug_in(struct charger_device *chg_dev)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	int ret = 0;

	sc8950_aicl_reset();

	dev_info(info->dev, "%s\n", __func__);
	if (!info->boost_mode) {
		ret = sc8950_set_en_charge(info, 1);
		if (ret < 0) {
			ret = -1;
			dev_err(info->dev, "%s dis charge fail(%d)\n", __func__,
				ret);
			return ret;
		}
	} else {
		dev_info(info->dev, "%s charge en:0x%x,boost_mode:%d\n",
			 "sc8950_set_en_charge", 1, info->boost_mode);
	}

	ret = sc8950_set_watchdog_cfg(info, 0);
	if (ret < 0)
		dev_err(info->dev, "%s set wdt failed ret:%d\n", __func__, ret);
	return ret;
}

static int sc8950_plug_out(struct charger_device *chg_dev)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	int ret;

	sc8950_aicl_reset();

	dev_info(info->dev, "%s\n", __func__);
	sc8950_tc30_gpio_enable(chg_dev, false);

	ret = sc8950_set_en_charge(info, 0);
	if (ret < 0) {
		ret = -1;
		dev_err(info->dev, "%s dis charge fail(%d)\n", __func__, ret);
		return ret;
	}

	ret = sc8950_set_watchdog_cfg(info, 0);
	if (ret < 0)
		dev_err(info->dev, "%s set wdt fail(%d)\n", __func__, ret);
	info->vbus_ovp = false;
	return ret;
}

static int sc8950_enable_otg(struct charger_device *chg_dev, bool en)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	int ret;

	info->boost_mode = en;

	if (en) {
		ret = sc8950_set_watchdog_cfg(info, 0);
		if (ret >= 0)
			ret = sc8950_set_hiz(info, 0);
		if (ret < 0) {
			ret = -1;
			dev_err(info->dev, "%s set wdt fail(%d)\n", __func__,
				ret);
			return ret;
		}
	}

	if (!info->boost_mode || en) {
		ret = sc8950_set_en_charge(info, !en);
		if (ret < 0) {
			dev_err(info->dev, "%s set charge fail(%d)\n", __func__,
				ret);
			return ret;
		}
	}

	ret = sc8950_set_en_otg(info, en);
	if (ret < 0) {
		dev_err(info->dev, "%s set otg fail(%d)\n", __func__, ret);
		return ret;
	}
	if (en)
		return ret;

	if (sc8950_set_watchdog_cfg(info, 0) < 0) {
		dev_err(info->dev, "%s set wdt fail(%d)\n", __func__, -1);
		return -1;
	}
	return 0;
}

/* ---------------------------------------------------------------------- */
/* PE+2.0 pattern                                                          */
/* ---------------------------------------------------------------------- */

/* is the time from @a to @b (ms part only, as in the vendor driver) in range */
static bool sc8950_ms_in_range(const struct timespec64 *a,
			       const struct timespec64 *b, u32 lo, u32 hi)
{
	struct timespec64 d = timespec64_sub(*b, *a);
	u32 ms = d.tv_nsec / 1000000;

	return ms - lo <= hi - lo;
}

static int sc8950_set_pep20_current_pattern(struct charger_device *chg_dev,
					    u32 uV)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	struct timespec64 prev, now;
	u32 value = (uV - 5500000U) / 500000;
	int i;

	dev_info(info->dev, "%s!\n", __func__);
	sc8950_set_ichg(chg_dev, 2000000);
	mdelay(20);
	sc8950_set_aicr(chg_dev, 0);
	mdelay(150);

	ktime_get_boottime_ts64(&prev);
	for (i = 4; i >= 0; i--) {
		bool bit = (value >> i) & 1;

		sc8950_set_aicr(chg_dev, 800000);

		/* a 1 is 90 ms high / 40 ms low, a 0 is 40 ms high / 90 ms low */
		mdelay(bit ? 90 : 40);
		ktime_get_boottime_ts64(&now);
		if (bit ? !sc8950_ms_in_range(&prev, &now, 90, 115) :
			  !sc8950_ms_in_range(&prev, &now, 30, 65))
			return -1;
		prev = now;

		sc8950_set_aicr(chg_dev, 0);
		mdelay(bit ? 40 : 90);
		ktime_get_boottime_ts64(&now);
		if (bit ? !sc8950_ms_in_range(&prev, &now, 30, 65) :
			  !sc8950_ms_in_range(&prev, &now, 90, 115))
			return -1;
		prev = now;
	}

	sc8950_set_aicr(chg_dev, 800000);
	mdelay(200);
	ktime_get_boottime_ts64(&now);
	if (!sc8950_ms_in_range(&prev, &now, 180, 240))
		return -1;

	sc8950_set_aicr(chg_dev, 0);
	mdelay(150);
	sc8950_set_aicr(chg_dev, 800000);
	mdelay(300);
	return 0;
}

/*
 * Pump Express (PE+ 1.x) current pulses.  SC8950A datasheet 10.6.4: with EN_PUMPX (REG04[7]) set, writing
 * PUMPX_UP (REG09[1]) or PUMPX_DN (REG09[0]) makes the charger itself modulate the input current limit
 * between IINLIM/IDPM_LIM and 100 mA with the hardware-timed PE+ pulse train (tPUMPX_ON1 240-360 ms,
 * ON2 70-130 ms, OFF 70-130 ms, STOP 430-570 ms); the bit clears when the sequence is done.  The load on
 * VBUS has to be above 100 mA or the pulses are not visible to the adapter.
 */
static int sc8950_send_ta_current_pattern(struct charger_device *chg_dev, bool is_inc)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	u8 bit = is_inc ? 1 : 0, pending = 1;
	int i, ret;

	dev_info(info->dev, "%s: %s\n", __func__, is_inc ? "increase" : "decrease");
	ret = sc8950_update_bits(info, SC8950_REG_04, 1, 0x1, 7);	/* EN_PUMPX */
	if (ret < 0)
		return ret;
	ret = sc8950_update_bits(info, SC8950_REG_09, 1, 0x1, bit);	/* PUMPX_UP / PUMPX_DN */
	if (ret < 0)
		goto out;

	for (i = 0; i < 60 && pending; i++) {	/* a full pattern takes ~1.5-2.5 s */
		msleep(50);
		if (sc8950_read_interface(info, SC8950_REG_09, &pending, 0x1, bit) < 0)
			break;
	}
	if (pending) {
		dev_err(info->dev, "%s: pulse sequence did not finish\n", __func__);
		ret = -ETIMEDOUT;
	}
out:
	sc8950_update_bits(info, SC8950_REG_04, 0, 0x1, 7);
	return ret < 0 ? ret : 0;
}

static int sc8950_reset_ta(struct charger_device *chg_dev)
{
	struct sc8950_info *info = charger_get_data(chg_dev);
	union power_supply_propval val = { 0 };

	dev_info(info->dev, "%s \n", __func__);
	val.intval = 800000;
	power_supply_set_property(info->psy,
				  POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
				  &val);
	val.intval = 50000;
	power_supply_set_property(info->psy,
				  POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &val);
	msleep(250);
	val.intval = 2000000;
	power_supply_set_property(info->psy,
				  POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &val);
	return 0;
}

static const struct charger_ops sc8950_chg_ops = {
	.plug_in = sc8950_plug_in,
	.plug_out = sc8950_plug_out,
	.enable = sc8950_enable_charging,
	.is_enabled = sc8950_is_charging_enabled,
	.enable_chip = sc8950_enable_powerpath,
	.is_chip_enabled = sc8950_is_powerpath_enabled,
	.get_charging_current = sc8950_get_ichg,
	.set_charging_current = sc8950_set_ichg,
	.get_min_charging_current = sc8950_get_min_ichg,
	.set_constant_voltage = sc8950_set_cv,
	.get_constant_voltage = sc8950_get_cv,
	.get_input_current = sc8950_get_aicr,
	.set_input_current = sc8950_set_aicr,
	.get_min_input_current = sc8950_get_min_aicr,
	.get_eoc_current = sc8950_get_ieoc,
	.set_eoc_current = sc8950_set_ieoc,
	.kick_wdt = sc8950_kick_wdt,
	.event = sc8950_event,
	.send_ta_current_pattern = sc8950_send_ta_current_pattern,
	.send_ta20_current_pattern = sc8950_set_pep20_current_pattern,
	.reset_ta = sc8950_reset_ta,
	.set_mivr = sc8950_set_mivr,
	.get_mivr = sc8950_get_mivr,
	.get_mivr_state = sc8950_get_mivr_state,
	.run_aicl = sc8950_run_aicl,
	.is_powerpath_enabled = sc8950_is_powerpath_enabled,
	.enable_powerpath = sc8950_enable_powerpath,
	.is_safety_timer_enabled = sc8950_is_safety_timer_enabled,
	.enable_safety_timer = sc8950_enable_safety_timer,
	.enable_termination = sc8950_enable_te,
	.enable_otg = sc8950_enable_otg,
	.set_boost_current_limit = sc8950_set_boost_current_limit,
	.enable_chg_type_det = sc8950_enable_chg_type_det,
	.is_charging_done = sc8950_is_charging_done,
	.set_pe20_efficiency_table = sc8950_set_pep20_efficiency_table,
	.dump_registers = sc8950_dump_registers,
	.set_tc30_gpio_enable = sc8950_tc30_gpio_enable,
	.set_dp = sc8950_set_dp_function,
	.set_dm = sc8950_set_dm_function,
	.enable_hz = sc8950_en_hz,
	.enable_dcp = sc8950_enable_dcp,
};

/* ---------------------------------------------------------------------- */
/* OTG regulator                                                           */
/* ---------------------------------------------------------------------- */

static int sc8950_enable_regulator_otg(struct regulator_dev *rdev)
{
	struct sc8950_info *info = rdev_get_drvdata(rdev);

	dev_info(info->dev, "%s\n", __func__);
	return sc8950_enable_otg(info->chg_dev, true);
}

static int sc8950_disable_regulator_otg(struct regulator_dev *rdev)
{
	struct sc8950_info *info = rdev_get_drvdata(rdev);

	dev_info(info->dev, "%s\n", __func__);
	return sc8950_enable_otg(info->chg_dev, false);
}

static int sc8950_otg_is_enabled(struct regulator_dev *rdev)
{
	struct sc8950_info *info = rdev_get_drvdata(rdev);

	return info->boost_mode;
}

/*
 * The vendor driver treats the selector as a voltage in uV here, so for a
 * real selector (0..14) it always programs BOOSTV = 0.  Kept as found.
 */
static int sc8950_boost_set_voltage_sel(struct regulator_dev *rdev,
					unsigned int sel)
{
	struct sc8950_info *info = rdev_get_drvdata(rdev);
	u8 val;

	if (sel < 3900001)
		val = 0;
	else if (sel < 5400000)
		val = (sel - 3800000) / 100000;
	else
		val = 0xf;
	dev_info(info->dev, "%s: sel=%d regval=%d\n", __func__, sel, val);
	return sc8950_set_boostv(info, val);
}

static int sc8950_boost_get_voltage_sel(struct regulator_dev *rdev)
{
	struct sc8950_info *info = rdev_get_drvdata(rdev);
	u8 data = 0;

	sc8950_read_interface(info, SC8950_REG_0A, &data, 0xf, 4);
	dev_info(info->dev, "%s: val=%d\n", __func__, data);
	return data;
}

static int sc8950_boost_set_current_limit(struct regulator_dev *rdev,
					  int min_uA, int max_uA)
{
	struct sc8950_info *info = rdev_get_drvdata(rdev);
	int i;

	for (i = 0; i < ARRAY_SIZE(sc8950_otg_oc_threshold); i++) {
		if ((u32)min_uA < sc8950_otg_oc_threshold[i] + 1) {
			if (sc8950_otg_oc_threshold[i] <= (u32)max_uA) {
				dev_info(info->dev, "%s: select otg_oc = %d\n",
					 __func__, sc8950_otg_oc_threshold[i]);
				return sc8950_set_iboost(info, i);
			}
			break;
		}
	}
	dev_notice(info->dev, "%s: out of current range\n", __func__);
	return -EINVAL;
}

static int sc8950_boost_get_current_limit(struct regulator_dev *rdev)
{
	struct sc8950_info *info = rdev_get_drvdata(rdev);
	u8 data = 0;
	int ret, uA;

	ret = sc8950_read_interface(info, SC8950_REG_0A, &data, 0x7, 0);
	if (ret < 0)
		return ret;
	uA = sc8950_otg_oc_threshold[data];
	dev_info(info->dev, "%s: regval=%d get otg_oc = %d\n", __func__, data,
		 uA);
	return uA;
}

static const struct regulator_ops sc8950_chg_otg_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.set_voltage_sel = sc8950_boost_set_voltage_sel,
	.get_voltage_sel = sc8950_boost_get_voltage_sel,
	.set_current_limit = sc8950_boost_set_current_limit,
	.get_current_limit = sc8950_boost_get_current_limit,
	.enable = sc8950_enable_regulator_otg,
	.disable = sc8950_disable_regulator_otg,
	.is_enabled = sc8950_otg_is_enabled,
};

static const struct regulator_desc sc8950_otg_rdesc = {
	.of_match = "usb-otg-vbus",
	.name = "usb-otg-vbus",
	.ops = &sc8950_chg_otg_ops,
	.owner = THIS_MODULE,
	.type = REGULATOR_VOLTAGE,
	.min_uV = 3900000,
	.uV_step = 100000,
	.n_voltages = 15,
};

static const struct regulator_init_data sc8950_vbus_init_data = {
	.constraints = {
		.min_uA = 500000,
		.max_uA = 2450000,
		.valid_ops_mask = REGULATOR_CHANGE_STATUS |
				  REGULATOR_CHANGE_CURRENT,
	},
};

/* ---------------------------------------------------------------------- */
/* BC1.2 detection                                                         */
/* ---------------------------------------------------------------------- */

static void sc8950_chg_enable_bc12(struct sc8950_info *info, bool en)
{
	struct device_node *np;
	struct phy *phy;
	int i, ret;

	dev_info(info->dev, "%s:en=%d\n", __func__, en);
	if (en) {
		dev_info(info->dev, "check CDP block\n");
		for (i = SC8950_CDP_WAIT_LOOPS; i > 0; i--) {
			np = of_parse_phandle(info->dev->of_node, "usb", 0);
			if (!np) {
				dev_notice(info->dev,
					   "usb node missing or invalid\n");
				break;
			}
			if (!of_find_property(np, "cdp-block", NULL)) {
				dev_info(info->dev, "usb ready = %d\n", 1);
				break;
			}
			dev_info(info->dev, "usb ready = %d\n", 0);
			if (!info->online || !info->attach) {
				dev_notice(info->dev, "Plug out or shutdown!\n");
				return;
			}
			msleep(100);
		}
		if (i > 0)
			dev_info(info->dev, "CDP free\n");
		else
			dev_notice(info->dev, "CDP timeout\n");
	}

	dev_info(info->dev, "%s:usbsw=%d\n", "sc8950_chg_set_usbsw", !en);
	phy = phy_get(info->dev, "usb2-phy");
	if (IS_ERR_OR_NULL(phy)) {
		dev_err(info->dev, "%s:failed to get usb2-phy\n",
			"sc8950_chg_set_usbsw");
		return;
	}
	ret = phy_set_mode_ext(phy, PHY_MODE_USB_DEVICE,
			       en ? SC8950_PHY_BC11_SET : SC8950_PHY_BC11_CLR);
	if (ret)
		dev_err(info->dev, "%s:failed to set phy ext mode\n",
			"sc8950_chg_set_usbsw");
	phy_put(info->dev, phy);
}

static void sc8950_bc12_detect(struct work_struct *work)
{
	struct sc8950_info *info = container_of(work, struct sc8950_info,
						bc12_work);
	u8 data;
	int i, ret;
	u32 attach;

	mutex_lock(&info->attach_lock);
	attach = !!info->online;
	if (info->attach == attach &&
	    (info->psy_desc.type != POWER_SUPPLY_TYPE_USB ||
	     (info->usb_type | 2) != 2)) {
		dev_info(info->dev, "%s attach(%d) is the same\n", __func__,
			 attach);
		goto out;
	}
	info->attach = attach;
	pr_info("%s: attach= 0x%X\n", __func__, attach);

	if (!info->online || info->boost_mode) {
		info->psy_desc.type = POWER_SUPPLY_TYPE_USB;
		info->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		goto out;
	}

	sc8950_chg_enable_bc12(info, true);
	sc8950_enable_powerpath(info->chg_dev, true);

	/* wait for VBUS to be good */
	for (i = 9; info->online; i--) {
		msleep(20);
		data = 0;
		sc8950_read_interface(info, SC8950_REG_11, &data, 0x1, 7);
		pr_info("%s vg_stat:%d\n", __func__, data);
		if (data || i == 0)
			break;
	}
	msleep(100);

	sc8950_set_force_dpdm(info, 1);

	/* wait for the BC1.2 detection to finish */
	for (i = 0; info->online; i++) {
		u8 done;

		msleep(30);
		data = 0;
		mutex_lock(&info->i2c_lock);
		ret = __sc8950_read_byte(info, SC8950_REG_0B, &data);
		mutex_unlock(&info->i2c_lock);
		if (ret < 0) {
			dev_err(info->dev, "%s failed!\n",
				"sc8950_check_bc12_done");
			done = 0;
		} else {
			done = (data >> 2) & 1;
		}
		data = 0;
		sc8950_read_interface(info, SC8950_REG_11, &data, 0x1, 7);
		pr_info("%s: pg_state=%d  count=%d\n", __func__, done, i);
		if (!data) {
			pr_err("%s vbus(%d) not good, exit that get charger type!\n",
			       __func__, 0);
			break;
		}
		if (done || i == 15)
			break;
	}

	data = 0;
	sc8950_read_interface(info, SC8950_REG_0B, &data, 0x7, 5);
	pr_info("%s: usb_stats= 0x%X\n", __func__, data);
	switch (data) {
	case 1:
		info->psy_desc.type = POWER_SUPPLY_TYPE_USB;
		info->usb_type = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case 2:
		info->psy_desc.type = POWER_SUPPLY_TYPE_USB_CDP;
		info->usb_type = POWER_SUPPLY_USB_TYPE_CDP;
		break;
	case 3:
		info->psy_desc.type = POWER_SUPPLY_TYPE_USB_DCP;
		info->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	default:
		info->psy_desc.type = POWER_SUPPLY_TYPE_USB;
		info->usb_type = POWER_SUPPLY_USB_TYPE_DCP;
		break;
	}

out:
	mutex_unlock(&info->attach_lock);
	pr_info("%s: type=%d usb_type=%d\n", __func__, info->psy_desc.type,
		info->usb_type);
	if (info->psy_desc.type != POWER_SUPPLY_TYPE_USB_DCP)
		sc8950_chg_enable_bc12(info, false);
	if (info->psy && !info->boost_mode)
		power_supply_changed(info->psy);
}

/* ---------------------------------------------------------------------- */
/* power supply                                                            */
/* ---------------------------------------------------------------------- */

static enum power_supply_property sc8950_charger_properties[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_TYPE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

/* the vendor 5.10 desc carried this as an array of 8 entries */
#define SC8950_USB_TYPES \
	(BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) | BIT(POWER_SUPPLY_USB_TYPE_SDP) | \
	 BIT(POWER_SUPPLY_USB_TYPE_DCP) | BIT(POWER_SUPPLY_USB_TYPE_CDP) | \
	 BIT(POWER_SUPPLY_USB_TYPE_C) | BIT(POWER_SUPPLY_USB_TYPE_PD) | \
	 BIT(POWER_SUPPLY_USB_TYPE_PD_DRP) | \
	 BIT(POWER_SUPPLY_USB_TYPE_APPLE_BRICK_ID))

static char *sc8950_charger_supplied_to[] = {
	"battery",
	"mtk-master-charger",
};

static int sc8950_charger_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	struct sc8950_info *info = power_supply_get_drvdata(psy);
	u8 stat = 0, vg = 0;
	bool chg_en = false;
	u32 ic_stat;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		sc8950_read_interface(info, SC8950_REG_0B, &stat, 0x3, 3);
		if (!stat) {
			sc8950_read_interface(info, SC8950_REG_11, &vg, 0x1, 7);
			ic_stat = vg << 1;
		} else {
			ic_stat = stat;
		}
		sc8950_is_charging_enabled(info->chg_dev, &chg_en);
		dev_info(info->dev, " %s stat =%d,online =%d,chg_en = %d\n",
			 "sc8950_get_ic_stat", ic_stat, info->attach, chg_en);
		if (ic_stat == 1 || ic_stat == 2)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (ic_stat == 3)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (ic_stat == 0)
			val->intval = chg_en ? POWER_SUPPLY_STATUS_DISCHARGING :
					       POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = info->attach;
		dev_dbg(info->dev, "%s: online = %d\n", __func__, val->intval);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		if (info->psy_desc.type != POWER_SUPPLY_TYPE_USB)
			return 0;
		val->intval = 5000000;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		if (info->psy_desc.type != POWER_SUPPLY_TYPE_USB)
			return 0;
		val->intval = 500000;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return sc8950_get_ichg(info->chg_dev, (u32 *)&val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return sc8950_get_cv(info->chg_dev, (u32 *)&val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return sc8950_get_aicr(info->chg_dev, (u32 *)&val->intval);
	case POWER_SUPPLY_PROP_TYPE:
		val->intval = info->psy_desc.type;
		dev_dbg(info->dev, "%s: psy desc type = %d\n", __func__,
			val->intval);
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = info->usb_type;
		dev_dbg(info->dev, "%s: psy usb type = %d\n", __func__,
			val->intval);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return sc8950_get_ieoc(info->chg_dev, (u32 *)&val->intval);
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Southchip";
		return 0;
	default:
		return -ENODATA;
	}
}

static int sc8950_charger_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct sc8950_info *info = power_supply_get_drvdata(psy);

	dev_info(info->dev, "%s: prop = %d\n", __func__, psp);
	switch (psp) {
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return sc8950_set_ichg(info->chg_dev, val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return sc8950_set_cv(info->chg_dev, val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		return sc8950_set_aicr(info->chg_dev, val->intval);
	case POWER_SUPPLY_PROP_INPUT_VOLTAGE_LIMIT:
		return sc8950_set_mivr(info->chg_dev, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		return sc8950_set_ieoc(info->chg_dev, val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		dev_notice(info->dev, "attach=%d\n", val->intval != 0);
		info->online = val->intval != 0;
		mutex_lock(&info->attach_lock);
		queue_work(system_wq, &info->bc12_work);
		mutex_unlock(&info->attach_lock);
		return 0;
	default:
		return -EINVAL;
	}
}

static int sc8950_charger_property_is_writeable(struct power_supply *psy,
						enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_ONLINE;
}

/* ---------------------------------------------------------------------- */
/* interrupts                                                              */
/* ---------------------------------------------------------------------- */

static int sc8950_vg_irq_handler(struct sc8950_info *info)
{
	u8 data = 0;

	sc8950_read_interface(info, SC8950_REG_11, &data, 0x1, 7);
	pr_info("%s vg_stat:%d\n", __func__, data);
	return 0;
}

static int sc8950_eoc_irq_handler(struct sc8950_info *info)
{
	bool done = false;

	sc8950_is_charging_done(info->chg_dev, &done);
	if (done) {
		dev_err(info->dev, "%s happen!\n", __func__);
		charger_dev_notify(info->chg_dev, CHARGER_DEV_NOTIFY_EOC);
	}
	return 0;
}

static const char * const sc8950_ntc_fault_msg[] = {
	"%s ntc warm!reg[c]=0x%x\n",
	"%s ntc cool !reg[c]=0x%x\n",
	"%s ntc hot !reg[c]=0x%x\n",
	"%s ntc cold !reg[c]=0x%x\n",
	"%s ntc hot !reg[c]=0x%x\n",
};

static int sc8950_fault_irq_handler(struct sc8950_info *info)
{
	struct charger_device *chg_dev = info->chg_dev;
	u8 fault = 0;
	u8 chrg_fault;
	int ret;

	ret = sc8950_read_byte(info, SC8950_REG_0C, &fault);
	if (ret < 0)
		dev_err(info->dev, "%s read reg[0x%x] failed!\n",
			"sc8950_check_fault_state", SC8950_REG_0C);

	if (fault & 0x80)
		dev_err(info->dev, "%s Watchdog timer expiration!reg[c]=0x%x\n",
			__func__, fault);

	if (fault & 0x40) {
		dev_err(info->dev, "%s vbus ovp!reg[c]=0x%x\n", __func__,
			fault);
		info->vbus_ovp = true;
		chg_dev->noti.vbusov_stat = true;
		charger_dev_notify(chg_dev, CHARGER_DEV_NOTIFY_VBUS_OVP);
	} else if (info->vbus_ovp) {
		info->vbus_ovp = false;
		chg_dev->noti.vbusov_stat = false;
		charger_dev_notify(chg_dev, CHARGER_DEV_NOTIFY_VBUS_OVP);
	}

	chrg_fault = (fault >> 4) & 3;
	if (chrg_fault == 0) {
		if (info->vbus_ovp) {
			info->vbus_ovp = false;
			chg_dev->noti.vbusov_stat = false;
			charger_dev_notify(chg_dev, CHARGER_DEV_NOTIFY_VBUS_OVP);
		}
	} else if (chrg_fault == 3) {
		dev_err(info->dev, "%s safety timer expiration!reg[c]=0x%x\n",
			__func__, fault);
	} else if (chrg_fault == 2) {
		dev_err(info->dev, "%s thermal shutdown!reg[c]=0x%x\n",
			__func__, fault);
	} else {
		dev_err(info->dev, "%s vac ovp!reg[c]=0x%x\n", __func__, fault);
		info->vbus_ovp = true;
		chg_dev->noti.vbusov_stat = true;
		charger_dev_notify(chg_dev, CHARGER_DEV_NOTIFY_VBUS_OVP);
	}

	if (fault & 0x8)
		dev_err(info->dev, "%s bat ovp!reg[c]=0x%x\n", __func__, fault);

	/* NTC fault, reg 0x0c bits [2:0] = 2..6, 4 is not reported */
	switch (fault & 7) {
	case 2: case 3: case 5: case 6:
		dev_err(info->dev, sc8950_ntc_fault_msg[(fault & 7) - 2],
			__func__, fault);
		break;
	default:
		break;
	}
	return 0;
}

static void sc8950_work_handler(struct work_struct *work)
{
	struct sc8950_info *info = container_of(work, struct sc8950_info,
						irq_work);

	disable_irq(info->irq);
	dev_info(info->dev, "%s\n", __func__);
	sc8950_vg_irq_handler(info);
	sc8950_eoc_irq_handler(info);
	sc8950_fault_irq_handler(info);
	enable_irq(info->irq);
}

/* the vendor handler returns 0 (IRQ_NONE), kept */
static irqreturn_t sc8950_irq_handler(int irq, void *data)
{
	struct sc8950_info *info = data;

	dev_info(info->dev, "%s\n", __func__);
	queue_work_on(WORK_CPU_UNBOUND, info->wq, &info->irq_work);
	return IRQ_NONE;
}

/* ---------------------------------------------------------------------- */
/* sysfs                                                                   */
/* ---------------------------------------------------------------------- */

static ssize_t sc8950_show_registers(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct sc8950_info *info = dev_get_drvdata(dev);
	char tmp[300];
	u8 data = 0;
	int len, n, reg;

	memset(tmp, 0, sizeof(tmp));
	len = snprintf(buf, PAGE_SIZE, "%s:\n", "sc8950");
	for (reg = 0; reg < SC8950_NR_REGS; reg++) {
		if (sc8950_read_byte(info, reg, &data) == 0) {
			n = snprintf(tmp, PAGE_SIZE - len, "Reg[%.2X] = 0x%.2x\n",
				     reg, data);
			memcpy(buf + len, tmp, n);
			len += n;
		}
	}
	return len;
}

static ssize_t sc8950_store_register(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct sc8950_info *info = dev_get_drvdata(dev);
	unsigned int reg, val;

	if (sscanf(buf, "%x %x", &reg, &val) == 2)
		sc8950_write_byte(info, reg, val);
	return count;
}

static DEVICE_ATTR(sc8950_registers_debug, 0664, sc8950_show_registers,
		   sc8950_store_register);

/* ---------------------------------------------------------------------- */
/* probe / remove / pm                                                     */
/* ---------------------------------------------------------------------- */

static int sc8950_parse_dt(struct sc8950_info *info)
{
	struct device_node *np = info->dev->of_node;
	int ret;

	dev_info(info->dev, "%s\n", __func__);
	if (!np) {
		dev_info(info->dev, "%s: no of node\n", __func__);
		return -ENODEV;
	}

	ret = of_property_read_string(np, "chg_name", &info->chg_name);
	if (ret < 0) {
		info->chg_name = "primary_chg";
		dev_err(info->dev, "%s no chg_name(%d)\n", __func__, ret);
	}

	ret = of_property_read_string(np, "chg_alias_name",
				      &info->chg_props.alias_name);
	if (ret < 0) {
		info->chg_props.alias_name = "sc8950";
		pr_info("%s: no alias name\n", __func__);
	}

	info->intr_gpio = of_get_named_gpio(np, "sc8950,intr_gpio", 0);
	return 0;
}

static int sc8950_check_devinfo(struct sc8950_info *info)
{
	u8 data = 0;
	int ret;

	ret = sc8950_read_byte(info, SC8950_REG_14, &data);
	if (ret < 0) {
		dev_notice(info->dev, "%s get_pd fail(%d)\n", __func__, ret);
		return ret;
	}
	if ((data & SC8950_PN_MASK) != SC8950_PN) {
		info->chip_id = -1;
		return -ENODEV;
	}
	info->chip_id = 2;
	dev_info(info->dev, "%s chip id is 0x%x\n", __func__, (data >> 3) & 7);
	return 0;
}

static void sc8950_hw_init(struct sc8950_info *info)
{
	dev_info(info->dev, "%s", __func__);
	sc8950_set_rst(info, 1);
	sc8950_set_ico(info, 0);
	sc8950_set_hvdcp(info, 0);
	sc8950_set_autodpdm(info, 0);
	sc8950_set_hiz(info, 0);
	sc8950_set_force_vindpm(info, 0x2d);
	sc8950_set_wdt_rst(info, 1);
	sc8950_set_vsys_min(info, 5);
	sc8950_set_iprechg(info, 7);
	sc8950_set_iterm(info, 3);
	sc8950_set_vreg(info, 0x23);
	sc8950_set_statdis(info, 0);
	sc8950_set_vbatlow_otg(info, 0);
	sc8950_set_vrechg(info, 0);
	sc8950_set_en_term(info, 1);
	sc8950_set_watchdog_cfg(info, 0);
	sc8950_set_en_timer(info, 1);
	sc8950_set_tchg(info, 2);
	sc8950_set_batfet_reset_en(info, 0);

	sc8950_test_mode_open(info);
	sc8950_update_bits(info, SC8950_REG_TEST, 2, 0x3, 1);
	sc8950_test_key_toggle(info);

	sc8950_set_chg_thermal(info, 3);
	sc8950_set_boostv(info, 0xe);
	sc8950_set_en_charge(info, 0);
	info->boost_mode = 0;
}

static int sc8950_register_interrupt(struct sc8950_info *info)
{
	char *name;
	int ret;

	dev_info(info->dev, "%s\n", __func__);
	name = devm_kasprintf(info->dev, GFP_KERNEL, "sc8950_intr_gpio.%s",
			      dev_name(info->dev));
	ret = devm_gpio_request_one(info->dev, info->intr_gpio, SC8950_GPIOF_DIR_IN, name);
	if (ret < 0) {
		dev_notice(info->dev, "%s gpio request fail(%d)\n", __func__,
			   ret);
		return ret;
	}

	info->irq = gpiod_to_irq(gpio_to_desc(info->intr_gpio));
	dev_info(info->dev, "%s irq = %d\n", __func__, info->irq);

	name = devm_kasprintf(info->dev, GFP_KERNEL, "sc8950_irq.%s",
			      dev_name(info->dev));
	ret = devm_request_threaded_irq(info->dev, info->irq, NULL,
					sc8950_irq_handler,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					name, info);
	if (ret < 0) {
		dev_notice(info->dev, "%s request threaded irq fail(%d)\n",
			   __func__, ret);
		return ret;
	}
	return 0;
}

static int sc8950_init_regulator(struct sc8950_info *info)
{
	struct regulator_config config = { };

	dev_info(info->dev, "%s\n", __func__);
	config.dev = info->dev;
	config.init_data = &sc8950_vbus_init_data;
	config.driver_data = info;
	info->rdev = devm_regulator_register(info->dev, &sc8950_otg_rdesc,
					     &config);
	if (!IS_ERR(info->rdev)) {
		dev_info(info->dev, "%s succesfully!\n", __func__);
		return 0;
	}
	dev_info(info->dev, "%s fail (%d)!\n", __func__,
		 (int)PTR_ERR(info->rdev));
	return PTR_ERR(info->rdev);
}

static void sc8950_init_psy(struct sc8950_info *info)
{
	struct power_supply_config cfg = { };

	dev_info(info->dev, "%s\n", __func__);
	info->psy_desc.name = "charger";
	info->psy_desc.type = POWER_SUPPLY_TYPE_USB;
	info->psy_desc.usb_types = SC8950_USB_TYPES;
	info->psy_desc.properties = sc8950_charger_properties;
	info->psy_desc.num_properties = ARRAY_SIZE(sc8950_charger_properties);
	info->psy_desc.get_property = sc8950_charger_get_property;
	info->psy_desc.set_property = sc8950_charger_set_property;
	info->psy_desc.property_is_writeable =
		sc8950_charger_property_is_writeable;
	info->usb_type = 0;

	cfg.of_node = info->dev->of_node;
	cfg.supplied_to = sc8950_charger_supplied_to;
	cfg.num_supplicants = ARRAY_SIZE(sc8950_charger_supplied_to);
	cfg.drv_data = info;
	info->psy = devm_power_supply_register(info->dev, &info->psy_desc, &cfg);
}

static int sc8950_probe(struct i2c_client *client)
{
	struct sc8950_info *info;
	int ret;

	dev_info(&client->dev, "%s\n", __func__);
	info = devm_kzalloc(&client->dev, sizeof(*info), GFP_KERNEL);
	if (!info) {
		dev_info(&client->dev, "%s alloc sc8950_chip failed!\n",
			 __func__);
		return -ENOMEM;
	}

	info->client = client;
	info->dev = &client->dev;
	i2c_set_clientdata(client, info);
	mutex_init(&info->i2c_lock);
	mutex_init(&info->attach_lock);
	info->attach = 0;
	info->online = 0;

	/* the vendor driver returned 0 here with the half set up info freed */
	ret = sc8950_parse_dt(info);
	if (ret < 0) {
		dev_err(&client->dev, "%s parse dt failed!\n", __func__);
		return ret;
	}

	if (sc8950_check_devinfo(info) < 0) {
		dev_err(&client->dev, "%s sc8950 ic is not exist!\n", __func__);
		return -ENODEV;
	}
	sc8950_hw_init(info);

	info->chg_dev = charger_device_register(info->chg_name, info->dev, info,
						&sc8950_chg_ops, &info->chg_props);
	if (IS_ERR_OR_NULL(info->chg_dev) || !info->chg_dev->dev.class) {
		pr_info("%s: register charger device  failed\n", __func__);
		return -EPROBE_DEFER;
	}

	info->wq = create_singlethread_workqueue("sc8950_primary");
	if (!info->wq)
		dev_info(info->dev, "%s create_singlethread_workqueue failed!\n",
			 __func__);
	else
		INIT_WORK(&info->irq_work, sc8950_work_handler);

	if (info->intr_gpio == -1) {
		pr_err("%s failed!no intr_gpio!\n", "sc8950_register_interrupt");
	} else {
		ret = sc8950_register_interrupt(info);
		if (ret < 0) {
			dev_err(info->dev, "%s register irq fail(%d)\n", __func__,
				ret);
			goto err_unreg;
		}
	}

	ret = sc8950_init_regulator(info);
	if (ret < 0) {
		dev_notice(info->dev, "%s regulator register fail\n", __func__);
		goto err_unreg;
	}

	sc8950_init_psy(info);
	device_create_file(info->dev, &dev_attr_sc8950_registers_debug);
	INIT_WORK(&info->bc12_work, sc8950_bc12_detect);
	__sc8950_dump_registers(info);
	dev_err(info->dev, "sc8950 probe successfully!\n");
	return 0;

err_unreg:
	charger_device_unregister(info->chg_dev);
	return ret;
}

/*
 * The vendor remove() also called power_supply_put() on the devm managed
 * power supply; that drops a reference that was never taken and is omitted.
 */
static void sc8950_remove(struct i2c_client *client)
{
	struct sc8950_info *info = i2c_get_clientdata(client);

	if (info) {
		charger_device_unregister(info->chg_dev);
		dev_info(info->dev, "%s end\n", __func__);
	}
}

static void sc8950_shutdown(struct i2c_client *client)
{
	struct sc8950_info *info = i2c_get_clientdata(client);

	if (info) {
		sc8950_set_rst(info, 1);
		info->attach = 0;
		i2c_set_clientdata(client, NULL);
		dev_info(info->dev, "%s end\n", __func__);
	}
}

static int sc8950_suspend(struct device *dev)
{
	return 0;
}

static int sc8950_resume(struct device *dev)
{
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sc8950_pm_ops, sc8950_suspend, sc8950_resume);

static const struct of_device_id sc8950_of_device_id[] = {
	{ .compatible = "southchip,sc8950" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc8950_of_device_id);

static struct i2c_driver sc8950_i2c_driver = {
	.driver = {
		.name = "sc8950",
		.of_match_table = sc8950_of_device_id,
		.pm = pm_sleep_ptr(&sc8950_pm_ops),
	},
	.probe = sc8950_probe,
	.remove = sc8950_remove,
	.shutdown = sc8950_shutdown,
};
module_i2c_driver(sc8950_i2c_driver);

MODULE_DESCRIPTION("SC8950 Charger Driver");
MODULE_LICENSE("GPL");
