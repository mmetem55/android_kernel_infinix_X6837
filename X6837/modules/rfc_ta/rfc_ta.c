// SPDX-License-Identifier: GPL-2.0
/*
 * Richtek fast charge TA driver (Transsion "RFC" proprietary adapter),
 * talks to the adapter over a CRC8 protected i2c link and exposes it as a
 * prop_ta class device.
 *
 * Reconstructed from rfc_ta.ko.
 */

#include <linux/crc8.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>

#include "charger_class.h"
#include "prop_ta_class.h"
#include "tran_common_class.h"

#define RFC_TA_VERSION		"1.0.1_G"
#define RFC_TA_RETRY		5
#define RFC_TA_RETRY_DELAY_US	20
#define RFC_TA_IO_GAP_US	800
#define RFC_CRC8_POLY		7

/* device registers */
#define RFC_REG_VERINFO		0xa0
#define RFC_REG_FWCODE		0xa1
#define RFC_REG_MFINFO		0xa2
#define RFC_REG_DATECODE	0xa3
#define RFC_REG_POWER_LIMIT	0xa4
#define RFC_REG_MAXCAP		0xa5	/* max voltage [15:0], max current [31:16] */
#define RFC_REG_MINCAP		0xa6
#define RFC_REG_OUTPUT		0xa7	/* output voltage [15:0], current [31:16] */
#define RFC_REG_STATUS		0xa8
#define RFC_REG_TEMP		0xa9
#define RFC_REG_OUTCTL		0xb0
#define RFC_REG_MODE		0xb1
#define RFC_REG_VI		0xb2
#define RFC_REG_WDT		0xb3

#define RFC_MODE_WDT_EN		BIT(1)
#define RFC_STATUS_OUTCTL_SUP	BIT(29)

/* prop of the "adapter_control" tran_device: 1 = output must stay closed */
#define TRAN_PROP_ADAPTER_CLOSE	0xc

struct rfc_info {
	struct device *dev;
	struct i2c_client *client;
	struct prop_ta_classdev ta;
	struct mutex io_lock;
	struct mutex suspend_lock;
	struct power_supply *chg_psy;
	bool shutdown;
	struct tran_device *adapter_ctl;
};

static u8 rfc_crc8_table[CRC8_TABLE_SIZE];
static struct pinctrl_state *pinctrl_i2c_data_gpio, *pinctrl_i2c_clk_gpio;

static struct rfc_info *to_rfc(struct prop_ta_classdev *ta)
{
	return container_of(ta, struct rfc_info, ta);
}

static bool rfc_ta_can_communicate(struct rfc_info *ri)
{
	union power_supply_propval online = {};
	union com_propval ctl = {};
	int ret;

	if (!ri->adapter_ctl)
		ri->adapter_ctl = tran_get_by_name("adapter_control");

	ri->chg_psy = power_supply_get_by_name("charger");
	if (!ri->chg_psy) {
		dev_err(ri->dev, "%s get power supply fail\n", __func__);
		return false;
	}
	ret = power_supply_get_property(ri->chg_psy, POWER_SUPPLY_PROP_ONLINE, &online);
	if (ret < 0) {
		dev_err(ri->dev, "%s get psy online fail(%d)\n", __func__, ret);
		return false;
	}
	if (!online.intval) {
		pr_err("TA plug out, forbid communication\n");
		return false;
	}
	tran_dev_get_prop(ri->adapter_ctl, (enum tran_common_prop)TRAN_PROP_ADAPTER_CLOSE, &ctl);
	if (ctl.intval) {
		pr_err("tran command close TA output, forbid communication\n");
		return false;
	}
	return true;
}

static int rfc_ta_read_device(struct i2c_client *client, u8 reg, u32 len, void *dst)
{
	struct rfc_info *ri = i2c_get_clientdata(client);
	u8 buf[256] = {};
	int ret = 0, i;

	if (ri->shutdown)
		return 0;

	pm_stay_awake(ri->dev);
	mutex_lock(&ri->suspend_lock);
	charger_dev_i2c_trans(get_charger_by_name("primary_dvchg"), true);

	for (i = 0; i < RFC_TA_RETRY; i++) {
		if (!rfc_ta_can_communicate(ri)) {
			ret = -EINVAL;
			break;
		}
		buf[0] = reg;
		buf[1] = crc8(rfc_crc8_table, buf, 1, 0);
		ret = i2c_transfer_buffer_flags(client, buf, 2, 0);
		if (ret < 0) {
			dev_err(ri->dev, "%s ret=%d a\n", __func__, ret);
		} else {
			usleep_range(RFC_TA_IO_GAP_US, RFC_TA_IO_GAP_US);
			ret = i2c_transfer_buffer_flags(client, buf, len + 1, I2C_M_RD);
			if (ret < 0) {
				dev_err(ri->dev, "%s ret=%d b\n", __func__, ret);
			} else if (buf[len] == crc8(rfc_crc8_table, buf, len, 0)) {
				memcpy(dst, buf, len);
				break;
			} else {
				u32 k;

				dev_err(ri->dev, "%s ret=%d c\n", __func__, ret);
				for (k = 0; k < len + 1; k++)
					dev_err(ri->dev, "%s data[%d]=%d c\n", __func__, k, buf[k]);
				ret = -EINVAL;
			}
		}
		udelay(RFC_TA_RETRY_DELAY_US);
	}

	charger_dev_i2c_trans(get_charger_by_name("primary_dvchg"), false);
	usleep_range(RFC_TA_IO_GAP_US, RFC_TA_IO_GAP_US);
	mutex_unlock(&ri->suspend_lock);
	pm_relax(ri->dev);
	return min(ret, 0);
}

static int rfc_ta_write_device(struct i2c_client *client, u8 reg, u32 len, const void *src)
{
	struct rfc_info *ri = i2c_get_clientdata(client);
	u8 buf[256] = {};
	int ret = 0, i;

	if (ri->shutdown)
		return 0;

	pm_stay_awake(ri->dev);
	mutex_lock(&ri->suspend_lock);
	charger_dev_i2c_trans(get_charger_by_name("primary_dvchg"), true);

	for (i = 0; i < RFC_TA_RETRY; i++) {
		if (!rfc_ta_can_communicate(ri)) {
			dev_err(ri->dev, "%s %d\n", __func__, 0xf1);
			ret = -EINVAL;
			break;
		}
		buf[0] = reg;
		buf[1] = len;
		memcpy(&buf[2], src, len);
		buf[len + 2] = crc8(rfc_crc8_table, buf, len + 2, 0);
		ret = i2c_transfer_buffer_flags(client, buf, len + 3, 0);
		if (ret >= 0)
			break;
		udelay(RFC_TA_RETRY_DELAY_US);
		dev_err(ri->dev, "%s ret=%d\n", __func__, ret);
	}

	charger_dev_i2c_trans(get_charger_by_name("primary_dvchg"), false);
	usleep_range(RFC_TA_IO_GAP_US, RFC_TA_IO_GAP_US);
	mutex_unlock(&ri->suspend_lock);
	pm_relax(ri->dev);
	return min(ret, 0);
}

/* write <len> bytes and read them back, retry on mismatch */
static int rfc_ta_i2c_write_verify(struct rfc_info *ri, u8 reg, u32 len, const void *val,
				   const char *tag)
{
	u8 rd[8] = {};
	int ret = 0, i;

	for (i = 0; i < RFC_TA_RETRY; i++) {
		ret = rfc_ta_write_device(ri->client, reg, len, val);
		if (ret >= 0) {
			ret = rfc_ta_read_device(ri->client, reg, len, rd);
			if (ret >= 0) {
				if (!memcmp(rd, val, len))
					return ret;
				dev_err(ri->dev, "%s check fail\n", tag);
				ret = -EINVAL;
			}
		}
		udelay(RFC_TA_RETRY_DELAY_US);
	}
	return ret;
}

static int rfc_ta_i2c_update8(struct rfc_info *ri, u8 reg, u8 val, u8 mask)
{
	u8 cur = 0, rd = 0;
	int ret = 0, i;

	mutex_lock(&ri->io_lock);
	val &= mask;
	for (i = 0; i < RFC_TA_RETRY; i++) {
		ret = rfc_ta_read_device(ri->client, reg, 1, &cur);
		if (ret >= 0) {
			cur = (cur & ~mask) | val;
			ret = rfc_ta_write_device(ri->client, reg, 1, &cur);
			if (ret >= 0) {
				ret = rfc_ta_read_device(ri->client, reg, 1, &rd);
				if (ret >= 0) {
					if (rd == cur)
						break;
					dev_err(ri->dev, "%s check fail(0x%02X,0x%02X)\n",
						"rfc_ta_i2c_update8", cur, rd);
					ret = -EINVAL;
				}
			}
		}
		udelay(RFC_TA_RETRY_DELAY_US);
	}
	mutex_unlock(&ri->io_lock);
	return ret;
}

static int rfc_ta_i2c_update32(struct rfc_info *ri, u32 val, u32 mask)
{
	u32 cur = 0, rd = 0;
	int ret = 0, i;

	mutex_lock(&ri->io_lock);
	for (i = 0; i < RFC_TA_RETRY; i++) {
		ret = rfc_ta_read_device(ri->client, RFC_REG_VI, 4, &cur);
		if (ret >= 0) {
			cur = (cur & ~mask) | (val & mask);
			ret = rfc_ta_write_device(ri->client, RFC_REG_VI, 4, &cur);
			if (ret >= 0) {
				ret = rfc_ta_read_device(ri->client, RFC_REG_VI, 4, &rd);
				if (ret >= 0) {
					if (rd == cur)
						break;
					dev_err(ri->dev, "%s check fail(0x%08X,0x%08X)\n",
						"rfc_ta_i2c_update32", cur, rd);
					ret = -EINVAL;
				}
			}
		}
		udelay(RFC_TA_RETRY_DELAY_US);
	}
	mutex_unlock(&ri->io_lock);
	return ret;
}

/* read a register under io_lock */
static int rfc_prop_read(struct prop_ta_classdev *ta, u8 reg, u32 len, void *dst)
{
	struct rfc_info *ri = to_rfc(ta);
	int ret;

	mutex_lock(&ri->io_lock);
	ret = rfc_ta_read_device(ri->client, reg, len, dst);
	mutex_unlock(&ri->io_lock);
	return ret;
}

static int rfc_prop_read_bytes(struct prop_ta_classdev *ta, u8 reg, u32 reglen, u8 *buf,
			       u32 len, const char *tag)
{
	u8 tmp[8] = {};
	int ret = rfc_prop_read(ta, reg, reglen, tmp);

	if (ret < 0)
		return ret;
	memcpy(buf, tmp, min(len, reglen));
	if (reglen == 4)
		dev_info(to_rfc(ta)->dev, "%s 0x%04X\n", tag, *(u32 *)tmp);
	return 0;
}

static int rfc_prop_ta_get_verinfo(struct prop_ta_classdev *ta, u8 *buf, u32 len)
{
	return rfc_prop_read_bytes(ta, RFC_REG_VERINFO, 4, buf, len, __func__);
}

static int rfc_prop_ta_get_fwcode(struct prop_ta_classdev *ta, u8 *buf, u32 len)
{
	return rfc_prop_read_bytes(ta, RFC_REG_FWCODE, 4, buf, len, __func__);
}

static int rfc_prop_ta_get_mfinfo(struct prop_ta_classdev *ta, u8 *buf, u32 len)
{
	return rfc_prop_read_bytes(ta, RFC_REG_MFINFO, 8, buf, len, __func__);
}

static int rfc_prop_ta_get_datecode(struct prop_ta_classdev *ta, u8 *buf, u32 len)
{
	return rfc_prop_read_bytes(ta, RFC_REG_DATECODE, 4, buf, len, __func__);
}

static int rfc_prop_get_word(struct prop_ta_classdev *ta, u8 reg, bool high, u32 *out,
			     const char *tag)
{
	u32 v = 0;
	int ret = rfc_prop_read(ta, reg, 4, &v);

	if (ret < 0)
		return ret;
	*out = high ? v >> 16 : v & 0xffff;
	dev_info(to_rfc(ta)->dev, "%s %d\n", tag, *out);
	return 0;
}

static int rfc_prop_ta_get_min_voltage(struct prop_ta_classdev *ta, u32 *mv)
{
	return rfc_prop_get_word(ta, RFC_REG_MINCAP, false, mv, __func__);
}

static int rfc_prop_ta_get_max_voltage(struct prop_ta_classdev *ta, u32 *mv)
{
	return rfc_prop_get_word(ta, RFC_REG_MAXCAP, false, mv, __func__);
}

static int rfc_prop_ta_get_min_current(struct prop_ta_classdev *ta, u32 *ma)
{
	return rfc_prop_get_word(ta, RFC_REG_MINCAP, true, ma, __func__);
}

static int rfc_prop_ta_get_max_current(struct prop_ta_classdev *ta, u32 *ma)
{
	return rfc_prop_get_word(ta, RFC_REG_MAXCAP, true, ma, __func__);
}

static int rfc_prop_ta_get_output_voltage(struct prop_ta_classdev *ta, u32 *mv)
{
	return rfc_prop_get_word(ta, RFC_REG_OUTPUT, false, mv, __func__);
}

static int rfc_prop_ta_get_output_current(struct prop_ta_classdev *ta, u32 *ma)
{
	return rfc_prop_get_word(ta, RFC_REG_OUTPUT, true, ma, __func__);
}

static int rfc_prop_ta_get_output_voltage_current(struct prop_ta_classdev *ta, u32 *mv, u32 *ma)
{
	u32 v = 0;
	int ret = rfc_prop_read(ta, RFC_REG_OUTPUT, 4, &v);

	if (ret < 0)
		return ret;
	*mv = v & 0xffff;
	*ma = v >> 16;
	dev_info(to_rfc(ta)->dev, "%s %d %d\n", __func__, *mv, *ma);
	return 0;
}

static int rfc_prop_ta_get_status(struct prop_ta_classdev *ta, u32 *status)
{
	u32 v = 0;
	int ret = rfc_prop_read(ta, RFC_REG_STATUS, 4, &v);

	if (ret < 0)
		return ret;
	*status = v;
	dev_info(to_rfc(ta)->dev, "%s 0x%04X\n", __func__, v);
	return 0;
}

static int rfc_prop_get_temp(struct prop_ta_classdev *ta, u32 *temp, bool high, const char *tag)
{
	u16 v = 0;
	int ret = rfc_prop_read(ta, RFC_REG_TEMP, 2, &v);

	if (ret < 0)
		return ret;
	*temp = high ? v >> 8 : (u8)v;
	dev_info(to_rfc(ta)->dev, "%s %d\n", tag, *temp);
	return 0;
}

static int rfc_prop_ta_get_temp1(struct prop_ta_classdev *ta, u32 *temp)
{
	return rfc_prop_get_temp(ta, temp, false, __func__);
}

static int rfc_prop_ta_get_temp2(struct prop_ta_classdev *ta, u32 *temp)
{
	return rfc_prop_get_temp(ta, temp, true, __func__);
}

static int rfc_prop_ta_set_output_control(struct prop_ta_classdev *ta, u32 en)
{
	struct rfc_info *ri = to_rfc(ta);
	u8 val = en & 1;
	int ret = 0, i;

	dev_info(ri->dev, "%s 0x%02X\n", __func__, val);
	mutex_lock(&ri->io_lock);
	for (i = 0; i < RFC_TA_RETRY; i++) {
		ret = rfc_ta_write_device(ri->client, RFC_REG_OUTCTL, 1, &val);
		if (ret >= 0)
			break;
		udelay(RFC_TA_RETRY_DELAY_US);
	}
	mutex_unlock(&ri->io_lock);
	return ret;
}

static int rfc_prop_ta_get_output_control_support(struct prop_ta_classdev *ta, bool *support)
{
	struct rfc_info *ri = to_rfc(ta);
	u32 status = 0;
	int ret = rfc_prop_read(ta, RFC_REG_STATUS, 4, &status);

	if (ret < 0) {
		dev_err(ri->dev, "get output control support failed:%d\n", ret);
		return ret;
	}
	dev_info(ri->dev, "get chg stat:0x%x\n", status);
	*support = !!(status & RFC_STATUS_OUTCTL_SUP);
	return 0;
}

static int rfc_prop_ta_set_mode(struct prop_ta_classdev *ta, u32 mode)
{
	struct rfc_info *ri = to_rfc(ta);
	u8 val = mode;
	int ret;

	dev_info(ri->dev, "%s 0x%02X\n", __func__, val);
	mutex_lock(&ri->io_lock);
	ret = rfc_ta_i2c_write_verify(ri, RFC_REG_MODE, 1, &val, "rfc_ta_i2c_write8");
	mutex_unlock(&ri->io_lock);
	return ret;
}

static int rfc_prop_ta_set_voltage(struct prop_ta_classdev *ta, u32 mv)
{
	struct rfc_info *ri = to_rfc(ta);

	dev_info(ri->dev, "%s %d\n", __func__, mv);
	return rfc_ta_i2c_update32(ri, mv, 0xffff);
}

static int rfc_prop_ta_set_current(struct prop_ta_classdev *ta, u32 ma)
{
	struct rfc_info *ri = to_rfc(ta);

	dev_info(ri->dev, "%s %d\n", __func__, ma);
	return rfc_ta_i2c_update32(ri, ma << 16, 0xffff0000);
}

static int rfc_prop_ta_suspend(struct prop_ta_classdev *ta)
{
	dev_info(to_rfc(ta)->dev, "%s\n", __func__);
	return 0;
}

static int rfc_prop_ta_resume(struct prop_ta_classdev *ta)
{
	dev_info(to_rfc(ta)->dev, "%s\n", __func__);
	return 0;
}

static int rfc_prop_ta_set_voltage_current(struct prop_ta_classdev *ta, u32 mv, u32 ma)
{
	struct rfc_info *ri = to_rfc(ta);
	u32 val = (mv & 0xffff) | (ma << 16);
	u8 mode = 0;
	int ret;

	dev_info(ri->dev, "%s %d %d\n", __func__, mv, ma);
	mutex_lock(&ri->io_lock);
	ret = rfc_ta_i2c_write_verify(ri, RFC_REG_VI, 4, &val, "rfc_ta_i2c_write32");
	mutex_unlock(&ri->io_lock);

	mutex_lock(&ri->io_lock);
	rfc_ta_read_device(ri->client, RFC_REG_MODE, 1, &mode);
	mutex_unlock(&ri->io_lock);
	dev_info(ri->dev, "mode = 0x%02X\n", mode);
	return ret;
}

static int rfc_prop_ta_authentication(struct prop_ta_classdev *ta)
{
	dev_info(to_rfc(ta)->dev, "%s\n", __func__);
	return 0;
}

static int rfc_prop_ta_enable_wdt(struct prop_ta_classdev *ta, bool en)
{
	struct rfc_info *ri = to_rfc(ta);

	dev_info(ri->dev, "%s %d\n", __func__, en);
	return rfc_ta_i2c_update8(ri, RFC_REG_MODE, en ? RFC_MODE_WDT_EN : 0, RFC_MODE_WDT_EN);
}

static int rfc_prop_ta_set_wdt(struct prop_ta_classdev *ta, u32 sec)
{
	struct rfc_info *ri = to_rfc(ta);
	u16 val = sec;
	int ret;

	dev_info(ri->dev, "%s %d\n", __func__, sec);
	mutex_lock(&ri->io_lock);
	ret = rfc_ta_i2c_write_verify(ri, RFC_REG_WDT, 2, &val, "rfc_ta_i2c_write16");
	mutex_unlock(&ri->io_lock);
	return ret;
}

static int rfc_prop_ta_get_power_limit(struct prop_ta_classdev *ta, u32 *watt)
{
	struct rfc_info *ri = to_rfc(ta);
	u16 v = 0;
	int ret = rfc_prop_read(ta, RFC_REG_POWER_LIMIT, 2, &v);

	if (ret < 0) {
		dev_info(ri->dev, "%s fail\n", __func__);
		return ret;
	}
	*watt = v / 10;
	dev_info(ri->dev, "%s %d\n", __func__, *watt);
	return 0;
}

static int rfc_prop_ta_get_max_power_duration(struct prop_ta_classdev *ta, u32 *sec)
{
	struct rfc_info *ri = to_rfc(ta);
	u32 status = 0, mark, watt = 0;
	int ret = rfc_prop_read(ta, RFC_REG_STATUS, 4, &status);

	if (ret < 0)
		return ret;
	dev_info(ri->dev, "%s 0x%04X\n", __func__, status);

	mark = (status >> 12) & 0xf;
	if (!mark) {
		dev_info(ri->dev, "currently using an old unmarked TA");
		ret = rfc_prop_ta_get_power_limit(ta, &watt);
		if (ret < 0)
			return ret;
		switch (watt) {
		case 25:
			*sec = 1800;
			break;
		case 33:
			*sec = 1200;
			break;
		case 45:
			*sec = 900;
			break;
		case 120:
			*sec = 180;
			break;
		case 180:
			*sec = 60;
			break;
		case 68:
		default:
			*sec = 300;
			break;
		}
	} else {
		dev_info(ri->dev, "currently using an marked TA");
		*sec = mark * 60;
	}
	return 0;
}

static const struct prop_ta_ops rfc_prop_ta_ops = {
	.get_verinfo = rfc_prop_ta_get_verinfo,
	.get_fwcode = rfc_prop_ta_get_fwcode,
	.get_mfinfo = rfc_prop_ta_get_mfinfo,
	.get_datecode = rfc_prop_ta_get_datecode,
	.get_min_voltage = rfc_prop_ta_get_min_voltage,
	.get_max_voltage = rfc_prop_ta_get_max_voltage,
	.get_min_current = rfc_prop_ta_get_min_current,
	.get_max_current = rfc_prop_ta_get_max_current,
	.get_output_voltage = rfc_prop_ta_get_output_voltage,
	.get_output_current = rfc_prop_ta_get_output_current,
	.get_status = rfc_prop_ta_get_status,
	.get_temp1 = rfc_prop_ta_get_temp1,
	.get_temp2 = rfc_prop_ta_get_temp2,
	.set_output_control = rfc_prop_ta_set_output_control,
	.get_output_control_support = rfc_prop_ta_get_output_control_support,
	.set_mode = rfc_prop_ta_set_mode,
	.set_voltage = rfc_prop_ta_set_voltage,
	.set_current = rfc_prop_ta_set_current,
	.suspend = rfc_prop_ta_suspend,
	.resume = rfc_prop_ta_resume,
	.set_voltage_current = rfc_prop_ta_set_voltage_current,
	.get_output_voltage_current = rfc_prop_ta_get_output_voltage_current,
	.authentication = rfc_prop_ta_authentication,
	.enable_wdt = rfc_prop_ta_enable_wdt,
	.set_wdt = rfc_prop_ta_set_wdt,
	.get_power_limit = rfc_prop_ta_get_power_limit,
	.get_max_power_duration = rfc_prop_ta_get_max_power_duration,
};

static int rfc_ta_i2c_probe(struct i2c_client *client)
{
	struct pinctrl *pinctrl;
	struct rfc_info *ri;
	int ret;

	dev_info(&client->dev, "%s\n", __func__);
	ri = devm_kzalloc(&client->dev, sizeof(*ri), GFP_KERNEL);
	if (!ri)
		return -ENOMEM;

	ri->dev = &client->dev;
	ri->client = client;
	mutex_init(&ri->io_lock);
	mutex_init(&ri->suspend_lock);
	ri->ta.name = "rfc_ta";
	ri->ta.ops = &rfc_prop_ta_ops;
	i2c_set_clientdata(client, ri);
	crc8_populate_msb(rfc_crc8_table, RFC_CRC8_POLY);

	pinctrl = devm_pinctrl_get(ri->dev);
	if (!IS_ERR(pinctrl)) {
		pinctrl_i2c_data_gpio = pinctrl_lookup_state(pinctrl, "i2c_sda_mode");
		if (!IS_ERR(pinctrl_i2c_data_gpio))
			pinctrl_select_state(pinctrl, pinctrl_i2c_data_gpio);
		else
			pr_err("Cannot find pinctrl pinctrl_i2c_data_gpio\n");
		pinctrl_i2c_clk_gpio = pinctrl_lookup_state(pinctrl, "i2c_sclk_mode");
		if (!IS_ERR(pinctrl_i2c_clk_gpio))
			pinctrl_select_state(pinctrl, pinctrl_i2c_clk_gpio);
		else
			pr_err("Cannot find pinctrl pinctrl_i2c_clk_gpio\n");
	} else {
		pr_err("Cannot find ftm pinctrl!\n");
	}

	ret = devm_prop_ta_classdev_register(ri->dev, &ri->ta);
	if (ret < 0) {
		dev_err(ri->dev, "%s add prop ta classdev fail(%d)\n", __func__, ret);
		return ret;
	}
	ri->shutdown = false;
	dev_info(ri->dev, "%s successfully\n", __func__);
	return 0;
}

static void rfc_ta_i2c_remove(struct i2c_client *client)
{
	dev_info(&client->dev, "%s\n", __func__);
}

static void rfc_ta_i2c_shutdown(struct i2c_client *client)
{
	struct rfc_info *ri = i2c_get_clientdata(client);

	dev_info(&client->dev, "%s\n", __func__);
	ri->shutdown = true;
}

static int rfc_ta_i2c_suspend(struct device *dev)
{
	struct rfc_info *ri = dev_get_drvdata(dev);

	dev_info(dev, "%s\n", __func__);
	mutex_lock(&ri->suspend_lock);
	return 0;
}

static int rfc_ta_i2c_resume(struct device *dev)
{
	struct rfc_info *ri = dev_get_drvdata(dev);

	dev_info(dev, "%s\n", __func__);
	mutex_unlock(&ri->suspend_lock);
	return 0;
}

static SIMPLE_DEV_PM_OPS(rfc_ta_pm_ops, rfc_ta_i2c_suspend, rfc_ta_i2c_resume);

static const struct of_device_id rfc_ta_of_match[] = {
	{ .compatible = "richtek,rfc_ta" },
	{ }
};
MODULE_DEVICE_TABLE(of, rfc_ta_of_match);

static const struct i2c_device_id rfc_ta_i2c_id[] = {
	{ "rfc_ta" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, rfc_ta_i2c_id);

static struct i2c_driver rfc_ta_i2c_driver = {
	.driver = {
		.name = "rfc_ta",
		.of_match_table = rfc_ta_of_match,
		.pm = &rfc_ta_pm_ops,
	},
	.probe = rfc_ta_i2c_probe,
	.remove = rfc_ta_i2c_remove,
	.shutdown = rfc_ta_i2c_shutdown,
	.id_table = rfc_ta_i2c_id,
};
module_i2c_driver(rfc_ta_i2c_driver);

MODULE_AUTHOR("ShuFanLee <shufan_lee@richtek.com>");
MODULE_DESCRIPTION("Ricthek Fast Charge TA Driver");
MODULE_VERSION(RFC_TA_VERSION);
MODULE_LICENSE("GPL");
