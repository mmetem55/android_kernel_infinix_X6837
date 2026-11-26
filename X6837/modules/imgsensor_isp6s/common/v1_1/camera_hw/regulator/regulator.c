// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 */

#include "regulator.h"


static const int regulator_voltage[] = {
	0, 900000, 1000000, 1050000, 1100000, 1100000, 1200000, 1210000,
	1220000, 1250000, 1260000, 1270000, 1280000, 1290000, 1300000,
	1500000, 1800000, 1804000, 2200000, 2350000, 2500000, 2800000,
	2900000,
};

struct REGULATOR_CTRL regulator_control[REGULATOR_TYPE_MAX_NUM] = {
	{"vcama"},
	{"vcama1"},
	{"vcamaf"},
	{"vcamd"},
	{"vs2pmu"},
	{"exta2"},
	{"extd2"},
	{"vcamio"},
};

/*
 * External dual/quad LDO (i2c 0x28, DT "mediatek,cam_vdd_ext") used when a
 * sensor has no PMIC regulator for a rail.  Reverse engineered from the stock
 * imgsensor_isp6s.ko (single_ldo_control / single_ldo_disable):
 *   reg 0x0e is the enable mask, regs 3..6 the output voltage, reg 2 a
 *   channel select that is written together with the voltage.
 *   pin AVDD(3)  : reg5, (uV-1.2V)/4/3125, reg2=4, enable bit 0x04
 *   pin DVDD(6)  : reg3, (uV-0.6V)/6000,   reg2=1, enable bit 0x01
 *   pin EXTA2(8) : reg6, (uV-1.2V)/4/3125, reg2=4, enable bit 0x08
 *   pin EXTD2(9) : reg4, (uV-0.6V)/6000,   reg2=2, enable bit 0x02
 */
#include <linux/i2c.h>
#include <linux/pinctrl/consumer.h>

static struct i2c_client *ext_ldo_i2c_client;
static struct pinctrl *ext_ldo_pinctrl;
static struct pinctrl_state *ext_ldo_hwen_low;
static DEFINE_MUTEX(ext_ldo_pinctrl_lock);
static DEFINE_MUTEX(ext_ldo_mutex);

static void ext_ldo_hwen_select_low(void)
{
	if (IS_ERR_OR_NULL(ext_ldo_pinctrl) || IS_ERR_OR_NULL(ext_ldo_hwen_low))
		return;
	mutex_lock(&ext_ldo_pinctrl_lock);
	pinctrl_select_state(ext_ldo_pinctrl, ext_ldo_hwen_low);
	mutex_unlock(&ext_ldo_pinctrl_lock);
}

static int ext_ldo_wr(u8 reg, u8 val)
{
	int ret = i2c_smbus_write_byte_data(ext_ldo_i2c_client, reg, val);

	if (ret < 0)
		PK_DBG("ext_ldo: write reg 0x%x fail %d\n", reg, ret);
	return ret;
}

static int ext_ldo_rd(u8 reg)
{
	int ret = i2c_smbus_read_byte_data(ext_ldo_i2c_client, reg);

	if (ret < 0)
		PK_DBG("ext_ldo: read reg 0x%x fail %d\n", reg, ret);
	return ret;
}

static void single_ldo_control(int pin, int uV)
{
	int en;

	if (!ext_ldo_i2c_client)
		return;
	ext_ldo_hwen_select_low();
	en = ext_ldo_rd(0x0e);
	if (en < 0)
		en = 0;

	switch (pin) {
	case IMGSENSOR_HW_PIN_AVDD:
		ext_ldo_wr(0x05, ((uV - 1200000) >> 2) / 3125);
		ext_ldo_wr(0x02, 4);
		en |= 0x04;
		break;
	case IMGSENSOR_HW_PIN_DVDD:
		ext_ldo_wr(0x03, (uV - 600000) / 6000);
		ext_ldo_wr(0x02, 1);
		en |= 0x01;
		break;
	case IMGSENSOR_HW_PIN_EXTA2:
		ext_ldo_wr(0x06, ((uV - 1200000) >> 2) / 3125);
		ext_ldo_wr(0x02, 4);
		en |= 0x08;
		break;
	case IMGSENSOR_HW_PIN_EXTD2:
		ext_ldo_wr(0x04, (uV - 600000) / 6000);
		ext_ldo_wr(0x02, 2);
		en |= 0x02;
		break;
	default:
		return;
	}
	ext_ldo_wr(0x0e, en);
}

static void single_ldo_disable(int pin)
{
	int en;

	if (!ext_ldo_i2c_client)
		return;
	en = ext_ldo_rd(0x0e);
	if (en < 0)
		en = 0;

	switch (pin) {
	case IMGSENSOR_HW_PIN_AVDD:
		en &= 0x0b;
		break;
	case IMGSENSOR_HW_PIN_DVDD:
		en &= 0x0e;
		break;
	case IMGSENSOR_HW_PIN_EXTA2:
		en &= 0x07;
		break;
	case IMGSENSOR_HW_PIN_EXTD2:
		en &= 0x0d;
		break;
	default:
		return;
	}
	ext_ldo_wr(0x0e, en);
	ext_ldo_rd(0x0e);
}

static int ext_ldo_i2c_probe(struct i2c_client *client)
{
	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA)) {
		dev_err(&client->dev, "ext_ldo: smbus byte data not supported\n");
		return -ENODEV;
	}
	ext_ldo_i2c_client = client;
	ext_ldo_hwen_select_low();
	/* everything off until a sensor asks for a rail */
	ext_ldo_wr(0x0e, 0);
	dev_info(&client->dev, "ext_ldo: ready\n");
	return 0;
}

static void ext_ldo_i2c_remove(struct i2c_client *client)
{
	ext_ldo_i2c_client = NULL;
}

static const struct of_device_id ext_ldo_i2c_of_match[] = {
	{ .compatible = "mediatek,cam_vdd_ext" },
	{ }
};

static struct i2c_driver ext_ldo_i2c_driver = {
	.probe = ext_ldo_i2c_probe,
	.remove = ext_ldo_i2c_remove,
	.driver = {
		.name = "cam_vdd_ext",
		.of_match_table = ext_ldo_i2c_of_match,
	},
};

static int ext_ldo_probe(struct platform_device *pdev)
{
	ext_ldo_pinctrl = devm_pinctrl_get(&pdev->dev);
	if (IS_ERR(ext_ldo_pinctrl)) {
		dev_err(&pdev->dev, "ext_ldo: no pinctrl\n");
		return PTR_ERR(ext_ldo_pinctrl);
	}
	ext_ldo_hwen_low = pinctrl_lookup_state(ext_ldo_pinctrl, "extldo_en_low");
	if (IS_ERR(ext_ldo_hwen_low))
		dev_err(&pdev->dev, "ext_ldo: no extldo_en_low state\n");
	return 0;
}

static const struct of_device_id ext_ldo_of_match[] = {
	{ .compatible = "mediatek,cam_vdd_extldo" },
	{ }
};

static struct platform_driver ext_ldo_platform_driver = {
	.probe = ext_ldo_probe,
	.driver = {
		.name = "cam_vdd_extldo",
		.of_match_table = ext_ldo_of_match,
	},
};

int imgsensor_ext_ldo_register(void)
{
	int ret = platform_driver_register(&ext_ldo_platform_driver);

	if (ret)
		return ret;
	ret = i2c_add_driver(&ext_ldo_i2c_driver);
	if (ret)
		platform_driver_unregister(&ext_ldo_platform_driver);
	return ret;
}

void imgsensor_ext_ldo_unregister(void)
{
	i2c_del_driver(&ext_ldo_i2c_driver);
	platform_driver_unregister(&ext_ldo_platform_driver);
}

static struct REGULATOR reg_instance;

static enum IMGSENSOR_RETURN regulator_init(
	void *pinstance,
	struct IMGSENSOR_HW_DEVICE_COMMON *pcommon)
{
	struct REGULATOR *preg = (struct REGULATOR *)pinstance;
	int type, idx, ret = 0;
	char str_regulator_name[LENGTH_FOR_SNPRINTF];

	for (idx = IMGSENSOR_SENSOR_IDX_MIN_NUM;
		idx < IMGSENSOR_SENSOR_IDX_MAX_NUM;
		idx++) {
		for (type = 0;
			type < REGULATOR_TYPE_MAX_NUM;
			type++) {
			memset(str_regulator_name, 0,
				sizeof(str_regulator_name));
			ret = snprintf(str_regulator_name,
				sizeof(str_regulator_name),
				"cam%d_%s",
				idx,
				regulator_control[type].pregulator_type);
			if (ret < 0)
				PK_DBG("NOTICE: %s, snprintf err, %d\n",
					__func__, ret);

			preg->pregulator[idx][type] = regulator_get_optional(
					&pcommon->pplatform_device->dev,
					str_regulator_name);

			if (IS_ERR_OR_NULL(preg->pregulator[idx][type])) {
				PK_DBG("NOTICE: %s, regulator[%d][%d] err: %s %d\n",
					__func__, idx, type, str_regulator_name,
					PTR_ERR_OR_ZERO(preg->pregulator[idx][type]));
				preg->pregulator[idx][type] = NULL;
			}
			atomic_set(&preg->enable_cnt[idx][type], 0);
		}
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN regulator_release(void *pinstance)
{
	struct REGULATOR *preg = (struct REGULATOR *)pinstance;
	int type, idx;
	struct regulator *pregulator = NULL;
	atomic_t *enable_cnt = NULL;

	for (idx = IMGSENSOR_SENSOR_IDX_MIN_NUM;
		idx < IMGSENSOR_SENSOR_IDX_MAX_NUM;
		idx++) {

		for (type = 0; type < REGULATOR_TYPE_MAX_NUM; type++) {
			pregulator = preg->pregulator[idx][type];
			enable_cnt = &preg->enable_cnt[idx][type];
			if (pregulator != NULL) {
				for (; atomic_read(enable_cnt) > 0; ) {
					regulator_disable(pregulator);
					atomic_dec(enable_cnt);
				}
			}
		}
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN regulator_set(
	void *pinstance,
	enum IMGSENSOR_SENSOR_IDX   sensor_idx,
	enum IMGSENSOR_HW_PIN       pin,
	enum IMGSENSOR_HW_PIN_STATE pin_state)
{
	struct regulator     *pregulator;
	struct REGULATOR     *preg = (struct REGULATOR *)pinstance;
	atomic_t             *enable_cnt;
	int type;
	int uV;

	if (pin > IMGSENSOR_HW_PIN_DOVDD   ||
	    pin < IMGSENSOR_HW_PIN_AVDD    ||
	    pin_state < IMGSENSOR_HW_PIN_STATE_LEVEL_0 ||
	    pin_state >= IMGSENSOR_HW_PIN_STATE_LEVEL_HIGH ||
	    (unsigned int)sensor_idx >= IMGSENSOR_SENSOR_IDX_MAX_NUM)
		return IMGSENSOR_RETURN_ERROR;

	type = pin - IMGSENSOR_HW_PIN_AVDD;
	uV = regulator_voltage[pin_state];
	pregulator = preg->pregulator[(unsigned int)sensor_idx][type];
	enable_cnt = &preg->enable_cnt[(unsigned int)sensor_idx][type];

	if (!pregulator) {
		/* no PMIC rail for this sensor: use the external LDO */
		if (pin_state == IMGSENSOR_HW_PIN_STATE_LEVEL_0) {
			single_ldo_disable(pin);
		} else {
			mutex_lock(&ext_ldo_mutex);
			single_ldo_control(pin, uV);
			mutex_unlock(&ext_ldo_mutex);
		}
		return IMGSENSOR_RETURN_SUCCESS;
	}

	if (pin_state != IMGSENSOR_HW_PIN_STATE_LEVEL_0) {
		if (regulator_set_voltage(pregulator, uV, uV))
			PK_DBG("[regulator]fail to set voltage, pin:%d uV:%d\n",
				pin, uV);
		if (regulator_enable(pregulator)) {
			PK_DBG("[regulator]fail to enable, pin:%d uV:%d\n",
				pin, uV);
			return IMGSENSOR_RETURN_ERROR;
		}
		atomic_inc(enable_cnt);
	} else {
		if (regulator_disable(pregulator)) {
			PK_DBG("[regulator]fail to disable, pin:%d\n", pin);
			return IMGSENSOR_RETURN_ERROR;
		}
		atomic_dec(enable_cnt);
	}

	return IMGSENSOR_RETURN_SUCCESS;
}

static enum IMGSENSOR_RETURN regulator_dump(void *pinstance)
{
	struct REGULATOR *preg = (struct REGULATOR *)pinstance;
	int i, j;
	int enable = 0;

	for (j = IMGSENSOR_SENSOR_IDX_MIN_NUM;
		j < IMGSENSOR_SENSOR_IDX_MAX_NUM;
		j++) {

		for (i = REGULATOR_TYPE_VCAMA;
		i < REGULATOR_TYPE_MAX_NUM;
		i++) {
			if (!preg->pregulator[j][i])
				continue;

			if (regulator_is_enabled(preg->pregulator[j][i]) &&
				atomic_read(&preg->enable_cnt[j][i]) != 0)
				enable = 1;
			else
				enable = 0;

			PK_DBG("[sensor_dump][regulator] index= %d, %s = %d, enable = %d\n",
				j,
				regulator_control[i].pregulator_type,
				regulator_get_voltage(preg->pregulator[j][i]),
				enable);
		}
	}
	return IMGSENSOR_RETURN_SUCCESS;
}

static struct IMGSENSOR_HW_DEVICE device = {
	.id        = IMGSENSOR_HW_ID_REGULATOR,
	.pinstance = (void *)&reg_instance,
	.init      = regulator_init,
	.set       = regulator_set,
	.release   = regulator_release,
	.dump      = regulator_dump
};

enum IMGSENSOR_RETURN imgsensor_hw_regulator_open(
	struct IMGSENSOR_HW_DEVICE **pdevice)
{
	*pdevice = &device;
	return IMGSENSOR_RETURN_SUCCESS;
}

