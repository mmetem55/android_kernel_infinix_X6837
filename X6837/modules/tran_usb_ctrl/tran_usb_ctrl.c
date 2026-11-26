// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion USB signal (D+/D-) control for the charger.
 *
 * Reconstructed from tran_usb_ctrl.ko.  One "usb_control" tran_device
 * serialises the users of the USB data lines (HVDCP, TC30, RFC handshake,
 * TA off) and drives them through the charger IC dp/dm switch, the dvchg
 * dp/dm switch or plain pinctrl GPIO states.
 */

#include <linux/delay.h>
#include <linux/gpio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>

#include "charger_class.h"
#include "prop_ta_class.h"
#include "tran_common_class.h"

#define UC_LOG(lvl, fmt, ...)	pr_##lvl("[USB_CONTROL] " fmt, ##__VA_ARGS__)

/* usb control owners */
enum usb_ctrl_type {
	USB_CTRL_NONE,
	USB_CTRL_HVDCP,
	USB_CTRL_TC30,
	USB_CTRL_RFC,
	USB_CTRL_TA_OFF,
	USB_CTRL_MAX,
};

/* props of the "usb_control" tran_device */
#define UC_PROP_ABORT_SET	3
#define UC_PROP_ABORT_CLR	4
#define UC_PROP_HVDCP		0xd
#define UC_PROP_TC30		0xe
#define UC_PROP_RFC		0xf
#define UC_PROP_TA_OFF		0x10
#define UC_PROP_NOP		0x11
#define UC_PROP_QC3		0x12

/* control types from the dts */
#define UC_BY_SWITCH_IC		1
#define UC_BY_GPIO		2
#define UC_BY_IC_AND_GPIO	3
#define UC_RFC_BY_CP_IC		1
#define UC_TA_BY_GPIO		1

enum usb_pin {
	PIN_DEFAULT,
	PIN_HVDCP_HANDSHAKE,
	PIN_HVDCP_BOOST_5V,
	PIN_HVDCP_BOOST_9V,
	PIN_HVDCP_RESET,
	PIN_TC30_HANDSHAKE,
	PIN_TC30_RESET,
	PIN_RFC_I2C_MODE,
	PIN_RFC_DUAL_HIGH,
	PIN_RFC_HIGH_LOW,
	PIN_RFC_RESET,
	PIN_RFC_USB_SWITCH_ON,
	PIN_RFC_USB_SWITCH_OFF,
	PIN_TA_OFF,
	PIN_TA_RESET,
	PIN_MAX,
};

/* pinctrl state names, indexed by enum usb_pin */
static const char * const usb_pin_name[PIN_MAX] = {
	[PIN_DEFAULT]		= "default",
	[PIN_HVDCP_HANDSHAKE]	= "hvdcp_handshake",
	[PIN_HVDCP_BOOST_5V]	= "hvdcp_boost_5v",
	[PIN_HVDCP_BOOST_9V]	= "hvdcp_boost_9v",
	[PIN_HVDCP_RESET]	= "hvdcp_reset",
	[PIN_TC30_HANDSHAKE]	= "tc30_handshake",
	[PIN_TC30_RESET]	= "tc30_reset",
	[PIN_RFC_I2C_MODE]	= "rfc_i2c_mode",
	[PIN_RFC_DUAL_HIGH]	= "rfc_dual_high",
	[PIN_RFC_HIGH_LOW]	= "rfc_high_low",
	[PIN_RFC_RESET]		= "rfc_reset",
	[PIN_RFC_USB_SWITCH_ON]	= "rfc_usb_switch_on",
	[PIN_RFC_USB_SWITCH_OFF] = "rfc_usb_switch_off",
	[PIN_TA_OFF]		= "ta_off",
	[PIN_TA_RESET]		= "ta_reset",
};

struct usb_info {
	struct device *dev;
	struct tran_device *tran_dev;
	struct tran_properties props;
	struct charger_device *chg_dev;		/* primary_chg */
	struct charger_device *dvchg_dev;	/* primary_dvchg */
	struct mutex usb_lock;
	struct mutex pinctrl_lock;
	struct mutex gpio_lock;
	u32 switch_control_type;
	u32 rfc_control_type;
	u32 ta_control_type;
	int cur_ctrl;
	int cur_val;
	int dp_gpio;
	int dm_gpio;
	bool abort;		/* a handshake wait must end early */
	bool tc30_by_switch_ic_oneshot;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pin[PIN_MAX];
};

static const char * const usb_ctrl_name[USB_CTRL_MAX] = {
	"USB_CTRL_NONE", "USB_CTRL_HVDCP", "USB_CTRL_TC30", "USB_CTRL_RFC", "USB_CTRL_TA_OFF",
};

static int pinctrl_select_state_lock(struct usb_info *info, enum usb_pin pin)
{
	struct pinctrl_state *st = info->pin[pin];
	int ret;

	if (IS_ERR_OR_NULL(st)) {
		UC_LOG(err, "%s: pinctrl error!\n", __func__);
		return -EINVAL;
	}
	mutex_lock(&info->pinctrl_lock);
	ret = pinctrl_select_state(info->pinctrl, st);
	mutex_unlock(&info->pinctrl_lock);
	return ret;
}

/* wait up to <n> * 100ms, ends early (returns false) when the abort flag is set */
static bool usb_wait_abortable(struct usb_info *info, int n)
{
	int i;

	for (i = 0; i < n; i++) {
		if (!info->abort)
			return false;
		msleep(100);
	}
	return true;
}

static int gpio_get_usb_status(struct usb_info *info, int gpio)
{
	int val;

	mutex_lock(&info->gpio_lock);
	if (gpio_request(gpio, "default") < 0) {
		UC_LOG(err, "%s: gpio request failed\n", __func__);
		mutex_unlock(&info->gpio_lock);
		return 0;
	}
	val = gpiod_get_raw_value(gpio_to_desc(gpio));
	gpio_free(gpio);
	mutex_unlock(&info->gpio_lock);
	return val;
}

/* ---- HVDCP ----------------------------------------------------------------- */

static int hvdcp_by_switch_ic(struct usb_info *info, int val)
{
	struct charger_device *chg = info->chg_dev;
	int ret = 0;

	pr_info("[USB_CONTROL] " "%s: val = %d\n", __func__, val);
	switch (val) {
	case 0:
		ret = charger_dev_set_dp(chg, 0);
		if (!ret)
			ret = charger_dev_set_dm(chg, 0);
		if (ret)
			UC_LOG(err, "%s: hvdcp reset by switch ic failed(%d)\n", __func__, ret);
		break;
	case 1:
		ret = charger_dev_set_dp(chg, 1);
		if (ret) {
			UC_LOG(err, "%s: hvdcp handshake by switch ic set dp failed(%d)\n", __func__, ret);
			break;
		}
		ret = charger_dev_set_dm(chg, 1);
		if (ret) {
			UC_LOG(err, "%s: hvdcp handshake by switch ic set dm failed(%d)\n", __func__, ret);
			break;
		}
		msleep(100);
		ret = charger_dev_set_dp(chg, 2);
		if (ret) {
			UC_LOG(err, "%s: hvdcp handshake by switch ic failed(%d)\n", __func__, ret);
			break;
		}
		if (!usb_wait_abortable(info, 15))
			return 0;
		ret = charger_dev_set_dp(chg, 3);
		if (!ret)
			ret = charger_dev_set_dm(chg, 2);
		if (ret)
			UC_LOG(err, "%s: hvdcp boost 9v by switch ic failed(%d)\n", __func__, ret);
		break;
	case 2:
		ret = charger_dev_set_dm(chg, 0);
		if (!ret)
			ret = charger_dev_set_dp(chg, 2);
		if (ret)
			UC_LOG(err, "%s: hvdcp switch 5v by switch ic failed(%d)\n", __func__, ret);
		break;
	case 3:
		charger_dev_set_dp(chg, 3);
		ret = charger_dev_set_dm(chg, 2);
		if (ret)
			UC_LOG(err, "%s: hvdcp switch 9v by switch ic failed(%d)\n", __func__, ret);
		break;
	default:
		return 0;
	}
	if (!ret)
		msleep(100);
	return ret;
}

static int hvdcp_by_gpio(struct usb_info *info, int val)
{
	int ret = 0;

	pr_info("[USB_CONTROL] " "%s: val = %d\n", __func__, val);
	switch (val) {
	case 0:
		ret = pinctrl_select_state_lock(info, PIN_HVDCP_RESET);
		if (ret)
			UC_LOG(err, "%s: hvdcp reset by gpio failed(%d)\n", __func__, ret);
		break;
	case 1:
		ret = pinctrl_select_state_lock(info, PIN_HVDCP_HANDSHAKE);
		if (ret) {
			UC_LOG(err, "%s: hvdcp handshake by gpio failed(%d)\n", __func__, ret);
			break;
		}
		if (!usb_wait_abortable(info, 15))
			return 0;
		ret = pinctrl_select_state_lock(info, PIN_HVDCP_BOOST_9V);
		if (ret)
			UC_LOG(err, "%s: hvdcp boost 9v by gpio failed(%d)\n", __func__, ret);
		break;
	case 2:
		ret = pinctrl_select_state_lock(info, PIN_HVDCP_BOOST_5V);
		if (ret)
			UC_LOG(err, "%s: hvdcp switch 5v by gpio failed(%d)\n", __func__, ret);
		break;
	case 3:
		ret = pinctrl_select_state_lock(info, PIN_HVDCP_BOOST_9V);
		if (ret)
			UC_LOG(err, "%s: hvdcp switch 9v by gpio failed(%d)\n", __func__, ret);
		break;
	default:
		return 0;
	}
	if (!ret)
		msleep(100);
	return ret;
}

static int hvdcp_by_switch_ic_and_gpio(struct usb_info *info, int val)
{
	struct charger_device *chg = info->chg_dev;
	int ret = 0;

	pr_info("[USB_CONTROL] " "%s: val = %d\n", __func__, val);
	switch (val) {
	case 0:
		ret = pinctrl_select_state_lock(info, PIN_HVDCP_RESET);
		if (!ret) {
			charger_dev_set_dp(chg, 0);
			charger_dev_set_dm(chg, 0);
		} else {
			UC_LOG(err, "%s: hvdcp reset pinctrl by switch ic and gpio failed(%d)\n",
			       __func__, ret);
		}
		break;
	case 1:
		ret = charger_dev_set_dp(chg, 2);
		if (ret) {
			UC_LOG(err, "%s: hvdcp handshake by switch ic and gpio failed(%d)\n",
			       __func__, ret);
			break;
		}
		if (!usb_wait_abortable(info, 15))
			return 0;
		pinctrl_select_state_lock(info, PIN_HVDCP_BOOST_9V);
		charger_dev_set_dm(chg, 2);
		ret = charger_dev_set_dp(chg, 0);
		if (ret)
			UC_LOG(err, "%s: hvdcp boost 9v by switch ic and gpio failed(%d)\n",
			       __func__, ret);
		break;
	case 2:
		charger_dev_set_dm(chg, 0);
		charger_dev_set_dp(chg, 2);
		ret = pinctrl_select_state_lock(info, PIN_HVDCP_BOOST_5V);
		if (ret)
			UC_LOG(err, "%s: hvdcp switch 5v by switch ic and gpio failed(%d)\n",
			       __func__, ret);
		break;
	case 3:
		pinctrl_select_state_lock(info, PIN_HVDCP_BOOST_9V);
		charger_dev_set_dm(chg, 2);
		ret = charger_dev_set_dp(chg, 0);
		if (ret)
			UC_LOG(err, "%s: hvdcp switch 9v by switch ic and gpio failed(%d)\n",
			       __func__, ret);
		break;
	default:
		return 0;
	}
	if (!ret)
		msleep(100);
	return ret;
}

static int tran_usb_ctrl_hvdcp_setting_handler(struct usb_info *info, int val)
{
	int ret;

	pr_info("[USB_CONTROL] " "%s: control type = %d, val = %d\n", __func__, info->switch_control_type, val);
	switch (info->switch_control_type) {
	case UC_BY_IC_AND_GPIO:
		ret = hvdcp_by_switch_ic_and_gpio(info, val);
		break;
	case UC_BY_GPIO:
		ret = hvdcp_by_gpio(info, val);
		break;
	case UC_BY_SWITCH_IC:
		ret = hvdcp_by_switch_ic(info, val);
		break;
	default:
		return 0;
	}
	if (ret < 0)
		UC_LOG(err, "%s: hvdcp control failed(%d)!\n", __func__, ret);
	return ret;
}

/* ---- TC30 ------------------------------------------------------------------ */

static int tran_usb_ctrl_tc30_setting_handler(struct usb_info *info, int val)
{
	struct charger_device *chg = info->chg_dev;
	int ret;

	pr_info("[USB_CONTROL] " "%s: 18w control type = %d, val = %d\n", __func__, info->switch_control_type, val);

	if (info->switch_control_type == UC_BY_GPIO ||
	    info->switch_control_type == UC_BY_IC_AND_GPIO) {
		enum usb_pin pin;

		pr_info("[USB_CONTROL] " "%s: val = %d\n", "tc30_control_by_gpio_function", val);
		switch (val) {
		case 0:
		case 2:
			pin = PIN_TC30_RESET;
			break;
		case 1:
		case 3:
			pin = PIN_TC30_HANDSHAKE;
			break;
		default:
			return 0;
		}
		ret = pinctrl_select_state_lock(info, pin);
		msleep(100);
		if (!ret)
			return 0;
		UC_LOG(err, "%s: tc30 pinctrl control by gpio failed(%d)\n",
		       "tc30_control_by_gpio_function", ret);
		if (ret >= 0)
			return ret;
		UC_LOG(err, "%s: tc30 control by gpio failed(%d)!\n", __func__, ret);
		return ret;
	}

	if (info->switch_control_type != UC_BY_SWITCH_IC)
		return 0;

	pr_info("[USB_CONTROL] " "%s: val = %d\n", "tc30_control_by_switch_ic_function", val);
	switch (val) {
	case 0:
	case 2:
		if (!info->tc30_by_switch_ic_oneshot) {
			charger_dev_set_dp(chg, 0);
			ret = charger_dev_set_dm(chg, 0);
		} else {
			ret = charger_dev_set_tc30_gpio_enable(chg, false);
		}
		break;
	case 1:
	case 3:
		if (!info->tc30_by_switch_ic_oneshot) {
			charger_dev_set_dp(chg, 3);
			ret = charger_dev_set_dm(chg, 1);
		} else {
			ret = charger_dev_set_tc30_gpio_enable(chg, true);
		}
		break;
	default:
		return 0;
	}
	msleep(100);
	if (!ret)
		return 0;
	UC_LOG(err, "%s: tc30 control by switch ic failed(%d)\n",
	       "tc30_control_by_switch_ic_function", ret);
	if (ret >= 0)
		return ret;
	UC_LOG(err, "%s: tc30 control by switch ic failed(%d)!\n", __func__, ret);
	return ret;
}

/* ---- RFC ------------------------------------------------------------------- */

static bool rfc_has_usb_switch_pin(struct usb_info *info)
{
	return (info->rfc_control_type & ~1U) == 2;
}

static int rfc_handshake_by_cp_ic(struct usb_info *info)
{
	struct prop_ta_classdev *ta = prop_ta_device_get_by_name("rfc_ta");
	struct charger_device *dv = info->dvchg_dev;
	u32 vmin = 0;
	int dp, dm;

	charger_dev_set_dp_dm(dv, 3, 3, true);
	mdelay(20);
	charger_dev_set_dp_dm(dv, 1, 3, false);
	mdelay(5);
	dp = charger_dev_get_dp_dm(dv, true);
	dm = charger_dev_get_dp_dm(dv, false);

	if (dp == 0 && dm != 0) {
		charger_dev_set_dp_dm(dv, 3, 3, false);
		mdelay(20);
		dp = charger_dev_get_dp_dm(dv, true);
		dm = charger_dev_get_dp_dm(dv, false);
		if (dp == 0 || dm == 0) {
			UC_LOG(err, "%s: rfc handshake step2 failed(%d, %d)\n",
			       __func__, dp != 0, dm != 0);
			goto fail;
		}
		if (rfc_has_usb_switch_pin(info))
			pinctrl_select_state_lock(info, PIN_RFC_USB_SWITCH_ON);
		if (prop_ta_device_get_min_voltage(ta, &vmin) == 0)
			return 0;
		UC_LOG(err, "%s: rfc handshake step3 failed\n", __func__);
	} else {
		UC_LOG(err, "%s: rfc handshake step1 failed(%d, %d)\n", __func__, dp != 0, dm != 0);
	}
fail:
	if (rfc_has_usb_switch_pin(info))
		pinctrl_select_state_lock(info, PIN_RFC_USB_SWITCH_OFF);
	return -EINVAL;
}

static int rfc_handshake_by_gpio(struct usb_info *info)
{
	struct prop_ta_classdev *ta = prop_ta_device_get_by_name("rfc_ta");
	u32 vmin = 0;
	int dp, dm, ret = -EINVAL;

	if (rfc_has_usb_switch_pin(info))
		pinctrl_select_state_lock(info, PIN_RFC_USB_SWITCH_ON);
	pinctrl_select_state_lock(info, PIN_RFC_DUAL_HIGH);
	mdelay(20);
	pinctrl_select_state_lock(info, PIN_RFC_HIGH_LOW);
	mdelay(5);
	dp = gpio_get_usb_status(info, info->dp_gpio);
	dm = gpio_get_usb_status(info, info->dm_gpio);
	if (dp != 0 || dm != 1) {
		UC_LOG(err, "%s: rfc handshake step1 failed(%d, %d)\n", "rfc_handshake_by_gpio", dp, dm);
		goto fail;
	}

	pinctrl_select_state_lock(info, PIN_RFC_DUAL_HIGH);
	mdelay(20);
	dp = gpio_get_usb_status(info, info->dp_gpio);
	dm = gpio_get_usb_status(info, info->dm_gpio);
	if (dp != 1 || dm != 1) {
		UC_LOG(err, "%s: rfc handshake step2 failed(%d, %d)\n", "rfc_handshake_by_gpio", dp, dm);
		goto fail;
	}
	if (prop_ta_device_get_min_voltage(ta, &vmin) != 0) {
		UC_LOG(err, "%s: rfc handshake step3 failed\n", "rfc_handshake_by_gpio");
		goto fail;
	}
	pinctrl_select_state_lock(info, PIN_RFC_I2C_MODE);
	return 0;

fail:
	if (rfc_has_usb_switch_pin(info))
		pinctrl_select_state_lock(info, PIN_RFC_USB_SWITCH_OFF);
	UC_LOG(err, "%s: tc30 pinctrl control by gpio failed(%d)\n", "rfc_control_by_gpio_function", ret);
	UC_LOG(err, "%s: rfc control by gpio failed(%d)!\n", "tran_usb_ctrl_rfc_setting_handler", ret);
	return ret;
}

static int tran_usb_ctrl_rfc_setting_handler(struct usb_info *info, int val)
{
	int ret = 0;
	const char *fn;

	pr_info("[USB_CONTROL] " "%s: rfc control type = %d, val = %d\n", __func__, info->rfc_control_type, val);
	switch (info->rfc_control_type) {
	case UC_RFC_BY_CP_IC:
		fn = "rfc_control_by_cp_ic_function";
		pr_info("[USB_CONTROL] " "%s: val = %d\n", fn, val);
		if (val == 1)
			ret = rfc_handshake_by_cp_ic(info);
		else if (val == 0)
			ret = charger_dev_set_dp_dm(info->dvchg_dev, 0, 0, true);
		else
			return 0;
		break;
	case UC_BY_IC_AND_GPIO:
		fn = "rfc_control_by_cp_ic_and_gpio_function";
		pr_info("[USB_CONTROL] " "%s: val = %d\n", fn, val);
		if (val == 1) {
			ret = rfc_handshake_by_cp_ic(info);
		} else if (val == 0) {
			if (rfc_has_usb_switch_pin(info))
				pinctrl_select_state_lock(info, PIN_RFC_USB_SWITCH_OFF);
			ret = charger_dev_set_dp_dm(info->dvchg_dev, 0, 0, true);
		} else {
			return 0;
		}
		break;
	case UC_BY_GPIO:
		pr_info("[USB_CONTROL] " "%s: val = %d\n", "rfc_control_by_gpio_function", val);
		if (val == 1)
			return rfc_handshake_by_gpio(info);
		if (val != 0)
			return 0;
		if (rfc_has_usb_switch_pin(info))
			pinctrl_select_state_lock(info, PIN_RFC_USB_SWITCH_OFF);
		ret = pinctrl_select_state_lock(info, PIN_RFC_RESET);
		if (!ret)
			return 0;
		UC_LOG(err, "%s: tc30 pinctrl control by gpio failed(%d)\n",
		       "rfc_control_by_gpio_function", ret);
		if (ret >= 0)
			return ret;
		UC_LOG(err, "%s: rfc control by gpio failed(%d)!\n", __func__, ret);
		return ret;
	default:
		return 0;
	}

	if (!ret)
		return 0;
	UC_LOG(err, "%s: rfc control by cp ic and gpio failed(%d)\n", fn, ret);
	UC_LOG(err, "%s: rfc control by cp ic failed(%d)!\n", __func__, ret);
	return ret;
}

/* ---- TA off ------------------------------------------------------------------- */

static int tran_usb_ctrl_ta_off_setting_handler(struct usb_info *info, int val)
{
	int ret;

	pr_info("[USB_CONTROL] " "%s: ta control type = %d, val = %d\n", __func__, info->ta_control_type, val);
	if (info->ta_control_type != UC_TA_BY_GPIO) {
		pr_info("[USB_CONTROL] " "%s: ta_control not support!\n", __func__);
		return 0;
	}

	pr_info("[USB_CONTROL] " "%s: val = %d\n", "ta_control_by_gpio_function", val);
	ret = pinctrl_select_state_lock(info, val ? PIN_TA_OFF : PIN_TA_RESET);
	if (!ret)
		return 0;
	UC_LOG(err, "%s: ta pinctrl control by gpio failed(%d)\n", "ta_control_by_gpio_function", ret);
	if (ret >= 0)
		return ret;
	UC_LOG(err, "%s: ta control failed!\n", __func__);
	return ret;
}

static int tran_usb_ctrl_none_setting_handler(struct usb_info *info, int val)
{
	UC_LOG(err, "%s: abnormal logic, need check code\n", __func__);
	return 0;
}

static int (* const usb_ctrl_handler[USB_CTRL_MAX])(struct usb_info *, int) = {
	[USB_CTRL_NONE]		= tran_usb_ctrl_none_setting_handler,
	[USB_CTRL_HVDCP]	= tran_usb_ctrl_hvdcp_setting_handler,
	[USB_CTRL_TC30]		= tran_usb_ctrl_tc30_setting_handler,
	[USB_CTRL_RFC]		= tran_usb_ctrl_rfc_setting_handler,
	[USB_CTRL_TA_OFF]	= tran_usb_ctrl_ta_off_setting_handler,
};

/*
 * ---- QC 3.0 continuous mode ---------------------------------------------------
 * Timing from a QC3.0 Class A source datasheet (Diodes AP43331N, "QC3.0 DECODER SECTION", and the
 * onsemi NCP4371 description of the same protocol):
 *   - continuous mode is entered by D+ = 0.6V and D- = 3.3V; the source filters a mode change for
 *     tGLITCH_V_CHANGE = 20..60 ms and ignores pulses before TV_NEW_REQUEST_CONT after that
 *   - increment: D+ pulsed from 0.6V up to 3.3V for tACTIVE = 0.2..15 ms, then back to 0.6V for
 *     tINACTIVE >= 200 us (source glitch filter tGLITCH_CONT_CHANGE = 100..200 us)
 *   - decrement: D- pulsed from 3.3V down to 0.6V for tACTIVE, then back to 3.3V
 *   - each pulse moves VBUS by 200 mV (Class A: 3.6V..12V)
 * The SC8950A DP/DM DAC (datasheet REG01) provides the 0.6V and 3.3V levels; the pulse width below
 * (about 1 ms plus one I2C write) sits in the middle of the 0.2..15 ms window.
 */
#define QC3_MODE_SETTLE_MS	100
#define QC3_PULSE_US		1000
#define QC3_MAX_PULSES		20

static int qc3_enter_continuous(struct usb_info *info)
{
	struct charger_device *chg = info->chg_dev;
	int ret;

	ret = charger_dev_set_dp(chg, 2);	/* 0.6V */
	if (!ret)
		ret = charger_dev_set_dm(chg, 3);	/* 3.3V */
	if (ret) {
		UC_LOG(err, "%s: qc3 enter continuous mode failed(%d)\n", __func__, ret);
		return ret;
	}
	msleep(QC3_MODE_SETTLE_MS);
	return 0;
}

static int qc3_step(struct usb_info *info, int steps)
{
	struct charger_device *chg = info->chg_dev;
	bool inc = steps > 0;
	int n = abs(steps), i, ret = 0;

	if (n > QC3_MAX_PULSES)
		n = QC3_MAX_PULSES;
	for (i = 0; i < n && !ret; i++) {
		if (inc) {
			ret = charger_dev_set_dp(chg, 3);	/* 3.3V: active */
			udelay(QC3_PULSE_US);
			if (charger_dev_set_dp(chg, 2))		/* 0.6V: inactive */
				ret = -EIO;
		} else {
			ret = charger_dev_set_dm(chg, 2);	/* 0.6V: active */
			udelay(QC3_PULSE_US);
			if (charger_dev_set_dm(chg, 3))		/* 3.3V: inactive */
				ret = -EIO;
		}
		udelay(QC3_PULSE_US);
	}
	return ret;
}

/* val == 0: enter continuous mode; val > 0 / < 0: that many +200mV / -200mV pulses */
static int tran_usb_ctrl_qc3(struct usb_info *info, int val)
{
	int ret;

	if (info->switch_control_type != UC_BY_SWITCH_IC)
		return -EOPNOTSUPP;
	mutex_lock(&info->usb_lock);
	pr_info("[USB_CONTROL] " "%s: val = %d\n", __func__, val);
	ret = val ? qc3_step(info, val) : qc3_enter_continuous(info);
	/* the HVDCP/TC30 handlers must run again whatever they were asked last */
	info->cur_ctrl = USB_CTRL_HVDCP;
	info->cur_val = -1;
	mutex_unlock(&info->usb_lock);
	return ret;
}

/* only one owner may hold the lines; TA off pre-empts everybody */
static int tran_usb_ctrl(struct usb_info *info, int type, int val)
{
	int ret = 0, cur;

	mutex_lock(&info->usb_lock);
	cur = info->cur_ctrl;

	if (type == USB_CTRL_TA_OFF && cur != USB_CTRL_NONE && cur != USB_CTRL_TA_OFF) {
		pr_info("[USB_CONTROL] " "%s: trigger TA OFF, close other usb control[%s]\n", __func__,
		       usb_ctrl_name[cur]);
		ret = usb_ctrl_handler[cur](info, 0);
		cur = info->cur_ctrl;
	}

	if (val != 0 && cur == USB_CTRL_NONE) {
		pr_info("[USB_CONTROL] " "%s: set usb ctrl[%s]:%d\n", __func__, usb_ctrl_name[type], val);
		info->cur_ctrl = type;
		info->cur_val = val;
		goto call;
	}

	if (val == 0 && cur == type) {
		pr_info("[USB_CONTROL] " "%s: reset usb ctrl[%s]:%d\n", __func__, usb_ctrl_name[type], 0);
		info->cur_ctrl = USB_CTRL_NONE;
		info->cur_val = 0;
		goto call;
	}

	if (cur != type || info->cur_val == val) {
		pr_info("[USB_CONTROL] " "%s: ignore usb ctrl[%s]:%d\n", __func__, usb_ctrl_name[type], val);
		goto out;
	}
	pr_info("[USB_CONTROL] " "%s: update usb ctrl[%s]:%d\n", __func__, usb_ctrl_name[type], val);
	info->cur_val = val;
call:
	ret = usb_ctrl_handler[type](info, val);
out:
	mutex_unlock(&info->usb_lock);
	return ret;
}

static int usb_control_set_property(struct tran_device *dev, enum tran_common_prop prop,
				    const union com_propval *val)
{
	struct usb_info *info = tran_get_data(dev);
	int type;

	pr_info("[USB_CONTROL] " "%s: prop=%d, val=%d\n", __func__, (int)prop, val->intval);
	switch ((int)prop) {
	case UC_PROP_ABORT_SET:
		info->abort = true;
		return 0;
	case UC_PROP_ABORT_CLR:
		info->abort = false;
		return 0;
	case UC_PROP_HVDCP:
		type = USB_CTRL_HVDCP;
		break;
	case UC_PROP_TC30:
		type = USB_CTRL_TC30;
		break;
	case UC_PROP_RFC:
		type = USB_CTRL_RFC;
		break;
	case UC_PROP_TA_OFF:
		type = USB_CTRL_TA_OFF;
		break;
	case UC_PROP_QC3:
		return tran_usb_ctrl_qc3(info, val->intval);
	case UC_PROP_NOP:
		return 0;
	default:
		return -EINVAL;
	}
	return tran_usb_ctrl(info, type, val->intval);
}

static int usb_control_get_property(struct tran_device *dev, enum tran_common_prop prop,
				    union com_propval *val)
{
	return -EINVAL;
}

static const struct tran_ops usb_control_ops = {
	.set_prop = usb_control_set_property,
	.get_prop = usb_control_get_property,
};

static ssize_t pinctrl_debug_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	strcpy(buf, "NOT SUPPORT\n");
	return 12;
}

static ssize_t pinctrl_debug_store(struct device *dev, struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct usb_info *info = dev_get_drvdata(dev);
	int idx = 0, ret;

	if (sscanf(buf, "%d", &idx) < 1)
		idx = 0;
	pr_info("[USB_CONTROL] " "%s: index = %d\n", __func__, idx);
	if (idx < 0 || idx > PIN_RFC_USB_SWITCH_OFF)
		return count;

	ret = pinctrl_select_state_lock(info, idx);
	if (ret)
		UC_LOG(err, "%s: pinctrl_debug failed(%d)\n", __func__, ret);
	return count;
}
static DEVICE_ATTR(pinctrl_debug, 0664, pinctrl_debug_show, pinctrl_debug_store);

static int usb_control_parse_dt(struct usb_info *info)
{
	struct device_node *np = info->dev->of_node;
	int ret;

	info->dp_gpio = of_get_named_gpio(np, "dp_gpio", 0);
	if (info->dp_gpio < 0) {
		info->dp_gpio = -1;
		UC_LOG(err, "%s: dp_gpio = %d get fail\n", __func__, -1);
	}
	info->dm_gpio = of_get_named_gpio(np, "dm_gpio", 0);
	if (info->dm_gpio < 0) {
		info->dm_gpio = -1;
		UC_LOG(err, "%s: dm_gpio = %d get fail\n", __func__, -1);
	}

	ret = of_property_read_u32(np, "switch_control_type", &info->switch_control_type);
	if (ret < 0) {
		UC_LOG(err, "%s: get switch_control_type fail(%d)\n", __func__, info->switch_control_type);
		return -EINVAL;
	}
	ret = of_property_read_u32(np, "rfc_control_type", &info->rfc_control_type);
	if (ret < 0) {
		UC_LOG(err, "%s: get rfc_control_type fail(%d)\n", __func__, info->rfc_control_type);
		return -EINVAL;
	}
	ret = of_property_read_u32(np, "ta_control_type", &info->ta_control_type);
	if (ret < 0) {
		UC_LOG(err, "%s: get ta_control_type fail(%d)\n", __func__, info->ta_control_type);
		return -EINVAL;
	}
	info->tc30_by_switch_ic_oneshot = of_property_read_bool(np, "tc30_by_switch_ic_oneshot");
	return 0;
}

static int usb_control_pinctrl_init(struct usb_info *info)
{
	int i;

	info->pinctrl = devm_pinctrl_get(info->dev);
	if (IS_ERR_OR_NULL(info->pinctrl)) {
		UC_LOG(err, "%s: Cannot find dev pinctrl!\n", __func__);
		return -ENODEV;
	}
	for (i = 0; i < PIN_MAX; i++) {
		info->pin[i] = pinctrl_lookup_state(info->pinctrl, usb_pin_name[i]);
		if (IS_ERR_OR_NULL(info->pin[i]))
			UC_LOG(err, "%s: Cannot find %s pinctrl\n", __func__, usb_pin_name[i]);
	}
	return 0;
}

static int usb_control_probe(struct platform_device *pdev)
{
	struct usb_info *info;
	int ret;

	pr_info("[USB_CONTROL] " "%s: enter\n", __func__);
	info = devm_kzalloc(&pdev->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;
	info->dev = &pdev->dev;
	platform_set_drvdata(pdev, info);
	mutex_init(&info->usb_lock);
	mutex_init(&info->pinctrl_lock);
	mutex_init(&info->gpio_lock);

	info->chg_dev = get_charger_by_name("primary_chg");
	if (!info->chg_dev) {
		UC_LOG(err, "%s: Error : can't find primary charger\n", __func__);
		return -ENODEV;
	}
	info->dvchg_dev = get_charger_by_name("primary_dvchg");
	if (!info->dvchg_dev)
		UC_LOG(err, "%s: can't find divide charger\n", __func__);

	ret = usb_control_parse_dt(info);
	if (ret) {
		UC_LOG(err, "%s: usb control parse dts failed, ret = %d", __func__, ret);
		return ret;
	}
	ret = usb_control_pinctrl_init(info);
	if (ret) {
		UC_LOG(err, "%s: usb control parse pinctrl failed, ret = %d", __func__, ret);
		return ret;
	}

	info->props.alias_name = "usb_control";
	info->tran_dev = tran_device_register("usb_control", info->dev, info,
					      &usb_control_ops, &info->props);
	if (IS_ERR_OR_NULL(info->tran_dev)) {
		pr_info("[USB_CONTROL] " "%s: usb control device failed\n", __func__);
		return -ENODEV;
	}

	ret = device_create_file(&pdev->dev, &dev_attr_pinctrl_debug);
	if (ret < 0)
		UC_LOG(err, "%s: create file fail(%d)\n", __func__, ret);
	pr_info("[USB_CONTROL] " "%s: successfully\n", __func__);
	return 0;
}

static void usb_control_remove(struct platform_device *pdev)
{
}

static void usb_control_shutdown(struct platform_device *pdev)
{
}

static const struct of_device_id usb_control_of_match[] = {
	{ .compatible = "transsion, usb_control" },
	{ }
};
MODULE_DEVICE_TABLE(of, usb_control_of_match);

static struct platform_driver usb_control_platdrv = {
	.probe = usb_control_probe,
	.remove = usb_control_remove,
	.shutdown = usb_control_shutdown,
	.driver = {
		.name = "usb_control",
		.of_match_table = usb_control_of_match,
	},
};
module_platform_driver(usb_control_platdrv);

MODULE_AUTHOR("Schack");
MODULE_DESCRIPTION("Transsion USB signal Control For charger");
MODULE_VERSION("1.0.0_G");
MODULE_LICENSE("GPL");
