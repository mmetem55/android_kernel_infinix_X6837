// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion USB switch: detects "RFC" (proprietary fast charge) DCP adapters
 * by toggling the usb_control switch and publishes the result through the
 * "usb_switch" power supply.
 *
 * Reconstructed from usb_switch_evo.ko.
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>

#include "adapter_class.h"
#include "charger_class.h"
#include "mtk_charger.h"
#include "mtk_charger_algorithm_class.h"
#include "tran_common_class.h"
#include "tran_mtk_charger.h"
#include "tran_usb_switch.h"
#include "tran_auto_test.h"

#define SW_LOG(fmt, ...)	pr_err("DV2_SWITCH:" fmt, ##__VA_ARGS__)

#define TRAN_USB_CONTROL_SWITCH_PROP	0xf	/* prop of the "usb_control" tran_device */
#define TRAN_AUTO_TEST_RFC_PROP		0x2f

static void switch_get_bootmode(struct tran_usb_switch *sw)
{
	struct device_node *np = sw->dev->of_node;
	struct device_node *boot;
	const u32 *tag;

	if (!np) {
		SW_LOG("%s: no device node\n", __func__);
		return;
	}
	boot = of_parse_phandle(np, "boot_mode", 0);
	if (!boot)
		SW_LOG("%s: failed to get bootmode phandle\n", __func__);

	tag = of_get_property(boot, "atag,boot", NULL);
	if (!tag) {
		SW_LOG("%s: failed to get atag,boot\n", __func__);
		sw->bootmode = 8;
		sw->boottype = 2;
		return;
	}
	sw->bootmode = tag[2];
	sw->boottype = tag[3];
	SW_LOG("%s: sz:0x%x tag:0x%x mode:0x%x type:0x%x\n", __func__, tag[0],
	       tag[1], tag[2], tag[3]);
}

static int switch_get_charger_type(struct tran_usb_switch *sw)
{
	union power_supply_propval online = {}, type = {}, usb_type = {};

	if (IS_ERR_OR_NULL(sw->chg_psy)) {
		SW_LOG("%s retry to get chg_psy\n", __func__);
		sw->chg_psy = devm_power_supply_get_by_phandle(sw->dev, "charger");
	}
	if (IS_ERR_OR_NULL(sw->chg_psy)) {
		SW_LOG("%s Couldn't get chg_psy\n", __func__);
	} else {
		power_supply_get_property(sw->chg_psy, POWER_SUPPLY_PROP_ONLINE, &online);
		power_supply_get_property(sw->chg_psy, POWER_SUPPLY_PROP_TYPE, &type);
		power_supply_get_property(sw->chg_psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
		if (!online.intval ||
		    (type.intval == POWER_SUPPLY_TYPE_USB && !usb_type.intval))
			type.intval = POWER_SUPPLY_TYPE_UNKNOWN;
	}
	SW_LOG("%s online:%d type:%d usb_type:%d\n", __func__, online.intval,
	       type.intval, usb_type.intval);
	return type.intval;
}

static int switch_get_usb_type(struct tran_usb_switch *sw)
{
	union power_supply_propval online = {}, usb_type = {};

	if (IS_ERR_OR_NULL(sw->chg_psy)) {
		SW_LOG("%s retry to get chg_psy\n", __func__);
		sw->chg_psy = devm_power_supply_get_by_phandle(sw->dev, "charger");
	}
	if (IS_ERR_OR_NULL(sw->chg_psy)) {
		SW_LOG("%s Couldn't get chg_psy\n", __func__);
	} else {
		power_supply_get_property(sw->chg_psy, POWER_SUPPLY_PROP_ONLINE, &online);
		power_supply_get_property(sw->chg_psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
	}
	SW_LOG("%s online:%d usb_type:%d\n", __func__, online.intval, usb_type.intval);
	return usb_type.intval;
}

/* drive the usb_control switch; returns the tran_dev_set_prop result */
static int usb_control_switch(int en)
{
	struct tran_device *ctl = tran_get_by_name("usb_control");
	union com_propval val = { .intval = en };

	if (IS_ERR_OR_NULL(ctl))
		SW_LOG("get usb control failed");
	return tran_dev_set_prop(ctl, (enum tran_common_prop)TRAN_USB_CONTROL_SWITCH_PROP,
				 &val);
}

static void tran_usb_switch_ctl_check(struct tran_usb_switch *sw, int chr_type,
				      int usb_type, int en)
{
	struct adapter_device *pd = get_adapter_by_name("pd_adapter");
	struct mtk_charger *info;
	bool is_rfc;
	int pd_type, retry;

	pd_type = pd ? adapter_dev_get_property(pd, PD_TYPE) : 0;
	if (pd && en && pd_type >= 2 && pd_type <= 4) {
		SW_LOG("%s: pd on, exit rfc detect\n", __func__);
		return;
	}

	/* only normal / kpoc style boots (0, 4, 8, 9) run the detection */
	if (sw->bootmode >= 10 || !(BIT(sw->bootmode) & 0x311))
		return;

	SW_LOG("%s:chr_type=%d usbtype=%d en=%d rfc_dcp_ta=%d\n", __func__, chr_type,
	       usb_type, en, sw->rfc_dcp_ta);

	if (chr_type == POWER_SUPPLY_TYPE_USB_DCP && usb_type == 2) {
		SW_LOG("usb_switch_ctl=%d \n", en != 0);
		if (!en) {
			usb_control_switch(0);
			sw->rfc_dcp_ta = false;
			return;
		}

		is_rfc = usb_control_switch(1) == 0;
		if (!is_rfc && sw->chg_in) {
			/* one retry: cycle the switch, then ask again */
			usb_control_switch(0);
			msleep(20);
			is_rfc = usb_control_switch(1) == 0;
			retry = 1;
			SW_LOG("retry_times = %d, is_rfc_adapter = %d\n", retry, is_rfc);
			while (!is_rfc && sw->chg_in && retry < 2) {
				usb_control_switch(0);
				msleep(20);
				is_rfc = usb_control_switch(1) == 0;
				retry++;
				SW_LOG("retry_times = %d, is_rfc_adapter = %d\n", retry,
				       is_rfc);
			}
		}

		if (is_rfc) {
			sw->rfc_dcp_ta = true;
			SW_LOG("rfc_dcp_detect=%d\n", sw->rfc_dcp_ta);
		} else {
			usb_control_switch(0);
			sw->rfc_dcp_ta = false;
		}

		info = get_mtk_charger();
		if (!info)
			SW_LOG("mtk charger not ready, please check!!!");
		else
			_wake_up_charger(info);

		if (sw->rfc_dcp_ta)
			return;
	}

	SW_LOG("usb_switch_ctl=%d \n", 0);
	usb_control_switch(0);
	sw->rfc_dcp_ta = false;
}

static void rfc_detected_work(struct work_struct *work)
{
	struct tran_usb_switch *sw = container_of(work, struct tran_usb_switch, rfc_work);
	union power_supply_propval online = {};
	struct chg_alg_device *pe5;
	int chr_type, usb_type, ret;

	chr_type = switch_get_charger_type(sw);
	usb_type = switch_get_usb_type(sw);
	pe5 = get_chg_alg_by_name("pe5");
	if (IS_ERR_OR_NULL(pe5)) {
		SW_LOG("%s:get alg fail, waiting alg start...\n", __func__);
		goto out;
	}

	SW_LOG("%s in:chrtype=%d usbtype=%d,chg_in=%d rfc_dcp_ta=%d\n", __func__,
	       chr_type, usb_type, sw->chg_in, sw->rfc_dcp_ta);

	if (chr_type == POWER_SUPPLY_TYPE_USB_DCP && usb_type == 2) {
		sw->pc_usb = false;
		if (!sw->chg_in) {
			sw->chg_in = true;
			if (sw->unknown_ta)
				goto reset_status;
		} else {
			if (!sw->unknown_ta)
				goto out;
			sw->chg_in = true;
reset_status:
			SW_LOG("%s: is unknow TA inster reset status\n", __func__);
			sw->rfc_detected = false;
			sw->unknown_ta = false;
			chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_CHG_IN, 0);
			chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_RFC_TA, 0);
		}
		tran_usb_switch_ctl_check(sw, POWER_SUPPLY_TYPE_USB_DCP, 2, 1);
		if (sw->rfc_dcp_ta) {
			tran_auto_test_set_property(TRAN_AUTO_TEST_RFC_PROP, 0);
			online.intval = sw->rfc_dcp_ta;
			ret = power_supply_set_property(sw->chg_psy,
							POWER_SUPPLY_PROP_ONLINE, &online);
			if (ret < 0)
				SW_LOG("%s: psy online fail(%d)\n", "rfc_detected_work", ret);
			else
				SW_LOG("%s: rfc_dcp_ta = %d\n", "rfc_detected_work", online.intval);
		}
		sw->rfc_detected = true;
		chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_CHG_IN, 1);
		chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_RFC_TA,
				 sw->rfc_dcp_ta ? 1 : 0);
		goto out;
	}

	if (usb_type != 0 || chr_type != 0) {
		sw->pc_usb = (chr_type == POWER_SUPPLY_TYPE_USB &&
			      (usb_type == 1 || usb_type == 3));
		sw->chg_in = true;
		sw->rfc_detected = true;
		chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_CHG_IN, 1);
		chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_RFC_TA, 0);
		if (chr_type == POWER_SUPPLY_TYPE_USB && usb_type == 2)
			sw->unknown_ta = true;
		SW_LOG("%s: other adapter, no work chg_in =%d\n", __func__, sw->chg_in);
		goto out;
	}

	/* cable gone */
	if (!sw->chg_in)
		goto out;
	sw->chg_in = false;
	sw->pc_usb = false;
	sw->unknown_ta = false;
	tran_usb_switch_ctl_check(sw, 0, 0, 0);
	if (!sw->rfc_dcp_ta) {
		online.intval = 0;
		ret = power_supply_set_property(sw->chg_psy, POWER_SUPPLY_PROP_ONLINE,
						&online);
		if (ret < 0)
			SW_LOG("%s: psy online fail(%d)\n", "rfc_detected_work", ret);
		else
			SW_LOG("%s: rfc_dcp_ta = %d\n", "rfc_detected_work", online.intval);
	}
	sw->rfc_detected = false;
	chg_alg_plugout_reset(pe5);
	chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_CHG_IN, 0);
	chg_alg_set_prop(pe5, (enum chg_alg_props)TRAN_ALG_PROP_RFC_TA, 0);
out:
	SW_LOG("%s out:chrtype=%d chg_in=%d rfc_dcp_ta=%d\n", __func__, chr_type,
	       sw->chg_in, sw->rfc_dcp_ta);
	if (sw->psy)
		power_supply_changed(sw->psy);
}

static int usb_switch_psy_notifier_cb(struct notifier_block *nb,
				      unsigned long event, void *data)
{
	struct tran_usb_switch *sw = container_of(nb, struct tran_usb_switch, psy_nb);
	struct power_supply *chg_psy;

	if (event != PSY_EVENT_PROP_CHANGED) {
		SW_LOG("%s no CHANGED\n", __func__);
		return NOTIFY_OK;
	}

	chg_psy = sw->chg_psy;
	if (IS_ERR_OR_NULL(chg_psy)) {
		SW_LOG("%s retry to get chg_psy\n", __func__);
		chg_psy = power_supply_get_by_name("charger");
		if (IS_ERR_OR_NULL(chg_psy))
			return NOTIFY_OK;
		sw->chg_psy = chg_psy;
	}
	if (chg_psy == data) {
		SW_LOG("%s: schedule_rfc_det_work\n", __func__);
		queue_work(system_wq, &sw->rfc_work);
	}
	return NOTIFY_OK;
}

static int usb_switch_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct tran_usb_switch *sw = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	/*
	 * The psy is of type Mains, so Android's health HAL reports "AC powered"
	 * whenever online is 1. The stock default of rfc_online=1 therefore made the
	 * phone look permanently charging; only claim online while a cable is in.
	 */
	val->intval = sw->rfc_online && sw->chg_in && !sw->pc_usb;
	SW_LOG("%s: rfc_online=%d chg_in=%d\n", __func__, sw->rfc_online, sw->chg_in);
	return 0;
}

static int usb_switch_set_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   const union power_supply_propval *val)
{
	struct tran_usb_switch *sw = power_supply_get_drvdata(psy);

	SW_LOG("%s\n", __func__);
	if (!sw) {
		SW_LOG("%s: no switch_dev data\n", __func__);
		return -EINVAL;
	}
	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	sw->rfc_online = val->intval;
	SW_LOG("%s: rfc_online=%d\n", __func__, sw->rfc_online);
	return 0;
}

static enum power_supply_property usb_switch_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static void usb_switch_unreg_nb(void *data)
{
	struct tran_usb_switch *sw = data;

	power_supply_unreg_notifier(&sw->psy_nb);
	cancel_work_sync(&sw->rfc_work);
}

static int tran_usb_switch_probe(struct platform_device *pdev)
{
	struct tran_usb_switch *sw;

	SW_LOG("tran_usb_switch_probe\n");
	sw = devm_kzalloc(&pdev->dev, sizeof(*sw), GFP_KERNEL);
	if (!sw)
		return -ENOMEM;

	sw->dev = &pdev->dev;
	switch_get_bootmode(sw);
	mutex_init(&sw->pinctl_lock);

	sw->psy_cfg.drv_data = sw;
	sw->psy_cfg.of_node = sw->dev->of_node;
	sw->psy_desc.name = "usb_switch";
	sw->psy_desc.type = POWER_SUPPLY_TYPE_MAINS;
	sw->psy_desc.properties = usb_switch_properties;
	sw->psy_desc.num_properties = ARRAY_SIZE(usb_switch_properties);
	sw->psy_desc.get_property = usb_switch_get_property;
	sw->psy_desc.set_property = usb_switch_set_property;

	sw->psy = devm_power_supply_register(sw->dev, &sw->psy_desc, &sw->psy_cfg);
	if (!IS_ERR(sw->psy)) {
		sw->psy_nb.notifier_call = usb_switch_psy_notifier_cb;
		INIT_WORK(&sw->rfc_work, rfc_detected_work);
		power_supply_reg_notifier(&sw->psy_nb);
		devm_add_action_or_reset(sw->dev, usb_switch_unreg_nb, sw);
		SW_LOG("%s: successfully\n", "usb_switch_psy_register");
	} else {
		SW_LOG("failed to register usb_switch\n");
		SW_LOG("usb_switch_psy_register fail\n");
		return -EIO;
	}

	sw->chg_psy = power_supply_get_by_name("charger");
	if (IS_ERR_OR_NULL(sw->chg_psy))
		SW_LOG("%s get power supply fail\n", "usb_switch_get_chg_psy");

	sw->rfc_detected = false;
	sw->rfc_online = 1;
	SW_LOG("tran_usb_switch_probe done\n");
	return 0;
}

static const struct of_device_id tran_usb_switch_of_match[] = {
	{ .compatible = "tran,usb_switch" },
	{ }
};
MODULE_DEVICE_TABLE(of, tran_usb_switch_of_match);

static struct platform_driver tran_usb_switch_driver = {
	.probe = tran_usb_switch_probe,
	.driver = {
		.name = "tran_usb_switch",
		.of_match_table = tran_usb_switch_of_match,
	},
};

static int __init tran_usb_switch_driver_init(void)
{
	int ret = platform_driver_register(&tran_usb_switch_driver);

	if (ret)
		SW_LOG("%s failed to driver register\n", __func__);
	else
		SW_LOG("[tran_usb_switch_driver_init] done\n");
	return ret;
}

static void __exit tran_usb_switch_driver_exit(void)
{
	platform_driver_unregister(&tran_usb_switch_driver);
}

module_init(tran_usb_switch_driver_init);
module_exit(tran_usb_switch_driver_exit);

MODULE_DESCRIPTION("Transsion USB switch / RFC adapter detection");
MODULE_LICENSE("GPL");
