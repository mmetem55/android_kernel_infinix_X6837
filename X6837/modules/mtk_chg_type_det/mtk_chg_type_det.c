// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/reboot.h>
#include <linux/suspend.h>
#include <linux/mutex.h>
#include <linux/delay.h>
#include <linux/of_platform.h>
#include <linux/iio/consumer.h>
#include <linux/workqueue.h>
#include <tcpm.h>
#include "tran_common_class.h"

#define MTK_CTD_DRV_VERSION	"1.0.0_MTK"

struct mtk_ctd_info {
	struct device *dev;
	/* device tree */
	u32 bc12_sel;
	struct power_supply *bc12_psy;
	/* typec notify */
	struct tcpc_device *tcpc_dev;
	struct notifier_block pd_nb;
	/* chg det */
	wait_queue_head_t attach_wq;
	atomic_t chrdet_start;
	struct task_struct *attach_task;
	struct mutex attach_lock;
	int typec_attach;
	bool tcpc_kpoc;
	/* suspend notify */
	struct notifier_block pm_nb;
	bool is_suspend;
	bool pd_rdy;
	/* Transsion: vbus psy "mtk_charger_type" and rechg detection */
	struct iio_channel *chan_vbus;
	struct power_supply_desc psy_desc;
	struct power_supply_config psy_cfg;
	struct power_supply *psy;
	struct power_supply *chg_psy;
	struct notifier_block psy_nb;
	struct work_struct rechg_work;
	int det_cnt;
	u32 bootmode;
	u32 boottype;
	struct tran_device *water_dev;
	struct tran_device *adapter_ctl_dev;
	struct tran_device *usb_ctl_dev;
	struct tran_device *charge_transfer_dev;
	struct tran_device *ambient_dev;
	struct tran_device *pid_dev;
	struct tran_device *temp_forecast_dev;
};

/* tran_device property ids used on plug events */
#define CTD_TRAN_PROP_PLUG_IN	3
#define CTD_TRAN_PROP_PLUG_OUT	4
#define CTD_TRAN_PROP_IGNORE	2
#define CTD_TRAN_PROP_WATER	0

enum {
	MTK_CTD_BY_SUBPMIC,
	MTK_CTD_BY_MAINPMIC,
	MTK_CTD_BY_EXTCHG,
};

#define FAST_CHG_WATT 7500000 /* mW */
/* map with charger.c */
enum attach_type {
	ATTACH_TYPE_NONE,
	ATTACH_TYPE_PWR_RDY,
	ATTACH_TYPE_TYPEC,
	ATTACH_TYPE_PD,
	ATTACH_TYPE_PD_SDP,
	ATTACH_TYPE_PD_DCP,
	ATTACH_TYPE_PD_NONSTD,
};

static int mtk_ext_get_charger_type(struct mtk_ctd_info *mci, int attach)
{
	union power_supply_propval prop;
	static struct power_supply *bc12_psy;

	if (mci->bc12_sel == MTK_CTD_BY_MAINPMIC)
		bc12_psy = power_supply_get_by_name("mtk_charger_type");
	else if (mci->bc12_sel == MTK_CTD_BY_EXTCHG)
		bc12_psy = power_supply_get_by_name("ext_charger_type");
	if (IS_ERR_OR_NULL(bc12_psy)) {
		pr_notice("%s Couldn't get bc12_psy\n", __func__);
		return -ENODEV;
	}

	prop.intval = attach;
	return power_supply_set_property(bc12_psy,
					 POWER_SUPPLY_PROP_ONLINE, &prop);
}

static void ctd_get_tran_devs(struct mtk_ctd_info *mci)
{
	if (!mci->water_dev)
		mci->water_dev = tran_get_by_name("water_detect");
	if (!mci->adapter_ctl_dev)
		mci->adapter_ctl_dev = tran_get_by_name("adapter_control");
	if (!mci->usb_ctl_dev)
		mci->usb_ctl_dev = tran_get_by_name("usb_control");
	if (!mci->charge_transfer_dev)
		mci->charge_transfer_dev = tran_get_by_name("charge_transfer");
	if (!mci->ambient_dev)
		mci->ambient_dev = tran_get_by_name("ambient_detect");
	if (!mci->pid_dev)
		mci->pid_dev = tran_get_by_name("pid_chg_algo");
	if (!mci->temp_forecast_dev)
		mci->temp_forecast_dev = tran_get_by_name("temp_forecast");
}

static void ctd_tran_notify(struct mtk_ctd_info *mci, int prop)
{
	union com_propval one = { .intval = 1 };

	if (!mci->tcpc_kpoc) {
		if (prop == CTD_TRAN_PROP_PLUG_OUT) {
			tran_dev_set_prop(mci->water_dev, prop, &one);
			tran_dev_set_prop(mci->adapter_ctl_dev, prop, &one);
		} else {
			tran_dev_set_prop(mci->adapter_ctl_dev, prop, &one);
			tran_dev_set_prop(mci->charge_transfer_dev, prop, &one);
		}
	}
	if (prop == CTD_TRAN_PROP_PLUG_OUT)
		tran_dev_set_prop(mci->charge_transfer_dev, prop, &one);
	tran_dev_set_prop(mci->usb_ctl_dev, prop, &one);
	tran_dev_set_prop(mci->ambient_dev, prop, &one);
	tran_dev_set_prop(mci->pid_dev, prop, &one);
	tran_dev_set_prop(mci->temp_forecast_dev, prop, &one);
}

static int typec_attach_thread(void *data)
{
	struct mtk_ctd_info *mci = data;
	int ret = 0, attach;
	union power_supply_propval val;

	pr_info("%s: ++\n", __func__);
	while (!kthread_should_stop()) {
		if (mci == NULL) {
			pr_notice("%s: mci is null\n", __func__);
			return -ENODEV;
		}
		ret = wait_event_interruptible(mci->attach_wq,
			   atomic_read(&mci->chrdet_start) > 0 ||
							 kthread_should_stop());
		if (ret == -ERESTARTSYS) {
			pr_notice("%s: error when wait_event_interruptible\n",
				__func__);
			break;
		}
		if (ret < 0) {
			pr_notice("%s: wait event been interrupted(%d)\n",
				  __func__, ret);
			continue;
		}
		if (kthread_should_stop())
			break;
		mutex_lock(&mci->attach_lock);
		attach = mci->typec_attach;
		atomic_set(&mci->chrdet_start, 0);
		mutex_unlock(&mci->attach_lock);
		pr_notice("%s bc12_sel:%d, attach:%d\n",
			  __func__, mci->bc12_sel, attach);

		if (attach != ATTACH_TYPE_NONE && attach != ATTACH_TYPE_TYPEC) {
			if (attach >= ATTACH_TYPE_PD_SDP && mci->bc12_sel == MTK_CTD_BY_SUBPMIC) {
				val.intval = attach;
				ret = power_supply_set_property(mci->bc12_psy,
						POWER_SUPPLY_PROP_ONLINE, &val);
				dev_info(mci->dev, "%s: pd_sdp set online(%d)\n", __func__, ret);
			}
			pr_info("ignore other attach:%d\n", attach);
			continue;
		}

		ctd_get_tran_devs(mci);
		if (attach == ATTACH_TYPE_NONE) {
			ctd_tran_notify(mci, CTD_TRAN_PROP_PLUG_OUT);
		} else {
			union com_propval wd = {};

			ctd_tran_notify(mci, CTD_TRAN_PROP_PLUG_IN);
			if (!mci->tcpc_kpoc) {
				tran_dev_get_prop(mci->water_dev, CTD_TRAN_PROP_WATER, &wd);
				if (wd.intval) {
					wd.intval = 1;
					tran_dev_set_prop(mci->water_dev,
							  CTD_TRAN_PROP_IGNORE, &wd);
					pr_info("ignore plug in\n");
					continue;
				}
				wd.intval = 0;
				tran_dev_set_prop(mci->water_dev, CTD_TRAN_PROP_IGNORE, &wd);
			}
		}

		if (mci->bc12_sel != MTK_CTD_BY_SUBPMIC)
			ret = mtk_ext_get_charger_type(mci, attach);
		else {
			val.intval = attach;
			ret = power_supply_set_property(mci->bc12_psy,
						POWER_SUPPLY_PROP_ONLINE, &val);
		}
		if (ret < 0)
			dev_info(mci->dev,
				 "%s: fail to set online(%d)\n", __func__, ret);
	}
	return ret;
}

static void handle_typec_pd_attach(struct mtk_ctd_info *mci, int attach)
{
	mutex_lock(&mci->attach_lock);
	mci->typec_attach = attach;
	mci->pd_rdy = attach ? mci->pd_rdy : false;
	atomic_inc(&mci->chrdet_start);
	wake_up_interruptible(&mci->attach_wq);
	mutex_unlock(&mci->attach_lock);
}

static void handle_pd_rdy_attach(struct mtk_ctd_info *mci, struct tcp_notify *noti)
{
	int attach = 0, usb_comm = 0, watt = 0, pd_rdy = 0;
	struct tcpm_remote_power_cap cap;
	memset(&cap, 0, sizeof(cap));

	if (noti->pd_state.connected == PD_CONNECT_PE_READY_SNK ||
	    noti->pd_state.connected == PD_CONNECT_PE_READY_SNK_PD30 ||
	    noti->pd_state.connected == PD_CONNECT_PE_READY_SNK_APDO) {
		mutex_lock(&mci->attach_lock);
		pd_rdy = mci->pd_rdy;
		if (pd_rdy) {
			dev_info(mci->dev,
				 "%s: pd_rdy is already done\n", __func__);
			mutex_unlock(&mci->attach_lock);
			return;
		}
		mci->pd_rdy = true;
		mutex_unlock(&mci->attach_lock);

		usb_comm = tcpm_is_comm_capable(mci->tcpc_dev);
		tcpm_get_remote_power_cap(mci->tcpc_dev, &cap);
		watt = cap.max_mv[0] * cap.ma[0];
		dev_info(mci->dev, "%s: mv:%d, ma:%d, watt: %d\n",
			 __func__, cap.max_mv[0], cap.ma[0], watt);

		if (usb_comm)
			attach = ATTACH_TYPE_PD_SDP;
		else
			attach = watt >= FAST_CHG_WATT ? ATTACH_TYPE_PD_DCP :
				 ATTACH_TYPE_PD_NONSTD;
		pr_notice("%s: pd_attach:%d\n", __func__, attach);
		handle_typec_pd_attach(mci, attach);
	}
}

static void handle_audio_attach(struct mtk_ctd_info *mci, struct tcp_notify *noti)
{
	int attach;
	uint8_t attach_state;

	attach_state = tcpm_inquire_typec_attach_state(mci->tcpc_dev);
	if (attach_state == TYPEC_ATTACHED_AUDIO) {
		attach = !!noti->vbus_state.mv ? ATTACH_TYPE_PD_NONSTD :
			 ATTACH_TYPE_NONE;
		pr_notice("%s: audio_attach:%d\n", __func__, attach);
		handle_typec_pd_attach(mci, attach);
	}
}

static int pd_tcp_notifier_call(struct notifier_block *nb,
				unsigned long event, void *data)
{
	struct tcp_notify *noti = data;
	struct mtk_ctd_info *mci = (struct mtk_ctd_info *)container_of(nb,
						    struct mtk_ctd_info, pd_nb);
	int counter = 0;	/* for coverity */

	switch (event) {
	case TCP_NOTIFY_SINK_VBUS:
		handle_audio_attach(mci, noti);
		break;
	case TCP_NOTIFY_PD_STATE:
		handle_pd_rdy_attach(mci, noti);
		break;
	case TCP_NOTIFY_TYPEC_STATE:
		if (noti->typec_state.old_state == TYPEC_UNATTACHED &&
		    (noti->typec_state.new_state == TYPEC_ATTACHED_SNK ||
		    noti->typec_state.new_state == TYPEC_ATTACHED_CUSTOM_SRC ||
		    noti->typec_state.new_state == TYPEC_ATTACHED_NORP_SRC)) {
			pr_info("%s USB Plug in, pol = %d\n", __func__,
					noti->typec_state.polarity);
			handle_typec_pd_attach(mci, ATTACH_TYPE_TYPEC);
		} else if ((noti->typec_state.old_state == TYPEC_ATTACHED_SNK ||
		    noti->typec_state.old_state == TYPEC_ATTACHED_CUSTOM_SRC ||
		    noti->typec_state.old_state == TYPEC_ATTACHED_NORP_SRC ||
		    noti->typec_state.old_state == TYPEC_ATTACHED_AUDIO)
			&& noti->typec_state.new_state == TYPEC_UNATTACHED) {
			pr_info("%s USB Plug out\n", __func__);
			if (mci->tcpc_kpoc) {
				pr_info("%s: typec unattached, power off\n",
					__func__);
				while (1) {
					if (counter >= 20000) {
						kernel_power_off();
						break;		/* for coverity */
					}
					if (mci->is_suspend == false) {
						pr_info("%s, not in suspend, shutdown\n", __func__);
						kernel_power_off();
					} else {
						pr_info("%s, suspend, cannot shutdown\n", __func__);
						msleep(20);
					}
					counter++;
				}
			}
			if (mci->det_cnt) {
				cancel_work_sync(&mci->rechg_work);
				mci->det_cnt = 0;
			}
			handle_typec_pd_attach(mci, ATTACH_TYPE_NONE);
		} else if (noti->typec_state.old_state == TYPEC_ATTACHED_SRC &&
			noti->typec_state.new_state == TYPEC_ATTACHED_SNK) {
			pr_info("%s Source_to_Sink, turn to PD Flow\n", __func__);
		}  else if (noti->typec_state.old_state == TYPEC_ATTACHED_SNK &&
			noti->typec_state.new_state == TYPEC_ATTACHED_SRC) {
			pr_info("%s Sink_to_Source\n", __func__);
			handle_typec_pd_attach(mci, ATTACH_TYPE_NONE);
		}
		break;
	case TCP_NOTIFY_EXT_DISCHARGE:
		if (noti->en_state.en)
			pr_info("%s turn on charger discharge\n", __func__);
		else
			pr_info("%s turn off charger discharge\n", __func__);
		break;
	default:
		break;
	};
	return NOTIFY_OK;
}

/* a plugged DCP that reports as usb type DCP on a USB psy: retry detection */
static void get_charger_type(struct mtk_ctd_info *mci)
{
	union power_supply_propval type = {}, usb_type = {};

	power_supply_get_property(mci->bc12_psy, POWER_SUPPLY_PROP_TYPE, &type);
	power_supply_get_property(mci->bc12_psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
	pr_notice("type:%d usb_type:%d\n", type.intval, usb_type.intval);
	if (type.intval == POWER_SUPPLY_TYPE_USB && usb_type.intval == POWER_SUPPLY_USB_TYPE_DCP &&
	    mci->det_cnt < 20) {
		pr_notice("%s: det_cnt:%d\n", __func__, mci->det_cnt);
		mci->det_cnt++;
		handle_typec_pd_attach(mci, ATTACH_TYPE_TYPEC);
	}
}

static void rechg_ctl_work(struct work_struct *work)
{
	struct mtk_ctd_info *mci = container_of(work, struct mtk_ctd_info, rechg_work);

	get_charger_type(mci);
}

static int chg_type_try_psy_notifier_cb(struct notifier_block *nb, unsigned long event,
					void *data)
{
	struct mtk_ctd_info *mci = container_of(nb, struct mtk_ctd_info, psy_nb);

	if (event != PSY_EVENT_PROP_CHANGED) {
		pr_info("%s no CHANGED\n", __func__);
		return NOTIFY_OK;
	}
	if (IS_ERR_OR_NULL(mci->chg_psy)) {
		pr_info("%s retry to get chg_psy\n", __func__);
		mci->chg_psy = power_supply_get_by_name("charger");
	}
	if (mci->chg_psy && !IS_ERR(mci->chg_psy) && mci->chg_psy == data) {
		pr_info("%s: rechg_work\n", __func__);
		queue_work(system_wq, &mci->rechg_work);
	}
	return NOTIFY_OK;
}

/* vbus voltage (mV) from the pmic adc through a 36.9k/3.9k divider */
static int psy_chr_type_get_property(struct power_supply *psy, enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct mtk_ctd_info *mci = power_supply_get_drvdata(psy);
	int adc = 0, ret;

	pr_notice("%s: prop:%d\n", __func__, psp);
	if (psp != POWER_SUPPLY_PROP_VOLTAGE_NOW)
		return -EINVAL;

	if (!IS_ERR_OR_NULL(mci->chan_vbus)) {
		ret = iio_read_channel_processed(mci->chan_vbus, &adc);
		if (ret < 0)
			pr_notice("[%s]read fail,ret=%d\n", "get_vbus_voltage", ret);
	} else {
		pr_notice("[%s]chan error %d\n", "get_vbus_voltage", 0);
	}
	val->intval = adc * 36900 / 3900;
	return 0;
}

static enum power_supply_property chr_type_properties[] = {
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
};

void tran_ignore_water(void)
{
	struct power_supply *psy = power_supply_get_by_name("mtk_charger_type");
	struct mtk_ctd_info *mci;

	if (!psy) {
		pr_info("%s: get power supply failed\n", __func__);
		return;
	}
	mci = power_supply_get_drvdata(psy);
	power_supply_put(psy);
	handle_typec_pd_attach(mci, ATTACH_TYPE_TYPEC);
}
EXPORT_SYMBOL(tran_ignore_water);

static ssize_t cc_smt_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tcpc_device *tcpc = tcpc_dev_get_by_name("type_c_port0");
	uint8_t cc1 = 0, cc2 = 0;
	int status = 0;

	if (!tcpc) {
		pr_info("[TYPEC] get device type_c_port0 fail\n");
	} else {
		tcpm_inquire_remote_cc(tcpc, &cc1, &cc2, false);
		pr_info("[TYPEC] cc1=%d, cc2=%d\n", cc1, cc2);
		status = (cc1 >= 5 && cc1 < 8) || (cc2 >= 5 && cc2 < 8);
	}
	return sprintf(buf, "%d\n", status);
}
static DEVICE_ATTR_RO(cc_smt_status);

static int chg_type_det_pm_event(struct notifier_block *notifier,
			unsigned long pm_event, void *unused)
{
	struct mtk_ctd_info *info;

	info = (struct mtk_ctd_info *)container_of(notifier,
		struct mtk_ctd_info, pm_nb);

	switch (pm_event) {
	case PM_SUSPEND_PREPARE:
		info->is_suspend = true;
		pr_info("%s: enter PM_SUSPEND_PREPARE\n", __func__);
		break;
	case PM_POST_SUSPEND:
		info->is_suspend = false;
		pr_info("%s: enter PM_POST_SUSPEND\n", __func__);
		break;
	default:
		break;
	}
	return NOTIFY_DONE;
}

static void mtk_ctd_parse_dt(struct mtk_ctd_info *mci)
{
	struct device_node *np = mci->dev->of_node;
	int ret;

	ret = of_property_read_u32(np, "bc12_sel", &mci->bc12_sel);
	if (ret < 0) {
		dev_info(mci->dev,
			 "%s: not defined, set default bc12_sel to 0\n",
			 __func__);
		mci->bc12_sel = MTK_CTD_BY_SUBPMIC;
	} else
		dev_info(mci->dev,
			 "%s: bc12_sel = %d\n", __func__, mci->bc12_sel);
}

static int mtk_ctd_probe(struct platform_device *pdev)
{
	struct mtk_ctd_info *mci;
	int ret;

	mci = devm_kzalloc(&pdev->dev, sizeof(*mci), GFP_KERNEL);
	if (!mci)
		return -ENOMEM;

	mci->dev = &pdev->dev;
	mci->bc12_sel = MTK_CTD_BY_SUBPMIC;
	init_waitqueue_head(&mci->attach_wq);
	atomic_set(&mci->chrdet_start, 0);
	mutex_init(&mci->attach_lock);
	platform_set_drvdata(pdev, mci);

	mtk_ctd_parse_dt(mci);
	{
		struct device_node *boot = of_parse_phandle(pdev->dev.of_node, "bootmode", 0);
		const u32 *tag;

		if (!boot) {
			pr_info("%s: failed to get boot mode phandle\n", "check_boot_mode");
		} else {
			tag = of_get_property(boot, "atag,boot", NULL);
			if (!tag) {
				pr_info("%s: failed to get atag,boot\n", "check_boot_mode");
			} else {
				pr_info("%s: size:0x%x tag:0x%x bootmode:0x%x boottype:0x%x\n",
					"check_boot_mode", tag[0], tag[1], tag[2], tag[3]);
				mci->bootmode = tag[2];
				mci->boottype = tag[3];
				if ((mci->bootmode & ~1U) == 8)
					mci->tcpc_kpoc = true;
				pr_info("%s KPOC(%d)\n", "check_boot_mode", mci->tcpc_kpoc);
			}
		}
	}

	mci->bc12_psy = devm_power_supply_get_by_phandle(&pdev->dev,
							"bc12");
	if (IS_ERR(mci->bc12_psy)) {
		dev_notice(&pdev->dev, "Failed to get charger psy, no device\n");
		return PTR_ERR(mci->bc12_psy);
	} else if (!mci->bc12_psy) {
		dev_notice(&pdev->dev, "Failed to get charger psy, charger psy is not ready\n");
		return -EPROBE_DEFER;
	}

	mci->chan_vbus = devm_iio_channel_get(&pdev->dev, "pmic_vbus");
	if (IS_ERR(mci->chan_vbus))
		dev_notice(&pdev->dev, "get chan_vbus failed\n");

	mci->tcpc_dev = tcpc_dev_get_by_name("type_c_port0");
	if (!mci->tcpc_dev) {
		pr_notice("%s get tcpc device type_c_port0 fail\n", __func__);
		return -ENODEV;
	}

	mci->psy_desc.name = "mtk_charger_type";
	mci->psy_desc.type = POWER_SUPPLY_TYPE_UNKNOWN;
	mci->psy_desc.properties = chr_type_properties;
	mci->psy_desc.num_properties = ARRAY_SIZE(chr_type_properties);
	mci->psy_desc.get_property = psy_chr_type_get_property;
	mci->psy_cfg.drv_data = mci;
	mci->psy_cfg.of_node = pdev->dev.of_node;
	mci->psy = power_supply_register(&pdev->dev, &mci->psy_desc, &mci->psy_cfg);

	mci->psy_nb.notifier_call = chg_type_try_psy_notifier_cb;
	power_supply_reg_notifier(&mci->psy_nb);
	pr_info("%s chg_type_try_psy_notifier_cb \n", __func__);

	mci->pd_nb.notifier_call = pd_tcp_notifier_call;
	INIT_WORK(&mci->rechg_work, rechg_ctl_work);
	mci->pm_nb.notifier_call = chg_type_det_pm_event;

	ret = register_pm_notifier(&mci->pm_nb);
	if (ret < 0)
		pr_notice("%s: register pm failed\n", __func__);

	ret = register_tcp_dev_notifier(mci->tcpc_dev, &mci->pd_nb,
					TCP_NOTIFY_TYPE_ALL);
	if (ret < 0) {
		pr_notice("%s: register tcpc notifer fail\n", __func__);
		return -EINVAL;
	}

	{
		struct device_node *chg_np = of_find_compatible_node(NULL, NULL, "mediatek,charger");
		struct platform_device *chg_pdev;

		if (!chg_np)
			pr_info("unable to get mediatek,charger\n");
		chg_pdev = chg_np ? of_find_device_by_node(chg_np) : NULL;
		if (!chg_pdev)
			pr_info("unable to get mediatek,charger platform device\n");
		else if (device_create_file(&chg_pdev->dev, &dev_attr_cc_smt_status))
			dev_info(mci->dev, "%s: create cc_smt_status failed\n", __func__);
	}

	mci->attach_task = kthread_run(typec_attach_thread, mci,
				       "attach_thread");
	if (IS_ERR(mci->attach_task)) {
		pr_notice("%s: run typec attach kthread fail\n", __func__);
		return PTR_ERR(mci->attach_task);
	}
	dev_info(mci->dev, "%s: successfully\n", __func__);
	return 0;
}

static void mtk_ctd_remove(struct platform_device *pdev)
{
	struct mtk_ctd_info *mci = platform_get_drvdata(pdev);

	dev_dbg(mci->dev, "%s\n", __func__);
	kthread_stop(mci->attach_task);
	return;
}

static const struct of_device_id __maybe_unused mtk_ctd_of_id[] = {
	{ .compatible = "mediatek,mtk_ctd", },
	{}
};
MODULE_DEVICE_TABLE(of, mtk_ctd_of_id);

static struct platform_driver mtk_ctd_driver = {
	.driver = {
		.name = "mtk_ctd",
		.owner = THIS_MODULE,
		.of_match_table = of_match_ptr(mtk_ctd_of_id),
	},
	.probe = mtk_ctd_probe,
	.remove_new = mtk_ctd_remove,
};

static int __init mtk_ctd_init(void)
{
	return platform_driver_register(&mtk_ctd_driver);
}
late_initcall_sync(mtk_ctd_init);

static void __exit mtk_ctd_exit(void)
{
	platform_driver_unregister(&mtk_ctd_driver);
}
module_exit(mtk_ctd_exit);

MODULE_AUTHOR("Gene Chen <gene_chen@richtek.com>");
MODULE_DESCRIPTION("MTK CHARGER TYPE DETECT Driver");
MODULE_LICENSE("GPL");
MODULE_VERSION(MTK_CTD_DRV_VERSION);
