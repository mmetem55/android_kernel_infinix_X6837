// SPDX-License-Identifier: GPL-2.0
/*
 * Richtek fast charge TA for PCA (Transsion RFC adapter), adapter_class
 * front end for the "rfc_ta" proprietary-TA device.
 *
 * Reconstructed from pca_rfc_ta.ko.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>

#include "adapter_class.h"
#include "prop_ta_class.h"
#include "tran_auto_test.h"
#include "tcpm.h"
#include "tran_usb_switch.h"

#define PCA_RFC_VERSION		"1.0.0_G"
#define PCA_RFC_HRST_MAX	5
#define PCA_RFC_AUTO_TEST_IDX	0x2f

struct pca_rfc_desc {
	bool support_cc;
	bool support_s65w;
	u32 vta_step;
	u32 ita_step;
	u32 ita_gap_per_vstep;
	bool pwr_lmt;
	bool support_meas_cap;
	bool support_status;
	u32 ita_gap_cv_mode;
};

struct pca_rfc_info {
	struct device *dev;
	struct pca_rfc_desc *desc;
	struct adapter_device *adapter;
	struct prop_ta_classdev *rfc_ta;
	struct tcpc_device *tcpc;
	struct notifier_block tcp_nb;
	int hrst_cnt;
	const char *adapter_name;
};

static const struct pca_rfc_desc pca_rfc_desc_defval = {
	.support_cc = true,
	.vta_step = 20,
	.ita_step = 30,
	.ita_gap_per_vstep = 20,
	.support_meas_cap = true,
	.support_status = true,
	.ita_gap_cv_mode = 50,
};

static bool pca_get_rfc_switch_status(void)
{
	struct power_supply *psy = power_supply_get_by_name("usb_switch");
	struct tran_usb_switch *sw = NULL;
	bool rfc = false;

	if (IS_ERR_OR_NULL(psy)) {
		pr_info("%s Couldn't get switch device psy\n", __func__);
	} else {
		sw = power_supply_get_drvdata(psy);
		power_supply_put(psy);
	}
	if (sw)
		rfc = sw->rfc_dcp_ta;
	pr_info("%s rfc_dcp_ta=%d\n", __func__, rfc);
	return rfc;
}

static struct pca_rfc_info *to_info(struct adapter_device *dev)
{
	return adapter_dev_get_drvdata(dev);
}

static int pca_rfc_get_status(struct adapter_device *dev, struct adapter_status *sta)
{
	struct pca_rfc_info *info = to_info(dev);
	u32 status = 0;
	u32 temp = 0;
	int ret;

	ret = prop_ta_device_get_status(info->rfc_ta, &status);
	if (ret < 0) {
		pr_info("get status fail(%d)\n", ret);
		goto fail;
	}
	ret = prop_ta_device_get_temp1(info->rfc_ta, &temp);
	if (ret < 0) {
		pr_info("get temp fail(%d)\n", ret);
		pr_info("get temperature fail(%d)\n", ret);
		return ret;
	}
	sta->temperature = temp;
	pr_info("%s: %d degree\n", "pca_rfc_get_temperature", sta->temperature);
	sta->ocp = (status >> 20) & 1;
	sta->ovp = (status >> 16) & 1;
	sta->cc = status & 1;
	sta->otp = (status & 0x60000) != 0;
	sta->ta_state = (status >> 8) & 3;
	pr_info("%s:0x%x 0x%x\n", __func__, status, sta->ta_state);
	return 0;
fail:
	pr_info("get temperature fail(%d)\n", ret);
	return ret;
}

static int pca_rfc_set_cap(struct adapter_device *dev, enum adapter_cap_type type,
			   int mV, int mA)
{
	struct pca_rfc_info *info = to_info(dev);
	int ret = prop_ta_device_set_voltage_current(info->rfc_ta, mV, mA);

	if (ret < 0) {
		pr_info("set voltage current fail(%d)\n", ret);
		return ret;
	}
	pr_info("%s: %dmV, %dmA,ret=%d\n", __func__, mV, mA, ret);
	return 0;
}

static int pca_rfc_get_ta_fw(struct adapter_device *dev, u8 *buf, u32 len)
{
	struct pca_rfc_info *info = to_info(dev);
	int ret = prop_ta_device_get_fwcode(info->rfc_ta, buf, len);

	if (ret < 0) {
		pr_info("get ta fw fail(%d)\n", ret);
		return ret;
	}
	return 0;
}

static int pca_rfc_get_measure_cap(struct adapter_device *dev, int *mV, int *mA)
{
	struct pca_rfc_info *info = to_info(dev);
	int ret = prop_ta_device_get_output_voltage_current(info->rfc_ta, (u32 *)mV,
							    (u32 *)mA);

	if (ret < 0) {
		pr_info("get output voltage current fail(%d)\n", ret);
		return ret;
	}
	pr_info("%s: %dmV, %dmA\n", __func__, *mV, *mA);
	return 0;
}

static int pca_rfc_authenticate_ta(struct adapter_device *dev,
				   struct adapter_auth_data *data)
{
	struct pca_rfc_info *info = to_info(dev);
	struct pca_rfc_desc *desc = info->desc;
	u32 vmin = 0, vmax = 0, imax = 0, pwr = 0, duration = 0;
	char mfinfo[8] = {};
	int ret;

	pr_info("%s: ++\n", __func__);
	if (!pca_get_rfc_switch_status()) {
		pr_info("%s can not get rfc status\n", __func__);
		return -EINVAL;
	}
	if (info->hrst_cnt >= PCA_RFC_HRST_MAX) {
		pr_info("info->hrst_cnt=%d\n", info->hrst_cnt);
		return -EINVAL;
	}

	if (!info->rfc_ta) {
		info->rfc_ta = prop_ta_device_get_by_name("rfc_ta");
		if (!info->rfc_ta) {
			pr_info("get rfc ta fail\n");
			return -ENODEV;
		}
	}

	prop_ta_device_get_mfinfo(info->rfc_ta, mfinfo, sizeof(mfinfo));
	pr_info("is_ip33_adapter = %d\n", !memcmp(mfinfo, "ABCDIP33", 8));

	if (!memcmp(mfinfo, "ABCDIP33", 8)) {
		ret = prop_ta_device_set_voltage_current(info->rfc_ta, 5500, 2200);
		if (ret < 0) {
			pr_info("set voltage current fail(%d)\n", ret);
			pr_info("enable_charging fail(%d)\n", ret);
			return -101;
		}
		pr_info("%s: en = %d, %dmV, %dmA,ret = %d\n", "pca_rfc_enable_charging", 1,
			5500, 2200, ret);
	} else {
		ret = prop_ta_device_authentication(info->rfc_ta);
		if (ret < 0) {
			pr_info("authentication fail(%d)\n", ret);
			return -101;
		}
	}

	ret = prop_ta_device_get_min_voltage(info->rfc_ta, &vmin);
	if (ret < 0) {
		pr_info("get vmin fail(%d)\n", ret);
		return ret;
	}
	ret = prop_ta_device_get_max_voltage(info->rfc_ta, &vmax);
	if (ret < 0) {
		pr_info("get vmax fail(%d)\n", ret);
		return ret;
	}
	ret = prop_ta_device_get_max_current(info->rfc_ta, &imax);
	if (ret < 0) {
		pr_info("get imax fail(%d)\n", ret);
		return ret;
	}
	ret = prop_ta_device_get_power_limit(info->rfc_ta, &pwr);
	if (ret < 0) {
		pr_info("get power limit fail(%d)\n", ret);
		return ret;
	}
	ret = prop_ta_device_get_max_power_duration(info->rfc_ta, &duration);
	if (ret < 0) {
		pr_info("get max power duration fail(%d)\n", ret);
		return ret;
	}

	pr_info("rfc boundary,%dW %d mv ~ %d mv, %d ma %d %d %d, max_power_duration %d\n", pwr,
		vmin, vmax, imax, data->vcap_min, data->vcap_max, data->icap_min, duration);

	if (desc->support_s65w && vmax < 12001)
		return -101;

	if (!(vmin <= data->vcap_min && data->vcap_max <= vmax && data->icap_min <= imax)) {
		pr_info("rfc cap cannot support pca algo\n");
		return -EINVAL;
	}

	data->vta_min = vmin;
	data->vta_max = vmax;
	data->ita_max = imax;
	data->pwr_lmt = desc->pwr_lmt;
	data->support_cc = desc->support_cc;
	data->support_meas_cap = desc->support_meas_cap;
	data->support_status = desc->support_status;
	data->vta_step = desc->vta_step;
	data->ita_step = desc->ita_step;
	data->ita_gap_per_vstep = desc->ita_gap_per_vstep;
	data->pdp = pwr;
	data->ita_gap_cv_mode = desc->ita_gap_cv_mode;
	data->max_power_duration = duration;
	tran_auto_test_set_property(PCA_RFC_AUTO_TEST_IDX, 1);
	return 0;
}

static int pca_rfc_is_cc(struct adapter_device *dev, bool *cc)
{
	struct pca_rfc_info *info = to_info(dev);
	u32 status = 0;
	int ret = prop_ta_device_get_status(info->rfc_ta, &status);

	if (ret < 0) {
		pr_info("get status fail(%d)\n", ret);
		return ret;
	}
	*cc = status & 1;
	return -ret;
}

static int pca_rfc_set_wdt(struct adapter_device *dev, u32 ms)
{
	struct pca_rfc_info *info = to_info(dev);

	pr_info("%s\n", __func__);
	return prop_ta_device_set_wdt(info->rfc_ta, ms);
}

static int pca_rfc_enable_wdt(struct adapter_device *dev, bool en)
{
	struct pca_rfc_info *info = to_info(dev);

	pr_info("%s\n", __func__);
	return prop_ta_device_enable_wdt(info->rfc_ta, en);
}

static int pca_rfc_send_hardreset(struct adapter_device *dev)
{
	struct pca_rfc_info *info = to_info(dev);

	pr_info("%s: ++\n", __func__);
	prop_ta_device_enable_wdt(info->rfc_ta, false);
	return prop_ta_device_set_voltage_current(info->rfc_ta, 5300, 3000);
}

static const struct adapter_ops rfc_adapter_ops = {
	.get_status = pca_rfc_get_status,
	.set_cap = pca_rfc_set_cap,
	.get_ta_fw = pca_rfc_get_ta_fw,
	.get_output = pca_rfc_get_measure_cap,
	.authentication = pca_rfc_authenticate_ta,
	.is_cc = pca_rfc_is_cc,
	.set_wdt = pca_rfc_set_wdt,
	.enable_wdt = pca_rfc_enable_wdt,
	.send_hardreset = pca_rfc_send_hardreset,
};

static int pca_rfc_tcp_notifier_call(struct notifier_block *nb, unsigned long event,
				     void *data)
{
	struct pca_rfc_info *info = container_of(nb, struct pca_rfc_info, tcp_nb);
	struct tcp_notify *noti = data;

	if (event == TCP_NOTIFY_PD_STATE) {
		if (noti->pd_state.connected == PD_CONNECT_HARD_RESET) {
			info->hrst_cnt++;
			dev_info(info->dev, "pd hardreset, cnt = %d\n", info->hrst_cnt);
		} else if (noti->pd_state.connected == PD_CONNECT_NONE) {
			dev_info(info->dev, "detached\n");
			info->hrst_cnt = 0;
		}
	}
	return NOTIFY_OK;
}

static int pca_rfc_parse_dt(struct pca_rfc_info *info)
{
	struct device_node *np = info->dev->of_node;
	struct pca_rfc_desc *desc;

	desc = devm_kzalloc(info->dev, sizeof(*desc), GFP_KERNEL);
	if (!desc) {
		dev_notice(info->dev, "%s parse dt fail\n", "pca_rfc_probe");
		return -ENOMEM;
	}
	*desc = pca_rfc_desc_defval;
	info->desc = desc;

	if (of_property_read_string(np, "adapter_name", &info->adapter_name) < 0)
		pr_info("%s: no adapter name\n", __func__);
	desc->support_cc = of_property_read_bool(np, "support_cc");
	dev_info(info->dev, "support_cc = %d\n", desc->support_cc);
	desc->support_s65w = of_property_read_bool(np, "support_s65w");
	desc->pwr_lmt = of_property_read_bool(np, "pwr_lmt");
	desc->support_meas_cap = of_property_read_bool(np, "support_meas_cap");
	desc->support_status = of_property_read_bool(np, "support_status");
	if (of_property_read_u32(np, "vta_step", &desc->vta_step) < 0)
		dev_err(info->dev, "Get vta_step failed\n");
	if (of_property_read_u32(np, "ita_step", &desc->ita_step) < 0)
		dev_err(info->dev, "Get ita_step failed\n");
	if (of_property_read_u32(np, "ita_gap_per_vstep", &desc->ita_gap_per_vstep) < 0)
		dev_err(info->dev, "Get ita_gap_per_vstep failed\n");
	if (of_property_read_u32(np, "ita_gap_cv_mode", &desc->ita_gap_cv_mode) < 0)
		dev_err(info->dev, "Get ita_gap_cv_mode failed\n");
	dev_err(info->dev, "%s:%d %d %d %d %d %d %d %d\n", __func__, desc->support_cc,
		desc->support_s65w, desc->vta_step, desc->ita_step, desc->ita_gap_per_vstep,
		desc->pwr_lmt, desc->support_meas_cap, desc->support_status);
	return 0;
}

static int pca_rfc_probe(struct platform_device *pdev)
{
	struct pca_rfc_info *info;
	int ret;

	dev_info(&pdev->dev, "%s(%s)\n", __func__, PCA_RFC_VERSION);
	info = devm_kzalloc(&pdev->dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;
	info->dev = &pdev->dev;
	platform_set_drvdata(pdev, info);

	info->rfc_ta = prop_ta_device_get_by_name("rfc_ta");
	if (!info->rfc_ta) {
		dev_err(info->dev, "%s get rfc dev fail\n", __func__);
		return -ENODEV;
	}

	ret = pca_rfc_parse_dt(info);
	if (ret)
		return ret;

	info->tcpc = tcpc_dev_get_by_name("type_c_port0");
	if (!info->tcpc) {
		dev_err(info->dev, "%s get tcpc dev fail\n", __func__);
		return -ENODEV;
	}
	info->tcp_nb.notifier_call = pca_rfc_tcp_notifier_call;
	ret = register_tcp_dev_notifier(info->tcpc, &info->tcp_nb, TCP_NOTIFY_TYPE_USB);
	if (ret < 0) {
		dev_err(info->dev, "register tcpc notifier fail\n");
		return ret;
	}

	info->adapter = adapter_device_register(info->adapter_name, &pdev->dev, info,
						&rfc_adapter_ops, NULL);
	if (IS_ERR_OR_NULL(info->adapter)) {
		dev_err(&pdev->dev, "register pca_rfc_ta fail\n");
		return -EINVAL;
	}
	dev_info(info->dev, "%s successfully\n", __func__);
	return 0;
}

static void pca_rfc_remove(struct platform_device *pdev)
{
}

static const struct of_device_id pca_rfc_of_match[] = {
	{ .compatible = "richtek,pca_rfc_ta" },
	{ }
};
MODULE_DEVICE_TABLE(of, pca_rfc_of_match);

static struct platform_driver pca_rfc_platdrv = {
	.probe = pca_rfc_probe,
	.remove = pca_rfc_remove,
	.driver = {
		.name = "pca_rfc",
		.of_match_table = pca_rfc_of_match,
	},
};
module_platform_driver(pca_rfc_platdrv);

MODULE_AUTHOR("ShuFan Lee<shufan_lee@richtek.com>");
MODULE_DESCRIPTION("Richtek Fast Charge TA For PCA");
MODULE_VERSION(PCA_RFC_VERSION);
MODULE_LICENSE("GPL");
