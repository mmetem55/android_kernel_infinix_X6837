// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion "prop_ta" (proprietary travel adapter) class.
 * Reconstructed from prop_ta_class.ko.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/string.h>

#include "prop_ta_class.h"

static struct class *prop_ta_class;

int prop_ta_device_get_verinfo(struct prop_ta_classdev *ta, u8 *buf, u32 len)
{
	if (!ta || !ta->ops || !ta->ops->get_verinfo)
		return -EOPNOTSUPP;
	return ta->ops->get_verinfo(ta, buf, len);
}
EXPORT_SYMBOL(prop_ta_device_get_verinfo);

int prop_ta_device_get_fwcode(struct prop_ta_classdev *ta, u8 *buf, u32 len)
{
	if (!ta || !ta->ops || !ta->ops->get_fwcode)
		return -EOPNOTSUPP;
	return ta->ops->get_fwcode(ta, buf, len);
}
EXPORT_SYMBOL(prop_ta_device_get_fwcode);

int prop_ta_device_get_mfinfo(struct prop_ta_classdev *ta, u8 *buf, u32 len)
{
	if (!ta || !ta->ops || !ta->ops->get_mfinfo)
		return -EOPNOTSUPP;
	return ta->ops->get_mfinfo(ta, buf, len);
}
EXPORT_SYMBOL(prop_ta_device_get_mfinfo);

int prop_ta_device_get_datecode(struct prop_ta_classdev *ta, u8 *buf, u32 len)
{
	if (!ta || !ta->ops || !ta->ops->get_datecode)
		return -EOPNOTSUPP;
	return ta->ops->get_datecode(ta, buf, len);
}
EXPORT_SYMBOL(prop_ta_device_get_datecode);

int prop_ta_device_get_min_voltage(struct prop_ta_classdev *ta, u32 *mv)
{
	if (!ta || !ta->ops || !ta->ops->get_min_voltage)
		return -EOPNOTSUPP;
	return ta->ops->get_min_voltage(ta, mv);
}
EXPORT_SYMBOL(prop_ta_device_get_min_voltage);

int prop_ta_device_get_max_voltage(struct prop_ta_classdev *ta, u32 *mv)
{
	if (!ta || !ta->ops || !ta->ops->get_max_voltage)
		return -EOPNOTSUPP;
	return ta->ops->get_max_voltage(ta, mv);
}
EXPORT_SYMBOL(prop_ta_device_get_max_voltage);

int prop_ta_device_get_min_current(struct prop_ta_classdev *ta, u32 *ma)
{
	if (!ta || !ta->ops || !ta->ops->get_min_current)
		return -EOPNOTSUPP;
	return ta->ops->get_min_current(ta, ma);
}
EXPORT_SYMBOL(prop_ta_device_get_min_current);

int prop_ta_device_get_max_current(struct prop_ta_classdev *ta, u32 *ma)
{
	if (!ta || !ta->ops || !ta->ops->get_max_current)
		return -EOPNOTSUPP;
	return ta->ops->get_max_current(ta, ma);
}
EXPORT_SYMBOL(prop_ta_device_get_max_current);

int prop_ta_device_get_output_voltage(struct prop_ta_classdev *ta, u32 *mv)
{
	if (!ta || !ta->ops || !ta->ops->get_output_voltage)
		return -EOPNOTSUPP;
	return ta->ops->get_output_voltage(ta, mv);
}
EXPORT_SYMBOL(prop_ta_device_get_output_voltage);

int prop_ta_device_get_output_current(struct prop_ta_classdev *ta, u32 *ma)
{
	if (!ta || !ta->ops || !ta->ops->get_output_current)
		return -EOPNOTSUPP;
	return ta->ops->get_output_current(ta, ma);
}
EXPORT_SYMBOL(prop_ta_device_get_output_current);

int prop_ta_device_get_status(struct prop_ta_classdev *ta, u32 *status)
{
	if (!ta || !ta->ops || !ta->ops->get_status)
		return -EOPNOTSUPP;
	return ta->ops->get_status(ta, status);
}
EXPORT_SYMBOL(prop_ta_device_get_status);

int prop_ta_device_get_temp1(struct prop_ta_classdev *ta, u32 *temp)
{
	if (!ta || !ta->ops || !ta->ops->get_temp1)
		return -EOPNOTSUPP;
	return ta->ops->get_temp1(ta, temp);
}
EXPORT_SYMBOL(prop_ta_device_get_temp1);

int prop_ta_device_get_temp2(struct prop_ta_classdev *ta, u32 *temp)
{
	if (!ta || !ta->ops || !ta->ops->get_temp2)
		return -EOPNOTSUPP;
	return ta->ops->get_temp2(ta, temp);
}
EXPORT_SYMBOL(prop_ta_device_get_temp2);

int prop_ta_device_set_output_control(struct prop_ta_classdev *ta, u32 en)
{
	if (!ta || !ta->ops || !ta->ops->set_output_control)
		return -EOPNOTSUPP;
	return ta->ops->set_output_control(ta, en);
}
EXPORT_SYMBOL(prop_ta_device_set_output_control);

int prop_ta_device_get_output_control_support(struct prop_ta_classdev *ta, bool *support)
{
	if (!ta || !ta->ops || !ta->ops->get_output_control_support)
		return -EOPNOTSUPP;
	return ta->ops->get_output_control_support(ta, support);
}
EXPORT_SYMBOL(prop_ta_device_get_output_control_support);

int prop_ta_device_set_mode(struct prop_ta_classdev *ta, u32 mode)
{
	if (!ta || !ta->ops || !ta->ops->set_mode)
		return -EOPNOTSUPP;
	return ta->ops->set_mode(ta, mode);
}
EXPORT_SYMBOL(prop_ta_device_set_mode);

int prop_ta_device_set_voltage(struct prop_ta_classdev *ta, u32 mv)
{
	if (!ta || !ta->ops || !ta->ops->set_voltage)
		return -EOPNOTSUPP;
	return ta->ops->set_voltage(ta, mv);
}
EXPORT_SYMBOL(prop_ta_device_set_voltage);

int prop_ta_device_set_current(struct prop_ta_classdev *ta, u32 ma)
{
	if (!ta || !ta->ops || !ta->ops->set_current)
		return -EOPNOTSUPP;
	return ta->ops->set_current(ta, ma);
}
EXPORT_SYMBOL(prop_ta_device_set_current);

int prop_ta_device_set_voltage_current(struct prop_ta_classdev *ta, u32 mv, u32 ma)
{
	if (!ta || !ta->ops || !ta->ops->set_voltage_current)
		return -EOPNOTSUPP;
	return ta->ops->set_voltage_current(ta, mv, ma);
}
EXPORT_SYMBOL(prop_ta_device_set_voltage_current);

int prop_ta_device_get_output_voltage_current(struct prop_ta_classdev *ta, u32 *mv, u32 *ma)
{
	if (!ta || !ta->ops || !ta->ops->get_output_voltage_current)
		return -EOPNOTSUPP;
	return ta->ops->get_output_voltage_current(ta, mv, ma);
}
EXPORT_SYMBOL(prop_ta_device_get_output_voltage_current);

int prop_ta_device_authentication(struct prop_ta_classdev *ta)
{
	if (!ta || !ta->ops || !ta->ops->authentication)
		return -EOPNOTSUPP;
	return ta->ops->authentication(ta);
}
EXPORT_SYMBOL(prop_ta_device_authentication);

int prop_ta_device_enable_wdt(struct prop_ta_classdev *ta, bool en)
{
	if (!ta || !ta->ops || !ta->ops->enable_wdt)
		return -EOPNOTSUPP;
	return ta->ops->enable_wdt(ta, en);
}
EXPORT_SYMBOL(prop_ta_device_enable_wdt);

int prop_ta_device_set_wdt(struct prop_ta_classdev *ta, u32 sec)
{
	if (!ta || !ta->ops || !ta->ops->set_wdt)
		return -EOPNOTSUPP;
	return ta->ops->set_wdt(ta, sec);
}
EXPORT_SYMBOL(prop_ta_device_set_wdt);

int prop_ta_device_get_power_limit(struct prop_ta_classdev *ta, u32 *mw)
{
	if (!ta || !ta->ops || !ta->ops->get_power_limit)
		return -EOPNOTSUPP;
	return ta->ops->get_power_limit(ta, mw);
}
EXPORT_SYMBOL(prop_ta_device_get_power_limit);

int prop_ta_device_get_max_power_duration(struct prop_ta_classdev *ta, u32 *sec)
{
	if (!ta || !ta->ops || !ta->ops->get_max_power_duration)
		return -EOPNOTSUPP;
	return ta->ops->get_max_power_duration(ta, sec);
}
EXPORT_SYMBOL(prop_ta_device_get_max_power_duration);

static int prop_ta_match_device_by_name(struct device *dev, const void *data)
{
	struct prop_ta_classdev *ta = dev_get_drvdata(dev);

	return !strcmp(ta->name, data);
}

struct prop_ta_classdev *prop_ta_device_get_by_name(const char *name)
{
	struct device *dev = class_find_device(prop_ta_class, NULL, name,
					       prop_ta_match_device_by_name);

	return dev ? dev_get_drvdata(dev) : NULL;
}
EXPORT_SYMBOL(prop_ta_device_get_by_name);

int prop_ta_classdev_register(struct device *parent, struct prop_ta_classdev *ta)
{
	ta->dev = device_create_with_groups(prop_ta_class, parent, 0, ta,
					    ta->groups, "%s", ta->name);
	return PTR_ERR_OR_ZERO(ta->dev);
}
EXPORT_SYMBOL(prop_ta_classdev_register);

void prop_ta_classdev_unregister(struct prop_ta_classdev *ta)
{
	device_unregister(ta->dev);
}
EXPORT_SYMBOL(prop_ta_classdev_unregister);

static void devm_prop_ta_classdev_release(struct device *dev, void *res)
{
	prop_ta_classdev_unregister(*(struct prop_ta_classdev **)res);
}

int devm_prop_ta_classdev_register(struct device *parent, struct prop_ta_classdev *ta)
{
	struct prop_ta_classdev **ptr;
	int ret;

	ptr = devres_alloc(devm_prop_ta_classdev_release, sizeof(*ptr), GFP_KERNEL);
	if (!ptr)
		return -ENOMEM;

	ret = prop_ta_classdev_register(parent, ta);
	if (ret) {
		devres_free(ptr);
		return ret;
	}
	*ptr = ta;
	devres_add(parent, ptr);
	return 0;
}
EXPORT_SYMBOL(devm_prop_ta_classdev_register);

static int prop_ta_classdev_suspend(struct device *dev)
{
	struct prop_ta_classdev *ta = dev_get_drvdata(dev);

	if (ta->ops && ta->ops->suspend)
		return ta->ops->suspend(ta);
	return 0;
}

static int prop_ta_classdev_resume(struct device *dev)
{
	struct prop_ta_classdev *ta = dev_get_drvdata(dev);

	if (ta->ops && ta->ops->resume)
		return ta->ops->resume(ta);
	return 0;
}

static SIMPLE_DEV_PM_OPS(prop_ta_class_pm_ops, prop_ta_classdev_suspend,
			 prop_ta_classdev_resume);

static int __init prop_ta_class_init(void)
{
	prop_ta_class = class_create("prop_ta");
	if (IS_ERR(prop_ta_class))
		return PTR_ERR(prop_ta_class);
	prop_ta_class->pm = &prop_ta_class_pm_ops;
	return 0;
}

static void __exit prop_ta_class_exit(void)
{
	class_destroy(prop_ta_class);
}

module_init(prop_ta_class_init);
module_exit(prop_ta_class_exit);

MODULE_AUTHOR("CY Huang <cy_huang@richtek.com>");
MODULE_DESCRIPTION("Proprietary TA Class driver");
MODULE_VERSION("1.0.0");
MODULE_LICENSE("GPL");
