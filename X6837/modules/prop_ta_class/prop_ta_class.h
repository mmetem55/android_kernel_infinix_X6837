/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion "prop_ta" (proprietary travel adapter) class.
 *
 * Reconstructed from prop_ta_class.ko.  A class device wraps a vendor
 * specific fast charging adapter protocol; the class only forwards calls
 * to the registered ops table (-EOPNOTSUPP when an op is missing).
 */

#ifndef PROP_TA_CLASS_H
#define PROP_TA_CLASS_H

#include <linux/device.h>
#include <linux/types.h>

struct prop_ta_classdev;

struct prop_ta_ops {
	int (*get_verinfo)(struct prop_ta_classdev *ta, u8 *buf, u32 len);
	int (*get_fwcode)(struct prop_ta_classdev *ta, u8 *buf, u32 len);
	int (*get_mfinfo)(struct prop_ta_classdev *ta, u8 *buf, u32 len);
	int (*get_datecode)(struct prop_ta_classdev *ta, u8 *buf, u32 len);
	int (*get_min_voltage)(struct prop_ta_classdev *ta, u32 *mv);
	int (*get_max_voltage)(struct prop_ta_classdev *ta, u32 *mv);
	int (*get_min_current)(struct prop_ta_classdev *ta, u32 *ma);
	int (*get_max_current)(struct prop_ta_classdev *ta, u32 *ma);
	int (*get_output_voltage)(struct prop_ta_classdev *ta, u32 *mv);
	int (*get_output_current)(struct prop_ta_classdev *ta, u32 *ma);
	int (*get_status)(struct prop_ta_classdev *ta, u32 *status);
	int (*get_temp1)(struct prop_ta_classdev *ta, u32 *temp);
	int (*get_temp2)(struct prop_ta_classdev *ta, u32 *temp);
	int (*set_output_control)(struct prop_ta_classdev *ta, u32 en);
	int (*get_output_control_support)(struct prop_ta_classdev *ta, bool *support);
	int (*set_mode)(struct prop_ta_classdev *ta, u32 mode);
	int (*set_voltage)(struct prop_ta_classdev *ta, u32 mv);
	int (*set_current)(struct prop_ta_classdev *ta, u32 ma);
	int (*suspend)(struct prop_ta_classdev *ta);
	int (*resume)(struct prop_ta_classdev *ta);
	int (*set_voltage_current)(struct prop_ta_classdev *ta, u32 mv, u32 ma);
	int (*get_output_voltage_current)(struct prop_ta_classdev *ta, u32 *mv, u32 *ma);
	int (*authentication)(struct prop_ta_classdev *ta);
	int (*enable_wdt)(struct prop_ta_classdev *ta, bool en);
	int (*set_wdt)(struct prop_ta_classdev *ta, u32 sec);
	int (*get_power_limit)(struct prop_ta_classdev *ta, u32 *mw);
	int (*get_max_power_duration)(struct prop_ta_classdev *ta, u32 *sec);
};

struct prop_ta_classdev {
	const char *name;
	struct device *dev;
	const struct prop_ta_ops *ops;
	const struct attribute_group **groups;
};

extern int prop_ta_classdev_register(struct device *parent,
				     struct prop_ta_classdev *ta);
extern void prop_ta_classdev_unregister(struct prop_ta_classdev *ta);
extern int devm_prop_ta_classdev_register(struct device *parent,
					  struct prop_ta_classdev *ta);
extern struct prop_ta_classdev *prop_ta_device_get_by_name(const char *name);

extern int prop_ta_device_get_verinfo(struct prop_ta_classdev *ta, u8 *buf, u32 len);
extern int prop_ta_device_get_fwcode(struct prop_ta_classdev *ta, u8 *buf, u32 len);
extern int prop_ta_device_get_mfinfo(struct prop_ta_classdev *ta, u8 *buf, u32 len);
extern int prop_ta_device_get_datecode(struct prop_ta_classdev *ta, u8 *buf, u32 len);
extern int prop_ta_device_get_min_voltage(struct prop_ta_classdev *ta, u32 *mv);
extern int prop_ta_device_get_max_voltage(struct prop_ta_classdev *ta, u32 *mv);
extern int prop_ta_device_get_min_current(struct prop_ta_classdev *ta, u32 *ma);
extern int prop_ta_device_get_max_current(struct prop_ta_classdev *ta, u32 *ma);
extern int prop_ta_device_get_output_voltage(struct prop_ta_classdev *ta, u32 *mv);
extern int prop_ta_device_get_output_current(struct prop_ta_classdev *ta, u32 *ma);
extern int prop_ta_device_get_status(struct prop_ta_classdev *ta, u32 *status);
extern int prop_ta_device_get_temp1(struct prop_ta_classdev *ta, u32 *temp);
extern int prop_ta_device_get_temp2(struct prop_ta_classdev *ta, u32 *temp);
extern int prop_ta_device_set_output_control(struct prop_ta_classdev *ta, u32 en);
extern int prop_ta_device_get_output_control_support(struct prop_ta_classdev *ta, bool *support);
extern int prop_ta_device_set_mode(struct prop_ta_classdev *ta, u32 mode);
extern int prop_ta_device_set_voltage(struct prop_ta_classdev *ta, u32 mv);
extern int prop_ta_device_set_current(struct prop_ta_classdev *ta, u32 ma);
extern int prop_ta_device_set_voltage_current(struct prop_ta_classdev *ta, u32 mv, u32 ma);
extern int prop_ta_device_get_output_voltage_current(struct prop_ta_classdev *ta, u32 *mv, u32 *ma);
extern int prop_ta_device_authentication(struct prop_ta_classdev *ta);
extern int prop_ta_device_enable_wdt(struct prop_ta_classdev *ta, bool en);
extern int prop_ta_device_set_wdt(struct prop_ta_classdev *ta, u32 sec);
extern int prop_ta_device_get_power_limit(struct prop_ta_classdev *ta, u32 *mw);
extern int prop_ta_device_get_max_power_duration(struct prop_ta_classdev *ta, u32 *sec);

#endif /* PROP_TA_CLASS_H */
