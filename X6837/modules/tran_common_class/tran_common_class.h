/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion common class device ("tran_class").
 *
 * Reconstructed from tran_common_class.ko (author: shaoan zhu, Transsion).
 * It is a copy of the MediaTek charger_class skeleton: a class, a device
 * with a get/set property op pair and a per-device SRCU notifier chain.
 */

#ifndef TRAN_COMMON_CLASS_H
#define TRAN_COMMON_CLASS_H

#include <linux/device.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/srcu.h>

/*
 * Property ids seen in the binaries.  Only the ones that tran_common_class,
 * tran_chg and the smart-charging / pid_chg_algo users touch are known; the
 * names are inferred from the way they are used.
 */
enum tran_common_prop {
	TRAN_PROP_WD_CMD = 1,		/* store of the "tran_wd_cmd" attribute */
	TRAN_PROP_SC_CHG_CURRENT = 8,	/* smart_charging: current ceiling (uA) */
	TRAN_PROP_PID_ICHG = 0x1a,	/* pid_chg_algo: current set by tran_chg */
};

union com_propval {
	int intval;
	const char *strval;
};

struct tran_properties {
	const char *alias_name;
};

struct tran_device;

struct tran_ops {
	int (*set_prop)(struct tran_device *dev, enum tran_common_prop prop,
			const union com_propval *val);
	int (*get_prop)(struct tran_device *dev, enum tran_common_prop prop,
			union com_propval *val);
};

struct tran_device {
	struct tran_properties props;
	const struct tran_ops *ops;
	struct mutex ops_lock;
	struct device dev;
	struct srcu_notifier_head evt_nh;
};

#define to_tran_device(obj) container_of(obj, struct tran_device, dev)

static inline void *tran_get_data(struct tran_device *tran_dev)
{
	return dev_get_drvdata(&tran_dev->dev);
}

extern struct tran_device *tran_device_register(const char *name,
	struct device *parent, void *devdata, const struct tran_ops *ops,
	const struct tran_properties *props);
extern void tran_device_unregister(struct tran_device *tran_dev);
extern struct tran_device *tran_get_by_name(const char *name);
extern int tran_dev_set_prop(struct tran_device *tran_dev,
			     enum tran_common_prop prop,
			     const union com_propval *val);
extern int tran_dev_get_prop(struct tran_device *tran_dev,
			     enum tran_common_prop prop,
			     union com_propval *val);
extern int register_tran_device_notifier(struct tran_device *tran_dev,
					 struct notifier_block *nb);
extern int unregister_tran_device_notifier(struct tran_device *tran_dev,
					   struct notifier_block *nb);

#endif /* TRAN_COMMON_CLASS_H */
