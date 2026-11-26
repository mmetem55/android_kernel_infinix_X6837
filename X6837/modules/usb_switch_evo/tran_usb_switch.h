/* SPDX-License-Identifier: GPL-2.0 */
/*
 * "usb_switch" power supply private data (Transsion RFC adapter detection).
 *
 * Reconstructed from usb_switch_evo.ko.  mtk_charger_framework reads
 * rfc_dcp_ta through the power supply drvdata.
 */

#ifndef TRAN_USB_SWITCH_H
#define TRAN_USB_SWITCH_H

#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

struct tran_usb_switch {
	struct device *dev;
	struct work_struct rfc_work;
	struct power_supply *psy;
	struct power_supply_desc psy_desc;
	struct power_supply_config psy_cfg;
	struct power_supply *chg_psy;
	struct notifier_block psy_nb;
	bool chg_in;		/* a DCP cable is plugged */
	bool pc_usb;		/* SDP/CDP host port: plain USB, not mains */
	struct mutex pinctl_lock;
	bool rfc_dcp_ta;	/* the DCP adapter answered the RFC handshake */
	bool rfc_detected;	/* detection finished for this plug */
	bool unknown_ta;	/* non-standard 2A charger seen */
	int rfc_online;
	int bootmode;
	int boottype;
};

#endif /* TRAN_USB_SWITCH_H */
