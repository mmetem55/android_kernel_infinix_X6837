// SPDX-License-Identifier: GPL-2.0
#include <linux/device.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include "mtk_disp_notify.h"

static char *ufs_dev_name = "11270000.ufshci";
module_param(ufs_dev_name, charp, 0444);
MODULE_PARM_DESC(ufs_dev_name, "UFS host platform device name");
static int screen_on_khz = 192000;
module_param(screen_on_khz, int, 0644);
MODULE_PARM_DESC(screen_on_khz, "UFS min frequency (kHz) while the display is on; 0 = never pin");

static struct device *ufs_dev;
static struct dev_pm_qos_request min_req;
static bool req_active;
static struct notifier_block disp_nb;
static bool disp_registered;
static DEFINE_MUTEX(lock);

static void set_floor(bool on)
{
	mutex_lock(&lock);
	if (!ufs_dev || (on && !screen_on_khz))
		goto out;
	if (on && !req_active) {
		if (dev_pm_qos_add_request(ufs_dev, &min_req, DEV_PM_QOS_MIN_FREQUENCY, screen_on_khz) >= 0) {
			req_active = true;
			pr_info("X6837_ufs_screen: display on -> UFS floor %d kHz\n", screen_on_khz);
		} else {
			pr_warn("X6837_ufs_screen: PM QoS request failed\n");
		}
	} else if (!on && req_active) {
		dev_pm_qos_remove_request(&min_req);
		req_active = false;
		pr_info("X6837_ufs_screen: display off -> UFS scaling free\n");
	}
out:
	mutex_unlock(&lock);
}

static int disp_cb(struct notifier_block *nb, unsigned long event, void *v)
{
	int *blank = v;

	if (event != MTK_DISP_EVENT_BLANK || !blank)
		return NOTIFY_DONE;
	if (*blank == MTK_DISP_BLANK_UNBLANK)
		set_floor(true);
	else if (*blank == MTK_DISP_BLANK_POWERDOWN)
		set_floor(false);
	return NOTIFY_OK;
}

static int __init X6837_ufs_screen_init(void)
{
	ufs_dev = bus_find_device_by_name(&platform_bus_type, NULL, ufs_dev_name);
	if (!ufs_dev) {
		pr_warn("X6837_ufs_screen: %s not found, idle\n", ufs_dev_name);
		return 0;
	}
	set_floor(true);
	disp_nb.notifier_call = disp_cb;
	if (mtk_disp_notifier_register("X6837_ufs_screen", &disp_nb))
		pr_warn("X6837_ufs_screen: display notifier not available, floor stays pinned\n");
	else
		disp_registered = true;
	return 0;
}

static void __exit X6837_ufs_screen_exit(void)
{
	if (disp_registered)
		mtk_disp_notifier_unregister(&disp_nb);
	set_floor(false);
	if (ufs_dev)
		put_device(ufs_dev);
}

module_init(X6837_ufs_screen_init);
module_exit(X6837_ufs_screen_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Infinix X6837: pin UFS clock while the display is on, scale only while off");
