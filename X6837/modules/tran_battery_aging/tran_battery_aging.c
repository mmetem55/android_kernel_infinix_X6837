// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion battery aging estimation (tran,chg_aging).
 *
 * Reconstructed from tran_battery_aging.ko.  battery_fg_aging() is fed with
 * the battery temperature, the UI state of charge and the fuel gauge coulomb
 * counter by the battery driver; the results are reported to user space as
 * kobject uevents (BAT_AGING / BAT_ESTIMATE / BAT_CALCULATE / BAT_PLUG_RESET)
 * and through the AGING_* sysfs nodes.
 */

#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#include "battery_aging_list.h"
#include "tran_chg.h"

static int TRAN_AGING_LOG = 1;

#define TRAN_LOW_SOC		10
#define TRAN_ESTIMATE_SOC	60

static int tran_last_fg;
static int upload_fg;
static int fg_large;
static struct platform_device *pdev;
static int add_soc;
static int g_tran_estimate_total_fg;
static int start_soc;
static int g_tran_chr_type;
static int g_tran_estimate_last_fg;
static int g_tran_addtion_time;
static int upload_reset;
static int upload_calculate;
static int g_tran_aging_rate = 1000;
static int last_soc = -1;

/* never written in the binary, so battery_aging_module always resolves to 0 */
static unsigned int aging_bat_id = -1;
static int battery_aging_module = -1;

static void tran_aging_uevent(int i, char *env)
{
	char *envp[2] = { env, NULL };
	int ret;

	if (TRAN_AGING_LOG > 1)
		pr_notice("aging_uevent !!!i=%d env = %s \n", i, env);
	ret = kobject_uevent_env(&pdev->dev.kobj, KOBJ_CHANGE, envp);
	if (ret != 0 && TRAN_AGING_LOG > 1)
		pr_notice("aging_uevent: kobject_uevent_fail, ret=%d", ret);
}

void battery_fg_aging(int tmp, int soc, int fg)
{
	int diff, expect;

	g_tran_aging_rate = 0;

	diff = tran_last_fg - fg;
	if (diff > 0) {
		upload_fg = diff;
		if (TRAN_AGING_LOG > 1)
			pr_notice("phone_master fg:for test upload_fg = %d\n",
				  upload_fg);
		if (upload_fg < 0x1389) {
			tran_aging_uevent(0, "BAT_AGING=1");
		} else {
			fg_large = 1;
			if (TRAN_AGING_LOG > 1)
				pr_notice("phone_master fg:upload_fg is too large!!!fg_large = %d\n",
					  1);
		}
	}
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master testing ! upload_fg=%d \n", upload_fg);

	tran_last_fg = fg;

	if (add_soc + soc < 0x47) {
		if (TRAN_AGING_LOG > 1)
			pr_notice("phone_master soc is too low ! soc= %d,add_soc = %d  TRAN_LOW_SOC = %d ,TRAN_ESTIMATE_SOC = %d \n",
				  soc, add_soc, TRAN_LOW_SOC, TRAN_ESTIMATE_SOC);
		return;
	}
	if ((unsigned int)(tmp - 20) > 35) {
		g_tran_estimate_total_fg = 0;
		add_soc = 0;
		start_soc = 0;
		if (TRAN_AGING_LOG > 1)
			pr_notice("phone_master tmp is over value = %d !!! fg: g_tran_estimate_total_fg clear\n",
				  tmp);
		return;
	}
	if (g_tran_chr_type != 0) {
		g_tran_estimate_total_fg = 0;
		add_soc = 0;
		start_soc = 0;
		if (TRAN_AGING_LOG > 1)
			pr_notice("phone_master charging type = %d !!! fg: g_tran_estimate_total_fg clear\n",
				  g_tran_chr_type);
		return;
	}
	if ((unsigned int)(soc - 10) > 80) {
		g_tran_estimate_total_fg = 0;
		add_soc = 0;
		start_soc = 0;
		if (TRAN_AGING_LOG > 1)
			pr_notice("phone_master soc is %d not in range !!!  fg: g_tran_estimate_total_fg clear\n",
				  soc);
		return;
	}

	if (start_soc == 0)
		start_soc = soc;
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master start_soc = %d \n", start_soc);

	if (g_tran_estimate_last_fg - fg > 0 && soc < start_soc)
		g_tran_estimate_total_fg += g_tran_estimate_last_fg - fg;
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master fg:for test g_tran_estimate_total_fg = %d\n",
			  g_tran_estimate_total_fg);

	if (last_soc != -1 && last_soc - soc != 0 && soc <= last_soc &&
	    soc < start_soc)
		add_soc += last_soc - soc;
	g_tran_estimate_last_fg = fg;
	last_soc = soc;
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master fg: add_soc = %d\n", add_soc);

	if (add_soc < 0x3d)
		return;

	expect = (g_tran_qmax * 0x3d4) / 1000;
	g_tran_aging_rate = expect ? (g_tran_estimate_total_fg * 1000) / expect : 0;
	g_tran_aging_rate /= 6;
	if (TRAN_AGING_LOG > 0)
		pr_notice("phone_master ESTIMATE: g_tran_aging_rate = %d,tran_transition = %d,expect_capacity = %d\n",
			  g_tran_aging_rate, 6, expect);
	if (g_tran_aging_rate > 1000) {
		g_tran_aging_rate = 1000;
	} else if (g_tran_aging_rate < 0x3b7 && fg_large == 1) {
		g_tran_aging_rate += 0x14;
		if (TRAN_AGING_LOG > 1)
			pr_notice("phone_master compensation: g_tran_aging_rate = %d\n",
				  g_tran_aging_rate);
	}

	if (TRAN_AGING_LOG > 0)
		pr_notice("phone_master write_nvram: g_tran_estimate_total_fg= %d,g_tran_aging_rate = %d \n",
			  g_tran_estimate_total_fg, g_tran_aging_rate);
	tran_aging_uevent(1, "BAT_ESTIMATE=1");
	g_tran_estimate_total_fg = 0;
	add_soc = 0;
}
EXPORT_SYMBOL(battery_fg_aging);

/* ---------------------------------------------------------------------- */
/* sysfs                                                                   */
/* ---------------------------------------------------------------------- */

static ssize_t show_aging_fg(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master upload_fg = %d\n", upload_fg);
	return sprintf(buf, "%d\n", upload_fg);
}

static ssize_t show_estimate_rate(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master g_tran_aging_rate = %d\n",
			  g_tran_aging_rate);
	return sprintf(buf, "%d\n", g_tran_aging_rate);
}

static ssize_t show_plug_times(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	g_tran_addtion_time = saletoll_get_addtion_time();
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master g_tran_addtion_time = %d\n",
			  g_tran_addtion_time);
	return sprintf(buf, "%d\n", g_tran_addtion_time);
}

static ssize_t show_aging_calculate(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master upload_calculate = %d\n",
			  upload_calculate);
	return sprintf(buf, "%d\n", upload_calculate);
}

/*
 * AGING_CALCULATE: user space writes an index, the curve value at that index
 * is reported back.  Indices past the table extrapolate with 1 permille per
 * 5 steps.  (The vendor code trapped for an index of exactly 500.)
 */
static ssize_t store_aging_calculate(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	unsigned long long val = 0;
	unsigned int idx;
	int ret;

	upload_calculate = 0;
	if (!buf || !count)
		return count;

	if (TRAN_AGING_LOG > 1)
		pr_notice("store_aging_calculate  buf is %s\n", buf);
	if (kstrtoull(buf, 10, &val))
		val = 0;
	if ((long long)val < 0) {
		if (TRAN_AGING_LOG > 1)
			pr_notice("store_aging_calculate val is inavlid: %ld\n",
				  (long)val);
		val = 0;
	}
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master start aging_find_list\n");

	if ((unsigned int)battery_aging_module > 5)
		return count;

	idx = (unsigned int)val;
	if (idx < 500)
		ret = battery_aging_list[battery_aging_module][idx];
	else
		ret = battery_aging_list[battery_aging_module][499] -
		      (idx - 500) / 5;

	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master aging_find_list FORWARD !!! ret = %d\n",
			  ret);
	upload_calculate = ret;
	tran_aging_uevent(2, "BAT_CALCULATE=1");
	return count;
}

static ssize_t show_aging_reset(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master show_aging_reset = %d\n", upload_reset);
	return sprintf(buf, "%d\n", upload_reset);
}

/*
 * AGING_RESET: user space writes a curve value, the matching index is
 * reported back (-1 when no slot matches, 500 + 5 * distance when the value
 * is below the end of the curve).
 */
static ssize_t store_aging_reset(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	unsigned long long val = 0;
	unsigned int *list;
	unsigned int v;
	int front, mid, end, ret, tries;

	upload_reset = 0;
	if (!buf || !count)
		return count;

	if (TRAN_AGING_LOG > 1)
		pr_notice("store_aging_reset  buf is %s\n", buf);
	if (kstrtoull(buf, 10, &val))
		val = 0;
	if ((long long)val < 0) {
		if (TRAN_AGING_LOG > 1)
			pr_notice("store_aging_reset val is inavlid: %ld\n",
				  (long)val);
		val = 0;
	}
	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master start aging_find_list\n");

	if ((unsigned int)battery_aging_module > 5)
		return count;
	list = battery_aging_list[battery_aging_module];
	v = (unsigned int)val;

	if (list[499] < v || list[499] == v) {
		if (TRAN_AGING_LOG > 1) {
			pr_notice("phone_master aging_find_list REVERSE !!! 1111\n");
			pr_notice("phone_master start find_index\n");
		}
		/* binary search in the descending curve */
		front = 0;
		end = 499;
		mid = 249;
		ret = -1;
		for (tries = 500; tries > 0; tries--) {
			if (list[mid] > v)
				front = mid;
			else if (list[mid] < v)
				end = mid;

			mid = (front + end) / 2;
			if (TRAN_AGING_LOG > 1)
				pr_notice("phone_master start find_index front=%d,mid=%d,end=%d\n",
					  front, mid, end);

			if (list[mid] > v) {
				if (mid >= 499)
					break;
				if (list[mid + 1] < v) {
					ret = mid;
					break;
				}
			} else if (list[mid] == v) {
				ret = mid;
				break;
			}
			if (tries < 2 || end <= front)
				break;
		}
		if (TRAN_AGING_LOG > 1)
			pr_notice("phone_master aging_find_list REVERSE !!! 2222 %d\n",
				  ret);
	} else {
		ret = (list[499] - v) * 5 + 500;
	}

	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master aging_find_list REVERSE !!! ret = %d\n",
			  ret);
	upload_reset = ret;
	tran_aging_uevent(3, "BAT_PLUG_RESET=1");
	return count;
}

static DEVICE_ATTR(AGING_FG, 0444, show_aging_fg, NULL);
static DEVICE_ATTR(ESTIMATE_RATE, 0444, show_estimate_rate, NULL);
static DEVICE_ATTR(AGING_CALCULATE, 0664, show_aging_calculate,
		   store_aging_calculate);
static DEVICE_ATTR(AGING_RESET, 0664, show_aging_reset, store_aging_reset);
static DEVICE_ATTR(PLUG_TIMES, 0444, show_plug_times, NULL);

/* ---------------------------------------------------------------------- */
/* platform driver                                                         */
/* ---------------------------------------------------------------------- */

static int tran_aging_probe(struct platform_device *dev_pdev)
{
	struct device *dev;
	char name[32];
	int ret;

	if (TRAN_AGING_LOG > 1)
		pr_notice("phone_master ******** tran_aging_probe!! ********\n");

	pdev = dev_pdev;
	if (!dev_pdev) {
		if (TRAN_AGING_LOG > 0)
			pr_notice("phone_master tran_aging_probe devm_kzalloc fail !\n");
		return -ENOMEM;
	}
	dev = &dev_pdev->dev;

	device_create_file(dev, &dev_attr_AGING_FG);
	device_create_file(dev, &dev_attr_ESTIMATE_RATE);
	device_create_file(dev, &dev_attr_AGING_CALCULATE);
	device_create_file(dev, &dev_attr_AGING_RESET);
	device_create_file(dev, &dev_attr_PLUG_TIMES);

	if (aging_bat_id < 4) {
		snprintf(name, sizeof(name), "battery_aging_module%u",
			 aging_bat_id);
		ret = of_property_read_u32(dev->of_node, name,
					   &battery_aging_module);
		if (ret >= 0)
			goto done;
		battery_aging_module = 0;
		if (TRAN_AGING_LOG > 1)
			pr_notice("Get battery_aging_module failed\n");
	} else {
		battery_aging_module = 0;
		if (TRAN_AGING_LOG > 1)
			pr_notice("Get tran_aging_parse_dt default failed\n");
		return 0;
	}
done:
	if (TRAN_AGING_LOG > 1)
		pr_notice("Get battery_aging_module = %d\n", battery_aging_module);
	return 0;
}

static const struct of_device_id tran_chg_of_match[] = {
	{ .compatible = "tran,chg_aging" },
	{ }
};
MODULE_DEVICE_TABLE(of, tran_chg_of_match);

static struct platform_driver tran_aging_driver = {
	.probe = tran_aging_probe,
	.driver = {
		.name = "tran_battery_aging",
		.of_match_table = tran_chg_of_match,
	},
};

static int __init tran_aging_driver_init(void)
{
	int ret;

	ret = platform_driver_register(&tran_aging_driver);
	if (ret == 0) {
		if (TRAN_AGING_LOG > 1)
			pr_notice("phone_master [tran_aging_driver_init] done\n");
	} else if (TRAN_AGING_LOG > 1) {
		pr_notice("phone_master  failed to driver register\n");
	}
	return ret;
}

static void __exit tran_aging_driver_exit(void)
{
	platform_driver_unregister(&tran_aging_driver);
}

module_init(tran_aging_driver_init);
module_exit(tran_aging_driver_exit);

MODULE_LICENSE("GPL v2");
