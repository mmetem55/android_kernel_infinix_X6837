// SPDX-License-Identifier: GPL-2.0
/*
 * /proc/tkv_recovery: boot-time key/value store handed over by the bootloader.
 *
 * The bootloader passes the physical address of a 32 KiB blob of
 * "key=value\0" pairs on the kernel command line ("tkv=<addr>"). The blob is
 * copied at init and exposed through /proc/tkv_recovery; writing a number to the file
 * updates g_tkv_recovery (LCM inversion flag).
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define TKV_SIZE		0x8000
#define TKV_MAX_FIELD		0x5b
#define TKV_WRITE_MAX		0x40
#define TKV_CMDLINE_SIZE	0x800

static char __tkv_cmdline[TKV_CMDLINE_SIZE];
static phys_addr_t g_tkv_recovery_base;
static void __iomem *tkv_base;
static char tkv_recovery_value[TKV_SIZE];
int g_tkv_recovery;

static char *tkv_recovery_get_cmd(void)
{
	struct device_node *node;
	const char *bootargs;

	if (__tkv_cmdline[0] == '\0') {
		node = of_find_node_opts_by_path("/chosen", NULL);
		if (!node) {
			pr_info("%s: failed to get /chosen \n", __func__);
			return __tkv_cmdline;
		}

		bootargs = of_get_property(node, "bootargs", NULL);
		if (!bootargs) {
			pr_info("%s: failed to get bootargs\n", __func__);
			return __tkv_cmdline;
		}

		strcpy(__tkv_cmdline, bootargs);
		pr_info("%s: bootargs: %s\n", __func__, bootargs);
	}

	return __tkv_cmdline;
}

static int get_tkv_recovery_base(void)
{
	char *p;

	tkv_recovery_get_cmd();
	p = strstr(__tkv_cmdline, "tkv=");
	if (!p)
		return -1;

	g_tkv_recovery_base = simple_strtoull(p + 4, NULL, 10);
	pr_info("g_tkv_recovery_base =%pa \n", &g_tkv_recovery_base);

	return 0;
}

static int tkv_recovery_proc_show(struct seq_file *m, void *v)
{
	char key[TKV_MAX_FIELD + 2];
	char val[TKV_MAX_FIELD + 2];
	const char *s = tkv_recovery_value;

	while (s < tkv_recovery_value + sizeof(tkv_recovery_value) && *s) {
		size_t len = strlen(s);
		const char *eq = strchr(s, '=');
		size_t klen = eq ? eq - s : 0;
		size_t vlen = eq ? len - klen - 1 : 0;

		if (klen - 1 < TKV_MAX_FIELD && vlen - 1 < TKV_MAX_FIELD) {
			memcpy(key, s, klen);
			key[klen] = '\0';
			memcpy(val, eq + 1, vlen);
			val[vlen] = '\0';
			pr_info("tkv_recovery proc [%s]: [%s]\n", key, val);
			/* the build fingerprint is not exported */
			if (strcmp(key, "ro.bootimage.build.fingerprint"))
				seq_printf(m, "%s=%s\n", key, val);
		} else {
			pr_info("k/v pair corrupted.\n");
		}
		s += len + 1;
	}

	return 0;
}

static int tkv_recovery_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, tkv_recovery_proc_show, NULL);
}

static ssize_t tkv_recovery_proc_write(struct file *file, const char __user *buf,
			     size_t count, loff_t *ppos)
{
	char tmp[TKV_WRITE_MAX] = {};
	unsigned long long val;
	int ret;

	if (count >= TKV_WRITE_MAX)
		return -EINVAL;

	if (copy_from_user(tmp, buf, count))
		return -EFAULT;
	tmp[count] = '\0';

	ret = kstrtoull(tmp, 10, &val);
	if (ret < 0)
		return ret;

	g_tkv_recovery = val;
	pr_err("write lcm invertion to %d\n", g_tkv_recovery);

	return count;
}

static const struct proc_ops tkv_recovery_proc_fops = {
	.proc_open	= tkv_recovery_proc_open,
	.proc_read	= seq_read,
	.proc_write	= tkv_recovery_proc_write,
	.proc_lseek	= seq_lseek,
	.proc_release	= single_release,
};

static int __init tkv_recovery_init(void)
{
	struct proc_dir_entry *entry;

	if (get_tkv_recovery_base() < 0)
		pr_info("get_tkv_recovery_base fail\n");

	tkv_base = ioremap_cache(g_tkv_recovery_base, TKV_SIZE);
	pr_info("tkv_base =0x%lx\n", *(unsigned long *)tkv_base);
	memcpy(tkv_recovery_value, (const void *)tkv_base, TKV_SIZE);
	pr_info("tkv_value=%s tkv_base=%s\n", tkv_recovery_value, (char *)tkv_base);

	pr_info("create /proc/tkv_recovery\n");
	entry = proc_create("tkv_recovery", 0, NULL, &tkv_recovery_proc_fops);
	if (entry)
		pr_err(" OK\n");
	else
		pr_err(" Fail\n");

	return 0;
}

static void __exit tkv_recovery_exit(void)
{
}

module_init(tkv_recovery_init);
module_exit(tkv_recovery_exit);
MODULE_LICENSE("GPL");
