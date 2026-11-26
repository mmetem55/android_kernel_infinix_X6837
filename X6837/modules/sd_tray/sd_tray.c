// SPDX-License-Identifier: GPL-2.0
/*
 * sd_tray module: reports whether the SD card tray is inserted via
 * /proc/sd_tray. The status is pushed by the platform (GPIO/pmic) driver
 * through tran_get_sd_tray_insert_status().
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>

static unsigned int tran_sd_tray_insert_status;

void tran_get_sd_tray_insert_status(bool status)
{
	tran_sd_tray_insert_status = status;
}
EXPORT_SYMBOL(tran_get_sd_tray_insert_status);

static int sd_tray_proc_show(struct seq_file *m, void *v)
{
	seq_printf(m, "sd_tray insert:%u\n", tran_sd_tray_insert_status);
	return 0;
}

static int sd_tray_proc_open(struct inode *inode, struct file *file)
{
	return single_open(file, sd_tray_proc_show, NULL);
}

static const struct proc_ops sd_tray_proc_fops = {
	.proc_open = sd_tray_proc_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static int __init sd_tray_init(void)
{
	proc_create("sd_tray", 0, NULL, &sd_tray_proc_fops);
	return 0;
}

static void __exit sd_tray_exit(void)
{
}

module_init(sd_tray_init);
module_exit(sd_tray_exit);
MODULE_DESCRIPTION("sd_tray module");
MODULE_LICENSE("GPL");
