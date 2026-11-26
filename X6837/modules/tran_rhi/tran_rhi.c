// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion ROM health information (tran_rhi).
 *
 * Userspace pushes the storage health counters (eMMC/UFS) with
 * /proc/tran_healthinfo/healthinfo_update_byuserspace as "key=value" text,
 * and they are shown in healthinfo_show / healthinfo_upload.
 */
#define pr_fmt(fmt) fmt
#include <linux/module.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>

#define TRAN_RHI_TAG "[tran_rhi]"

/* layout matches the vendor .bss: 0x150 bytes cleared in module init */
struct tran_rhi_info {
	int writen_data;
	int read_data;
	int runtime_bb;
	int init_bb;
	int lvdf_3v3;
	int lvdf_1v8;
	int ecc_error;
	int mdata_corrupt;
	int lvdf_count;
	int flash_data;
	int power_count;
	int raw_card_cap;
	int cumulative_init;
	int read_reclaim;
	int rd_reclaim_slc;
	int rd_reclaim_tlc;
	int remain_sb;
	int power_loss;
	int max_erase_slc;
	int min_erase_slc;
	int avg_erase_slc;
	int total_reserved_slc;
	int max_erase_mlc;
	int min_erase_mlc;
	int avg_erase_mlc;
	int total_reserved_mlc;
	int max_erase_tlc;
	int min_erase_tlc;
	int avg_erase_tlc;
	int total_erase_tlc;
	int vdt_drop;
	int ffu_pass_cnt;
	int ffu_fail_cnt;
	int sram_fail_count;
	int waf;
	int total_reserved_tlc;
	int runtime_bb_erase_fail_count;
	int runtime_bb_program_fail_count;
	int runtime_bb_read_fail_count;
	int total_initialization_count;
	int max_nand_temperature;
	int min_nand_temperature;
	int current_temperature_nand_ce0;
	int sudden_power_loss_recovery_success_count;
	int read_retry_fail_count_slc;
	int read_retry_fail_count_tlc;
	int read_retry_success_count_slc;
	int read_retry_success_count_tlc;
	int hid_enable_count;
	int dirty_state;
	int spl_rec_with_rebuild;
	int spl_rec_without_rebuild;
	int read_retry_count;
	int slc_used_life;
	int tlc_used_life;
	int sb_num_slc;
	int sb_num_tlc;
	int flash_type;		/* 1 = eMMC, otherwise UFS */
	char flash_id[0x30];
	char fw_rev[0x20];
	int lifea;
	int lifeb;
	int pre_eol;
	int uecc_error;
	int total_data_gc_count;
	int user_write_times;
};

static struct tran_rhi_info health_info;
static struct proc_dir_entry *health_info_entry;

int get_total_gc_count(void)
{
	return health_info.total_data_gc_count;
}
EXPORT_SYMBOL(get_total_gc_count);

int get_rom_life_time(void)
{
	return max(health_info.lifea, health_info.lifeb);
}
EXPORT_SYMBOL(get_rom_life_time);

int get_rom_avg_erase_tlc(void)
{
	return health_info.avg_erase_tlc;
}
EXPORT_SYMBOL(get_rom_avg_erase_tlc);

#define RHI_KEY(k, f) { k "=", sizeof(k), &health_info.f }

struct rhi_key {
	const char *key;
	size_t keylen;		/* strlen(key) + 1 including '=' */
	int *val;
};

/* The first matching substring wins, order is significant. */
static const struct rhi_key rhi_keys_a[] = {
	RHI_KEY("writen_data", writen_data),
	RHI_KEY("read_data", read_data),
	RHI_KEY("runtime_bb", runtime_bb),
	RHI_KEY("init_bb", init_bb),
	RHI_KEY("lvdf_3v3", lvdf_3v3),
	RHI_KEY("lvdf_1v8", lvdf_1v8),
	RHI_KEY("ecc_error", ecc_error),
	RHI_KEY("mdata_corrupt", mdata_corrupt),
	RHI_KEY("lvdf_count", lvdf_count),
	RHI_KEY("flash_data", flash_data),
	RHI_KEY("power_count", power_count),
	RHI_KEY("raw_card_cap", raw_card_cap),
	RHI_KEY("cumulative_init", cumulative_init),
	RHI_KEY("read_reclaim", read_reclaim),
	RHI_KEY("rd_reclaim_slc", rd_reclaim_slc),
	RHI_KEY("rd_reclaim_tlc", rd_reclaim_tlc),
	RHI_KEY("remain_sb", remain_sb),
	RHI_KEY("power_loss", power_loss),
	RHI_KEY("max_erase_slc", max_erase_slc),
	RHI_KEY("min_erase_slc", min_erase_slc),
	RHI_KEY("avg_erase_slc", avg_erase_slc),
	RHI_KEY("total_reserved_slc", total_reserved_slc),
	RHI_KEY("max_erase_mlc", max_erase_mlc),
	RHI_KEY("min_erase_mlc", min_erase_mlc),
	RHI_KEY("avg_erase_mlc", avg_erase_mlc),
	RHI_KEY("total_reserved_mlc", total_reserved_mlc),
	RHI_KEY("max_erase_tlc", max_erase_tlc),
	RHI_KEY("min_erase_tlc", min_erase_tlc),
	RHI_KEY("avg_erase_tlc", avg_erase_tlc),
	RHI_KEY("total_erase_tlc", total_erase_tlc),
	RHI_KEY("VDT_drop", vdt_drop),
	RHI_KEY("ffu_pass_cnt", ffu_pass_cnt),
	RHI_KEY("ffu_fail_cnt", ffu_fail_cnt),
	RHI_KEY("flash_type", flash_type),
};

/* checked after FlashID=/FwRev= */
static const struct rhi_key rhi_keys_b[] = {
	RHI_KEY("lifea", lifea),
	RHI_KEY("lifeb", lifeb),
	RHI_KEY("pre_eol", pre_eol),
	RHI_KEY("uecc_error", uecc_error),
	RHI_KEY("waf", waf),
	RHI_KEY("sram_fail_count", sram_fail_count),
	RHI_KEY("total_reserved_tlc", total_reserved_tlc),
	RHI_KEY("runtime_bb_erase_fail_count", runtime_bb_erase_fail_count),
	RHI_KEY("runtime_bb_program_fail_count", runtime_bb_program_fail_count),
	RHI_KEY("runtime_bb_read_fail_count", runtime_bb_read_fail_count),
	RHI_KEY("total_initialization_count", total_initialization_count),
	RHI_KEY("max_NAND_temperature", max_nand_temperature),
	RHI_KEY("min_NAND_temperature", min_nand_temperature),
	RHI_KEY("current_temperature_NAND_CE0", current_temperature_nand_ce0),
	RHI_KEY("sudden_power_loss_recovery_success_count",
		sudden_power_loss_recovery_success_count),
	RHI_KEY("read_retry_fail_count_slc", read_retry_fail_count_slc),
	RHI_KEY("read_retry_fail_count_tlc", read_retry_fail_count_tlc),
	RHI_KEY("read_retry_success_count_slc", read_retry_success_count_slc),
	RHI_KEY("read_retry_success_count_tlc", read_retry_success_count_tlc),
	RHI_KEY("HID_enable_count", hid_enable_count),
	RHI_KEY("Dirty_state", dirty_state),
	RHI_KEY("Sudden_PowerLoss_Rec_with_rebuild", spl_rec_with_rebuild),
	RHI_KEY("Sudden_PowerLoss_Rec_without_rebuild", spl_rec_without_rebuild),
	RHI_KEY("Read_retry_count", read_retry_count),
	RHI_KEY("SLC_USED_Life", slc_used_life),
	RHI_KEY("TLC_USED_Life", tlc_used_life),
	RHI_KEY("sb_num_slc", sb_num_slc),
	RHI_KEY("sb_num_tlc", sb_num_tlc),
	RHI_KEY("total_data_gc_count", total_data_gc_count),
};

static const struct rhi_key *rhi_find(const struct rhi_key *tbl, int n,
				      const char *buf)
{
	int i;

	for (i = 0; i < n; i++)
		if (strstr(buf, tbl[i].key))
			return &tbl[i];
	return NULL;
}

static void rhi_set(const char *buf, const struct rhi_key *k)
{
	/* a malformed value leaves the old one untouched, like the vendor code */
	if (kstrtoint(buf + k->keylen, 10, k->val))
		return;
}

static ssize_t healthinfo_update_byuserspace_write(struct file *file,
		const char __user *ubuf, size_t count, loff_t *ppos)
{
	const struct rhi_key *k;
	char *buf;

	buf = kmalloc(count + 1, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (copy_from_user(buf, ubuf, count)) {
		count = -EFAULT;
		goto out;
	}

	k = rhi_find(rhi_keys_a, ARRAY_SIZE(rhi_keys_a), buf);
	if (k) {
		rhi_set(buf, k);
	} else if (strstr(buf, "FlashID=")) {
		memcpy(health_info.flash_id, strchr(buf, '=') + 1, count - 8);
	} else if (strstr(buf, "FwRev=")) {
		memcpy(health_info.fw_rev, strchr(buf, '=') + 1, count - 6);
	} else {
		k = rhi_find(rhi_keys_b, ARRAY_SIZE(rhi_keys_b), buf);
		if (k)
			rhi_set(buf, k);
	}

	health_info.user_write_times++;
	pr_err(TRAN_RHI_TAG ":userspace write:%s", buf);
out:
	kfree(buf);
	return count;
}

static int healthinfo_upload(struct seq_file *m, void *v)
{
	struct tran_rhi_info *h = &health_info;

	seq_printf(m, "%d,", h->writen_data);
	seq_printf(m, "%d,", h->read_data);
	seq_printf(m, "%d,", h->flash_data);
	seq_printf(m, "%d,", h->runtime_bb);
	seq_printf(m, "%d,", h->init_bb);
	seq_printf(m, "%d,", h->lvdf_3v3);
	seq_printf(m, "%d,", h->lvdf_1v8);
	seq_printf(m, "%d,", h->lvdf_count);
	seq_printf(m, "%d,", h->power_loss);
	seq_printf(m, "%d,", h->power_count ? h->power_count : h->cumulative_init);
	seq_printf(m, "%d,", h->uecc_error);
	seq_printf(m, "%d,", h->mdata_corrupt);
	seq_printf(m, "%d,", h->read_reclaim);
	seq_printf(m, "%d,", h->rd_reclaim_slc);
	seq_printf(m, "%d,", h->rd_reclaim_tlc);
	seq_printf(m, "%d,", h->max_erase_slc);
	seq_printf(m, "%d,", h->min_erase_slc);
	seq_printf(m, "%d,", h->avg_erase_slc);
	seq_printf(m, "%d,", h->max_erase_mlc);
	seq_printf(m, "%d,", h->min_erase_mlc);
	seq_printf(m, "%d,", h->avg_erase_mlc);
	seq_printf(m, "%d,", h->max_erase_tlc);
	seq_printf(m, "%d,", h->min_erase_tlc);
	seq_printf(m, "%d,", h->avg_erase_tlc);
	seq_printf(m, "%d,", h->remain_sb);
	seq_printf(m, "%d,", h->total_reserved_slc);
	seq_printf(m, "%d,", h->total_reserved_mlc);
	seq_printf(m, "%d,", h->ffu_pass_cnt);
	seq_printf(m, "%d,", h->ffu_fail_cnt);
	seq_printf(m, "%d,", h->waf);
	seq_printf(m, "%d,", h->total_reserved_tlc);
	seq_printf(m, "%d,", h->sram_fail_count);
	seq_printf(m, "%d,", h->runtime_bb_erase_fail_count);
	seq_printf(m, "%d,", h->runtime_bb_program_fail_count);
	seq_printf(m, "%d,", h->runtime_bb_read_fail_count);
	seq_printf(m, "%d,", h->total_initialization_count);
	seq_printf(m, "%d,", h->max_nand_temperature);
	seq_printf(m, "%d,", h->min_nand_temperature);
	seq_printf(m, "%d,", h->current_temperature_nand_ce0);
	seq_printf(m, "%d,", h->sudden_power_loss_recovery_success_count);
	seq_printf(m, "%d,", h->read_retry_fail_count_slc);
	seq_printf(m, "%d,", h->read_retry_fail_count_tlc);
	seq_printf(m, "%d,", h->read_retry_success_count_slc);
	seq_printf(m, "%d,", h->read_retry_success_count_tlc);
	seq_printf(m, "%d,", h->hid_enable_count);
	seq_printf(m, "%d,", h->dirty_state);
	seq_printf(m, "%d,", h->spl_rec_with_rebuild);
	seq_printf(m, "%d,", h->spl_rec_without_rebuild);
	seq_printf(m, "%d,", h->read_retry_count);
	seq_printf(m, "%d,", h->slc_used_life);
	seq_printf(m, "%d,", h->tlc_used_life);
	seq_printf(m, "%d,", h->sb_num_slc);
	seq_printf(m, "%d", h->sb_num_tlc);
	return 0;
}

static int proc_healthinfo_upload_open(struct inode *inode, struct file *file)
{
	return single_open(file, healthinfo_upload, NULL);
}

static int healthinfo_show(struct seq_file *m, void *v)
{
	struct tran_rhi_info *h = &health_info;

	pr_err(TRAN_RHI_TAG ":show_from_userspace(get %d times from userspace)",
		h->user_write_times);
	seq_printf(m, "flash_type=%s\n", h->flash_type == 1 ? "EMMC" : "UFS");
	seq_printf(m, "FlashID=%s\n", h->flash_id);
	seq_printf(m, "FwRev=%s\n", h->fw_rev);
	seq_printf(m, "lifetime=%d\n", max(h->lifea, h->lifeb));
	seq_printf(m, "life_a=%d\n", h->lifea);
	seq_printf(m, "life_b=%d\n", h->lifeb);
	seq_printf(m, "pre_eol=%d\n", h->pre_eol);
	seq_printf(m, "writen_data=%d\n", h->writen_data);
	seq_printf(m, "read_data=%d\n", h->read_data);
	seq_printf(m, "runtime_bb=%d\n", h->runtime_bb);
	seq_printf(m, "init_bb=%d\n", h->init_bb);
	seq_printf(m, "lvdf_3v3=%d\n", h->lvdf_3v3);
	seq_printf(m, "lvdf_1v8=%d\n", h->lvdf_1v8);
	seq_printf(m, "ecc_error=%d\n", h->ecc_error);
	seq_printf(m, "uecc_error=%d\n", h->uecc_error);
	seq_printf(m, "mdata_corrupt=%d\n", h->mdata_corrupt);
	seq_printf(m, "lvdf_count=%d\n", h->lvdf_count);
	seq_printf(m, "flash_data=%d\n", h->flash_data);
	seq_printf(m, "power_count=%d\n", h->power_count);
	seq_printf(m, "raw_card_cap=%d\n", h->raw_card_cap);
	seq_printf(m, "cumulative_init=%d\n", h->cumulative_init);
	seq_printf(m, "read_reclaim=%d\n", h->read_reclaim);
	seq_printf(m, "rd_reclaim_slc=%d\n", h->rd_reclaim_slc);
	seq_printf(m, "rd_reclaim_tlc=%d\n", h->rd_reclaim_tlc);
	seq_printf(m, "remain_sb=%d\n", h->remain_sb);
	seq_printf(m, "power_loss=%d\n", h->power_loss);
	seq_printf(m, "max_erase_slc=%d\n", h->max_erase_slc);
	seq_printf(m, "min_erase_slc=%d\n", h->min_erase_slc);
	seq_printf(m, "avg_erase_slc=%d\n", h->avg_erase_slc);
	seq_printf(m, "total_reserved_slc=%d\n", h->total_reserved_slc);
	seq_printf(m, "max_erase_mlc=%d\n", h->max_erase_mlc);
	seq_printf(m, "min_erase_mlc=%d\n", h->min_erase_mlc);
	seq_printf(m, "avg_erase_mlc=%d\n", h->avg_erase_mlc);
	seq_printf(m, "total_reserved_mlc=%d\n", h->total_reserved_mlc);
	seq_printf(m, "min_erase_tlc=%d\n", h->min_erase_tlc);
	seq_printf(m, "max_erase_tlc=%d\n", h->max_erase_tlc);
	seq_printf(m, "avg_erase_tlc=%d\n", h->avg_erase_tlc);
	seq_printf(m, "ffu_pass_cnt=%d\n", h->ffu_pass_cnt);
	seq_printf(m, "ffu_fail_cnt=%d\n", h->ffu_fail_cnt);
	seq_printf(m, "waf=%d\n", h->waf);
	seq_printf(m, "total_reserved_tlc=%d\n", h->total_reserved_tlc);
	seq_printf(m, "sram_fail_count=%d\n", h->sram_fail_count);
	seq_printf(m, "runtime_bb_erase_fail_count=%d\n", h->runtime_bb_erase_fail_count);
	seq_printf(m, "runtime_bb_program_fail_count=%d\n", h->runtime_bb_program_fail_count);
	seq_printf(m, "runtime_bb_read_fail_count=%d\n", h->runtime_bb_read_fail_count);
	seq_printf(m, "total_initialization_count=%d\n", h->total_initialization_count);
	seq_printf(m, "max_NAND_temperature=%d\n", h->max_nand_temperature);
	seq_printf(m, "min_NAND_temperature=%d\n", h->min_nand_temperature);
	seq_printf(m, "current_temperature_NAND_CE0=%d\n", h->current_temperature_nand_ce0);
	seq_printf(m, "sudden_power_loss_recovery_success_count=%d\n",
		   h->sudden_power_loss_recovery_success_count);
	seq_printf(m, "read_retry_fail_count_slc=%d\n", h->read_retry_fail_count_slc);
	seq_printf(m, "read_retry_fail_count_tlc=%d\n", h->read_retry_fail_count_tlc);
	seq_printf(m, "read_retry_success_count_slc=%d\n", h->read_retry_success_count_slc);
	seq_printf(m, "read_retry_success_count_tlc=%d\n", h->read_retry_success_count_tlc);
	seq_printf(m, "HID_enable_count=%d\n", h->hid_enable_count);
	seq_printf(m, "Dirty_state=%d\n", h->dirty_state);
	seq_printf(m, "Sudden_PowerLoss_Rec_with_rebuild=%d\n", h->spl_rec_with_rebuild);
	seq_printf(m, "Sudden_PowerLoss_Rec_without_rebuild=%d\n", h->spl_rec_without_rebuild);
	seq_printf(m, "Read_retry_count=%d\n", h->read_retry_count);
	seq_printf(m, "SLC_USED_Life=%d\n", h->slc_used_life);
	seq_printf(m, "TLC_USED_Life=%d\n", h->tlc_used_life);
	seq_printf(m, "sb_num_slc=%d\n", h->sb_num_slc);
	seq_printf(m, "sb_num_tlc=%d\n", h->sb_num_tlc);
	seq_printf(m, "total_data_gc_count=%d\n", h->total_data_gc_count);
	return 0;
}

static int healthinfo_show_open(struct inode *inode, struct file *file)
{
	return single_open(file, healthinfo_show, NULL);
}

static const struct proc_ops proc_healthinfo_fops = {
	.proc_open = healthinfo_show_open,
	.proc_read = seq_read,
};

static const struct proc_ops proc_healthinfo_upload = {
	.proc_open = proc_healthinfo_upload_open,
	.proc_read = seq_read,
};

static const struct proc_ops healthinfo_update_byuserspace = {
	.proc_write = healthinfo_update_byuserspace_write,
};

static int __init tran_rhi_init(void)
{
	pr_err(TRAN_RHI_TAG ":create");
	health_info_entry = proc_mkdir("tran_healthinfo", NULL);
	if (!health_info_entry) {
		pr_err(TRAN_RHI_TAG "Error: Could not initialize /proc/%s\n",
			"tran_healthinfo");
		return -ENOMEM;
	}
	proc_create("healthinfo_show", 0444, health_info_entry,
		    &proc_healthinfo_fops);
	proc_create("healthinfo_upload", 0444, health_info_entry,
		    &proc_healthinfo_upload);
	proc_create("healthinfo_update_byuserspace", 0xfff, health_info_entry,
		    &healthinfo_update_byuserspace);
	memset(&health_info, 0, sizeof(health_info));
	return 0;
}

static void __exit tran_rhi_exit(void)
{
	pr_err(TRAN_RHI_TAG ":delete");
	remove_proc_entry("healthinfo_show", health_info_entry);
	remove_proc_entry("healthinfo_upload", health_info_entry);
	remove_proc_entry("healthinfo_update_byuserspace", health_info_entry);
	proc_remove(health_info_entry);
}

module_init(tran_rhi_init);
module_exit(tran_rhi_exit);
MODULE_LICENSE("GPL");
