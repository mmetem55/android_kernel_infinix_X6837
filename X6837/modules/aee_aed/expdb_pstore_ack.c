// SPDX-License-Identifier: GPL-2.0
/*
 * Drops the stale pstore copy that the MediaTek LK keeps in the "expdb" partition after an exception and restores on every
 * boot. Only an expdb whose table names SYS_PSTORE_RAW (magic 0xaee0dead, name at 0x90) is touched; only that area is zeroed.
 */
#include <linux/blkdev.h>
#include <linux/fs.h>
#include <linux/highmem.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pagemap.h>
#include <linux/workqueue.h>

#define EXPDB_PATH		"/dev/block/by-name/expdb"
#define EXPDB_MAGIC		0xaee0dead
#define PSTORE_NAME_OFF		0x90
#define PSTORE_NAME		"SYS_PSTORE_RAW"
#define PSTORE_OFF_FIELD	0x78
#define PSTORE_SIZE_FIELD	0x7c
#define PSTORE_MAX_SIZE		(2U << 20)

#define ACK_POLL_MS		5000
#define ACK_MAX_TRIES		120	/* 10 minutes for /dev/block/by-name to appear */

static struct delayed_work expdb_ack_work;
static unsigned int ack_tries;
static bool ack_warned;

static u32 le32_at(const u8 *p)
{
	return p[0] | (p[1] << 8) | (p[2] << 16) | ((u32)p[3] << 24);
}

static bool page_is_zero(const void *p)
{
	const unsigned long *w = p;
	size_t i;

	for (i = 0; i < PAGE_SIZE / sizeof(*w); i++)
		if (w[i])
			return false;
	return true;
}

/* returns 0 when nothing (more) to do, -EAGAIN to retry later */
static int expdb_ack_once(void)
{
	struct file *bdev_file;
	struct block_device *bdev;
	struct address_space *mapping;
	struct page *page;
	u32 off, size, magic;
	void *va;
	pgoff_t idx;
	bool stale = false;
	int ret = 0;
	dev_t devt;
	u8 hdr[0x100];

	ret = lookup_bdev(EXPDB_PATH, &devt);
	if (ret) {
		if (ret != -ENOENT && !ack_warned) {
			ack_warned = true;
			pr_warn("expdb_ack: cannot resolve %s (%d)\n", EXPDB_PATH, ret);
		}
		return -EAGAIN;
	}

	bdev_file = bdev_file_open_by_dev(devt, BLK_OPEN_READ | BLK_OPEN_WRITE, THIS_MODULE, NULL);
	if (IS_ERR(bdev_file))
		return -EAGAIN;
	bdev = file_bdev(bdev_file);
	mapping = bdev_file->f_mapping;

	page = read_mapping_page(mapping, 0, NULL);
	if (IS_ERR(page)) {
		ret = -EAGAIN;
		goto out;
	}
	va = kmap_local_page(page);
	memcpy(hdr, va, sizeof(hdr));
	kunmap_local(va);
	put_page(page);

	magic = le32_at(hdr);
	off = le32_at(hdr + PSTORE_OFF_FIELD);
	size = le32_at(hdr + PSTORE_SIZE_FIELD);
	if (magic != EXPDB_MAGIC ||
	    strncmp((const char *)hdr + PSTORE_NAME_OFF, PSTORE_NAME, sizeof(PSTORE_NAME)) ||
	    !size || size > PSTORE_MAX_SIZE ||
	    (off & (SECTOR_SIZE - 1)) || (size & (SECTOR_SIZE - 1)) ||
	    off < PAGE_SIZE) {
		pr_info("expdb_ack: unexpected expdb layout (magic %08x off %x size %x), left alone\n",
			magic, off, size);
		ret = 0;
		goto out;
	}

	/* is there anything stale at all? */
	for (idx = off >> PAGE_SHIFT; idx < DIV_ROUND_UP(off + size, PAGE_SIZE); idx++) {
		page = read_mapping_page(mapping, idx, NULL);
		if (IS_ERR(page)) {
			ret = -EAGAIN;
			goto out;
		}
		va = kmap_local_page(page);
		if (!page_is_zero(va))
			stale = true;
		kunmap_local(va);
		put_page(page);
		if (stale)
			break;
	}
	if (!stale) {
		ret = 0;
		goto out;
	}

	ret = blkdev_issue_zeroout(bdev, off >> SECTOR_SHIFT, size >> SECTOR_SHIFT, GFP_KERNEL, 0);
	if (ret) {
		pr_err("expdb_ack: zeroing the stale pstore copy failed (%d)\n", ret);
		ret = 0; /* do not retry forever */
		goto out;
	}
	invalidate_bdev(bdev);
	pr_info("expdb_ack: dropped stale LK pstore copy (expdb 0x%x+0x%x)\n", off, size);
	ret = 0;
out:
	bdev_fput(bdev_file);
	return ret;
}

static void expdb_ack_fn(struct work_struct *work)
{
	if (expdb_ack_once() == -EAGAIN && ++ack_tries < ACK_MAX_TRIES)
		schedule_delayed_work(&expdb_ack_work, msecs_to_jiffies(ACK_POLL_MS));
}

int expdb_pstore_ack_init(void)
{
	INIT_DELAYED_WORK(&expdb_ack_work, expdb_ack_fn);
	schedule_delayed_work(&expdb_ack_work, msecs_to_jiffies(ACK_POLL_MS * 3));
	return 0;
}

void expdb_pstore_ack_exit(void)
{
	cancel_delayed_work_sync(&expdb_ack_work);
}
