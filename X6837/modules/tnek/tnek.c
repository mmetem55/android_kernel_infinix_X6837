// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion TNE kernel driver: a small queue of "TNE" events produced by
 * kernel code (tnek_caller_api) or by userspace (write to /dev/tnek) and
 * consumed by the native TNE daemon through read()/poll() on /dev/tnek.
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "tnek.h"

static LIST_HEAD(tne_queue);
static int tne_queue_len;
static DEFINE_SPINLOCK(tne_queue_lock);
static int tne_read_start;
static DECLARE_WAIT_QUEUE_HEAD(tne_pollwait);
static DECLARE_WAIT_QUEUE_HEAD(tne_readwait);

int tnek_get_tne_queue_len(void)
{
	unsigned long flags;
	int len;

	spin_lock_irqsave(&tne_queue_lock, flags);
	len = tne_queue_len;
	spin_unlock_irqrestore(&tne_queue_lock, flags);
	return len;
}
EXPORT_SYMBOL(tnek_get_tne_queue_len);

/* caller holds tne_queue_lock */
static struct tnek_api_list_node *tnek_pop_head_locked(const char *func)
{
	struct tnek_api_list_node *node;

	if (list_empty(&tne_queue))
		return NULL;

	node = list_first_entry(&tne_queue, struct tnek_api_list_node, list);
	if (!node) {
		printk("tnek: %s, Invalid tnek_api_list_node struct\n", func);
		return NULL;
	}
	list_del(&node->list);
	tne_queue_len--;
	return node;
}

struct tnek_api_list_node *tnek_get_node_from_list(void)
{
	struct tnek_api_list_node *node = NULL;
	unsigned long flags;

	spin_lock_irqsave(&tne_queue_lock, flags);
	if (tne_queue_len >= 1 && !list_empty(&tne_queue))
		node = tnek_pop_head_locked(__func__);
	spin_unlock_irqrestore(&tne_queue_lock, flags);
	return node;
}
EXPORT_SYMBOL(tnek_get_node_from_list);

void tnek_free_node(struct tnek_api_list_node *node)
{
	kfree(node);
}
EXPORT_SYMBOL(tnek_free_node);

static struct tnek_api_list_node *tnek_create_node(const char *tag, s64 type,
						   int pid, const char *desc)
{
	struct tnek_api_list_node *node;

	node = kzalloc(sizeof(*node), GFP_ATOMIC);
	if (!node) {
		printk("tnek: %s, kzalloc fail,return.", __func__);
		return NULL;
	}

	node->api.type = type;
	node->api.pid = pid;
	if (tag)
		strscpy(node->api.tag, tag, TNEK_TAG_LEN);
	else
		strscpy(node->api.tag, "K_Unknown", TNEK_TAG_LEN);
	if (desc)
		strscpy(node->api.desc, desc, TNEK_DESC_LEN);

	printk("tnek: %s, type:%lld, tag:%s.\n", __func__, node->api.type,
	       node->api.tag);
	return node;
}

static void tnek_wake_up_poll_and_read(void)
{
	tne_read_start = 1;
	wake_up_interruptible(&tne_pollwait);
	wake_up_interruptible(&tne_readwait);
}

static void tnek_queue_request(struct tnek_api_list_node *node)
{
	struct tnek_api_list_node *drop = NULL;
	unsigned long flags;

	spin_lock_irqsave(&tne_queue_lock, flags);
	if (tne_queue_len > 8) {
		printk("tnek: %s ,Current list is longer than %d, native tne may be blocked!!! skip first.\n",
		       __func__, TNEK_QUEUE_MAX);
		drop = tnek_pop_head_locked(__func__);
		if (tne_queue_len > 8)
			goto unlock;
	}
	list_add_tail(&node->list, &tne_queue);
	tne_queue_len++;
unlock:
	spin_unlock_irqrestore(&tne_queue_lock, flags);
	kfree(drop);
}

void tnek_caller_api(const char *tag, s64 type, int pid, const char *desc)
{
	struct tnek_api_list_node *node;

	node = tnek_create_node(tag, type, pid, desc);
	if (!node)
		return;

	tnek_queue_request(node);
	tnek_wake_up_poll_and_read();
}
EXPORT_SYMBOL(tnek_caller_api);

int tnek_api_init(void)
{
	INIT_LIST_HEAD(&tne_queue);
	tne_queue_len = 0;
	return 0;
}
EXPORT_SYMBOL(tnek_api_init);

void tnek_api_exit(void)
{
}
EXPORT_SYMBOL(tnek_api_exit);

static ssize_t tnek_read(struct file *file, char __user *buf, size_t count,
			 loff_t *ppos)
{
	struct tnek_api_list_node *node;
	int ret;

	if (count < TNEK_DATA_LEN) {
		printk("tnek: %s, readbuf is too small,just quit.\n", __func__);
		return -ENOMEM;
	}

	if (file->f_flags & O_NONBLOCK) {
		node = tnek_get_node_from_list();
		if (!node)
			return -EAGAIN;
	} else {
		node = tnek_get_node_from_list();
		while (!node) {
			ret = wait_event_interruptible(tne_readwait,
						       tne_read_start == 1);
			if (ret)
				return ret;
			tne_read_start = 0;
			node = tnek_get_node_from_list();
		}
	}

	ret = copy_to_user(buf, node->data, TNEK_DATA_LEN);
	printk("tnek: %s, tag=%s, type=%lld, pid=%d, ret=%d\n", __func__,
	       node->api.tag, node->api.type, node->api.pid, TNEK_DATA_LEN);
	kfree(node);
	if (ret) {
		printk("tnek: %s, copy_to_user return %d.\n", __func__, ret);
		return -ENOMEM;
	}
	return TNEK_DATA_LEN;
}

static ssize_t tnek_write(struct file *file, const char __user *buf,
			  size_t count, loff_t *ppos)
{
	struct tnek_api *api;

	api = kzalloc(TNEK_DATA_LEN, GFP_KERNEL);
	if (!api)
		return -ENOMEM;

	/* the vendor driver copies 'count' unchecked into the 1000-byte buffer */
	if (copy_from_user(api, buf, min_t(size_t, count, TNEK_DATA_LEN))) {
		kfree(api);
		return -EFAULT;
	}

	printk("tnek:tnek_write:tag=%s,api->pid=%d\n", api->tag, api->pid);
	tnek_caller_api(api->tag, api->type, api->pid, api->desc);
	kfree(api);
	return 0;
}

static __poll_t tnek_poll(struct file *file, poll_table *wait)
{
	if (tnek_get_tne_queue_len() > 0)
		return EPOLLIN | EPOLLRDNORM;

	poll_wait(file, &tne_pollwait, wait);
	return 0;
}

static long tnek_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	return 0;
}

static int tnek_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int tnek_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations tnek_fops = {
	.owner = THIS_MODULE,
	.read = tnek_read,
	.write = tnek_write,
	.poll = tnek_poll,
	.unlocked_ioctl = tnek_ioctl,
	.compat_ioctl = tnek_ioctl,
	.open = tnek_open,
	.release = tnek_release,
};

static struct miscdevice tnek_dev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "tnek",
	.fops = &tnek_fops,
};

static int __init tnek_init(void)
{
	int ret;

	tnek_api_init();
	ret = misc_register(&tnek_dev);
	if (ret)
		printk("tnek: misc_register failed!\n");
	else
		printk("tnek: misc_register success!\n");
	return ret;
}

static void __exit tnek_exit(void)
{
	misc_deregister(&tnek_dev);
}

module_init(tnek_init);
module_exit(tnek_exit);
MODULE_AUTHOR("Transsion. SPD_TI");
MODULE_DESCRIPTION("Transsion TNE Kernel Driver");
MODULE_LICENSE("GPL");
