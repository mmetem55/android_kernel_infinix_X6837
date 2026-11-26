// SPDX-License-Identifier: GPL-2.0
/*
 * Transsion "tranlog" logging framework.
 *
 * Reconstructed from transsion_tranlog.ko.  Provides:
 *  - /dev/tranlog_user, /dev/tranlog_kernel: record based ring buffers fed by
 *    user space writes and by the tranlog_*() / submit_msg() kernel API
 *  - a small "nv" watch list (tranlog_{set,get}nv_*, /sys/kernel/tranv/nvlist)
 *  - /dev/tranlog_ctl (athena): thread id enable table with ioctl control
 *  - /dev/tranlog_reg, tranlog_config, tranlog_cloudctl: cloud engine config
 *    distribution to kernel users
 */

#include <linux/blkdev.h>
#include <linux/errno.h>
#include <linux/hash.h>
#include <linux/init.h>
#include <linux/kobject.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/poll.h>
#include <linux/rtc.h>
#include <linux/slab.h>
#include <linux/stdarg.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "transsion_tranlog.h"

/* ---------------------------------------------------------------------- */
/* kfifo copy (the vendor carries its own record kfifo helpers)             */
/* ---------------------------------------------------------------------- */

struct tran_kfifo {
	unsigned int in;
	unsigned int out;
	unsigned int mask;
	unsigned int esize;
	void *data;
};

static int __tran_kfifo_alloc(struct tran_kfifo *fifo, unsigned int size,
			      size_t esize, gfp_t gfp)
{
	size = roundup_pow_of_two(size);
	fifo->in = 0;
	fifo->out = 0;
	fifo->esize = esize;
	if (size < 2) {
		fifo->data = NULL;
		fifo->mask = 0;
		return -EINVAL;
	}
	fifo->data = kmalloc_array(esize, size, gfp);
	if (!fifo->data) {
		fifo->mask = 0;
		return -ENOMEM;
	}
	fifo->mask = size - 1;
	return 0;
}

static void __tran_kfifo_free(struct tran_kfifo *fifo)
{
	kfree(fifo->data);
	fifo->in = 0;
	fifo->out = 0;
	fifo->esize = 0;
	fifo->data = NULL;
	fifo->mask = 0;
}

static void tran_kfifo_copy_in(struct tran_kfifo *fifo, const void *src,
			       unsigned int len, unsigned int off)
{
	unsigned int size = fifo->mask + 1;
	unsigned int esize = fifo->esize;
	unsigned int l;

	off &= fifo->mask;
	if (esize != 1) {
		off *= esize;
		size *= esize;
		len *= esize;
	}
	l = min(len, size - off);
	memcpy(fifo->data + off, src, l);
	memcpy(fifo->data, src + l, len - l);
	smp_wmb();
}

static void tran_kfifo_copy_out(struct tran_kfifo *fifo, void *dst,
				unsigned int len, unsigned int off)
{
	unsigned int size = fifo->mask + 1;
	unsigned int esize = fifo->esize;
	unsigned int l;

	off &= fifo->mask;
	if (esize != 1) {
		off *= esize;
		size *= esize;
		len *= esize;
	}
	l = min(len, size - off);
	memcpy(dst, fifo->data + off, l);
	memcpy(dst + l, fifo->data, len - l);
	smp_wmb();
}

static unsigned int tran_kfifo_unused(struct tran_kfifo *fifo)
{
	return (fifo->mask + 1) - (fifo->in - fifo->out);
}

/* 2 byte length header, then the record */
static unsigned int __tran_kfifo_in_r(struct tran_kfifo *fifo, const void *buf,
				      unsigned int len)
{
	u8 hdr[2];

	if (len + 2 > tran_kfifo_unused(fifo))
		return 0;

	hdr[0] = len & 0xff;
	hdr[1] = len >> 8;
	((u8 *)fifo->data)[fifo->in & fifo->mask] = hdr[0];
	((u8 *)fifo->data)[(fifo->in + 1) & fifo->mask] = hdr[1];
	tran_kfifo_copy_in(fifo, buf, len, fifo->in + 2);
	smp_wmb();
	fifo->in += len + 2;
	return len;
}

/* pop one record, returns its length (0 when empty); copies at most @max */
static unsigned int __tran_kfifo_out_r(struct tran_kfifo *fifo, void *buf,
				       unsigned int max)
{
	unsigned int len, n;

	if (fifo->in == fifo->out)
		return 0;

	len = ((u8 *)fifo->data)[fifo->out & fifo->mask] |
	      (((u8 *)fifo->data)[(fifo->out + 1) & fifo->mask] << 8);
	n = min(len, max);
	tran_kfifo_copy_out(fifo, buf, n, fifo->out + 2);
	smp_wmb();
	/* the record is dropped as a whole even when it was clamped */
	fifo->out += len + 2;
	return n;
}

/* ---------------------------------------------------------------------- */
/* arraylist                                                               */
/* ---------------------------------------------------------------------- */

struct arraylist {
	unsigned int size;
	unsigned int cap;
	void **data;
};

static struct arraylist *arraylist_create(void)
{
	struct arraylist *l = kzalloc(sizeof(*l), GFP_KERNEL);

	l->data = kzalloc(4 * sizeof(void *), GFP_KERNEL);
	l->cap = 4;
	return l;
}

/* grow to hold at least @n entries */
static void arraylist_allocate(struct arraylist *l, unsigned int n)
{
	unsigned int cap = l->cap;

	if (cap < n) {
		do {
			cap <<= 1;
		} while (cap < n);
		l->data = krealloc(l->data, (size_t)cap * sizeof(void *),
				   GFP_KERNEL | __GFP_ZERO);
		l->cap = cap;
	}
}

static unsigned int arraylist_size(struct arraylist *l)
{
	return l->size;
}

static void arraylist_add(struct arraylist *l, void *item)
{
	arraylist_allocate(l, l->size + 1);
	l->data[l->size++] = item;
}

static void *arraylist_pop(struct arraylist *l)
{
	return l->data[--l->size];
}

static void *arraylist_get(struct arraylist *l, unsigned int i)
{
	return l->data[i];
}

static void arraylist_set(struct arraylist *l, unsigned int i, void *item)
{
	l->data[i] = item;
}

static void arraylist_insert(struct arraylist *l, unsigned int i, void *item)
{
	arraylist_allocate(l, l->size + 1);
	memmove(&l->data[i + 1], &l->data[i], (size_t)(l->size - i) * sizeof(void *));
	l->data[i] = item;
	l->size++;
}

static void *arraylist_remove(struct arraylist *l, unsigned int i)
{
	void *item = l->data[i];

	memmove(&l->data[i], &l->data[i + 1], (size_t)(l->size - i) * sizeof(void *));
	l->size--;
	return item;
}

static void arraylist_clear(struct arraylist *l)
{
	l->size = 0;
}

static struct arraylist *arraylist_slice(struct arraylist *l, unsigned int from,
					 unsigned int n)
{
	struct arraylist *s = arraylist_create();

	arraylist_allocate(s, n);
	memmove(s->data, &l->data[from], (size_t)n * sizeof(void *));
	return s;
}

static struct arraylist *arraylist_slice_end(struct arraylist *l,
					     unsigned int from)
{
	unsigned int n = l->size - from;
	struct arraylist *s = arraylist_create();

	arraylist_allocate(s, n);
	memmove(s->data, &l->data[from], (size_t)n * sizeof(void *));
	s->size = n;
	return s;
}

static struct arraylist *arraylist_copy(struct arraylist *l)
{
	struct arraylist *s = arraylist_create();

	arraylist_allocate(s, l->size);
	memmove(s->data, l->data, (size_t)l->size * sizeof(void *));
	s->size = l->size;
	return s;
}

static void arraylist_join(struct arraylist *l, struct arraylist *o)
{
	arraylist_allocate(l, l->size + o->size);
	memmove(&l->data[l->size], o->data, (size_t)o->size * sizeof(void *));
	l->size += o->size;
}

static void arraylist_splice(struct arraylist *l, struct arraylist *o,
			     unsigned int at)
{
	arraylist_allocate(l, l->size + o->size);
	memmove(&l->data[at + o->size], &l->data[at],
		(size_t)(l->size - at) * sizeof(void *));
	memmove(&l->data[at], o->data, (size_t)o->size * sizeof(void *));
	l->size += o->size;
}

static void arraylist_destroy(struct arraylist *l)
{
	kfree(l->data);
	kfree(l);
}

/* the helpers above are kept for completeness */
static void __maybe_unused tranlog_arraylist_keep(void)
{
	(void)arraylist_add;
	(void)arraylist_size;
	(void)arraylist_get;
	(void)arraylist_set;
	(void)arraylist_insert;
	(void)arraylist_remove;
	(void)arraylist_clear;
	(void)arraylist_slice;
	(void)arraylist_slice_end;
	(void)arraylist_copy;
	(void)arraylist_join;
	(void)arraylist_splice;
	(void)arraylist_destroy;
	(void)arraylist_pop;
}

/* ---------------------------------------------------------------------- */
/* tranlog ring buffer devices                                             */
/* ---------------------------------------------------------------------- */

#define TRANLOG_HDR_SIZE	0x44

struct tranlog {
	struct miscdevice misc;
	struct tran_kfifo fifo;
	wait_queue_head_t wq;
	struct mutex mutex;
	struct list_head list;
	int index;
	int max_msg;
};

/* record header: 32 byte tag, 24 byte time string, type, flags, length */
struct tranlog_rec {
	char tag[32];
	char time[24];
	u32 type;
	u32 flags;
	u32 len;
	char data[];
} __packed;

static struct tranlog *g_tranlog;
static LIST_HEAD(all_devices);
static int create_tranlog_device_count;

/* watched non-volatile values */
struct nv_item {
	char name[32];
	union {
		s64 s64val;
		s32 s32val;
	};
	u32 type;
	struct list_head list;
};

static LIST_HEAD(nv_watchlist);

/* caller holds g_tranlog->mutex */
static void __tranlog_local_locked(const char *tag, u32 type, u32 flags,
				   const void *buf, int len)
{
	struct tranlog *tl = g_tranlog;
	struct tranlog_rec *rec;
	struct timespec64 ts;
	struct rtc_time tm;
	unsigned int size = len + TRANLOG_HDR_SIZE;

	if (!tl)
		return;

	ktime_get_ts64(&ts);
	rtc_time64_to_tm(ts.tv_sec - sys_tz.tz_minuteswest * 60, &tm);

	rec = kmalloc(size, GFP_KERNEL | __GFP_ZERO);
	if (!rec)
		return;

	snprintf(rec->tag, sizeof(rec->tag) - 1, "%s", tag);
	snprintf(rec->time, 0x17, "%d-%02d-%02d %02d:%02d:%02d",
		 tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour,
		 tm.tm_min, tm.tm_sec);
	rec->type = type;
	rec->flags = flags;
	rec->len = len;
	memcpy(rec->data, buf, len);

	if (tl->max_msg < (int)size)
		tl->max_msg = len + 0x45;
	__tran_kfifo_in_r(&tl->fifo, rec, size);
	kfree(rec);
	wake_up_interruptible(&tl->wq);
}

void tranlog_setnv_string(const char *tag, const char *fmt, ...)
{
	char buf[1024];
	va_list args;

	memset(buf, 0, sizeof(buf));
	if (!g_tranlog)
		return;

	mutex_lock(&g_tranlog->mutex);
	va_start(args, fmt);
	vsnprintf(buf, 0x3ff, fmt, args);
	va_end(args);
	__tranlog_local_locked(tag, 0x20004, 1, buf, strlen(buf));
	mutex_unlock(&g_tranlog->mutex);
}
EXPORT_SYMBOL(tranlog_setnv_string);

void tranlog_setnv_s64(const char *name, long long val, int level)
{
	char buf[32] = { };

	if (!g_tranlog)
		return;

	mutex_lock(&g_tranlog->mutex);
	snprintf(buf, 0x1f, "%lld", val);
	__tranlog_local_locked(name, level << 8 | 0x50004, 1, buf, strlen(buf));
	mutex_unlock(&g_tranlog->mutex);
}
EXPORT_SYMBOL(tranlog_setnv_s64);

void tranlog_setnv_s32(const char *name, int val, int level)
{
	char buf[32] = { };

	if (!g_tranlog)
		return;

	mutex_lock(&g_tranlog->mutex);
	snprintf(buf, 0x1f, "%d", val);
	__tranlog_local_locked(name, level << 8 | 0x10004, 1, buf, strlen(buf));
	mutex_unlock(&g_tranlog->mutex);
}
EXPORT_SYMBOL(tranlog_setnv_s32);

void tranlog_local_log_nodel(const char *tag, const char *fmt, ...)
{
	char buf[1024];
	va_list args;

	if (!g_tranlog)
		return;

	mutex_lock(&g_tranlog->mutex);
	memset(buf, 0, sizeof(buf));
	va_start(args, fmt);
	vsnprintf(buf, 0x3ff, fmt, args);
	va_end(args);
	__tranlog_local_locked(tag, 0x103, 1, buf, strlen(buf));
	mutex_unlock(&g_tranlog->mutex);
}
EXPORT_SYMBOL(tranlog_local_log_nodel);

int tranlog_local(const char *tag, const char *fmt, ...)
{
	char buf[1024];
	va_list args;

	if (!g_tranlog)
		return -1;

	mutex_lock(&g_tranlog->mutex);
	memset(buf, 0, sizeof(buf));
	va_start(args, fmt);
	vsnprintf(buf, 0x3ff, fmt, args);
	va_end(args);
	__tranlog_local_locked(tag, 1, 1, buf, strlen(buf));
	mutex_unlock(&g_tranlog->mutex);
	return 0;
}
EXPORT_SYMBOL(tranlog_local);

static struct nv_item *nv_find(const char *name)
{
	struct nv_item *it;

	list_for_each_entry(it, &nv_watchlist, list)
		if (!strcmp(it->name, name))
			return it;
	return NULL;
}

long tranlog_getnv_s64(const char *name, int def)
{
	struct nv_item *it;
	long ret = def;

	if (!g_tranlog)
		return def;

	mutex_lock(&g_tranlog->mutex);
	it = nv_find(name);
	if (it)
		ret = it->s64val;
	mutex_unlock(&g_tranlog->mutex);
	return ret;
}
EXPORT_SYMBOL(tranlog_getnv_s64);

int tranlog_getnv_s32(const char *name, int def)
{
	struct nv_item *it;
	int ret = def;

	if (!g_tranlog)
		return def;

	mutex_lock(&g_tranlog->mutex);
	it = nv_find(name);
	if (it)
		ret = it->s32val;
	mutex_unlock(&g_tranlog->mutex);
	return ret;
}
EXPORT_SYMBOL(tranlog_getnv_s32);

int tranlog_dump_trigger(const char *tag)
{
	char trigger[16] = "trigger";

	if (!g_tranlog)
		return -1;

	mutex_lock(&g_tranlog->mutex);
	__tranlog_local_locked(tag, 1, 5, trigger, strlen(trigger));
	mutex_unlock(&g_tranlog->mutex);
	return 0;
}
EXPORT_SYMBOL(tranlog_dump_trigger);

int tranlog_dump(const char *tag, const char *fmt, ...)
{
	char buf[300];
	va_list args;

	if (!g_tranlog)
		return -1;

	if (strncmp("all", tag, 3) == 0) {
		printk(KERN_ERR "[tranlog][tranlog_dump] tag must not set all !!!!!\n");
		return -1;
	}

	mutex_lock(&g_tranlog->mutex);
	memset(buf, 0, sizeof(buf));
	va_start(args, fmt);
	vsnprintf(buf, 299, fmt, args);
	va_end(args);
	__tranlog_local_locked(tag, 1, 4, buf, strlen(buf));
	mutex_unlock(&g_tranlog->mutex);
	return 0;
}
EXPORT_SYMBOL(tranlog_dump);

/* ---------------------------------------------------------------------- */
/* message API                                                             */
/* ---------------------------------------------------------------------- */

struct tranlog_msg *alloc_msg(void)
{
	return kzalloc(sizeof(struct tranlog_msg), GFP_KERNEL);
}
EXPORT_SYMBOL(alloc_msg);

static void msg_append(struct tranlog_msg **msg, struct tranlog_msg *item)
{
	struct tranlog_msg *tail = *msg;

	while (tail->next)
		tail = tail->next;
	tail->next = item;
}

static void msg_put_num(struct tranlog_msg **msg, const char *key, int type,
			const char *fmt, ...)
{
	struct tranlog_msg *item;
	va_list args;

	if (!*msg)
		return;
	item = kzalloc(sizeof(*item), GFP_KERNEL);
	if (!item)
		return;
	item->key = kzalloc(strlen(key) + 1, GFP_KERNEL);
	if (!item->key) {
		kfree(item);
		return;
	}
	item->value = kzalloc(sizeof(struct tranlog_msg), GFP_KERNEL);
	if (!item->value) {
		kfree(item->key);
		kfree(item);
		return;
	}
	memcpy(item->key, key, strlen(key));
	va_start(args, fmt);
	vsnprintf(item->value, 0x1f, fmt, args);
	va_end(args);
	item->type = type;
	item->next = NULL;
	msg_append(msg, item);
}

void msg_put_string(struct tranlog_msg **msg, const char *key, const char *val)
{
	struct tranlog_msg *item;

	if (!*msg)
		return;
	item = kzalloc(sizeof(*item), GFP_KERNEL);
	if (!item)
		return;
	item->key = kzalloc(strlen(key) + 1, GFP_KERNEL);
	if (!item->key) {
		kfree(item);
		return;
	}
	item->value = kzalloc(strlen(val) + 1, GFP_KERNEL);
	if (!item->value) {
		kfree(item->key);
		kfree(item);
		return;
	}
	memcpy(item->key, key, strlen(key));
	memcpy(item->value, val, strlen(val));
	item->type = TRANLOG_MSG_STRING;
	item->next = NULL;
	msg_append(msg, item);
}
EXPORT_SYMBOL(msg_put_string);

void msg_put_long(struct tranlog_msg **msg, const char *key, long val)
{
	msg_put_num(msg, key, TRANLOG_MSG_LONG, "%ld", val);
}
EXPORT_SYMBOL(msg_put_long);

void msg_put_ll(struct tranlog_msg **msg, const char *key, long long val)
{
	msg_put_num(msg, key, TRANLOG_MSG_LL, "%lld", val);
}
EXPORT_SYMBOL(msg_put_ll);

void msg_put_int(struct tranlog_msg **msg, const char *key, int val)
{
	msg_put_num(msg, key, TRANLOG_MSG_INT, "%d", val);
}
EXPORT_SYMBOL(msg_put_int);

void free_msg(struct tranlog_msg **msg)
{
	struct tranlog_msg *item = *msg, *next;

	while (item) {
		if (item->type < 6 && ((1 << item->type) & 0x36)) {
			kfree(item->key);
			kfree(item->value);
		}
		next = item->next;
		kfree(item);
		item = next;
	}
}
EXPORT_SYMBOL(free_msg);

/*
 * Serialise a message into a tranlog record:
 *   int nitems, u64 id (unaligned), int version, then per item
 *   { int type, int keylen + 1, [int vallen], key, NUL, value }
 */
void submit_msg(struct tranlog_msg **msg, int version, u64 id, const char *tag)
{
	struct tranlog_msg *item = msg ? *msg : NULL;
	int count = 0, pos, tmp_i;
	s64 tmp_ll;
	u8 *buf;

	if (!tag || !g_tranlog || !item || !*tag)
		return;

	mutex_lock(&g_tranlog->mutex);
	buf = kzalloc(0x1000, GFP_KERNEL);
	if (!buf) {
		mutex_unlock(&g_tranlog->mutex);
		return;
	}
	*(u32 *)(buf + 12) = version;
	memcpy(buf + 4, &id, sizeof(id));

	pos = 0x10;
	for (; item; item = item->next) {
		size_t klen;
		int hdr;

		if (!item->key || !item->value)
			continue;

		*(int *)(buf + pos) = item->type;
		klen = strlen(item->key);
		*(int *)(buf + pos + 4) = klen + 1;
		hdr = pos + 8;

		switch (item->type) {
		case TRANLOG_MSG_INT:
			*(int *)(buf + hdr) = 4;
			hdr = pos + 12;
			count++;
			break;
		case TRANLOG_MSG_STRING:
			*(int *)(buf + hdr) = strlen(item->value) + 1;
			hdr = pos + 12;
			count++;
			break;
		case 3:
			count++;
			break;
		case TRANLOG_MSG_LONG:
		case TRANLOG_MSG_LL:
			*(int *)(buf + hdr) = 8;
			hdr = pos + 12;
			count++;
			break;
		default:
			break;
		}

		memcpy(buf + hdr, item->key, klen);
		hdr += klen;
		pos = hdr + 1;

		switch (item->type) {
		case TRANLOG_MSG_INT:
			if (kstrtoint(item->value, 10, &tmp_i))
				tmp_i = 0;
			*(int *)(buf + pos) = tmp_i;
			pos = hdr + 5;
			break;
		case TRANLOG_MSG_STRING:
			memcpy(buf + pos, item->value, strlen(item->value));
			pos += strlen(item->value) + 1;
			break;
		case TRANLOG_MSG_LONG:
			*(long *)(buf + pos) = simple_strtol(item->value, NULL, 10);
			pos = hdr + 9;
			break;
		case TRANLOG_MSG_LL:
			if (kstrtoll(item->value, 10, &tmp_ll))
				tmp_ll = 0;
			*(s64 *)(buf + pos) = tmp_ll;
			pos = hdr + 9;
			break;
		}
	}
	*(int *)buf = count;
	__tranlog_local_locked(tag, 1, 2, buf, pos);
	kfree(buf);
	mutex_unlock(&g_tranlog->mutex);
}
EXPORT_SYMBOL(submit_msg);

int set_nv_watchlist(const char *name, unsigned int type)
{
	struct nv_item *it;

	if (!g_tranlog)
		return -1;

	if (nv_find(name))
		return 0;

	it = kzalloc(sizeof(*it), GFP_KERNEL);
	if (!it) {
		printk(KERN_ERR "[tranlog]malloc watchlist error\n");
		return -1;
	}
	mutex_lock(&g_tranlog->mutex);
	strncpy(it->name, name, 0x1f);
	if ((type | 4) == 5)
		it->type = type;
	list_add_tail(&it->list, &nv_watchlist);
	mutex_unlock(&g_tranlog->mutex);
	return 0;
}
EXPORT_SYMBOL(set_nv_watchlist);

/* /sys/kernel/tranv/nvlist: "<name> <value>" updates a watched value */
static ssize_t nvlist_store(struct kobject *kobj, struct kobj_attribute *attr,
			    const char *buf, size_t count)
{
	char *name, *val;
	struct nv_item *it;
	int tmp;

	if (!g_tranlog)
		return -1;
	if (strlen(buf) <= 2)
		return -1;

	name = kmalloc(strlen(buf) + 1, GFP_KERNEL | __GFP_ZERO);
	if (!name)
		return -1;
	val = kmalloc(strlen(buf) + 1, GFP_KERNEL | __GFP_ZERO);
	if (!val) {
		kfree(name);
		return -1;
	}
	if (sscanf(buf, "%s %s", name, val) == 2) {
		it = nv_find(name);
		mutex_lock(&g_tranlog->mutex);
		if (it) {
			if (it->type == 4) {
				it->s64val = simple_strtol(val, NULL, 10);
			} else if (it->type == 1) {
				tmp = 0;
				if (kstrtoint(val, 10, &tmp))
					tmp = 0;
				it->s32val = tmp;
			}
		}
		mutex_unlock(&g_tranlog->mutex);
	}
	kfree(name);
	kfree(val);
	return count;
}

static struct kobj_attribute nvlist = __ATTR(nvlist, 0200, NULL, nvlist_store);

static struct attribute *attrs[] = {
	&nvlist.attr,
	NULL,
};

static const struct attribute_group attr_group = {
	.attrs = attrs,
};

/* ---------------------------------------------------------------------- */
/* tranlog misc devices                                                    */
/* ---------------------------------------------------------------------- */

static ssize_t tranlog_read(struct file *file, char __user *ubuf, size_t count,
			    loff_t *ppos)
{
	struct tranlog *tl = file->private_data;
	unsigned int len = 0;
	u8 *buf;
	long ret;

	if (!tl)
		return -ENODEV;

	buf = kzalloc(tl->max_msg, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (tl->fifo.in == tl->fifo.out)
		wait_event_interruptible(tl->wq, tl->fifo.in != tl->fifo.out);

	memset(buf, 0, tl->max_msg);
	mutex_lock(&tl->mutex);
	if (tl->fifo.in != tl->fifo.out)
		len = __tran_kfifo_out_r(&tl->fifo, buf, tl->max_msg);

	if (count < len) {
		printk(KERN_ERR "[tranlog]reader buffer is too small, kfifo:%d, count:%d\n",
		       len, (int)count);
		mutex_unlock(&tl->mutex);
		kfree(buf);
		return -EFAULT;
	}
	ret = copy_to_user(ubuf, buf, len);
	mutex_unlock(&tl->mutex);
	kfree(buf);
	/* like the vendor driver: a short copy returns the residual count */
	return ret ? ret : (long)len;
}

static ssize_t tranlog_write_iter(struct kiocb *iocb, struct iov_iter *from)
{
	struct tranlog *tl = iocb->ki_filp->private_data;
	size_t len = iov_iter_count(from);
	void *buf;

	if (!tl)
		return -ENODEV;

	if ((size_t)tl->max_msg < len)
		tl->max_msg = len + 1;

	buf = kmalloc(len, GFP_KERNEL | __GFP_ZERO);
	if (!buf)
		return -ENOMEM;

	if (copy_from_iter(buf, len, from) != len) {
		kfree(buf);
		return -EFAULT;
	}

	mutex_lock(&tl->mutex);
	__tran_kfifo_in_r(&tl->fifo, buf, len);
	mutex_unlock(&tl->mutex);
	kfree(buf);
	wake_up_interruptible(&tl->wq);
	return len;
}

static __poll_t tranlog_poll(struct file *file, poll_table *wait)
{
	struct tranlog *tl = file->private_data;

	if (!tl)
		return EPOLLERR;
	if (wait)
		poll_wait(file, &tl->wq, wait);
	return tl->fifo.in != tl->fifo.out;
}

static int tranlog_open(struct inode *inode, struct file *file)
{
	struct tranlog *tl;

	list_for_each_entry(tl, &all_devices, list) {
		if (tl->misc.minor == (iminor(inode) & 0xfffff)) {
			file->private_data = tl;
			return 0;
		}
	}
	return -ENODEV;
}

static int tranlog_release(struct inode *inode, struct file *file)
{
	struct tranlog *tl;

	list_for_each_entry(tl, &all_devices, list)
		if (tl->misc.minor == (iminor(inode) & 0xfffff))
			return 0;
	return -ENODEV;
}

static const struct file_operations tranlog_fops = {
	.owner = THIS_MODULE,
	.read = tranlog_read,
	.write_iter = tranlog_write_iter,
	.poll = tranlog_poll,
	.open = tranlog_open,
	.release = tranlog_release,
};

static struct tranlog *create_tranlog_device(const char *name,
					     unsigned int size, int minor)
{
	static struct lock_class_key key;
	struct tranlog *tl;

	tl = kzalloc(sizeof(*tl), GFP_KERNEL);
	if (!tl) {
		printk(KERN_ERR "[tranlog]%s:%s failed\n", __func__, name);
		return NULL;
	}

	if (__tran_kfifo_alloc(&tl->fifo, size, 1, GFP_KERNEL)) {
		printk(KERN_ERR "[tranlog]error kfifo_alloc:%s\n", name);
		kfree(tl->misc.name);
		kfree(tl);
		return NULL;
	}

	tl->misc.fops = &tranlog_fops;
	tl->index = create_tranlog_device_count++;
	tl->max_msg = 0x100;
	tl->misc.minor = minor;
	tl->misc.name = kstrdup(name, GFP_KERNEL);
	if (!tl->misc.name)
		goto err_fifo;

	if (misc_register(&tl->misc)) {
		printk(KERN_ERR "[tranlog]%s:register %s misc device failed",
		       __func__, name);
		goto err_name;
	}

	__init_waitqueue_head(&tl->wq, "&tranlog->wq", &key);
	__mutex_init(&tl->mutex, "&tranlog->mutex", &key);
	list_add_tail(&tl->list, &all_devices);
	return tl;

err_name:
	kfree(tl->misc.name);
err_fifo:
	__tran_kfifo_free(&tl->fifo);
	kfree(tl);
	return NULL;
}

/* ---------------------------------------------------------------------- */
/* athena: thread id enable table                                          */
/* ---------------------------------------------------------------------- */

#define TID_HASH_BITS	9

struct tid_state {
	struct hlist_node node;
	s64 tid;
	u32 state;
};

struct athena_ctl {
	struct miscdevice misc;
	wait_queue_head_t wq;
	struct mutex mutex;
	int user_exp;
};

static struct athena_ctl *g_ctl;
static struct hlist_head tid_hash_table[1 << TID_HASH_BITS];
static BLOCKING_NOTIFIER_HEAD(tid_notify_chain);

void register_athena_notifier(struct notifier_block *nb)
{
	blocking_notifier_chain_register(&tid_notify_chain, nb);
}
EXPORT_SYMBOL_GPL(register_athena_notifier);

void unregister_athena_notifier(struct notifier_block *nb)
{
	blocking_notifier_chain_unregister(&tid_notify_chain, nb);
}
EXPORT_SYMBOL_GPL(unregister_athena_notifier);

static struct tid_state *tid_find(s64 tid)
{
	struct tid_state *ts;

	hlist_for_each_entry(ts, &tid_hash_table[hash_64(tid, TID_HASH_BITS)],
			     node)
		if (ts->tid == tid)
			return ts;
	return NULL;
}

static bool __tid_enabled(s64 tid)
{
	struct tid_state *ts;
	int i;

	for (i = 0; i < (1 << TID_HASH_BITS); i++)
		hlist_for_each_entry(ts, &tid_hash_table[i], node)
			if (ts->tid == tid)
				return ts->state ? g_ctl->user_exp != 0 : false;
	return false;
}

bool is_tid_enable(long long tid)
{
	bool ret;

	if (!g_ctl)
		return false;

	mutex_lock(&g_ctl->mutex);
	ret = __tid_enabled(tid);
	mutex_unlock(&g_ctl->mutex);
	return ret;
}
EXPORT_SYMBOL(is_tid_enable);

static void clear_tid_state(void)
{
	struct tid_state *ts;
	int i;

	printk(KERN_ERR "[athena]%s\n", __func__);
	for (i = 0; i < (1 << TID_HASH_BITS); i++)
		hlist_for_each_entry(ts, &tid_hash_table[i], node)
			ts->state = 0;
}

static void tid_set(s64 tid, u32 state)
{
	struct tid_state *ts = tid_find(tid);

	if (ts) {
		ts->state = state;
		return;
	}
	ts = kzalloc(sizeof(*ts), GFP_KERNEL);
	if (!ts) {
		printk(KERN_ERR "[athena]alloc tid_state error\n");
		return;
	}
	ts->tid = tid;
	ts->state = state;
	hlist_add_head(&ts->node, &tid_hash_table[hash_64(tid, TID_HASH_BITS)]);
}

struct athena_tid_arg {
	s64 tid;
	u64 val;
};

static long athena_ioctl(struct file *file, unsigned int cmd,
			 unsigned long arg)
{
	struct athena_ctl *ctl = file->private_data;
	void __user *uarg = (void __user *)arg;
	struct athena_tid_arg targ = { };
	int i;

	if (!ctl)
		return -ENODEV;
	if ((cmd & 0xff00) != 0x4600)
		return -EINVAL;

	switch (cmd) {
	case _IOW('F', 1, struct athena_tid_arg):
		mutex_lock(&ctl->mutex);
		if (copy_from_user(&targ, uarg, sizeof(targ))) {
			printk(KERN_ERR "[athena]%s:copy from user failed\n",
			       "athena_ioctl");
			mutex_unlock(&ctl->mutex);
			return -EFAULT;
		}
		if (targ.tid > 0)
			tid_set(targ.tid, (u32)targ.val);
		mutex_unlock(&ctl->mutex);
		blocking_notifier_call_chain(&tid_notify_chain, 0, NULL);
		return 0;

	case _IOWR('F', 4, struct athena_tid_arg):
		mutex_lock(&ctl->mutex);
		if (copy_from_user(&targ, uarg, sizeof(targ))) {
			printk(KERN_ERR "[athena]%s:copy from user failed\n",
			       "athena_ioctl");
			mutex_unlock(&ctl->mutex);
			return -EFAULT;
		}
		mutex_unlock(&ctl->mutex);
		printk(KERN_ERR "[athena]get tid:%lld\n", targ.tid);
		targ.val = (u32)is_tid_enable(targ.tid);
		if (copy_to_user(uarg, &targ, sizeof(targ))) {
			printk(KERN_ERR "[athena]%s:copy to user failed\n",
			       "athena_ioctl");
			return -EFAULT;
		}
		return 0;

	case _IO('F', 3):
		mutex_lock(&ctl->mutex);
		clear_tid_state();
		mutex_unlock(&ctl->mutex);
		return 0;

	case _IO('F', 5):
		printk(KERN_ERR "[athena]tid notify\n");
		blocking_notifier_call_chain(&tid_notify_chain, 0, NULL);
		printk(KERN_ERR "[athena]\ndump start\n");
		for (i = 0; i < (1 << TID_HASH_BITS); i++) {
			struct tid_state *ts;

			hlist_for_each_entry(ts, &tid_hash_table[i], node)
				printk(KERN_ERR "[athena]tid:%lld -> %d\n",
				       ts->tid, ts->state);
		}
		printk(KERN_ERR "[athena]dump end\n");
		return 0;

	case _IOW('F', 6, int):
		mutex_lock(&ctl->mutex);
		if (get_user(ctl->user_exp, (int __user *)uarg)) {
			ctl->user_exp = 0;
			printk(KERN_ERR "[athena]get the user exp error\n");
			mutex_unlock(&ctl->mutex);
			return -EFAULT;
		}
		mutex_unlock(&ctl->mutex);
		printk(KERN_ERR "[athena]set user exp:%d\n", ctl->user_exp);
		blocking_notifier_call_chain(&tid_notify_chain, 0, NULL);
		return 0;

	case _IOW('F', 2, int): {
		u64 n;
		u64 *tids;
		size_t sz;

		mutex_lock(&ctl->mutex);
		if (get_user(n, (u64 __user *)uarg)) {
			printk(KERN_ERR "[athena]get the size error\n");
			mutex_unlock(&ctl->mutex);
			return -EFAULT;
		}
		mutex_unlock(&ctl->mutex);

		if ((int)n == 0) {
			mutex_lock(&ctl->mutex);
			clear_tid_state();
			mutex_unlock(&ctl->mutex);
			return 0;
		}

		sz = ((size_t)(int)n + 1) * sizeof(u64);
		tids = kmalloc(sz, GFP_KERNEL | __GFP_ZERO);
		if (!tids) {
			printk(KERN_ERR "[athena]alloc tids error\n");
			return -EFAULT;
		}
		if (copy_from_user(tids, uarg, sz)) {
			printk(KERN_ERR "[athena]copy_from_user tids error\n");
			kfree(tids);
			return -EFAULT;
		}
		mutex_lock(&ctl->mutex);
		clear_tid_state();
		for (i = 1; i < (int)n + 1; i++)
			if ((s64)tids[i] > 0)
				tid_set(tids[i], 1);
		mutex_unlock(&ctl->mutex);
		kfree(tids);
		blocking_notifier_call_chain(&tid_notify_chain, 0, NULL);
		return 0;
	}
	}
	return 0;
}

static ssize_t athena_ctl_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	return count;
}

static int athena_ctl_open(struct inode *inode, struct file *file)
{
	if (!g_ctl)
		return -1;
	if (!file->private_data)
		file->private_data = g_ctl;
	return 0;
}

static int athena_ctl_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations athena_ctl_fops = {
	.owner = THIS_MODULE,
	.write = athena_ctl_write,
	.unlocked_ioctl = athena_ioctl,
	.open = athena_ctl_open,
	.release = athena_ctl_release,
};

static void athena_ctl_init(void)
{
	static struct lock_class_key key;
	struct athena_ctl *ctl;

	ctl = kzalloc(sizeof(*ctl), GFP_KERNEL);
	if (!ctl) {
		printk(KERN_ERR "[athena]%s: failed\n", "create_device");
		goto fail;
	}
	ctl->misc.fops = &athena_ctl_fops;
	ctl->misc.minor = 0xfc;
	ctl->misc.name = kstrdup("tranlog_ctl", GFP_KERNEL);
	if (!ctl->misc.name) {
		kfree(ctl);
		goto fail;
	}
	if (misc_register(&ctl->misc)) {
		printk(KERN_ERR "[athena]%s:register misc device failed",
		       "create_device");
		kfree(ctl->misc.name);
		kfree(ctl);
		goto fail;
	}
	__init_waitqueue_head(&ctl->wq, "&ctl->wq", &key);
	__mutex_init(&ctl->mutex, "&ctl->mutex", &key);
	g_ctl = ctl;
	return;
fail:
	g_ctl = NULL;
}

static void athena_ctl_exit(void)
{
	if (g_ctl) {
		misc_deregister(&g_ctl->misc);
		g_ctl = NULL;
	}
}

/* ---------------------------------------------------------------------- */
/* cloud engine                                                            */
/* ---------------------------------------------------------------------- */

#define CLOUDENGINE_ID_MAX	0x20
#define CLOUDENGINE_REG_FIFO	0x4000
#define CLOUDENGINE_CFG_FIFO	0x2000
#define CLOUDENGINE_REC_SIZE	0x44

struct cloudengine_dev {
	struct miscdevice misc;
	struct mutex mutex;
	wait_queue_head_t wq;
	struct tran_kfifo fifo;
	int max_msg;
};

/* registered users: id, version ("+k" appended), state */
struct cloudengine_info {
	char *id;
	char *ver;
	int state;
};

/* pushed configs: id, content */
struct cloudengine_cfg {
	char *id;
	char *config;
};

static struct cloudengine_dev *g_cloudengine_reg;
static struct cloudengine_dev *g_cloudengine_config;
static struct miscdevice *g_cloudengine_ctl;
static struct arraylist *g_list;	/* struct cloudengine_cfg * */
static struct arraylist *g_reg_list;	/* struct cloudengine_info * */
static char g_native_boot;
static BLOCKING_NOTIFIER_HEAD(cloudengine_notify_chain);

static int cloud_engine_local_locked(char *id, char *ver, int state)
{
	struct cloudengine_dev *reg = g_cloudengine_reg;
	u8 rec[CLOUDENGINE_REC_SIZE];

	if (!ver || !id || !reg)
		return -1;

	memset(rec, 0, sizeof(rec));
	snprintf((char *)rec, 0x20, "%s", id);
	snprintf((char *)rec + 0x20, 0x20, "%s", ver);
	*(int *)(rec + 0x40) = state;

	if (reg->max_msg < CLOUDENGINE_REC_SIZE)
		reg->max_msg = CLOUDENGINE_REC_SIZE + 1;
	mutex_lock(&reg->mutex);
	__tran_kfifo_in_r(&reg->fifo, rec, CLOUDENGINE_REC_SIZE);
	mutex_unlock(&reg->mutex);
	wake_up_interruptible(&reg->wq);
	return 0;
}

static ssize_t cloudengine_read(struct cloudengine_dev *dev, char __user *ubuf,
				size_t count)
{
	unsigned int len = 0;
	u8 *buf;
	long ret;

	if (!dev)
		return -ENODEV;

	buf = kzalloc(dev->max_msg, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (dev->fifo.in == dev->fifo.out)
		wait_event_interruptible(dev->wq, dev->fifo.in != dev->fifo.out);

	memset(buf, 0, dev->max_msg);
	mutex_lock(&dev->mutex);
	if (dev->fifo.in != dev->fifo.out)
		len = __tran_kfifo_out_r(&dev->fifo, buf, dev->max_msg);
	if (count < len) {
		printk(KERN_ERR "[CloudEngine_kernel]reader buffer is too small, kfifo:%d, count:%d\n",
		       len, (int)count);
		mutex_unlock(&dev->mutex);
		kfree(buf);
		return -EFAULT;
	}
	ret = copy_to_user(ubuf, buf, len);
	mutex_unlock(&dev->mutex);
	kfree(buf);
	return ret ? ret : (long)len;
}

static ssize_t cloudengine_write(struct cloudengine_dev *dev,
				 struct iov_iter *from)
{
	size_t len = iov_iter_count(from);
	void *buf;

	if (!dev)
		return -ENODEV;

	if ((size_t)dev->max_msg < len)
		dev->max_msg = len + 1;
	buf = kmalloc(len, GFP_KERNEL | __GFP_ZERO);
	if (!buf)
		return -ENOMEM;
	if (copy_from_iter(buf, len, from) != len) {
		kfree(buf);
		return -EFAULT;
	}
	mutex_lock(&dev->mutex);
	__tran_kfifo_in_r(&dev->fifo, buf, len);
	mutex_unlock(&dev->mutex);
	kfree(buf);
	wake_up_interruptible(&dev->wq);
	return len;
}

static __poll_t cloudengine_do_poll(struct file *file,
				    struct cloudengine_dev *dev,
				    poll_table *wait)
{
	if (!dev)
		return EPOLLERR;
	if (wait)
		poll_wait(file, &dev->wq, wait);
	return dev->fifo.in != dev->fifo.out;
}

static ssize_t cloudengine_config_read(struct file *file, char __user *ubuf,
				       size_t count, loff_t *ppos)
{
	return cloudengine_read(file->private_data, ubuf, count);
}

static ssize_t cloudengine_config_write(struct kiocb *iocb,
					struct iov_iter *from)
{
	return cloudengine_write(iocb->ki_filp->private_data, from);
}

static __poll_t cloudengine_config_poll(struct file *file, poll_table *wait)
{
	return cloudengine_do_poll(file, file->private_data, wait);
}

static int cloudengine_config_open(struct inode *inode, struct file *file)
{
	if (!g_cloudengine_config)
		return -1;
	if (!file->private_data)
		file->private_data = g_cloudengine_config;
	return 0;
}

static int cloudengine_config_release(struct inode *inode, struct file *file)
{
	return 0;
}

static ssize_t cloudengine_reg_read(struct file *file, char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	return cloudengine_read(file->private_data, ubuf, count);
}

static ssize_t cloudengine_reg_write(struct kiocb *iocb, struct iov_iter *from)
{
	return cloudengine_write(iocb->ki_filp->private_data, from);
}

static __poll_t cloudengine_reg_poll(struct file *file, poll_table *wait)
{
	return cloudengine_do_poll(file, file->private_data, wait);
}

static int cloudengine_reg_open(struct inode *inode, struct file *file)
{
	if (!g_cloudengine_reg)
		return -1;
	if (!file->private_data)
		file->private_data = g_cloudengine_reg;
	return 0;
}

static int cloudengine_reg_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations cloudengine_config_fops = {
	.owner = THIS_MODULE,
	.read = cloudengine_config_read,
	.write_iter = cloudengine_config_write,
	.poll = cloudengine_config_poll,
	.open = cloudengine_config_open,
	.release = cloudengine_config_release,
};

static const struct file_operations cloudengine_reg_fops = {
	.owner = THIS_MODULE,
	.read = cloudengine_reg_read,
	.write_iter = cloudengine_reg_write,
	.poll = cloudengine_reg_poll,
	.open = cloudengine_reg_open,
	.release = cloudengine_reg_release,
};

static struct cloudengine_dev *create_cloudengine_dev(const char *name,
						      unsigned int fifo_size,
						      const struct file_operations *fops,
						      const char *func)
{
	static struct lock_class_key key;
	struct cloudengine_dev *dev;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev) {
		printk(KERN_ERR "[CloudEngine_kernel]%s: failed\n", func);
		return NULL;
	}
	dev->fifo.in = 0;
	dev->fifo.out = 0;
	dev->fifo.esize = 1;
	dev->fifo.data = kmalloc(fifo_size, GFP_KERNEL);
	dev->fifo.mask = dev->fifo.data ? fifo_size - 1 : 0;
	if (!dev->fifo.data) {
		printk(KERN_ERR "[CloudEngine_kernel]error kfifo_alloc\n");
		goto fail;
	}
	dev->misc.fops = fops;
	dev->misc.name = kstrdup(name, GFP_KERNEL);
	if (dev->misc.name) {
		if (!misc_register(&dev->misc)) {
			__init_waitqueue_head(&dev->wq, "&ctl->wq", &key);
			__mutex_init(&dev->mutex, "&ctl->mutex", &key);
			return dev;
		}
		printk(KERN_ERR "[CloudEngine_kernel]%s:register misc device failed",
		       func);
	}
	kfree(dev->fifo.data);
	dev->fifo.data = NULL;
fail:
	kfree(dev->misc.name);
	kfree(dev);
	return NULL;
}

static struct cloudengine_dev *create_device_reg(int minor)
{
	struct cloudengine_dev *dev;

	dev = create_cloudengine_dev("tranlog_reg", CLOUDENGINE_REG_FIFO,
				     &cloudengine_reg_fops, "create_device_reg");
	if (dev)
		dev->misc.minor = minor;
	return dev;
}

static struct cloudengine_dev *create_device_config(int minor)
{
	struct cloudengine_dev *dev;

	dev = create_cloudengine_dev("tranlog_config", CLOUDENGINE_CFG_FIFO,
				     &cloudengine_config_fops,
				     "create_device_config");
	if (dev)
		dev->misc.minor = minor;
	return dev;
}

static void cloudengine_dev_exit(struct cloudengine_dev **pdev)
{
	struct cloudengine_dev *dev = *pdev;

	if (!dev)
		return;
	misc_deregister(&dev->misc);
	kfree(dev->fifo.data);
	dev->fifo.in = 0;
	dev->fifo.out = 0;
	dev->fifo.data = NULL;
	kfree(dev);
	*pdev = NULL;
}

static void cloudengine_config_exit(void)
{
	cloudengine_dev_exit(&g_cloudengine_reg);
	cloudengine_dev_exit(&g_cloudengine_config);
}

/* add or replace the entry with the same id (the old one is leaked) */
static void cloudengine_list_set(struct arraylist *list, const char *id,
				 void *entry)
{
	unsigned int i, n = list->size;

	for (i = 0; i < n; i++)
		if (!strcmp(*(char **)list->data[i], id))
			goto set;
	arraylist_allocate(list, n + 1);
	list->size = n + 1;
	i = n;
set:
	list->data[i] = entry;
}

int register_cloudengine_notifier(char *id, char *ver, struct notifier_block *nb)
{
	struct cloudengine_info *info;
	int idlen, verlen;

	if (!id || !ver || !nb)
		return -1;

	idlen = strlen(id) + 1;
	verlen = strlen(ver) + 3;
	if (idlen > CLOUDENGINE_ID_MAX || verlen > CLOUDENGINE_ID_MAX) {
		printk(KERN_ERR "[CloudEngine_kernel]%s id length or ver length to long [id=%d, ver=%d, max=%d]\n",
		       "register_cloudengine_notifier", idlen, verlen,
		       CLOUDENGINE_ID_MAX);
		return -1;
	}

	printk(KERN_ERR "[CloudEngine_kernel]%s g_native_boot = %d\n",
	       "register_cloudengine_notifier", g_native_boot);
	info = kzalloc(sizeof(*info), GFP_KERNEL);
	if (!info) {
		printk(KERN_ERR "[CloudEngine_kernel]%s malloc info failed\n",
		       "register_cloudengine_notifier");
		return -1;
	}
	info->id = kzalloc(idlen, GFP_KERNEL);
	if (!info->id) {
		printk(KERN_ERR "[CloudEngine_kernel]%s malloc info->id failed\n",
		       "register_cloudengine_notifier");
		goto fail;
	}
	info->ver = kzalloc(verlen, GFP_KERNEL);
	if (!info->ver) {
		printk(KERN_ERR "[CloudEngine_kernel]%s malloc info->ver failed\n",
		       "register_cloudengine_notifier");
		goto fail;
	}
	snprintf(info->id, idlen, "%s", id);
	snprintf(info->ver, verlen, "%s%s", ver, "+k");
	info->state = 1;
	printk(KERN_ERR "[CloudEngine_kernel]%s info->id = %s  info->ver = %s info->state = %d \n",
	       "register_cloudengine_notifier", info->id, info->ver, 1);

	if (g_reg_list)
		cloudengine_list_set(g_reg_list, info->id, info);

	if (g_native_boot == 1)
		cloud_engine_local_locked(id, ver, 1);

	return blocking_notifier_chain_register(&cloudengine_notify_chain, nb);

fail:
	kfree(info->id);
	kfree(info->ver);
	kfree(info);
	return -1;
}
EXPORT_SYMBOL_GPL(register_cloudengine_notifier);

void unregister_cloudengine_notifier(char *id, struct notifier_block *nb)
{
	cloud_engine_local_locked(id, "fake", 0);
	blocking_notifier_chain_unregister(&cloudengine_notify_chain, nb);
}
EXPORT_SYMBOL_GPL(unregister_cloudengine_notifier);

/* config of one registered id, kmalloc'ed copy of its content string */
char *cloudengine_getConfig(char *id)
{
	unsigned int i;

	if (!g_list)
		return NULL;
	for (i = 0; i < g_list->size; i++) {
		struct cloudengine_cfg *cfg = g_list->data[i];

		if (!strcmp(cfg->id, id))
			return kstrndup(cfg->config, strlen(cfg->config),
					GFP_KERNEL);
	}
	return NULL;
}
EXPORT_SYMBOL_GPL(cloudengine_getConfig);

/*
 * Content format: "<entry>;<entry>...", entry = "<a>+<b>+..." where one part
 * holds the key and the first part not containing it is the value.
 */
static char *content_find_value(const char *content, const char *key)
{
	char *copy, *rest, *entry, *part, *ret = NULL;

	copy = kmalloc(strlen(content) + 1, GFP_KERNEL | __GFP_ZERO);
	if (!copy)
		return NULL;
	memcpy(copy, content, strlen(content));
	rest = copy;

	entry = strsep(&rest, ";");
	while (entry) {
		if (strstr(entry, key)) {
			while ((part = strsep(&entry, "+")) != NULL) {
				if (!strstr(part, key)) {
					ret = kmalloc(strlen(part) + 1,
						      GFP_KERNEL | __GFP_ZERO);
					if (ret)
						memcpy(ret, part, strlen(part));
					goto out;
				}
			}
		}
		entry = strsep(&rest, ";");
	}
out:
	kfree(copy);
	return ret;
}

char *cloudengine_getStringByContent(char *content, char *key)
{
	if (!content || !key)
		return NULL;
	return content_find_value(content, key);
}
EXPORT_SYMBOL_GPL(cloudengine_getStringByContent);

int cloudengine_getIntByContent(char *content, char *key)
{
	char *val;
	int ret = 0;

	if (!content || !key)
		return 0;
	val = content_find_value(content, key);
	if (val) {
		ret = simple_strtol(val, NULL, 10);
		kfree(val);
	}
	return ret;
}
EXPORT_SYMBOL_GPL(cloudengine_getIntByContent);

char *cloudengine_getStringByID(char *id, char *key)
{
	char *cfg, *ret;

	if (!id || !key)
		return NULL;
	cfg = cloudengine_getConfig(id);
	if (!cfg)
		return NULL;
	ret = cloudengine_getStringByContent(cfg, key);
	kfree(cfg);
	return ret;
}
EXPORT_SYMBOL_GPL(cloudengine_getStringByID);

int cloudengine_getIntByID(char *id, char *key)
{
	char *cfg;
	int ret;

	if (!id || !key)
		return 0;
	cfg = cloudengine_getConfig(id);
	if (!cfg)
		return 0;
	ret = cloudengine_getIntByContent(cfg, key);
	kfree(cfg);
	return ret;
}
EXPORT_SYMBOL_GPL(cloudengine_getIntByID);

void cloudengine_feed_back(char *id, int state)
{
	cloud_engine_local_locked(id, "feedback", state);
}
EXPORT_SYMBOL_GPL(cloudengine_feed_back);

/*
 * ioctl: 'F',1 pushes a config { u32 len; u8 idlen; id[idlen]; u8 cfglen;
 * config[cfglen] } (id at +8, config at +12+idlen); 'F',2 marks the native
 * boot as done and replays every registration.
 */
static long cloud_engine_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	struct miscdevice *ctl = file->private_data;
	struct cloudengine_cfg *cec;
	u32 total;
	u8 *buf;
	size_t idlen, cfglen;
	unsigned int i;

	if (!ctl)
		return -ENODEV;
	if ((cmd & 0xff00) != 0x4600)
		return -EINVAL;

	printk(KERN_ERR "[CloudEngine_kernel]%s cmd = %d\n", "cloud_engine_ioctl",
	       cmd);
	if (cmd == 0x4602) {
		g_native_boot = 1;
		if (g_reg_list) {
			for (i = 0; i < g_reg_list->size; i++) {
				struct cloudengine_info *info = g_reg_list->data[i];

				cloud_engine_local_locked(info->id, info->ver, 1);
			}
		}
		return 0;
	}
	if (cmd != 0x40084601)
		return 0;

	mutex_lock(&((struct cloudengine_dev *)ctl)->mutex);
	cec = kzalloc(sizeof(*cec), GFP_KERNEL);
	if (!cec) {
		printk(KERN_ERR "[CloudEngine_kernel][cloud engine kernel] malloc cec failed\n");
		goto fail_unlock;
	}
	if (get_user(total, (u32 __user *)arg)) {
		printk(KERN_ERR "[CloudEngine_kernel][cloud engine kernel] get len size error\n");
		goto fail_cec;
	}
	buf = kmalloc(total, GFP_KERNEL | __GFP_ZERO);
	if (!buf) {
		printk(KERN_ERR "[CloudEngine_kernel][cloud engine kernel] alloc buf failed!!!\n");
		goto fail_cec;
	}
	if (copy_from_user(buf, (void __user *)arg, total)) {
		printk(KERN_ERR "[CloudEngine_kernel][cloud engine kernel] copy_from_user failed!!!\n");
		kfree(cec);
		kfree(buf);
		goto fail_unlock;
	}
	idlen = buf[4];
	cec->id = kmalloc(idlen + 1, GFP_KERNEL | __GFP_ZERO);
	if (!cec->id) {
		printk(KERN_ERR "[CloudEngine_kernel][cloud engine kernel] malloc cec->id failed\n");
		kfree(cec);
		kfree(buf);
		goto fail_unlock;
	}
	memcpy(cec->id, buf + 8, idlen);
	cfglen = buf[8 + idlen];
	cec->config = kmalloc(cfglen + 1, GFP_KERNEL | __GFP_ZERO);
	if (!cec->config) {
		printk(KERN_ERR "[CloudEngine_kernel][cloud engine kernel] malloc cec->config failed\n");
		kfree(cec->id);
		kfree(cec);
		kfree(buf);
		goto fail_unlock;
	}
	memcpy(cec->config, buf + idlen + 0xc, cfglen);
	if (g_list)
		cloudengine_list_set(g_list, cec->id, cec);
	kfree(buf);
	mutex_unlock(&((struct cloudengine_dev *)ctl)->mutex);
	blocking_notifier_call_chain(&cloudengine_notify_chain, 0, cec);
	return 0;

fail_cec:
	kfree(cec);
fail_unlock:
	mutex_unlock(&((struct cloudengine_dev *)ctl)->mutex);
	return -EFAULT;
}

static ssize_t cloud_engine_ctl_write(struct file *file, const char __user *buf,
				      size_t count, loff_t *ppos)
{
	return count;
}

static int cloud_engine_ctl_open(struct inode *inode, struct file *file)
{
	if (!g_cloudengine_ctl)
		return -1;
	if (!file->private_data)
		file->private_data = g_cloudengine_ctl;
	return 0;
}

static int cloud_engine_ctl_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations cloud_engine_ctl_fops = {
	.owner = THIS_MODULE,
	.write = cloud_engine_ctl_write,
	.unlocked_ioctl = cloud_engine_ioctl,
	.open = cloud_engine_ctl_open,
	.release = cloud_engine_ctl_release,
};

/*
 * The ctl device only carries a mutex after its miscdevice, the same layout
 * as the other cloud engine devices, so cloudengine_dev is reused.
 */
static struct miscdevice *create_device_ctl(int minor)
{
	static struct lock_class_key key;
	struct cloudengine_dev *dev;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev) {
		printk(KERN_ERR "[CloudEngine_kernel]%s: failed\n",
		       "create_device_ctl");
		return NULL;
	}
	dev->misc.fops = &cloud_engine_ctl_fops;
	dev->misc.minor = minor;
	dev->misc.name = kstrdup("tranlog_cloudctl", GFP_KERNEL);
	if (dev->misc.name) {
		if (!misc_register(&dev->misc)) {
			__mutex_init(&dev->mutex, "&ctl->mutex", &key);
			return &dev->misc;
		}
		printk(KERN_ERR "[CloudEngine_kernel]%s:register misc device failed",
		       "create_device_ctl");
		kfree(dev->misc.name);
	}
	kfree(dev);
	return NULL;
}

static void cloudengine_ctl_init(void)
{
	g_cloudengine_ctl = create_device_ctl(0xf9);
	if (!g_cloudengine_ctl)
		g_cloudengine_ctl = create_device_ctl(0xff);
	g_list = arraylist_create();
	g_reg_list = arraylist_create();
}

static void cloudengine_list_free(struct arraylist **plist, bool is_cfg)
{
	struct arraylist *list = *plist;
	unsigned int i;

	if (!list)
		return;
	for (i = 0; i < list->size; i++) {
		if (is_cfg) {
			struct cloudengine_cfg *e = list->data[i];

			kfree(e->id);
			kfree(e->config);
			kfree(e);
		} else {
			struct cloudengine_info *e = list->data[i];

			kfree(e->id);
			kfree(e->ver);
			kfree(e);
		}
	}
	kfree(list->data);
	kfree(list);
}

static void cloudengine_ctl_exit(void)
{
	if (g_cloudengine_ctl) {
		misc_deregister(g_cloudengine_ctl);
		kfree(g_cloudengine_ctl);
		g_cloudengine_ctl = NULL;
	}
	cloudengine_list_free(&g_list, true);
	cloudengine_list_free(&g_reg_list, false);
}

/* ---------------------------------------------------------------------- */
/* module                                                                  */
/* ---------------------------------------------------------------------- */

static int __init tranlog_init(void)
{
	struct kobject *kobj;

	if (!create_tranlog_device("tranlog_user", 0x40000, 0xfe))
		create_tranlog_device("tranlog_user", 0x40000, 0xff);

	g_tranlog = create_tranlog_device("tranlog_kernel", 0x8000, 0xfd);
	if (!g_tranlog)
		g_tranlog = create_tranlog_device("tranlog_kernel", 0x8000, 0xff);

	kobj = kobject_create_and_add("tranv", kernel_kobj);
	if (!kobj) {
		printk(KERN_ERR "[tranlog]create nv sysfs kobj failed");
	} else if (sysfs_create_group(kobj, &attr_group)) {
		kobject_put(kobj);
		printk(KERN_ERR "[tranlog]create nv sysfs group failed");
	}

	athena_ctl_init();

	g_cloudengine_reg = create_device_reg(0xfa);
	if (!g_cloudengine_reg)
		g_cloudengine_reg = create_device_reg(0xff);
	g_cloudengine_config = create_device_config(0xfb);
	if (!g_cloudengine_config)
		g_cloudengine_config = create_device_config(0xff);
	cloudengine_ctl_init();
	return 0;
}

static void __exit tranlog_exit(void)
{
	struct tranlog *tl, *tmp;

	g_tranlog = NULL;
	list_for_each_entry_safe(tl, tmp, &all_devices, list) {
		printk(KERN_ERR "[tranlog]index=%d", tl->index);
		misc_deregister(&tl->misc);
		kfree(tl->misc.name);
		kfree(tl->fifo.data);
		tl->fifo.in = 0;
		tl->fifo.out = 0;
		tl->fifo.data = NULL;
		list_del(&tl->list);
		kfree(tl);
	}
	athena_ctl_exit();
	cloudengine_config_exit();
	cloudengine_ctl_exit();
}

module_init(tranlog_init);
module_exit(tranlog_exit);

MODULE_LICENSE("GPL");
