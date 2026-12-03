// SPDX-License-Identifier: GPL-2.0
/*
 * tran_faceguard: kernel side of the face HAL security (sensor audit, liveness attestation, lockout, sealed templates).
 * /dev/tran_faceguard accepts only the face HAL; the sysfs nodes under /sys/kernel/tran_faceguard are read only.
 */
#define pr_fmt(fmt) "tran_faceguard: " fmt

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/sysfs.h>
#include <linux/kprobes.h>
#include <linux/ptrace.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/mutex.h>
#include <linux/random.h>
#include <linux/vmalloc.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/nvmem-consumer.h>
#include <linux/dcache.h>
#include <linux/mm_types.h>
#include <linux/file.h>
#include <linux/path.h>
#include <linux/ktime.h>
#include <crypto/aead.h>
#include <crypto/hash.h>
#include <crypto/utils.h>

#include "tran_faceguard_uapi.h"

/* imgsensor_isp6s: enum IMGSENSOR_SENSOR_IDX { MAIN = 0, SUB = 1, MAIN2, ... } */
#define FG_IDX_SUB		1
#define FG_MAX_IDX		8
/* enum IMGSENSOR_HW_POWER_STATUS { OFF = 0, ON = 1 } */
#define FG_PWR_ON		1
/* struct IMGSENSOR_SENSOR { struct IMGSENSOR_SENSOR_INST inst; ... }:
 * inst = { enum IMGSENSOR_STATE state; enum IMGSENSOR_SENSOR_IDX sensor_idx; ... } */
#define FG_SENSOR_IDX_OFFSET	4

struct fg_cam {
	bool on;
	u32 on_cnt;
	u32 off_cnt;
	u32 fail_cnt;
	u64 last_on_ns;
	u64 last_off_ns;
	pid_t last_pid;
	char last_comm[TASK_COMM_LEN];
};

static struct fg_cam fg_cams[FG_MAX_IDX];
static bool fg_armed;
static DEFINE_SPINLOCK(fg_lock);

struct fg_ctx {
	int idx;
	int pwr;
};

static int fg_entry(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	struct fg_ctx *ctx = (struct fg_ctx *)ri->data;
	const void *psensor = (const void *)regs->regs[1];
	int idx = -1;

	/* imgsensor_hw_power(phw, psensor, pwr_status) */
	if (psensor && copy_from_kernel_nofault(&idx,
			(const char *)psensor + FG_SENSOR_IDX_OFFSET, sizeof(idx)))
		idx = -1;
	ctx->idx = (idx >= 0 && idx < FG_MAX_IDX) ? idx : -1;
	ctx->pwr = (int)regs->regs[2];
	return 0;
}

static int fg_ret(struct kretprobe_instance *ri, struct pt_regs *regs)
{
	struct fg_ctx *ctx = (struct fg_ctx *)ri->data;
	unsigned long flags;
	struct fg_cam *c;

	if (ctx->idx < 0)
		return 0;

	c = &fg_cams[ctx->idx];
	spin_lock_irqsave(&fg_lock, flags);
	if ((int)regs_return_value(regs) != 0) {
		c->fail_cnt++;
	} else if (ctx->pwr == FG_PWR_ON) {
		c->on = true;
		c->on_cnt++;
		c->last_on_ns = local_clock();
		c->last_pid = current->tgid;
		strscpy(c->last_comm, current->comm, sizeof(c->last_comm));
	} else {
		c->on = false;
		c->off_cnt++;
		c->last_off_ns = local_clock();
	}
	spin_unlock_irqrestore(&fg_lock, flags);
	return 0;
}

static struct kretprobe fg_krp = {
	.kp.symbol_name = "imgsensor_hw_power",
	.handler = fg_ret,
	.entry_handler = fg_entry,
	.data_size = sizeof(struct fg_ctx),
	.maxactive = 8,
};

static int fg_fmt(char *buf, size_t len, int idx)
{
	struct fg_cam c;
	unsigned long flags;

	spin_lock_irqsave(&fg_lock, flags);
	c = fg_cams[idx];
	spin_unlock_irqrestore(&fg_lock, flags);

	return scnprintf(buf, len,
		"idx=%d on=%d on_cnt=%u off_cnt=%u fail_cnt=%u last_on_ms=%llu last_off_ms=%llu last_pid=%d last_comm=%s\n",
		idx, c.on, c.on_cnt, c.off_cnt, c.fail_cnt,
		div_u64(c.last_on_ns, NSEC_PER_MSEC),
		div_u64(c.last_off_ns, NSEC_PER_MSEC),
		c.last_pid, c.last_comm);
}

static ssize_t front_in_use_show(struct kobject *k, struct kobj_attribute *a, char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(fg_cams[FG_IDX_SUB].on));
}

static ssize_t front_stats_show(struct kobject *k, struct kobj_attribute *a, char *buf)
{
	return fg_fmt(buf, PAGE_SIZE, FG_IDX_SUB);
}

static ssize_t camera_stats_show(struct kobject *k, struct kobj_attribute *a, char *buf)
{
	ssize_t n = 0;
	int i;

	for (i = 0; i < FG_MAX_IDX && n < PAGE_SIZE - 160; i++)
		n += fg_fmt(buf + n, PAGE_SIZE - n, i);
	return n;
}

static struct kobj_attribute front_in_use_attr = __ATTR_RO(front_in_use);
static struct kobj_attribute front_stats_attr = __ATTR_RO(front_stats);
static struct kobj_attribute camera_stats_attr = __ATTR_RO(camera_stats);

static struct attribute *fg_attrs[] = {
	&front_in_use_attr.attr,
	&front_stats_attr.attr,
	&camera_stats_attr.attr,
	NULL,
};
ATTRIBUTE_GROUPS(fg);


/* crypto helpers */
#define FG_SESSION_TTL_NS	(120ULL * NSEC_PER_SEC)
#define FG_LOCK_TIMED_AFTER	5
#define FG_LOCK_PERM_AFTER	20
#define FG_LOCK_TIMED_NS	(30ULL * NSEC_PER_SEC)
#define FG_NVMEM_NAME		"mtk-devinfo0"
#define FG_NVMEM_MAX		4096

static DEFINE_MUTEX(fg_mutex);
static struct crypto_shash *fg_hmac_tfm;	/* hmac(sha256), key set per use under fg_mutex */
static u8 fg_boot_key[32];			/* attestation MAC key, regenerated every boot */
static u8 fg_seal_ikm[32];			/* SHA-256 of the SoC eFuse devinfo (device bound) */
static bool fg_seal_ready;

static bool fg_debug_callers;
module_param_named(debug_callers, fg_debug_callers, bool, 0600);
MODULE_PARM_DESC(debug_callers, "accept the HAL binary from a writable fs and root callers (development only)");

static int fg_hmac(const u8 *key, size_t keylen, const struct kvec *parts, int nparts, u8 *out)
{
	SHASH_DESC_ON_STACK(desc, fg_hmac_tfm);
	int i, ret;

	ret = crypto_shash_setkey(fg_hmac_tfm, key, keylen);
	if (ret)
		return ret;
	desc->tfm = fg_hmac_tfm;
	ret = crypto_shash_init(desc);
	for (i = 0; !ret && i < nparts; i++)
		ret = crypto_shash_update(desc, parts[i].iov_base, parts[i].iov_len);
	if (!ret)
		ret = crypto_shash_final(desc, out);
	shash_desc_zero(desc);
	return ret;
}

/* HKDF-SHA256 (RFC 5869), single 32 byte output block */
static int fg_hkdf32(const u8 *salt, size_t saltlen, const u8 *ikm, size_t ikmlen,
		     const u8 *info, size_t infolen, u8 *okm)
{
	u8 prk[32], one = 1;
	struct kvec p1 = { (void *)ikm, ikmlen };
	struct kvec p2[2] = { { (void *)info, infolen }, { &one, 1 } };
	int ret;

	ret = fg_hmac(salt, saltlen, &p1, 1, prk);
	if (!ret)
		ret = fg_hmac(prk, sizeof(prk), p2, 2, okm);
	memzero_explicit(prk, sizeof(prk));
	return ret;
}

/* caller verification: only the face HAL binary from a read-only filesystem, running as system */
#define FG_HAL_EXE "/vendor/bin/hw/android.hardware.biometrics.face-service.X6837"
#define FG_UID_SYSTEM 1000

static bool fg_caller_ok(void)
{
	struct file *exe = NULL;
	struct mm_struct *mm = current->mm;
	char *page, *path;
	bool ok = false;

	if (fg_debug_callers && uid_eq(current_euid(), GLOBAL_ROOT_UID))
		return true;		/* development only: test clients */
	if (!mm)
		return false;
	if (from_kuid(&init_user_ns, current_euid()) != FG_UID_SYSTEM)
		return false;

	rcu_read_lock();
	exe = get_file_rcu(&mm->exe_file);
	rcu_read_unlock();
	if (!exe)
		return false;

	page = (char *)__get_free_page(GFP_KERNEL);
	if (page) {
		path = d_path(&exe->f_path, page, PAGE_SIZE);
		if (!IS_ERR(path) && !strcmp(path, FG_HAL_EXE) &&
		    (sb_rdonly(exe->f_path.mnt->mnt_sb) || fg_debug_callers))
			ok = true;
		free_page((unsigned long)page);
	}
	fput(exe);
	return ok;
}

/* lockout (held in the kernel, survives HAL restarts) */
static u32 fg_failures;
static u64 fg_lock_until_ns;

/* fg_mutex held */
static void fg_lockout_get(struct fg_lockout *lo)
{
	u64 now = ktime_get_ns();

	lo->failures = fg_failures;
	lo->remaining_ms = 0;
	if (fg_failures >= FG_LOCK_PERM_AFTER) {
		lo->state = FG_LOCK_PERMANENT;
	} else if (fg_failures >= FG_LOCK_TIMED_AFTER && now < fg_lock_until_ns) {
		lo->state = FG_LOCK_TIMED;
		lo->remaining_ms = div_u64(fg_lock_until_ns - now, NSEC_PER_MSEC);
	} else {
		lo->state = FG_LOCK_NONE;
	}
}

/* liveness session */
static struct {
	bool active;
	u64 nonce;
	pid_t tgid;
	u64 start_ns;
	u32 on_cnt;
} fg_sess;

static int fg_session_begin(struct fg_session __user *argp)
{
	struct fg_session s = {};
	struct fg_lockout lo;
	unsigned long flags;
	int ret = 0;

	mutex_lock(&fg_mutex);
	fg_lockout_get(&lo);
	if (lo.state != FG_LOCK_NONE) {
		ret = -EACCES;
		goto out;
	}
	get_random_bytes(&s.nonce, sizeof(s.nonce));
	spin_lock_irqsave(&fg_lock, flags);
	s.front_on_cnt = fg_cams[FG_IDX_SUB].on_cnt;
	spin_unlock_irqrestore(&fg_lock, flags);

	fg_sess.active = true;
	fg_sess.nonce = s.nonce;
	fg_sess.tgid = current->tgid;
	fg_sess.start_ns = local_clock();
	fg_sess.on_cnt = s.front_on_cnt;
	if (copy_to_user(argp, &s, sizeof(s)))
		ret = -EFAULT;
out:
	mutex_unlock(&fg_mutex);
	return ret;
}

static int fg_attest(struct fg_attest __user *argp)
{
	struct fg_attest a;
	struct fg_cam cam;
	struct kvec parts[5];
	u64 now = local_clock();
	unsigned long flags;
	struct fg_lockout lo;
	int ret;

	if (copy_from_user(&a, argp, sizeof(a)))
		return -EFAULT;
	if (!fg_armed)
		return -ENODEV;

	mutex_lock(&fg_mutex);
	fg_lockout_get(&lo);
	if (lo.state != FG_LOCK_NONE) {
		ret = -EACCES;
		goto out;
	}
	if (!fg_sess.active || fg_sess.nonce != a.nonce || fg_sess.tgid != current->tgid ||
	    now - fg_sess.start_ns > FG_SESSION_TTL_NS) {
		ret = -ESTALE;
		goto out;
	}
	spin_lock_irqsave(&fg_lock, flags);
	cam = fg_cams[FG_IDX_SUB];
	spin_unlock_irqrestore(&fg_lock, flags);

	/* a real sensor power-up happened inside the session and it is still streaming */
	if (!cam.on || cam.on_cnt == fg_sess.on_cnt || cam.last_on_ns < fg_sess.start_ns) {
		fg_sess.active = false;
		ret = -EPERM;
		goto out;
	}
	parts[0] = (struct kvec){ &a.nonce, sizeof(a.nonce) };
	parts[1] = (struct kvec){ a.data, sizeof(a.data) };
	parts[2] = (struct kvec){ &cam.on_cnt, sizeof(cam.on_cnt) };
	parts[3] = (struct kvec){ &cam.last_on_ns, sizeof(cam.last_on_ns) };
	parts[4] = (struct kvec){ &fg_sess.start_ns, sizeof(fg_sess.start_ns) };
	ret = fg_hmac(fg_boot_key, sizeof(fg_boot_key), parts, 5, a.mac);
	if (ret)
		goto out;
	a.flags = FG_CAP_SENSOR_AUDIT;
	fg_sess.active = false;		/* one shot */
	if (copy_to_user(argp, &a, sizeof(a)))
		ret = -EFAULT;
out:
	mutex_unlock(&fg_mutex);
	return ret;
}

/* sealed storage: "FGS1" | ver | user | salt16 | nonce12 | ciphertext | tag16, the header is the AAD */
#define FG_SEAL_HDR	(4 + 4 + 4 + 16 + 12)

static struct scatterlist *fg_sg_vmalloc(void *buf, size_t len, int *nents)
{
	struct scatterlist *sg;
	size_t off, n = 0, left;
	u8 *p;
	int i;

	for (p = buf, left = len; left; ) {
		size_t c = min_t(size_t, left, PAGE_SIZE - offset_in_page(p));

		p += c; left -= c; n++;
	}
	sg = kmalloc_array(n, sizeof(*sg), GFP_KERNEL);
	if (!sg)
		return NULL;
	sg_init_table(sg, n);
	for (i = 0, p = buf, left = len; left; i++) {
		off = offset_in_page(p);
		size_t c = min_t(size_t, left, PAGE_SIZE - off);

		sg_set_page(&sg[i], vmalloc_to_page(p), c, off);
		p += c; left -= c;
	}
	*nents = n;
	return sg;
}

static int fg_derive_seal_key(const u8 *salt, u32 user, u8 *key)
{
	u8 info[32];
	int n = scnprintf(info, sizeof(info), "tran_faceguard.seal.v1.%u", user);

	return fg_hkdf32(salt, 16, fg_seal_ikm, sizeof(fg_seal_ikm), info, n, key);
}

static int fg_seal_op(struct fg_seal __user *argp, bool seal)
{
	struct fg_seal s;
	struct crypto_aead *tfm = NULL;
	struct aead_request *req = NULL;
	struct scatterlist *sg = NULL;
	u8 *buf = NULL, key[32], iv[12];
	size_t total, aadlen = FG_SEAL_HDR, ctlen;
	int nents, ret;

	if (copy_from_user(&s, argp, sizeof(s)))
		return -EFAULT;
	if (!fg_seal_ready)
		return -ENODEV;
	if (seal ? (s.in_len == 0 || s.in_len > FG_SEAL_MAX)
		 : (s.in_len < FG_SEAL_OVERHEAD + 1 || s.in_len > FG_SEAL_MAX + FG_SEAL_OVERHEAD))
		return -EINVAL;

	total = s.in_len + (seal ? FG_SEAL_OVERHEAD : 0);	/* hdr + ct + tag */
	if (s.out_cap < (seal ? total : s.in_len - FG_SEAL_OVERHEAD))
		return -ENOSPC;
	buf = vmalloc(total);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&fg_mutex);
	if (seal) {
		__le32 *h = (__le32 *)buf;

		memcpy(buf, "FGS1", 4);
		h[1] = cpu_to_le32(1);
		h[2] = cpu_to_le32(s.user);
		get_random_bytes(buf + 12, 16 + 12);	/* salt | nonce */
		ctlen = s.in_len;
		if (copy_from_user(buf + aadlen, u64_to_user_ptr(s.in), s.in_len)) {
			ret = -EFAULT;
			goto out;
		}
	} else {
		if (copy_from_user(buf, u64_to_user_ptr(s.in), s.in_len)) {
			ret = -EFAULT;
			goto out;
		}
		if (memcmp(buf, "FGS1", 4) || le32_to_cpu(((__le32 *)buf)[1]) != 1 ||
		    le32_to_cpu(((__le32 *)buf)[2]) != s.user) {
			ret = -EBADMSG;
			goto out;
		}
		ctlen = s.in_len - FG_SEAL_OVERHEAD;
	}
	ret = fg_derive_seal_key(buf + 12, s.user, key);
	if (ret)
		goto out;
	memcpy(iv, buf + 28, 12);

	tfm = crypto_alloc_aead("gcm(aes)", 0, 0);
	if (IS_ERR(tfm)) {
		ret = PTR_ERR(tfm);
		tfm = NULL;
		goto out;
	}
	ret = crypto_aead_setauthsize(tfm, 16);
	if (!ret)
		ret = crypto_aead_setkey(tfm, key, sizeof(key));
	if (ret)
		goto out;
	req = aead_request_alloc(tfm, GFP_KERNEL);
	sg = fg_sg_vmalloc(buf, total, &nents);
	if (!req || !sg) {
		ret = -ENOMEM;
		goto out;
	}
	aead_request_set_callback(req, 0, NULL, NULL);
	aead_request_set_ad(req, aadlen);
	/* in place: [aad][pt|ct][tag] */
	aead_request_set_crypt(req, sg, sg, seal ? ctlen : ctlen + 16, iv);
	ret = seal ? crypto_aead_encrypt(req) : crypto_aead_decrypt(req);
	if (ret)
		goto out;

	if (seal) {
		s.out_len = total;
		if (copy_to_user(u64_to_user_ptr(s.out), buf, total))
			ret = -EFAULT;
	} else {
		s.out_len = ctlen;
		if (copy_to_user(u64_to_user_ptr(s.out), buf + aadlen, ctlen))
			ret = -EFAULT;
	}
	if (!ret && copy_to_user(argp, &s, sizeof(s)))
		ret = -EFAULT;
out:
	mutex_unlock(&fg_mutex);
	if (buf)
		memzero_explicit(buf, total);
	memzero_explicit(key, sizeof(key));
	kfree(sg);
	aead_request_free(req);
	if (tfm)
		crypto_free_aead(tfm);
	vfree(buf);
	return ret;
}

/* /dev/tran_faceguard */
static int fg_open(struct inode *inode, struct file *f)
{
	return fg_caller_ok() ? 0 : -EACCES;
}

static long fg_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *argp = (void __user *)arg;
	struct fg_lockout lo;
	u32 caps;

	/* the descriptor can be passed around: check the caller on every call */
	if (!fg_caller_ok())
		return -EACCES;

	switch (cmd) {
	case FG_IOC_CAPS:
		caps = (fg_armed ? FG_CAP_SENSOR_AUDIT : 0) | (fg_seal_ready ? FG_CAP_SEAL : 0);
		return put_user(caps, (u32 __user *)argp);
	case FG_IOC_SESSION_BEGIN:
		return fg_session_begin(argp);
	case FG_IOC_ATTEST:
		return fg_attest(argp);
	case FG_IOC_LOCKOUT_QUERY:
		mutex_lock(&fg_mutex);
		fg_lockout_get(&lo);
		mutex_unlock(&fg_mutex);
		return copy_to_user(argp, &lo, sizeof(lo)) ? -EFAULT : 0;
	case FG_IOC_LOCKOUT_FAIL:
		mutex_lock(&fg_mutex);
		fg_failures++;
		if (fg_failures >= FG_LOCK_TIMED_AFTER && fg_failures < FG_LOCK_PERM_AFTER &&
		    !((fg_failures - FG_LOCK_TIMED_AFTER) % FG_LOCK_TIMED_AFTER))
			fg_lock_until_ns = ktime_get_ns() + FG_LOCK_TIMED_NS;
		fg_sess.active = false;
		fg_lockout_get(&lo);
		mutex_unlock(&fg_mutex);
		return copy_to_user(argp, &lo, sizeof(lo)) ? -EFAULT : 0;
	case FG_IOC_LOCKOUT_OK:
	case FG_IOC_LOCKOUT_RESET:
		mutex_lock(&fg_mutex);
		fg_failures = 0;
		fg_lock_until_ns = 0;
		mutex_unlock(&fg_mutex);
		return 0;
	case FG_IOC_SEAL:
		return fg_seal_op(argp, true);
	case FG_IOC_UNSEAL:
		return fg_seal_op(argp, false);
	}
	return -ENOTTY;
}

static const struct file_operations fg_fops = {
	.owner = THIS_MODULE,
	.open = fg_open,
	.unlocked_ioctl = fg_ioctl,
	.compat_ioctl = fg_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice fg_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "tran_faceguard",
	.fops = &fg_fops,
	.mode = 0600,
};

/* SHA-256 over the SoC eFuse devinfo: per-chip, immutable, readable only inside the kernel */
static int fg_load_seal_ikm(struct device *dev)
{
	struct nvmem_device *nv;
	struct crypto_shash *sha;
	u8 *buf;
	int n, ret = -ENODEV;

	nv = nvmem_device_get(dev, FG_NVMEM_NAME);
	if (IS_ERR(nv))
		return PTR_ERR(nv);
	buf = kzalloc(FG_NVMEM_MAX, GFP_KERNEL);
	sha = crypto_alloc_shash("sha256", 0, 0);
	if (!buf || IS_ERR(sha)) {
		ret = -ENOMEM;
		goto out;
	}
	n = nvmem_device_read(nv, 0, 880, buf);	/* mtk-devinfo0 is 880 bytes */
	if (n > 64) {
		SHASH_DESC_ON_STACK(d, sha);

		d->tfm = sha;
		ret = crypto_shash_digest(d, buf, n, fg_seal_ikm);
		shash_desc_zero(d);
	}
out:
	kfree_sensitive(buf);
	if (!IS_ERR_OR_NULL(sha))
		crypto_free_shash(sha);
	nvmem_device_put(nv);
	return ret;
}

static struct kobject *fg_kobj;

static int __init fg_init(void)
{
	int ret;

	fg_kobj = kobject_create_and_add("tran_faceguard", kernel_kobj);
	if (!fg_kobj)
		return -ENOMEM;

	ret = sysfs_create_groups(fg_kobj, fg_groups);
	if (ret)
		goto err_kobj;

	fg_hmac_tfm = crypto_alloc_shash("hmac(sha256)", 0, 0);
	if (IS_ERR(fg_hmac_tfm)) {
		ret = PTR_ERR(fg_hmac_tfm);
		goto err_sysfs;
	}
	get_random_bytes(fg_boot_key, sizeof(fg_boot_key));
	ret = misc_register(&fg_misc);
	if (ret)
		goto err_crypto;

	/* needs a real struct device: nvmem_device_get() dereferences dev->of_node */
	if (fg_load_seal_ikm(fg_misc.this_device))
		pr_warn("eFuse devinfo unavailable: sealing disabled\n");
	else
		fg_seal_ready = true;

	ret = register_kretprobe(&fg_krp);
	if (ret)
		/* imgsensor driver absent or symbol hidden: stay loaded, report idle */
		pr_warn("kretprobe on imgsensor_hw_power failed (%d); auditing disabled\n", ret);
	else
		fg_armed = true;
	pr_info("loaded\n");
	return 0;

err_crypto:
	crypto_free_shash(fg_hmac_tfm);
err_sysfs:
	sysfs_remove_groups(fg_kobj, fg_groups);
err_kobj:
	kobject_put(fg_kobj);
	return ret;
}

static void __exit fg_exit(void)
{
	if (fg_armed)
		unregister_kretprobe(&fg_krp);
	misc_deregister(&fg_misc);
	memzero_explicit(fg_seal_ikm, sizeof(fg_seal_ikm));
	memzero_explicit(fg_boot_key, sizeof(fg_boot_key));
	crypto_free_shash(fg_hmac_tfm);
	sysfs_remove_groups(fg_kobj, fg_groups);
	kobject_put(fg_kobj);
}

module_init(fg_init);
module_exit(fg_exit);

MODULE_DESCRIPTION("Kernel side security of the face unlock HAL: sensor audit, liveness attestation, lockout, sealed storage");
MODULE_LICENSE("GPL");
