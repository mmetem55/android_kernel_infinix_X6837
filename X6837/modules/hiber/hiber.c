// SPDX-License-Identifier: GPL-2.0
/*
 * HiberK - app freezer helper.
 *
 * Watches binder / signal / incoming TCP traffic that targets frozen
 * applications and reports it to the user space "hiber" daemon over a
 * private netlink socket so the daemon can thaw the target.
 */

#define pr_fmt(fmt) fmt

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/skbuff.h>
#include <linux/netlink.h>
#include <linux/netfilter.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/tcp.h>
#include <linux/freezer.h>
#include <linux/cgroup.h>
#include <linux/cred.h>
#include <linux/rbtree.h>
#include <linux/sched/signal.h>
#include <linux/spinlock.h>
#include <linux/mutex.h>
#include <linux/uaccess.h>
#include <linux/string.h>
#include <net/sock.h>
#include <net/ipv6.h>
#include <net/net_namespace.h>
#include <net/netlink.h>
#include <net/inet_sock.h>
#include <net/request_sock.h>

#include <binder_internal.h>
#include <trace/hooks/binder.h>
#include <trace/hooks/signal.h>

#define HIBER_TAG		"HiberK"
#define NETLINK_HIBER		0x1c
#define HIBER_KERNEL_PORT	0x15356
#define HIBER_RPC_NAME_LEN	0x8c
#define MAX_MONITORED_UIDS	100
#define FIRST_APP_UID		10000
#define HIBER_DEBUG_ON_UID	(-10000)
#define HIBER_DEBUG_OFF_UID	(-9000)

enum hiber_msg_type {
	ASYNC_BINDER,
	SYNC_BINDER,
	FROZEN_TRANS,
	SIGNAL,
	PKG,
	LOOP_BACK,
	MSG_TYPE_MAX,
};

enum hiber_pkg_cmd {
	ADD_ONE_UID,
	DEL_ONE_UID,
	DEL_ALL_UID,
};

struct hiber_message {
	int type;
	int port;
	int caller_uid;
	int caller_pid;
	int target_pid;
	int target_uid;
	int pkg_cmd;
	int code;
	char rpc_name[HIBER_RPC_NAME_LEN];
};

/* Frozen binder transaction reports are enabled with uid -10000. */
bool g_hiber_debug;

static int hiber_deamon_port = -1;
static struct sock *sock_handle;

static DEFINE_SPINLOCK(uids_lock);
static int monitored_uids[MAX_MONITORED_UIDS];

/* Filled by android_vh_binder_preset. */
static struct hlist_head *binder_procs;
static struct mutex *binder_procs_lock;

static int hiber_report(enum hiber_msg_type type, int caller_pid,
			int caller_uid, int target_pid, int target_uid,
			const char *rpc_name, int code);

static inline int hiber_task_uid(struct task_struct *p)
{
	return __kuid_val(task_uid(p));
}

static inline bool hiber_is_frozen_tg(struct task_struct *p)
{
	struct task_struct *leader = p->group_leader;

	return freezing(leader) || cgroup_task_frozen(leader);
}

/* ---------------------------------------------------------------- report */

static int hiber_report(enum hiber_msg_type type, int caller_pid,
			int caller_uid, int target_pid, int target_uid,
			const char *rpc_name, int code)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;
	struct hiber_message *msg;
	int ret;

	/* No userspace hiber daemon (e.g. AOSP-based ROM): nothing to report to, stay silent. */
	if (hiber_deamon_port == -1) {
		pr_debug("%s %s: hiber_deamon_port invalid!\n",
			 HIBER_TAG, __func__);
		return -1;
	}

	if (!sock_handle) {
		pr_err("%s: sock_handle invalid!\n", __func__);
		return -1;
	}

	if (type >= MSG_TYPE_MAX) {
		pr_err("%s: type = %d invalid!\n", __func__, type);
		return -1;
	}

	skb = nlmsg_new(sizeof(*msg), GFP_ATOMIC | __GFP_NOWARN);
	if (!skb) {
		pr_err("%s: type =%d, nlmsg_new failed!\n", __func__, type);
		return -1;
	}

	nlh = nlmsg_put(skb, 0, 0, 0, sizeof(*msg), 0);
	if (!nlh) {
		pr_err("%s: type =%d, nlmsg_put failed!\n", __func__, type);
		kfree_skb(skb);
		return -1;
	}

	msg = nlmsg_data(nlh);
	if (!msg) {
		pr_err("%s: type =%d, nlmsg_data failed!\n", __func__, type);
		kfree_skb(skb);
		return -1;
	}

	msg->type = type;
	msg->port = HIBER_KERNEL_PORT;
	msg->caller_uid = caller_uid;
	msg->caller_pid = caller_pid;
	msg->target_pid = target_pid;
	msg->target_uid = target_uid;
	msg->pkg_cmd = -1;
	msg->code = code;
	strscpy(msg->rpc_name, rpc_name, HIBER_RPC_NAME_LEN);
	nlmsg_end(skb, nlh);

	if (g_hiber_debug)
		pr_err("%s [%s] type=%d, port=%d, caller_uid=%d, caller_pid=%d, target_pid=%d, target_uid=%d, pkg_cmd=%d, code=%d, rpc_name=%s.\n",
		       HIBER_TAG, __func__, msg->type, msg->port,
		       msg->caller_uid, msg->caller_pid, msg->target_pid,
		       msg->target_uid, msg->pkg_cmd, msg->code, msg->rpc_name);

	ret = netlink_unicast(sock_handle, skb, hiber_deamon_port, MSG_DONTWAIT);
	if (ret < 0) {
		pr_err("%s %s: nlmsg_unicast failed! err = %d\n",
		       HIBER_TAG, __func__, ret);
		return -1;
	}

	return 0;
}

/* ------------------------------------------------------ monitored uids */

static void hiber_network_cmd_parse(int uid, int pkg_cmd)
{
	unsigned long flags;
	int i, free_slot;

	switch (pkg_cmd) {
	case DEL_ALL_UID:
		spin_lock_irqsave(&uids_lock, flags);
		memset(monitored_uids, 0, sizeof(monitored_uids));
		spin_unlock_irqrestore(&uids_lock, flags);
		break;
	case DEL_ONE_UID:
		spin_lock_irqsave(&uids_lock, flags);
		for (i = 0; i < MAX_MONITORED_UIDS; i++) {
			if (monitored_uids[i] == uid) {
				monitored_uids[i] = 0;
				spin_unlock_irqrestore(&uids_lock, flags);
				return;
			}
		}
		spin_unlock_irqrestore(&uids_lock, flags);
		pr_warn("%s: uid = %d remove uid not found\n",
			"hiber_remove_monitored_uid", uid);
		break;
	case ADD_ONE_UID:
		spin_lock_irqsave(&uids_lock, flags);
		free_slot = MAX_MONITORED_UIDS;
		for (i = 0; i < MAX_MONITORED_UIDS; i++) {
			if (monitored_uids[i] == uid) {
				spin_unlock_irqrestore(&uids_lock, flags);
				return;
			}
			if (monitored_uids[i] == 0 && free_slot == MAX_MONITORED_UIDS)
				free_slot = i;
		}
		if (free_slot < MAX_MONITORED_UIDS) {
			monitored_uids[free_slot] = uid;
			spin_unlock_irqrestore(&uids_lock, flags);
			return;
		}
		spin_unlock_irqrestore(&uids_lock, flags);
		pr_err("%s: monitored uid = %d add failed!\n",
		       "hiber_add_monitored_uid", uid);
		break;
	default:
		pr_err("%s: pkg_cmd type invalid %d\n",
		       __func__, pkg_cmd);
		break;
	}
}

static bool hiber_find_remove_monitored_uid(uid_t uid)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&uids_lock, flags);
	for (i = 0; i < MAX_MONITORED_UIDS; i++) {
		if (monitored_uids[i] == uid) {
			monitored_uids[i] = 0;
			spin_unlock_irqrestore(&uids_lock, flags);
			pr_warn("%s: uid = %d found and removed\n",
				__func__, uid);
			return true;
		}
	}
	spin_unlock_irqrestore(&uids_lock, flags);

	return false;
}

/* ------------------------------------------------------------ netfilter */

static unsigned int hiber_nf_ipv4v6_in(void *priv, struct sk_buff *skb,
				       const struct nf_hook_state *state)
{
	unsigned int thoff = 0;
	__be16 frag_off = 0;
	struct sock *sk;
	uid_t uid;
	u8 ver;

	if (!skb || !state || !skb->len) {
		pr_err("%s, buffer empty\n", __func__);
		return NF_ACCEPT;
	}

	if (state->hook != NF_INET_LOCAL_IN || !state->in)
		return NF_ACCEPT;

	ver = skb_network_header(skb)[0] & 0xf0;
	if (ver == 0x60) {
		if (ipv6_find_hdr(skb, &thoff, -1, &frag_off, NULL) != IPPROTO_TCP)
			return NF_ACCEPT;
	} else if (ver == 0x40) {
		if (ip_hdr(skb)->protocol != IPPROTO_TCP)
			return NF_ACCEPT;
	} else {
		return NF_ACCEPT;
	}

	sk = skb_to_full_sk(skb);
	if (!sk || !sk_fullsock(sk) || !sk->sk_socket)
		return NF_ACCEPT;

	uid = __kuid_val(SOCK_INODE(sk->sk_socket)->i_uid);
	if (uid < FIRST_APP_UID)
		return NF_ACCEPT;

	if (!hiber_find_remove_monitored_uid(uid))
		return NF_ACCEPT;

	if (hiber_report(PKG, -1, -1, -1, uid, "PKG", -1))
		pr_err_ratelimited("%s: hiber_report PKG failed!, uid = %d\n",
				   __func__, uid);

	return NF_ACCEPT;
}

static const struct nf_hook_ops hiber_nf_ops[] = {
	{
		.hook		= hiber_nf_ipv4v6_in,
		.pf		= NFPROTO_IPV4,
		.hooknum	= NF_INET_LOCAL_IN,
		.priority	= 226,
	},
	{
		.hook		= hiber_nf_ipv4v6_in,
		.pf		= NFPROTO_IPV6,
		.hooknum	= NF_INET_LOCAL_IN,
		.priority	= 226,
	},
};

static void hiber_netfilter_deinit(void)
{
	struct net *net;

	rtnl_lock();
	for_each_net(net)
		nf_unregister_net_hooks(net, hiber_nf_ops, ARRAY_SIZE(hiber_nf_ops));
	rtnl_unlock();
}

static int hiber_netfilter_init(void)
{
	unsigned long flags;
	struct net *net;
	int ret = 0;

	spin_lock_init(&uids_lock);
	spin_lock_irqsave(&uids_lock, flags);
	memset(monitored_uids, 0, sizeof(monitored_uids));
	spin_unlock_irqrestore(&uids_lock, flags);

	rtnl_lock();
	for_each_net(net) {
		ret = nf_register_net_hooks(net, hiber_nf_ops, ARRAY_SIZE(hiber_nf_ops));
		if (ret) {
			pr_err("%s: register netfilter hooks failed!\n", __func__);
			rtnl_unlock();
			rtnl_lock();
			for_each_net(net)
				nf_unregister_net_hooks(net, hiber_nf_ops,
							ARRAY_SIZE(hiber_nf_ops));
			ret = -1;
			break;
		}
	}
	rtnl_unlock();

	return ret;
}

/* --------------------------------------------------- frozen transactions */

static void hiber_check_uid_proc_status_debug(struct binder_proc *proc,
					      enum hiber_msg_type type)
{
	struct binder_thread *thread = NULL;
	struct binder_work *w;
	struct binder_transaction *t;
	struct rb_node *n;
	int caller_pid, target_pid, target_uid;

	spin_lock(&proc->inner_lock);
	for (n = rb_first(&proc->threads); n; n = rb_next(n)) {
		thread = rb_entry(n, struct binder_thread, rb_node);
		if (!thread->task)
			continue;

		list_for_each_entry(w, &thread->todo, entry) {
			if (w->type != BINDER_WORK_TRANSACTION)
				continue;
			t = container_of(w, struct binder_transaction, work);
			spin_lock(&t->lock);
			if (t->to_thread != thread) {
				spin_unlock(&t->lock);
				continue;
			}
			if (t->from && t->from->proc && t->from->proc->tsk)
				caller_pid = t->from->proc->tsk->tgid;
			else
				caller_pid = -1;
			if (thread) {
				target_pid = thread->proc->pid;
				target_uid = hiber_task_uid(t->to_thread->task);
			} else {
				target_pid = -1;
				target_uid = -1;
			}
			spin_unlock(&t->lock);
			hiber_report(type, caller_pid, __kuid_val(t->sender_euid),
				     target_pid, target_uid,
				     "FROZEN_TRANS_THREAD", t->need_reply & 1);
		}

		t = thread->transaction_stack;
		if (t) {
			spin_lock(&t->lock);
			if (t->to_thread == thread) {
				if (t->from && t->from->proc && t->from->proc->tsk)
					caller_pid = t->from->proc->tsk->tgid;
				else
					caller_pid = -1;
				target_pid = thread->proc->pid;
				target_uid = hiber_task_uid(t->to_thread->task);
				spin_unlock(&t->lock);
				hiber_report(type, caller_pid,
					     __kuid_val(t->sender_euid),
					     target_pid, target_uid,
					     "FROZEN_TRANS_STACK", t->need_reply & 1);
			} else {
				spin_unlock(&t->lock);
			}
		}
	}

	if (proc->tsk && !list_empty(&proc->todo)) {
		list_for_each_entry(w, &proc->todo, entry) {
			if (w->type != BINDER_WORK_TRANSACTION)
				continue;
			t = container_of(w, struct binder_transaction, work);
			spin_lock(&t->lock);
			if (t->to_thread != thread) {
				spin_unlock(&t->lock);
				continue;
			}
			if (t->from && t->from->proc && t->from->proc->tsk)
				caller_pid = t->from->proc->tsk->tgid;
			else
				caller_pid = -1;
			if (thread) {
				target_pid = thread->proc->pid;
				target_uid = hiber_task_uid(t->to_thread->task);
			} else {
				target_pid = -1;
				target_uid = -1;
			}
			spin_unlock(&t->lock);
			hiber_report(type, caller_pid, __kuid_val(t->sender_euid),
				     target_pid, target_uid,
				     "FROZEN_TRANS_PROC", t->need_reply & 1);
		}
	}
	spin_unlock(&proc->inner_lock);
}

static void hiber_check_frozen_transcation(int uid, enum hiber_msg_type type)
{
	struct binder_proc *proc;
	struct binder_thread *thread;
	struct binder_transaction *t;
	struct rb_node *n;
	int target_uid;

	if (uid == HIBER_DEBUG_ON_UID)
		g_hiber_debug = true;
	else if (uid == HIBER_DEBUG_OFF_UID)
		g_hiber_debug = false;

	if (!binder_procs || !binder_procs_lock)
		return;

	mutex_lock(binder_procs_lock);
	hlist_for_each_entry(proc, binder_procs, proc_node) {
		if (hiber_task_uid(proc->tsk) != uid)
			continue;

		if (g_hiber_debug) {
			hiber_check_uid_proc_status_debug(proc, type);
			continue;
		}

		spin_lock(&proc->inner_lock);
		for (n = rb_first(&proc->threads); n; n = rb_next(n)) {
			thread = rb_entry(n, struct binder_thread, rb_node);
			if (!thread->task)
				continue;

			target_uid = hiber_task_uid(thread->task);
			if (!list_empty(&thread->todo)) {
				spin_unlock(&proc->inner_lock);
				hiber_report(type, -1, -1, -1, target_uid,
					     "FROZEN_TRANS_THREAD", 1);
				goto next_proc;
			}

			t = thread->transaction_stack;
			if (t) {
				struct binder_thread *to_thread;

				spin_lock(&t->lock);
				to_thread = t->to_thread;
				spin_unlock(&t->lock);
				if (to_thread == thread) {
					spin_unlock(&proc->inner_lock);
					hiber_report(type, -1, -1, -1, target_uid,
						     "FROZEN_TRANS_STACK", 1);
					goto next_proc;
				}
			}
		}

		if (proc->tsk && !list_empty(&proc->todo)) {
			target_uid = hiber_task_uid(proc->tsk);
			spin_unlock(&proc->inner_lock);
			hiber_report(type, -1, -1, -1, target_uid,
				     "FROZEN_TRANS_PROC", 1);
		} else {
			spin_unlock(&proc->inner_lock);
		}
next_proc:
		;
	}
	mutex_unlock(binder_procs_lock);
}

/* ------------------------------------------------------ netlink receive */

static void hiber_handler(struct sk_buff *skb)
{
	struct hiber_message *msg;
	struct nlmsghdr *nlh;

	if (!skb) {
		pr_err("%s %s: recv skb NULL!\n", HIBER_TAG, __func__);
		return;
	}

	if (skb->len < NLMSG_HDRLEN)
		return;

	nlh = nlmsg_hdr(skb);
	msg = nlmsg_data(nlh);
	if (g_hiber_debug)
		pr_err("%s [%s] type=%d, port=%d, caller_uid=%d, caller_pid=%d, target_pid=%d, target_uid=%d, pkg_cmd=%d, code=%d, rpc_name=%s.\n",
		       HIBER_TAG, __func__, msg->type, msg->port,
		       msg->caller_uid, msg->caller_pid, msg->target_pid,
		       msg->target_uid, msg->pkg_cmd, msg->code, msg->rpc_name);

	if (nlh->nlmsg_len - NLMSG_HDRLEN < sizeof(*msg)) {
		pr_err("%s %s: hiber_message len check faied! len = %d\tmin_expected_len = %lu!\n",
		       HIBER_TAG, __func__, nlh->nlmsg_len - NLMSG_HDRLEN,
		       sizeof(*msg));
		return;
	}

	if (msg->port < 0) {
		pr_err("%s %s: portid = %d invalid!\n",
		       HIBER_TAG, __func__, msg->port);
		return;
	}

	if (msg->type >= MSG_TYPE_MAX) {
		pr_err("%s %s: type = %d invalid!\n",
		       HIBER_TAG, __func__, msg->type);
		return;
	}

	if (hiber_deamon_port == -1 && msg->type != LOOP_BACK) {
		pr_err("%s %s: handshake not setup, type = %d!\n",
		       HIBER_TAG, __func__, msg->type);
		return;
	}

	switch (msg->type) {
	case FROZEN_TRANS:
		pr_err("%s %s: --> FROZEN_TRANS, uid = %d\n",
		       HIBER_TAG, __func__, msg->target_uid);
		hiber_check_frozen_transcation(msg->target_uid, msg->type);
		break;
	case PKG:
		pr_err("%s %s: --> PKG, uid = %d, pkg_cmd = %d\n",
		       HIBER_TAG, __func__, msg->target_uid, msg->pkg_cmd);
		hiber_network_cmd_parse(msg->target_uid, msg->pkg_cmd);
		break;
	case LOOP_BACK:
		hiber_deamon_port = msg->port;
		hiber_report(LOOP_BACK, -1, -1, -1, -1, "loop back", -1);
		pr_err("%s %s: --> LOOP_BACK, port = %d\n",
		       HIBER_TAG, __func__, msg->port);
		break;
	default:
		pr_err("%s %s: hiber_messag type invalid (%d)\n",
		       HIBER_TAG, __func__, msg->type);
		break;
	}
}

/* --------------------------------------------------------- vendor hooks */

static void binder_preset_handler(void *data, struct hlist_head *hhead,
				  struct mutex *lock, struct binder_proc *proc)
{
	if (!binder_procs)
		binder_procs = hhead;
	if (!binder_procs_lock)
		binder_procs_lock = lock;
}

/*
 * Copy the interface token (UTF-16 rpc name) out of a binder parcel.
 * The parcel carries strict-mode, work-source and header words before the
 * length-prefixed string16, so the characters start at byte 0x10.
 */
static void hiber_get_rpc_name(struct binder_transaction_data *tr, char *name)
{
	char buf[HIBER_RPC_NAME_LEN] = {};
	size_t len = min_t(size_t, tr->data_size, HIBER_RPC_NAME_LEN);
	size_t i, n = 0;

	if (copy_from_user(buf, (const void __user *)(uintptr_t)tr->data.ptr.buffer, len))
		return;
	if (len <= 0x11)
		return;

	for (i = 0x10; i + 1 < len && n < HIBER_RPC_NAME_LEN; i += 2) {
		if (!buf[i])
			break;
		name[n++] = buf[i];
	}
	if (n == HIBER_RPC_NAME_LEN)
		name[HIBER_RPC_NAME_LEN - 1] = '\0';
}

static void binder_trans_handler(void *data, struct binder_proc *target_proc,
				 struct binder_proc *proc,
				 struct binder_thread *thread,
				 struct binder_transaction_data *tr)
{
	char name[HIBER_RPC_NAME_LEN] = {};

	if (!target_proc)
		return;

	if (!(tr->flags & TF_ONE_WAY)) {
		if (hiber_task_uid(target_proc->tsk) > FIRST_APP_UID &&
		    proc->pid != target_proc->pid &&
		    hiber_is_frozen_tg(target_proc->tsk)) {
			if (g_hiber_debug) {
				hiber_get_rpc_name(tr, name);
				pr_err("HiberK: report sync-binder, caller_pid = %d, caller_uid = %d, buf=%s, code=%d.\n",
				       proc->tsk->tgid, hiber_task_uid(proc->tsk),
				       name, tr->code);
			}
			hiber_report(SYNC_BINDER, proc->tsk->tgid,
				     hiber_task_uid(proc->tsk),
				     target_proc->tsk->tgid,
				     hiber_task_uid(target_proc->tsk),
				     "SYNC_BINDER", -1);
		}
	} else if (hiber_task_uid(target_proc->tsk) > FIRST_APP_UID &&
		   proc->pid != target_proc->pid &&
		   hiber_is_frozen_tg(target_proc->tsk)) {
		hiber_get_rpc_name(tr, name);
		hiber_report(ASYNC_BINDER, proc->tsk->tgid,
			     hiber_task_uid(proc->tsk),
			     target_proc->tsk->tgid,
			     hiber_task_uid(target_proc->tsk), name, tr->code);
	}
}

static void binder_reply_handler(void *data, struct binder_proc *target_proc,
				 struct binder_proc *proc,
				 struct binder_thread *thread,
				 struct binder_transaction_data *tr)
{
	char name[HIBER_RPC_NAME_LEN] = {};

	if (!target_proc)
		return;

	if (hiber_task_uid(target_proc->tsk) > FIRST_APP_UID &&
	    proc->pid != target_proc->pid &&
	    hiber_is_frozen_tg(target_proc->tsk)) {
		if (g_hiber_debug) {
			hiber_get_rpc_name(tr, name);
			pr_err("HiberK: reply-report sync-binder, caller_pid = %d, caller_uid = %d, buf=%s, code=%d.\n",
			       proc->tsk->tgid, hiber_task_uid(proc->tsk),
			       name, tr->code);
		}
		hiber_report(SYNC_BINDER, proc->tsk->tgid,
			     hiber_task_uid(proc->tsk),
			     target_proc->tsk->tgid,
			     hiber_task_uid(target_proc->tsk),
			     "SYNC_BINDER", -1);
	}
}

static void binder_alloc_handler(void *data, size_t size,
				 size_t *free_async_space, int is_async,
				 bool *should_fail)
{
	struct binder_alloc *alloc =
		container_of(free_async_space, struct binder_alloc, free_async_space);
	struct task_struct *p;

	if (!is_async)
		return;

	if (alloc->free_async_space >= 3 * (size + sizeof(struct binder_buffer)) &&
	    alloc->free_async_space >= ((alloc->buffer_size / 2) * 9 / 10))
		return;

	rcu_read_lock();
	p = find_task_by_vpid(alloc->pid);
	if (p && hiber_is_frozen_tg(p))
		hiber_report(ASYNC_BINDER, current->tgid, hiber_task_uid(current),
			     p->tgid, hiber_task_uid(p), "free_buffer_full", -1);
	rcu_read_unlock();
}

static void send_signal_handler(void *data, int sig,
				struct task_struct *killer,
				struct task_struct *dst)
{
	if (!hiber_is_frozen_tg(dst))
		return;

	if (sig != SIGQUIT && sig != SIGABRT && sig != SIGKILL && sig != SIGTERM)
		return;

	if (hiber_report(SIGNAL, killer->tgid, hiber_task_uid(killer),
			 dst->tgid, hiber_task_uid(dst), "signal", -1) == -1)
		pr_debug("HiberK: report signal-freeze failed, sig = %d, caller = %d, target_uid = %d\n",
			 sig, killer->tgid, hiber_task_uid(dst));
}

static int register_hiber_vendor_hooks(void)
{
	int ret;

	ret = register_trace_android_vh_binder_preset(binder_preset_handler, NULL);
	if (ret) {
		pr_err("%s register_trace_android_vh_binder_preset failed, rc=%d\n",
		       HIBER_TAG, ret);
		return ret;
	}

	ret = register_trace_android_vh_binder_trans(binder_trans_handler, NULL);
	if (ret) {
		pr_err("%s register_trace_android_vh_binder_trans failed, rc=%d\n",
		       HIBER_TAG, ret);
		return ret;
	}

	ret = register_trace_android_vh_binder_reply(binder_reply_handler, NULL);
	if (ret) {
		pr_err("%s register_trace_android_vh_binder_reply failed, rc=%d\n",
		       HIBER_TAG, ret);
		return ret;
	}

	ret = register_trace_android_vh_binder_alloc_new_buf_locked(binder_alloc_handler, NULL);
	if (ret) {
		pr_err("%s register_trace_android_vh_binder_alloc_new_buf_locked failed, rc=%d\n",
		       HIBER_TAG, ret);
		return ret;
	}

	ret = register_trace_android_vh_do_send_sig_info(send_signal_handler, NULL);
	if (ret) {
		pr_err("%s register_trace_android_vh_do_send_sig_info failed, rc=%d\n",
		       HIBER_TAG, ret);
		return ret;
	}

	return 0;
}

static void unregister_hiber_vendor_hooks(void)
{
	unregister_trace_android_vh_binder_preset(binder_preset_handler, NULL);
	unregister_trace_android_vh_binder_trans(binder_trans_handler, NULL);
	unregister_trace_android_vh_binder_reply(binder_reply_handler, NULL);
	unregister_trace_android_vh_binder_alloc_new_buf_locked(binder_alloc_handler, NULL);
	unregister_trace_android_vh_do_send_sig_info(send_signal_handler, NULL);
}

/* ---------------------------------------------------------- module glue */

static int __init hiber_core_init(void)
{
	struct netlink_kernel_cfg cfg = {
		.input = hiber_handler,
	};
	int ret;

	hiber_deamon_port = -1;
	sock_handle = netlink_kernel_create(&init_net, NETLINK_HIBER, &cfg);
	if (!sock_handle) {
		pr_err("%s: create netlink socket failed!\n", __func__);
		return -1;
	}

	ret = register_hiber_vendor_hooks();
	if (ret) {
		pr_err("%s %s: vendor hook register failed!\n",
		       HIBER_TAG, __func__);
		goto err_release;
	}

	hiber_deamon_port = -1;
	if (hiber_netfilter_init() == -1) {
		pr_err("%s %s: netfilter init failed!\n",
		       HIBER_TAG, __func__);
		goto err_release;
	}

	pr_info("%s: init hiber on port (%d)-\n", HIBER_TAG, NETLINK_HIBER);
	return 0;

err_release:
	netlink_kernel_release(sock_handle);
	return -1;
}

static void __exit hiber_core_exit(void)
{
	if (sock_handle)
		netlink_kernel_release(sock_handle);
	unregister_hiber_vendor_hooks();
	hiber_netfilter_deinit();
	pr_info("%s: exit hiber on port (%d)-\n", HIBER_TAG, NETLINK_HIBER);
}

module_init(hiber_core_init);
module_exit(hiber_core_exit);
MODULE_LICENSE("GPL");
