/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Transsion "tranlog" logging framework: kernel side API.
 *
 * Reconstructed from transsion_tranlog.ko.
 */

#ifndef TRANSSION_TRANLOG_H
#define TRANSSION_TRANLOG_H

#include <linux/notifier.h>
#include <linux/types.h>

/* value types of struct tranlog_msg items */
enum tranlog_msg_type {
	TRANLOG_MSG_INT = 1,
	TRANLOG_MSG_STRING = 2,
	TRANLOG_MSG_LONG = 4,
	TRANLOG_MSG_LL = 5,
};

/*
 * A message is a singly linked list of key/value items.  alloc_msg() returns
 * an empty head item; msg_put_*() append to the tail, so every call takes the
 * address of the head pointer.
 */
struct tranlog_msg {
	char *key;
	char *value;
	int type;
	struct tranlog_msg *next;
};

extern struct tranlog_msg *alloc_msg(void);
extern void free_msg(struct tranlog_msg **msg);
extern void msg_put_int(struct tranlog_msg **msg, const char *key, int val);
extern void msg_put_long(struct tranlog_msg **msg, const char *key, long val);
extern void msg_put_ll(struct tranlog_msg **msg, const char *key, long long val);
extern void msg_put_string(struct tranlog_msg **msg, const char *key,
			   const char *val);
extern void submit_msg(struct tranlog_msg **msg, int version, u64 id,
		       const char *tag);

extern int tranlog_local(const char *tag, const char *fmt, ...);
extern void tranlog_local_log_nodel(const char *tag, const char *fmt, ...);
extern int tranlog_dump(const char *tag, const char *fmt, ...);
extern int tranlog_dump_trigger(const char *tag);
extern void tranlog_setnv_string(const char *tag, const char *fmt, ...);
extern void tranlog_setnv_s32(const char *name, int val, int level);
extern void tranlog_setnv_s64(const char *name, long long val, int level);
extern int tranlog_getnv_s32(const char *name, int def);
extern long tranlog_getnv_s64(const char *name, int def);
extern int set_nv_watchlist(const char *name, unsigned int type);

extern bool is_tid_enable(long long tid);
extern void register_athena_notifier(struct notifier_block *nb);
extern void unregister_athena_notifier(struct notifier_block *nb);

extern int register_cloudengine_notifier(char *id, char *ver,
					 struct notifier_block *nb);
extern void unregister_cloudengine_notifier(char *id,
					    struct notifier_block *nb);
extern void cloudengine_feed_back(char *id, int state);
extern char *cloudengine_getConfig(char *id);
extern char *cloudengine_getStringByID(char *id, char *key);
extern char *cloudengine_getStringByContent(char *content, char *key);
extern int cloudengine_getIntByID(char *id, char *key);
extern int cloudengine_getIntByContent(char *content, char *key);

#endif /* TRANSSION_TRANLOG_H */
