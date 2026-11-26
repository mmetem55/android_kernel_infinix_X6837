/* SPDX-License-Identifier: GPL-2.0 */
#ifndef __TNEK_H__
#define __TNEK_H__

#include <linux/list.h>
#include <linux/types.h>

#define TNEK_TAG_LEN		0x1e
#define TNEK_DESC_LEN		0x100
#define TNEK_DATA_LEN		1000
#define TNEK_QUEUE_MAX		10

/* Payload exchanged with userspace through /dev/tnek (1000 bytes). */
struct tnek_api {
	char tag[0x20];
	s64 type;
	s32 pid;
	char desc[TNEK_DESC_LEN];
	char reserved[TNEK_DATA_LEN - 0x20 - 8 - 4 - TNEK_DESC_LEN];
};

struct tnek_api_list_node {
	struct list_head list;
	union {
		struct tnek_api api;
		char data[TNEK_DATA_LEN];
	};
};

int tnek_api_init(void);
void tnek_api_exit(void);
void tnek_caller_api(const char *tag, s64 type, int pid, const char *desc);
struct tnek_api_list_node *tnek_get_node_from_list(void);
void tnek_free_node(struct tnek_api_list_node *node);
int tnek_get_tne_queue_len(void);

#endif
