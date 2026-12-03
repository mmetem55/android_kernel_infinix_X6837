/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/* tran_faceguard uapi: /dev/tran_faceguard, used only by the face HAL (hal_face_default). */
#ifndef _TRAN_FACEGUARD_UAPI_H
#define _TRAN_FACEGUARD_UAPI_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define FG_MAGIC 'F'

/* capability bits (FG_IOC_CAPS) */
#define FG_CAP_SENSOR_AUDIT	(1u << 0)	/* front sensor power events are really being observed */
#define FG_CAP_SEAL		(1u << 1)	/* device-bound sealing key available */

/* lockout states */
#define FG_LOCK_NONE		0
#define FG_LOCK_TIMED		1
#define FG_LOCK_PERMANENT	2

/*
 * Liveness session: SESSION_BEGIN must precede opening the camera; ATTEST is granted only if the front sensor was
 * powered up after the session began and is still streaming. Refused while the kernel lockout is active.
 */
struct fg_session {
	__u64 nonce;
	__u32 front_on_cnt;
	__u32 flags;
};

struct fg_attest {
	__u64 nonce;		/* in */
	__u8  data[32];		/* in: bound into the MAC (operation id, enrollment id, ...) */
	__u8  mac[32];		/* out: HMAC-SHA256(boot key, nonce | data | sensor counters) */
	__u32 flags;		/* out */
	__u32 pad;
};

struct fg_lockout {
	__u32 state;		/* FG_LOCK_* */
	__u32 failures;
	__u64 remaining_ms;
};

struct fg_seal {
	__u64 in;		/* user pointer */
	__u64 out;		/* user pointer */
	__u32 in_len;
	__u32 out_cap;
	__u32 out_len;		/* out */
	__u32 user;		/* android user id, bound into the blob */
};

#define FG_SEAL_MAX		(2u * 1024 * 1024)
#define FG_SEAL_OVERHEAD	(4 + 4 + 4 + 16 + 12 + 16)

#define FG_IOC_CAPS		_IOR(FG_MAGIC, 0, __u32)
#define FG_IOC_SESSION_BEGIN	_IOR(FG_MAGIC, 1, struct fg_session)
#define FG_IOC_ATTEST		_IOWR(FG_MAGIC, 2, struct fg_attest)
#define FG_IOC_LOCKOUT_QUERY	_IOR(FG_MAGIC, 3, struct fg_lockout)
#define FG_IOC_LOCKOUT_FAIL	_IOR(FG_MAGIC, 4, struct fg_lockout)
#define FG_IOC_LOCKOUT_OK	_IO(FG_MAGIC, 5)
#define FG_IOC_LOCKOUT_RESET	_IO(FG_MAGIC, 6)
#define FG_IOC_SEAL		_IOWR(FG_MAGIC, 7, struct fg_seal)
#define FG_IOC_UNSEAL		_IOWR(FG_MAGIC, 8, struct fg_seal)

#endif
