/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Google security chip (GSC, Titan M2) behind /dev/gsc0. The structures and
 * numbers are those of Google's kernels (include/linux/gsc.h), whose
 * libnos_datagram_citadel uses them.
 *
 * Copyright (C) 2020 Google Inc
 */
#ifndef _UAPI_LINUX_GSC_H
#define _UAPI_LINUX_GSC_H

#include <linux/types.h>

#define GSC_IOC_MAGIC		'c'

/**
 * struct gsc_ioc_nos_call_req - one call of an application on the chip
 * @app_id: the application
 * @reserved: 0
 * @params: the application's method
 * @arg_len: bytes of arguments in @buf
 * @buf: user pointer to the arguments, replaced by the reply
 * @reply_len: room for the reply in @buf; out: its length
 * @call_status: out: the application's status, 0 for success
 */
struct gsc_ioc_nos_call_req {
	__u8 app_id;
	__u8 reserved;
	__u16 params;
	__u32 arg_len;
	__u64 buf;
	__u32 reply_len;
	__u32 call_status;
};

#define GSC_IOC_GSA_NOS_CALL	_IOW(GSC_IOC_MAGIC, 3, \
				     struct gsc_ioc_nos_call_req)

#endif /* _UAPI_LINUX_GSC_H */
