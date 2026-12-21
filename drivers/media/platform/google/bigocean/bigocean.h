/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/* Bring-up interface of the Google BigOcean AV1 decoder, after the vendor's uapi/linux/bigo.h */
#ifndef _BIGOCEAN_H_
#define _BIGOCEAN_H_

#include <linux/ioctl.h>
#include <linux/types.h>

#define BIGO_REGS_SIZE	0x550

struct bigo_ioc_regs {
	__u64 regs;		/* user pointer, BIGO_REGS_SIZE bytes, written back */
	__u32 regs_size;
	__u32 pad;
};

struct bigo_ioc_mapping {
	__s32 fd;		/* dma-buf */
	__u32 iova;		/* out */
	__u32 offset;
	__u32 size;
};

#define BIGO_IOCX_PROCESS	_IOWR('B', 0, struct bigo_ioc_regs)
#define BIGO_IOCX_MAP		_IOWR('B', 2, struct bigo_ioc_mapping)
#define BIGO_IOCX_UNMAP		_IOW('B', 3, struct bigo_ioc_mapping)
#define BIGO_IOCX_SET_RATE	_IO('B', 16)	/* argument: Hz */

#endif
