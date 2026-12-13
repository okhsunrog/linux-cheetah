/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __GS201_ACPM_H
#define __GS201_ACPM_H

#include <linux/types.h>

struct acpm_handle;

struct gs201_sleep_stats {
	u32 early;
	u32 soc_down;
	u32 mif_down;
	u32 mif_requests;
	u32 mif_always_on;
};

int gs201_acpm_sleep_stats(struct acpm_handle *handle, struct gs201_sleep_stats *stats);
int gs201_acpm_check_idle(struct acpm_handle *handle);

#endif
