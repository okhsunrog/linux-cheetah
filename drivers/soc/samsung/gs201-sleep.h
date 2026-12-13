/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __GS201_SLEEP_H
#define __GS201_SLEEP_H

#include <linux/firmware/samsung/gs201-acpm.h>
#include <linux/io.h>
#include <linux/types.h>

struct device;
struct regmap;

/* One in-flight transition. Only the last CPU accesses the saved state. */
struct gs201_sleep {
	struct device *dev;
	struct regmap *pmu;
	struct acpm_handle *acpm;
	void __iomem *record;
	struct gs201_gpu *gpu;
};

static inline void gs201_mark(struct gs201_sleep *s, u32 step)
{
	/* Complete the store before attempting the operation it identifies. */
	writel(step, s->record + 4);
	readl(s->record + 4);
}

int gs201_gpu_init(struct gs201_sleep *s);
int gs201_gpu_save(struct gs201_sleep *s);
int gs201_gpu_down(struct gs201_sleep *s);
int gs201_gpu_up(struct gs201_sleep *s);

#endif
