/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __GS201_SLEEP_H
#define __GS201_SLEEP_H

#include <linux/firmware/samsung/gs201-acpm.h>
#include <linux/io.h>
#include <linux/types.h>

struct device;
struct regmap;

struct gs201_rails {
	u8 ctrl[4];
	u8 attempted;
	u8 verified;
	u8 restored;
};

struct gs201_wake {
	u32 eint[3];
	u32 status[2];
	u32 original[7];
	u32 durations;
	u32 bad_reg;
	u32 bad_value;
	bool routed;
	bool hint;
	bool handshake;
};

/* One in-flight transition. Only the last CPU accesses the saved state. */
struct gs201_sleep {
	struct device *dev;
	struct regmap *pmu;
	struct regmap *intr;
	struct gs201_wake wake;
	struct gs201_rails rails;
	struct acpm_handle *acpm;
	void __iomem *record;
	struct gs201_gpu *gpu;
	struct gs201_eh *eh;
	struct device *aoc;
	void __iomem *aoc_req;
	struct gs201_context *context;
	unsigned int saved;
	unsigned int changed;
	unsigned int saved_units;
	bool gating;
	u32 bus_enabled;
	u32 noc_enabled;
	struct device *pins[5];
	bool pads_ready;
	bool vcc_off;
	bool wifi_retained;
	u8 ufs_mux;
	u8 ufs_pdn;
};

static inline void gs201_mark(struct gs201_sleep *s, u32 step)
{
	/* Complete the store before attempting the operation it identifies. */
	writel(step, s->record + 4);
	readl(s->record + 4);
}

int gs201_rails_prepare(struct gs201_sleep *s, bool change);
int gs201_rails_finish(struct gs201_sleep *s);

int gs201_context_init(struct gs201_sleep *s);
int gs201_context_save(struct gs201_sleep *s);
int gs201_context_restore_units(struct gs201_sleep *s);
int gs201_bus_prepare(struct gs201_sleep *s);
int gs201_bus_finish(struct gs201_sleep *s);
int gs201_context_exit(struct gs201_sleep *s);

int gs201_pads_init(struct gs201_sleep *s);
int gs201_pads_check(struct gs201_sleep *s);
int gs201_pads_restore(struct gs201_sleep *s);

int gs201_wake_init(struct gs201_sleep *s);
int gs201_aoc_check(struct gs201_sleep *s, u32 requests);
int gs201_wake_check(struct gs201_sleep *s);
int gs201_read_wakeup(struct gs201_sleep *s);
int gs201_check_hint(struct gs201_sleep *s);
int gs201_wake_arm(struct gs201_sleep *s);
int gs201_wake_enter(struct gs201_sleep *s);
int gs201_wake_disarm(struct gs201_sleep *s, bool collapsed);

int gs201_gpu_init(struct gs201_sleep *s);
int gs201_gpu_save(struct gs201_sleep *s);
int gs201_gpu_down(struct gs201_sleep *s);
int gs201_gpu_up(struct gs201_sleep *s);

int gs201_domain_switch(struct gs201_sleep *s, u32 domain, bool on);
int gs201_domain_context(u32 tzpc, bool restore);
int gs201_eh_init(struct gs201_sleep *s);
int gs201_eh_down(struct gs201_sleep *s);
int gs201_eh_up(struct gs201_sleep *s);

#endif
