/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __GS201_PINCTRL_H
#define __GS201_PINCTRL_H

#include <linux/types.h>

struct device;

struct gs201_pin_state {
	u32 func;
	u32 data;
	u32 con_pdn;
	u32 pud_pdn;
};

int gs201_pinctrl_saved(struct device *dev, const char *name, struct gs201_pin_state *state);
int gs201_pinctrl_restore(struct device *dev);

#endif
