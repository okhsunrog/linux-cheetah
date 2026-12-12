/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Interface between the gs201 DECON driver and the DSIM command path: the
 * DECON driver owns the CRTC and its mode, the DSIM driver owns the link
 * timers and the panel behind it.
 */
#ifndef __GS_DSIM_H__
#define __GS_DSIM_H__

#include <linux/types.h>

#include "gs-wake.h"

struct device;
struct device_node;
struct gs_dsim;

struct gs_dsim *gs_dsim_get(struct device *consumer, struct device_node *np);
void gs_dsim_put(struct gs_dsim *dsim);

unsigned int gs_dsim_refresh_rate(struct gs_dsim *dsim);
bool gs_dsim_can_set_refresh_rate(struct gs_dsim *dsim, unsigned int hz);
int gs_dsim_set_refresh_rate(struct gs_dsim *dsim, unsigned int hz);

int gs_dsim_panel_sleep(struct gs_dsim *dsim);
int gs_dsim_panel_sleep_sync(struct gs_dsim *dsim, int (*wait_te)(void *), void *data);
int gs_dsim_panel_wake(struct gs_dsim *dsim, bool enable);

void gs_dsim_wake_event(struct gs_dsim *dsim, enum gs_wake_event event, int value);

bool gs_dsim_take_underrun(struct gs_dsim *dsim);

#endif /* __GS_DSIM_H__ */
