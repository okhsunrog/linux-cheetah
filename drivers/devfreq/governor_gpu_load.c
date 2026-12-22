// SPDX-License-Identifier: GPL-2.0-only
/*
 * devfreq governor for GPUs that draw frames.
 *
 * simple_ondemand asks for the highest rate as soon as the device is busy for
 * longer than a threshold. A compositor's frame crosses it on the lowest
 * rates while it is still ready long before the display takes it, and a jump
 * to the top costs the GPU's highest voltage and, on gs201, the highest memory
 * rate too.
 *
 * This one asks for the rate at which the same work would keep the GPU busy for
 * target_load percent of the time. A GPU that is busy all the time says nothing
 * about how much work waits, so then the rate doubles, period by period. Up is
 * immediate, down waits until the load has been lower for hold_ms.
 */

#include <linux/devfreq.h>
#include <linux/devfreq-governor.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>

static unsigned int target_load = 65;
module_param(target_load, uint, 0644);
MODULE_PARM_DESC(target_load, "Share of the time the device should be busy, in percent (default: 65)");

static unsigned int full_load = 92;
module_param(full_load, uint, 0644);
MODULE_PARM_DESC(full_load, "From this load on the rate doubles, in percent (default: 92)");

static unsigned int hold_ms = 100;
module_param(hold_ms, uint, 0644);
MODULE_PARM_DESC(hold_ms, "How long the load has to be lower before the rate goes down (default: 100)");

static int gpu_load_target(struct devfreq *df, unsigned long *freq)
{
	unsigned long *hold_until = df->governor_data;
	struct devfreq_dev_status *stat;
	unsigned long want;
	unsigned int load;
	int ret;

	ret = devfreq_update_stats(df);
	if (ret)
		return ret;

	stat = &df->last_status;
	if (!stat->total_time || !stat->current_frequency) {
		*freq = DEVFREQ_MAX_FREQ;
		return 0;
	}

	load = div64_u64(100ULL * stat->busy_time, stat->total_time);
	if (load >= READ_ONCE(full_load))
		want = 2 * stat->current_frequency;
	else
		want = div_u64((u64)stat->current_frequency * load,
			       max(READ_ONCE(target_load), 1U));

	if (want >= stat->current_frequency)
		*hold_until = jiffies + msecs_to_jiffies(READ_ONCE(hold_ms));
	else if (time_before(jiffies, *hold_until))
		want = stat->current_frequency;

	/* the core rounds up to an operating point and applies the limits */
	*freq = want;

	return 0;
}

static int gpu_load_event(struct devfreq *df, unsigned int event, void *data)
{
	switch (event) {
	case DEVFREQ_GOV_START:
		df->governor_data = kzalloc(sizeof(unsigned long), GFP_KERNEL);
		if (!df->governor_data)
			return -ENOMEM;
		*(unsigned long *)df->governor_data = jiffies;
		devfreq_monitor_start(df);
		break;
	case DEVFREQ_GOV_STOP:
		devfreq_monitor_stop(df);
		kfree(df->governor_data);
		df->governor_data = NULL;
		break;
	case DEVFREQ_GOV_UPDATE_INTERVAL:
		devfreq_update_interval(df, data);
		break;
	case DEVFREQ_GOV_SUSPEND:
		devfreq_monitor_suspend(df);
		break;
	case DEVFREQ_GOV_RESUME:
		devfreq_monitor_resume(df);
		break;
	}

	return 0;
}

static struct devfreq_governor gpu_load_governor = {
	.name = "gpu_load",
	.attrs = DEVFREQ_GOV_ATTR_POLLING_INTERVAL | DEVFREQ_GOV_ATTR_TIMER,
	.get_target_freq = gpu_load_target,
	.event_handler = gpu_load_event,
};

static int __init gpu_load_init(void)
{
	return devfreq_add_governor(&gpu_load_governor);
}
subsys_initcall(gpu_load_init);

static void __exit gpu_load_exit(void)
{
	WARN_ON(devfreq_remove_governor(&gpu_load_governor));
}
module_exit(gpu_load_exit);

MODULE_DESCRIPTION("devfreq governor that keeps a GPU at a target load");
MODULE_LICENSE("GPL");
