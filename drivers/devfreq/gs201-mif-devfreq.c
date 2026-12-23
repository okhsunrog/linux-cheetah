// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google gs201 memory interface (MIF) frequency scaling.
 *
 * The MIF clock (DRAM controller and PHY) is an ACPM DVFS domain. Left
 * alone it stays at the rate the bootloader sets, 2028 MHz. gs201 has no
 * mainline driver for its bus traffic counters, so this driver estimates
 * the bandwidth needed from what the bus masters are doing: each CPU
 * cluster asks for a MIF rate that goes with its frequency, but only while
 * one of its CPUs is busy, and the GPU asks for one that goes with its
 * clock while it is powered. The highest request wins; going up is
 * immediate, going down waits for GS201_MIF_HOLD_MS.
 *
 * Without the busy condition the little cores, which ramp up for every
 * display frame while mostly idle, keep the MIF at 2028 MHz most of the
 * time.
 *
 * A busy CPU does not always need the memory: most of the time it works from
 * its caches. So its performance counters lower the request to the rate at
 * which it would lose no more than max_slowdown. The vendor's kernel counts
 * cache misses for that. Misses alone do not tell a CPU that waits for each of
 * them from one whose prefetcher has them on the way, so this driver counts the
 * cycles spent waiting for data and for instructions, and takes the part of
 * them that the misses of the last cache stand for.
 *
 * The first touch is served before any of them is busy, at a MIF rate where
 * a cache miss takes 1200 ns instead of 250. So a touch raises the rate too,
 * and wakes the GPU, which the first frame needs.
 *
 * The INT domain, the bus of the peripherals, has to go up with the MIF:
 * the vendor's mif_int_map. It is raised before the MIF and lowered after.
 *
 * Other consumers of the MIF clock keep their floors: the display
 * controller asks for a minimum with clk_set_min_rate() while it sends
 * frames, and the clock core never sets a rate below it. The rate reported
 * (cur_freq, trans_stat) is the one the floors leave.
 */

#include <linux/array_size.h>
#include <linux/clk.h>
#include <linux/cpuhotplug.h>
#include <linux/cpufreq.h>
#include <linux/devfreq.h>
#include <linux/devfreq-governor.h>
#include <linux/device.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/perf_event.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/units.h>
#include <linux/workqueue.h>

/* A cluster asks for MIF only if its busiest CPU was busy this share, %. */
#define GS201_MIF_BUSY_PCT	40
/* Time the requests must stay lower before the rate goes down. */
#define GS201_MIF_HOLD_MS	200
/* How often the cached MIF rate is read back from the firmware. */
#define GS201_MIF_RESYNC_MS	1000
/* The GPU stays awake this long after a touch, for a frame to come. */
#define GS201_MIF_GPU_MS	150
/* The highest MIF rate that works with the INT rate the firmware leaves. */
#define GS201_MIF_MAX_NO_INT_KHZ	2028000
/*
 * That INT rate, and Android's at idle. The map goes lower, but there PCIe
 * and others vote for this much.
 */
#define GS201_MIF_INT_MIN_KHZ		200000U

static unsigned int touch_khz = 1352000;
module_param(touch_khz, uint, 0644);
MODULE_PARM_DESC(touch_khz, "MIF rate a touch asks for, 0 for none (default: 1352000)");

static unsigned int touch_ms = 500;
module_param(touch_ms, uint, 0644);
MODULE_PARM_DESC(touch_ms, "How long a touch asks for it (default: 500)");

static unsigned int max_slowdown = 10;
module_param(max_slowdown, uint, 0644);
MODULE_PARM_DESC(max_slowdown, "How much slower than with the fastest memory a CPU may get, %, 0 to go by its load alone (default: 10)");

/* What is counted on each CPU. */
enum gs201_mif_count {
	GS201_MIF_CYCLES,
	GS201_MIF_NO_DATA,	/* cycles without progress, waiting for data */
	GS201_MIF_NO_CODE,	/* and for instructions */
	GS201_MIF_L2_REFILL,
	GS201_MIF_L3_REFILL,
	GS201_MIF_NR_COUNTS,
};

/**
 * struct gs201_mif_counter - one performance counter of a CPU
 * @event:	perf event, NULL if the CPU is offline or has no counters
 * @count:	its value at the last reading
 * @enabled:	the time it was wanted until then
 * @running:	the part of it in which it counted: others use the PMU as well
 */
struct gs201_mif_counter {
	struct perf_event *event;
	u64 count;
	u64 enabled;
	u64 running;
};

/**
 * struct gs201_mif_vote - one row of a "from this rate up" table
 * @from_khz:	the bus master's rate, in kHz
 * @mif_khz:	the lowest MIF rate it needs from there up, in kHz
 */
struct gs201_mif_vote {
	unsigned int from_khz;
	unsigned int mif_khz;
};

/**
 * struct gs201_mif_cluster - a CPU cluster and its MIF table
 * @first_cpu:	first CPU of the cluster
 * @nr_cpus:	number of CPUs in the cluster
 * @no_data:	PMU event for the cycles spent waiting for data
 * @no_code:	PMU event for the cycles spent waiting for instructions
 * @votes:	MIF needed for each cluster frequency, ascending
 * @nr_votes:	number of rows in @votes
 */
struct gs201_mif_cluster {
	unsigned int first_cpu;
	unsigned int nr_cpus;
	unsigned int no_data;
	unsigned int no_code;
	const struct gs201_mif_vote *votes;
	unsigned int nr_votes;
};

/*
 * CPU frequency to MIF rate, from the memory latency tables of the vendor
 * kernel's gs201 device tree (gs_memlat_cl0/1/2).
 */
static const struct gs201_mif_vote gs201_cl0_votes[] = {
	{   10000,  421000 }, {  300001,  546000 }, {  574001,  676000 },
	{  738001,  845000 }, {  930001, 1014000 }, { 1098001, 1352000 },
	{ 1197001, 1539000 }, { 1328001, 1716000 }, { 1598001, 2028000 },
	{ 1803001, 2535000 },
};

static const struct gs201_mif_vote gs201_cl1_votes[] = {
	{   10000,  421000 }, {  400001,  546000 }, {  553001,  676000 },
	{  696001,  845000 }, {  799001, 1014000 }, { 1024001, 1716000 },
	{ 1491001, 2028000 }, { 1836001, 2288000 }, { 2130001, 2730000 },
};

static const struct gs201_mif_vote gs201_cl2_votes[] = {
	{   10000,  845000 }, {  100001, 1014000 }, {  851001, 1352000 },
	{ 1106001, 1539000 }, { 1277001, 1716000 }, { 1582001, 2028000 },
	{ 1826001, 2288000 }, { 2048001, 2730000 }, { 2252001, 3172000 },
};

/* Cortex-A55: waiting for a cache miss of a load, of an instruction fetch. */
#define GS201_PMU_A55_STALL_LD_CACHE	0xe9
#define GS201_PMU_A55_STALL_FE_CACHE	0xe1
/* A78 and X1. The second counts mispredicted branches too. */
#define GS201_PMU_STALL_BACKEND_MEM	0x4005
#define GS201_PMU_STALL_FRONTEND	0x23
/* Refills of the CPU's own L2 and of the L3 the clusters share. */
#define GS201_PMU_L2D_CACHE_REFILL	0x17
#define GS201_PMU_L3D_CACHE_REFILL	0x2a

static const struct gs201_mif_cluster gs201_clusters[] = {
	{ 0, 4, GS201_PMU_A55_STALL_LD_CACHE, GS201_PMU_A55_STALL_FE_CACHE,
	  gs201_cl0_votes, ARRAY_SIZE(gs201_cl0_votes) },
	{ 4, 2, GS201_PMU_STALL_BACKEND_MEM, GS201_PMU_STALL_FRONTEND,
	  gs201_cl1_votes, ARRAY_SIZE(gs201_cl1_votes) },
	{ 6, 2, GS201_PMU_STALL_BACKEND_MEM, GS201_PMU_STALL_FRONTEND,
	  gs201_cl2_votes, ARRAY_SIZE(gs201_cl2_votes) },
};

/* Latency of a load that misses all caches, measured on a big core. */
static const struct gs201_mif_latency {
	unsigned int mif_khz;
	unsigned int ns;
} gs201_mif_latencies[] = {
	{  421000, 1182 }, {  546000, 715 }, {  676000, 556 }, {  845000, 406 },
	{ 1014000,  315 }, { 1352000, 250 }, { 1539000, 228 }, { 1716000, 210 },
	{ 2028000,  188 }, { 2288000, 172 }, { 2535000, 159 }, { 2730000, 142 },
	{ 3172000,  133 },
};

/*
 * GPU shader clock to MIF rate. The vendor GPU table only pins MIF for its
 * top levels and relies on bus counters for the rest; these rows are
 * measured instead: glmark2 lost 7% with the GPU at 572 MHz and the MIF at
 * 1352 MHz, and lost nothing with them.
 */
static const struct gs201_mif_vote gs201_gpu_votes[] = {
	{ 251000, 1352000 }, { 351000, 1539000 }, { 510000, 2028000 },
	{ 848000, 3172000 },
};

/* INT rate for a MIF rate up to @mif_khz, from the vendor's device tree. */
static const struct gs201_mif_int {
	unsigned int mif_khz;
	unsigned int int_khz;
} gs201_mif_int_map[] = {
	{  546000, 100000 }, { 1014000, 155000 }, { 1352000, 200000 },
	{ 1716000, 267000 }, { 2028000, 332000 }, { 2730000, 465000 },
	{ 3172000, 533000 },
};

struct gs201_mif {
	struct devfreq *devfreq;
	struct clk *mif_clk;
	struct clk *int_clk;
	unsigned long int_rate;
	unsigned long devfreq_rate;
	struct clk *gpu_clk;
	struct device *gpu_dev;
	unsigned long boot_rate;
	unsigned long hold_until;
	unsigned long next_resync;
	u64 *prev_idle;
	u64 *prev_wall;

	struct gs201_mif_counter (*counters)[GS201_MIF_NR_COUNTS];
	struct mutex counters_lock;		/* against CPU hotplug */
	struct hlist_node cpuhp_node;
	int cpuhp_state;

	struct input_handler touch;
	struct workqueue_struct *wq;
	struct work_struct touch_work;
	struct delayed_work gpu_work;
	unsigned long touch_until;
	atomic_t gpu_held;
};

static unsigned int gs201_mif_vote(const struct gs201_mif_vote *v,
				   unsigned int n, unsigned int khz)
{
	unsigned int mif = 0, i;

	for (i = 0; i < n; i++)
		if (khz >= v[i].from_khz)
			mif = v[i].mif_khz;

	return mif;
}

/* Busy share of @cpu since the last call, in %. */
static unsigned int gs201_mif_cpu_busy(struct gs201_mif *mif, unsigned int cpu)
{
	u64 wall, idle, dw, di;

	idle = get_cpu_idle_time(cpu, &wall, 0);
	dw = wall - mif->prev_wall[cpu];
	di = idle - mif->prev_idle[cpu];

	mif->prev_wall[cpu] = wall;
	mif->prev_idle[cpu] = idle;

	return dw && di < dw ? div64_u64(100 * (dw - di), dw) : 0;
}

/* What @c counted since the last call, or would have, had it counted all the time. */
static u64 gs201_mif_count(struct gs201_mif_counter *c)
{
	u64 enabled, running, count, d;

	count = perf_event_read_value(c->event, &enabled, &running);
	d = count - c->count;
	if (running - c->running < enabled - c->enabled)
		d = running == c->running ? 0 :
		    mul_u64_u64_div_u64(d, enabled - c->enabled, running - c->running);

	c->count = count;
	c->enabled = enabled;
	c->running = running;

	return d;
}

/*
 * The share of its cycles @cpu has spent waiting for the memory since the last
 * call, in 1/1000. Negative if that is not known. After a quiet time, in which
 * nobody asked, the answer covers that time too; the next one does not.
 */
static int gs201_mif_cpu_waits(struct gs201_mif *mif, unsigned int cpu)
{
	u64 d[GS201_MIF_NR_COUNTS], waits;
	int i;

	guard(mutex)(&mif->counters_lock);

	if (!mif->counters[cpu][0].event)
		return -ENODEV;

	for (i = 0; i < GS201_MIF_NR_COUNTS; i++)
		d[i] = gs201_mif_count(&mif->counters[cpu][i]);
	if (!d[GS201_MIF_CYCLES])
		return -ENODATA;

	waits = div64_u64(1000 * (d[GS201_MIF_NO_DATA] + d[GS201_MIF_NO_CODE]),
			  d[GS201_MIF_CYCLES]);
	/* The rest of the refills came from the L3, which has its own clock. */
	if (d[GS201_MIF_L3_REFILL] < d[GS201_MIF_L2_REFILL])
		waits = div64_u64(waits * d[GS201_MIF_L3_REFILL], d[GS201_MIF_L2_REFILL]);

	return min(waits, 1000);
}

/*
 * The lowest MIF rate at which a CPU that waits for the memory @waits/1000 of
 * its cycles at @now_khz loses at most max_slowdown against the highest.
 */
static unsigned int gs201_mif_enough_khz(unsigned int waits, unsigned int now_khz)
{
	const struct gs201_mif_latency *l = gs201_mif_latencies;
	unsigned int n = ARRAY_SIZE(gs201_mif_latencies), now_ns = l[0].ns, limit, i;

	for (i = 0; i < n && l[i].mif_khz <= now_khz; i++)
		now_ns = l[i].ns;

	limit = 1000 - waits + waits * l[n - 1].ns / now_ns;
	limit += limit * READ_ONCE(max_slowdown) / 100;
	for (i = 0; i < n - 1; i++)
		if (1000 - waits + waits * l[i].ns / now_ns <= limit)
			break;

	return l[i].mif_khz;
}

static unsigned int gs201_mif_cluster_khz(struct gs201_mif *mif,
					  const struct gs201_mif_cluster *c,
					  unsigned int now_khz)
{
	unsigned int cpu, most, khz = 0;

	most = gs201_mif_vote(c->votes, c->nr_votes, cpufreq_quick_get(c->first_cpu));

	for (cpu = c->first_cpu; cpu < c->first_cpu + c->nr_cpus; cpu++) {
		int waits = -ENODEV;

		if (cpu >= nr_cpu_ids)
			break;
		/* Only then: reading the counters wakes the CPU. */
		if (gs201_mif_cpu_busy(mif, cpu) < GS201_MIF_BUSY_PCT)
			continue;
		if (READ_ONCE(max_slowdown))
			waits = gs201_mif_cpu_waits(mif, cpu);
		khz = max(khz, waits < 0 ? most :
			  min(most, gs201_mif_enough_khz(waits, now_khz)));
	}

	return khz;
}

static unsigned int gs201_mif_gpu_khz(struct gs201_mif *mif)
{
	/* A suspended GPU keeps its last rate but makes no traffic. */
	if (!mif->gpu_clk || !mif->gpu_dev ||
	    pm_runtime_status_suspended(mif->gpu_dev))
		return 0;

	return clk_get_rate(mif->gpu_clk) / HZ_PER_KHZ;
}

static int gs201_mif_get_target(struct devfreq *devfreq, unsigned long *freq)
{
	struct gs201_mif *mif = dev_get_drvdata(devfreq->dev.parent);
	unsigned long now = jiffies, want;
	unsigned int khz = 0, i;

	for (i = 0; i < ARRAY_SIZE(gs201_clusters); i++)
		khz = max(khz, gs201_mif_cluster_khz(mif, &gs201_clusters[i],
						     devfreq->previous_freq / HZ_PER_KHZ));
	khz = max(khz, gs201_mif_vote(gs201_gpu_votes,
				      ARRAY_SIZE(gs201_gpu_votes),
				      gs201_mif_gpu_khz(mif)));

	if (time_before(now, READ_ONCE(mif->touch_until)))
		khz = max(khz, READ_ONCE(touch_khz));

	want = (unsigned long)khz * HZ_PER_KHZ;
	if (want >= devfreq->previous_freq)
		mif->hold_until = now + msecs_to_jiffies(GS201_MIF_HOLD_MS);
	else if (time_before(now, mif->hold_until))
		want = devfreq->previous_freq;

	/* The devfreq core rounds up to an OPP and clamps to min/max. */
	*freq = want;

	return 0;
}

static int gs201_mif_governor_event(struct devfreq *devfreq,
				    unsigned int event, void *data)
{
	switch (event) {
	case DEVFREQ_GOV_START:
		devfreq_monitor_start(devfreq);
		break;
	case DEVFREQ_GOV_STOP:
		devfreq_monitor_stop(devfreq);
		break;
	case DEVFREQ_GOV_UPDATE_INTERVAL:
		devfreq_update_interval(devfreq, data);
		break;
	case DEVFREQ_GOV_SUSPEND:
		devfreq_monitor_suspend(devfreq);
		break;
	case DEVFREQ_GOV_RESUME:
		devfreq_monitor_resume(devfreq);
		break;
	}

	return 0;
}

static struct devfreq_governor gs201_mif_governor = {
	.name = "gs201_mif",
	.attrs = DEVFREQ_GOV_ATTR_POLLING_INTERVAL |
		 DEVFREQ_GOV_ATTR_TIMER,
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE,
	.get_target_freq = gs201_mif_get_target,
	.event_handler = gs201_mif_governor_event,
};

/*
 * The INT rate for a MIF rate. Nothing else sets it, others can ask for a
 * minimum. A minimum alone would not do here: it never brings a rate down.
 */
static int gs201_mif_set_int(struct gs201_mif *mif, unsigned long mif_rate)
{
	unsigned long rate;
	unsigned int i;
	int ret;

	if (!mif->int_clk)
		return 0;

	for (i = 0; i < ARRAY_SIZE(gs201_mif_int_map) - 1; i++)
		if (mif_rate <= gs201_mif_int_map[i].mif_khz * HZ_PER_KHZ)
			break;
	rate = max(gs201_mif_int_map[i].int_khz, GS201_MIF_INT_MIN_KHZ) * HZ_PER_KHZ;
	if (rate == mif->int_rate)
		return 0;

	ret = clk_set_rate(mif->int_clk, rate);
	if (!ret)
		mif->int_rate = rate;
	return ret;
}

static int gs201_mif_target(struct device *dev, unsigned long *freq,
			    u32 flags)
{
	struct gs201_mif *mif = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;
	unsigned long rate;
	long floored;
	int ret;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	/*
	 * The clock has CLK_GET_RATE_NOCACHE, but clk_set_rate() compares
	 * with the cached rate: refresh it now and then, in case the
	 * firmware changed the rate over a suspend.
	 */
	if (time_after_eq(jiffies, mif->next_resync)) {
		clk_get_rate(mif->mif_clk);
		if (mif->int_clk && clk_get_rate(mif->int_clk) < mif->int_rate)
			mif->int_rate = 0;
		mif->next_resync = jiffies +
				   msecs_to_jiffies(GS201_MIF_RESYNC_MS);
	}

	/*
	 * Asked every period: when the display controller drops its floor
	 * the rate stays where the floor had it, and this brings it down.
	 * While the floor holds, or the rate is already right, the clock
	 * core returns without asking the firmware.
	 */
	if (*freq > mif->devfreq_rate) {
		ret = gs201_mif_set_int(mif, *freq);
		if (ret)
			return ret;
	}
	ret = clk_set_rate(mif->mif_clk, *freq);
	if (ret)
		return ret;
	mif->devfreq_rate = *freq;

	/* What the floors make of it, without asking the firmware. */
	floored = clk_round_rate(mif->mif_clk, *freq);
	rate = max_t(unsigned long, *freq, max(floored, 0L));
	ret = gs201_mif_set_int(mif, rate);
	if (ret)
		dev_warn_ratelimited(dev, "INT for MIF at %lu Hz: %d\n", rate, ret);
	if (rate == *freq)
		return 0;
	opp = devfreq_recommended_opp(dev, &rate, 0);
	if (!IS_ERR(opp)) {
		dev_pm_opp_put(opp);
		*freq = rate;
	}

	return 0;
}

static struct devfreq_dev_profile gs201_mif_profile = {
	.polling_ms = 50,
	/* A deferrable one leaves a CPU that gets busy with slow memory for up to 0.4 s. */
	.timer = DEVFREQ_TIMER_DELAYED,
	.target = gs201_mif_target,
};

static void gs201_mif_restore(void *data)
{
	struct gs201_mif *mif = data;

	/* Refresh the cached rate first: clk_set_rate() compares with it. */
	clk_get_rate(mif->mif_clk);
	gs201_mif_set_int(mif, mif->boot_rate);
	clk_set_rate(mif->mif_clk, mif->boot_rate);
}

static void gs201_mif_touch_work(struct work_struct *work)
{
	struct gs201_mif *mif = container_of(work, struct gs201_mif, touch_work);

	/* Asynchronous: the GPU takes longer to wake than the MIF to rise. */
	if (mif->gpu_dev) {
		if (!atomic_xchg(&mif->gpu_held, 1))
			pm_runtime_get(mif->gpu_dev);
		mod_delayed_work(mif->wq, &mif->gpu_work, msecs_to_jiffies(GS201_MIF_GPU_MS));
	}

	mutex_lock(&mif->devfreq->lock);
	update_devfreq(mif->devfreq);
	mutex_unlock(&mif->devfreq->lock);
}

static void gs201_mif_gpu_work(struct work_struct *work)
{
	struct gs201_mif *mif = container_of(to_delayed_work(work), struct gs201_mif, gpu_work);

	if (atomic_xchg(&mif->gpu_held, 0))
		pm_runtime_put_autosuspend(mif->gpu_dev);
}

static void gs201_mif_touch_event(struct input_handle *handle, unsigned int type,
				  unsigned int code, int value)
{
	struct gs201_mif *mif = handle->private;

	if (type != EV_KEY || code != BTN_TOUCH || value != 1 || !READ_ONCE(touch_khz))
		return;
	WRITE_ONCE(mif->touch_until, jiffies + msecs_to_jiffies(READ_ONCE(touch_ms)));
	queue_work(mif->wq, &mif->touch_work);
}

static int gs201_mif_touch_connect(struct input_handler *handler, struct input_dev *input,
				   const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	handle = kzalloc_obj(*handle);
	if (!handle)
		return -ENOMEM;
	handle->dev = input;
	handle->handler = handler;
	handle->name = "gs201-mif";
	handle->private = container_of(handler, struct gs201_mif, touch);

	ret = input_register_handle(handle);
	if (ret)
		goto err_free;
	ret = input_open_device(handle);
	if (ret)
		goto err_unregister;
	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return ret;
}

static void gs201_mif_touch_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id gs201_mif_touch_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT |
			 INPUT_DEVICE_ID_MATCH_PROPBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] = BIT_MASK(ABS_MT_POSITION_X) },
		.propbit = { BIT_MASK(INPUT_PROP_DIRECT) },
	},
	{ }
};

static void gs201_mif_touch_stop(void *data)
{
	struct gs201_mif *mif = data;

	input_unregister_handler(&mif->touch);
	cancel_work_sync(&mif->touch_work);
	flush_delayed_work(&mif->gpu_work);
	destroy_workqueue(mif->wq);
}

static int gs201_mif_touch_start(struct device *dev, struct gs201_mif *mif)
{
	int ret;

	mif->touch_until = jiffies;
	INIT_WORK(&mif->touch_work, gs201_mif_touch_work);
	INIT_DELAYED_WORK(&mif->gpu_work, gs201_mif_gpu_work);
	mif->wq = alloc_workqueue("gs201-mif", WQ_UNBOUND | WQ_HIGHPRI | WQ_FREEZABLE, 0);
	if (!mif->wq)
		return -ENOMEM;

	mif->touch.name = "gs201-mif";
	mif->touch.event = gs201_mif_touch_event;
	mif->touch.connect = gs201_mif_touch_connect;
	mif->touch.disconnect = gs201_mif_touch_disconnect;
	mif->touch.id_table = gs201_mif_touch_ids;
	ret = input_register_handler(&mif->touch);
	if (ret) {
		destroy_workqueue(mif->wq);
		return ret;
	}
	return devm_add_action_or_reset(dev, gs201_mif_touch_stop, mif);
}

static void gs201_mif_put_events(struct gs201_mif *mif, unsigned int cpu)
{
	struct gs201_mif_counter *c = mif->counters[cpu];
	int i;

	for (i = 0; i < GS201_MIF_NR_COUNTS; i++) {
		if (!IS_ERR_OR_NULL(c[i].event))
			perf_event_release_kernel(c[i].event);
		c[i] = (struct gs201_mif_counter){};
	}
}

static int gs201_mif_cpu_offline(unsigned int cpu, struct hlist_node *node)
{
	struct gs201_mif *mif = hlist_entry(node, struct gs201_mif, cpuhp_node);

	guard(mutex)(&mif->counters_lock);
	gs201_mif_put_events(mif, cpu);

	return 0;
}

/* Without counters (no PMU in the device tree) the CPU's load decides alone. */
static int gs201_mif_cpu_online(unsigned int cpu, struct hlist_node *node)
{
	struct gs201_mif *mif = hlist_entry(node, struct gs201_mif, cpuhp_node);
	struct gs201_mif_counter *c = mif->counters[cpu];
	u64 config[GS201_MIF_NR_COUNTS] = {
		[GS201_MIF_CYCLES] = PERF_COUNT_HW_CPU_CYCLES,
		[GS201_MIF_L2_REFILL] = GS201_PMU_L2D_CACHE_REFILL,
		[GS201_MIF_L3_REFILL] = GS201_PMU_L3D_CACHE_REFILL,
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(gs201_clusters); i++) {
		if (cpu < gs201_clusters[i].first_cpu)
			break;
		config[GS201_MIF_NO_DATA] = gs201_clusters[i].no_data;
		config[GS201_MIF_NO_CODE] = gs201_clusters[i].no_code;
	}

	guard(mutex)(&mif->counters_lock);
	for (i = 0; i < GS201_MIF_NR_COUNTS; i++) {
		struct perf_event_attr attr = {
			.type = i == GS201_MIF_CYCLES ? PERF_TYPE_HARDWARE : PERF_TYPE_RAW,
			.config = config[i],
			.size = sizeof(attr),
		};

		c[i].event = perf_event_create_kernel_counter(&attr, cpu, NULL, NULL, NULL);
		if (IS_ERR(c[i].event)) {
			pr_info_once("gs201-mif: no counters on CPU%u: %pe\n", cpu, c[i].event);
			gs201_mif_put_events(mif, cpu);
			break;
		}
	}

	return 0;
}

static void gs201_mif_counters_stop(void *data)
{
	struct gs201_mif *mif = data;

	cpuhp_state_remove_instance(mif->cpuhp_state, &mif->cpuhp_node);
	cpuhp_remove_multi_state(mif->cpuhp_state);
}

static int gs201_mif_counters_start(struct device *dev, struct gs201_mif *mif)
{
	int ret;

	mutex_init(&mif->counters_lock);
	mif->counters = devm_kcalloc(dev, nr_cpu_ids, sizeof(*mif->counters), GFP_KERNEL);
	if (!mif->counters)
		return -ENOMEM;

	mif->cpuhp_state = cpuhp_setup_state_multi(CPUHP_AP_ONLINE_DYN, "devfreq/gs201-mif:online",
						   gs201_mif_cpu_online, gs201_mif_cpu_offline);
	if (mif->cpuhp_state < 0)
		return mif->cpuhp_state;

	ret = cpuhp_state_add_instance(mif->cpuhp_state, &mif->cpuhp_node);
	if (ret) {
		cpuhp_remove_multi_state(mif->cpuhp_state);
		return ret;
	}
	return devm_add_action_or_reset(dev, gs201_mif_counters_stop, mif);
}

static void gs201_mif_put_gpu(void *data)
{
	put_device(data);
}

static int gs201_mif_get_gpu(struct device *dev, struct gs201_mif *mif)
{
	struct platform_device *pdev;
	struct device_node *np;
	int ret;

	mif->gpu_clk = devm_clk_get_optional(dev, "gpu");
	if (IS_ERR(mif->gpu_clk))
		return dev_err_probe(dev, PTR_ERR(mif->gpu_clk),
				     "failed to get the GPU clock\n");

	np = of_parse_phandle(dev->of_node, "google,gpu", 0);
	if (!np)
		return 0;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;

	mif->gpu_dev = &pdev->dev;
	ret = devm_add_action_or_reset(dev, gs201_mif_put_gpu, mif->gpu_dev);
	if (ret)
		return ret;

	return 0;
}

static int gs201_mif_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct devfreq *devfreq;
	struct dev_pm_opp *opp;
	struct gs201_mif *mif;
	unsigned long rate;
	int ret;

	mif = devm_kzalloc(dev, sizeof(*mif), GFP_KERNEL);
	if (!mif)
		return -ENOMEM;
	platform_set_drvdata(pdev, mif);

	mif->prev_idle = devm_kcalloc(dev, nr_cpu_ids, sizeof(u64), GFP_KERNEL);
	mif->prev_wall = devm_kcalloc(dev, nr_cpu_ids, sizeof(u64), GFP_KERNEL);
	if (!mif->prev_idle || !mif->prev_wall)
		return -ENOMEM;

	mif->mif_clk = devm_clk_get(dev, "mif");
	if (IS_ERR(mif->mif_clk))
		return dev_err_probe(dev, PTR_ERR(mif->mif_clk),
				     "failed to get the MIF clock\n");

	mif->int_clk = devm_clk_get_optional(dev, "int");
	if (IS_ERR(mif->int_clk))
		return dev_err_probe(dev, PTR_ERR(mif->int_clk),
				     "failed to get the INT clock\n");

	ret = gs201_mif_get_gpu(dev, mif);
	if (ret)
		return ret;

	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add the OPP table\n");
	if (!mif->int_clk) {
		rate = GS201_MIF_MAX_NO_INT_KHZ * HZ_PER_KHZ + 1;
		while (!IS_ERR(opp = dev_pm_opp_find_freq_ceil(dev, &rate))) {
			dev_pm_opp_put(opp);
			dev_pm_opp_disable(dev, rate++);
		}
	}

	mif->boot_rate = clk_get_rate(mif->mif_clk);
	rate = mif->boot_rate;
	opp = devfreq_recommended_opp(dev, &rate, 0);
	if (IS_ERR(opp))
		return dev_err_probe(dev, PTR_ERR(opp), "no OPP for %lu Hz\n",
				     mif->boot_rate);
	dev_pm_opp_put(opp);
	gs201_mif_profile.initial_freq = rate;
	mif->next_resync = jiffies;

	/* Leave the MIF at the boot rate when the driver goes away. */
	ret = devm_add_action_or_reset(dev, gs201_mif_restore, mif);
	if (ret)
		return ret;

	ret = gs201_mif_counters_start(dev, mif);
	if (ret)
		return dev_err_probe(dev, ret, "failed to start the CPU counters\n");

	ret = devm_devfreq_add_governor(dev, &gs201_mif_governor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add the governor\n");

	devfreq = devm_devfreq_add_device(dev, &gs201_mif_profile,
					  gs201_mif_governor.name, NULL);
	if (IS_ERR(devfreq))
		return dev_err_probe(dev, PTR_ERR(devfreq),
				     "failed to add the devfreq device\n");
	mif->devfreq = devfreq;

	ret = gs201_mif_touch_start(dev, mif);
	if (ret)
		return dev_err_probe(dev, ret, "failed to listen for touches\n");

	return 0;
}

/*
 * Restart at the rate the bootloader left, as stock does with its
 * reboot_freq: a reboot never runs the devm action above. Stop the governor
 * first so its next period doesn't lower the rate again.
 */
static void gs201_mif_shutdown(struct platform_device *pdev)
{
	struct gs201_mif *mif = platform_get_drvdata(pdev);

	if (!mif || !mif->devfreq)
		return;

	devfreq_suspend_device(mif->devfreq);
	gs201_mif_restore(mif);
}

static const struct of_device_id gs201_mif_of_match[] = {
	{ .compatible = "google,gs201-mif" },
	{ }
};
MODULE_DEVICE_TABLE(of, gs201_mif_of_match);

static struct platform_driver gs201_mif_driver = {
	.probe = gs201_mif_probe,
	.shutdown = gs201_mif_shutdown,
	.driver = {
		.name = "gs201-mif-devfreq",
		.of_match_table = gs201_mif_of_match,
	},
};
module_platform_driver(gs201_mif_driver);

MODULE_DESCRIPTION("Google gs201 memory interface frequency scaling");
MODULE_LICENSE("GPL");
