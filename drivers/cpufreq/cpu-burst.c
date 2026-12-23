// SPDX-License-Identifier: GPL-2.0-only
/*
 * A floor under the CPU frequencies for short bursts of work.
 *
 * A governor that follows the load learns of a burst only while it runs. What a
 * tap starts takes some tens of milliseconds and is over before the clocks have
 * risen; an application starts on clocks that lag behind for as long as it
 * loads. A CPU that has to do a given amount of work and then sleeps does not
 * save energy with that, up to the frequencies where the voltage grows steeply.
 *
 * So a tap asks for touch_pct of each cluster's highest allowed frequency for
 * touch_ms, from its beginning and again from its end, which is what buttons
 * wait for. A finger that moves on scrolls: that work is even, the governor
 * serves it well, and it goes on for long. And whoever may write to /dev/cpu-burst asks for hold_pct for as
 * many milliseconds as it writes, 0 to end that; closing the file ends it too.
 *
 * The floors are frequency QoS requests: limits from thermal zones, the battery
 * or a power profile stay above them. A sleeping CPU does not notice them.
 */

#include <linux/cpufreq.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/kstrtox.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

/* A program that hangs must not hold the clocks up. */
#define CPU_BURST_MAX_MS	10000

static unsigned int touch_pct = 75;
module_param(touch_pct, uint, 0644);
MODULE_PARM_DESC(touch_pct, "Floor for a tap, % of the highest frequency, 0 for none (default: 75)");

static unsigned int touch_ms = 150;
module_param(touch_ms, uint, 0644);
MODULE_PARM_DESC(touch_ms, "How long a touch, and the end of a tap, holds it (default: 150)");

static unsigned int hold_pct = 75;
module_param(hold_pct, uint, 0644);
MODULE_PARM_DESC(hold_pct, "Floor while /dev/cpu-burst asks for one, % (default: 75)");

/* A tap moves less than this part of the screen's width. */
#define CPU_BURST_DRAG_PART	36

/**
 * struct cpu_burst_touch - a touchscreen
 * @handle:	of the input core
 * @pos:	where the finger was last, X and Y
 * @start:	where it touched
 * @limit:	how far a tap may move
 * @down:	a finger is on the screen
 * @fresh:	@start is not known yet
 * @drag:	the finger has moved on
 */
struct cpu_burst_touch {
	struct input_handle handle;
	int pos[2];
	int start[2];
	int limit;
	bool down;
	bool fresh;
	bool drag;
};

/* One request for each policy, at its first CPU. */
static struct freq_qos_request __percpu *cpu_burst_req;
static struct workqueue_struct *cpu_burst_wq;
static DEFINE_MUTEX(cpu_burst_lock);
static unsigned long touch_until, hold_until;

static void cpu_burst_apply(struct work_struct *work);
static DECLARE_DELAYED_WORK(cpu_burst_work, cpu_burst_apply);

/* Jiffies until @until, 0 if it has passed. */
static unsigned long cpu_burst_left(unsigned long until)
{
	unsigned long now = jiffies;

	return time_before(now, until) ? until - now : 0;
}

static void cpu_burst_apply(struct work_struct *work)
{
	unsigned long touch = cpu_burst_left(READ_ONCE(touch_until));
	unsigned long hold = cpu_burst_left(READ_ONCE(hold_until));
	unsigned int pct = 0, cpu;

	if (touch)
		pct = READ_ONCE(touch_pct);
	if (hold)
		pct = max(pct, READ_ONCE(hold_pct));
	pct = min(pct, 100U);

	scoped_guard(mutex, &cpu_burst_lock) {
		for_each_possible_cpu(cpu) {
			struct freq_qos_request *req = per_cpu_ptr(cpu_burst_req, cpu);

			if (freq_qos_request_active(req))
				freq_qos_update_request(req, cpufreq_quick_get_max(cpu) / 100 * pct);
		}
	}

	/* Look again when the first of them ends: the other may ask for less. */
	if (touch || hold)
		mod_delayed_work(cpu_burst_wq, &cpu_burst_work,
				 touch && hold ? min(touch, hold) : max(touch, hold));
}

static void cpu_burst_add(struct cpufreq_policy *policy)
{
	struct freq_qos_request *req = per_cpu_ptr(cpu_burst_req, policy->cpu);

	guard(mutex)(&cpu_burst_lock);
	if (!freq_qos_request_active(req))
		freq_qos_add_request(&policy->constraints, req, FREQ_QOS_MIN, 0);
}

static int cpu_burst_policy(struct notifier_block *nb, unsigned long event, void *data)
{
	struct cpufreq_policy *policy = data;
	unsigned int cpu;

	switch (event) {
	case CPUFREQ_CREATE_POLICY:
		cpu_burst_add(policy);
		break;
	case CPUFREQ_REMOVE_POLICY:
		scoped_guard(mutex, &cpu_burst_lock)
			for_each_cpu(cpu, policy->related_cpus) {
				struct freq_qos_request *req = per_cpu_ptr(cpu_burst_req, cpu);

				if (freq_qos_request_active(req))
					freq_qos_remove_request(req);
			}
		break;
	}

	return NOTIFY_OK;
}

static struct notifier_block cpu_burst_policy_nb = {
	.notifier_call = cpu_burst_policy,
};

static void cpu_burst_touch(unsigned int ms)
{
	WRITE_ONCE(touch_until, jiffies + msecs_to_jiffies(ms));
	mod_delayed_work(cpu_burst_wq, &cpu_burst_work, 0);
}

/* The input core calls this with the device's event lock held. */
static void cpu_burst_event(struct input_handle *handle, unsigned int type, unsigned int code,
			    int value)
{
	struct cpu_burst_touch *t = container_of(handle, struct cpu_burst_touch, handle);

	if (type == EV_ABS && (code == ABS_MT_POSITION_X || code == ABS_MT_POSITION_Y)) {
		t->pos[code == ABS_MT_POSITION_Y] = value;
	} else if (type == EV_KEY && code == BTN_TOUCH && value <= 1) {
		if (value || !t->drag)
			cpu_burst_touch(READ_ONCE(touch_ms));
		t->down = value;
		t->fresh = value;
		t->drag = false;
	} else if (type == EV_SYN && code == SYN_REPORT && t->down && !t->drag) {
		if (t->fresh) {
			t->start[0] = t->pos[0];
			t->start[1] = t->pos[1];
			t->fresh = false;
		} else if (abs(t->pos[0] - t->start[0]) > t->limit ||
			   abs(t->pos[1] - t->start[1]) > t->limit) {
			t->drag = true;
			cpu_burst_touch(0);
		}
	}
}

static int cpu_burst_connect(struct input_handler *handler, struct input_dev *dev,
			     const struct input_device_id *id)
{
	struct cpu_burst_touch *t;
	int ret;

	t = kzalloc_obj(*t);
	if (!t)
		return -ENOMEM;
	t->limit = input_abs_get_max(dev, ABS_MT_POSITION_X) / CPU_BURST_DRAG_PART;
	t->handle.dev = dev;
	t->handle.handler = handler;
	t->handle.name = "cpu-burst";

	ret = input_register_handle(&t->handle);
	if (ret)
		goto err_free;
	ret = input_open_device(&t->handle);
	if (ret)
		goto err_unregister;
	return 0;

err_unregister:
	input_unregister_handle(&t->handle);
err_free:
	kfree(t);
	return ret;
}

static void cpu_burst_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(container_of(handle, struct cpu_burst_touch, handle));
}

static const struct input_device_id cpu_burst_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT | INPUT_DEVICE_ID_MATCH_ABSBIT |
			 INPUT_DEVICE_ID_MATCH_PROPBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = { [BIT_WORD(ABS_MT_POSITION_X)] = BIT_MASK(ABS_MT_POSITION_X) },
		.propbit = { BIT_MASK(INPUT_PROP_DIRECT) },
	},
	{ }
};

static struct input_handler cpu_burst_handler = {
	.name = "cpu-burst",
	.event = cpu_burst_event,
	.connect = cpu_burst_connect,
	.disconnect = cpu_burst_disconnect,
	.id_table = cpu_burst_ids,
};

static void cpu_burst_hold(unsigned int ms)
{
	WRITE_ONCE(hold_until, jiffies + msecs_to_jiffies(ms));
	mod_delayed_work(cpu_burst_wq, &cpu_burst_work, 0);
}

static ssize_t cpu_burst_write(struct file *file, const char __user *buf, size_t count,
			       loff_t *ppos)
{
	unsigned int ms;
	int ret;

	ret = kstrtouint_from_user(buf, count, 10, &ms);
	if (ret)
		return ret;
	cpu_burst_hold(min(ms, CPU_BURST_MAX_MS));

	return count;
}

static int cpu_burst_release(struct inode *inode, struct file *file)
{
	if (file->f_mode & FMODE_WRITE)
		cpu_burst_hold(0);

	return 0;
}

static const struct file_operations cpu_burst_fops = {
	.owner = THIS_MODULE,
	.write = cpu_burst_write,
	.release = cpu_burst_release,
	.llseek = noop_llseek,
};

static struct miscdevice cpu_burst_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "cpu-burst",
	.fops = &cpu_burst_fops,
};

static void cpu_burst_drop_requests(void)
{
	unsigned int cpu;

	cpufreq_unregister_notifier(&cpu_burst_policy_nb, CPUFREQ_POLICY_NOTIFIER);
	for_each_possible_cpu(cpu) {
		struct freq_qos_request *req = per_cpu_ptr(cpu_burst_req, cpu);

		if (freq_qos_request_active(req))
			freq_qos_remove_request(req);
	}
	free_percpu(cpu_burst_req);
}

static int __init cpu_burst_init(void)
{
	unsigned int cpu;
	int ret;

	touch_until = jiffies;
	hold_until = jiffies;

	cpu_burst_req = alloc_percpu(struct freq_qos_request);
	if (!cpu_burst_req)
		return -ENOMEM;
	ret = cpufreq_register_notifier(&cpu_burst_policy_nb, CPUFREQ_POLICY_NOTIFIER);
	if (ret) {
		free_percpu(cpu_burst_req);
		return ret;
	}
	for_each_possible_cpu(cpu) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);

		if (!policy)
			continue;
		if (policy->cpu == cpu)
			cpu_burst_add(policy);
		cpufreq_cpu_put(policy);
	}

	cpu_burst_wq = alloc_workqueue("cpu-burst", WQ_UNBOUND | WQ_HIGHPRI | WQ_FREEZABLE, 0);
	if (!cpu_burst_wq) {
		ret = -ENOMEM;
		goto err_requests;
	}
	ret = input_register_handler(&cpu_burst_handler);
	if (ret)
		goto err_wq;
	ret = misc_register(&cpu_burst_misc);
	if (ret)
		goto err_input;
	return 0;

err_input:
	input_unregister_handler(&cpu_burst_handler);
	cancel_delayed_work_sync(&cpu_burst_work);
err_wq:
	destroy_workqueue(cpu_burst_wq);
err_requests:
	cpu_burst_drop_requests();
	return ret;
}
module_init(cpu_burst_init);

static void __exit cpu_burst_exit(void)
{
	misc_deregister(&cpu_burst_misc);
	input_unregister_handler(&cpu_burst_handler);
	cancel_delayed_work_sync(&cpu_burst_work);
	destroy_workqueue(cpu_burst_wq);
	cpu_burst_drop_requests();
}
module_exit(cpu_burst_exit);

MODULE_DESCRIPTION("Floor under the CPU frequencies for touches and launches");
MODULE_LICENSE("GPL");
