// SPDX-License-Identifier: GPL-2.0-only
/*
 * Pixel 7 Pro system sleep. PSCI remains the platform suspend provider.
 * Sleepable work runs in device PM. Only the last CPU manipulates the PMU,
 * after all devices are down. A diagnostic request belongs to its caller.
 */
#define pr_fmt(fmt) "gs201-sleep: " fmt
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/device.h>
#include <linux/debugfs.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/pm_domain.h>
#include <linux/rtc.h>
#include <linux/seq_file.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>
#include <linux/uaccess.h>

#include "gs201-sleep.h"

#define GS201_SLEEP_MAGIC	0x47533231

enum gs201_action {
	SLEEP_OFF,
	GPU_SAVE,
	GPU_CYCLE,
	CHECK_PADS,
	TEST_PADS,
	CHECK_WAKE,
	TEST_WAKE,
	CHECK_CONTEXT,
	CHECK_RAILS,
	TEST_RAILS,
	REHEARSE,
	SLEEP_ONCE,
	SYSTEM_SLEEP,
};

static struct gs201_sleep soc;
static struct dentry *control;
static DEFINE_MUTEX(request_lock);
static struct task_struct *owner;
static bool armed;
static bool faulted;
static bool rehearsed;
static bool allow_platform_sleep;
module_param(allow_platform_sleep, bool, 0400);
MODULE_PARM_DESC(allow_platform_sleep, "Permit a single explicit Cheetah sleep after rehearsal");
static struct {
	enum gs201_action action;
	int rc;
	u32 reached;
	bool gpu_down;
	bool eh_down;
	bool aoc_checked;
	int undo;
	int rail_rc;
	bool last_cpu;
	bool resumed;
	bool collapsed;
	struct gs201_sleep_stats before;
	struct gs201_sleep_stats after;
} last;

/* Catch an idle notifier replacing CPU_INFORM after syscore preparation. */
static int gs201_cpu_pm(struct notifier_block *nb, unsigned long event, void *unused)
{
	int ret;

	if (event != CPU_PM_ENTER || !READ_ONCE(armed))
		return NOTIFY_DONE;
	gs201_mark(&soc, 0x710);
	ret = gs201_check_hint(&soc);
	if (ret)
		return notifier_from_errno(ret);
	last.last_cpu = true;
	gs201_mark(&soc, 0x711);
	return NOTIFY_OK;
}

static struct notifier_block cpu_pm_nb = {
	.notifier_call = gs201_cpu_pm,
	.priority = INT_MIN,
};

static void domains_resume(struct gs201_sleep *s)
{
	int ret;

	ret = gs201_eh_up(s);
	if (ret)
		last.undo = ret;
	ret = gs201_gpu_up(s);

	/* Never allow the GPU driver to DMA with missing isolation context. */
	if (ret)
		panic("gs201-sleep: unable to recover GPU, step %#x (%d)",
		      readl(s->record + 4), ret);
}

static void gs201_syscore_resume(void *data)
{
	struct gs201_sleep *s = data;
	int ret = -EAGAIN;
	unsigned int i;

	if (!READ_ONCE(armed))
		return;
	WRITE_ONCE(armed, false);
	gs201_mark(s, 0x720);
	for (i = 0; i < 3 && ret == -EAGAIN; i++)
		ret = gs201_acpm_sleep_stats(s->acpm, &last.after);
	if (ret)
		panic("gs201-sleep: lost firmware transition counters (%d)", ret);

	last.collapsed = last.before.soc_down != last.after.soc_down;
	ret = gs201_read_wakeup(s);
	if (ret)
		last.undo = ret;

	/* Re-establish the saved DMA and GPIO state before pad release. */
	if (last.collapsed) {
		ret = gs201_context_restore_units(s);
		if (!ret)
			ret = gs201_pads_restore(s);
		if (ret)
			panic("gs201-sleep: unsafe DMA or pad state, step %#x (%d)",
			      readl(s->record + 4), ret);
	}

	ret = gs201_wake_disarm(s, last.collapsed);
	if (ret)
		last.undo = ret;
	if (last.collapsed) {
		ret = gs201_context_exit(s);
		if (ret)
			panic("gs201-sleep: unable to restore clocks or pads (%d)", ret);
	}
	ret = gs201_bus_finish(s);
	if (ret)
		last.undo = ret;
	domains_resume(s);
	last.resumed = true;
	gs201_mark(s, 0x730);
}

/*
 * All devices have completed suspend_noirq. IRQs and the other CPUs are
 * off. This callback must unwind its own failures, including a deliberate
 * rejection before PSCI. The core only resumes successful callbacks.
 */
static int gs201_suspend_last_cpu(void *data)
{
	struct gs201_sleep *s = data;
	int ret;

	gs201_mark(s, 1);
	if (smp_processor_id() || num_online_cpus() != 1)
		return -EBUSY;
	ret = gs201_acpm_sleep_stats(s->acpm, &last.before);
	if (ret)
		return ret;
	ret = gs201_acpm_check_idle(s->acpm);
	if (ret)
		return ret;

	if (last.action >= CHECK_PADS) {
		ret = gs201_pads_check(s);
		if (ret)
			return ret;
		if (last.action == CHECK_PADS)
			return -ECANCELED;
		if (last.action == TEST_PADS)
			return gs201_pads_restore(s) ?: -ECANCELED;
	}
	if (last.action >= CHECK_WAKE) {
		ret = gs201_wake_check(s);
		if (ret || last.action == CHECK_WAKE)
			return ret ?: -ECANCELED;
	}
	if (last.action >= REHEARSE) {
		gs201_mark(s, 0x170);
		ret = gs201_aoc_check(s, last.before.mif_requests);
		if (ret)
			return ret;
		last.aoc_checked = true;
	}

	ret = gs201_gpu_save(s);
	if (ret)
		return ret;
	if (last.action >= GPU_CYCLE) {
		ret = gs201_gpu_down(s);
		last.gpu_down = !ret;
	}
	if (ret || last.action <= GPU_CYCLE)
		goto restore_domains;
	if (last.action == CHECK_CONTEXT) {
		ret = gs201_context_save(s);
		goto restore_domains;
	}

	if (last.action >= REHEARSE) {
		ret = gs201_eh_down(s);
		if (ret)
			goto restore_domains;
		last.eh_down = true;
	}
	ret = gs201_wake_arm(s);
	if (!ret && last.action >= REHEARSE)
		ret = gs201_context_save(s);
	if (!ret && last.action >= REHEARSE)
		ret = gs201_bus_prepare(s);
	if (!ret)
		ret = gs201_wake_enter(s);
	if (!ret && last.action >= REHEARSE)
		ret = gs201_acpm_sleep_stats(s->acpm, &last.before);
	if (!ret && last.action >= REHEARSE)
		ret = gs201_acpm_check_idle(s->acpm);

	if (!ret && last.action >= SLEEP_ONCE) {
		last.reached = 0x701;
		gs201_mark(s, last.reached);
		WRITE_ONCE(armed, true);
		return 0;
	}

	if (!ret && last.action == REHEARSE) {
		/* Exercise the real unwinder with a wake pending before PSCI. */
		pm_system_wakeup();
		if (pm_wakeup_pending()) {
			last.reached = 0x700;
			gs201_mark(s, last.reached);
			WRITE_ONCE(armed, true);
			return 0;
		}
		ret = -EIO;
	}

	last.reached = readl(s->record + 4);
	last.undo = gs201_wake_disarm(s, false);
	if (gs201_bus_finish(s))
		last.undo = -EIO;
	if (last.undo)
		ret = last.undo;
restore_domains:
	if (!last.reached)
		last.reached = readl(s->record + 4);
	domains_resume(s);
	return ret ?: -ECANCELED;
}

static int gs201_syscore_suspend(void *data)
{
	int ret;

	if (pm_suspend_target_state != PM_SUSPEND_MEM)
		return 0;
	if (READ_ONCE(owner) != current)
		return -EPERM;

	ret = gs201_suspend_last_cpu(data);
	if (ret) {
		last.rc = ret;
		if (!last.reached)
			last.reached = readl(soc.record + 4);
	}
	return ret;
}

static const struct syscore_ops gs201_ops = {
	.suspend = gs201_syscore_suspend,
	.resume = gs201_syscore_resume,
};

static struct syscore gs201_core = {
	.ops = &gs201_ops,
	.data = &soc,
};

static int gs201_status_show(struct seq_file *m, void *unused)
{
	if (!mutex_trylock(&request_lock))
		return -EBUSY;
	seq_printf(m, "action %d\nresult %d\nreached %#x\ngpu_down %u\n",
		   last.action, last.rc, last.reached, last.gpu_down);
	seq_printf(m, "eh_down %u\naoc_checked %u\n", last.eh_down, last.aoc_checked);
	seq_printf(m, "wifi_retained %u\n", soc.wifi_retained);
	seq_printf(m, "undo %d\nmask %08x %08x %08x\nstatus %08x %08x\n",
		   last.undo, soc.wake.eint[0], soc.wake.eint[1], soc.wake.eint[2],
		   soc.wake.status[0], soc.wake.status[1]);
	seq_printf(m, "mismatch %#x %#x\ndurations %#x\n",
		   soc.wake.bad_reg, soc.wake.bad_value, soc.wake.durations);
	seq_printf(m, "vcc_off %u\nufs_mux %#x\nufs_pdn %#x\n",
		   soc.vcc_off, soc.ufs_mux, soc.ufs_pdn);
	seq_printf(m, "saved %u\nunits %u\nchanged %u\n",
		   soc.saved, soc.saved_units, soc.changed);
	seq_printf(m, "noc_enabled %#x\nbus_enabled %#x\n",
		   soc.noc_enabled, soc.bus_enabled);
	seq_printf(m, "before %u %u %u\n", last.before.soc_down,
		   last.before.mif_down, last.before.early);
	seq_printf(m, "after %u %u %u\n", last.after.soc_down,
		   last.after.mif_down, last.after.early);
	seq_printf(m, "cpu_hint_ok %u\nresumed %u\ncollapsed %u\nfaulted %u\n",
		   last.last_cpu, last.resumed, last.collapsed, faulted);
	seq_printf(m, "primed %u\nmif_requests %#x\n", rehearsed, last.before.mif_requests);
	seq_printf(m, "rail_ctrl %02x %02x %02x %02x\n",
		   soc.rails.ctrl[0], soc.rails.ctrl[1], soc.rails.ctrl[2], soc.rails.ctrl[3]);
	seq_printf(m, "rail_verified %#x\nrail_restored %#x\nrail_error %d\n",
		   soc.rails.verified, soc.rails.restored, last.rail_rc);
	mutex_unlock(&request_lock);
	return 0;
}

static int gs201_status_open(struct inode *inode, struct file *file)
{
	return single_open(file, gs201_status_show, NULL);
}

/* An independent, already programmed wake is required on a development board. */
static int gs201_alarm_check(void)
{
	struct rtc_device *rtc = rtc_class_open("rtc0");
	struct rtc_wkalrm alarm;
	struct rtc_time now;
	int ret;

	if (!rtc)
		return -ENODEV;

	ret = rtc_read_alarm(rtc, &alarm);
	if (!ret && (!alarm.enabled || alarm.pending))
		ret = -ENXIO;
	if (!ret)
		ret = rtc_read_time(rtc, &now);
	if (!ret && rtc_tm_to_time64(&alarm.time) - rtc_tm_to_time64(&now) < 3)
		ret = -ETIME;

	rtc_class_close(rtc);
	return ret;
}

static int gs201_begin(enum gs201_action action)
{
	if (!mutex_trylock(&request_lock))
		return -EBUSY;
	if (faulted) {
		mutex_unlock(&request_lock);
		return -EIO;
	}
	if (action == SLEEP_ONCE && (!allow_platform_sleep || !rehearsed)) {
		mutex_unlock(&request_lock);
		return -EPERM;
	}
	rehearsed = false;
	memset(&last, 0, sizeof(last));
	memset(&soc.rails, 0, sizeof(soc.rails));
	memset(&soc.wake, 0, sizeof(soc.wake));
	soc.saved = 0;
	soc.changed = 0;
	soc.bus_enabled = 0;
	soc.noc_enabled = 0;
	soc.saved_units = 0;
	soc.vcc_off = false;
	soc.wifi_retained = false;
	soc.ufs_mux = 0;
	soc.ufs_pdn = 0;
	soc.pads_ready = false;
	last.action = action;
	writel(GS201_SLEEP_MAGIC, soc.record);
	writel(action, soc.record + 8);
	gs201_mark(&soc, 0);
	return 0;
}

static int gs201_finish(int ret)
{
	enum gs201_action action = last.action;

	last.rail_rc = gs201_rails_finish(&soc);
	if (last.rail_rc || last.undo) {
		faulted = true;
		ret = last.rail_rc ?: last.undo;
	}
	if (action == REHEARSE && ret == -EBUSY && !last.collapsed &&
	    last.resumed && last.last_cpu && !faulted)
		rehearsed = true;
	if (action >= SLEEP_ONCE && !ret && (!last.resumed || !last.collapsed))
		ret = -EAGAIN;
	last.rc = ret;
	if (!last.reached)
		last.reached = readl(soc.record + 4);
	pr_info("action %u, result %d, reached %#x, last step %#x\n",
		action, ret, last.reached, readl(soc.record + 4));
	gs201_mark(&soc, 0xff);
	mutex_unlock(&request_lock);
	return ret;
}

/*
 * In the generic PM notifier the target state is not known yet. At device
 * prepare time it is known, PMIC IPC can sleep and no device is suspended.
 * The PM core calls complete even if another device aborts the transition.
 * A debugfs request has already acquired the transaction before pm_suspend.
 */
static int gs201_system_prepare(struct device *dev)
{
	int ret;

	if (pm_suspend_target_state != PM_SUSPEND_MEM || READ_ONCE(owner) == current)
		return 0;

	ret = gs201_begin(SYSTEM_SLEEP);
	if (ret)
		return ret;
	ret = gs201_rails_prepare(&soc, true);
	if (ret)
		return gs201_finish(ret);

	WRITE_ONCE(owner, current);
	return 0;
}

static void gs201_system_complete(struct device *dev)
{
	if (READ_ONCE(owner) != current || last.action != SYSTEM_SLEEP)
		return;

	WRITE_ONCE(owner, NULL);
	gs201_finish(last.rc);
}

static struct dev_pm_domain gs201_sleep_pm = {
	.ops = {
		.prepare = gs201_system_prepare,
		.complete = gs201_system_complete,
	},
};

static ssize_t gs201_request(struct file *file, const char __user *ubuf, size_t count,
			     loff_t *ppos)
{
	enum gs201_action action;
	char buf[24];
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	if (!count || count >= sizeof(buf) || *ppos)
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	if (memchr(buf, 0, count))
		return -EINVAL;
	buf[count] = 0;
	if (sysfs_streq(buf, "gpu-save"))
		action = GPU_SAVE;
	else if (sysfs_streq(buf, "gpu-cycle"))
		action = GPU_CYCLE;
	else if (sysfs_streq(buf, "pads-check"))
		action = CHECK_PADS;
	else if (sysfs_streq(buf, "pads-test"))
		action = TEST_PADS;
	else if (sysfs_streq(buf, "context-check"))
		action = CHECK_CONTEXT;
	else if (sysfs_streq(buf, "rails-check"))
		action = CHECK_RAILS;
	else if (sysfs_streq(buf, "rails-test"))
		action = TEST_RAILS;
	else if (sysfs_streq(buf, "rehearse"))
		action = REHEARSE;
	else if (sysfs_streq(buf, "sleep-once"))
		action = SLEEP_ONCE;
	else if (sysfs_streq(buf, "wake-check"))
		action = CHECK_WAKE;
	else if (sysfs_streq(buf, "wake-test"))
		action = TEST_WAKE;
	else
		return -EINVAL;

	ret = gs201_begin(action);
	if (ret)
		return ret;
	ret = action >= REHEARSE ? gs201_alarm_check() : 0;
	if (!ret && action >= CHECK_RAILS)
		ret = gs201_rails_prepare(&soc, action != CHECK_RAILS);
	if (!ret && action != CHECK_RAILS && action != TEST_RAILS) {
		WRITE_ONCE(owner, current);
		ret = pm_suspend(PM_SUSPEND_MEM);
		WRITE_ONCE(owner, NULL);
	}
	ret = gs201_finish(ret);
	if (ret)
		return ret;
	return count;
}

static const struct file_operations gs201_fops = {
	.owner = THIS_MODULE,
	.open = gs201_status_open,
	.read = seq_read,
	.write = gs201_request,
	.llseek = seq_lseek,
	.release = single_release,
};

static int gs201_record_init(struct gs201_sleep *s)
{
	struct device_node *np __free(device_node) =
		of_find_node_by_path("/reserved-memory/suspend-diag@fd90c000");
	struct resource res;

	if (!np || of_address_to_resource(np, 0, &res) ||
	    !of_property_present(np, "no-map") || res.start != 0xfd90c000 ||
	    resource_size(&res) != SZ_4K)
		return -ENODEV;

	s->record = devm_ioremap(s->dev, res.start, SZ_4K);
	if (!s->record)
		return -ENOMEM;
	if (readl(s->record) == GS201_SLEEP_MAGIC)
		pr_info("previous action %u stopped at %#x\n", readl(s->record + 8),
			readl(s->record + 4));
	return 0;
}

static int __init gs201_sleep_setup(void)
{
	struct device_node *np __free(device_node) = NULL;
	int ret;

	soc.pmu = exynos_get_pmu_regmap();
	if (IS_ERR(soc.pmu))
		return PTR_ERR(soc.pmu);
	np = of_find_compatible_node(NULL, NULL, "google,gs201-acpm-ipc");
	if (!np)
		return -ENODEV;
	soc.dev = root_device_register("gs201-sleep");
	if (IS_ERR(soc.dev))
		return PTR_ERR(soc.dev);

	soc.acpm = devm_acpm_get_by_node(soc.dev, np);
	if (IS_ERR(soc.acpm)) {
		ret = PTR_ERR(soc.acpm);
		goto remove;
	}
	ret = gs201_record_init(&soc);
	if (ret)
		goto remove;
	ret = gs201_wake_init(&soc);
	if (ret)
		goto remove;
	ret = gs201_context_init(&soc);
	if (ret)
		goto remove;
	ret = gs201_pads_init(&soc);
	if (ret)
		goto remove;
	ret = gs201_gpu_init(&soc);
	if (ret)
		goto remove;
	ret = gs201_eh_init(&soc);
	if (ret)
		goto remove;

	ret = cpu_pm_register_notifier(&cpu_pm_nb);
	if (ret)
		goto remove;
	dev_pm_domain_set(soc.dev, &gs201_sleep_pm);
	control = debugfs_create_file("gs201_sleep", 0600, NULL, NULL, &gs201_fops);
	if (IS_ERR(control))
		pr_warn("sleep diagnostics unavailable: %ld\n", PTR_ERR(control));
	return 0;
remove:
	root_device_unregister(soc.dev);
	return ret;
}

static int __init gs201_sleep_init(void)
{
	int ret;

	if (!of_machine_is_compatible("google,gs201-cheetah"))
		return -ENODEV;

	/*
	 * Keep the last-CPU veto installed on a built-in setup failure. PSCI
	 * advertises SYSTEM_SUSPEND even if board support is incomplete.
	 */
	register_syscore(&gs201_core);
	ret = gs201_sleep_setup();
	if (ret) {
		pr_err("platform sleep disabled: %d\n", ret);
#ifdef MODULE
		unregister_syscore(&gs201_core);
#endif
	}
	return ret;
}

static void __exit gs201_sleep_exit(void)
{
	debugfs_remove(control);
	dev_pm_domain_set(soc.dev, NULL);
	unregister_syscore(&gs201_core);
	cpu_pm_unregister_notifier(&cpu_pm_nb);
	root_device_unregister(soc.dev);
}

late_initcall_sync(gs201_sleep_init);
module_exit(gs201_sleep_exit);
MODULE_DESCRIPTION("Cheetah GS201 system suspend coordinator");
MODULE_LICENSE("GPL");
