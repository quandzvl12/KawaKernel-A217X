// SPDX-License-Identifier: GPL-2.0
/*
 * cpu_input_boost.c - Short CPU frequency boost on touch/key input and
 *                     after screen resume.
 *
 * Adapted for KawaKernel-A217X (Exynos 850 / Exynos 3830).
 *
 * The screen state is obtained from Samsung state_notifier rather than
 * msm_drm_notify, which is not present on this Exynos kernel. Each active
 * cpufreq policy is boosted independently, without Qualcomm cluster masks.
 */

#define pr_fmt(fmt) "cpu_input_boost: " fmt

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/state_notifier.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#ifdef CONFIG_INPUT_BOOST_GPU
/*
 * Match the public lock API in drivers/gpu/arm/exynos/include/gpex_clock.h.
 * Keep this minimal declaration here because that header pulls Mali-private
 * include paths which are not exported to drivers/cpufreq/.
 */
typedef enum {
	GPU_CLOCK_MAX_LOCK = 0,
	GPU_CLOCK_MIN_LOCK,
	GPU_CLOCK_MAX_UNLOCK,
	GPU_CLOCK_MIN_UNLOCK,
} gpex_clock_lock_cmd_t;

typedef enum {
	TMU_LOCK = 0,
	SYSFS_LOCK,
	PMQOS_LOCK,
	CLBOOST_LOCK,
	NUMBER_LOCK
} gpex_clock_lock_type_t;

extern int gpex_clock_lock_clock(gpex_clock_lock_cmd_t lock_command,
				gpex_clock_lock_type_t lock_type, int clock);
extern int gpex_clock_get_max_clock(void);
#endif

#define SCREEN_OFF	BIT(0)
#define INPUT_BOOST	BIT(1)
#define MAX_BOOST	BIT(2)

struct boost_drv {
	struct delayed_work input_unboost;
	struct delayed_work max_unboost;
	struct notifier_block cpu_notif;
	struct notifier_block state_notif;
	wait_queue_head_t boost_waitq;
	spinlock_t lock;
	unsigned long input_expires;
	unsigned long max_expires;
	atomic_t state;
};

static u32 get_boost_state(struct boost_drv *b)
{
	return (u32)atomic_read(&b->state);
}

#ifdef CONFIG_INPUT_BOOST_GPU
#define BOOST_ACTIVE_MASK (INPUT_BOOST | MAX_BOOST)

static void gpu_boost_engage(void)
{
	int max_clk = gpex_clock_get_max_clock();
	int ret;

	if (max_clk <= 0) {
		pr_warn_ratelimited("GPU input boost: invalid max clock %d\\n",
				    max_clk);
		return;
	}

	ret = gpex_clock_lock_clock(GPU_CLOCK_MIN_LOCK, CLBOOST_LOCK, max_clk);
	if (ret)
		pr_warn_ratelimited("GPU input boost engage failed: %d\\n", ret);
}

static void gpu_boost_disengage(struct boost_drv *b)
{
	int ret;

	if (get_boost_state(b) & BOOST_ACTIVE_MASK)
		return;

	ret = gpex_clock_lock_clock(GPU_CLOCK_MIN_UNLOCK, CLBOOST_LOCK, 0);
	if (ret)
		pr_warn_ratelimited("GPU input boost release failed: %d\\n", ret);
}
#endif

/*
 * Re-evaluate every online CPU. CPUs sharing a policy may cause redundant
 * updates, but cpufreq_update_policy() serializes policy changes and restores
 * the user policy before CPUFREQ_ADJUST notifiers are called.
 */
static void update_online_cpu_policy(void)
{
	unsigned int cpu;

	get_online_cpus();
	for_each_online_cpu(cpu)
		cpufreq_update_policy(cpu);
	put_online_cpus();
}

static void __cpu_input_boost_kick(struct boost_drv *b)
{
	unsigned long flags;
	unsigned long delay = msecs_to_jiffies(CONFIG_INPUT_BOOST_DURATION_MS);

	spin_lock_irqsave(&b->lock, flags);
	if (atomic_read(&b->state) & SCREEN_OFF) {
		spin_unlock_irqrestore(&b->lock, flags);
		return;
	}

	b->input_expires = jiffies + delay;
	atomic_or(INPUT_BOOST, &b->state);
	spin_unlock_irqrestore(&b->lock, flags);

	wake_up(&b->boost_waitq);
	mod_delayed_work(system_unbound_wq, &b->input_unboost, delay);
}

static void __cpu_input_boost_kick_max(struct boost_drv *b,
				       unsigned int duration_ms)
{
	unsigned long flags;
	unsigned long new_expires;
	unsigned long delay;
	bool state_changed;

	if (!duration_ms)
		return;

	new_expires = jiffies + msecs_to_jiffies(duration_ms);

	spin_lock_irqsave(&b->lock, flags);
	if (atomic_read(&b->state) & SCREEN_OFF) {
		spin_unlock_irqrestore(&b->lock, flags);
		return;
	}

	/* A new wake boost must never shorten an already active boost. */
	if (!b->max_expires || time_after(new_expires, b->max_expires))
		b->max_expires = new_expires;

	delay = time_before(jiffies, b->max_expires) ?
		b->max_expires - jiffies : 1;
	state_changed = !(atomic_read(&b->state) & MAX_BOOST);
	atomic_or(MAX_BOOST, &b->state);
	spin_unlock_irqrestore(&b->lock, flags);

	if (state_changed)
		wake_up(&b->boost_waitq);
	mod_delayed_work(system_unbound_wq, &b->max_unboost, delay);
}

static void input_unboost_worker(struct work_struct *work)
{
	struct boost_drv *b = container_of(to_delayed_work(work),
					   struct boost_drv, input_unboost);
	unsigned long flags;
	unsigned long delay = 0;

	spin_lock_irqsave(&b->lock, flags);
	if (b->input_expires && time_before(jiffies, b->input_expires)) {
		delay = b->input_expires - jiffies;
	} else {
		b->input_expires = 0;
		atomic_andnot(INPUT_BOOST, &b->state);
	}
	spin_unlock_irqrestore(&b->lock, flags);

	if (delay)
		mod_delayed_work(system_unbound_wq, &b->input_unboost, delay);
	else
		wake_up(&b->boost_waitq);
}

static void max_unboost_worker(struct work_struct *work)
{
	struct boost_drv *b = container_of(to_delayed_work(work),
					   struct boost_drv, max_unboost);
	unsigned long flags;
	unsigned long delay = 0;

	spin_lock_irqsave(&b->lock, flags);
	if (b->max_expires && time_before(jiffies, b->max_expires)) {
		delay = b->max_expires - jiffies;
	} else {
		b->max_expires = 0;
		atomic_andnot(MAX_BOOST, &b->state);
	}
	spin_unlock_irqrestore(&b->lock, flags);

	if (delay)
		mod_delayed_work(system_unbound_wq, &b->max_unboost, delay);
	else
		wake_up(&b->boost_waitq);
}

/*
 * During input/wake boost, raise each policy to its currently allowed maximum.
 * CPUFreq has already applied policy/thermal/PM-QoS caps to policy->max.
 * When idle, leave the user minimum untouched.
 */
static int cpu_notifier_cb(struct notifier_block *nb,
			   unsigned long action, void *data)
{
	struct boost_drv *b = container_of(nb, struct boost_drv, cpu_notif);
	struct cpufreq_policy *policy = data;
	u32 state;

	if (action != CPUFREQ_ADJUST)
		return NOTIFY_OK;

	state = get_boost_state(b);
	if (!(state & SCREEN_OFF) && (state & (MAX_BOOST | INPUT_BOOST)))
		policy->min = policy->max;

	return NOTIFY_OK;
}

static int state_notifier_cb(struct notifier_block *nb,
			     unsigned long action, void *data)
{
	struct boost_drv *b = container_of(nb, struct boost_drv, state_notif);
	unsigned long flags;

	switch (action) {
	case STATE_NOTIFIER_ACTIVE:
		spin_lock_irqsave(&b->lock, flags);
		atomic_andnot(SCREEN_OFF, &b->state);
		spin_unlock_irqrestore(&b->lock, flags);
		__cpu_input_boost_kick_max(b, CONFIG_WAKE_BOOST_DURATION_MS);
		break;

	case STATE_NOTIFIER_SUSPEND:
		spin_lock_irqsave(&b->lock, flags);
		atomic_or(SCREEN_OFF, &b->state);
		atomic_andnot(INPUT_BOOST | MAX_BOOST, &b->state);
		b->input_expires = 0;
		b->max_expires = 0;
		spin_unlock_irqrestore(&b->lock, flags);

		cancel_delayed_work(&b->input_unboost);
		cancel_delayed_work(&b->max_unboost);
		wake_up(&b->boost_waitq);
		break;

	default:
		break;
	}

	return NOTIFY_OK;
}

static void cpu_input_boost_input_event(struct input_handle *handle,
					unsigned int type,
					unsigned int code, int value)
{
	struct boost_drv *b = handle->handler->private;

	/* Ignore key releases; they do not need to trigger another boost. */
	if (type == EV_KEY && value > 0) {
		__cpu_input_boost_kick(b);
		return;
	}

	/* Only real multitouch position updates, not tracking-id release events. */
	if (type == EV_ABS &&
	    (code == ABS_MT_POSITION_X || code == ABS_MT_POSITION_Y) &&
	    value >= 0)
		__cpu_input_boost_kick(b);
}

static int cpu_input_boost_input_connect(struct input_handler *handler,
					 struct input_dev *dev,
					 const struct input_device_id *id)
{
	struct input_handle *handle;
	int ret;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "cpu_input_boost_handle";

	ret = input_register_handle(handle);
	if (ret)
		goto free_handle;

	ret = input_open_device(handle);
	if (ret)
		goto unregister_handle;

	return 0;

unregister_handle:
	input_unregister_handle(handle);
free_handle:
	kfree(handle);
	return ret;
}

static void cpu_input_boost_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id cpu_input_boost_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = {
			[BIT_WORD(ABS_MT_POSITION_X)] =
				BIT_MASK(ABS_MT_POSITION_X) |
				BIT_MASK(ABS_MT_POSITION_Y)
		}
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) }
	},
	{ }
};

static struct input_handler cpu_input_boost_input_handler = {
	.event		= cpu_input_boost_input_event,
	.connect	= cpu_input_boost_input_connect,
	.disconnect	= cpu_input_boost_input_disconnect,
	.name		= "cpu_input_boost_handler",
	.id_table	= cpu_input_boost_ids
};

static int cpu_boost_thread(void *data);

static int __init cpu_input_boost_init(void)
{
	struct boost_drv *b;
	struct task_struct *boost_thread;
	int ret;

	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;

	INIT_DELAYED_WORK(&b->input_unboost, input_unboost_worker);
	INIT_DELAYED_WORK(&b->max_unboost, max_unboost_worker);
	init_waitqueue_head(&b->boost_waitq);
	spin_lock_init(&b->lock);
	atomic_set(&b->state, state_suspended ? SCREEN_OFF : 0);

	b->cpu_notif.notifier_call = cpu_notifier_cb;
	ret = cpufreq_register_notifier(&b->cpu_notif,
					CPUFREQ_POLICY_NOTIFIER);
	if (ret) {
		pr_err("failed to register cpufreq notifier: %d\n", ret);
		goto free_b;
	}

	cpu_input_boost_input_handler.private = b;
	ret = input_register_handler(&cpu_input_boost_input_handler);
	if (ret) {
		pr_err("failed to register input handler: %d\n", ret);
		goto unregister_cpu_notif;
	}

	b->state_notif.notifier_call = state_notifier_cb;
	ret = state_register_client(&b->state_notif);
	if (ret) {
		pr_err("failed to register state notifier: %d\n", ret);
		goto unregister_input_handler;
	}

	boost_thread = kthread_run(cpu_boost_thread, b, "cpu_boostd");
	if (IS_ERR(boost_thread)) {
		ret = PTR_ERR(boost_thread);
		pr_err("failed to start boost thread: %d\n", ret);
		goto unregister_state_notif;
	}

	pr_info("input/wake CPU boost enabled (input=%dms, wake=%dms)\n",
		CONFIG_INPUT_BOOST_DURATION_MS, CONFIG_WAKE_BOOST_DURATION_MS);
	return 0;

unregister_state_notif:
	state_unregister_client(&b->state_notif);
unregister_input_handler:
	input_unregister_handler(&cpu_input_boost_input_handler);
unregister_cpu_notif:
	cpufreq_unregister_notifier(&b->cpu_notif, CPUFREQ_POLICY_NOTIFIER);
free_b:
	kfree(b);
	return ret;
}

static int cpu_boost_thread(void *data)
{
	struct boost_drv *b = data;
	u32 old_state = 0;

	set_user_nice(current, -10);

	while (!kthread_should_stop()) {
		u32 curr_state;

		wait_event_interruptible(b->boost_waitq,
			(curr_state = get_boost_state(b)) != old_state ||
			kthread_should_stop());

		if (kthread_should_stop())
			break;

#ifdef CONFIG_INPUT_BOOST_GPU
		/*
		 * gpex_clock_lock_clock() can take mutexes while changing the
		 * clock. Run it in process context, never from input callbacks.
		 */
		if (!(old_state & BOOST_ACTIVE_MASK) &&
		    (curr_state & BOOST_ACTIVE_MASK))
			gpu_boost_engage();
		else if ((old_state & BOOST_ACTIVE_MASK) &&
			 !(curr_state & BOOST_ACTIVE_MASK))
			gpu_boost_disengage(b);
#endif

		if (((old_state ^ curr_state) & SCREEN_OFF) ||
		    (!!(old_state & (INPUT_BOOST | MAX_BOOST)) !=
		     !!(curr_state & (INPUT_BOOST | MAX_BOOST))))
			update_online_cpu_policy();

		old_state = curr_state;
	}

	return 0;
}
late_initcall(cpu_input_boost_init);

MODULE_DESCRIPTION("Kawa CPU input and screen-wake boost");
MODULE_LICENSE("GPL v2");
