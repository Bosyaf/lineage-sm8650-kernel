// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022, The Linux Foundation. All rights reserved.
 *
 * OPlus touch boost adapted for kernels using kobj_type.default_groups
 * and for devices exposing one cpufreq policy per CPU cluster.
 */

#define pr_fmt(fmt) "touch-boost: " fmt

#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/cpufreq.h>
#include <linux/cpu.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/input.h>
#include <linux/time.h>
#include <linux/sysfs.h>
#include <linux/pm_qos.h>
#include <linux/module.h>
#include <linux/topology.h>

struct cpu_sync {
	int cpu;
	unsigned int input_boost_min;
	unsigned int input_boost_freq;
};

/* Xiaomi 14: policies covering CPUs 0-1, 2-4, 5-6 and 7. */
#define MAX_CLUSTERS 4
#define DEFAULT_DURATION_MS 100

static int touch_boost_duration_ms = DEFAULT_DURATION_MS;
static int touch_boost_trace_debug;
static int is_init;

struct oplus_touch_boost {
	struct kobject kobj;
	unsigned int touch_boost_freq;
};

/* Preserve the original default: boost the first policy only. */
static struct oplus_touch_boost oplus_touch_boost[MAX_CLUSTERS] = {
	{ .touch_boost_freq = 1300000 }, /* policy 0: CPUs 0-1 */
	{ .touch_boost_freq = 0 },       /* policy 1: CPUs 2-4 */
	{ .touch_boost_freq = 0 },       /* policy 2: CPUs 5-6 */
	{ .touch_boost_freq = 0 },       /* policy 3: CPU 7 */
};

/* Maps every CPU to its unique cpufreq policy index. */
static DEFINE_PER_CPU(int, touch_boost_policy_id);

struct oplus_touch_boost_attr {
	struct attribute attr;
	ssize_t (*show)(struct oplus_touch_boost *otb, char *buf);
	ssize_t (*store)(struct oplus_touch_boost *otb, const char *buf,
			 size_t count);
};

static noinline int tracing_mark_write(const char *buf)
{
	trace_printk(buf);
	return 0;
}

static void cpu_freq_systrace_c(int cpu, int freq)
{
	if (READ_ONCE(touch_boost_trace_debug)) {
		char buf[256];

		snprintf(buf, sizeof(buf), "C|9999|touch_boost_min_cpu%d|%d\n",
			 cpu, freq);
		tracing_mark_write(buf);
	}
}

static ssize_t store_touch_boost_ms(struct oplus_touch_boost *otb,
				    const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;

	WRITE_ONCE(touch_boost_duration_ms, val);
	return count;
}

static ssize_t show_touch_boost_ms(struct oplus_touch_boost *otb, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 READ_ONCE(touch_boost_duration_ms));
}

static ssize_t store_touch_boost_freq(struct oplus_touch_boost *otb,
				      const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;

	WRITE_ONCE(otb->touch_boost_freq, val);
	return count;
}

static ssize_t show_touch_boost_freq(struct oplus_touch_boost *otb, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 READ_ONCE(otb->touch_boost_freq));
}

static ssize_t store_touch_boost_debug(struct oplus_touch_boost *otb,
				       const char *buf, size_t count)
{
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;

	WRITE_ONCE(touch_boost_trace_debug, !!val);
	return count;
}

static ssize_t show_touch_boost_debug(struct oplus_touch_boost *otb, char *buf)
{
	return scnprintf(buf, PAGE_SIZE, "%u\n",
			 READ_ONCE(touch_boost_trace_debug));
}

#define oplus_touch_boost_attr_rw(_name) \
static struct oplus_touch_boost_attr _name = \
__ATTR(_name, 0644, show_##_name, store_##_name)

oplus_touch_boost_attr_rw(touch_boost_freq);
oplus_touch_boost_attr_rw(touch_boost_ms);
oplus_touch_boost_attr_rw(touch_boost_debug);

static struct attribute *default_attrs[] = {
	&touch_boost_freq.attr,
	&touch_boost_ms.attr,
	&touch_boost_debug.attr,
	NULL,
};

#define to_oplus_touch_boost(k) \
	container_of(k, struct oplus_touch_boost, kobj)
#define to_attr(a) container_of(a, struct oplus_touch_boost_attr, attr)

static ssize_t show(struct kobject *kobj, struct attribute *attr, char *buf)
{
	struct oplus_touch_boost *otb = to_oplus_touch_boost(kobj);
	struct oplus_touch_boost_attr *cattr = to_attr(attr);

	if (cattr->show)
		return cattr->show(otb, buf);

	return -EIO;
}

static ssize_t store(struct kobject *kobj, struct attribute *attr,
		     const char *buf, size_t count)
{
	struct oplus_touch_boost *otb = to_oplus_touch_boost(kobj);
	struct oplus_touch_boost_attr *cattr = to_attr(attr);

	if (cattr->store)
		return cattr->store(otb, buf, count);

	return -EIO;
}

static const struct sysfs_ops sysfs_ops = {
	.show = show,
	.store = store,
};

static const struct attribute_group touch_boost_attr_group = {
	.attrs = default_attrs,
};

static const struct attribute_group *touch_boost_default_groups[] = {
	&touch_boost_attr_group,
	NULL,
};

static void touch_boost_kobj_release(struct kobject *kobj)
{
	/* The kobject is embedded in the static oplus_touch_boost array. */
}

static struct kobj_type ktype_oplus_touch_boost = {
	.sysfs_ops = &sysfs_ops,
	.release = touch_boost_kobj_release,
	.default_groups = touch_boost_default_groups,
};

static DEFINE_PER_CPU(struct cpu_sync, sync_info);
static DEFINE_PER_CPU(struct freq_qos_request, qos_req);
static struct workqueue_struct *input_boost_wq;
static struct work_struct input_boost_work;
static struct delayed_work input_boost_rem;
static u64 last_input_time;
#define MIN_INPUT_INTERVAL (150 * USEC_PER_MSEC)

static void boost_adjust_notify(struct cpufreq_policy *policy)
{
	unsigned int cpu = policy->cpu;
	struct cpu_sync *s = &per_cpu(sync_info, cpu);
	unsigned int ib_min = READ_ONCE(s->input_boost_min);
	struct freq_qos_request *req = &per_cpu(qos_req, cpu);
	int ret;
	unsigned int orig_min = policy->min;

	cpu_freq_systrace_c(cpu, ib_min);

	ret = freq_qos_update_request(req, ib_min);
	if (ret < 0)
		pr_err("Failed to update freq constraint in boost_adjust: %d\n",
		       ret);

	pr_debug("CPU%u policy min before boost: %u kHz, boost min: %u kHz, after boost: %u kHz\n",
		 cpu, orig_min, ib_min, policy->min);
}

/* Update each online cpufreq policy once, not once per CPU in that policy. */
static void update_policy_online(void)
{
	unsigned int cpu;
	struct cpufreq_policy *policy;
	cpumask_t visited;

	cpumask_clear(&visited);
	cpus_read_lock();
	for_each_online_cpu(cpu) {
		if (cpumask_test_cpu(cpu, &visited))
			continue;

		policy = cpufreq_cpu_get(cpu);
		if (!policy) {
			pr_err("%s: cpufreq policy not found for cpu%u\n",
			       __func__, cpu);
			continue;
		}

		cpumask_or(&visited, &visited, policy->related_cpus);
		boost_adjust_notify(policy);
		cpufreq_cpu_put(policy);
	}
	cpus_read_unlock();
}

static void do_input_boost_rem(struct work_struct *work)
{
	unsigned int cpu;

	pr_debug("Resetting the input boost minimum for all CPUs\n");
	for_each_possible_cpu(cpu)
		WRITE_ONCE(per_cpu(sync_info, cpu).input_boost_min, 0);

	update_policy_online();
}

static void do_input_boost(struct work_struct *work)
{
	unsigned int cpu;
	int cluster_id;
	unsigned int boost_freq;

	cancel_delayed_work_sync(&input_boost_rem);

	pr_debug("Setting the input boost minimum for all CPUs\n");
	for_each_possible_cpu(cpu) {
		cluster_id = per_cpu(touch_boost_policy_id, cpu);
		boost_freq = 0;
		if (cluster_id >= 0 && cluster_id < MAX_CLUSTERS)
			boost_freq = READ_ONCE(
				oplus_touch_boost[cluster_id].touch_boost_freq);

		WRITE_ONCE(per_cpu(sync_info, cpu).input_boost_min,
			   boost_freq);
	}

	update_policy_online();
	queue_delayed_work(input_boost_wq, &input_boost_rem,
			   msecs_to_jiffies(READ_ONCE(touch_boost_duration_ms)));
}

static void inputboost_input_event(struct input_handle *handle,
				   unsigned int type, unsigned int code,
				   int value)
{
	unsigned int i;
	int enabled = 0;
	u64 now;

	/* Boost on touch-down/movement events, not SYN or unrelated events. */
	if (type == EV_KEY) {
		if (code != BTN_TOUCH || value != 1)
			return;
	} else if (type == EV_ABS) {
		if (code != ABS_MT_POSITION_X && code != ABS_MT_POSITION_Y)
			return;
	} else {
		return;
	}

	for (i = 0; i < MAX_CLUSTERS; i++) {
		if (READ_ONCE(oplus_touch_boost[i].touch_boost_freq) > 0) {
			enabled = 1;
			break;
		}
	}
	if (!enabled)
		return;

	now = ktime_to_us(ktime_get());
	if (now - READ_ONCE(last_input_time) < MIN_INPUT_INTERVAL)
		return;

	if (work_pending(&input_boost_work))
		return;

	if (queue_work(input_boost_wq, &input_boost_work))
		WRITE_ONCE(last_input_time, now);
}

static int inputboost_input_connect(struct input_handler *handler,
				    struct input_dev *dev,
				    const struct input_device_id *id)
{
	struct input_handle *handle;
	int error;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "cpufreq";

	error = input_register_handle(handle);
	if (error)
		goto err_free;

	error = input_open_device(handle);
	if (error)
		goto err_unregister;

	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return error;
}

static void inputboost_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

/* Only match the touch panel. */
static bool inputboost_input_match(struct input_handler *handler,
				   struct input_dev *dev)
{
	/* Xiaomi 14 input device name reported by /proc/bus/input/devices. */
	return !strcmp(dev->name, "synaptics_tcm_touch");
}

static const struct input_device_id inputboost_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT |
			 INPUT_DEVICE_ID_MATCH_ABSBIT,
		.evbit = { BIT_MASK(EV_ABS) },
		.absbit = {
			[BIT_WORD(ABS_MT_POSITION_X)] =
			BIT_MASK(ABS_MT_POSITION_X) |
			BIT_MASK(ABS_MT_POSITION_Y),
		},
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_KEYBIT |
			 INPUT_DEVICE_ID_MATCH_ABSBIT,
		.keybit = { [BIT_WORD(BTN_TOUCH)] = BIT_MASK(BTN_TOUCH) },
		.absbit = {
			[BIT_WORD(ABS_X)] = BIT_MASK(ABS_X) | BIT_MASK(ABS_Y),
		},
	},
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{ },
};

static struct input_handler inputboost_input_handler = {
	.event = inputboost_input_event,
	.match = inputboost_input_match,
	.connect = inputboost_input_connect,
	.disconnect = inputboost_input_disconnect,
	.name = "touch-boost",
	.id_table = inputboost_ids,
};

static int cluster_init(int cluster_id, unsigned int first_cpu)
{
	struct oplus_touch_boost *otb;
	struct device *cpu_dev;
	int ret;

	if (cluster_id < 0 || cluster_id >= MAX_CLUSTERS)
		return -EINVAL;

	cpu_dev = get_cpu_device(first_cpu);
	if (!cpu_dev)
		return -ENODEV;

	otb = &oplus_touch_boost[cluster_id];
	pr_info("cpufreq policy %d: first cpu=%u, related policy index=%d\n",
		cluster_id, first_cpu, cluster_id);

	kobject_init(&otb->kobj, &ktype_oplus_touch_boost);
	ret = kobject_add(&otb->kobj, &cpu_dev->kobj, "touch_boost");
	if (ret) {
		pr_err("failed to create touch_boost for policy %d: %d\n",
		       cluster_id, ret);
		kobject_put(&otb->kobj);
		return ret;
	}

	return 0;
}

int touch_boost_init(void)
{
	unsigned int cpu, member;
	unsigned int first_cpu;
	int cluster_id = 0;
	int ret;
	struct cpu_sync *s;
	struct cpufreq_policy *policy;
	struct freq_qos_request *req;
	cpumask_t visited;
	struct device *cpu_dev;

	if (is_init)
		return 0;

	for_each_possible_cpu(cpu) {
		per_cpu(touch_boost_policy_id, cpu) = -1;
		s = &per_cpu(sync_info, cpu);
		s->cpu = cpu;
		s->input_boost_min = 0;
		s->input_boost_freq = 0;
	}

	input_boost_wq = alloc_workqueue("inputboost_wq", WQ_HIGHPRI, 0);
	if (!input_boost_wq)
		return -ENOMEM;

	INIT_WORK(&input_boost_work, do_input_boost);
	INIT_DELAYED_WORK(&input_boost_rem, do_input_boost_rem);
	cpumask_clear(&visited);

	/* Walk unique cpufreq policies; each policy gets one sysfs node and QoS request. */
	for_each_possible_cpu(cpu) {
		if (cpumask_test_cpu(cpu, &visited))
			continue;

		policy = cpufreq_cpu_get(cpu);
		if (!policy) {
			pr_err("%s: cpufreq policy not found for cpu%u\n",
			       __func__, cpu);
			ret = -ESRCH;
			goto err_destroy_wq;
		}

		cpumask_or(&visited, &visited, policy->related_cpus);
		first_cpu = cpumask_first(policy->related_cpus);
		if (first_cpu >= nr_cpu_ids) {
			cpufreq_cpu_put(policy);
			ret = -EINVAL;
			goto err_destroy_wq;
		}

		if (cluster_id >= MAX_CLUSTERS) {
			pr_err("Device exposes more than %u cpufreq policies\n",
			       MAX_CLUSTERS);
			cpufreq_cpu_put(policy);
			ret = -E2BIG;
			goto err_destroy_wq;
		}

		for_each_cpu(member, policy->related_cpus)
			per_cpu(touch_boost_policy_id, member) = cluster_id;

		cpu_dev = get_cpu_device(first_cpu);
		if (!cpu_dev) {
			cpufreq_cpu_put(policy);
			ret = -ENODEV;
			goto err_destroy_wq;
		}

		ret = cluster_init(cluster_id, first_cpu);
		if (ret) {
			cpufreq_cpu_put(policy);
			goto err_destroy_wq;
		}

		/* boost_adjust_notify() uses policy->cpu as the QoS request owner. */
		req = &per_cpu(qos_req, policy->cpu);
#if IS_ENABLED(CONFIG_OPLUS_OMRG)
		ret = freq_qos_add_request(&policy->constraints, req,
					   FREQ_QOS_MIN,
					   policy->cpuinfo.min_freq);
#else
		ret = freq_qos_add_request(&policy->constraints, req,
					   FREQ_QOS_MIN, policy->min);
#endif
		if (ret < 0) {
			pr_err("%s: failed to add freq constraint for policy %d: %d\n",
			       __func__, cluster_id, ret);
			cpufreq_cpu_put(policy);
			goto err_destroy_wq;
		}

		/* Ensure the policy representative CPU has a valid sync record. */
		per_cpu(sync_info, policy->cpu).cpu = policy->cpu;
		cpufreq_cpu_put(policy);
		cluster_id++;
	}

	ret = input_register_handler(&inputboost_input_handler);
	if (ret) {
		pr_err("failed to register touch input handler: %d\n", ret);
		goto err_destroy_wq;
	}

	is_init = 1;
	pr_info("initialized for %d cpufreq policies\n", cluster_id);
	return 0;

err_destroy_wq:
	/* Do not leave a partially initialized worker running. */
	if (input_boost_wq) {
		cancel_delayed_work_sync(&input_boost_rem);
		destroy_workqueue(input_boost_wq);
		input_boost_wq = NULL;
	}
	return ret;
}
