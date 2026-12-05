// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020 Oplus. All rights reserved.
 *
 * SM8650 / 8-CPU adaptation:
 * - use the Android task-time vendor hook;
 * - allocate the per-CPU sample rings dynamically;
 * - use a consistent ktime clock for sample windows;
 * - protect per-CPU rings and the userspace result ring;
 * - make proc permissions and init/exit cleanup explicit.
 */

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/sched.h>
#include <linux/sched/task.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/user_namespace.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>
#include <trace/hooks/sched.h>

#include "task_overtime.h"

/*
 * The original Oplus source used 1.728 GHz as an SM8450-specific threshold.
 * Keep that value as a configurable default; it is NOT asserted to be the
 * correct SM8650 threshold. The parameter is expressed in kHz.
 */
static unsigned int up_freq_khz = 1728000;
module_param(up_freq_khz, uint, 0644);
MODULE_PARM_DESC(up_freq_khz,
                 "Average task frequency threshold in kHz (device tuning required)");

static unsigned int up_thresh = 5;
module_param(up_thresh, uint, 0644);
MODULE_PARM_DESC(up_thresh,
                 "Task runtime percentage threshold over PERIOD (default 5)");

static unsigned int atd_enable = 1;
static unsigned int atd_level = 1;

static struct kernel_task_overtime *ktask_overtime;
static struct acct_tasktime {
	uid_t uid;
	u64 count;
	u64 sum_exec_runtime;
	u64 sum_load;
	u64 sum_freq;
	char comm[TASK_COMM_LEN];
} *tasktimes;

static struct abnormal_tsk_info task_info[MAX_ATD_INFO];
static unsigned int atd_count;
static unsigned int atd_head;
static DEFINE_SPINLOCK(atd_lock);
static spinlock_t *cpu_sample_locks;

static struct proc_dir_entry *atd_dir;
static struct workqueue_struct *atd_wq;
static struct delayed_work atd_work;
static u64 last_sample_ns;

static inline unsigned long task_util(struct task_struct *p)
{
	return READ_ONCE(p->se.avg.util_avg);
}

static void get_task_time_handler(void *data, struct task_struct *task,
                                  struct rq *rq, int tick, int ticks)
{
	struct kernel_task_overtime *cpu_data;
	struct task_time *sample;
	unsigned long flags;
	unsigned int cpu, idx;
	u64 now, delta;

	if (!READ_ONCE(atd_enable) || !task || !rq || task == rq->idle)
		return;

	cpu = task_cpu(task);
	if (cpu >= nr_cpu_ids || !ktask_overtime || !cpu_sample_locks)
		return;

	/*
	 * The vendor hook supplies ticks. Convert the duration to ns, then
	 * timestamp both ends using ktime_get_ns(). The original code mixed
	 * nanoseconds for exec_start with raw jiffies for end.
	 */
	delta = jiffies_to_nsecs(max(ticks, 0));
	now = ktime_get_ns();

	cpu_data = &ktask_overtime[cpu];
	spin_lock_irqsave(&cpu_sample_locks[cpu], flags);
	idx = cpu_data->idx % MAX_ACCOUNT_NUM;
	sample = &cpu_data->task[idx];

	sample->pid = task->pid;
	sample->uid = from_kuid_munged(current_user_ns(), task_uid(task));
	sample->freq = cpufreq_quick_get(cpu);
	sample->load = task_util(task);
	sample->end = now;
	sample->delta = delta;
	sample->exec_start = now > delta ? now - delta : 0;
	strscpy(sample->comm, task->comm, TASK_COMM_LEN);

	cpu_data->idx++;
	spin_unlock_irqrestore(&cpu_sample_locks[cpu], flags);
}

struct atd_proc_result {
	pid_t pid;
	uid_t uid;
	u64 count;
	u64 sum_exec_runtime;
	u64 sum_load;
	u64 sum_freq;
	char comm[TASK_COMM_LEN];
};

static void handle_func(u64 start, u64 end)
{
	int cpu;
	unsigned int j;

	if (!tasktimes || !ktask_overtime)
		return;

	memset(tasktimes, 0, sizeof(*tasktimes) * MAX_ATD_PID);

	for_each_possible_cpu(cpu) {
		struct kernel_task_overtime *cpu_data;
		unsigned long flags;

		if (cpu >= nr_cpu_ids)
			continue;

		cpu_data = &ktask_overtime[cpu];
		spin_lock_irqsave(&cpu_sample_locks[cpu], flags);

		for (j = 0; j < MAX_ACCOUNT_NUM; j++) {
			struct task_time *sample = &cpu_data->task[j];
			struct acct_tasktime *act;

			if (sample->pid <= 0 || sample->pid >= MAX_ATD_PID)
				continue;
			if (sample->exec_start < start || sample->end > end)
				continue;

			act = &tasktimes[sample->pid];
			act->sum_exec_runtime += sample->delta;
			act->uid = sample->uid;
			act->sum_freq += sample->freq;
			act->sum_load += sample->load;
			act->count++;
			strscpy(act->comm, sample->comm, TASK_COMM_LEN);
		}

		spin_unlock_irqrestore(&cpu_sample_locks[cpu], flags);
	}
}

void get_all_atd_info(int *cnt, struct abnormal_tsk_info *val)
{
	unsigned long flags;
	unsigned int i, n;

	if (!cnt || !val)
		return;

	spin_lock_irqsave(&atd_lock, flags);
	n = atd_count;
	for (i = 0; i < n; i++)
		val[i] = task_info[(atd_head + i) % MAX_ATD_INFO];
	*cnt = n;
	atd_count = 0;
	atd_head = 0;
	spin_unlock_irqrestore(&atd_lock, flags);
}
EXPORT_SYMBOL_GPL(get_all_atd_info);

static int tsk_show(struct seq_file *m, void *v)
{
	unsigned long flags;
	unsigned int i;

	seq_puts(m, "pid\	uid\	exec_time\	avg_freq\	avg_load\	ts\	comm\n");

	spin_lock_irqsave(&atd_lock, flags);
	for (i = 0; i < atd_count; i++) {
		struct abnormal_tsk_info *tsk =
			&task_info[(atd_head + i) % MAX_ATD_INFO];

		seq_printf(m, "%d\	%d\	%llu\	%u\	%u\	%ld\	%s\n",
		           tsk->pid, tsk->uid, tsk->runtime,
		           tsk->avg_freq, tsk->avg_load, tsk->date, tsk->comm);
	}
	spin_unlock_irqrestore(&atd_lock, flags);
	return 0;
}

static int tsk_open(struct inode *inode, struct file *file)
{
	return single_open(file, tsk_show, NULL);
}

static const struct proc_ops tsk_proc_ops = {
	.proc_open = tsk_open,
	.proc_read = seq_read,
	.proc_lseek = seq_lseek,
	.proc_release = single_release,
};

static ssize_t atd_uint_read(char __user *buf, size_t count, loff_t *ppos,
                             unsigned int value)
{
	char page[16];
	int len = scnprintf(page, sizeof(page), "%u\n", value);

	return simple_read_from_buffer(buf, count, ppos, page, len);
}

static ssize_t atd_uint_write(const char __user *buf, size_t count,
                              unsigned int *value)
{
	char page[PROC_NUMBUF];
	unsigned int new_value;
	size_t len = min(count, sizeof(page) - 1);
	int ret;

	if (copy_from_user(page, buf, len))
		return -EFAULT;
	page[len] = '\0';
	ret = kstrtouint(strim(page), 0, &new_value);
	if (ret)
		return ret;

	WRITE_ONCE(*value, new_value);
	return count;
}

static ssize_t atd_enable_read(struct file *file, char __user *buf,
                               size_t count, loff_t *ppos)
{
	return atd_uint_read(buf, count, ppos, READ_ONCE(atd_enable));
}

static ssize_t atd_enable_write(struct file *file, const char __user *buf,
                                size_t count, loff_t *ppos)
{
	return atd_uint_write(buf, count, &atd_enable);
}

static const struct proc_ops atd_enable_proc_ops = {
	.proc_read = atd_enable_read,
	.proc_write = atd_enable_write,
	.proc_lseek = default_llseek,
};

static ssize_t atd_level_read(struct file *file, char __user *buf,
                              size_t count, loff_t *ppos)
{
	return atd_uint_read(buf, count, ppos, READ_ONCE(atd_level));
}

static ssize_t atd_level_write(struct file *file, const char __user *buf,
                               size_t count, loff_t *ppos)
{
	return atd_uint_write(buf, count, &atd_level);
}

static const struct proc_ops atd_level_proc_ops = {
	.proc_read = atd_level_read,
	.proc_write = atd_level_write,
	.proc_lseek = default_llseek,
};

static void delayed_work_func(struct work_struct *work)
{
	u64 now = ktime_get_ns();
	unsigned int pid;

	handle_func(last_sample_ns, now);

	for (pid = 1; pid < MAX_ATD_PID; pid++) {
		struct acct_tasktime *act = &tasktimes[pid];
		u64 runtime_ms, avg_freq;
		struct abnormal_tsk_info result;
		struct timespec64 boot_time;
		unsigned long flags;

		if (!act->count)
			continue;

		runtime_ms = div64_u64(act->sum_exec_runtime, NSEC_PER_MSEC);
		avg_freq = div64_u64(act->sum_freq, act->count);

		if (runtime_ms < (PERIOD * MSEC_PER_SEC * READ_ONCE(up_thresh)) / 100)
			continue;
		if (avg_freq < READ_ONCE(up_freq_khz))
			continue;
		if (!READ_ONCE(atd_enable))
			continue;

		memset(&result, 0, sizeof(result));
		result.pid = pid;
		result.uid = act->uid;
		result.runtime = runtime_ms;
		result.avg_freq = min_t(u64, avg_freq, U32_MAX);
		result.avg_load = min_t(u64,
			div64_u64(act->sum_load, act->count), U32_MAX);
		strscpy(result.comm, act->comm, TASK_COMM_LEN);
		ktime_get_boottime_ts64(&boot_time);
		result.date = boot_time.tv_sec * MSEC_PER_SEC +
			boot_time.tv_nsec / NSEC_PER_MSEC;

		spin_lock_irqsave(&atd_lock, flags);
		if (atd_count < MAX_ATD_INFO) {
			task_info[(atd_head + atd_count) % MAX_ATD_INFO] = result;
			atd_count++;
		} else {
			task_info[atd_head] = result;
			atd_head = (atd_head + 1) % MAX_ATD_INFO;
		}
		spin_unlock_irqrestore(&atd_lock, flags);
	}

	last_sample_ns = now;
	queue_delayed_work(atd_wq, &atd_work, PERIOD * HZ);
}

static int __init proc_task_overtime_init(void)
{
	int cpu, ret;
	struct proc_dir_entry *entry;

	if (!nr_cpu_ids || nr_cpu_ids > NR_CPUS)
		return -EINVAL;

	ktask_overtime = vzalloc(array_size(nr_cpu_ids,
					       sizeof(*ktask_overtime)));
	if (!ktask_overtime)
		return -ENOMEM;

	cpu_sample_locks = kcalloc(nr_cpu_ids, sizeof(*cpu_sample_locks),
				  GFP_KERNEL);
	if (!cpu_sample_locks) {
		ret = -ENOMEM;
		goto err_free_rings;
	}

	for_each_possible_cpu(cpu) {
		spin_lock_init(&cpu_sample_locks[cpu]);
		ktask_overtime[cpu].task = vzalloc(array_size(MAX_ACCOUNT_NUM,
							       sizeof(struct task_time)));
		if (!ktask_overtime[cpu].task) {
			ret = -ENOMEM;
			goto err_free_cpu_rings;
		}
	}

	tasktimes = vzalloc(array_size(MAX_ATD_PID, sizeof(*tasktimes)));
	if (!tasktimes) {
		ret = -ENOMEM;
		goto err_free_cpu_rings;
	}

	ret = register_trace_android_vh_account_task_time(
		get_task_time_handler, NULL);
	if (ret) {
		pr_err("ATD: failed to register android_vh_account_task_time: %d\n",
		       ret);
		goto err_free_tasktimes;
	}

	atd_dir = proc_mkdir("atd", NULL);
	if (!atd_dir) {
		ret = -ENOMEM;
		goto err_unregister_hook;
	}

	entry = proc_create("abnormal_task", 0444, atd_dir, &tsk_proc_ops);
	if (!entry) {
		ret = -ENOMEM;
		goto err_remove_proc;
	}

	entry = proc_create("atd_enable", 0644, atd_dir,
			    &atd_enable_proc_ops);
	if (!entry) {
		ret = -ENOMEM;
		goto err_remove_proc;
	}

	entry = proc_create("atd_level", 0644, atd_dir,
			    &atd_level_proc_ops);
	if (!entry) {
		ret = -ENOMEM;
		goto err_remove_proc;
	}

	atd_wq = alloc_workqueue("atd_detect", WQ_MEM_RECLAIM, 1);
	if (!atd_wq) {
		ret = -ENOMEM;
		goto err_remove_proc;
	}

	last_sample_ns = ktime_get_ns();
	INIT_DELAYED_WORK(&atd_work, delayed_work_func);
	queue_delayed_work(atd_wq, &atd_work, PERIOD * HZ);

	pr_info("ATD: initialized for %u possible CPUs; period=%u sec, freq_threshold=%u kHz\n",
		nr_cpu_ids, PERIOD, up_freq_khz);
	return 0;

err_remove_proc:
	remove_proc_subtree("atd", NULL);
	atd_dir = NULL;
err_unregister_hook:
	unregister_trace_android_vh_account_task_time(
		get_task_time_handler, NULL);
err_free_tasktimes:
	vfree(tasktimes);
	tasktimes = NULL;
err_free_cpu_rings:
	for_each_possible_cpu(cpu) {
		if (ktask_overtime[cpu].task)
			vfree(ktask_overtime[cpu].task);
	}
	kfree(cpu_sample_locks);
	cpu_sample_locks = NULL;
err_free_rings:
	vfree(ktask_overtime);
	ktask_overtime = NULL;
	return ret;
}

static void __exit proc_task_overtime_exit(void)
{
	int cpu;

	if (atd_wq) {
		cancel_delayed_work_sync(&atd_work);
		destroy_workqueue(atd_wq);
		atd_wq = NULL;
	}

	unregister_trace_android_vh_account_task_time(
		get_task_time_handler, NULL);
	remove_proc_subtree("atd", NULL);
	atd_dir = NULL;

	vfree(tasktimes);
	tasktimes = NULL;

	for_each_possible_cpu(cpu) {
		if (ktask_overtime && ktask_overtime[cpu].task)
			vfree(ktask_overtime[cpu].task);
	}

	kfree(cpu_sample_locks);
	cpu_sample_locks = NULL;
	vfree(ktask_overtime);
	ktask_overtime = NULL;
}

module_init(proc_task_overtime_init);
module_exit(proc_task_overtime_exit);

MODULE_DESCRIPTION("Oplus Abnormal Task Detection");
MODULE_LICENSE("GPL");
