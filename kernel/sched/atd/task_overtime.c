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

#include "../sched.h"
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
\tuid_t uid;
\tu64 count;
\tu64 sum_exec_runtime;
\tu64 sum_load;
\tu64 sum_freq;
\tchar comm[TASK_COMM_LEN];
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
\treturn READ_ONCE(p->se.avg.util_avg);
}

static void get_task_time_handler(void *data, struct task_struct *task,
                                  struct rq *rq, int tick, int ticks)
{
\tstruct kernel_task_overtime *cpu_data;
\tstruct task_time *sample;
\tunsigned long flags;
\tunsigned int cpu, idx;
\tu64 now, delta;

\tif (!READ_ONCE(atd_enable) || !task || !rq || task == rq->idle)
\t\treturn;

\tcpu = task_cpu(task);
\tif (cpu >= nr_cpu_ids || !ktask_overtime || !cpu_sample_locks)
\t\treturn;

\t/*
\t * The vendor hook supplies ticks. Convert the duration to ns, then
\t * timestamp both ends using ktime_get_ns(). The original code mixed
\t * nanoseconds for exec_start with raw jiffies for end.
\t */
\tdelta = jiffies_to_nsecs(max(ticks, 0));
\tnow = ktime_get_ns();

\tcpu_data = &ktask_overtime[cpu];
\tspin_lock_irqsave(&cpu_sample_locks[cpu], flags);
\tidx = cpu_data->idx % MAX_ACCOUNT_NUM;
\tsample = &cpu_data->task[idx];

\tsample->pid = task->pid;
\tsample->uid = from_kuid_munged(current_user_ns(), task_uid(task));
\tsample->freq = cpufreq_quick_get(cpu);
\tsample->load = task_util(task);
\tsample->end = now;
\tsample->delta = delta;
\tsample->exec_start = now > delta ? now - delta : 0;
\tstrscpy(sample->comm, task->comm, TASK_COMM_LEN);

\tcpu_data->idx++;
\tspin_unlock_irqrestore(&cpu_sample_locks[cpu], flags);
}

struct atd_proc_result {
\tpid_t pid;
\tuid_t uid;
\tu64 count;
\tu64 sum_exec_runtime;
\tu64 sum_load;
\tu64 sum_freq;
\tchar comm[TASK_COMM_LEN];
};

static void handle_func(u64 start, u64 end)
{
\tint cpu;
\tunsigned int j;

\tif (!tasktimes || !ktask_overtime)
\t\treturn;

\tmemset(tasktimes, 0, sizeof(*tasktimes) * MAX_ATD_PID);

\tfor_each_possible_cpu(cpu) {
\t\tstruct kernel_task_overtime *cpu_data;
\t\tunsigned long flags;

\t\tif (cpu >= nr_cpu_ids)
\t\t\tcontinue;

\t\tcpu_data = &ktask_overtime[cpu];
\t\tspin_lock_irqsave(&cpu_sample_locks[cpu], flags);

\t\tfor (j = 0; j < MAX_ACCOUNT_NUM; j++) {
\t\t\tstruct task_time *sample = &cpu_data->task[j];
\t\t\tstruct acct_tasktime *act;

\t\t\tif (sample->pid <= 0 || sample->pid >= MAX_ATD_PID)
\t\t\t\tcontinue;
\t\t\tif (sample->exec_start < start || sample->end > end)
\t\t\t\tcontinue;

\t\t\tact = &tasktimes[sample->pid];
\t\t\tact->sum_exec_runtime += sample->delta;
\t\t\tact->uid = sample->uid;
\t\t\tact->sum_freq += sample->freq;
\t\t\tact->sum_load += sample->load;
\t\t\tact->count++;
\t\t\tstrscpy(act->comm, sample->comm, TASK_COMM_LEN);
\t\t}

\t\tspin_unlock_irqrestore(&cpu_sample_locks[cpu], flags);
\t}
}

void get_all_atd_info(int *cnt, struct abnormal_tsk_info *val)
{
\tunsigned long flags;
\tunsigned int i, n;

\tif (!cnt || !val)
\t\treturn;

\tspin_lock_irqsave(&atd_lock, flags);
\tn = atd_count;
\tfor (i = 0; i < n; i++)
\t\tval[i] = task_info[(atd_head + i) % MAX_ATD_INFO];
\t*cnt = n;
\tatd_count = 0;
\tatd_head = 0;
\tspin_unlock_irqrestore(&atd_lock, flags);
}
EXPORT_SYMBOL_GPL(get_all_atd_info);

static int tsk_show(struct seq_file *m, void *v)
{
\tunsigned long flags;
\tunsigned int i;

\tseq_puts(m, "pid\\tuid\\texec_time\\tavg_freq\\tavg_load\\tts\\tcomm\\n");

\tspin_lock_irqsave(&atd_lock, flags);
\tfor (i = 0; i < atd_count; i++) {
\t\tstruct abnormal_tsk_info *tsk =
\t\t\t&task_info[(atd_head + i) % MAX_ATD_INFO];

\t\tseq_printf(m, "%d\\t%d\\t%llu\\t%u\\t%u\\t%ld\\t%s\\n",
\t\t           tsk->pid, tsk->uid, tsk->runtime,
\t\t           tsk->avg_freq, tsk->avg_load, tsk->date, tsk->comm);
\t}
\tspin_unlock_irqrestore(&atd_lock, flags);
\treturn 0;
}

static int tsk_open(struct inode *inode, struct file *file)
{
\treturn single_open(file, tsk_show, NULL);
}

static const struct proc_ops tsk_proc_ops = {
\t.proc_open = tsk_open,
\t.proc_read = seq_read,
\t.proc_lseek = seq_lseek,
\t.proc_release = single_release,
};

static ssize_t atd_uint_read(char __user *buf, size_t count, loff_t *ppos,
                             unsigned int value)
{
\tchar page[16];
\tint len = scnprintf(page, sizeof(page), "%u\\n", value);

\treturn simple_read_from_buffer(buf, count, ppos, page, len);
}

static ssize_t atd_uint_write(const char __user *buf, size_t count,
                              unsigned int *value)
{
\tchar page[PROC_NUMBUF];
\tunsigned int new_value;
\tsize_t len = min(count, sizeof(page) - 1);
\tint ret;

\tif (copy_from_user(page, buf, len))
\t\treturn -EFAULT;
\tpage[len] = '\\0';
\tret = kstrtouint(strim(page), 0, &new_value);
\tif (ret)
\t\treturn ret;

\tWRITE_ONCE(*value, new_value);
\treturn count;
}

static ssize_t atd_enable_read(struct file *file, char __user *buf,
                               size_t count, loff_t *ppos)
{
\treturn atd_uint_read(buf, count, ppos, READ_ONCE(atd_enable));
}

static ssize_t atd_enable_write(struct file *file, const char __user *buf,
                                size_t count, loff_t *ppos)
{
\treturn atd_uint_write(buf, count, &atd_enable);
}

static const struct proc_ops atd_enable_proc_ops = {
\t.proc_read = atd_enable_read,
\t.proc_write = atd_enable_write,
\t.proc_lseek = default_llseek,
};

static ssize_t atd_level_read(struct file *file, char __user *buf,
                              size_t count, loff_t *ppos)
{
\treturn atd_uint_read(buf, count, ppos, READ_ONCE(atd_level));
}

static ssize_t atd_level_write(struct file *file, const char __user *buf,
                               size_t count, loff_t *ppos)
{
\treturn atd_uint_write(buf, count, &atd_level);
}

static const struct proc_ops atd_level_proc_ops = {
\t.proc_read = atd_level_read,
\t.proc_write = atd_level_write,
\t.proc_lseek = default_llseek,
};

static void delayed_work_func(struct work_struct *work)
{
\tu64 now = ktime_get_ns();
\tunsigned int pid;

\thandle_func(last_sample_ns, now);

\tfor (pid = 1; pid < MAX_ATD_PID; pid++) {
\t\tstruct acct_tasktime *act = &tasktimes[pid];
\t\tu64 runtime_ms, avg_freq;
\t\tstruct abnormal_tsk_info result;
\t\tstruct timespec64 boot_time;
\t\tunsigned long flags;

\t\tif (!act->count)
\t\t\tcontinue;

\t\truntime_ms = div64_u64(act->sum_exec_runtime, NSEC_PER_MSEC);
\t\tavg_freq = div64_u64(act->sum_freq, act->count);

\t\tif (runtime_ms < (PERIOD * MSEC_PER_SEC * READ_ONCE(up_thresh)) / 100)
\t\t\tcontinue;
\t\tif (avg_freq < READ_ONCE(up_freq_khz))
\t\t\tcontinue;
\t\tif (!READ_ONCE(atd_enable))
\t\t\tcontinue;

\t\tmemset(&result, 0, sizeof(result));
\t\tresult.pid = pid;
\t\tresult.uid = act->uid;
\t\tresult.runtime = runtime_ms;
\t\tresult.avg_freq = min_t(u64, avg_freq, U32_MAX);
\t\tresult.avg_load = min_t(u64,
\t\t\tdiv64_u64(act->sum_load, act->count), U32_MAX);
\t\tstrscpy(result.comm, act->comm, TASK_COMM_LEN);
\t\tktime_get_boottime_ts64(&boot_time);
\t\tresult.date = boot_time.tv_sec * MSEC_PER_SEC +
\t\t\tboot_time.tv_nsec / NSEC_PER_MSEC;

\t\tspin_lock_irqsave(&atd_lock, flags);
\t\tif (atd_count < MAX_ATD_INFO) {
\t\t\ttask_info[(atd_head + atd_count) % MAX_ATD_INFO] = result;
\t\t\tatd_count++;
\t\t} else {
\t\t\ttask_info[atd_head] = result;
\t\t\tatd_head = (atd_head + 1) % MAX_ATD_INFO;
\t\t}
\t\tspin_unlock_irqrestore(&atd_lock, flags);
\t}

\tlast_sample_ns = now;
\tqueue_delayed_work(atd_wq, &atd_work, PERIOD * HZ);
}

static int __init proc_task_overtime_init(void)
{
\tint cpu, ret;
\tstruct proc_dir_entry *entry;

\tif (!nr_cpu_ids || nr_cpu_ids > NR_CPUS)
\t\treturn -EINVAL;

\tktask_overtime = vzalloc(array_size(nr_cpu_ids,
\t\t\t\t\t       sizeof(*ktask_overtime)));
\tif (!ktask_overtime)
\t\treturn -ENOMEM;

\tcpu_sample_locks = kcalloc(nr_cpu_ids, sizeof(*cpu_sample_locks),
\t\t\t\t  GFP_KERNEL);
\tif (!cpu_sample_locks) {
\t\tret = -ENOMEM;
\t\tgoto err_free_rings;
\t}

\tfor_each_possible_cpu(cpu) {
\t\tspin_lock_init(&cpu_sample_locks[cpu]);
\t\tktask_overtime[cpu].task = vzalloc(array_size(MAX_ACCOUNT_NUM,
\t\t\t\t\t\t\t       sizeof(struct task_time)));
\t\tif (!ktask_overtime[cpu].task) {
\t\t\tret = -ENOMEM;
\t\t\tgoto err_free_cpu_rings;
\t\t}
\t}

\ttasktimes = vzalloc(array_size(MAX_ATD_PID, sizeof(*tasktimes)));
\tif (!tasktimes) {
\t\tret = -ENOMEM;
\t\tgoto err_free_cpu_rings;
\t}

\tret = register_trace_android_vh_account_task_time(
\t\tget_task_time_handler, NULL);
\tif (ret) {
\t\tpr_err("ATD: failed to register android_vh_account_task_time: %d\\n",
\t\t       ret);
\t\tgoto err_free_tasktimes;
\t}

\tatd_dir = proc_mkdir("atd", NULL);
\tif (!atd_dir) {
\t\tret = -ENOMEM;
\t\tgoto err_unregister_hook;
\t}

\tentry = proc_create("abnormal_task", 0444, atd_dir, &tsk_proc_ops);
\tif (!entry) {
\t\tret = -ENOMEM;
\t\tgoto err_remove_proc;
\t}

\tentry = proc_create("atd_enable", 0644, atd_dir,
\t\t\t    &atd_enable_proc_ops);
\tif (!entry) {
\t\tret = -ENOMEM;
\t\tgoto err_remove_proc;
\t}

\tentry = proc_create("atd_level", 0644, atd_dir,
\t\t\t    &atd_level_proc_ops);
\tif (!entry) {
\t\tret = -ENOMEM;
\t\tgoto err_remove_proc;
\t}

\tatd_wq = alloc_workqueue("atd_detect", WQ_MEM_RECLAIM, 1);
\tif (!atd_wq) {
\t\tret = -ENOMEM;
\t\tgoto err_remove_proc;
\t}

\tlast_sample_ns = ktime_get_ns();
\tINIT_DELAYED_WORK(&atd_work, delayed_work_func);
\tqueue_delayed_work(atd_wq, &atd_work, PERIOD * HZ);

\tpr_info("ATD: initialized for %u possible CPUs; period=%u sec, freq_threshold=%u kHz\\n",
\t\tnr_cpu_ids, PERIOD, up_freq_khz);
\treturn 0;

err_remove_proc:
\tremove_proc_subtree("atd", NULL);
\tatd_dir = NULL;
err_unregister_hook:
\tunregister_trace_android_vh_account_task_time(
\t\tget_task_time_handler, NULL);
err_free_tasktimes:
\tvfree(tasktimes);
\ttasktimes = NULL;
err_free_cpu_rings:
\tfor_each_possible_cpu(cpu) {
\t\tif (ktask_overtime[cpu].task)
\t\t\tvfree(ktask_overtime[cpu].task);
\t}
\tkfree(cpu_sample_locks);
\tcpu_sample_locks = NULL;
err_free_rings:
\tvfree(ktask_overtime);
\tktask_overtime = NULL;
\treturn ret;
}

static void __exit proc_task_overtime_exit(void)
{
\tint cpu;

\tif (atd_wq) {
\t\tcancel_delayed_work_sync(&atd_work);
\t\tdestroy_workqueue(atd_wq);
\t\tatd_wq = NULL;
\t}

\tunregister_trace_android_vh_account_task_time(
\t\tget_task_time_handler, NULL);
\tremove_proc_subtree("atd", NULL);
\tatd_dir = NULL;

\tvfree(tasktimes);
\ttasktimes = NULL;

\tfor_each_possible_cpu(cpu) {
\t\tif (ktask_overtime && ktask_overtime[cpu].task)
\t\t\tvfree(ktask_overtime[cpu].task);
\t}

\tkfree(cpu_sample_locks);
\tcpu_sample_locks = NULL;
\tvfree(ktask_overtime);
\tktask_overtime = NULL;
}

module_init(proc_task_overtime_init);
module_exit(proc_task_overtime_exit);

MODULE_DESCRIPTION("Oplus Abnormal Task Detection");
MODULE_LICENSE("GPL");
