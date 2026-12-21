/**
 * @file scheduler.c
 * @brief 裸机协作式微秒周期调度器实现。
 */

#include "scheduler.h"
#include <stddef.h>
#include <string.h>

bool scheduler_init(scheduler_t *sched, scheduler_clock_us_fn_t clock_us_fn)
{
    if (sched == NULL || clock_us_fn == NULL)
        return false;

    memset(sched, 0, sizeof(*sched));
    sched->clock_us_fn = clock_us_fn;
    sched->initialized = true;
    return true;
}

int8_t scheduler_add_task(scheduler_t *sched, const char *name,
                          uint32_t period_us, scheduler_task_fn_t fn, void *ctx)
{
    if (sched == NULL || !sched->initialized || fn == NULL ||
        period_us == 0u || sched->task_count >= SCHEDULER_MAX_TASKS)
        return -1;

    const uint8_t idx = sched->task_count;
    scheduler_task_t *t = &sched->tasks[idx];
    memset(t, 0, sizeof(*t));
    t->name = (name != NULL) ? name : "";
    t->fn = fn;
    t->ctx = ctx;
    t->period_us = period_us;
    t->next_due_us = sched->clock_us_fn();
    t->enabled = true;
    sched->task_count += 1u;
    return (int8_t)idx;
}

bool scheduler_set_enabled(scheduler_t *sched, uint8_t task_idx, bool enabled)
{
    if (sched == NULL || !sched->initialized || task_idx >= sched->task_count)
        return false;

    scheduler_task_t *t = &sched->tasks[task_idx];
    if (enabled && !t->enabled)
    {
        t->next_due_us = sched->clock_us_fn();
        t->started = false;
    }
    t->enabled = enabled;
    return true;
}

uint8_t scheduler_poll(scheduler_t *sched)
{
    if (sched == NULL || !sched->initialized)
        return 0u;

    uint8_t executed = 0u;
    for (uint8_t i = 0u; i < sched->task_count; ++i)
    {
        scheduler_task_t *t = &sched->tasks[i];
        if (!t->enabled)
            continue;

        const uint64_t now_us = sched->clock_us_fn();
        if (now_us < t->next_due_us)
            continue;

        const float dt_s = t->started
                               ? (float)(now_us - t->last_run_us) * 1e-6f
                               : (float)t->period_us * 1e-6f;
        t->last_run_us = now_us;
        t->started = true;

        t->fn(dt_s, t->ctx);

        const uint64_t end_us = sched->clock_us_fn();
        const uint32_t exec_us = (end_us >= now_us) ? (uint32_t)(end_us - now_us) : 0u;
        t->last_exec_us = exec_us;
        if (exec_us > t->max_exec_us)
            t->max_exec_us = exec_us;
        t->run_count += 1u;

        if (exec_us > t->period_us)
            t->overrun_count += 1u;

        /* 推进下一次触发时刻；严重落后时以当前时刻重同步防止连续追赶连拍。 */
        const uint64_t next = t->next_due_us + t->period_us;
        if (end_us >= next + t->period_us)
        {
            t->overrun_count += 1u;
            t->next_due_us = end_us + t->period_us;
        }
        else
        {
            t->next_due_us = next;
        }

        executed += 1u;
    }
    return executed;
}

const scheduler_task_t *scheduler_get_task(const scheduler_t *sched, uint8_t task_idx)
{
    if (sched == NULL || !sched->initialized || task_idx >= sched->task_count)
        return NULL;
    return &sched->tasks[task_idx];
}
