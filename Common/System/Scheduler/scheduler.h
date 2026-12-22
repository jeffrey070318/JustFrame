/**
 * @file scheduler.h
 * @brief 裸机协作式微秒周期调度器：实测 dt_s 注入、执行耗时峰值统计与超期防连拍重同步。
 */

#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SCHEDULER_MAX_TASKS
#define SCHEDULER_MAX_TASKS 16u
#endif

typedef uint64_t (*scheduler_clock_us_fn_t)(void);
typedef void (*scheduler_task_fn_t)(float dt_s, void *ctx);

typedef struct
{
    const char *name;
    scheduler_task_fn_t fn;
    void *ctx;
    uint32_t period_us;
    uint64_t next_due_us;
    uint64_t last_run_us;
    uint32_t last_exec_us;
    uint32_t max_exec_us;
    uint32_t run_count;
    uint32_t overrun_count;
    bool enabled;
    bool started;
} scheduler_task_t;

typedef struct
{
    scheduler_clock_us_fn_t clock_us_fn;
    scheduler_task_t tasks[SCHEDULER_MAX_TASKS];
    uint8_t task_count;
    bool initialized;
} scheduler_t;

bool scheduler_init(scheduler_t *sched, scheduler_clock_us_fn_t clock_us_fn);

/* 注册周期任务，返回任务槽位索引，失败返回 -1。 */
int8_t scheduler_add_task(scheduler_t *sched, const char *name,
                          uint32_t period_us, scheduler_task_fn_t fn, void *ctx);

bool scheduler_set_enabled(scheduler_t *sched, uint8_t task_idx, bool enabled);

/* 轮询执行所有到期任务，返回本次实际执行的任务数。 */
uint8_t scheduler_poll(scheduler_t *sched);

const scheduler_task_t *scheduler_get_task(const scheduler_t *sched, uint8_t task_idx);


#ifdef __cplusplus
}
#endif

#endif
