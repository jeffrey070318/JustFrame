/**
 * @file soft_timer.h
 * @brief 基于注入毫秒时钟的单次/周期软件定时器管理器（零堆分配）。
 */

#ifndef SOFT_TIMER_H
#define SOFT_TIMER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef SOFT_TIMER_MAX_COUNT
#define SOFT_TIMER_MAX_COUNT 16u
#endif

typedef uint32_t (*soft_timer_clock_ms_fn_t)(void);
typedef void (*soft_timer_cb_t)(void *ctx);

typedef struct
{
    soft_timer_cb_t cb;
    void *ctx;
    uint32_t period_ms;
    uint32_t expire_ms;
    bool periodic;
    bool active;
    bool used;
} soft_timer_slot_t;

typedef struct
{
    soft_timer_clock_ms_fn_t clock_ms_fn;
    soft_timer_slot_t slots[SOFT_TIMER_MAX_COUNT];
    bool initialized;
} soft_timer_mgr_t;

bool soft_timer_mgr_init(soft_timer_mgr_t *mgr, soft_timer_clock_ms_fn_t clock_ms_fn);

/* 注册定时器（默认停止态），返回槽位句柄 [0..MAX-1]，失败返回 -1。 */
int8_t soft_timer_create(soft_timer_mgr_t *mgr, uint32_t period_ms, bool periodic,
                         soft_timer_cb_t cb, void *ctx);

bool soft_timer_start(soft_timer_mgr_t *mgr, int8_t handle);
bool soft_timer_stop(soft_timer_mgr_t *mgr, int8_t handle);
bool soft_timer_restart(soft_timer_mgr_t *mgr, int8_t handle, uint32_t new_period_ms);

/* 轮询触发全部到期定时器，返回本次触发数量。 */
uint8_t soft_timer_poll(soft_timer_mgr_t *mgr);


#ifdef __cplusplus
}
#endif

#endif
