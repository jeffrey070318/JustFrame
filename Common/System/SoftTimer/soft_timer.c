/**
 * @file soft_timer.c
 * @brief 基于注入毫秒时钟的单次/周期软件定时器实现。
 */

#include "soft_timer.h"
#include <stddef.h>
#include <string.h>

bool soft_timer_mgr_init(soft_timer_mgr_t *mgr, soft_timer_clock_ms_fn_t clock_ms_fn)
{
    if (mgr == NULL || clock_ms_fn == NULL)
        return false;

    memset(mgr, 0, sizeof(*mgr));
    mgr->clock_ms_fn = clock_ms_fn;
    mgr->initialized = true;
    return true;
}

int8_t soft_timer_create(soft_timer_mgr_t *mgr, uint32_t period_ms, bool periodic,
                         soft_timer_cb_t cb, void *ctx)
{
    if (mgr == NULL || !mgr->initialized || cb == NULL || period_ms == 0u)
        return -1;

    for (uint8_t i = 0u; i < SOFT_TIMER_MAX_COUNT; ++i)
    {
        if (!mgr->slots[i].used)
        {
            soft_timer_slot_t *s = &mgr->slots[i];
            memset(s, 0, sizeof(*s));
            s->cb = cb;
            s->ctx = ctx;
            s->period_ms = period_ms;
            s->periodic = periodic;
            s->used = true;
            return (int8_t)i;
        }
    }
    return -1;
}

bool soft_timer_start(soft_timer_mgr_t *mgr, int8_t handle)
{
    if (mgr == NULL || !mgr->initialized || handle < 0 || (uint8_t)handle >= SOFT_TIMER_MAX_COUNT)
        return false;
    soft_timer_slot_t *s = &mgr->slots[(uint8_t)handle];
    if (!s->used)
        return false;

    s->expire_ms = mgr->clock_ms_fn() + s->period_ms;
    s->active = true;
    return true;
}

bool soft_timer_stop(soft_timer_mgr_t *mgr, int8_t handle)
{
    if (mgr == NULL || !mgr->initialized || handle < 0 || (uint8_t)handle >= SOFT_TIMER_MAX_COUNT)
        return false;
    soft_timer_slot_t *s = &mgr->slots[(uint8_t)handle];
    if (!s->used)
        return false;

    s->active = false;
    return true;
}

bool soft_timer_restart(soft_timer_mgr_t *mgr, int8_t handle, uint32_t new_period_ms)
{
    if (mgr == NULL || !mgr->initialized || handle < 0 ||
        (uint8_t)handle >= SOFT_TIMER_MAX_COUNT || new_period_ms == 0u)
        return false;
    soft_timer_slot_t *s = &mgr->slots[(uint8_t)handle];
    if (!s->used)
        return false;

    s->period_ms = new_period_ms;
    s->expire_ms = mgr->clock_ms_fn() + new_period_ms;
    s->active = true;
    return true;
}

uint8_t soft_timer_poll(soft_timer_mgr_t *mgr)
{
    if (mgr == NULL || !mgr->initialized)
        return 0u;

    const uint32_t now_ms = mgr->clock_ms_fn();
    uint8_t fired = 0u;

    for (uint8_t i = 0u; i < SOFT_TIMER_MAX_COUNT; ++i)
    {
        soft_timer_slot_t *s = &mgr->slots[i];
        if (!s->used || !s->active)
            continue;

        if ((int32_t)(now_ms - s->expire_ms) < 0)
            continue;

        if (s->periodic)
            s->expire_ms = now_ms + s->period_ms;
        else
            s->active = false;

        s->cb(s->ctx);
        fired += 1u;
    }

    return fired;
}
