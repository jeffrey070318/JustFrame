/**
 * @file event_bus.c
 * @brief 静态表离散事件总线实现：持短临界区拷贝快照，临界区外执行回调以允许回调内重入发布或订阅。
 */

#include "event_bus.h"
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define EVENT_BUS_LOCK()   taskENTER_CRITICAL()
#define EVENT_BUS_UNLOCK() taskEXIT_CRITICAL()
#else
#define EVENT_BUS_LOCK()   ((void)0)
#define EVENT_BUS_UNLOCK() ((void)0)
#endif

typedef struct
{
    event_cb_t cb;
    void *ctx;
} event_sub_slot_t;

typedef struct
{
    event_sub_slot_t subs[EVENT_BUS_MAX_SUBS_PER_EVENT];
    uint8_t count;
} event_channel_t;

static event_channel_t s_channels[EVENT_BUS_MAX_EVENTS];

void event_bus_init(void)
{
    EVENT_BUS_LOCK();
    memset(s_channels, 0, sizeof(s_channels));
    EVENT_BUS_UNLOCK();
}

bool event_bus_subscribe(event_id_t event, event_cb_t cb, void *ctx)
{
    if ((size_t)event >= EVENT_BUS_MAX_EVENTS || cb == NULL)
        return false;

    bool ok = false;
    EVENT_BUS_LOCK();
    event_channel_t *ch = &s_channels[event];

    bool exists = false;
    for (uint8_t i = 0u; i < ch->count; ++i)
    {
        if (ch->subs[i].cb == cb && ch->subs[i].ctx == ctx)
        {
            exists = true;
            ok = true;
            break;
        }
    }

    if (!exists && ch->count < EVENT_BUS_MAX_SUBS_PER_EVENT)
    {
        ch->subs[ch->count].cb = cb;
        ch->subs[ch->count].ctx = ctx;
        ch->count++;
        ok = true;
    }

    EVENT_BUS_UNLOCK();
    return ok;
}

bool event_bus_unsubscribe(event_id_t event, event_cb_t cb, void *ctx)
{
    if ((size_t)event >= EVENT_BUS_MAX_EVENTS || cb == NULL)
        return false;

    bool removed = false;
    EVENT_BUS_LOCK();
    event_channel_t *ch = &s_channels[event];

    for (uint8_t i = 0u; i < ch->count; ++i)
    {
        if (ch->subs[i].cb == cb && ch->subs[i].ctx == ctx)
        {
            for (uint8_t j = (uint8_t)(i + 1u); j < ch->count; ++j)
                ch->subs[j - 1u] = ch->subs[j];
            ch->count--;
            ch->subs[ch->count].cb = NULL;
            ch->subs[ch->count].ctx = NULL;
            removed = true;
            break;
        }
    }

    EVENT_BUS_UNLOCK();
    return removed;
}

uint8_t event_bus_publish(event_id_t event, const void *payload)
{
    if ((size_t)event >= EVENT_BUS_MAX_EVENTS)
        return 0u;

    event_sub_slot_t snapshot[EVENT_BUS_MAX_SUBS_PER_EVENT];
    uint8_t n = 0u;

    EVENT_BUS_LOCK();
    const event_channel_t *ch = &s_channels[event];
    for (uint8_t i = 0u; i < ch->count && n < EVENT_BUS_MAX_SUBS_PER_EVENT; ++i)
    {
        if (ch->subs[i].cb != NULL)
            snapshot[n++] = ch->subs[i];
    }
    EVENT_BUS_UNLOCK();

    for (uint8_t i = 0u; i < n; ++i)
        snapshot[i].cb(event, payload, snapshot[i].ctx);

    return n;
}
