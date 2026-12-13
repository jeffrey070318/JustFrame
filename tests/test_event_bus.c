/**
 * @file test_event_bus.c
 * @brief 测试 EventBus 订阅去重、取消订阅、上下文隔离与回调重入发布。
 */

#include <assert.h>
#include <stdint.h>
#include "event_bus.h"

enum
{
    EVT_MODE_CHANGED = 0u,
    EVT_CHAINED = 1u
};

typedef struct
{
    uint32_t calls;
    int32_t last_value;
} listener_state_t;

static void record_cb(event_id_t event, const void *payload, void *ctx)
{
    (void)event;
    listener_state_t *st = (listener_state_t *)ctx;
    st->calls++;
    if (payload != NULL)
        st->last_value = *(const int32_t *)payload;
}

static void reentrant_cb(event_id_t event, const void *payload, void *ctx)
{
    (void)event;
    (void)ctx;
    const int32_t next_val = *(const int32_t *)payload + 100;
    (void)event_bus_publish(EVT_CHAINED, &next_val);
}

int main(void)
{
    event_bus_init();

    listener_state_t a = {0};
    listener_state_t b = {0};
    listener_state_t chained = {0};

    /* 相同 (cb, ctx) 重复订阅幂等，不同 ctx 视为独立订阅者。 */
    assert(event_bus_subscribe(EVT_MODE_CHANGED, record_cb, &a));
    assert(event_bus_subscribe(EVT_MODE_CHANGED, record_cb, &a));
    assert(event_bus_subscribe(EVT_MODE_CHANGED, record_cb, &b));
    assert(event_bus_subscribe(EVT_MODE_CHANGED, reentrant_cb, NULL));
    assert(event_bus_subscribe(EVT_CHAINED, record_cb, &chained));

    const int32_t mode = 7;
    assert(event_bus_publish(EVT_MODE_CHANGED, &mode) == 3u);
    assert(a.calls == 1u && a.last_value == 7);
    assert(b.calls == 1u && b.last_value == 7);
    assert(chained.calls == 1u && chained.last_value == 107);

    /* 取消订阅后仅剩余订阅者收到通知。 */
    assert(event_bus_unsubscribe(EVT_MODE_CHANGED, record_cb, &a));
    assert(!event_bus_unsubscribe(EVT_MODE_CHANGED, record_cb, &a));

    const int32_t mode2 = 9;
    assert(event_bus_publish(EVT_MODE_CHANGED, &mode2) == 2u);
    assert(a.calls == 1u);
    assert(b.calls == 2u && b.last_value == 9);
    assert(chained.calls == 2u && chained.last_value == 109);

    /* 越界事件 ID 与空回调拦截。 */
    assert(!event_bus_subscribe(EVENT_BUS_MAX_EVENTS, record_cb, &a));
    assert(!event_bus_subscribe(EVT_MODE_CHANGED, NULL, &a));
    assert(event_bus_publish(EVENT_BUS_MAX_EVENTS, &mode2) == 0u);
    return 0;
}
