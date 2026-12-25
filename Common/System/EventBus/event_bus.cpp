/**
 * @file event_bus.cpp
 * @brief 静态表离散事件总线实现：持短临界区拷贝快照，临界区外执行回调以允许重入发布或订阅。
 */

#include "event_bus.hpp"
#include <cstring>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_EVENT_BUS_LOCK()   taskENTER_CRITICAL()
#define JF_EVENT_BUS_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_EVENT_BUS_LOCK()   ((void)0)
#define JF_EVENT_BUS_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

struct EventSubSlot {
    EventCb cb;
    void *ctx;
};

struct EventChannel {
    EventSubSlot subs[JF_EVENT_BUS_MAX_SUBS_PER_EVENT];
    uint8_t count;
};

EventChannel g_channels[JF_EVENT_BUS_MAX_EVENTS];

void ForwardEventCb(EventId event, const void *payload, void *ctx) noexcept {
    (void)event;
    const auto dst = static_cast<EventId>(reinterpret_cast<std::uintptr_t>(ctx));
    (void)EventBus::Publish(dst, payload);
}

} // namespace

void EventBus::Init() noexcept {
    JF_EVENT_BUS_LOCK();
    std::memset(g_channels, 0, sizeof(g_channels));
    JF_EVENT_BUS_UNLOCK();
}

bool EventBus::Subscribe(EventId event, EventCb cb, void *ctx) noexcept {
    if (static_cast<std::size_t>(event) >= JF_EVENT_BUS_MAX_EVENTS || cb == nullptr) {
        return false;
    }

    bool ok = false;
    JF_EVENT_BUS_LOCK();
    EventChannel &ch = g_channels[event];

    bool exists = false;
    for (uint8_t i = 0u; i < ch.count; ++i) {
        if (ch.subs[i].cb == cb && ch.subs[i].ctx == ctx) {
            exists = true;
            ok = true;
            break;
        }
    }

    if (!exists && ch.count < JF_EVENT_BUS_MAX_SUBS_PER_EVENT) {
        ch.subs[ch.count].cb = cb;
        ch.subs[ch.count].ctx = ctx;
        ch.count++;
        ok = true;
    }

    JF_EVENT_BUS_UNLOCK();
    return ok;
}

bool EventBus::Unsubscribe(EventId event, EventCb cb, void *ctx) noexcept {
    if (static_cast<std::size_t>(event) >= JF_EVENT_BUS_MAX_EVENTS || cb == nullptr) {
        return false;
    }

    bool removed = false;
    JF_EVENT_BUS_LOCK();
    EventChannel &ch = g_channels[event];

    for (uint8_t i = 0u; i < ch.count; ++i) {
        if (ch.subs[i].cb == cb && ch.subs[i].ctx == ctx) {
            for (uint8_t j = static_cast<uint8_t>(i + 1u); j < ch.count; ++j) {
                ch.subs[j - 1u] = ch.subs[j];
            }
            ch.count--;
            ch.subs[ch.count].cb = nullptr;
            ch.subs[ch.count].ctx = nullptr;
            removed = true;
            break;
        }
    }

    JF_EVENT_BUS_UNLOCK();
    return removed;
}

uint8_t EventBus::Publish(EventId event, const void *payload) noexcept {
    if (static_cast<std::size_t>(event) >= JF_EVENT_BUS_MAX_EVENTS) {
        return 0u;
    }

    EventSubSlot snapshot[JF_EVENT_BUS_MAX_SUBS_PER_EVENT];
    uint8_t n = 0u;

    JF_EVENT_BUS_LOCK();
    const EventChannel &ch = g_channels[event];
    for (uint8_t i = 0u; i < ch.count && n < JF_EVENT_BUS_MAX_SUBS_PER_EVENT; ++i) {
        if (ch.subs[i].cb != nullptr) {
            snapshot[n++] = ch.subs[i];
        }
    }
    JF_EVENT_BUS_UNLOCK();

    for (uint8_t i = 0u; i < n; ++i) {
        snapshot[i].cb(event, payload, snapshot[i].ctx);
    }
    return n;
}

uint8_t EventBus::ApplyBindings(const EventBinding *table, uint8_t count) noexcept {
    if (table == nullptr || count == 0u) {
        return 0u;
    }
    uint8_t applied = 0u;
    for (uint8_t i = 0u; i < count; ++i) {
        if (table[i].src_event == table[i].dst_event) {
            continue;
        }
        void *dst_ctx = reinterpret_cast<void *>(static_cast<std::uintptr_t>(table[i].dst_event));
        if (Subscribe(table[i].src_event, ForwardEventCb, dst_ctx)) {
            applied++;
        }
    }
    return applied;
}

} // namespace jf
