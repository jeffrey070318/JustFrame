/**
 * @file event_bus.hpp
 * @brief C++17 类型安全事件总线与声明式事件绑定封装（支持任意无捕获/成员函数回调与静态表绑定）。
 */

#pragma once

#include <cstdint>
#include <type_traits>
#include "cmd_arbiter.h"
#include "event_bus.h"

namespace jf {

class EventBus {
public:
    static void Init() noexcept { event_bus_init(); }

    static bool Subscribe(event_id_t event, event_cb_t cb, void *ctx = nullptr) noexcept {
        return event_bus_subscribe(event, cb, ctx);
    }

    template <typename Obj, void (Obj::*Method)(event_id_t, const void *)>
    static bool SubscribeMember(event_id_t event, Obj *obj) noexcept {
        if (obj == nullptr) {
            return false;
        }
        return event_bus_subscribe(
            event,
            [](event_id_t e, const void *payload, void *ctx) {
                (static_cast<Obj *>(ctx)->*Method)(e, payload);
            },
            obj);
    }

    static bool Unsubscribe(event_id_t event, event_cb_t cb, void *ctx = nullptr) noexcept {
        return event_bus_unsubscribe(event, cb, ctx);
    }

    static uint8_t Publish(event_id_t event, const void *payload = nullptr) noexcept {
        return event_bus_publish(event, payload);
    }

    template <typename T>
    static uint8_t Publish(event_id_t event, const T &payload) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "事件载荷须为可平凡拷贝类型");
        return event_bus_publish(event, &payload);
    }

    template <std::size_t N>
    static uint8_t ApplyBindings(const event_binding_t (&table)[N]) noexcept {
        static_assert(N > 0u && N <= 255u, "事件绑定表条数须在 [1, 255]");
        return event_binder_apply(table, static_cast<uint8_t>(N));
    }
};

} // namespace jf
