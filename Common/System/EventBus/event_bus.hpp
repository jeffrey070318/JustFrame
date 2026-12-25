/**
 * @file event_bus.hpp
 * @brief 轻量同步离散事件总线与声明式事件绑定表（零堆分配，支持任意无捕获/成员函数回调）。
 *
 * 事件编号由各兵种自行枚举定义，底座不绑定具体业务事件。
 * 订阅与取消订阅使用短临界区保护；发布时在临界区外同步执行回调，回调内禁止阻塞。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace jf {

#ifndef JF_EVENT_BUS_MAX_EVENTS
#define JF_EVENT_BUS_MAX_EVENTS 16u
#endif

#ifndef JF_EVENT_BUS_MAX_SUBS_PER_EVENT
#define JF_EVENT_BUS_MAX_SUBS_PER_EVENT 8u
#endif

using EventId = uint16_t;

/* 事件回调函数：payload 由发布方与订阅方约定类型且仅在回调期间有效。 */
using EventCb = void (*)(EventId event, const void *payload, void *ctx);

/* 声明式静态事件绑定项：把输入侧事件映射到业务模块目标事件，实现零耦合改键。 */
struct EventBinding {
    EventId src_event{0u};
    EventId dst_event{0u};
};

class EventBus {
public:
    /* 清空所有事件订阅表。 */
    static void Init() noexcept;

    /* 订阅事件；相同 (cb, ctx) 重复订阅幂等返回 true，表满或参数无效返回 false。 */
    static bool Subscribe(EventId event, EventCb cb, void *ctx = nullptr) noexcept;

    template <typename Obj, void (Obj::*Method)(EventId, const void *)>
    static bool SubscribeMember(EventId event, Obj *obj) noexcept {
        if (obj == nullptr) {
            return false;
        }
        return Subscribe(
            event,
            [](EventId e, const void *payload, void *ctx) {
                (static_cast<Obj *>(ctx)->*Method)(e, payload);
            },
            obj);
    }

    /* 取消订阅；找到并移除返回 true，未找到或参数无效返回 false。 */
    static bool Unsubscribe(EventId event, EventCb cb, void *ctx = nullptr) noexcept;

    /* 同步派发事件至当前全部订阅者，返回本次实际通知的订阅者数量。 */
    static uint8_t Publish(EventId event, const void *payload = nullptr) noexcept;

    template <typename T,
              std::enable_if_t<!std::is_pointer_v<std::decay_t<T>> &&
                                   !std::is_null_pointer_v<std::decay_t<T>>,
                               int> = 0>
    static uint8_t Publish(EventId event, const T &payload) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "事件载荷须为可平凡拷贝类型");
        return Publish(event, static_cast<const void *>(&payload));
    }

    /* 按静态绑定表批量注册源事件 -> 目标事件转发绑定，返回成功注册条数。 */
    static uint8_t ApplyBindings(const EventBinding *table, uint8_t count) noexcept;

    template <std::size_t N>
    static uint8_t ApplyBindings(const EventBinding (&table)[N]) noexcept {
        static_assert(N > 0u && N <= 255u, "事件绑定表条数须在 [1, 255]");
        return ApplyBindings(table, static_cast<uint8_t>(N));
    }
};

} // namespace jf
