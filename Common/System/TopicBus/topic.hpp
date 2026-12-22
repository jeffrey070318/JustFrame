/**
 * @file topic.hpp
 * @brief C++17 类型安全 TopicBus 模板封装（最新快照邮箱 TopicPub/TopicSub + 无锁事件流 QueuedTopic，零堆分配）。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "ring_queue.hpp"
#include "topic_bus.h"

namespace jf {

inline void TopicBusInit() noexcept { topic_bus_init(); }

template <typename T>
class TopicPub {
    static_assert(std::is_trivially_copyable_v<T>, "TopicPub 载荷须为可平凡拷贝类型");
    static_assert(sizeof(T) > 0u && sizeof(T) <= TOPIC_BUS_MAX_PAYLOAD_SIZE,
                  "TopicPub 载荷超过 TOPIC_BUS_MAX_PAYLOAD_SIZE 上限");

public:
    TopicPub() noexcept = default;
    explicit TopicPub(topic_id_t id) noexcept : pub_(topic_bus_register_pub(id, sizeof(T))) {}

    bool Register(topic_id_t id) noexcept {
        pub_ = topic_bus_register_pub(id, sizeof(T));
        return pub_ != nullptr;
    }

    bool Valid() const noexcept { return pub_ != nullptr; }
    bool Publish(const T &data) noexcept { return topic_bus_publish(pub_, &data); }

private:
    topic_pub_t *pub_{nullptr};
};

template <typename T>
class TopicSub {
    static_assert(std::is_trivially_copyable_v<T>, "TopicSub 载荷须为可平凡拷贝类型");
    static_assert(sizeof(T) > 0u && sizeof(T) <= TOPIC_BUS_MAX_PAYLOAD_SIZE,
                  "TopicSub 载荷超过 TOPIC_BUS_MAX_PAYLOAD_SIZE 上限");

public:
    TopicSub() noexcept = default;
    explicit TopicSub(topic_id_t id) noexcept : sub_(topic_bus_register_sub(id, sizeof(T))) {}

    bool Register(topic_id_t id) noexcept {
        sub_ = topic_bus_register_sub(id, sizeof(T));
        return sub_ != nullptr;
    }

    bool Valid() const noexcept { return sub_ != nullptr; }
    bool ReadLatest(T &out) noexcept { return topic_bus_read_latest(sub_, &out); }
    bool PeekLatest(T &out) const noexcept { return topic_bus_peek_latest(sub_, &out); }

private:
    topic_sub_t *sub_{nullptr};
};

/* 保序非覆盖事件流 Topic（借鉴 LibXR QueuedSubscriber，基于缓存行对齐 SPSC RingQueue，零堆分配）。 */
template <typename T, std::size_t Depth = 16u>
class QueuedTopic {
    static_assert(std::is_trivially_copyable_v<T>, "QueuedTopic 元素须为可平凡拷贝类型");

public:
    bool Publish(const T &item) noexcept { return queue_.Push(item); }
    bool Receive(T &out) noexcept { return queue_.Pop(out); }
    bool Peek(T &out, std::size_t offset = 0u) const noexcept { return queue_.Peek(out, offset); }
    std::size_t Pending() const noexcept { return queue_.Count(); }
    void Clear() noexcept { queue_.Clear(); }

private:
    RingQueue<T, Depth> queue_{};
};

} // namespace jf
