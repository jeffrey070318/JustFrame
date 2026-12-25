/**
 * @file topic_bus.hpp
 * @brief 单发布者多订阅者无锁双缓冲状态邮箱（TopicBus / TopicPub<T> / TopicSub<T>）与保序事件流（QueuedTopic）。
 *
 * 主题编号由各兵种枚举定义；写端支持任务或中断上下文，读端快路径全程无锁、零堆分配。
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "ring_queue.hpp"

namespace jf {

#ifndef JF_TOPIC_BUS_MAX_TOPICS
#define JF_TOPIC_BUS_MAX_TOPICS 32u
#endif

#ifndef JF_TOPIC_BUS_MAX_SUBSCRIBERS
#define JF_TOPIC_BUS_MAX_SUBSCRIBERS 48u
#endif

/* 覆盖整车关节诊断等较大状态快照，超容量的主题在注册时拒绝。 */
#ifndef JF_TOPIC_BUS_MAX_PAYLOAD_SIZE
#define JF_TOPIC_BUS_MAX_PAYLOAD_SIZE 288u
#endif

using TopicId = uint16_t;

struct TopicPubSlot;
struct TopicSubSlot;

class TopicBus {
public:
    /* 清空所有主题与订阅槽位；须在启动调度器前或主机测试初始化时调用。 */
    static void Init() noexcept;

    /* 注册主题唯一发布者；id 越界、data_size 非法、已存在发布者或尺寸不匹配时返回 nullptr。 */
    static TopicPubSlot *RegisterPub(TopicId id, std::size_t data_size) noexcept;

    /* 注册主题订阅者；允许先于发布者注册，但发布与订阅声明的 data_size 必须完全一致。 */
    static TopicSubSlot *RegisterSub(TopicId id, std::size_t data_size) noexcept;

    /* 发布最新状态快照；非阻塞、零动态分配，仅覆盖邮箱不提供事件队列语义。 */
    static bool Publish(TopicPubSlot *pub, const void *data) noexcept;

    /* 若存在未读新快照则读出到 data 并推进订阅者序号返回 true；无更新或尚未发布返回 false。 */
    static bool ReadLatest(TopicSubSlot *sub, void *data) noexcept;

    /* 读取最新快照但不依赖未读状态；只要该主题曾发布过数据即拷贝到 data 并返回 true。 */
    static bool PeekLatest(const TopicSubSlot *sub, void *data) noexcept;
};

template <typename T>
class TopicPub {
    static_assert(std::is_trivially_copyable_v<T>, "TopicPub 载荷须为可平凡拷贝类型");
    static_assert(sizeof(T) > 0u && sizeof(T) <= JF_TOPIC_BUS_MAX_PAYLOAD_SIZE,
                  "TopicPub 载荷超过 JF_TOPIC_BUS_MAX_PAYLOAD_SIZE 上限");

public:
    TopicPub() noexcept = default;
    explicit TopicPub(TopicId id) noexcept : pub_(TopicBus::RegisterPub(id, sizeof(T))) {}

    bool Register(TopicId id) noexcept {
        pub_ = TopicBus::RegisterPub(id, sizeof(T));
        return pub_ != nullptr;
    }

    bool Valid() const noexcept { return pub_ != nullptr; }
    bool Publish(const T &data) noexcept { return TopicBus::Publish(pub_, &data); }

private:
    TopicPubSlot *pub_{nullptr};
};

template <typename T>
class TopicSub {
    static_assert(std::is_trivially_copyable_v<T>, "TopicSub 载荷须为可平凡拷贝类型");
    static_assert(sizeof(T) > 0u && sizeof(T) <= JF_TOPIC_BUS_MAX_PAYLOAD_SIZE,
                  "TopicSub 载荷超过 JF_TOPIC_BUS_MAX_PAYLOAD_SIZE 上限");

public:
    TopicSub() noexcept = default;
    explicit TopicSub(TopicId id) noexcept : sub_(TopicBus::RegisterSub(id, sizeof(T))) {}

    bool Register(TopicId id) noexcept {
        sub_ = TopicBus::RegisterSub(id, sizeof(T));
        return sub_ != nullptr;
    }

    bool Valid() const noexcept { return sub_ != nullptr; }
    bool ReadLatest(T &out) noexcept { return TopicBus::ReadLatest(sub_, &out); }
    bool PeekLatest(T &out) const noexcept { return TopicBus::PeekLatest(sub_, &out); }

private:
    TopicSubSlot *sub_{nullptr};
};

/* 保序非覆盖事件流 Topic（基于缓存行对齐 SPSC RingQueue，零堆分配）。 */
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
