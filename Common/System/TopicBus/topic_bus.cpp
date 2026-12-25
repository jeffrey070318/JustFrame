/**
 * @file topic_bus.cpp
 * @brief 无锁双缓冲状态邮箱实现；注册阶段使用短临界区，高频读写快路径零关中断。
 */

#include "topic_bus.hpp"
#include <cstring>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_TOPIC_BUS_LOCK()   taskENTER_CRITICAL()
#define JF_TOPIC_BUS_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_TOPIC_BUS_LOCK()   ((void)0)
#define JF_TOPIC_BUS_UNLOCK() ((void)0)
#endif

namespace jf {

/* 写端先填充非活动槽 payload[(seq + 1) & 1]，release 屏障后原子更新 sequence；
 * 读端对比读前/读后序号差小于 2，确保正在读取的槽位未被写端覆写。 */
struct TopicPubSlot {
    bool initialized;
    bool has_pub;
    uint16_t data_size;
    volatile uint32_t sequence;
    uint8_t payload[2][JF_TOPIC_BUS_MAX_PAYLOAD_SIZE];
};

struct TopicSubSlot {
    TopicPubSlot *topic;
    uint32_t last_sequence;
};

namespace {

constexpr uint32_t kReadMaxRetries = 3u;

TopicPubSlot g_topics[JF_TOPIC_BUS_MAX_TOPICS];
TopicSubSlot g_subs[JF_TOPIC_BUS_MAX_SUBSCRIBERS];
std::size_t g_sub_count = 0u;

bool IsValidArgs(TopicId id, std::size_t data_size) noexcept {
    return static_cast<std::size_t>(id) < JF_TOPIC_BUS_MAX_TOPICS && data_size > 0u &&
           data_size <= JF_TOPIC_BUS_MAX_PAYLOAD_SIZE;
}

bool ReadConsistent(const TopicPubSlot &topic, void *data, uint32_t *seq_out) noexcept {
    for (uint32_t attempt = 0u; attempt < kReadMaxRetries; ++attempt) {
        const uint32_t seq_before = __atomic_load_n(&topic.sequence, __ATOMIC_ACQUIRE);
        if (seq_before == 0u) {
            return false;
        }
        std::memcpy(data, topic.payload[seq_before & 1u], topic.data_size);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t seq_after = __atomic_load_n(&topic.sequence, __ATOMIC_ACQUIRE);

        if (static_cast<uint32_t>(seq_after - seq_before) < 2u) {
            if (seq_out != nullptr) {
                *seq_out = seq_before;
            }
            return true;
        }
    }
    return false;
}

} // namespace

void TopicBus::Init() noexcept {
    JF_TOPIC_BUS_LOCK();
    std::memset(g_topics, 0, sizeof(g_topics));
    std::memset(g_subs, 0, sizeof(g_subs));
    g_sub_count = 0u;
    JF_TOPIC_BUS_UNLOCK();
}

TopicPubSlot *TopicBus::RegisterPub(TopicId id, std::size_t data_size) noexcept {
    if (!IsValidArgs(id, data_size)) {
        return nullptr;
    }

    JF_TOPIC_BUS_LOCK();
    TopicPubSlot &topic = g_topics[id];
    if (topic.has_pub || (topic.initialized && topic.data_size != data_size)) {
        JF_TOPIC_BUS_UNLOCK();
        return nullptr;
    }

    topic.initialized = true;
    topic.has_pub = true;
    topic.data_size = static_cast<uint16_t>(data_size);
    JF_TOPIC_BUS_UNLOCK();
    return &topic;
}

TopicSubSlot *TopicBus::RegisterSub(TopicId id, std::size_t data_size) noexcept {
    if (!IsValidArgs(id, data_size)) {
        return nullptr;
    }

    JF_TOPIC_BUS_LOCK();
    TopicPubSlot &topic = g_topics[id];
    if ((topic.initialized && topic.data_size != data_size) ||
        g_sub_count >= JF_TOPIC_BUS_MAX_SUBSCRIBERS) {
        JF_TOPIC_BUS_UNLOCK();
        return nullptr;
    }

    if (!topic.initialized) {
        topic.initialized = true;
        topic.data_size = static_cast<uint16_t>(data_size);
    }

    TopicSubSlot *sub = &g_subs[g_sub_count++];
    sub->topic = &topic;
    sub->last_sequence = __atomic_load_n(&topic.sequence, __ATOMIC_ACQUIRE);
    JF_TOPIC_BUS_UNLOCK();
    return sub;
}

bool TopicBus::Publish(TopicPubSlot *pub, const void *data) noexcept {
    if (pub == nullptr || data == nullptr || !pub->has_pub) {
        return false;
    }
    const uint32_t next_seq = __atomic_load_n(&pub->sequence, __ATOMIC_RELAXED) + 1u;
    std::memcpy(pub->payload[next_seq & 1u], data, pub->data_size);
    __atomic_store_n(&pub->sequence, next_seq, __ATOMIC_RELEASE);
    return true;
}

bool TopicBus::ReadLatest(TopicSubSlot *sub, void *data) noexcept {
    if (sub == nullptr || sub->topic == nullptr || data == nullptr) {
        return false;
    }
    const uint32_t current_seq = __atomic_load_n(&sub->topic->sequence, __ATOMIC_ACQUIRE);
    if (current_seq == 0u || current_seq == sub->last_sequence) {
        return false;
    }
    uint32_t read_seq = 0u;
    if (!ReadConsistent(*sub->topic, data, &read_seq)) {
        return false;
    }
    sub->last_sequence = read_seq;
    return true;
}

bool TopicBus::PeekLatest(const TopicSubSlot *sub, void *data) noexcept {
    if (sub == nullptr || sub->topic == nullptr || data == nullptr) {
        return false;
    }
    return ReadConsistent(*sub->topic, data, nullptr);
}

} // namespace jf
