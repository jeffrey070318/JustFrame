/**
 * @file topic_bus.c
 * @brief 无锁双缓冲状态邮箱实现；注册阶段使用短临界区，高频读写快路径零关中断。
 */

#include "topic_bus.h"
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define TOPIC_BUS_LOCK()   taskENTER_CRITICAL()
#define TOPIC_BUS_UNLOCK() taskEXIT_CRITICAL()
#else
#define TOPIC_BUS_LOCK()   ((void)0)
#define TOPIC_BUS_UNLOCK() ((void)0)
#endif

#define TOPIC_BUS_READ_MAX_RETRIES 3u

/* 写端先填充非活动槽 payload[(seq + 1) & 1]，release 屏障后原子递增 sequence；
 * 读端对比读前/读后序号差小于 2，确保正在读取的槽位未被写端覆写。 */
struct topic_pub
{
    bool initialized;
    bool has_pub;
    uint16_t data_size;
    volatile uint32_t sequence;
    uint8_t payload[2][TOPIC_BUS_MAX_PAYLOAD_SIZE];
};

struct topic_sub
{
    struct topic_pub *topic;
    uint32_t last_sequence;
};

static struct topic_pub s_topics[TOPIC_BUS_MAX_TOPICS];
static struct topic_sub s_subs[TOPIC_BUS_MAX_SUBSCRIBERS];
static size_t s_sub_count;

static bool topic_is_valid_args(topic_id_t id, size_t data_size)
{
    return (size_t)id < TOPIC_BUS_MAX_TOPICS &&
           data_size > 0u &&
           data_size <= TOPIC_BUS_MAX_PAYLOAD_SIZE;
}

static bool topic_read_consistent(const struct topic_pub *topic, void *data, uint32_t *seq_out)
{
    for (uint32_t attempt = 0u; attempt < TOPIC_BUS_READ_MAX_RETRIES; ++attempt)
    {
        const uint32_t seq_before = __atomic_load_n(&topic->sequence, __ATOMIC_ACQUIRE);
        if (seq_before == 0u)
            return false;

        memcpy(data, topic->payload[seq_before & 1u], topic->data_size);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        const uint32_t seq_after = __atomic_load_n(&topic->sequence, __ATOMIC_ACQUIRE);

        if ((uint32_t)(seq_after - seq_before) < 2u)
        {
            if (seq_out != NULL)
                *seq_out = seq_before;
            return true;
        }
    }
    return false;
}

void topic_bus_init(void)
{
    TOPIC_BUS_LOCK();
    memset(s_topics, 0, sizeof(s_topics));
    memset(s_subs, 0, sizeof(s_subs));
    s_sub_count = 0u;
    TOPIC_BUS_UNLOCK();
}

topic_pub_t *topic_bus_register_pub(topic_id_t id, size_t data_size)
{
    if (!topic_is_valid_args(id, data_size))
        return NULL;

    TOPIC_BUS_LOCK();
    struct topic_pub *topic = &s_topics[id];
    if (topic->has_pub || (topic->initialized && topic->data_size != data_size))
    {
        TOPIC_BUS_UNLOCK();
        return NULL;
    }

    topic->initialized = true;
    topic->has_pub = true;
    topic->data_size = (uint16_t)data_size;
    TOPIC_BUS_UNLOCK();
    return topic;
}

topic_sub_t *topic_bus_register_sub(topic_id_t id, size_t data_size)
{
    if (!topic_is_valid_args(id, data_size))
        return NULL;

    TOPIC_BUS_LOCK();
    struct topic_pub *topic = &s_topics[id];
    if ((topic->initialized && topic->data_size != data_size) ||
        s_sub_count >= TOPIC_BUS_MAX_SUBSCRIBERS)
    {
        TOPIC_BUS_UNLOCK();
        return NULL;
    }

    if (!topic->initialized)
    {
        topic->initialized = true;
        topic->data_size = (uint16_t)data_size;
    }

    struct topic_sub *sub = &s_subs[s_sub_count++];
    sub->topic = topic;
    sub->last_sequence = __atomic_load_n(&topic->sequence, __ATOMIC_ACQUIRE);
    TOPIC_BUS_UNLOCK();
    return sub;
}

bool topic_bus_publish(topic_pub_t *pub, const void *data)
{
    if (pub == NULL || data == NULL || !pub->has_pub)
        return false;

    const uint32_t next_seq = __atomic_load_n(&pub->sequence, __ATOMIC_RELAXED) + 1u;
    memcpy(pub->payload[next_seq & 1u], data, pub->data_size);
    __atomic_store_n(&pub->sequence, next_seq, __ATOMIC_RELEASE);
    return true;
}

bool topic_bus_read_latest(topic_sub_t *sub, void *data)
{
    if (sub == NULL || sub->topic == NULL || data == NULL)
        return false;

    const uint32_t current_seq = __atomic_load_n(&sub->topic->sequence, __ATOMIC_ACQUIRE);
    if (current_seq == 0u || current_seq == sub->last_sequence)
        return false;

    uint32_t read_seq = 0u;
    if (!topic_read_consistent(sub->topic, data, &read_seq))
        return false;

    sub->last_sequence = read_seq;
    return true;
}

bool topic_bus_peek_latest(const topic_sub_t *sub, void *data)
{
    if (sub == NULL || sub->topic == NULL || data == NULL)
        return false;

    return topic_read_consistent(sub->topic, data, NULL);
}
