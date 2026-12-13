/**
 * @file test_topic_bus.c
 * @brief 测试 TopicBus 单写多读、注册校验、序号推进与 peek 语义。
 */

#include <assert.h>
#include <stdint.h>
#include "topic_bus.h"

typedef struct
{
    uint32_t seq;
    float vx;
    float vy;
} sample_msg_t;

static void test_pub_sub_basic_and_multi_reader(void)
{
    topic_bus_init();

    /* 允许订阅者先于发布者注册。 */
    topic_sub_t *sub_a = topic_bus_register_sub(0u, sizeof(sample_msg_t));
    topic_pub_t *pub = topic_bus_register_pub(0u, sizeof(sample_msg_t));
    topic_sub_t *sub_b = topic_bus_register_sub(0u, sizeof(sample_msg_t));
    assert(sub_a != NULL && pub != NULL && sub_b != NULL);

    sample_msg_t out = {0};
    assert(!topic_bus_read_latest(sub_a, &out));
    assert(!topic_bus_peek_latest(sub_a, &out));

    const sample_msg_t msg1 = {.seq = 1u, .vx = 1.5f, .vy = -0.5f};
    assert(topic_bus_publish(pub, &msg1));

    assert(topic_bus_read_latest(sub_a, &out));
    assert(out.seq == 1u && out.vx == 1.5f && out.vy == -0.5f);
    assert(!topic_bus_read_latest(sub_a, &out));

    /* peek 不依赖未读标志，反复读取应返回最新值。 */
    out.seq = 0u;
    assert(topic_bus_peek_latest(sub_a, &out));
    assert(out.seq == 1u);

    /* 连续覆盖后，未读订阅者仅看到最新快照（状态邮箱语义）。 */
    const sample_msg_t msg2 = {.seq = 2u, .vx = 2.0f, .vy = 3.0f};
    const sample_msg_t msg3 = {.seq = 3u, .vx = 4.0f, .vy = 5.0f};
    assert(topic_bus_publish(pub, &msg2));
    assert(topic_bus_publish(pub, &msg3));

    assert(topic_bus_read_latest(sub_b, &out));
    assert(out.seq == 3u && out.vx == 4.0f && out.vy == 5.0f);
    assert(!topic_bus_read_latest(sub_b, &out));
}

static void test_registration_guards(void)
{
    topic_bus_init();

    topic_pub_t *pub = topic_bus_register_pub(1u, sizeof(sample_msg_t));
    assert(pub != NULL);

    /* 同一主题禁止重复注册第二个发布者，且尺寸不一致的订阅必须拒绝。 */
    assert(topic_bus_register_pub(1u, sizeof(sample_msg_t)) == NULL);
    assert(topic_bus_register_sub(1u, sizeof(sample_msg_t) + 4u) == NULL);

    /* 越界 ID 与非法尺寸必须拒绝。 */
    assert(topic_bus_register_pub(TOPIC_BUS_MAX_TOPICS, 4u) == NULL);
    assert(topic_bus_register_pub(2u, 0u) == NULL);
    assert(topic_bus_register_pub(2u, TOPIC_BUS_MAX_PAYLOAD_SIZE + 1u) == NULL);
}

int main(void)
{
    test_pub_sub_basic_and_multi_reader();
    test_registration_guards();
    return 0;
}
