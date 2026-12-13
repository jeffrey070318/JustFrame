/**
 * @file test_daemon.c
 * @brief 测试 Daemon 默认离线、宽限期、超时边沿回调、时钟回绕与子系统分组判活。
 */

#include <assert.h>
#include <stdint.h>
#include "daemon.h"

enum
{
    GROUP_CHASSIS = 1u,
    GROUP_GIMBAL = 2u,
    GROUP_EMPTY = 3u
};

static uint32_t s_fake_ms;

static uint32_t fake_clock_ms(void)
{
    return s_fake_ms;
}

static void count_cb(void *ctx)
{
    uint32_t *counter = (uint32_t *)ctx;
    (*counter)++;
}

static void test_default_offline_and_edge_callback(void)
{
    s_fake_ms = 1000u;
    daemon_init(fake_clock_ms);

    uint32_t offline_hits = 0u;
    const daemon_cfg_t cfg = {
        .timeout_ms = 50u,
        .init_grace_ms = 0u,
        .group = GROUP_CHASSIS,
        .repeat_offline_cb = false,
        .offline_cb = count_cb,
        .ctx = &offline_hits,
    };

    daemon_dev_t *dev = daemon_register(&cfg);
    assert(dev != NULL);
    /* 上电默认离线，且未在线前不触发边沿掉线回调。 */
    assert(!daemon_is_online(dev));
    daemon_poll();
    assert(!daemon_is_online(dev));
    assert(offline_hits == 0u);

    /* 喂狗后立即转在线；未超时保持在线。 */
    daemon_feed(dev);
    assert(daemon_is_online(dev));
    s_fake_ms += 49u;
    daemon_poll();
    assert(daemon_is_online(dev));
    assert(offline_hits == 0u);

    /* 到达超时后转离线并仅触发一次边沿回调。 */
    s_fake_ms += 1u;
    daemon_poll();
    assert(!daemon_is_online(dev));
    assert(offline_hits == 1u);

    s_fake_ms += 100u;
    daemon_poll();
    assert(!daemon_is_online(dev));
    assert(offline_hits == 1u);
}

static void test_grace_period_repeat_and_wraparound(void)
{
    /* 将时钟设在 uint32_t 回绕点附近，检验跨 0xFFFFFFFF 回绕不误判。 */
    s_fake_ms = 0xFFFFFFE0u;
    daemon_init(fake_clock_ms);

    uint32_t hits = 0u;
    const daemon_cfg_t cfg = {
        .timeout_ms = 30u,
        .init_grace_ms = 64u,
        .group = GROUP_GIMBAL,
        .repeat_offline_cb = true,
        .offline_cb = count_cb,
        .ctx = &hits,
    };

    daemon_dev_t *dev = daemon_register(&cfg);
    assert(dev != NULL);
    assert(daemon_is_online(dev));

    s_fake_ms += 63u;
    daemon_poll();
    assert(daemon_is_online(dev));
    assert(hits == 0u);

    /* 宽限期到期未喂狗：repeat_offline_cb=true 每次 poll 持续触发回调。 */
    s_fake_ms += 1u;
    daemon_poll();
    assert(!daemon_is_online(dev));
    assert(hits == 1u);

    s_fake_ms += 10u;
    daemon_poll();
    assert(hits == 2u);

    /* 重新喂狗恢复在线，再跨超时验证恢复正常。 */
    daemon_feed(dev);
    assert(daemon_is_online(dev));
    s_fake_ms += 29u;
    daemon_poll();
    assert(daemon_is_online(dev));
    s_fake_ms += 1u;
    daemon_poll();
    assert(!daemon_is_online(dev));
    assert(hits == 3u);
}

static void test_group_queries(void)
{
    s_fake_ms = 0u;
    daemon_init(fake_clock_ms);

    const daemon_cfg_t cfg = {
        .timeout_ms = 20u,
        .init_grace_ms = 0u,
        .group = GROUP_CHASSIS,
        .repeat_offline_cb = false,
        .offline_cb = NULL,
        .ctx = NULL,
    };

    daemon_dev_t *m0 = daemon_register(&cfg);
    daemon_dev_t *m1 = daemon_register(&cfg);
    assert(m0 != NULL && m1 != NULL);

    assert(daemon_group_total_count(GROUP_CHASSIS) == 2u);
    assert(daemon_group_online_count(GROUP_CHASSIS) == 0u);
    assert(!daemon_is_group_online(GROUP_CHASSIS));
    assert(!daemon_is_any_online(GROUP_CHASSIS));
    assert(!daemon_is_group_online(GROUP_EMPTY));

    daemon_feed(m0);
    assert(daemon_group_online_count(GROUP_CHASSIS) == 1u);
    assert(!daemon_is_group_online(GROUP_CHASSIS));
    assert(daemon_is_any_online(GROUP_CHASSIS));

    daemon_feed(m1);
    assert(daemon_group_online_count(GROUP_CHASSIS) == 2u);
    assert(daemon_is_group_online(GROUP_CHASSIS));

    s_fake_ms += 15u;
    daemon_feed(m0);
    s_fake_ms += 10u;
    daemon_poll();
    assert(daemon_is_online(m0));
    assert(!daemon_is_online(m1));
    assert(!daemon_is_group_online(GROUP_CHASSIS));
    assert(daemon_is_any_online(GROUP_CHASSIS));
}

int main(void)
{
    test_default_offline_and_edge_callback();
    test_grace_period_repeat_and_wraparound();
    test_group_queries();
    return 0;
}
