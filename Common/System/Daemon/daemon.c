/**
 * @file daemon.c
 * @brief 基于注入毫秒时钟的设备心跳监控与分组健康查询实现。
 */

#include "daemon.h"
#include <stddef.h>
#include <string.h>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define DAEMON_LOCK()   taskENTER_CRITICAL()
#define DAEMON_UNLOCK() taskEXIT_CRITICAL()
#else
#define DAEMON_LOCK()   ((void)0)
#define DAEMON_UNLOCK() ((void)0)
#endif

#define DAEMON_DEFAULT_TIMEOUT_MS 100u

struct daemon_dev
{
    uint32_t timeout_ms;
    uint32_t grace_deadline_ms;
    volatile uint32_t last_feed_ms;
    volatile uint32_t feed_seq;
    volatile uint8_t ever_fed;
    volatile uint8_t online;
    daemon_group_t group;
    bool repeat_offline_cb;
    daemon_offline_cb_t offline_cb;
    void *ctx;
};

static struct daemon_dev s_pool[DAEMON_MAX_DEVS];
static uint8_t s_count;
static daemon_clock_ms_fn_t s_clock_fn;
static uint32_t s_fallback_ms;

static uint32_t daemon_now_ms(void)
{
    if (s_clock_fn != NULL)
        return s_clock_fn();
    return s_fallback_ms;
}

static bool daemon_eval_online_at(const struct daemon_dev *dev, uint32_t now_ms)
{
    const uint8_t fed = __atomic_load_n(&dev->ever_fed, __ATOMIC_ACQUIRE);
    if (fed != 0u)
    {
        const uint32_t last_ms = __atomic_load_n(&dev->last_feed_ms, __ATOMIC_ACQUIRE);
        /* 有符号差值避免 feed 发生在 poll 采样 now_ms 之后导致无符号下溢误判超时。 */
        return (int32_t)(now_ms - last_ms) < (int32_t)dev->timeout_ms;
    }

    if (dev->grace_deadline_ms == 0u)
        return false;

    return (int32_t)(now_ms - dev->grace_deadline_ms) < 0;
}

void daemon_init(daemon_clock_ms_fn_t clock_ms_fn)
{
    DAEMON_LOCK();
    memset(s_pool, 0, sizeof(s_pool));
    s_count = 0u;
    s_clock_fn = clock_ms_fn;
    s_fallback_ms = 0u;
    DAEMON_UNLOCK();
}

daemon_dev_t *daemon_register(const daemon_cfg_t *cfg)
{
    if (cfg == NULL)
        return NULL;

    DAEMON_LOCK();
    if (s_count >= DAEMON_MAX_DEVS)
    {
        DAEMON_UNLOCK();
        return NULL;
    }

    const uint32_t now_ms = daemon_now_ms();
    struct daemon_dev *dev = &s_pool[s_count++];
    memset(dev, 0, sizeof(*dev));

    dev->timeout_ms = (cfg->timeout_ms == 0u) ? DAEMON_DEFAULT_TIMEOUT_MS : cfg->timeout_ms;
    dev->group = cfg->group;
    dev->repeat_offline_cb = cfg->repeat_offline_cb;
    dev->offline_cb = cfg->offline_cb;
    dev->ctx = cfg->ctx;

    if (cfg->init_grace_ms > 0u)
    {
        dev->grace_deadline_ms = now_ms + cfg->init_grace_ms;
        dev->online = 1u;
    }
    else
    {
        dev->grace_deadline_ms = 0u;
        dev->online = 0u;
    }

    DAEMON_UNLOCK();
    return dev;
}

void daemon_feed(daemon_dev_t *dev)
{
    if (dev == NULL)
        return;

    const uint32_t now_ms = daemon_now_ms();
    __atomic_store_n(&dev->last_feed_ms, now_ms, __ATOMIC_RELEASE);
    __atomic_store_n(&dev->ever_fed, 1u, __ATOMIC_RELEASE);
    __atomic_add_fetch(&dev->feed_seq, 1u, __ATOMIC_ACQ_REL);
    __atomic_store_n(&dev->online, 1u, __ATOMIC_RELEASE);
}

void daemon_poll(void)
{
    if (s_clock_fn == NULL)
        s_fallback_ms++;

    const uint32_t now_ms = daemon_now_ms();
    const uint8_t count = s_count;

    for (uint8_t i = 0u; i < count; ++i)
    {
        struct daemon_dev *dev = &s_pool[i];
        const uint32_t seq_before = __atomic_load_n(&dev->feed_seq, __ATOMIC_ACQUIRE);
        const bool was_online = (__atomic_load_n(&dev->online, __ATOMIC_ACQUIRE) != 0u);
        const bool now_online = daemon_eval_online_at(dev, now_ms);

        if (now_online)
        {
            __atomic_store_n(&dev->online, 1u, __ATOMIC_RELEASE);
            continue;
        }

        /* 若判定期间发生 ISR 喂狗（feed_seq 变化），放弃离线覆写，避免瞬时误报掉线。 */
        if (__atomic_load_n(&dev->feed_seq, __ATOMIC_ACQUIRE) != seq_before)
            continue;

        __atomic_store_n(&dev->online, 0u, __ATOMIC_RELEASE);
        if (dev->offline_cb != NULL && (was_online || dev->repeat_offline_cb))
            dev->offline_cb(dev->ctx);
    }
}

bool daemon_is_online(const daemon_dev_t *dev)
{
    if (dev == NULL)
        return false;
    return __atomic_load_n(&dev->online, __ATOMIC_ACQUIRE) != 0u;
}

bool daemon_is_group_online(daemon_group_t group)
{
    uint8_t total = 0u;
    const uint8_t count = s_count;

    for (uint8_t i = 0u; i < count; ++i)
    {
        if (s_pool[i].group != group)
            continue;
        total++;
        if (__atomic_load_n(&s_pool[i].online, __ATOMIC_ACQUIRE) == 0u)
            return false;
    }
    return total > 0u;
}

bool daemon_is_any_online(daemon_group_t group)
{
    const uint8_t count = s_count;

    for (uint8_t i = 0u; i < count; ++i)
    {
        if (s_pool[i].group == group &&
            __atomic_load_n(&s_pool[i].online, __ATOMIC_ACQUIRE) != 0u)
            return true;
    }
    return false;
}

uint8_t daemon_group_online_count(daemon_group_t group)
{
    uint8_t online = 0u;
    const uint8_t count = s_count;

    for (uint8_t i = 0u; i < count; ++i)
    {
        if (s_pool[i].group == group &&
            __atomic_load_n(&s_pool[i].online, __ATOMIC_ACQUIRE) != 0u)
            online++;
    }
    return online;
}

uint8_t daemon_group_total_count(daemon_group_t group)
{
    uint8_t total = 0u;
    const uint8_t count = s_count;

    for (uint8_t i = 0u; i < count; ++i)
    {
        if (s_pool[i].group == group)
            total++;
    }
    return total;
}
