/**
 * @file daemon.cpp
 * @brief 基于注入毫秒时钟的设备心跳监控与分组健康查询实现。
 */

#include "daemon.hpp"
#include <cstddef>
#include <cstring>

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define JF_DAEMON_LOCK()   taskENTER_CRITICAL()
#define JF_DAEMON_UNLOCK() taskEXIT_CRITICAL()
#else
#define JF_DAEMON_LOCK()   ((void)0)
#define JF_DAEMON_UNLOCK() ((void)0)
#endif

namespace jf {

struct DaemonDev {
    uint32_t timeout_ms;
    uint32_t grace_deadline_ms;
    volatile uint32_t last_feed_ms;
    volatile uint32_t feed_seq;
    volatile uint8_t ever_fed;
    volatile uint8_t online;
    DaemonGroup group;
    bool repeat_offline_cb;
    DaemonOfflineCb offline_cb;
    void *ctx;
};

namespace {

constexpr uint32_t kDefaultTimeoutMs = 100u;

DaemonDev g_pool[JF_DAEMON_MAX_DEVS];
uint8_t g_count = 0u;
DaemonClockMsFn g_clock_fn = nullptr;
uint32_t g_fallback_ms = 0u;

uint32_t NowMs() noexcept {
    if (g_clock_fn != nullptr) {
        return g_clock_fn();
    }
    return g_fallback_ms;
}

bool EvalOnlineAt(const DaemonDev &dev, uint32_t now_ms) noexcept {
    const uint8_t fed = __atomic_load_n(&dev.ever_fed, __ATOMIC_ACQUIRE);
    if (fed != 0u) {
        const uint32_t last_ms = __atomic_load_n(&dev.last_feed_ms, __ATOMIC_ACQUIRE);
        /* 有符号差值避免 feed 发生在 poll 采样 now_ms 之后导致无符号下溢误判超时。 */
        return static_cast<int32_t>(now_ms - last_ms) < static_cast<int32_t>(dev.timeout_ms);
    }
    if (dev.grace_deadline_ms == 0u) {
        return false;
    }
    return static_cast<int32_t>(now_ms - dev.grace_deadline_ms) < 0;
}

} // namespace

void Daemon::Init(DaemonClockMsFn clock_ms_fn) noexcept {
    JF_DAEMON_LOCK();
    std::memset(g_pool, 0, sizeof(g_pool));
    g_count = 0u;
    g_clock_fn = clock_ms_fn;
    g_fallback_ms = 0u;
    JF_DAEMON_UNLOCK();
}

DaemonDev *Daemon::RegisterRaw(const DaemonConfig &cfg) noexcept {
    JF_DAEMON_LOCK();
    if (g_count >= JF_DAEMON_MAX_DEVS) {
        JF_DAEMON_UNLOCK();
        return nullptr;
    }

    const uint32_t now_ms = NowMs();
    DaemonDev *dev = &g_pool[g_count++];
    std::memset(dev, 0, sizeof(*dev));

    dev->timeout_ms = (cfg.timeout_ms == 0u) ? kDefaultTimeoutMs : cfg.timeout_ms;
    dev->group = cfg.group;
    dev->repeat_offline_cb = cfg.repeat_offline_cb;
    dev->offline_cb = cfg.offline_cb;
    dev->ctx = cfg.ctx;

    if (cfg.init_grace_ms > 0u) {
        dev->grace_deadline_ms = now_ms + cfg.init_grace_ms;
        dev->online = 1u;
    } else {
        dev->grace_deadline_ms = 0u;
        dev->online = 0u;
    }

    JF_DAEMON_UNLOCK();
    return dev;
}

void Daemon::Feed(DaemonDev *dev) noexcept {
    if (dev == nullptr) {
        return;
    }
    const uint32_t now_ms = NowMs();
    __atomic_store_n(&dev->last_feed_ms, now_ms, __ATOMIC_RELEASE);
    __atomic_store_n(&dev->ever_fed, static_cast<uint8_t>(1u), __ATOMIC_RELEASE);
    const uint32_t next_seq = __atomic_load_n(&dev->feed_seq, __ATOMIC_RELAXED) + 1u;
    __atomic_store_n(&dev->feed_seq, next_seq, __ATOMIC_RELEASE);
    __atomic_store_n(&dev->online, static_cast<uint8_t>(1u), __ATOMIC_RELEASE);
}

void Daemon::Poll() noexcept {
    if (g_clock_fn == nullptr) {
        g_fallback_ms++;
    }
    const uint32_t now_ms = NowMs();
    const uint8_t count = g_count;

    for (uint8_t i = 0u; i < count; ++i) {
        DaemonDev &dev = g_pool[i];
        const uint32_t seq_before = __atomic_load_n(&dev.feed_seq, __ATOMIC_ACQUIRE);
        const bool was_online = (__atomic_load_n(&dev.online, __ATOMIC_ACQUIRE) != 0u);
        const bool now_online = EvalOnlineAt(dev, now_ms);

        if (now_online) {
            __atomic_store_n(&dev.online, static_cast<uint8_t>(1u), __ATOMIC_RELEASE);
            continue;
        }

        /* 若判定期间发生 ISR 喂狗（feed_seq 变化），放弃离线覆写，避免瞬时误报掉线。 */
        if (__atomic_load_n(&dev.feed_seq, __ATOMIC_ACQUIRE) != seq_before) {
            continue;
        }

        __atomic_store_n(&dev.online, static_cast<uint8_t>(0u), __ATOMIC_RELEASE);
        if (dev.offline_cb != nullptr && (was_online || dev.repeat_offline_cb)) {
            dev.offline_cb(dev.ctx);
        }
    }
}

bool Daemon::IsOnline(const DaemonDev *dev) noexcept {
    if (dev == nullptr) {
        return false;
    }
    return __atomic_load_n(&dev->online, __ATOMIC_ACQUIRE) != 0u;
}

bool Daemon::IsGroupOnline(DaemonGroup group) noexcept {
    uint8_t total = 0u;
    const uint8_t count = g_count;
    for (uint8_t i = 0u; i < count; ++i) {
        if (g_pool[i].group != group) {
            continue;
        }
        total++;
        if (__atomic_load_n(&g_pool[i].online, __ATOMIC_ACQUIRE) == 0u) {
            return false;
        }
    }
    return total > 0u;
}

bool Daemon::IsAnyOnline(DaemonGroup group) noexcept {
    const uint8_t count = g_count;
    for (uint8_t i = 0u; i < count; ++i) {
        if (g_pool[i].group == group &&
            __atomic_load_n(&g_pool[i].online, __ATOMIC_ACQUIRE) != 0u) {
            return true;
        }
    }
    return false;
}

uint8_t Daemon::GroupOnlineCount(DaemonGroup group) noexcept {
    uint8_t online = 0u;
    const uint8_t count = g_count;
    for (uint8_t i = 0u; i < count; ++i) {
        if (g_pool[i].group == group &&
            __atomic_load_n(&g_pool[i].online, __ATOMIC_ACQUIRE) != 0u) {
            online++;
        }
    }
    return online;
}

uint8_t Daemon::GroupTotalCount(DaemonGroup group) noexcept {
    uint8_t total = 0u;
    const uint8_t count = g_count;
    for (uint8_t i = 0u; i < count; ++i) {
        if (g_pool[i].group == group) {
            total++;
        }
    }
    return total;
}

} // namespace jf
