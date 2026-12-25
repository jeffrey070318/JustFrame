/**
 * @file daemon.hpp
 * @brief 毫秒级设备心跳监控、子系统分组在线判定与掉线回调模块。
 *
 * 时钟源通过 Daemon::Init 注入，不绑定具体芯片 HAL 或固定任务周期，便于主机单元测试。
 * Feed 可在中断与任务上下文安全调用；Poll 应在低频监控任务中周期调用。
 */

#pragma once

#include <cstdint>

namespace jf {

#ifndef JF_DAEMON_MAX_DEVS
#define JF_DAEMON_MAX_DEVS 64u
#endif

using DaemonGroup = uint8_t;
inline constexpr DaemonGroup kDaemonGroupNone = 0u;

using DaemonClockMsFn = uint32_t (*)();
using DaemonOfflineCb = void (*)(void *ctx);

struct DaemonDev;

/* 设备监控配置：init_grace_ms 为 0 时上电默认离线，收到真实喂狗后转在线，防止开机误报。 */
struct DaemonConfig {
    uint32_t timeout_ms{100u};
    uint32_t init_grace_ms{0u};
    DaemonGroup group{kDaemonGroupNone};
    bool repeat_offline_cb{false};
    DaemonOfflineCb offline_cb{nullptr};
    void *ctx{nullptr};
};

class Daemon {
public:
    /* 初始化监控池并绑定单调毫秒时钟源；clock_ms_fn 为 nullptr 时退化为每次 Poll 递增 1 ms。 */
    static void Init(DaemonClockMsFn clock_ms_fn) noexcept;

    /* 注册监控实例；静态池满时返回 nullptr。 */
    static DaemonDev *RegisterRaw(const DaemonConfig &cfg) noexcept;

    /* 喂狗并更新在线状态；中断安全、非阻塞。 */
    static void Feed(DaemonDev *dev) noexcept;

    /* 周期巡检全部设备超时状态并派发掉线回调；回调在无锁状态下执行，禁止长时间阻塞。 */
    static void Poll() noexcept;

    /* 查询单个设备当前是否在线。 */
    static bool IsOnline(const DaemonDev *dev) noexcept;

    /* 查询指定分组在线状态：全在线（空组返回 false）、任一在线及在线/总设备数统计。 */
    static bool IsGroupOnline(DaemonGroup group) noexcept;
    static bool IsAnyOnline(DaemonGroup group) noexcept;
    static uint8_t GroupOnlineCount(DaemonGroup group) noexcept;
    static uint8_t GroupTotalCount(DaemonGroup group) noexcept;

    Daemon() noexcept = default;
    explicit Daemon(const DaemonConfig &cfg) noexcept : dev_(RegisterRaw(cfg)) {}

    bool Register(const DaemonConfig &cfg) noexcept {
        dev_ = RegisterRaw(cfg);
        return dev_ != nullptr;
    }

    void Feed() noexcept { Feed(dev_); }
    bool IsOnline() const noexcept { return IsOnline(dev_); }
    bool Valid() const noexcept { return dev_ != nullptr; }
    DaemonDev *Raw() const noexcept { return dev_; }

private:
    DaemonDev *dev_{nullptr};
};

} // namespace jf
