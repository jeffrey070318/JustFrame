/**
 * @file soft_timer.hpp
 * @brief 基于注入毫秒时钟的单次/周期软件定时器管理器（零堆分配）。
 */

#pragma once

#include <cstdint>

namespace jf {

#ifndef JF_SOFT_TIMER_MAX_COUNT
#define JF_SOFT_TIMER_MAX_COUNT 16u
#endif

using SoftTimerClockMsFn = uint32_t (*)();
using SoftTimerCb = void (*)(void *ctx);

class SoftTimerMgr {
public:
    SoftTimerMgr() noexcept = default;

    bool Init(SoftTimerClockMsFn clock_ms_fn) noexcept;

    /* 注册定时器（默认停止态），返回槽位句柄 [0..MAX-1]，失败返回 -1。 */
    int8_t Create(uint32_t period_ms, bool periodic, SoftTimerCb cb, void *ctx = nullptr) noexcept;

    bool Start(int8_t handle) noexcept;
    bool Stop(int8_t handle) noexcept;
    bool Restart(int8_t handle, uint32_t new_period_ms) noexcept;

    /* 轮询触发全部到期定时器，返回本次触发数量。 */
    uint8_t Poll() noexcept;

    bool Initialized() const noexcept { return initialized_; }

private:
    struct Slot {
        SoftTimerCb cb{nullptr};
        void *ctx{nullptr};
        uint32_t period_ms{0u};
        uint32_t expire_ms{0u};
        bool periodic{false};
        bool active{false};
        bool used{false};
    };

    SoftTimerClockMsFn clock_ms_fn_{nullptr};
    Slot slots_[JF_SOFT_TIMER_MAX_COUNT]{};
    bool initialized_{false};
};

} // namespace jf
