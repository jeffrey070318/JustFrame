/**
 * @file soft_timer.cpp
 * @brief 基于注入毫秒时钟的单次/周期软件定时器实现。
 */

#include "soft_timer.hpp"

namespace jf {

bool SoftTimerMgr::Init(SoftTimerClockMsFn clock_ms_fn) noexcept {
    if (clock_ms_fn == nullptr) {
        return false;
    }
    for (auto &s : slots_) {
        s = Slot{};
    }
    clock_ms_fn_ = clock_ms_fn;
    initialized_ = true;
    return true;
}

int8_t SoftTimerMgr::Create(uint32_t period_ms, bool periodic, SoftTimerCb cb, void *ctx) noexcept {
    if (!initialized_ || cb == nullptr || period_ms == 0u) {
        return -1;
    }
    for (uint8_t i = 0u; i < JF_SOFT_TIMER_MAX_COUNT; ++i) {
        if (!slots_[i].used) {
            Slot &s = slots_[i];
            s = Slot{};
            s.cb = cb;
            s.ctx = ctx;
            s.period_ms = period_ms;
            s.periodic = periodic;
            s.used = true;
            return static_cast<int8_t>(i);
        }
    }
    return -1;
}

bool SoftTimerMgr::Start(int8_t handle) noexcept {
    if (!initialized_ || handle < 0 || static_cast<uint8_t>(handle) >= JF_SOFT_TIMER_MAX_COUNT) {
        return false;
    }
    Slot &s = slots_[static_cast<uint8_t>(handle)];
    if (!s.used) {
        return false;
    }
    s.expire_ms = clock_ms_fn_() + s.period_ms;
    s.active = true;
    return true;
}

bool SoftTimerMgr::Stop(int8_t handle) noexcept {
    if (!initialized_ || handle < 0 || static_cast<uint8_t>(handle) >= JF_SOFT_TIMER_MAX_COUNT) {
        return false;
    }
    Slot &s = slots_[static_cast<uint8_t>(handle)];
    if (!s.used) {
        return false;
    }
    s.active = false;
    return true;
}

bool SoftTimerMgr::Restart(int8_t handle, uint32_t new_period_ms) noexcept {
    if (!initialized_ || handle < 0 || static_cast<uint8_t>(handle) >= JF_SOFT_TIMER_MAX_COUNT ||
        new_period_ms == 0u) {
        return false;
    }
    Slot &s = slots_[static_cast<uint8_t>(handle)];
    if (!s.used) {
        return false;
    }
    s.period_ms = new_period_ms;
    s.expire_ms = clock_ms_fn_() + new_period_ms;
    s.active = true;
    return true;
}

uint8_t SoftTimerMgr::Poll() noexcept {
    if (!initialized_) {
        return 0u;
    }
    const uint32_t now_ms = clock_ms_fn_();
    uint8_t fired = 0u;

    for (uint8_t i = 0u; i < JF_SOFT_TIMER_MAX_COUNT; ++i) {
        Slot &s = slots_[i];
        if (!s.used || !s.active) {
            continue;
        }
        if (static_cast<int32_t>(now_ms - s.expire_ms) < 0) {
            continue;
        }
        if (s.periodic) {
            s.expire_ms = now_ms + s.period_ms;
        } else {
            s.active = false;
        }
        s.cb(s.ctx);
        fired += 1u;
    }
    return fired;
}

} // namespace jf
