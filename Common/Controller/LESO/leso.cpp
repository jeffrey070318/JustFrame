/**
 * @file leso.cpp
 * @brief 全状态线性扩张状态观测器实现（含 dt 抖动容差与全步数值提交检查）。
 */

#include "leso.hpp"
#include <cmath>
#include <cstring>

namespace jf {

bool LesoCore::ConfigValid(const LesoConfig &cfg) noexcept {
    if (cfg.nx == 0u || cfg.nx > kLesoMaxStates || cfg.nu == 0u || cfg.nu > kLesoMaxInputs ||
        !std::isfinite(cfg.sample_time_s) || cfg.sample_time_s <= 0.0f) {
        return false;
    }

    for (uint8_t i = 0u; i < cfg.nx; ++i) {
        if (!std::isfinite(cfg.offset[i])) {
            return false;
        }
        for (uint8_t j = 0u; j < cfg.nx; ++j) {
            if (!std::isfinite(cfg.a[i][j]) || !std::isfinite(cfg.lx[i][j])) {
                return false;
            }
        }
        for (uint8_t j = 0u; j < cfg.nu; ++j) {
            if (!std::isfinite(cfg.b[i][j])) {
                return false;
            }
        }
    }

    for (uint8_t i = 0u; i < cfg.nu; ++i) {
        if (!std::isfinite(cfg.disturbance_limit[i]) || cfg.disturbance_limit[i] <= 0.0f) {
            return false;
        }
        for (uint8_t j = 0u; j < cfg.nx; ++j) {
            if (!std::isfinite(cfg.ld[i][j])) {
                return false;
            }
        }
    }
    return true;
}

LesoStatus LesoCore::Init(const LesoConfig &cfg, const float *initial) noexcept {
    cfg_ = LesoConfig{};
    std::memset(state_, 0, sizeof(state_));
    std::memset(disturbance_, 0, sizeof(disturbance_));
    initialized_ = false;

    if (initial == nullptr) {
        return LesoStatus::kErrArg;
    }
    if (!ConfigValid(cfg)) {
        return LesoStatus::kErrCfg;
    }

    for (uint8_t i = 0u; i < cfg.nx; ++i) {
        if (!std::isfinite(initial[i])) {
            return LesoStatus::kErrData;
        }
    }

    cfg_ = cfg;
    std::memcpy(state_, initial, static_cast<std::size_t>(cfg.nx) * sizeof(float));
    initialized_ = true;
    return LesoStatus::kOk;
}

LesoStatus LesoCore::Reset(const float *initial) noexcept {
    if (initial == nullptr) {
        return LesoStatus::kErrArg;
    }
    if (!initialized_) {
        return LesoStatus::kErrNotInit;
    }

    for (uint8_t i = 0u; i < cfg_.nx; ++i) {
        if (!std::isfinite(initial[i])) {
            return LesoStatus::kErrData;
        }
    }

    float next[kLesoMaxStates]{};
    std::memcpy(next, initial, static_cast<std::size_t>(cfg_.nx) * sizeof(float));
    std::memcpy(state_, next, sizeof(state_));
    std::memset(disturbance_, 0, sizeof(disturbance_));
    return LesoStatus::kOk;
}

LesoStatus LesoCore::Update(const float *measurement, const float *applied, float dt_s,
                            bool enabled, LesoOutput &out) noexcept {
    out = LesoOutput{};

    if (!enabled) {
        return LesoStatus::kDisabled;
    }
    if (measurement == nullptr || applied == nullptr) {
        return LesoStatus::kErrArg;
    }
    if (!initialized_) {
        return LesoStatus::kErrNotInit;
    }

    /* 允许 RTOS 调度 ±50% 周期抖动，拒绝大跨步以守住前向欧拉数值稳定域。 */
    if (!std::isfinite(dt_s) || dt_s <= 0.0f ||
        std::fabs(dt_s - cfg_.sample_time_s) > cfg_.sample_time_s * 0.5f) {
        return LesoStatus::kErrData;
    }

    float err[kLesoMaxStates]{};
    for (uint8_t i = 0u; i < cfg_.nx; ++i) {
        if (!std::isfinite(measurement[i]) || !std::isfinite(state_[i])) {
            return LesoStatus::kErrData;
        }
        err[i] = measurement[i] - state_[i];
    }
    for (uint8_t j = 0u; j < cfg_.nu; ++j) {
        if (!std::isfinite(applied[j]) || !std::isfinite(disturbance_[j])) {
            return LesoStatus::kErrData;
        }
    }

    LesoOutput next{};
    for (uint8_t i = 0u; i < cfg_.nx; ++i) {
        float dx = cfg_.offset[i];
        for (uint8_t j = 0u; j < cfg_.nx; ++j) {
            dx += cfg_.a[i][j] * state_[j] + cfg_.lx[i][j] * err[j];
        }
        for (uint8_t j = 0u; j < cfg_.nu; ++j) {
            dx += cfg_.b[i][j] * (applied[j] + disturbance_[j]);
        }

        next.state[i] = state_[i] + dt_s * dx;
        if (!std::isfinite(next.state[i])) {
            return LesoStatus::kErrData;
        }
    }

    for (uint8_t i = 0u; i < cfg_.nu; ++i) {
        float dd = 0.0f;
        for (uint8_t j = 0u; j < cfg_.nx; ++j) {
            dd += cfg_.ld[i][j] * err[j];
        }

        float d = disturbance_[i] + dt_s * dd;
        if (!std::isfinite(d)) {
            return LesoStatus::kErrData;
        }

        const float limit = cfg_.disturbance_limit[i];
        if (d > limit) {
            d = limit;
        }
        if (d < -limit) {
            d = -limit;
        }
        next.disturbance[i] = d;
    }

    std::memcpy(state_, next.state, sizeof(state_));
    std::memcpy(disturbance_, next.disturbance, sizeof(disturbance_));
    out = next;
    return LesoStatus::kOk;
}

} // namespace jf
