/**
 * @file smc.cpp
 * @brief 二阶系统滑模控制器实现。
 */

#include "smc.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

bool Smc::ConfigValid(const SmcConfig &cfg) noexcept {
    return std::isfinite(cfg.c) && cfg.c > 0.0f &&
           std::isfinite(cfg.k) && cfg.k >= 0.0f &&
           std::isfinite(cfg.epsilon) && cfg.epsilon >= 0.0f &&
           std::isfinite(cfg.phi) && cfg.phi > 0.0f &&
           std::isfinite(cfg.error_eps) && cfg.error_eps >= 0.0f &&
           std::isfinite(cfg.u_max) && cfg.u_max >= 0.0f &&
           std::isfinite(cfg.gx) && std::fabs(cfg.gx) >= 1e-6f;
}

float Smc::Fail() noexcept {
    error_ = 0.0f;
    error_last_ = 0.0f;
    dref_ = 0.0f;
    ddref_ = 0.0f;
    ref_last_ = 0.0f;
    s_ = 0.0f;
    u_ = 0.0f;
    ref_ready_ = false;
    valid_ = false;
    return 0.0f;
}

bool Smc::Init(const SmcConfig &cfg) noexcept {
    SmcConfig norm = cfg;
    if (norm.phi == 0.0f) {
        norm.phi = 1.0f;
    }
    if (!ConfigValid(norm)) {
        return false;
    }

    cfg_ = norm;
    (void)Fail();
    return true;
}

void Smc::Reset(float ref, float dref) noexcept {
    (void)Fail();
    if (!std::isfinite(ref) || !std::isfinite(dref)) {
        return;
    }

    ref_last_ = ref;
    dref_ = dref;
    ref_ready_ = true;
}

float Smc::Update(float x, float dx, float ref, float dt_s) noexcept {
    if (!ConfigValid(cfg_) || !std::isfinite(x) || !std::isfinite(dx) ||
        !std::isfinite(ref) || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return Fail();
    }

    if (!ref_ready_) {
        Reset(ref, 0.0f);
    }

    const float error = x - ref;
    const float dref = (ref - ref_last_) / dt_s;
    const float ddref = (dref - dref_) / dt_s;
    const float s = cfg_.c * error + dx - dref;
    const float sat = AbsClamp(s / cfg_.phi, 1.0f);
    float u = -(cfg_.k * sat + cfg_.epsilon * s + cfg_.c * (dx - dref) - ddref) / cfg_.gx;

    if (!std::isfinite(error) || !std::isfinite(dref) || !std::isfinite(ddref) ||
        !std::isfinite(s) || !std::isfinite(u)) {
        return Fail();
    }

    if (std::fabs(error) < cfg_.error_eps) {
        u = 0.0f;
    }

    error_last_ = error_;
    error_ = error;
    dref_ = dref;
    ddref_ = ddref;
    ref_last_ = ref;
    s_ = s;
    u_ = AbsClamp(u, cfg_.u_max);
    valid_ = true;
    return u_;
}

} // namespace jf
