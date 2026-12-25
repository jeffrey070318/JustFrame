/**
 * @file agc.cpp
 * @brief 自动增益稳幅（AGC）闭环控制器实现。
 */

#include "agc.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

bool Agc::Init(const AgcConfig &cfg, float init_out) noexcept {
    if (!std::isfinite(cfg.target_vpp) || !std::isfinite(cfg.deadband) ||
        !std::isfinite(cfg.step_gain) || !std::isfinite(cfg.min_out) ||
        !std::isfinite(cfg.max_out) || cfg.min_out > cfg.max_out || cfg.step_gain <= 0.0f) {
        return false;
    }

    cfg_ = cfg;
    out_ = Clamp(init_out, cfg.min_out, cfg.max_out);
    last_vpp_ = 0.0f;
    locked_ = false;
    initialized_ = true;
    return true;
}

float Agc::CalcVppU16(const uint16_t *samples, std::size_t count, float scale_per_lsb) noexcept {
    if (samples == nullptr || count == 0u || !std::isfinite(scale_per_lsb)) {
        return 0.0f;
    }

    uint16_t vmin = samples[0];
    uint16_t vmax = samples[0];
    for (std::size_t i = 1u; i < count; ++i) {
        if (samples[i] < vmin) {
            vmin = samples[i];
        }
        if (samples[i] > vmax) {
            vmax = samples[i];
        }
    }
    return static_cast<float>(vmax - vmin) * scale_per_lsb;
}

float Agc::Step(float measured_vpp) noexcept {
    if (!initialized_ || !std::isfinite(measured_vpp)) {
        return out_;
    }

    last_vpp_ = measured_vpp;
    const float err = cfg_.target_vpp - measured_vpp;
    if (std::fabs(err) <= cfg_.deadband) {
        locked_ = true;
        return out_;
    }

    locked_ = false;
    const float dir = cfg_.invert_dir ? -1.0f : 1.0f;
    out_ = Clamp(out_ + dir * cfg_.step_gain * err, cfg_.min_out, cfg_.max_out);
    return out_;
}

} // namespace jf
