/**
 * @file signal_generator.cpp
 * @brief 控制系统测试激励发生器实现。
 */

#include "signal_generator.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

bool SignalGenerator::Init(const SigGenConfig &cfg) noexcept {
    if (!std::isfinite(cfg.amplitude) || !std::isfinite(cfg.offset)) {
        return false;
    }

    cfg_ = cfg;
    if (cfg_.duty_ratio <= 0.0f || cfg_.duty_ratio >= 1.0f) {
        cfg_.duty_ratio = 0.5f;
    }
    elapsed_s_ = 0.0f;
    initialized_ = true;
    return true;
}

void SignalGenerator::Reset() noexcept {
    elapsed_s_ = 0.0f;
}

float SignalGenerator::Eval(const SigGenConfig &cfg, float t_s) noexcept {
    if (!std::isfinite(t_s) || t_s < 0.0f) {
        return 0.0f;
    }

    if (cfg.wave == SigGenWave::Step) {
        return cfg.offset + ((t_s >= cfg.start_time_s) ? cfg.amplitude : 0.0f);
    }

    if (cfg.wave == SigGenWave::Ramp) {
        if (t_s <= cfg.start_time_s) {
            return cfg.offset;
        }
        const float dt = t_s - cfg.start_time_s;
        const float val = cfg.ramp_rate * dt;
        const float clamped = (cfg.amplitude > 0.0f) ? AbsClamp(val, cfg.amplitude) : val;
        return cfg.offset + clamped;
    }

    if (cfg.freq_hz <= 0.0f) {
        return cfg.offset;
    }

    const float phase_cycles = cfg.freq_hz * t_s + cfg.phase_rad / kTwoPi;
    float frac = std::fmod(phase_cycles, 1.0f);
    if (frac < 0.0f) {
        frac += 1.0f;
    }

    if (cfg.wave == SigGenWave::Sine) {
        return cfg.offset + cfg.amplitude * std::sin(kTwoPi * frac);
    }
    if (cfg.wave == SigGenWave::Square) {
        return cfg.offset + ((frac < cfg.duty_ratio) ? cfg.amplitude : -cfg.amplitude);
    }
    if (cfg.wave == SigGenWave::Pulse) {
        return cfg.offset + ((frac < cfg.duty_ratio) ? cfg.amplitude : 0.0f);
    }
    if (cfg.wave == SigGenWave::Sawtooth) {
        return cfg.offset + cfg.amplitude * (2.0f * frac - 1.0f);
    }
    return cfg.offset;
}

float SignalGenerator::Step(float dt_s) noexcept {
    if (!initialized_) {
        return 0.0f;
    }
    if (std::isfinite(dt_s) && dt_s > 0.0f) {
        elapsed_s_ += dt_s;
    }
    return Eval(cfg_, elapsed_s_);
}

} // namespace jf
