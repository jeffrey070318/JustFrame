/**
 * @file line_control.cpp
 * @brief 双模拟/多路灰度循迹控制实现。
 */

#include "line_control.hpp"
#include "math_utils.hpp"
#include <cmath>

namespace jf {

bool LineController::Init(const LineCtrlConfig &cfg) noexcept {
    if (cfg.max_turn <= 0.0f) {
        return false;
    }
    cfg_ = cfg;
    Reset();
    initialized_ = true;
    return true;
}

void LineController::Reset() noexcept {
    last_err_ = 0.0f;
    d_filtered_ = 0.0f;
    last_turn_ = 0.0f;
    lost_ms_ = 0u;
    lost_ = false;
}

bool LineController::UpdateDual(float left_black, float right_black, float dt_s,
                                LineCtrlOutput &out) noexcept {
    if (!initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0f) {
        return false;
    }

    const float lb = Clamp(left_black, 0.0f, 1.0f);
    const float rb = Clamp(right_black, 0.0f, 1.0f);
    const float sum = lb + rb;

    float err = 0.0f;
    float turn = 0.0f;

    if (sum < cfg_.lost_thresh) {
        lost_ = true;
        lost_ms_ += static_cast<uint32_t>(dt_s * 1000.0f + 0.5f);
        if (cfg_.turn_hold_ms > 0u && lost_ms_ < cfg_.turn_hold_ms) {
            const float decay = 1.0f - static_cast<float>(lost_ms_) / static_cast<float>(cfg_.turn_hold_ms);
            turn = last_turn_ * decay;
        }
        err = last_err_;
    } else {
        lost_ = false;
        lost_ms_ = 0u;
        const float raw_err = (lb - rb) / std::fmax(sum, 1e-4f);
        err = (std::fabs(raw_err) <= cfg_.deadband)
                  ? 0.0f
                  : (raw_err - Sign(raw_err) * cfg_.deadband);

        const float raw_d = (err - last_err_) / dt_s;
        if (cfg_.d_lpf_tau_s > 0.0f) {
            const float alpha = dt_s / (cfg_.d_lpf_tau_s + dt_s);
            d_filtered_ += alpha * (raw_d - d_filtered_);
        } else {
            d_filtered_ = raw_d;
        }

        turn = AbsClamp(cfg_.kp * err + cfg_.kd * d_filtered_, cfg_.max_turn);
        last_err_ = err;
        last_turn_ = turn;
    }

    const float fwd = std::fmax(cfg_.min_speed, cfg_.base_speed - cfg_.curve_slow_gain * std::fabs(err));
    out.left_speed = fwd - turn;
    out.right_speed = fwd + turn;
    out.error = err;
    out.turn_out = turn;
    out.line_lost = lost_;
    return true;
}

bool LineController::WeightedError(uint16_t bits, uint8_t count, float &err_out,
                                   uint8_t *active_cnt_out) noexcept {
    if (count < 2u || count > 16u) {
        return false;
    }

    const float mid = 0.5f * static_cast<float>(count - 1u);
    float acc = 0.0f;
    uint8_t active = 0u;
    for (uint8_t i = 0u; i < count; ++i) {
        if ((bits & static_cast<uint16_t>(1u << i)) != 0u) {
            acc += (static_cast<float>(i) - mid) / mid;
            active += 1u;
        }
    }

    if (active_cnt_out != nullptr) {
        *active_cnt_out = active;
    }
    if (active == 0u) {
        return false;
    }

    err_out = acc / static_cast<float>(active);
    return true;
}

} // namespace jf
