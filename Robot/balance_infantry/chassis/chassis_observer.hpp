/**
 * @file chassis_observer.hpp
 * @brief 底盘纵向速度双轮同步门控卡尔曼观测器（支持离地协方差冻结、着地重锚与双轮打滑软拉回）。
 */

#pragma once

#include <cmath>
#include "chassis_params.hpp"

namespace bi {

struct ChassisObserveState {
    float vel_m_s{0.0f};
    float pos_m{0.0f};
    float accel_bias_m_s2{0.0f};
    bool both_air{false};
    bool slip_detected{false};
};

class ChassisObserver {
public:
    void Reset() noexcept {
        v_ = 0.0f;
        x_ = 0.0f;
        b_ = 0.0f;
        p00_ = 0.25f;
        p01_ = 0.0f;
        p11_ = 0.05f;
        both_slip_s_ = 0.0f;
        was_both_air_ = false;
    }

    ChassisObserveState Update(float ax_body_m_s2, float pitch_rad,
                               float wheel_v_r_m_s, float wheel_v_l_m_s,
                               bool air_r, bool air_l, float dt_s) noexcept {
        const float dt = (dt_s > 1e-4f && dt_s < 0.02f) ? dt_s : 0.001f;
        const float a_horiz = ax_body_m_s2 - ChassisPhysicalParams::kGravity * std::sin(pitch_rad);
        const bool both_air = air_r && air_l;

        /* 先验预测（腾空时冻结协方差膨胀）。 */
        const float v_pred = v_ + (a_horiz - b_) * dt;
        if (!both_air) {
            constexpr float kQVel = 0.8f;
            constexpr float kQBias = 0.02f;
            const float p00_n = p00_ - 2.0f * dt * p01_ + dt * dt * p11_ + kQVel * dt;
            const float p01_n = p01_ - dt * p11_;
            const float p11_n = p11_ + kQBias * dt;
            p00_ = p00_n;
            p01_ = p01_n;
            p11_ = p11_n;
        }
        v_ = v_pred;

        bool slip = false;
        if (!both_air) {
            const bool diff_slip = (!air_r && !air_l) &&
                                   (std::fabs(wheel_v_r_m_s - wheel_v_l_m_s) > 0.35f);
            float z = 0.0f;
            bool has_meas = false;
            if (!air_r && !air_l) {
                z = 0.5f * (wheel_v_r_m_s + wheel_v_l_m_s);
                has_meas = true;
            } else if (!air_r) {
                z = wheel_v_r_m_s;
                has_meas = true;
            } else if (!air_l) {
                z = wheel_v_l_m_s;
                has_meas = true;
            }

            if (has_meas) {
                /* 腾空着地首拍重锚，消除空中纯惯性漂移。 */
                if (was_both_air_) {
                    v_ = z;
                    p00_ = 0.1f;
                    both_slip_s_ = 0.0f;
                } else {
                    const float innov = z - v_;
                    const float gate = std::fmax(0.35f, 3.0f * std::sqrt(p00_ + 0.04f));
                    slip = diff_slip || (std::fabs(innov) > gate);
                    float r_meas = 0.04f;
                    if (slip) {
                        both_slip_s_ += dt;
                        r_meas = (both_slip_s_ > 0.08f) ? 0.60f : 1e6f;
                    } else {
                        both_slip_s_ = 0.0f;
                    }

                    if (r_meas < 1e5f) {
                        const float s_inv = 1.0f / (p00_ + r_meas);
                        const float k0 = p00_ * s_inv;
                        const float k1 = p01_ * s_inv;
                        v_ += k0 * innov;
                        b_ += k1 * innov;
                        if (b_ > 1.5f)
                            b_ = 1.5f;
                        if (b_ < -1.5f)
                            b_ = -1.5f;
                        const float one_m_k0 = 1.0f - k0;
                        p00_ = one_m_k0 * p00_;
                        p01_ = one_m_k0 * p01_;
                        p11_ -= k1 * p01_;
                        if (p11_ < 1e-5f)
                            p11_ = 1e-5f;
                    }
                }
            }
        }

        was_both_air_ = both_air;
        x_ += v_ * dt;

        ChassisObserveState out{};
        out.vel_m_s = v_;
        out.pos_m = x_;
        out.accel_bias_m_s2 = b_;
        out.both_air = both_air;
        out.slip_detected = slip;
        return out;
    }

    void ResetPosition() noexcept { x_ = 0.0f; }

private:
    float v_{0.0f};
    float x_{0.0f};
    float b_{0.0f};
    float p00_{0.25f};
    float p01_{0.0f};
    float p11_{0.05f};
    float both_slip_s_{0.0f};
    bool was_both_air_{false};
};

} // namespace bi
