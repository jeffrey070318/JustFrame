/**
 * @file gimbal_sysid.hpp
 * @brief 云台三阶段在线系统辨识（反码零直流 7 级 PRBS + 40 ms 窗口积分去饱和 3 参 LS + 安全门限状态机）。
 *
 * 仅限台架调试启用（BI_ENABLE_GIMBAL_SYSID=1），禁止用于比赛固件。
 */

#pragma once

#include <cmath>
#include <cstdint>
#include "math_utils.hpp"

namespace bi {

enum class SysIdAxis : uint8_t {
    Disabled = 0u,
    Pitch = 1u,
    Yaw = 2u,
};

enum class SysIdState : uint8_t {
    Idle = 0u,
    Running = 1u,
    Done = 2u,
    Aborted = 3u,
};

struct GimbalSysIdResult {
    float j_kg_m2{0.0f};
    float b_nm_s_rad{0.0f};
    float coulomb_nm{0.0f};
    uint16_t valid_windows{0u};
    uint16_t sat_windows{0u};
    bool valid{false};
};

class GimbalSysId {
public:
    void Configure(SysIdAxis axis, float amp_nm, float torque_limit_nm) noexcept {
        axis_ = axis;
        amp_nm_ = (amp_nm > 0.0f) ? amp_nm : 0.25f;
        torque_limit_nm_ = (torque_limit_nm > 0.1f) ? torque_limit_nm : 1.8f;
        Reset();
    }

    void Reset() noexcept {
        state_ = SysIdState::Idle;
        lfsr_ = 0x7Fu;
        prbs_step_ = 0u;
        win_t_ = 0.0f;
        win_sat_ = false;
        win_start_omega_ = 0.0f;
        win_int_omega_ = 0.0f;
        win_int_sign_ = 0.0f;
        win_int_tau_ = 0.0f;
        for (int i = 0; i < 3; ++i) {
            atb_[i] = 0.0;
            for (int j = 0; j < 3; ++j)
                ata_[i][j] = 0.0;
        }
        result_ = {};
        start_angle_rad_ = 0.0f;
    }

    /* 500 Hz 步进：返回需叠加到目标轴的激励力矩（N·m）。 */
    float Step(float angle_rad, float omega_rad_s, float total_tau_nm, float dt_s) noexcept {
        if (axis_ == SysIdAxis::Disabled)
            return 0.0f;

        if (state_ == SysIdState::Idle) {
            start_angle_rad_ = angle_rad;
            win_start_omega_ = omega_rad_s;
            state_ = SysIdState::Running;
        }
        if (state_ != SysIdState::Running)
            return 0.0f;

        /* 安全边界检查（Yaw ±60° / Pitch [-3°, +16°] / 过速保护）。 */
        const float travel = std::fabs(jf::WrapRad(angle_rad - start_angle_rad_));
        if (std::fabs(omega_rad_s) > 12.0f ||
            (axis_ == SysIdAxis::Yaw && travel > 1.05f) ||
            (axis_ == SysIdAxis::Pitch && (angle_rad < -0.06f || angle_rad > 0.29f))) {
            state_ = SysIdState::Aborted;
            return 0.0f;
        }

        /* 40 ms 窗口梯形积分 + 98% 饱和剔除。 */
        if (std::fabs(total_tau_nm) >= 0.98f * torque_limit_nm_)
            win_sat_ = true;
        win_t_ += dt_s;
        win_int_omega_ += omega_rad_s * dt_s;
        win_int_sign_ += std::tanh(omega_rad_s / 0.15f) * dt_s;
        win_int_tau_ += total_tau_nm * dt_s;

        if (win_t_ >= 0.04f) {
            if (win_sat_) {
                result_.sat_windows += 1u;
            } else {
                const double phi[3] = {
                    static_cast<double>(omega_rad_s - win_start_omega_),
                    static_cast<double>(win_int_omega_),
                    static_cast<double>(win_int_sign_),
                };
                const double y = static_cast<double>(win_int_tau_);
                for (int r = 0; r < 3; ++r) {
                    atb_[r] += phi[r] * y;
                    for (int c = 0; c < 3; ++c)
                        ata_[r][c] += phi[r] * phi[c];
                }
                result_.valid_windows += 1u;
            }

            win_t_ = 0.0f;
            win_sat_ = false;
            win_start_omega_ = omega_rad_s;
            win_int_omega_ = 0.0f;
            win_int_sign_ = 0.0f;
            win_int_tau_ = 0.0f;
            prbs_step_ += 1u;

            /* 7 级 m 序列反码重复（254 拍 = 10.16 s）后求解 3 参 LS。 */
            if (prbs_step_ >= 254u) {
                Solve3x3();
                state_ = SysIdState::Done;
                return 0.0f;
            }
            if ((prbs_step_ & 1u) == 0u) {
                const uint8_t bit = static_cast<uint8_t>(((lfsr_ >> 6) ^ (lfsr_ >> 5)) & 1u);
                lfsr_ = static_cast<uint8_t>(((lfsr_ << 1) | bit) & 0x7Fu);
                if (lfsr_ == 0u)
                    lfsr_ = 0x7Fu;
            }
        }

        const float sign = ((prbs_step_ & 1u) == 0u) ? ((lfsr_ & 1u) ? 1.0f : -1.0f)
                                                     : ((lfsr_ & 1u) ? -1.0f : 1.0f);
        /* 10 拍起停斜坡。 */
        float env = 1.0f;
        if (prbs_step_ < 10u)
            env = static_cast<float>(prbs_step_ + 1u) / 10.0f;
        else if (prbs_step_ > 243u)
            env = static_cast<float>(254u - prbs_step_) / 10.0f;
        return sign * amp_nm_ * env;
    }

    SysIdState State() const noexcept { return state_; }
    const GimbalSysIdResult &Result() const noexcept { return result_; }

private:
    void Solve3x3() noexcept {
        if (result_.valid_windows < 40u)
            return;
        double m[3][4]{};
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c)
                m[r][c] = ata_[r][c];
            m[r][3] = atb_[r];
        }
        for (int i = 0; i < 3; ++i) {
            int piv = i;
            for (int r = i + 1; r < 3; ++r) {
                if (std::fabs(m[r][i]) > std::fabs(m[piv][i]))
                    piv = r;
            }
            if (std::fabs(m[piv][i]) < 1e-12)
                return;
            if (piv != i) {
                for (int c = i; c < 4; ++c) {
                    const double tmp = m[i][c];
                    m[i][c] = m[piv][c];
                    m[piv][c] = tmp;
                }
            }
            const double diag = m[i][i];
            for (int c = i; c < 4; ++c)
                m[i][c] /= diag;
            for (int r = 0; r < 3; ++r) {
                if (r == i)
                    continue;
                const double f = m[r][i];
                for (int c = i; c < 4; ++c)
                    m[r][c] -= f * m[i][c];
            }
        }
        result_.j_kg_m2 = static_cast<float>(m[0][3]);
        result_.b_nm_s_rad = static_cast<float>(m[1][3]);
        result_.coulomb_nm = static_cast<float>(m[2][3]);
        result_.valid = std::isfinite(result_.j_kg_m2 + result_.b_nm_s_rad + result_.coulomb_nm) &&
                        result_.j_kg_m2 > 0.001f && result_.j_kg_m2 < 1.0f;
    }

    SysIdAxis axis_{SysIdAxis::Disabled};
    SysIdState state_{SysIdState::Idle};
    float amp_nm_{0.25f};
    float torque_limit_nm_{1.8f};
    float start_angle_rad_{0.0f};
    uint8_t lfsr_{0x7Fu};
    uint16_t prbs_step_{0u};
    float win_t_{0.0f};
    bool win_sat_{false};
    float win_start_omega_{0.0f};
    float win_int_omega_{0.0f};
    float win_int_sign_{0.0f};
    float win_int_tau_{0.0f};
    double ata_[3][3]{};
    double atb_[3]{};
    GimbalSysIdResult result_{};
};

} // namespace bi
