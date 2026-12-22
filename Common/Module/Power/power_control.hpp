/**
 * @file power_control.hpp
 * @brief C++17 定维自适应底盘功率闭环模板 PowerControl<N>（组合 PowerPlanner + 五重保护 RLS + 多策略限功）。
 */

#pragma once

#include <array>
#include <cstddef>
#include "power_control.h"

namespace jf {

template <std::size_t N = 4u>
class PowerControl {
    static_assert(N >= 1u && N <= POWER_LIMIT_MAX_MOTORS,
                  "PowerControl 电机数量 N 须在 [1, POWER_LIMIT_MAX_MOTORS]");

public:
    using MotorArray = std::array<float, N>;

    PowerControl() noexcept = default;

    bool Init(const power_ctrl_cfg_t &cfg) noexcept {
        power_ctrl_cfg_t c = cfg;
        c.motor_count = static_cast<uint8_t>(N);
        return power_ctrl_init(&ctrl_, &c);
    }

    void ResetRls() noexcept { power_ctrl_reset_rls(&ctrl_); }

    bool Step(const power_ctrl_in_t &in, power_ctrl_out_t &out) noexcept {
        return power_ctrl_step(&ctrl_, &in, &out);
    }

    bool Step(const power_planner_in_t &plan_in, const MotorArray &req_current_a,
              const MotorArray &meas_current_a, const MotorArray &speed_rad_s,
              bool measured_power_valid, float measured_power_w, MotorArray &out_current_a,
              power_ctrl_out_t *diag_out = nullptr,
              const MotorArray *err_abs = nullptr) noexcept {
        power_ctrl_in_t in{};
        in.planner = plan_in;
        for (std::size_t i = 0u; i < N; ++i) {
            in.req_current_a[i] = req_current_a[i];
            in.meas_current_a[i] = meas_current_a[i];
            in.speed_rad_s[i] = speed_rad_s[i];
            if (err_abs != nullptr) {
                in.err_abs[i] = (*err_abs)[i];
            }
        }
        in.has_err_abs = (err_abs != nullptr);
        in.measured_power_valid = measured_power_valid;
        in.measured_power_w = measured_power_w;

        power_ctrl_out_t res{};
        if (!power_ctrl_step(&ctrl_, &in, &res)) {
            return false;
        }
        for (std::size_t i = 0u; i < N; ++i) {
            out_current_a[i] = res.limit.scaled_current_a[i];
        }
        if (diag_out != nullptr) {
            *diag_out = res;
        }
        return true;
    }

    const power_ctrl_t &Raw() const noexcept { return ctrl_; }

private:
    power_ctrl_t ctrl_{};
};

} // namespace jf
