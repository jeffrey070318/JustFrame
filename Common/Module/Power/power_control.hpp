/**
 * @file power_control.hpp
 * @brief 自适应底盘功率闭环模块：组合多源电源策略机（PowerPlanner）、五重保护 RLS 在线辨识（k_i/k_w）与多策略限功分配。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "power_limit.hpp"
#include "power_planner.hpp"
#include "rls.hpp"

namespace jf {

enum class PowerAllocMode : uint8_t {
    Uniform = 0u,  /* 等比缩放全部电机电流（保底盘合力方向） */
    Weighted,      /* 误差置信度权重 + 再生制动负功回收 */
    Priority       /* 稳定项优先 + 运动项二分缩放（轮腿/舵轮） */
};

struct PowerCtrlConfig {
    uint8_t motor_count{0u}; /* 受控电机数量 [1 .. kPowerLimitMaxMotors] */
    PowerMotorModel init_models[kPowerLimitMaxMotors]{};
    PowerPlannerConfig planner{};
    PowerAllocMode alloc_mode{PowerAllocMode::Uniform};
    float weighted_conf_low{0.0f};  /* Weighted 误差置信度下限（<= 0 时默认 15） */
    float weighted_conf_high{0.0f}; /* Weighted 误差置信度上限（<= 0 时默认 20） */

    /* 可选 2 维 RLS 在线辨识同型电机共享的 [k_i, k_w] */
    bool enable_rls{false};
    float rls_lambda{0.9995f};         /* 遗忘因子 (0, 1] */
    float rls_init_p{1e-3f};           /* 初始协方差对角值 */
    float rls_min_power_w{5.0f};       /* 参与辨识的最低实测功率门槛 [W] */
    float rls_min_phi_norm2{1.0f};     /* 激励门控下限 */
    float rls_max_abs_innov_w{80.0f};  /* 新息门控上限 [W] */
    float rls_max_p_trace{10.0f};      /* 协方差迹上限 */
    float ki_min{1e-6f};               /* k_i 物理下界 [W/A^2] */
    float ki_max{5.0f};                /* k_i 物理上界 [W/A^2] */
    float kw_min{1e-7f};               /* k_w 物理下界 [W/(rad/s)^2] */
    float kw_max{0.1f};                /* k_w 物理上界 [W/(rad/s)^2] */
};

struct PowerCtrlInput {
    PowerPlannerInput planner{};
    /* Uniform / Weighted 模式填 req_current_a；Priority 模式填 stab_current_a + move_current_a */
    float req_current_a[kPowerLimitMaxMotors]{};
    float stab_current_a[kPowerLimitMaxMotors]{};
    float move_current_a[kPowerLimitMaxMotors]{};
    float meas_current_a[kPowerLimitMaxMotors]{}; /* 实测电流 [A]（用于 RLS 辨识） */
    float speed_rad_s[kPowerLimitMaxMotors]{};    /* 当前电机角速度 [rad/s] */
    bool has_err_abs{false};
    float err_abs[kPowerLimitMaxMotors]{};
    bool measured_power_valid{false};
    float measured_power_w{0.0f}; /* 实测底盘总功率 [W] */
};

struct PowerCtrlOutput {
    PowerPlannerOutput plan{};
    PowerLimitResult limit{};
    float move_scale{1.0f};         /* Priority 模式下的运动项缩放系数 [0, 1] */
    float est_ki{0.0f};             /* 当前生效铜损系数 k_i [W/A^2] */
    float est_kw{0.0f};             /* 当前生效铁损风摩系数 k_w [W/(rad/s)^2] */
    bool rls_updated{false};        /* 本拍 RLS 是否通过五重门控并更新 */
    uint32_t rls_accept_count{0u};
    uint32_t rls_reject_count{0u};
};

class PowerController {
public:
    PowerController() noexcept = default;

    bool Init(const PowerCtrlConfig &cfg) noexcept;
    void ResetRls() noexcept;
    bool Step(const PowerCtrlInput &in, PowerCtrlOutput &out) noexcept;

    const PowerCtrlConfig &Config() const noexcept { return cfg_; }
    const PowerMotorModel &Model(uint8_t idx) const noexcept { return models_[idx]; }
    bool RlsReady() const noexcept { return rls_ready_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    bool InitRls() noexcept;

    PowerCtrlConfig cfg_{};
    PowerMotorModel models_[kPowerLimitMaxMotors]{};
    PowerPlanner planner_{};
    Rls<2u> rls_{};
    bool rls_ready_{false};
    bool initialized_{false};
};

/* 编译期定维自适应底盘功率闭环模板。 */
template <std::size_t N = 4u>
class PowerControl {
    static_assert(N >= 1u && N <= kPowerLimitMaxMotors,
                  "PowerControl 电机数量 N 须在 [1, kPowerLimitMaxMotors]");

public:
    using MotorArray = std::array<float, N>;

    PowerControl() noexcept = default;

    bool Init(const PowerCtrlConfig &cfg) noexcept {
        PowerCtrlConfig fixed = cfg;
        fixed.motor_count = static_cast<uint8_t>(N);
        return ctrl_.Init(fixed);
    }

    void ResetRls() noexcept { ctrl_.ResetRls(); }

    bool Step(const PowerCtrlInput &in, PowerCtrlOutput &out) noexcept {
        return ctrl_.Step(in, out);
    }

    bool Step(const PowerPlannerInput &plan_in, const MotorArray &req_current_a,
              const MotorArray &meas_current_a, const MotorArray &speed_rad_s,
              bool measured_power_valid, float measured_power_w, MotorArray &out_current_a,
              PowerCtrlOutput *diag_out = nullptr,
              const MotorArray *err_abs = nullptr) noexcept {
        PowerCtrlInput in{};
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

        PowerCtrlOutput res{};
        if (!ctrl_.Step(in, res)) {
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

    const PowerController &Core() const noexcept { return ctrl_; }

private:
    PowerController ctrl_{};
};

} // namespace jf
