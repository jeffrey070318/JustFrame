/**
 * @file power_limit.hpp
 * @brief 通用多电机二次功率模型与总功率预算缩放求解器（适配两轮平衡、四轮全向/麦轮、舵轮底盘）。
 *
 * 单电机功率模型（SI 单位）：P = k_t * I * omega + k_i * I^2 + k_w * omega^2 + p0
 * 其中 I 为转矩电流 [A]，omega 为电机轴角速度 [rad/s]，P 为功率 [W]。
 */

#pragma once

#include <cstdint>

namespace jf {

inline constexpr uint8_t kPowerLimitMaxMotors = 8u;

struct PowerMotorModel {
    float k_t{0.0f}; /* 机械功率系数 [W / (A * rad/s)]，通常等于转矩常数 Kt */
    float k_i{0.0f}; /* 铜损系数 [W / A^2] (>= 0) */
    float k_w{0.0f}; /* 铁损与风摩系数 [W / (rad/s)^2] (>= 0) */
    float p0{0.0f};  /* 静态功耗 [W] (>= 0) */
};

enum class PowerLimitState : uint8_t {
    Invalid = 0u,
    Ok,
    Scaled,
    Infeasible
};

struct PowerLimitResult {
    PowerLimitState state{PowerLimitState::Invalid};
    float scale{0.0f};     /* 统一缩放因子 [0, 1] */
    float request_w{0.0f}; /* 限功前总预测功率 [W] */
    float output_w{0.0f};  /* 限功后总预测功率 [W] */
    float idle_w{0.0f};    /* 零电流时的静态+转速损耗 [W] */
    float scaled_current_a[kPowerLimitMaxMotors]{};
};

class PowerLimit {
public:
    static bool ModelValid(const PowerMotorModel *models, uint8_t count) noexcept;

    static bool Estimate(const PowerMotorModel *models, const float *current_a,
                         const float *speed_rad_s, uint8_t count, float &power_w_out,
                         bool no_regen = false) noexcept;

    /* 按总功率预算 budget_w 求解统一电流缩放系数 scale ∈ [0, 1]；
     * no_regen=true 时对每台电机机械功施加 fmax(k_t*I*w, 0) 防护并采用双精度下舍入复核。 */
    static PowerLimitResult Solve(const PowerMotorModel *models, const float *current_a,
                                  const float *speed_rad_s, uint8_t count,
                                  float budget_w, bool no_regen = false) noexcept;

    /* 误差权重 + 再生制动负功回收限功求解器：
     * 负功率电机保留原电流并将回收功率计入可用总池，正功率电机按误差置信度权重（或需求比）独立分配配额并逐机反算电流。
     * err_abs 为各电机转速误差绝对值（为 nullptr 时退化为纯需求比例分配）；
     * conf_low / conf_high 定义混合置信度区间（<= 0 时默认 [15, 20]）。 */
    static PowerLimitResult SolveWeighted(const PowerMotorModel *models,
                                          const float *current_a,
                                          const float *speed_rad_s,
                                          const float *err_abs,
                                          uint8_t count,
                                          float budget_w,
                                          float conf_low = 0.0f,
                                          float conf_high = 0.0f) noexcept;
};

} // namespace jf
