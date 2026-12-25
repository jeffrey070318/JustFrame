/**
 * @file line_control.hpp
 * @brief 双模拟/多路灰度循迹控制算法（死区重映射、丢线转向保持线性衰减、微分滤波与入弯降速）。
 */

#pragma once

#include <cstdint>

namespace jf {

struct LineCtrlConfig {
    float base_speed{0.0f};      /* 直线基础速度（任意统一速度单位） */
    float min_speed{0.0f};       /* 急弯最低速度下限 */
    float curve_slow_gain{0.0f}; /* 按 |err| 降速比例系数 */
    float kp{0.0f};              /* 转向比例增益 */
    float kd{0.0f};              /* 转向微分增益 */
    float max_turn{0.0f};        /* 差速转向输出限幅（须 > 0） */
    float deadband{0.0f};        /* 归一化偏差死区半宽 */
    float d_lpf_tau_s{0.0f};     /* 微分项一阶低通时间常数 [s] */
    float lost_thresh{0.15f};    /* 两路黑度之和低于该值判定丢线 */
    uint32_t turn_hold_ms{0u};   /* 丢线后转向保持线性衰减总时长 [ms] */
};

struct LineCtrlOutput {
    float left_speed{0.0f};
    float right_speed{0.0f};
    float error{0.0f};
    float turn_out{0.0f};
    bool line_lost{false};
};

class LineController {
public:
    LineController() noexcept = default;

    bool Init(const LineCtrlConfig &cfg) noexcept;
    void Reset() noexcept;

    /* 输入左右归一化黑度 [0..1]（黑线为 1，白底为 0），输出左右轮目标速度。 */
    bool UpdateDual(float left_black, float right_black, float dt_s,
                    LineCtrlOutput &out) noexcept;

    /* 多路数字灰度加权偏差计算：bits bit[i]=1 表示第 i 路检测到黑线，输出归一化偏差 [-1, 1]。 */
    static bool WeightedError(uint16_t bits, uint8_t count, float &err_out,
                              uint8_t *active_cnt_out = nullptr) noexcept;

    bool IsLost() const noexcept { return lost_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    LineCtrlConfig cfg_{};
    float last_err_{0.0f};
    float d_filtered_{0.0f};
    float last_turn_{0.0f};
    uint32_t lost_ms_{0u};
    bool lost_{false};
    bool initialized_{false};
};

} // namespace jf
