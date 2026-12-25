/**
 * @file crank_slider.hpp
 * @brief 曲柄-连杆-竖直滑块机构正逆运动学与局部雅可比微动逆解（带奇异区保护）。
 */

#pragma once

namespace jf {

class CrankSlider {
public:
    struct Config {
        float crank_len_m{0.0f};       /* 曲柄长 L1 [m]，须 > 0 */
        float rod_len_m{0.0f};         /* 连杆长 L2 [m]，须 > L1 + |e| */
        float offset_m{0.0f};          /* 滑块导轨偏心距 e [m]（同轴填 0） */
        float min_abs_dy_dtheta{0.0f}; /* 局部逆解防奇异最小 |dy/dtheta| [m/rad]（<= 0 默认 1e-4） */
    };

    CrankSlider() noexcept = default;

    bool Init(const Config &cfg) noexcept;

    /* 正解：由曲柄角 theta_rad [rad] 求解滑块位置 y_m_out [m] 与局部雅可比 dy/dtheta [m/rad]。 */
    bool Forward(float theta_rad, float *y_m_out, float *dy_dtheta_out = nullptr) const noexcept;

    /* 微动逆解：给定当前曲柄角与滑块目标增量 delta_y_m [m]，经局部雅可比反算曲柄角增量 [rad]。 */
    bool DeltaInverse(float cur_theta_rad, float delta_y_m,
                      float &delta_theta_rad_out) const noexcept;

    bool IsValid() const noexcept { return valid_; }
    const Config &GetConfig() const noexcept { return cfg_; }

private:
    Config cfg_{};
    bool valid_{false};
};

} // namespace jf
