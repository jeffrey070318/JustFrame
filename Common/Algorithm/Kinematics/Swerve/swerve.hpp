/**
 * @file swerve.hpp
 * @brief 四舵轮（Helm/Swerve）底盘正逆运动学：就近劣弧与驱动反转优化、旋转中心偏置、同比限速。
 *
 * 坐标系约定：+X 前，+Y 左，+Z 上（俯视逆时针 wz 为正）；轮序 0=LF, 1=RF, 2=LB, 3=RB。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf {

class SwerveKin {
public:
    static constexpr uint8_t WHEEL_COUNT = 4u;
    static constexpr bool HAS_STEER = true;

    enum class Wheel : uint8_t {
        LF = 0u,
        RF = 1u,
        LB = 2u,
        RB = 3u,
    };

    struct Config {
        float wheel_radius_m{0.0f};    /* 驱动轮半径 [m]，须 > 0 */
        float half_wheelbase_m{0.0f};  /* 前后半轴距 Lx [m]，须 > 0 */
        float half_track_m{0.0f};      /* 左右半轮距 Ly [m]，须 > 0 */
        float center_offset_x_m{0.0f}; /* 旋转中心 X 偏移 [m] */
        float center_offset_y_m{0.0f}; /* 旋转中心 Y 偏移 [m] */
        float max_wheel_rad_s{0.0f};   /* 单轮最大驱动角速度 [rad/s]（<= 0 不限幅） */
        float stop_speed_eps{0.0f};    /* 速度极小时保持当前舵向角阈值 [m/s]（<= 0 默认 1e-3） */
    };

    SwerveKin() noexcept = default;

    bool Init(const Config &cfg) noexcept;

    /* 逆解（兼作 Chassis<KinT> 静态多态接口）：
     * cur_steer_rad 允许为 nullptr；输出驱动角速度 wheel_out [rad/s]、优化后舵向角 steer_out [-pi, pi) 与同比缩放因子 scale_out。 */
    bool Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, const float *cur_steer_rad,
                 std::array<float, 4> &wheel_out, std::array<float, 4> &steer_out,
                 float &scale_out) const noexcept;

    bool Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, const float *cur_steer_rad,
                 std::array<float, 4> &wheel_out, std::array<float, 4> &steer_out) const noexcept;

    /* 正解（兼作 Chassis<KinT> 静态多态接口）：由实测驱动角速度与舵角最小二乘反推底盘速度 (vx, vy, wz)。 */
    bool Forward(const std::array<float, 4> &wheel_rad_s, const float *steer_rad, float &vx_out,
                 float &vy_out, float &wz_out) const noexcept;

    bool Forward(const std::array<float, 4> &wheel_rad_s, const std::array<float, 4> &steer_rad,
                 float &vx_out, float &vy_out, float &wz_out) const noexcept;

    bool IsValid() const noexcept { return valid_; }
    const Config &GetConfig() const noexcept { return cfg_; }
    const std::array<std::array<float, 2>, 4> &WheelPos() const noexcept { return wheel_pos_; }

private:
    Config cfg_{};
    std::array<std::array<float, 2>, 4> wheel_pos_{}; /* 四轮相对旋转中心的 (rx, ry) [m] */
    bool valid_{false};
};

using SwerveWheel = SwerveKin::Wheel;

} // namespace jf
