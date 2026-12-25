/**
 * @file differential.hpp
 * @brief 两轮差速底盘正逆运动学与 2D 航位推算（编码器 + IMU 航向角融合里程计）。
 *
 * 坐标系（右手系，SI 单位）：前 +X [m]、左 +Y [m]、上 +Z [m]，wz 俯视逆时针为正 [rad/s]。
 * 轮序 0=左轮，1=右轮；两轮正转均驱动底盘向 +X 前进。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf {

class DifferentialKin {
public:
    static constexpr uint8_t WHEEL_COUNT = 2u;
    static constexpr bool HAS_STEER = false;

    struct Config {
        float wheel_radius_m{0.0f};  /* 车轮半径 [m]，须 > 0 */
        float track_width_m{0.0f};   /* 左右轮距 B [m]，须 > 0 */
        float max_wheel_rad_s{0.0f}; /* 单轮最大角速度 [rad/s]（<= 0 不限幅） */
    };

    DifferentialKin() noexcept = default;

    bool Init(const Config &cfg) noexcept;

    /* 速度逆解：底盘 (vx, wz) -> 左右轮角速度 [rad/s]；超限时等比缩放并可选输出 scale_out ∈ (0, 1]。 */
    bool Inverse(float vx_m_s, float wz_rad_s, float &left_rad_s_out, float &right_rad_s_out,
                 float *scale_out = nullptr) const noexcept;

    /* Chassis<KinT> 静态多态逆解接口。 */
    bool Inverse(float vx_m_s, float, float wz_rad_s, const float *,
                 std::array<float, 4> &wheel_out, std::array<float, 4> &,
                 float &scale_out) const noexcept;

    /* 速度正解：左右轮角速度 [rad/s] -> 底盘 (vx, wz)。 */
    bool Forward(float left_rad_s, float right_rad_s, float &vx_out, float &wz_out) const noexcept;

    /* Chassis<KinT> 静态多态正解接口（vy_out 恒为 0）。 */
    bool Forward(const std::array<float, 4> &wheel_rad_s, const float *, float &vx_out,
                 float &vy_out, float &wz_out) const noexcept;

    bool IsValid() const noexcept { return valid_; }
    const Config &GetConfig() const noexcept { return cfg_; }

private:
    Config cfg_{};
    bool valid_{false};
};

class Odometry2D {
public:
    struct Pose {
        float x_m{0.0f};
        float y_m{0.0f};
        float yaw_rad{0.0f};
        float vx_m_s{0.0f};
        float wz_rad_s{0.0f};
    };

    Odometry2D() noexcept = default;

    void Reset(float x_m = 0.0f, float y_m = 0.0f, float yaw_rad = 0.0f) noexcept;

    /* 由左右轮角速度（及可选外部 IMU 航向角，use_ext_yaw=false 时按轮速积分航向）推进 2D 位姿。 */
    bool Update(const DifferentialKin &kin, float left_rad_s, float right_rad_s, bool use_ext_yaw,
                float ext_yaw_rad, float dt_s) noexcept;

    /* 计算当前位姿到目标点的直线距离 [m] 与最短有向航向误差 [rad]（[-pi, pi)）。 */
    void ToGoal(float goal_x_m, float goal_y_m, float *dist_m_out,
                float *heading_err_rad_out) const noexcept;
    void ToGoal(float goal_x_m, float goal_y_m, float &dist_m_out,
                float &heading_err_rad_out) const noexcept;

    const Pose &GetPose() const noexcept { return pose_; }
    float X() const noexcept { return pose_.x_m; }
    float Y() const noexcept { return pose_.y_m; }
    float Yaw() const noexcept { return pose_.yaw_rad; }
    float Vx() const noexcept { return pose_.vx_m_s; }
    float Wz() const noexcept { return pose_.wz_rad_s; }

private:
    Pose pose_{};
};

} // namespace jf
