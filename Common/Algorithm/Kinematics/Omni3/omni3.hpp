/**
 * @file omni3.hpp
 * @brief 三轮 120° 等距全向轮底盘正逆运动学与广义力分配。
 *
 * 坐标系（右手系，SI 单位）：前 +X [m]、左 +Y [m]、上 +Z [m]，wz 俯视逆时针为正 [rad/s]。
 * 轮速与轮矩均定义在车轮输出轴（rad/s、N·m）；减速比与电机装配反转由电机驱动层处理。
 * 三轮按 0 / 1 / 2 逆时针间隔 120° 布置于半径 R 圆周，0 号轮方位角为 wheel0_azimuth_rad，三轮正转均沿逆时针切向。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf {

class Omni3Kin {
public:
    static constexpr uint8_t WHEEL_COUNT = 3u;
    static constexpr bool HAS_STEER = false;

    struct Config {
        float wheel_radius_m{0.0f};     /* 车轮半径 [m]，必须 > 0 */
        float chassis_radius_m{0.0f};   /* 轮心到中心半径 R [m]，必须 > 0 */
        float wheel0_azimuth_rad{0.0f}; /* 0 号轮相对 +X 逆时针方位角 [rad]（0 表示 0 号轮在正前 +X） */
        float center_offset_x_m{0.0f};  /* 旋转中心相对几何中心 X 偏移 [m] */
        float center_offset_y_m{0.0f};  /* 旋转中心相对几何中心 Y 偏移 [m] */
        float max_wheel_rad_s{0.0f};    /* 单轮最大输出轴角速度 [rad/s]（<= 0 不限幅） */
    };

    Omni3Kin() noexcept = default;

    /* 校验几何参数并预计算 3x3 雅可比及其精确逆矩阵。 */
    bool Init(const Config &cfg) noexcept;

    /* 速度逆解：底盘速度 -> 三轮输出轴角速度 [rad/s]；超限时等比缩放并可选输出 scale_out ∈ (0, 1]。 */
    bool Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, std::array<float, 3> &wheel_rad_s,
                 float *scale_out = nullptr) const noexcept;

    /* Chassis<KinT> 静态多态逆解接口（第 4 槽位清零）。 */
    bool Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, const float *,
                 std::array<float, 4> &wheel_out, std::array<float, 4> &,
                 float &scale_out) const noexcept;

    /* 速度正解：三轮实测输出轴角速度 [rad/s] -> 底盘速度。 */
    bool Forward(const std::array<float, 3> &wheel_rad_s, float &vx_m_s, float &vy_m_s,
                 float &wz_rad_s) const noexcept;

    /* Chassis<KinT> 静态多态正解接口（仅使用前 3 轮）。 */
    bool Forward(const std::array<float, 4> &wheel_rad_s, const float *, float &vx_m_s,
                 float &vy_m_s, float &wz_rad_s) const noexcept;

    /* 广义力分配：底盘期望 [Fx, Fy, Mz] -> 三轮输出轴力矩 [N·m]。 */
    bool ForceToTorque(float fx_n, float fy_n, float mz_nm,
                       std::array<float, 3> &wheel_torque_nm) const noexcept;
    bool ForceToTorque(float fx_n, float fy_n, float mz_nm,
                       std::array<float, 4> &wheel_torque_nm) const noexcept;

    /* 广义力合成：三轮输出轴力矩 [N·m] -> 底盘合成广义力 [Fx, Fy, Mz]。 */
    bool TorqueToForce(const std::array<float, 3> &wheel_torque_nm, float &fx_n, float &fy_n,
                       float &mz_nm) const noexcept;

    bool IsValid() const noexcept { return valid_; }
    const Config &GetConfig() const noexcept { return cfg_; }
    const std::array<std::array<float, 3>, 3> &Jacobian() const noexcept { return j_; }
    const std::array<std::array<float, 3>, 3> &JacobianInv() const noexcept { return j_inv_; }

private:
    Config cfg_{};
    bool valid_{false};
    std::array<std::array<float, 3>, 3> j_{};     /* 速度雅可比 J：omega = J * [vx, vy, wz]^T */
    std::array<std::array<float, 3>, 3> j_inv_{}; /* 精确逆矩阵 J^-1：vel = J^-1 * omega，tau = (J^-1)^T * force */
};

} // namespace jf
