/**
 * @file omni4.hpp
 * @brief 四轮全向轮底盘正逆运动学与广义力分配（支持 X 型 45°、X 型径向对心、十字型）。
 *
 * 坐标系（右手系，SI 单位）：前 +X [m]、左 +Y [m]、上 +Z [m]，wz 俯视逆时针为正 [rad/s]。
 * 轮速与轮矩均定义在车轮输出轴（rad/s、N·m）；减速比与电机装配反转由电机驱动层处理。
 * 所有布局下，各轮正转均沿绕 +Z 逆时针切向（纯逆时针旋转时四轮角速度同正）。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf {

class Omni4Kin {
public:
    static constexpr uint8_t WHEEL_COUNT = 4u;
    static constexpr bool HAS_STEER = false;

    enum class Layout : uint8_t {
        X45 = 0u,     /* X 型四角固定 45° 安装 */
        XRadial = 1u, /* X 型轮轴严格指向几何中心（矩形底盘与 45° 安装旋转臂不同） */
        Plus = 2u,    /* 十字型（+ 型）安装 */
    };

    /* X 型四全向轮序索引：LF(+Lx, +Ly)、RF(+Lx, -Ly)、LB(-Lx, +Ly)、RB(-Lx, -Ly)。 */
    enum class XWheel : uint8_t {
        LF = 0u,
        RF = 1u,
        LB = 2u,
        RB = 3u,
    };

    /* 十字型四全向轮序索引：Front(+Lx, 0)、Left(0, +Ly)、Back(-Lx, 0)、Right(0, -Ly)。 */
    enum class PlusWheel : uint8_t {
        Front = 0u,
        Left = 1u,
        Back = 2u,
        Right = 3u,
    };

    struct Config {
        Layout layout{Layout::X45};
        float wheel_radius_m{0.0f};    /* 车轮半径 [m]，必须 > 0 */
        float half_wheelbase_m{0.0f};  /* 前后半轴距 Lx [m]，必须 > 0 */
        float half_track_m{0.0f};      /* 左右半轮距 Ly [m]，必须 > 0 */
        float center_offset_x_m{0.0f}; /* 旋转中心相对几何中心 X 偏移 [m] */
        float center_offset_y_m{0.0f}; /* 旋转中心相对几何中心 Y 偏移 [m] */
        float max_wheel_rad_s{0.0f};   /* 单轮最大输出轴角速度 [rad/s]（<= 0 不限幅） */
    };

    Omni4Kin() noexcept = default;

    /* 校验几何参数并预计算速度雅可比与最小二乘伪逆。 */
    bool Init(const Config &cfg) noexcept;

    /* 速度逆解：底盘速度 -> 四轮输出轴角速度 [rad/s]；超限时等比缩放并可选输出 scale_out ∈ (0, 1]。 */
    bool Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, std::array<float, 4> &wheel_rad_s,
                 float *scale_out = nullptr) const noexcept;

    /* Chassis<KinT> 静态多态逆解接口。 */
    bool Inverse(float vx_m_s, float vy_m_s, float wz_rad_s, const float *,
                 std::array<float, 4> &wheel_out, std::array<float, 4> &,
                 float &scale_out) const noexcept;

    /* 速度正解：四轮实测输出轴角速度 [rad/s] -> 最小二乘底盘速度估计。 */
    bool Forward(const std::array<float, 4> &wheel_rad_s, float &vx_m_s, float &vy_m_s,
                 float &wz_rad_s) const noexcept;

    /* Chassis<KinT> 静态多态正解接口。 */
    bool Forward(const std::array<float, 4> &wheel_rad_s, const float *, float &vx_m_s,
                 float &vy_m_s, float &wz_rad_s) const noexcept;

    /* 广义力分配：底盘期望 [Fx, Fy, Mz] -> 最小 L2 范数四轮输出轴力矩 [N·m]。 */
    bool ForceToTorque(float fx_n, float fy_n, float mz_nm,
                       std::array<float, 4> &wheel_torque_nm) const noexcept;

    /* 广义力合成：四轮输出轴力矩 [N·m] -> 底盘合成广义力 [Fx, Fy, Mz]。 */
    bool TorqueToForce(const std::array<float, 4> &wheel_torque_nm, float &fx_n, float &fy_n,
                       float &mz_nm) const noexcept;

    bool IsValid() const noexcept { return valid_; }
    const Config &GetConfig() const noexcept { return cfg_; }
    const std::array<std::array<float, 3>, 4> &Jacobian() const noexcept { return j_; }
    const std::array<std::array<float, 4>, 3> &JacobianPinv() const noexcept { return j_pinv_; }

private:
    bool BuildJacobian(const Config &cfg) noexcept;

    Config cfg_{};
    bool valid_{false};
    std::array<std::array<float, 3>, 4> j_{};      /* 速度雅可比 J：omega = J * [vx, vy, wz]^T */
    std::array<std::array<float, 4>, 3> j_pinv_{}; /* 最小二乘伪逆 J+：vel = J+ * omega，tau = (J+)^T * force */
};

using Omni4Layout = Omni4Kin::Layout;
using Omni4XWheel = Omni4Kin::XWheel;
using Omni4PlusWheel = Omni4Kin::PlusWheel;

} // namespace jf
