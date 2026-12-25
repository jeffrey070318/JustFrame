/**
 * @file lqr_eso_axis.hpp
 * @brief 单轴转台/云台复合控制器（LQR + LQI + 3 阶线性 ESO + 惯量/粘性/库仑摩擦前馈 + 三重限幅）。
 */

#pragma once

namespace jf {

struct LqrEsoAxisConfig {
    float k_pos{0.0f};             /* LQR 位置反馈增益 [N·m/rad] */
    float k_vel{0.0f};             /* LQR 速度反馈增益 [N·m/(rad/s)] */
    float k_int{0.0f};             /* LQI 积分增益 [N·m/(rad·s)] */
    float int_limit_nm{0.0f};      /* 积分项限幅 [N·m] */

    float inertia_kg_m2{0.0f};     /* 转动惯量 J [kg·m^2]（须 > 0） */
    float viscous_b{0.0f};         /* 粘性阻尼系数 B [N·m/(rad/s)] */
    float coulomb_nm{0.0f};        /* 库仑摩擦幅值 [N·m] */
    float coulomb_vel_eps{0.05f};  /* tanh 平滑速度阈值 [rad/s] */

    float eso_omega_o{0.0f};       /* 3 阶线性 ESO 观测器带宽 [rad/s]（0 关闭 ESO） */
    float eso_dist_limit_nm{0.0f}; /* ESO 扰动补偿力矩限幅 [N·m] */

    float max_torque_nm{0.0f};     /* 硬力矩限幅 [N·m]（须 > 0） */
    float max_slew_nm_s{0.0f};     /* 力矩斜率限幅 [N·m/s]（0 关闭） */
    bool angle_wrap{false};        /* true 时按 [-pi, pi) 最短角差计算位置误差 */
};

class LqrEsoAxis {
public:
    LqrEsoAxis() noexcept = default;

    bool Init(const LqrEsoAxisConfig &cfg) noexcept;
    void Reset(float pos_rad = 0.0f, float vel_rad_s = 0.0f) noexcept;

    /* 单步更新：rel_vel_rad_s 为电机相对滑环/底盘转速（用于精确摩擦前馈），输出目标力矩 [N·m]。 */
    float Step(float pos_ref_rad, float vel_ref_rad_s, float acc_ref_rad_s2,
               float pos_meas_rad, float vel_meas_rad_s, float rel_vel_rad_s,
               float dt_s) noexcept;

    float EstPos() const noexcept { return z1_pos_; }
    float EstVel() const noexcept { return z2_vel_; }
    float EstDistAcc() const noexcept { return z3_dist_acc_; }
    float LastOut() const noexcept { return last_out_nm_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    LqrEsoAxisConfig cfg_{};
    float z1_pos_{0.0f};
    float z2_vel_{0.0f};
    float z3_dist_acc_{0.0f};
    float integral_nm_{0.0f};
    float last_out_nm_{0.0f};
    bool initialized_{false};
};

} // namespace jf
