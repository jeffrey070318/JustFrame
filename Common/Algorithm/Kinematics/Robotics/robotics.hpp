/**
 * @file robotics.hpp
 * @brief 通用 N 轴（<= 6）串联机械臂标准 DH 正运动学、几何雅可比、阻尼最小二乘逆解与重力补偿。
 *
 * 坐标系约定：标准 DH 右手系，长度单位 [m]、角度 [rad]、质量 [kg]、重力加速度 [m/s^2]、力矩 [N·m]。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf {

inline constexpr uint8_t kRoboticsMaxDof = 6u;

class RoboticsArm {
public:
    static constexpr uint8_t kMaxDof = kRoboticsMaxDof;

    struct JointDh {
        float a_m{0.0f};                     /* 连杆长度 a_i [m] */
        float alpha_rad{0.0f};               /* 连杆扭角 alpha_i [rad] */
        float d_m{0.0f};                     /* 连杆偏置 d_i [m] */
        float theta0_rad{0.0f};              /* 关节零位偏置 [rad] */
        float q_min_rad{0.0f};               /* 关节下限 [rad] */
        float q_max_rad{0.0f};               /* 关节上限 [rad]（min == max 表示不限幅） */
        float mass_kg{0.0f};                 /* 连杆质量 [kg]（用于静力学重力补偿） */
        std::array<float, 3> com_local{};    /* 连杆质心在本连杆坐标系下的位置 [m] */
    };

    struct Pose {
        std::array<std::array<float, 4>, 4> t{}; /* 末端齐次变换矩阵 T_0_N（行优先） */
        std::array<float, 3> pos{};              /* 末端位置 [m] */
    };

    using JacobianMatrix = std::array<std::array<float, kMaxDof>, 6>;

    RoboticsArm() noexcept = default;

    /* 初始化 N 轴机械臂；gravity_world 为空时默认 {0, 0, -9.81} [m/s^2]。 */
    bool Init(uint8_t dof, const JointDh *joints,
              const float *gravity_world = nullptr) noexcept;
    bool Init(uint8_t dof, const JointDh *joints,
              const std::array<float, 3> &gravity_world) noexcept;

    /* 标准 DH 正运动学：输入关节角 q_rad[dof] [rad]，输出末端位姿。 */
    bool ForwardKinematics(const float *q_rad, Pose &pose_out) const noexcept;

    /* 计算 6xDOF 几何雅可比矩阵（前 3 行线速度，后 3 行角速度）。 */
    bool Jacobian(const float *q_rad, JacobianMatrix &jac_out) const noexcept;

    /* 位置级阻尼最小二乘数值逆解（跟踪目标位置 target_pos），迭代至误差 <= pos_tol_m。 */
    bool InverseKinematicsPos(const std::array<float, 3> &target_pos, const float *q_init_rad,
                              float damping, float pos_tol_m, uint16_t max_iter,
                              float *q_out_rad) const noexcept;

    /* 基于虚功原理计算各关节静态重力补偿力矩 tau_g = sum(J_com_i^T * (-m_i * g)) [N·m]。 */
    bool GravityTorque(const float *q_rad, float *tau_out_nm) const noexcept;

    bool IsValid() const noexcept { return valid_; }
    uint8_t Dof() const noexcept { return dof_; }
    const std::array<float, 3> &GravityWorld() const noexcept { return gravity_world_; }
    const JointDh &Joint(uint8_t index) const noexcept { return joints_[index]; }

private:
    uint8_t dof_{0u};
    std::array<JointDh, kMaxDof> joints_{};
    std::array<float, 3> gravity_world_{0.0f, 0.0f, -9.81f};
    bool valid_{false};
};

} // namespace jf
