/**
 * @file robotics.h
 * @brief 通用 N 轴（<= 6）串联机械臂标准 DH 正运动学、几何雅可比、阻尼最小二乘逆解与重力补偿。
 */

#ifndef JF_ROBOTICS_H
#define JF_ROBOTICS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ROBOTICS_MAX_DOF 6u

typedef struct
{
    float a_m;       /* 连杆长度 a_i [m] */
    float alpha_rad; /* 连杆扭角 alpha_i [rad] */
    float d_m;       /* 连杆偏置 d_i [m] */
    float theta0_rad;/* 关节零位偏置 [rad] */
    float q_min_rad; /* 关节下限 [rad] */
    float q_max_rad; /* 关节上限 [rad]（min == max 表示不限幅） */
    float mass_kg;   /* 连杆质量 [kg]（用于静力学重力补偿） */
    float com_local[3]; /* 连杆质心在本连杆坐标系下的位置 [m] */
} robotics_joint_dh_t;

typedef struct
{
    uint8_t dof;
    robotics_joint_dh_t joints[ROBOTICS_MAX_DOF];
    float gravity_world[3]; /* 世界系重力加速度向量，默认 {0, 0, -9.81} [m/s^2] */
    bool valid;
} robotics_arm_t;

typedef struct
{
    float t[4][4]; /* 末端齐次变换矩阵 T_0_N（行优先） */
    float pos[3];  /* 末端位置 [m] */
} robotics_pose_t;

bool robotics_arm_init(robotics_arm_t *arm, uint8_t dof,
                       const robotics_joint_dh_t *joints, const float gravity_world[3]);

/* 标准 DH 正运动学：输入关节角 q[dof] [rad]，输出末端位姿。 */
bool robotics_fk(const robotics_arm_t *arm, const float *q_rad, robotics_pose_t *pose_out);

/* 计算 6xDOF 几何雅可比矩阵（前 3 行线速度，后 3 行角速度）。 */
bool robotics_jacobian(const robotics_arm_t *arm, const float *q_rad,
                       float jac_out[6][ROBOTICS_MAX_DOF]);

/* 位置级阻尼最小二乘数值逆解（仅跟踪目标位置 target_pos[3]），迭代至误差 < pos_tol_m。 */
bool robotics_ik_pos(const robotics_arm_t *arm, const float target_pos[3],
                     const float *q_init_rad, float damping, float pos_tol_m,
                     uint16_t max_iter, float *q_out_rad);

/* 基于虚功原理计算各关节静态重力补偿力矩 tau_g = sum(J_com_i^T * (-m_i * g)) [N·m]。 */
bool robotics_gravity_torque(const robotics_arm_t *arm, const float *q_rad, float *tau_out_nm);


#ifdef __cplusplus
}
#endif

#endif
