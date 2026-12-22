/**
 * @file lqr_eso_axis.h
 * @brief 单轴转台/云台复合控制器（LQR + LQI + 3 阶线性 ESO + 惯量/粘性/库仑摩擦前馈 + 三重限幅）。
 */

#ifndef LQR_ESO_AXIS_H
#define LQR_ESO_AXIS_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float k_pos;            /* LQR 位置反馈增益 [N·m/rad] */
    float k_vel;            /* LQR 速度反馈增益 [N·m/(rad/s)] */
    float k_int;            /* LQI 积分增益 [N·m/(rad·s)] */
    float int_limit_nm;     /* 积分项限幅 [N·m] */

    float inertia_kg_m2;    /* 转动惯量 J [kg·m^2]（须 > 0） */
    float viscous_b;        /* 粘性阻尼系数 B [N·m/(rad/s)] */
    float coulomb_nm;       /* 库仑摩擦幅值 [N·m] */
    float coulomb_vel_eps;  /* tanh 平滑速度阈值 [rad/s] */

    float eso_omega_o;      /* 3 阶线性 ESO 观测器带宽 [rad/s]（0 关闭 ESO） */
    float eso_dist_limit_nm;/* ESO 扰动补偿力矩限幅 [N·m] */

    float max_torque_nm;    /* 硬力矩限幅 [N·m] */
    float max_slew_nm_s;    /* 力矩斜率限幅 [N·m/s]（0 关闭） */
    bool angle_wrap;        /* true 时按 [-pi, pi) 最短角差计算位置误差 */
} lqr_eso_axis_cfg_t;

typedef struct
{
    lqr_eso_axis_cfg_t cfg;
    float z1_pos;
    float z2_vel;
    float z3_dist_acc; /* 扩张状态：总扰动加速度 [rad/s^2] */
    float integral_nm;
    float last_out_nm;
    bool initialized;
} lqr_eso_axis_t;

bool lqr_eso_axis_init(lqr_eso_axis_t *ctrl, const lqr_eso_axis_cfg_t *cfg);
void lqr_eso_axis_reset(lqr_eso_axis_t *ctrl, float pos_rad, float vel_rad_s);

/* 单步更新：rel_vel_rad_s 为电机相对滑环/底盘转速（用于精确摩擦前馈），输出目标力矩 [N·m]。 */
float lqr_eso_axis_step(lqr_eso_axis_t *ctrl,
                        float pos_ref_rad, float vel_ref_rad_s, float acc_ref_rad_s2,
                        float pos_meas_rad, float vel_meas_rad_s, float rel_vel_rad_s,
                        float dt_s);


#ifdef __cplusplus
}
#endif

#endif
