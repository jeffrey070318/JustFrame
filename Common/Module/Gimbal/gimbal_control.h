/**
 * @file gimbal_control.h
 * @brief 硬件无关云台控制编排模块：支持标准单 Yaw 双轴与大小 Yaw 串联三轴构型。
 *
 * 坐标系约定（右手系，SI 单位）：所有角量单位 [rad]，角速度 [rad/s]，角加速度 [rad/s^2]；
 * 大小 Yaw、IMU 航向与底盘自旋 wz 须保持同号（俯视逆时针为正）。
 * 大小 Yaw 串联关系：底盘 -> 大 Yaw -> 小 Yaw（IMU 所在） -> Pitch。
 */

#ifndef GIMBAL_CONTROL_H
#define GIMBAL_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "pid.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    GIMBAL_YAW_SINGLE = 0u, /* 标准单 Yaw + Pitch 双轴构型（零值默认） */
    GIMBAL_YAW_DUAL         /* 大小 Yaw 串联三轴构型（yaw_* 对应小 Yaw，big_yaw_* 对应大 Yaw） */
} gimbal_yaw_type_t;

typedef enum
{
    GIMBAL_MODE_RELAX = 0u, /* 卸力：输出清零并跟踪当前角防重新使能甩头 */
    GIMBAL_MODE_IMU,        /* 惯性系闭环（IMU 离线时自动降级为 ENCODER） */
    GIMBAL_MODE_ENCODER,    /* 机体系编码器闭环（云台归中/纯机械限位模式） */
    GIMBAL_MODE_AUTO_AIM    /* 视觉自瞄模式：绝对目标 + 目标角速度/角加速度前馈 */
} gimbal_mode_t;

typedef enum
{
    GIMBAL_BIG_YAW_FOLLOW_SMALL = 0u, /* 大 Yaw 跟随小 Yaw 归中；ENCODER 降级时大 Yaw 接管 360°、小 Yaw 回中 */
    GIMBAL_BIG_YAW_INDEPENDENT,       /* 大 Yaw 独立闭环跟踪 big_yaw_target_rad，小 Yaw 在限位内独立瞄准 */
    GIMBAL_BIG_YAW_LOCK_CHASSIS       /* 大 Yaw 相对底盘锁角（编码器系跟踪 big_yaw_target_rad） */
} gimbal_big_yaw_mode_t;

typedef struct
{
    /* 云台构型选择（零初始化默认单 Yaw 双轴） */
    gimbal_yaw_type_t yaw_type;

    /* 主轴（双 Yaw 时为小 Yaw）与 Pitch 角度外环、角速度内环 PID（Yaw 外环自动补齐 2*pi 环绕） */
    pid_cfg_t yaw_angle_pid;
    pid_cfg_t yaw_vel_pid;
    pid_cfg_t pitch_angle_pid;
    pid_cfg_t pitch_vel_pid;

    /* 机体系（编码器系）Pitch 机械限位 [rad]（pitch_max_rad > pitch_min_rad 时生效） */
    float pitch_min_rad;
    float pitch_max_rad;

    /* 主轴与 Pitch 物理前馈参数（填 0 关闭） */
    float pitch_gravity_nm;         /* 重力矩系数：tau_g = pitch_gravity_nm * cos(pitch + offset) [N·m] */
    float pitch_gravity_offset_rad; /* 重心相对水平面的机械偏置角 [rad] */
    float yaw_inertia_kg_m2;        /* Yaw/小 Yaw 惯量前馈系数 [kg·m^2] */
    float pitch_inertia_kg_m2;      /* Pitch 惯量前馈系数 [kg·m^2] */
    float yaw_damping_nm_s;         /* Yaw/小 Yaw 粘性阻尼前馈 [N·m·s/rad] */
    float pitch_damping_nm_s;       /* Pitch 粘性阻尼前馈 [N·m·s/rad] */

    /* 主轴与 Pitch 输出限幅（<= 0 不额外限幅，单位与内环 PID 输出一致） */
    float yaw_max_out;
    float pitch_max_out;

    /* 大小 Yaw 专属配置（仅 yaw_type == GIMBAL_YAW_DUAL 生效，单 Yaw 保持全 0） */
    pid_cfg_t big_yaw_angle_pid;     /* 大 Yaw 外环 PID（自动补齐 2*pi 环绕；支持 PID_GAIN_TABLE 增益调度） */
    pid_cfg_t big_yaw_vel_pid;       /* 大 Yaw 可选内环速度 PID（全 0 跳过，适用于 MIT 速度模式电机） */
    float small_yaw_zero_rad;        /* 小 Yaw 相对大 Yaw 机械零点编码器角 [rad]（已归零输入填 0） */
    float small_yaw_min_rad;         /* 小 Yaw 相对零点最小机械限位 [rad]（max > min 时生效） */
    float small_yaw_max_rad;         /* 小 Yaw 相对零点最大机械限位 [rad] */
    float big_yaw_follow_offset_rad; /* FOLLOW_SMALL 模式下小 Yaw 期望归中偏置角 [rad] */
    float big_yaw_chassis_wz_ff_gain;/* 大 Yaw 抵消底盘自旋 wz 的前馈系数（同号系典型值 1.0） */
    float big_to_small_vel_ff_gain;  /* 大 Yaw 世界角速度 -> 小 Yaw 速度环解耦前馈系数（同号系通常为负） */
    float big_to_small_torque_ff_gain;/* 大 Yaw 实测力矩 -> 小 Yaw 内环输出解耦前馈系数 */
    float small_to_big_vel_ff_gain;  /* 小 Yaw 外环角速度需求 -> 大 Yaw 外环前馈系数（同号系通常为正） */
    float big_yaw_inertia_kg_m2;     /* 大 Yaw 惯量前馈系数 [kg·m^2] */
    float big_yaw_damping_nm_s;      /* 大 Yaw 粘性阻尼前馈 [N·m·s/rad] */
    float big_yaw_max_vel_rad_s;     /* 大 Yaw 电机目标角速度限幅 [rad/s]（<= 0 不限） */
    float big_yaw_max_out;           /* 大 Yaw 内环输出限幅（<= 0 不限） */
} gimbal_ctrl_cfg_t;

typedef struct
{
    gimbal_mode_t mode;
    bool use_delta_target;    /* true 时将 yaw/pitch_target 视作本拍增量累加；false 时视作绝对角 [rad] */
    float yaw_target_rad;     /* 目标偏航角或本拍增量 [rad] */
    float pitch_target_rad;   /* 目标俯仰角或本拍增量 [rad] */
    float yaw_vel_ff_rad_s;   /* 期望偏航角速度前馈 [rad/s] */
    float pitch_vel_ff_rad_s; /* 期望俯仰角速度前馈 [rad/s] */
    float yaw_acc_ff_rad_s2;  /* 期望偏航角加速度前馈 [rad/s^2] */
    float pitch_acc_ff_rad_s2;

    /* 反馈量（与输出同号：角 [rad]，角速度 [rad/s]） */
    bool imu_valid;
    float yaw_imu_rad;
    float pitch_imu_rad;
    float yaw_gyro_rad_s;
    float pitch_gyro_rad_s;
    float yaw_enc_rad;        /* 单 Yaw 为相对底盘角，双 Yaw 为小 Yaw 相对大 Yaw 编码器角 [rad] */
    float pitch_enc_rad;      /* 机体系相对俯仰角 [rad]（用于坡道惯性限位映射与降级闭环） */
    float yaw_enc_vel_rad_s;
    float pitch_enc_vel_rad_s;

    /* 大小 Yaw 专属输入（仅 GIMBAL_YAW_DUAL 生效） */
    gimbal_big_yaw_mode_t big_yaw_mode;
    bool big_yaw_use_delta;       /* INDEPENDENT 模式下为 true 时将 big_yaw_target_rad 视作增量 */
    float big_yaw_target_rad;     /* INDEPENDENT（世界/编码器系）或 LOCK_CHASSIS（底盘系）目标角 [rad] */
    float big_yaw_vel_ff_rad_s;   /* INDEPENDENT 模式大 Yaw 期望角速度前馈 [rad/s] */
    float big_yaw_acc_ff_rad_s2;  /* 大 Yaw 期望角加速度前馈 [rad/s^2] */
    float big_yaw_enc_rad;        /* 大 Yaw 相对底盘编码器角 [rad] */
    float big_yaw_enc_vel_rad_s;  /* 大 Yaw 相对底盘实测角速度 [rad/s] */
    float big_yaw_torque_meas;    /* 大 Yaw 实测力矩/电流（供大->小力矩解耦前馈） */
    float chassis_wz_rad_s;       /* 底盘世界系实测自旋角速度 [rad/s]（与 Yaw 同号） */
} gimbal_ctrl_in_t;

typedef struct
{
    gimbal_mode_t active_mode;
    bool imu_fallback;          /* 请求 IMU/AUTO_AIM 但 IMU 离线时置 true */
    float yaw_ref_rad;
    float pitch_ref_rad;
    float yaw_vel_ref_rad_s;
    float pitch_vel_ref_rad_s;
    float yaw_out;
    float pitch_out;
    float pitch_min_active_rad; /* 当前控制坐标系下生效的 Pitch 下限 [rad] */
    float pitch_max_active_rad; /* 当前控制坐标系下生效的 Pitch 上限 [rad] */

    /* 大小 Yaw 专属输出（单 Yaw 模式下均为 0/false） */
    float big_yaw_world_rad;     /* 合成大 Yaw 朝向角 [rad]（IMU 模式为世界系，ENCODER 模式为底盘系） */
    float small_yaw_rel_rad;     /* 小 Yaw 相对大 Yaw 零点偏角 [-pi, pi) [rad] */
    float big_yaw_ref_rad;       /* 大 Yaw 当前有效目标角 [rad] */
    float big_yaw_vel_ref_rad_s; /* 大 Yaw 电机目标角速度 [rad/s]（可直接用于 MIT 速度模式） */
    float big_yaw_out;           /* 大 Yaw 内环力矩/电流输出（未配内环 PID 时仅含物理前馈） */
    bool small_yaw_limited;      /* 本拍小 Yaw 是否触发软限位或单侧防撞保护 */
} gimbal_ctrl_out_t;

typedef struct
{
    gimbal_ctrl_cfg_t cfg;
    pid_t yaw_angle_pid;
    pid_t yaw_vel_pid;
    pid_t pitch_angle_pid;
    pid_t pitch_vel_pid;
    pid_t big_yaw_angle_pid;
    pid_t big_yaw_vel_pid;
    bool has_big_yaw_vel_pid;
    float yaw_ref_rad;
    float pitch_ref_rad;
    float big_yaw_ref_rad;
    gimbal_mode_t last_active_mode;
    gimbal_big_yaw_mode_t last_big_yaw_mode;
    bool initialized;
} gimbal_ctrl_t;

bool gimbal_ctrl_init(gimbal_ctrl_t *g, const gimbal_ctrl_cfg_t *cfg);
void gimbal_ctrl_reset(gimbal_ctrl_t *g, float yaw_rad, float pitch_rad);
bool gimbal_ctrl_step(gimbal_ctrl_t *g, const gimbal_ctrl_in_t *in, float dt_s,
                      gimbal_ctrl_out_t *out);

#ifdef __cplusplus
}
#endif

#endif
