/**
 * @file chassis_control.h
 * @brief 硬件无关轮式底盘通用控制编排模块：串联运动学、跟随航向闭环、非对称速度斜坡与小陀螺能量降速。
 *
 * 坐标系约定（右手系，SI 单位）：+X 前、+Y 左、+Z 上，wz 俯视逆时针为正 [rad/s]。
 * 轮速输出定义在车轮输出轴 [rad/s]，舵向角定义在 [-pi, pi) [rad]，不绑定具体电机驱动。
 */

#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include <stdbool.h>
#include <stdint.h>
#include "differential.h"
#include "math_utils.h"
#include "mecanum.h"
#include "omni3.h"
#include "omni4.h"
#include "pid.h"
#include "swerve.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CHASSIS_MAX_WHEELS 4u

typedef enum
{
    CHASSIS_KIN_OMNI4 = 0u,
    CHASSIS_KIN_OMNI3,
    CHASSIS_KIN_MECANUM,
    CHASSIS_KIN_SWERVE,
    CHASSIS_KIN_DIFFERENTIAL
} chassis_kin_type_t;

typedef enum
{
    CHASSIS_MODE_RELAX = 0u,   /* 卸力：清零轮速输出并重置斜坡与跟随 PID */
    CHASSIS_MODE_INDEPENDENT,  /* 底盘系独立控制：直接使用 (vx, vy, wz) */
    CHASSIS_MODE_FOLLOW,       /* 底盘跟随云台：云台系投影 + 航向角闭环跟随 */
    CHASSIS_MODE_SPIN          /* 小陀螺：云台系相位超前投影 + 能量/平移耦合动态转速 */
} chassis_mode_t;

typedef struct
{
    chassis_kin_type_t kin_type;
    union
    {
        omni4_cfg_t omni4;
        omni3_cfg_t omni3;
        mecanum_cfg_t mecanum;
        swerve_cfg_t swerve;
        diff_cfg_t diff;
    } kin;

    /* 速度与加减速限幅（<= 0 表示不限制） */
    float max_vx_m_s;
    float max_vy_m_s;
    float max_wz_rad_s;
    float accel_xy_m_s2;       /* 平面平移加速斜坡 [m/s^2] */
    float decel_xy_m_s2;       /* 平面平移减速斜坡 [m/s^2]（0 时沿用 accel_xy_m_s2） */
    float accel_wz_rad_s2;     /* 旋转加速斜坡 [rad/s^2] */
    float decel_wz_rad_s2;     /* 旋转减速斜坡 [rad/s^2]（0 时沿用 accel_wz_rad_s2） */

    /* 底盘跟随与小陀螺参数 */
    pid_cfg_t follow_pid;      /* 底盘跟随角 PID（输入 rad 误差，输出 wz [rad/s]） */
    float follow_offset_rad;   /* 跟随目标偏移角 [rad]（如 45° 斜对敌填 pi/4） */
    bool follow_bidirectional; /* 允许车尾就近跟随（误差 > 90° 时翻转 180° 避免大角度甩尾） */
    float spin_wz_rad_s;       /* 小陀螺基准角速度幅值 [rad/s]（> 0） */
    float spin_phase_lead_s;   /* 小陀螺投影相位超前补偿时间 [s]（典型 0.02 .. 0.08） */
    float spin_trans_decay;    /* 平移耦合降速系数 [0 .. 0.9]：满平移时陀螺转速衰减比例 */
    float spin_buf_low_j;      /* 缓冲能量联动降速下限 [J]（如 30 J） */
    float spin_buf_high_j;     /* 缓冲能量联动满速上限 [J]（如 60 J，须 > low 才启用） */
    float spin_buf_min_scale;  /* 能量触底时陀螺转速最小保留比例 [0 .. 1] */
} chassis_ctrl_cfg_t;

typedef struct
{
    chassis_mode_t mode;
    float vx_cmd_m_s;          /* 目标前向速度 [m/s]（INDEPENDENT 为底盘系，FOLLOW/SPIN 为云台系） */
    float vy_cmd_m_s;          /* 目标左向速度 [m/s]（差速底盘忽略） */
    float wz_cmd_rad_s;        /* 目标逆时针角速度 [rad/s]（仅 INDEPENDENT 生效） */
    float gimbal_yaw_rad;      /* 云台相对底盘偏角 [rad]（云台朝底盘左侧时为正） */
    float chassis_wz_meas;     /* 实测底盘逆时针角速度 [rad/s]（用于小陀螺超前补偿） */
    int8_t spin_dir;           /* 小陀螺方向：>= 0 逆时针（+），< 0 顺时针（-） */
    bool buffer_energy_valid;  /* 裁判缓冲能量是否有效 */
    float buffer_energy_j;     /* 当前底盘缓冲能量 [J] */
    bool has_steer_meas;       /* 舵轮是否提供当前实测舵角 */
    float steer_meas_rad[4];   /* 舵轮实测舵向角 [rad]（仅 SWERVE 使用） */
} chassis_ctrl_in_t;

typedef struct
{
    chassis_mode_t mode;
    uint8_t wheel_count;
    float vx_body_ref_m_s;                 /* 最终底盘系前向目标速度 [m/s] */
    float vy_body_ref_m_s;                 /* 最终底盘系左向目标速度 [m/s] */
    float wz_body_ref_rad_s;               /* 最终底盘系逆时针角速度 [rad/s] */
    float wheel_rad_s[CHASSIS_MAX_WHEELS]; /* 各轮目标输出轴角速度 [rad/s] */
    float steer_rad[CHASSIS_MAX_WHEELS];   /* 舵向目标角 [-pi, pi) [rad]（仅 SWERVE 有效） */
    float kin_scale;                       /* 运动学同比限速缩放因子 (0, 1] */
    bool relaxed;
} chassis_ctrl_out_t;

typedef struct
{
    chassis_ctrl_cfg_t cfg;
    union
    {
        omni4_t omni4;
        omni3_t omni3;
        mecanum_t mecanum;
        swerve_t swerve;
        diff_kin_t diff;
    } kin;
    uint8_t wheel_count;
    pid_t follow_pid;
    bool has_follow_pid;
    math_asym_ramp_t ramp_vx;
    math_asym_ramp_t ramp_vy;
    math_asym_ramp_t ramp_wz;
    chassis_mode_t last_mode;
    bool initialized;
} chassis_ctrl_t;

bool chassis_ctrl_init(chassis_ctrl_t *ch, const chassis_ctrl_cfg_t *cfg);
void chassis_ctrl_reset(chassis_ctrl_t *ch);

/* 执行一拍底盘控制编排；参数或 dt_s 非法返回 false。 */
bool chassis_ctrl_step(chassis_ctrl_t *ch, const chassis_ctrl_in_t *in, float dt_s,
                       chassis_ctrl_out_t *out);

/* 统一底盘速度正解（供里程计与状态估计器使用）；SWERVE 时须传入 steer_rad。 */
bool chassis_ctrl_forward(const chassis_ctrl_t *ch, const float wheel_rad_s[CHASSIS_MAX_WHEELS],
                          const float steer_rad[CHASSIS_MAX_WHEELS],
                          float *vx_out, float *vy_out, float *wz_out);

#ifdef __cplusplus
}
#endif

#endif
