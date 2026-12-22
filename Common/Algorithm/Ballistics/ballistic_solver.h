/**
 * @file ballistic_solver.h
 * @brief RoboMaster 空气阻力弹道迭代解算与陀螺目标装甲板选板器（SI 单位 [m]/[rad]/[s]）。
 */

#ifndef BALLISTIC_SOLVER_H
#define BALLISTIC_SOLVER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float bullet_speed_m_s; /* 弹丸初速 [m/s]（如 25.0） */
    float air_drag_k;       /* 空气阻力系数 k [1/m]（17mm 弹丸约 0.038） */
    float gravity_m_s2;     /* 重力加速度 [m/s^2]（0 时默认 9.81） */
    float system_delay_s;   /* 视觉链路+发弹机构总延迟 [s] */
    float z_bias_m;         /* 枪口相对云台旋转中心 Z 偏置 [m] */
    uint8_t max_iter;       /* 弹道迭代次数（0 时默认 15） */
} ballistic_cfg_t;

/* 旋转目标（小陀螺）状态观测输入。 */
typedef struct
{
    float xc_m;             /* 目标旋转中心 X [m] */
    float yc_m;             /* 目标旋转中心 Y [m] */
    float zc_m;             /* 装甲板高度 Z [m] */
    float vx_m_s;
    float vy_m_s;
    float vz_m_s;
    float yaw_rad;          /* 0 号装甲板当前朝向角 [rad] */
    float v_yaw_rad_s;      /* 旋转角速度 [rad/s] */
    float r1_m;             /* 偶数号装甲板半径 [m] */
    float r2_m;             /* 奇数号装甲板半径 [m]（对称车填 r1） */
    float dz_m;             /* 奇偶装甲板高度差 [m] */
    uint8_t armor_count;    /* 装甲板数量（2/3/4） */
} ballistic_target_t;

typedef struct
{
    float aim_x_m;
    float aim_y_m;
    float aim_z_m;
    float yaw_rad;          /* 解算后云台目标 Yaw [rad] */
    float pitch_rad;        /* 解算后云台目标 Pitch [rad]（向上为正） */
    float flight_time_s;    /* 弹丸飞行时间 [s] */
    uint8_t chosen_armor;   /* 选中装甲板编号 */
    bool valid;
} ballistic_solution_t;

/* 给定静态目标水平距离 horiz_dist_m 与高度差 target_z_m，迭代求解带空气阻力的仰角 pitch_rad 与飞行时间。 */
bool ballistic_solve_pitch(const ballistic_cfg_t *cfg, float horiz_dist_m, float target_z_m,
                           float *pitch_rad_out, float *flight_time_s_out);

/* 针对运动+旋转目标进行飞行时间外推与最优装甲板选板，输出云台目标角度。 */
bool ballistic_solve_target(const ballistic_cfg_t *cfg, const ballistic_target_t *target,
                            float cur_yaw_rad, ballistic_solution_t *out);


#ifdef __cplusplus
}
#endif

#endif
