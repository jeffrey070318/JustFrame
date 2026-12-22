/**
 * @file differential.h
 * @brief 两轮差速底盘正逆运动学与 2D 航位推算（编码器 + IMU 航向角融合里程计）。
 */

#ifndef DIFFERENTIAL_H
#define DIFFERENTIAL_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float wheel_radius_m;  /* 车轮半径 [m]，须 > 0 */
    float track_width_m;   /* 左右轮距 B [m]，须 > 0 */
    float max_wheel_rad_s; /* 单轮最大角速度 [rad/s]（<= 0 不限幅） */
} diff_cfg_t;

typedef struct
{
    diff_cfg_t cfg;
    bool valid;
} diff_kin_t;

typedef struct
{
    float x_m;
    float y_m;
    float yaw_rad;
    float vx_m_s;
    float wz_rad_s;
} odometry_2d_t;

bool diff_kin_init(diff_kin_t *d, const diff_cfg_t *cfg);
bool diff_kin_inverse(const diff_kin_t *d, float vx_m_s, float wz_rad_s,
                      float *left_rad_s_out, float *right_rad_s_out, float *scale_out);
bool diff_kin_forward(const diff_kin_t *d, float left_rad_s, float right_rad_s,
                      float *vx_out, float *wz_out);

void odometry_2d_reset(odometry_2d_t *odom, float x_m, float y_m, float yaw_rad);

/* 使用左右轮角速度（及可选外部 IMU 航向角，use_ext_yaw=false 时按轮速积分航向）推进 2D 位姿。 */
bool odometry_2d_update(odometry_2d_t *odom, const diff_kin_t *d,
                        float left_rad_s, float right_rad_s,
                        bool use_ext_yaw, float ext_yaw_rad, float dt_s);

/* 计算当前位姿到目标点的直线距离 [m] 与最短有向航向误差 [rad]（[-pi, pi)）。 */
void odometry_2d_to_goal(const odometry_2d_t *odom, float goal_x_m, float goal_y_m,
                         float *dist_m_out, float *heading_err_rad_out);


#ifdef __cplusplus
}
#endif

#endif
