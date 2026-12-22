/**
 * @file swerve.h
 * @brief 四舵轮（Helm/Swerve）底盘正逆运动学：就近劣弧与驱动反转优化、旋转中心偏置、同比限速。
 *
 * 坐标系约定：+X 前，+Y 左，+Z 上（逆时针 wz 为正）；轮序 0=LF, 1=RF, 2=LB, 3=RB。
 */

#ifndef SWERVE_H
#define SWERVE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    SWERVE_LF = 0,
    SWERVE_RF = 1,
    SWERVE_LB = 2,
    SWERVE_RB = 3
} swerve_wheel_idx_t;

typedef struct
{
    float wheel_radius_m;    /* 驱动轮半径 [m]，须 > 0 */
    float half_wheelbase_m;  /* 前后半轴距 Lx [m]，须 > 0 */
    float half_track_m;      /* 左右半轮距 Ly [m]，须 > 0 */
    float center_offset_x_m; /* 旋转中心 X 偏移 [m] */
    float center_offset_y_m; /* 旋转中心 Y 偏移 [m] */
    float max_wheel_rad_s;   /* 单轮最大驱动角速度 [rad/s]（<= 0 不限幅） */
    float stop_speed_eps;    /* 速度极小时保持当前舵向角阈值 [m/s]（0 时默认 1e-3） */
} swerve_cfg_t;

typedef struct
{
    swerve_cfg_t cfg;
    float wheel_pos[4][2]; /* 四轮相对旋转中心的 (rx, ry) [m] */
    bool valid;
} swerve_t;

bool swerve_init(swerve_t *s, const swerve_cfg_t *cfg);

/* 逆解：输入目标底盘速度 (vx, vy, wz) 及当前四轮舵角 cur_steer_rad（允许为 NULL），
 * 输出优化后的舵向目标角 steer_rad_out[-pi, pi) 与驱动轮角速度 drive_rad_s_out [rad/s]。 */
bool swerve_inverse(const swerve_t *s, float vx_m_s, float vy_m_s, float wz_rad_s,
                    const float cur_steer_rad[4],
                    float steer_rad_out[4], float drive_rad_s_out[4], float *scale_out);

/* 正解：由实测四轮舵角与驱动角速度最小二乘反推底盘速度 (vx, vy, wz)。 */
bool swerve_forward(const swerve_t *s, const float steer_rad[4], const float drive_rad_s[4],
                    float *vx_out, float *vy_out, float *wz_out);


#ifdef __cplusplus
}
#endif

#endif
