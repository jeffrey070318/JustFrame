/**
 * @file vqf.h
 * @brief 六轴 VQF（Versatile Quaternion-based Filter）纯 C 姿态解算与陀螺零偏估计接口。
 *
 * 坐标系：右手系，四元数顺序 [w, x, y, z]（机体系到世界系）；
 * 输入角速度单位 rad/s，加速度单位 m/s^2；
 * 输出 ZYX 欧拉角 euler_rad[3] = {roll, pitch, yaw} [rad] 及连续偏航 yaw_total_rad [rad]。
 */

#ifndef VQF_H
#define VQF_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef float vqf_real_t;
typedef double vqf_double_t;

/* VQF 可调参数；时间常数单位 s，角速度阈值单位 deg/s，加速度阈值单位 m/s^2。 */
typedef struct
{
    vqf_real_t tau_acc_s;
    bool motion_bias_est_enabled;
    bool rest_bias_est_enabled;
    vqf_real_t bias_sigma_init_dps;
    vqf_real_t bias_forgetting_time_s;
    vqf_real_t bias_clip_dps;
    vqf_real_t bias_sigma_motion_dps;
    vqf_real_t bias_vertical_forgetting_factor;
    vqf_real_t bias_sigma_rest_dps;
    vqf_real_t rest_min_time_s;
    vqf_real_t rest_filter_tau_s;
    vqf_real_t rest_th_gyr_dps;
    vqf_real_t rest_th_acc_mps2;
} vqf_params_t;

typedef struct
{
    vqf_params_t params;

    vqf_real_t gyr_ts_s;
    vqf_real_t acc_ts_s;
    vqf_double_t acc_lp_b[3];
    vqf_double_t acc_lp_a[2];
    vqf_real_t bias_p0;
    vqf_real_t bias_v;
    vqf_real_t bias_motion_w;
    vqf_real_t bias_vertical_w;
    vqf_real_t bias_rest_w;
    vqf_double_t rest_gyr_lp_b[3];
    vqf_double_t rest_gyr_lp_a[2];
    vqf_double_t rest_acc_lp_b[3];
    vqf_double_t rest_acc_lp_a[2];

    vqf_real_t gyr_quat[4];
    vqf_real_t acc_quat[4];
    bool initialized;
    bool rest_detected;
    bool yaw_initialized;
    vqf_real_t last_acc_lp[3];
    vqf_double_t acc_lp_state[6];
    vqf_real_t bias_rad_s[3];
    vqf_real_t bias_p[9];
    vqf_double_t motion_r_lp_state[18];
    vqf_double_t motion_bias_lp_state[4];
    vqf_real_t rest_last_sq_dev[2];
    vqf_real_t rest_time_s;
    vqf_real_t rest_last_gyr_lp[3];
    vqf_double_t rest_gyr_lp_state[6];
    vqf_real_t rest_last_acc_lp[3];
    vqf_double_t rest_acc_lp_state[6];

    /* 姿态解算输出（由 vqf_output 刷新）。 */
    float q[4];
    float euler_rad[3];     /* {roll, pitch, yaw}，单位 rad */
    int32_t yaw_laps;
    float last_yaw_rad;
    float yaw_total_rad;
    float r_mat[3][3];
} vqf_t;

vqf_params_t vqf_default_params(void);
bool vqf_init(vqf_t *f, float dt_s);
bool vqf_init_with_params(vqf_t *f, float dt_s, const vqf_params_t *params);
void vqf_reset(vqf_t *f);

/* 推进一拍六轴融合（gyro_rad_s 单位 rad/s，accel_m_s2 单位 m/s^2）。 */
void vqf_update(vqf_t *f, const float gyro_rad_s[3], const float accel_m_s2[3]);

/* 计算融合四元数、旋转矩阵、ZYX 欧拉角（rad）及连续偏航角（rad）。 */
void vqf_output(vqf_t *f);


#ifdef __cplusplus
}
#endif

#endif
