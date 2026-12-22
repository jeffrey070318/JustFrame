/**
 * @file qekf.h
 * @brief 6 状态四元数扩展卡尔曼滤波（四元数 + 三轴陀螺零偏），带卡方检验抗线加速度干扰与多圈 Yaw 展开。
 */

#ifndef JF_QEKF_H
#define JF_QEKF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float q_quat;         /* 四元数过程噪声强度（默认 10.0） */
    float q_bias;         /* 陀螺零偏过程噪声强度（默认 0.001） */
    float r_accel;        /* 加速度计量测噪声方差（默认 1e6） */
    float lambda;         /* 零偏协方差渐消因子 (0, 1]（默认 0.9996） */
    float chi_square_th;  /* 卡方检验阈值（默认 1e-2） */
    float acc_lpf_tau_s;  /* 加速度低通时间常数 [s]（0 表示关闭） */
    float bias_limit_rad_s; /* 陀螺零偏幅值限幅 [rad/s]（默认 0.1） */
} qekf_cfg_t;

typedef struct
{
    qekf_cfg_t cfg;
    float q[4];           /* 单位四元数 {w, x, y, z} */
    float gyro_bias[3];   /* 在线估计陀螺零偏 [rad/s] */
    float p[6][6];        /* 6x6 误差协方差矩阵 */
    float acc_lpf[3];
    float euler_rad[3];   /* {roll, pitch, yaw} [rad] */
    float yaw_total_rad;  /* 连续多圈 Yaw [rad] */
    float last_yaw_rad;
    int32_t yaw_rounds;
    float chi_square;
    bool converged;
    bool accel_accepted;
    bool acc_lpf_init;
    bool initialized;
} qekf_t;

void qekf_default_cfg(qekf_cfg_t *cfg);
bool qekf_init(qekf_t *ekf, const qekf_cfg_t *cfg);
void qekf_reset(qekf_t *ekf);

/* 单步更新：gyro 单位 rad/s，accel 单位 m/s^2，dt_s 单位 s。 */
bool qekf_update(qekf_t *ekf, const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s);


#ifdef __cplusplus
}
#endif

#endif
