/**
 * @file madgwick.h
 * @brief Madgwick 6 轴梯度下降四元数姿态融合算法（单参数 beta，零硬件依赖）。
 */

#ifndef MADGWICK_H
#define MADGWICK_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float beta;         /* 梯度下降步长增益（典型值 0.05 .. 0.2） */
    float q[4];         /* 单位四元数 {w, x, y, z} */
    float euler_rad[3]; /* {roll, pitch, yaw} [rad] */
    bool initialized;
} madgwick_t;

bool madgwick_init(madgwick_t *m, float beta);
void madgwick_reset(madgwick_t *m);
bool madgwick_update_imu(madgwick_t *m, const float gyro_rad_s[3],
                         const float accel_m_s2[3], float dt_s);


#ifdef __cplusplus
}
#endif

#endif
