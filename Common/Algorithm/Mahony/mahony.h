/**
 * @file mahony.h
 * @brief 六轴 Mahony 互补姿态解算算法（纯 C 实现，零 HAL/CMSIS-DSP 依赖）。
 *
 * 坐标系：右手系，四元数顺序 [w, x, y, z]，输出 ZYX 欧拉角 euler_rad[3] = {roll, pitch, yaw} [rad]。
 */

#ifndef MAHONY_H
#define MAHONY_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float kp;
    float ki;
    float q[4];
    float err_int[3];
    float euler_rad[3]; /* {roll, pitch, yaw}，单位 rad */
    bool initialized;
} mahony_t;

void mahony_init(mahony_t *f, float kp, float ki);
void mahony_reset(mahony_t *f);

/* 输入角速度 gyro_rad_s [rad/s]、加速度 accel_m_s2 [m/s^2] 与采样周期 dt_s [s] 更新四元数与欧拉角。 */
bool mahony_update(mahony_t *f, const float gyro_rad_s[3], const float accel_m_s2[3], float dt_s);


#ifdef __cplusplus
}
#endif

#endif
