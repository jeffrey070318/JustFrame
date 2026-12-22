/**
 * @file imu_sample.h
 * @brief 跨型号统一 IMU 样本契约结构体（全部采用 SI 单位：m/s^2、rad/s、rad、℃）。
 */

#ifndef IMU_SAMPLE_H
#define IMU_SAMPLE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float euler_rad[3]; /* {roll, pitch, yaw} */
    float quat[4];      /* {w, x, y, z} */
    float temp_c;
    uint64_t timestamp_us;
    bool has_attitude;
    bool valid;
} imu_sample_t;


#ifdef __cplusplus
}
#endif

#endif
