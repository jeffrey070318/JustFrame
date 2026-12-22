/**
 * @file xr_imu.h
 * @brief XRobot IMU 经典 CAN 驱动（每帧 8 字节承载三路 21 bit 小端无符号线性编码）。
 *
 * 输出全部统一为传感器自身坐标系下的 SI 国际单位：
 * euler_rad[3] = {roll, pitch, yaw} (rad)，gyro_rad_s[3] = {gx, gy, gz} (rad/s)。
 */

#ifndef XR_IMU_H
#define XR_IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 默认标准 CAN ID 映射（基址 0x30）：加速度与四元数偏移预留，当前解析角速度与欧拉角。 */
#define XR_IMU_DEFAULT_BASE_ID   0x30u
#define XR_IMU_DEFAULT_ACCEL_ID  (XR_IMU_DEFAULT_BASE_ID + 0u)
#define XR_IMU_DEFAULT_GYRO_ID   (XR_IMU_DEFAULT_BASE_ID + 1u)
#define XR_IMU_DEFAULT_EULER_ID  (XR_IMU_DEFAULT_BASE_ID + 3u)
#define XR_IMU_DEFAULT_QUAT_ID   (XR_IMU_DEFAULT_BASE_ID + 4u)

/* 角速度满量程 ±2000 deg/s，欧拉角满量程 ±pi rad。 */
#define XR_IMU_GYRO_MAX_DEG_S    2000.0f

typedef enum
{
    XR_IMU_FRAME_NONE  = 0u,
    XR_IMU_FRAME_GYRO  = 1u,
    XR_IMU_FRAME_EULER = 2u
} xr_imu_frame_t;

typedef struct
{
    float euler_rad[3];     /* {roll, pitch, yaw}，单位 rad */
    float gyro_rad_s[3];    /* {gx, gy, gz}，单位 rad/s */
    uint32_t gyro_rx_count;
    uint32_t euler_rx_count;
    uint32_t rx_count;
    uint32_t gyro_rx_ms;    /* 最近一次角速度帧接收时间，单位 ms */
    uint32_t euler_rx_ms;   /* 最近一次欧拉角帧接收时间，单位 ms */
    uint32_t last_rx_ms;    /* 最近一次有效配对样本时间（取两帧较早者），单位 ms */
    bool gyro_valid;
    bool euler_valid;
    bool valid;             /* 角速度与欧拉角均有效且满足 max_skew_ms 配对约束 */
    bool online;
} xr_imu_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint16_t gyro_id;           /* 0 表示默认 XR_IMU_DEFAULT_GYRO_ID（0x31） */
    uint16_t euler_id;          /* 0 表示默认 XR_IMU_DEFAULT_EULER_ID（0x33） */
    uint32_t max_skew_ms;       /* 角速度与欧拉角帧允许的最大时间差（ms），0 表示不限制 */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} xr_imu_cfg_t;

typedef struct
{
    xr_imu_cfg_t cfg;
    bsp_can_dev_t *gyro_can;
    bsp_can_dev_t *euler_can;
    daemon_dev_t *daemon;
    xr_imu_state_t state;
    bool initialized;
} xr_imu_t;

/* 将三路浮点按 21 bit 无符号线性编码打包为 8 字节小端 CAN 载荷，越界值截断至端点。 */
void xr_imu_encode_frame3(const float value[3], float min_val, float max_val, uint8_t out_data[8]);

/* 初始化 XR_IMU 实例并为角速度/欧拉角各注册一路精确标准帧 CAN 接收过滤。 */
bsp_status_t xr_imu_init(xr_imu_t *dev, const xr_imu_cfg_t *cfg);

/* 按 CAN ID 解析 8 字节经典帧并更新实例状态，返回识别到的帧类型；非目标 ID 返回 NONE。 */
xr_imu_frame_t xr_imu_parse_frame(xr_imu_t *dev, uint32_t can_id, const uint8_t data[8],
                                  uint32_t now_ms);

/* 原子读取最新一致状态快照。 */
void xr_imu_get_state(const xr_imu_t *dev, xr_imu_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
