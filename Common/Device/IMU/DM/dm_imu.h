/**
 * @file dm_imu.h
 * @brief 达妙 DM-IMU-L1 CAN 主动模式驱动（协议见手册 V1.2 附录二、附录三）。
 *
 * 输出全部统一为传感器自身坐标系下的 SI 国际单位：
 * euler_rad[3] = {roll, pitch, yaw} (rad)，gyro_rad_s[3] = {gx, gy, gz} (rad/s)。
 */

#ifndef DM_IMU_H
#define DM_IMU_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 主动模式数据帧类型（data[0]）；四种帧共用模块 MST_ID，当前解析角速度与欧拉角。 */
#define DM_IMU_TYPE_ACCEL      1u
#define DM_IMU_TYPE_GYRO       2u
#define DM_IMU_TYPE_EULER      3u
#define DM_IMU_TYPE_QUAT       4u

/* 线性映射量程（手册附录二）：角速度单位 rad/s，欧拉角线上传输单位 deg。 */
#define DM_IMU_GYRO_MAX_RAD_S  34.88f
#define DM_IMU_PITCH_MAX_DEG   90.0f
#define DM_IMU_ROLL_MAX_DEG    180.0f
#define DM_IMU_YAW_MAX_DEG     180.0f

typedef enum
{
    DM_IMU_FRAME_NONE  = 0u,
    DM_IMU_FRAME_GYRO  = 1u,
    DM_IMU_FRAME_EULER = 2u
} dm_imu_frame_t;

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
} dm_imu_state_t;

typedef struct
{
    bsp_can_bus_t bus;
    uint16_t tx_id;             /* 命令帧标准 CAN ID，仅主动接收模式可填 0 */
    uint16_t rx_id;             /* 模块反馈标准 CAN ID（MST_ID，范围 0x000~0x7FF） */
    uint32_t max_skew_ms;       /* 角速度与欧拉角帧允许的最大时间差（ms），0 表示不限制 */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} dm_imu_cfg_t;

typedef struct
{
    dm_imu_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    dm_imu_state_t state;
    bool initialized;
} dm_imu_t;

/* 16 位无符号线性编码与浮点互转（手册 uint_to_float / float_to_uint，bits=16）。 */
float dm_imu_uint16_to_float(uint16_t raw, float min_val, float max_val);
uint16_t dm_imu_float_to_uint16(float value, float min_val, float max_val);

/* 初始化 DM_IMU 实例并注册精确标准帧 CAN 接收过滤。 */
bsp_status_t dm_imu_init(dm_imu_t *dev, const dm_imu_cfg_t *cfg);

/* 解析 8 字节主动数据帧并更新实例状态，返回识别到的帧类型；非角速度/欧拉角帧返回 NONE。 */
dm_imu_frame_t dm_imu_parse_frame(dm_imu_t *dev, const uint8_t data[8], uint32_t now_ms);

/* 原子读取最新一致状态快照。 */
void dm_imu_get_state(const dm_imu_t *dev, dm_imu_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
