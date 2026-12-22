/**
 * @file hipnuc.h
 * @brief 超核电子 HI91 惯导串口流式解包驱动（0x5A 0xA5 帧头 + CRC16 + 0x91 载荷）。
 *
 * 输出全部统一为 SI 单位：euler_rad[3] = {roll, pitch, yaw} (rad)，
 * gyro_rad_s[3] (rad/s)，accel_m_s2[3] (m/s^2)，temp_c (℃)。
 */

#ifndef HIPNUC_H
#define HIPNUC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HIPNUC_SYNC_0         0x5Au
#define HIPNUC_SYNC_1         0xA5u
#define HIPNUC_HEADER_LEN     6u
#define HIPNUC_TAG_HI91       0x91u
#define HIPNUC_HI91_LEN       76u
#define HIPNUC_MAX_FRAME_LEN  128u

typedef struct
{
    float euler_rad[3];     /* {roll, pitch, yaw}，单位 rad */
    float gyro_rad_s[3];    /* {gx, gy, gz}，单位 rad/s */
    float accel_m_s2[3];    /* {ax, ay, az}，单位 m/s^2 */
    float quat[4];          /* {w, x, y, z} */
    float temp_c;           /* 温度，单位 ℃ */
    uint32_t imu_time_ms;   /* 模块内部时间戳，单位 ms */
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool valid;
    bool online;
} hipnuc_state_t;

typedef struct
{
    bsp_uart_port_t port;
    uint32_t baudrate;      /* 0 表示默认 921600 bps */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} hipnuc_cfg_t;

typedef struct
{
    hipnuc_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    hipnuc_state_t state;
    uint8_t rx_buf[HIPNUC_MAX_FRAME_LEN];
    uint16_t rx_len;
    bool initialized;
} hipnuc_t;

/* 计算超核协议 CRC16（初值 0x0000，多项式 0x1021，覆盖帧头前 4 字节与载荷）。 */
uint16_t hipnuc_crc16(const uint8_t *hdr4, const uint8_t *payload, uint16_t payload_len);

bsp_status_t hipnuc_init(hipnuc_t *dev, const hipnuc_cfg_t *cfg);
uint16_t hipnuc_feed_bytes(hipnuc_t *dev, const uint8_t *data, size_t len, uint32_t now_ms);
void hipnuc_get_state(const hipnuc_t *dev, hipnuc_state_t *out);

/* 解析超核 CANopen TPDO 帧（0x180+id 加速度，0x280+id 角速度，0x380+id 欧拉角，0x480+id 四元数）。 */
bool hipnuc_can_parse_frame(hipnuc_state_t *state, uint32_t can_id, uint8_t node_id,
                            const uint8_t data[8], uint32_t now_ms);


#ifdef __cplusplus
}
#endif

#endif
