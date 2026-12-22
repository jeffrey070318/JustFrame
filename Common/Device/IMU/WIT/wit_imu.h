/**
 * @file wit_imu.h
 * @brief 维特智能 WT901 / HWT101 串口 IMU 通用 11 字节 0x55 流式解包驱动（支持粘包与多帧类型）。
 */

#ifndef WIT_IMU_H
#define WIT_IMU_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WIT_FRAME_LEN 11u

typedef struct
{
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float euler_rad[3]; /* {roll, pitch, yaw} [rad] */
    float quat[4];      /* {w, x, y, z} */
    float temp_c;
    uint32_t rx_count;
    bool online;
} wit_imu_state_t;

typedef struct
{
    bsp_uart_port_t port; /* 0 时仅作纯协议流式解包 */
    uint32_t baudrate;    /* 0 默认 115200 */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} wit_imu_cfg_t;

typedef struct
{
    wit_imu_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    wit_imu_state_t state;
    uint8_t rx_buf[WIT_FRAME_LEN];
    uint8_t rx_len;
    bool initialized;
} wit_imu_t;

bsp_status_t wit_imu_init(wit_imu_t *dev, const wit_imu_cfg_t *cfg);
uint16_t wit_imu_feed_bytes(wit_imu_t *dev, const uint8_t *data, size_t len);
void wit_imu_get_state(const wit_imu_t *dev, wit_imu_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
