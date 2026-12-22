/**
 * @file lpms.h
 * @brief 阿路比 LPMS 系列惯导 LPBUS 串口流式解包驱动（0x3A 帧头 + 累加和 + 0x0D 0x0A 帧尾）。
 */

#ifndef LPMS_H
#define LPMS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LPMS_SYNC_BYTE      0x3Au
#define LPMS_TAIL_0         0x0Du
#define LPMS_TAIL_1         0x0Au
#define LPMS_CMD_GET_DATA   0x0009u
#define LPMS_HEADER_LEN     7u
#define LPMS_OVERHEAD_LEN   11u
#define LPMS_MAX_FRAME_LEN  128u

typedef struct
{
    float euler_rad[3];     /* {roll, pitch, yaw}，单位 rad */
    float gyro_rad_s[3];    /* {gx, gy, gz}，单位 rad/s */
    float accel_m_s2[3];    /* {ax, ay, az}，单位 m/s^2 */
    uint32_t imu_time_ms;
    uint32_t rx_count;
    uint32_t last_rx_ms;
    bool valid;
    bool online;
} lpms_state_t;

typedef struct
{
    bsp_uart_port_t port;
    uint32_t baudrate;      /* 0 表示默认 921600 bps */
    uint16_t device_id;     /* 0 表示接受任意设备 ID */
    bool angles_in_rad;     /* true=模块直接输出 rad，false=输出 deg 由驱动转 rad */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} lpms_cfg_t;

typedef struct
{
    lpms_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    lpms_state_t state;
    uint8_t rx_buf[LPMS_MAX_FRAME_LEN];
    uint16_t rx_len;
    bool initialized;
} lpms_t;

/* 构造 LPBUS 标准帧，返回总字节数（length + 11），失败返回 0。 */
uint16_t lpms_build_packet(uint16_t device_id, uint16_t cmd, const uint8_t *payload,
                           uint16_t payload_len, uint8_t *out, size_t out_cap);

bsp_status_t lpms_init(lpms_t *dev, const lpms_cfg_t *cfg);
uint16_t lpms_feed_bytes(lpms_t *dev, const uint8_t *data, size_t len, uint32_t now_ms);
void lpms_get_state(const lpms_t *dev, lpms_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
