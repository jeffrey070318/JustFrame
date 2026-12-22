/**
 * @file optical_flow.h
 * @brief 优象光流（UPixels，0xFE 0x0A ... XOR 0x55）全功能驱动：
 *        支持带/不带 ToF 双模式、陀螺旋转伪光流扣除、ToF 倾角投影、亚毫米死区、坏帧外推与世界系里程计积分。
 */

#ifndef OPTICAL_FLOW_H
#define OPTICAL_FLOW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "bsp_status.h"
#include "bsp_uart.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OPTICAL_FLOW_FRAME_LEN 14u

typedef struct
{
    bsp_uart_port_t port;    /* 0 时仅作纯字节流解包使用 */
    uint32_t baudrate;       /* 0 时默认 19200 */
    bool use_tof_height;     /* true 使用帧内 ToF 测高，false 使用 fixed_height_m */
    float fixed_height_m;    /* 无 ToF 模式下的固定离地高度 [m] */
    float scale_x;           /* X 轴像素角位移标定系数（0 默认 1e-4 rad/count） */
    float scale_y;           /* Y 轴像素角位移标定系数（0 默认 1e-4 rad/count） */
    float deadband_m;        /* 静止防漂移亚毫米死区 [m]（0 默认 1e-4 m） */
    uint8_t min_quality;     /* 最低光流有效质量阈值（0 默认 10） */
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} optical_flow_cfg_t;

typedef struct
{
    int16_t raw_flow_x;
    int16_t raw_flow_y;
    uint16_t integration_us;
    uint16_t raw_tof_mm;
    uint8_t quality;
    uint8_t tof_valid;
    float height_m;          /* 倾角投影修正后的真实离地高度 [m] */
    float vx_body_m_s;       /* 机体系 X 线速度 [m/s] */
    float vy_body_m_s;       /* 机体系 Y 线速度 [m/s] */
    float pos_x_m;           /* 世界系里程计累计 X [m] */
    float pos_y_m;           /* 世界系里程计累计 Y [m] */
    uint32_t ok_frames;
    uint32_t bad_frames;
    bool online;
} optical_flow_state_t;

typedef struct
{
    optical_flow_cfg_t cfg;
    bsp_uart_dev_t *uart;
    daemon_dev_t *daemon;
    optical_flow_state_t state;
    /* 外部注入的 IMU 姿态与角速度（用于消除机身俯仰/横滚引起的伪光流与斜距误差）。 */
    float imu_roll_rad;
    float imu_pitch_rad;
    float imu_yaw_rad;
    float imu_gx_rad_s;
    float imu_gy_rad_s;
    uint8_t rx_buf[OPTICAL_FLOW_FRAME_LEN];
    uint8_t rx_len;
    bool initialized;
} optical_flow_t;

bsp_status_t optical_flow_init(optical_flow_t *dev, const optical_flow_cfg_t *cfg);
void optical_flow_reset_odom(optical_flow_t *dev, float x_m, float y_m);

/* 注入最新 IMU 姿态与 X/Y 角速度（可在控制循环或 IMU 回调中更新）。 */
void optical_flow_set_imu(optical_flow_t *dev, float roll_rad, float pitch_rad, float yaw_rad,
                          float gx_rad_s, float gy_rad_s);

uint16_t optical_flow_feed_bytes(optical_flow_t *dev, const uint8_t *data, size_t len);
void optical_flow_get_state(const optical_flow_t *dev, optical_flow_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
