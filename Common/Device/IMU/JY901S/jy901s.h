/**
 * @file jy901s.h
 * @brief 维特 JY901S 九轴 I2C IMU 驱动（默认 7 位地址 0x50，读取 0x34..0x3F 连续寄存器）。
 */

#ifndef JY901S_H
#define JY901S_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_i2c.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define JY901S_DEFAULT_ADDR 0x50u

typedef struct
{
    bsp_i2c_bus_t bus;
    uint8_t dev_addr_7bit; /* 0 默认 0x50 */
    uint32_t timeout_ms;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} jy901s_cfg_t;

typedef struct
{
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float mag_raw[3];
    float euler_rad[3]; /* {roll, pitch, yaw} [rad] */
    bool valid;
    bool online;
} jy901s_state_t;

typedef struct
{
    jy901s_cfg_t cfg;
    bsp_i2c_dev_t *i2c;
    daemon_dev_t *daemon;
    jy901s_state_t state;
    bool initialized;
} jy901s_t;

bsp_status_t jy901s_init(jy901s_t *dev, const jy901s_cfg_t *cfg);
bsp_status_t jy901s_read(jy901s_t *dev);
void jy901s_parse_block24(const uint8_t raw24[24], jy901s_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
