/**
 * @file jy901s.c
 * @brief 维特 JY901S 九轴 I2C IMU 驱动实现。
 */

#include "jy901s.h"
#include "math_utils.h"
#include <stddef.h>
#include <string.h>

#define JY901S_REG_AX 0x34u

static int16_t le16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

void jy901s_parse_block24(const uint8_t raw24[24], jy901s_state_t *out)
{
    if (raw24 == NULL || out == NULL)
        return;

    /* 0x34..0x3F 共 12 个 16 位小端寄存器：AX..AZ(±16g), GX..GZ(±2000°/s), HX..HZ, Roll..Yaw(±180°)。 */
    for (uint8_t i = 0u; i < 3u; ++i)
    {
        out->accel_m_s2[i] = ((float)le16(&raw24[i * 2u]) / 32768.0f) * 16.0f * 9.80665f;
        out->gyro_rad_s[i] = ((float)le16(&raw24[6u + i * 2u]) / 32768.0f) * 2000.0f * MATH_DEG_TO_RAD;
        out->mag_raw[i] = (float)le16(&raw24[12u + i * 2u]);
        out->euler_rad[i] = ((float)le16(&raw24[18u + i * 2u]) / 32768.0f) * MATH_PI;
    }
    out->valid = true;
}

bsp_status_t jy901s_init(jy901s_t *dev, const jy901s_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;
    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {.timeout_ms = cfg->daemon_timeout_ms, .group = cfg->daemon_group};
        dev->daemon = daemon_register(&dcfg);
        if (dev->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    const bsp_i2c_cfg_t icfg = {
        .bus = cfg->bus,
        .dev_addr_7bit = (cfg->dev_addr_7bit != 0u) ? cfg->dev_addr_7bit : JY901S_DEFAULT_ADDR,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = (cfg->timeout_ms > 0u) ? cfg->timeout_ms : 15u,
    };
    dev->i2c = bsp_i2c_open(&icfg);
    if (dev->i2c == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t jy901s_read(jy901s_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    uint8_t raw[24];
    const bsp_status_t st = bsp_i2c_mem_read(dev->i2c, JY901S_REG_AX, false, raw, sizeof(raw));
    if (st != BSP_OK)
    {
        dev->state.valid = false;
        return st;
    }

    jy901s_parse_block24(raw, &dev->state);
    if (dev->daemon != NULL)
        daemon_feed(dev->daemon);
    dev->state.online = true;
    return BSP_OK;
}
