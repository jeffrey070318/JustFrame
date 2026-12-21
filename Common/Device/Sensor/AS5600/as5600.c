/**
 * @file as5600.c
 * @brief AS5600 12 位 I2C 磁绝对值编码器驱动实现。
 */

#include "as5600.h"
#include "math_utils.h"
#include <stddef.h>
#include <string.h>

#define AS5600_REG_RAW_ANGLE 0x0Cu

void as5600_update_raw(as5600_t *dev, uint16_t raw12)
{
    if (dev == NULL)
        return;
    const uint16_t v = raw12 & 0x0FFFu;
    const float sign = dev->cfg.reverse ? -1.0f : 1.0f;
    const float ang = math_wrap_2pi(((float)v / 4096.0f) * MATH_TWO_PI - dev->cfg.zero_offset_rad);
    dev->raw_angle = v;
    dev->angle_rad = sign * ang;
    dev->total_angle_rad = sign * zero_check_update(&dev->zc, ang);
    dev->valid = true;
}

bsp_status_t as5600_init(as5600_t *dev, const as5600_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;
    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    (void)zero_check_init(&dev->zc, MATH_TWO_PI);

    const bsp_i2c_cfg_t icfg = {
        .bus = cfg->bus,
        .dev_addr_7bit = AS5600_I2C_ADDR,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = (cfg->timeout_ms > 0u) ? cfg->timeout_ms : 10u,
    };
    dev->i2c = bsp_i2c_open(&icfg);
    if (dev->i2c == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t as5600_read(as5600_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    uint8_t buf[2];
    const bsp_status_t st = bsp_i2c_mem_read(dev->i2c, AS5600_REG_RAW_ANGLE, false, buf, 2u);
    if (st != BSP_OK)
    {
        dev->valid = false;
        return st;
    }

    const uint16_t raw = ((uint16_t)(buf[0] & 0x0Fu) << 8) | buf[1];
    as5600_update_raw(dev, raw);
    return BSP_OK;
}
