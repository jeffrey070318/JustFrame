/**
 * @file tfmini_plus.c
 * @brief 北醒 TFmini Plus I2C 单点激光测距驱动实现。
 */

#include "tfmini_plus.h"
#include "bsp_dwt.h"
#include <string.h>

/* 标准测距读取指令：请求 9 字节 mm 单位输出帧（校验和 0x65）。 */
static const uint8_t s_tfmini_cmd_read_mm[5] = {0x5Au, 0x05u, 0x00u, 0x06u, 0x65u};

bsp_status_t tfmini_plus_init(tfmini_plus_t *dev, const tfmini_plus_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    const uint8_t addr = (cfg->dev_addr_7bit == 0u) ? TFMINI_PLUS_DEFAULT_ADDR : cfg->dev_addr_7bit;
    if (addr < 0x08u || addr > 0x77u)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    dev->cfg.dev_addr_7bit = addr;
    if (dev->cfg.timeout_ms == 0u)
        dev->cfg.timeout_ms = TFMINI_PLUS_DEFAULT_TIMEOUT_MS;

    if (cfg->daemon_timeout_ms > 0u)
    {
        const daemon_cfg_t dcfg = {
            .timeout_ms = cfg->daemon_timeout_ms,
            .init_grace_ms = 0u,
            .group = cfg->daemon_group,
            .repeat_offline_cb = false,
            .offline_cb = NULL,
            .ctx = NULL,
        };
        dev->daemon = daemon_register(&dcfg);
        if (dev->daemon == NULL)
            return BSP_ERR_NO_MEM;
    }

    const bsp_i2c_cfg_t icfg = {
        .bus = dev->cfg.bus,
        .dev_addr_7bit = dev->cfg.dev_addr_7bit,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = dev->cfg.timeout_ms,
        .done_cb = NULL,
        .ctx = NULL,
    };
    dev->i2c = bsp_i2c_open(&icfg);
    if (dev->i2c == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bool tfmini_plus_parse_frame(const uint8_t raw[TFMINI_PLUS_FRAME_LEN], uint16_t *dist_mm,
                             uint16_t *strength, float *temp_c)
{
    if (raw == NULL || raw[0] != TFMINI_PLUS_FRAME_HEADER || raw[1] != TFMINI_PLUS_FRAME_HEADER)
        return false;

    uint8_t sum = 0u;
    for (uint8_t i = 0u; i < TFMINI_PLUS_FRAME_LEN - 1u; ++i)
        sum = (uint8_t)(sum + raw[i]);
    if (sum != raw[TFMINI_PLUS_FRAME_LEN - 1u])
        return false;

    const uint16_t dist = (uint16_t)raw[2] | (uint16_t)((uint16_t)raw[3] << 8);
    const uint16_t str = (uint16_t)raw[4] | (uint16_t)((uint16_t)raw[5] << 8);
    const int16_t temp_raw = (int16_t)((uint16_t)raw[6] | (uint16_t)((uint16_t)raw[7] << 8));

    if (dist_mm != NULL)
        *dist_mm = dist;
    if (strength != NULL)
        *strength = str;
    if (temp_c != NULL)
        *temp_c = (float)temp_raw / 8.0f - 256.0f;
    return true;
}

bsp_status_t tfmini_plus_poll(tfmini_plus_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_NOT_READY;

    bsp_status_t st = bsp_i2c_transmit(dev->i2c, s_tfmini_cmd_read_mm,
                                       (uint16_t)sizeof(s_tfmini_cmd_read_mm));
    if (st != BSP_OK)
    {
        dev->state.valid = false;
        return st;
    }

    st = bsp_i2c_receive(dev->i2c, dev->rx_buf, TFMINI_PLUS_FRAME_LEN);
    if (st != BSP_OK)
    {
        dev->state.valid = false;
        return st;
    }

    uint16_t dist = 0u;
    uint16_t str = 0u;
    float temp = 0.0f;
    if (!tfmini_plus_parse_frame(dev->rx_buf, &dist, &str, &temp))
    {
        dev->state.valid = false;
        return BSP_ERR_IO;
    }

    dev->state.dist_mm = dist;
    dev->state.strength = str;
    dev->state.temp_c = temp;
    dev->state.rx_count++;
    dev->state.last_rx_ms = (uint32_t)(bsp_dwt_now_us() / 1000u);
    dev->state.valid = (str >= TFMINI_PLUS_MIN_STRENGTH &&
                        str != TFMINI_PLUS_OVEREXPOSURE &&
                        dist > 0u);
    if (dev->daemon != NULL)
        daemon_feed(dev->daemon);
    return BSP_OK;
}

void tfmini_plus_get_state(const tfmini_plus_t *dev, tfmini_plus_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    *out = dev->state;
    out->online = (dev->daemon != NULL) ? daemon_is_online(dev->daemon) : out->valid;
}

float tfmini_plus_get_distance_mm(const tfmini_plus_t *dev)
{
    if (dev == NULL || !dev->initialized || !dev->state.valid)
        return -1.0f;
    return (float)dev->state.dist_mm;
}
