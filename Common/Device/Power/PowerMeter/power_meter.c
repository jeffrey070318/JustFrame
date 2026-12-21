/**
 * @file power_meter.c
 * @brief INA260 I2C 功率计与 CAN 功率计缓冲能量积分实现。
 */

#include "power_meter.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define INA260_REG_CURRENT 0x01u
#define INA260_REG_VOLTAGE 0x02u
#define INA260_REG_POWER   0x03u

void ina260_convert_raw(int16_t raw_cur, uint16_t raw_vbus, uint16_t raw_pwr, power_meter_state_t *out)
{
    if (out == NULL)
        return;
    /* INA260 手册换算：电流 1.25 mA/LSB，总线电压 1.25 mV/LSB，功率 10 mW/LSB。 */
    out->current_a = (float)raw_cur * 0.00125f;
    out->voltage_v = (float)raw_vbus * 0.00125f;
    out->power_w = (float)raw_pwr * 0.01f;
    out->valid = true;
}

bsp_status_t ina260_init(ina260_t *dev, bsp_i2c_bus_t bus, uint8_t dev_addr_7bit)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    memset(dev, 0, sizeof(*dev));

    const bsp_i2c_cfg_t icfg = {
        .bus = bus,
        .dev_addr_7bit = (dev_addr_7bit != 0u) ? dev_addr_7bit : INA260_DEFAULT_ADDR,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = 10u,
    };
    dev->i2c = bsp_i2c_open(&icfg);
    if (dev->i2c == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t ina260_read(ina260_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    uint8_t bc[2], bv[2], bp[2];
    if (bsp_i2c_mem_read(dev->i2c, INA260_REG_CURRENT, false, bc, 2u) != BSP_OK ||
        bsp_i2c_mem_read(dev->i2c, INA260_REG_VOLTAGE, false, bv, 2u) != BSP_OK ||
        bsp_i2c_mem_read(dev->i2c, INA260_REG_POWER, false, bp, 2u) != BSP_OK)
    {
        dev->state.valid = false;
        return BSP_ERR_IO;
    }

    const int16_t raw_c = (int16_t)(((uint16_t)bc[0] << 8) | bc[1]);
    const uint16_t raw_v = ((uint16_t)bv[0] << 8) | bv[1];
    const uint16_t raw_p = ((uint16_t)bp[0] << 8) | bp[1];
    ina260_convert_raw(raw_c, raw_v, raw_p, &dev->state);
    return BSP_OK;
}

bool power_meter_parse_can_frame(const uint8_t data[8], power_meter_state_t *state)
{
    if (data == NULL || state == NULL)
        return false;

    float v = 0.0f;
    float i = 0.0f;
    memcpy(&v, &data[0], 4u);
    memcpy(&i, &data[4], 4u);
    if (!isfinite(v) || !isfinite(i))
        return false;

    state->voltage_v = v;
    state->current_a = i;
    state->power_w = v * i;
    state->valid = true;
    return true;
}

void power_meter_update_buffer(power_meter_state_t *state, float power_limit_w,
                               float max_buffer_j, float dt_s)
{
    if (state == NULL || !isfinite(dt_s) || dt_s <= 0.0f || max_buffer_j <= 0.0f)
        return;
    state->buffer_energy_j = math_clamp(state->buffer_energy_j + (power_limit_w - state->power_w) * dt_s,
                                        0.0f, max_buffer_j);
}

static void pm_can_rx_cb(const bsp_can_frame_t *frame, void *ctx)
{
    power_meter_can_t *dev = (power_meter_can_t *)ctx;
    if (dev == NULL || frame == NULL || frame->len < 8u || frame->data == NULL)
        return;
    if (power_meter_parse_can_frame(frame->data, &dev->state))
    {
        dev->rx_count += 1u;
        if (dev->daemon != NULL)
            daemon_feed(dev->daemon);
    }
}

bsp_status_t power_meter_can_init(power_meter_can_t *dev, const power_meter_can_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->rx_id == 0u)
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

    const bsp_can_dev_cfg_t ccfg = {
        .bus = cfg->bus,
        .tx_id = cfg->rx_id,
        .rx_id = cfg->rx_id,
        .rx_mask = 0x7FFu,
        .rx_cb = pm_can_rx_cb,
        .ctx = dev,
    };
    dev->can_dev = bsp_can_register(&ccfg);
    if (dev->can_dev == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    return BSP_OK;
}

void power_meter_can_get_state(const power_meter_can_t *dev, power_meter_state_t *out, bool *online_out)
{
    if (out != NULL)
    {
        memset(out, 0, sizeof(*out));
        if (dev != NULL)
            *out = dev->state;
    }
    if (online_out != NULL)
    {
        *online_out = (dev != NULL && dev->initialized)
                          ? ((dev->daemon != NULL) ? daemon_is_online(dev->daemon) : (dev->rx_count > 0u))
                          : false;
    }
}
