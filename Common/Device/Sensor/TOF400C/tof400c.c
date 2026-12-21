/**
 * @file tof400c.c
 * @brief TOF400C（VL53L1X）I2C 激光测距驱动实现。
 */

#include "tof400c.h"
#include <stddef.h>
#include <string.h>

#define VL53L1_REG_MODEL_ID   0x010Fu
#define VL53L1_REG_MODE_START 0x0087u
#define VL53L1_REG_INT_CLEAR  0x0086u
#define VL53L1_REG_RESULT_BLK 0x0089u

void tof400c_parse_result(const uint8_t raw17[17], tof400c_state_t *out)
{
    if (raw17 == NULL || out == NULL)
        return;
    out->range_status = (uint8_t)(raw17[0] & 0x1Fu);
    out->dist_mm = ((uint16_t)raw17[13] << 8) | raw17[14];
    /* VL53L1X 内部状态 9 对应有效测距。 */
    out->valid = (out->range_status == 9u) && (out->dist_mm > 0u) && (out->dist_mm <= 4000u);
}

bsp_status_t tof400c_init(tof400c_t *dev, const tof400c_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    const bsp_i2c_cfg_t icfg = {
        .bus = cfg->bus,
        .dev_addr_7bit = (cfg->dev_addr_7bit != 0u) ? cfg->dev_addr_7bit : TOF400C_I2C_ADDR,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = (cfg->timeout_ms > 0u) ? cfg->timeout_ms : 30u,
    };
    dev->i2c = bsp_i2c_open(&icfg);
    if (dev->i2c == NULL)
        return BSP_ERR_IO;

    uint8_t id_buf[2] = {0};
    if (bsp_i2c_mem_read(dev->i2c, VL53L1_REG_MODEL_ID, true, id_buf, 2u) != BSP_OK)
        return BSP_ERR_IO;

    dev->state.model_id = ((uint16_t)id_buf[0] << 8) | id_buf[1];
    if (dev->state.model_id != TOF400C_MODEL_ID)
        return BSP_ERR_NOT_READY;

    const uint8_t start_cmd = 0x40u;
    (void)bsp_i2c_mem_write(dev->i2c, VL53L1_REG_MODE_START, true, &start_cmd, 1u);
    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t tof400c_poll(tof400c_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    uint8_t blk[17];
    const bsp_status_t st = bsp_i2c_mem_read(dev->i2c, VL53L1_REG_RESULT_BLK, true, blk, sizeof(blk));
    if (st != BSP_OK)
    {
        dev->state.valid = false;
        return st;
    }

    tof400c_parse_result(blk, &dev->state);
    const uint8_t clr = 0x01u;
    (void)bsp_i2c_mem_write(dev->i2c, VL53L1_REG_INT_CLEAR, true, &clr, 1u);
    return BSP_OK;
}
