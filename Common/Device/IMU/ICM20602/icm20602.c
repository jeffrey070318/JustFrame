/**
 * @file icm20602.c
 * @brief ICM-20602 6 轴 SPI IMU 驱动实现。
 */

#include "icm20602.h"
#include "math_utils.h"
#include <stddef.h>
#include <string.h>

#define ICM20602_REG_PWR_MGMT_1   0x6Bu
#define ICM20602_REG_GYRO_CONFIG  0x1Bu
#define ICM20602_REG_ACCEL_CONFIG 0x1Cu
#define ICM20602_REG_ACCEL_XOUT_H 0x3Bu
#define ICM20602_REG_WHO_AM_I     0x75u

static bsp_status_t icm_write_reg(icm20602_t *dev, uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = {(uint8_t)(reg & 0x7Fu), val};
    return bsp_spi_transmit(dev->spi, tx, 2u);
}

void icm20602_parse_raw14(const uint8_t raw14[14], const float gyro_bias[3], icm20602_state_t *out)
{
    if (raw14 == NULL || out == NULL)
        return;

    const int16_t ax = (int16_t)(((uint16_t)raw14[0] << 8) | raw14[1]);
    const int16_t ay = (int16_t)(((uint16_t)raw14[2] << 8) | raw14[3]);
    const int16_t az = (int16_t)(((uint16_t)raw14[4] << 8) | raw14[5]);
    const int16_t tp = (int16_t)(((uint16_t)raw14[6] << 8) | raw14[7]);
    const int16_t gx = (int16_t)(((uint16_t)raw14[8] << 8) | raw14[9]);
    const int16_t gy = (int16_t)(((uint16_t)raw14[10] << 8) | raw14[11]);
    const int16_t gz = (int16_t)(((uint16_t)raw14[12] << 8) | raw14[13]);

    /* ±8g (4096 LSB/g) 与 ±2000°/s (16.384 LSB/(°/s))。 */
    const float acc_scale = 9.80665f / 4096.0f;
    const float gyro_scale = MATH_DEG_TO_RAD / 16.384f;
    const float bx = (gyro_bias != NULL) ? gyro_bias[0] : 0.0f;
    const float by = (gyro_bias != NULL) ? gyro_bias[1] : 0.0f;
    const float bz = (gyro_bias != NULL) ? gyro_bias[2] : 0.0f;

    out->accel_m_s2[0] = (float)ax * acc_scale;
    out->accel_m_s2[1] = (float)ay * acc_scale;
    out->accel_m_s2[2] = (float)az * acc_scale;
    out->temp_c = (float)tp / 326.8f + 25.0f;
    out->gyro_rad_s[0] = (float)gx * gyro_scale - bx;
    out->gyro_rad_s[1] = (float)gy * gyro_scale - by;
    out->gyro_rad_s[2] = (float)gz * gyro_scale - bz;
    out->valid = true;
}

bsp_status_t icm20602_init(icm20602_t *dev, const icm20602_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;
    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    const bsp_spi_cfg_t scfg = {
        .bus = cfg->spi_bus,
        .cs_pin = cfg->cs_pin,
        .cs_active_low = true,
        .mode = BSP_SPI_MODE_BLOCKING,
        .timeout_ms = 10u,
    };
    dev->spi = bsp_spi_open(&scfg);
    if (dev->spi == NULL)
        return BSP_ERR_IO;

    const uint8_t tx_id[2] = {(uint8_t)(ICM20602_REG_WHO_AM_I | 0x80u), 0x00u};
    uint8_t rx_id[2] = {0};
    if (bsp_spi_transceive(dev->spi, tx_id, rx_id, 2u) != BSP_OK)
        return BSP_ERR_IO;
    if (rx_id[1] != ICM20602_WHO_AM_I)
        return BSP_ERR_NOT_READY;

    (void)icm_write_reg(dev, ICM20602_REG_PWR_MGMT_1, 0x01u);
    (void)icm_write_reg(dev, ICM20602_REG_GYRO_CONFIG, 0x18u);  /* ±2000°/s */
    (void)icm_write_reg(dev, ICM20602_REG_ACCEL_CONFIG, 0x10u); /* ±8g */

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t icm20602_read(icm20602_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    uint8_t tx[15] = {0};
    uint8_t rx[15] = {0};
    tx[0] = (uint8_t)(ICM20602_REG_ACCEL_XOUT_H | 0x80u);
    const bsp_status_t st = bsp_spi_transceive(dev->spi, tx, rx, sizeof(tx));
    if (st != BSP_OK)
    {
        dev->state.valid = false;
        return st;
    }

    icm20602_parse_raw14(&rx[1], dev->state.gyro_bias, &dev->state);
    return BSP_OK;
}
