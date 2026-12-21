/**
 * @file bmi088.c
 * @brief BMI088 SPI 寄存器配置与 SI 物理量读取实现。
 */

#include "bmi088.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <string.h>

#define BMI088_ACC_CHIP_ID_REG    0x00u
#define BMI088_ACC_CHIP_ID_VAL    0x1Eu
#define BMI088_ACC_X_LSB_REG      0x12u
#define BMI088_ACC_TEMP_MSB_REG   0x22u
#define BMI088_ACC_CONF_REG       0x40u
#define BMI088_ACC_RANGE_REG      0x41u
#define BMI088_ACC_PWR_CONF_REG   0x7Cu
#define BMI088_ACC_PWR_CTRL_REG   0x7Du
#define BMI088_ACC_SOFTRESET_REG  0x7Eu

#define BMI088_GYRO_CHIP_ID_REG   0x00u
#define BMI088_GYRO_CHIP_ID_VAL   0x0Fu
#define BMI088_GYRO_X_LSB_REG     0x02u
#define BMI088_GYRO_RANGE_REG     0x0Fu
#define BMI088_GYRO_BANDWIDTH_REG 0x10u
#define BMI088_GYRO_LPM1_REG      0x11u
#define BMI088_GYRO_SOFTRESET_REG 0x14u

#define BMI088_GRAVITY            9.80665f
#define BMI088_DEG_TO_RAD         0.01745329251994329577f

static bsp_status_t bmi088_write_reg(bsp_spi_dev_t *spi, uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = {(uint8_t)(reg & 0x7Fu), val};
    return bsp_spi_transmit(spi, tx, 2u);
}

static bsp_status_t bmi088_acc_read_regs(bsp_spi_dev_t *spi, uint8_t reg, uint8_t *buf, uint8_t len)
{
    /* BMI088 加计 SPI 读协议在地址字节后存在 1 字节 dummy。 */
    uint8_t tx[10] = {0};
    uint8_t rx[10] = {0};
    if (len == 0u || len > 8u)
        return BSP_ERR_INVALID_ARG;

    tx[0] = (uint8_t)(reg | 0x80u);
    const bsp_status_t st = bsp_spi_transceive(spi, tx, rx, (uint16_t)(len + 2u));
    if (st != BSP_OK)
        return st;

    memcpy(buf, rx + 2u, len);
    return BSP_OK;
}

static bsp_status_t bmi088_gyro_read_regs(bsp_spi_dev_t *spi, uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t tx[9] = {0};
    uint8_t rx[9] = {0};
    if (len == 0u || len > 8u)
        return BSP_ERR_INVALID_ARG;

    tx[0] = (uint8_t)(reg | 0x80u);
    const bsp_status_t st = bsp_spi_transceive(spi, tx, rx, (uint16_t)(len + 1u));
    if (st != BSP_OK)
        return st;

    memcpy(buf, rx + 1u, len);
    return BSP_OK;
}

bsp_status_t bmi088_init(bmi088_t *dev, const bmi088_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));

    const bsp_spi_cfg_t acc_cfg = {
        .bus = cfg->spi_bus,
        .cs_pin = cfg->acc_cs_pin,
        .cs_active_low = true,
        .mode = BSP_SPI_MODE_BLOCKING,
        .timeout_ms = 10u,
        .done_cb = NULL,
        .ctx = NULL,
    };
    const bsp_spi_cfg_t gyro_cfg = {
        .bus = cfg->spi_bus,
        .cs_pin = cfg->gyro_cs_pin,
        .cs_active_low = true,
        .mode = BSP_SPI_MODE_BLOCKING,
        .timeout_ms = 10u,
        .done_cb = NULL,
        .ctx = NULL,
    };

    dev->acc_spi = bsp_spi_open(&acc_cfg);
    dev->gyro_spi = bsp_spi_open(&gyro_cfg);
    if (dev->acc_spi == NULL || dev->gyro_spi == NULL)
        return BSP_ERR_IO;

    /* 软复位加计与陀螺仪并等待上电稳定。 */
    (void)bmi088_write_reg(dev->acc_spi, BMI088_ACC_SOFTRESET_REG, 0xB6u);
    (void)bmi088_write_reg(dev->gyro_spi, BMI088_GYRO_SOFTRESET_REG, 0xB6u);
    bsp_dwt_delay_us(50000u);

    /* 加计首次读芯片 ID 以切入 SPI 模式，再校验 ID。 */
    uint8_t id = 0u;
    (void)bmi088_acc_read_regs(dev->acc_spi, BMI088_ACC_CHIP_ID_REG, &id, 1u);
    bsp_dwt_delay_us(1000u);
    if (bmi088_acc_read_regs(dev->acc_spi, BMI088_ACC_CHIP_ID_REG, &id, 1u) != BSP_OK ||
        id != BMI088_ACC_CHIP_ID_VAL)
        return BSP_ERR_IO;

    if (bmi088_gyro_read_regs(dev->gyro_spi, BMI088_GYRO_CHIP_ID_REG, &id, 1u) != BSP_OK ||
        id != BMI088_GYRO_CHIP_ID_VAL)
        return BSP_ERR_IO;

    /* 配置加计：正常模式、±6g (0x01)、800Hz ODR (0xAB)。 */
    if (bmi088_write_reg(dev->acc_spi, BMI088_ACC_PWR_CONF_REG, 0x00u) != BSP_OK ||
        bmi088_write_reg(dev->acc_spi, BMI088_ACC_PWR_CTRL_REG, 0x04u) != BSP_OK ||
        bmi088_write_reg(dev->acc_spi, BMI088_ACC_RANGE_REG, 0x01u) != BSP_OK ||
        bmi088_write_reg(dev->acc_spi, BMI088_ACC_CONF_REG, 0xABu) != BSP_OK)
        return BSP_ERR_IO;

    /* 配置陀螺仪：正常模式、±2000dps (0x00)、1000Hz ODR / 116Hz BW (0x02)。 */
    if (bmi088_write_reg(dev->gyro_spi, BMI088_GYRO_LPM1_REG, 0x00u) != BSP_OK ||
        bmi088_write_reg(dev->gyro_spi, BMI088_GYRO_RANGE_REG, 0x00u) != BSP_OK ||
        bmi088_write_reg(dev->gyro_spi, BMI088_GYRO_BANDWIDTH_REG, 0x02u) != BSP_OK)
        return BSP_ERR_IO;

    dev->acc_scale = (6.0f * BMI088_GRAVITY) / 32768.0f;
    dev->gyro_scale = (2000.0f * BMI088_DEG_TO_RAD) / 32768.0f;
    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t bmi088_read(bmi088_t *dev, bmi088_state_t *out)
{
    if (dev == NULL || !dev->initialized || out == NULL)
        return BSP_ERR_INVALID_ARG;

    uint8_t acc_raw[6];
    uint8_t gyro_raw[6];
    uint8_t temp_raw[2];

    if (bmi088_acc_read_regs(dev->acc_spi, BMI088_ACC_X_LSB_REG, acc_raw, 6u) != BSP_OK ||
        bmi088_gyro_read_regs(dev->gyro_spi, BMI088_GYRO_X_LSB_REG, gyro_raw, 6u) != BSP_OK ||
        bmi088_acc_read_regs(dev->acc_spi, BMI088_ACC_TEMP_MSB_REG, temp_raw, 2u) != BSP_OK)
        return BSP_ERR_IO;

    for (uint8_t i = 0u; i < 3u; ++i)
    {
        const int16_t a = (int16_t)((uint16_t)acc_raw[2u * i] | ((uint16_t)acc_raw[2u * i + 1u] << 8));
        const int16_t g = (int16_t)((uint16_t)gyro_raw[2u * i] | ((uint16_t)gyro_raw[2u * i + 1u] << 8));
        out->accel_m_s2[i] = (float)a * dev->acc_scale;
        out->gyro_rad_s[i] = (float)g * dev->gyro_scale;
    }

    int16_t temp_u11 = (int16_t)(((uint16_t)temp_raw[0] << 3) | ((uint16_t)temp_raw[1] >> 5));
    if (temp_u11 > 1023)
        temp_u11 = (int16_t)(temp_u11 - 2048);
    out->temp_c = (float)temp_u11 * 0.125f + 23.0f;
    out->valid = true;
    return BSP_OK;
}

void bmi088_to_imu_sample(const bmi088_state_t *st, uint64_t timestamp_us, imu_sample_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (st == NULL)
        return;
    memcpy(out->accel_m_s2, st->accel_m_s2, sizeof(out->accel_m_s2));
    memcpy(out->gyro_rad_s, st->gyro_rad_s, sizeof(out->gyro_rad_s));
    out->temp_c = st->temp_c;
    out->timestamp_us = timestamp_us;
    out->has_attitude = false;
    out->valid = st->valid;
}

bool bmi088_temp_ctrl_init(bmi088_temp_ctrl_t *tc, float target_temp_c,
                           float kp, float ki, float max_duty)
{
    if (tc == NULL || max_duty <= 0.0f || max_duty > 1.0f)
        return false;
    memset(tc, 0, sizeof(*tc));
    tc->target_temp_c = (target_temp_c > 0.0f) ? target_temp_c : 40.0f;
    tc->kp = (kp >= 0.0f) ? kp : 0.15f;
    tc->ki = (ki >= 0.0f) ? ki : 0.02f;
    tc->max_duty = max_duty;
    tc->initialized = true;
    return true;
}

bsp_status_t bmi088_temp_ctrl_bind_pwm(bmi088_temp_ctrl_t *tc, const bsp_pwm_cfg_t *pwm_cfg)
{
    if (tc == NULL || !tc->initialized || pwm_cfg == NULL)
        return BSP_ERR_INVALID_ARG;
    tc->heater_pwm = bsp_pwm_open(pwm_cfg);
    if (tc->heater_pwm == NULL)
        return BSP_ERR_IO;
    return bsp_pwm_set_duty(tc->heater_pwm, 0.0f);
}

float bmi088_temp_ctrl_step(bmi088_temp_ctrl_t *tc, float temp_c, float dt_s)
{
    if (tc == NULL || !tc->initialized || dt_s <= 0.0f)
        return 0.0f;

    const float err = tc->target_temp_c - temp_c;
    const float p = tc->kp * err;
    const float unsat = p + tc->integral;
    if (!((unsat >= tc->max_duty && err > 0.0f) || (unsat <= 0.0f && err < 0.0f)))
    {
        tc->integral += tc->ki * err * dt_s;
        if (tc->integral < 0.0f)
            tc->integral = 0.0f;
        if (tc->integral > tc->max_duty)
            tc->integral = tc->max_duty;
    }

    float out = p + tc->integral;
    if (out < 0.0f)
        out = 0.0f;
    if (out > tc->max_duty)
        out = tc->max_duty;

    if (tc->heater_pwm != NULL)
        (void)bsp_pwm_set_duty(tc->heater_pwm, out);
    return out;
}
