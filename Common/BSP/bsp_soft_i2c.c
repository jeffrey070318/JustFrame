/**
 * @file bsp_soft_i2c.c
 * @brief 基于 bsp_gpio 与 bsp_dwt 的软件模拟 I2C 实现（假定 SCL/SDA 已在板级配置为开漏输出）。
 */

#include "bsp_soft_i2c.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <string.h>

#define SOFT_I2C_DEFAULT_HALF_US 5u

static void soft_i2c_delay(const bsp_soft_i2c_t *bus)
{
    bsp_dwt_delay_us(bus->half_period_us);
}

static void soft_i2c_start(const bsp_soft_i2c_t *bus)
{
    (void)bsp_gpio_write(bus->cfg.sda_pin, true);
    (void)bsp_gpio_write(bus->cfg.scl_pin, true);
    soft_i2c_delay(bus);
    (void)bsp_gpio_write(bus->cfg.sda_pin, false);
    soft_i2c_delay(bus);
    (void)bsp_gpio_write(bus->cfg.scl_pin, false);
}

static void soft_i2c_stop(const bsp_soft_i2c_t *bus)
{
    (void)bsp_gpio_write(bus->cfg.sda_pin, false);
    (void)bsp_gpio_write(bus->cfg.scl_pin, false);
    soft_i2c_delay(bus);
    (void)bsp_gpio_write(bus->cfg.scl_pin, true);
    soft_i2c_delay(bus);
    (void)bsp_gpio_write(bus->cfg.sda_pin, true);
    soft_i2c_delay(bus);
}

static bool soft_i2c_write_byte(const bsp_soft_i2c_t *bus, uint8_t byte)
{
    for (uint8_t i = 0u; i < 8u; ++i)
    {
        (void)bsp_gpio_write(bus->cfg.sda_pin, (byte & 0x80u) != 0u);
        byte = (uint8_t)(byte << 1);
        soft_i2c_delay(bus);
        (void)bsp_gpio_write(bus->cfg.scl_pin, true);
        soft_i2c_delay(bus);
        (void)bsp_gpio_write(bus->cfg.scl_pin, false);
    }

    /* 释放 SDA 等待从机拉低 ACK。 */
    (void)bsp_gpio_write(bus->cfg.sda_pin, true);
    soft_i2c_delay(bus);
    (void)bsp_gpio_write(bus->cfg.scl_pin, true);
    soft_i2c_delay(bus);
    const bool ack = !bsp_gpio_read(bus->cfg.sda_pin);
    (void)bsp_gpio_write(bus->cfg.scl_pin, false);
    return ack;
}

static uint8_t soft_i2c_read_byte(const bsp_soft_i2c_t *bus, bool send_ack)
{
    uint8_t byte = 0u;
    (void)bsp_gpio_write(bus->cfg.sda_pin, true);

    for (uint8_t i = 0u; i < 8u; ++i)
    {
        soft_i2c_delay(bus);
        (void)bsp_gpio_write(bus->cfg.scl_pin, true);
        soft_i2c_delay(bus);
        byte = (uint8_t)((byte << 1) | (bsp_gpio_read(bus->cfg.sda_pin) ? 1u : 0u));
        (void)bsp_gpio_write(bus->cfg.scl_pin, false);
    }

    (void)bsp_gpio_write(bus->cfg.sda_pin, !send_ack);
    soft_i2c_delay(bus);
    (void)bsp_gpio_write(bus->cfg.scl_pin, true);
    soft_i2c_delay(bus);
    (void)bsp_gpio_write(bus->cfg.scl_pin, false);
    (void)bsp_gpio_write(bus->cfg.sda_pin, true);
    return byte;
}

bsp_status_t bsp_soft_i2c_init(bsp_soft_i2c_t *bus, const bsp_soft_i2c_cfg_t *cfg)
{
    if (bus == NULL || cfg == NULL ||
        cfg->scl_pin == BSP_GPIO_PIN_NONE || cfg->sda_pin == BSP_GPIO_PIN_NONE)
        return BSP_ERR_INVALID_ARG;

    memset(bus, 0, sizeof(*bus));
    bus->cfg = *cfg;
    bus->half_period_us = (cfg->half_period_us > 0u) ? cfg->half_period_us : SOFT_I2C_DEFAULT_HALF_US;
    (void)bsp_gpio_write(bus->cfg.scl_pin, true);
    (void)bsp_gpio_write(bus->cfg.sda_pin, true);
    bus->initialized = true;
    return BSP_OK;
}

bsp_status_t bsp_soft_i2c_write(bsp_soft_i2c_t *bus, uint8_t dev_addr_7bit,
                                const uint8_t *data, uint16_t len)
{
    if (bus == NULL || !bus->initialized || dev_addr_7bit > 0x7Fu || (len > 0u && data == NULL))
        return BSP_ERR_INVALID_ARG;

    soft_i2c_start(bus);
    if (!soft_i2c_write_byte(bus, (uint8_t)(dev_addr_7bit << 1)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }

    for (uint16_t i = 0u; i < len; ++i)
    {
        if (!soft_i2c_write_byte(bus, data[i]))
        {
            soft_i2c_stop(bus);
            return BSP_ERR_IO;
        }
    }

    soft_i2c_stop(bus);
    return BSP_OK;
}

bsp_status_t bsp_soft_i2c_read(bsp_soft_i2c_t *bus, uint8_t dev_addr_7bit,
                               uint8_t *data, uint16_t len)
{
    if (bus == NULL || !bus->initialized || dev_addr_7bit > 0x7Fu || data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;

    soft_i2c_start(bus);
    if (!soft_i2c_write_byte(bus, (uint8_t)((dev_addr_7bit << 1) | 0x01u)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }

    for (uint16_t i = 0u; i < len; ++i)
        data[i] = soft_i2c_read_byte(bus, (i + 1u) < len);

    soft_i2c_stop(bus);
    return BSP_OK;
}

bsp_status_t bsp_soft_i2c_mem_write(bsp_soft_i2c_t *bus, uint8_t dev_addr_7bit,
                                    uint16_t reg_addr, bool reg_16bit,
                                    const uint8_t *data, uint16_t len)
{
    if (bus == NULL || !bus->initialized || dev_addr_7bit > 0x7Fu || (len > 0u && data == NULL))
        return BSP_ERR_INVALID_ARG;

    soft_i2c_start(bus);
    if (!soft_i2c_write_byte(bus, (uint8_t)(dev_addr_7bit << 1)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }

    if (reg_16bit && !soft_i2c_write_byte(bus, (uint8_t)(reg_addr >> 8)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }
    if (!soft_i2c_write_byte(bus, (uint8_t)(reg_addr & 0xFFu)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }

    for (uint16_t i = 0u; i < len; ++i)
    {
        if (!soft_i2c_write_byte(bus, data[i]))
        {
            soft_i2c_stop(bus);
            return BSP_ERR_IO;
        }
    }

    soft_i2c_stop(bus);
    return BSP_OK;
}

bsp_status_t bsp_soft_i2c_mem_read(bsp_soft_i2c_t *bus, uint8_t dev_addr_7bit,
                                   uint16_t reg_addr, bool reg_16bit,
                                   uint8_t *data, uint16_t len)
{
    if (bus == NULL || !bus->initialized || dev_addr_7bit > 0x7Fu || data == NULL || len == 0u)
        return BSP_ERR_INVALID_ARG;

    soft_i2c_start(bus);
    if (!soft_i2c_write_byte(bus, (uint8_t)(dev_addr_7bit << 1)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }

    if (reg_16bit && !soft_i2c_write_byte(bus, (uint8_t)(reg_addr >> 8)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }
    if (!soft_i2c_write_byte(bus, (uint8_t)(reg_addr & 0xFFu)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }

    if (bus->cfg.sccb_mode)
        soft_i2c_stop(bus);

    soft_i2c_start(bus);
    if (!soft_i2c_write_byte(bus, (uint8_t)((dev_addr_7bit << 1) | 0x01u)))
    {
        soft_i2c_stop(bus);
        return BSP_ERR_IO;
    }

    for (uint16_t i = 0u; i < len; ++i)
        data[i] = soft_i2c_read_byte(bus, (i + 1u) < len);

    soft_i2c_stop(bus);
    return BSP_OK;
}
