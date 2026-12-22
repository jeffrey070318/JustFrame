/**
 * @file bsp_soft_i2c.h
 * @brief 基于 bsp_gpio 与 bsp_dwt 的软件模拟 I2C 接口，支持标准 8/16 位寄存器读写与 SCCB 模式。
 */

#ifndef BSP_SOFT_I2C_H
#define BSP_SOFT_I2C_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    bsp_gpio_pin_t scl_pin;
    bsp_gpio_pin_t sda_pin;
    uint16_t half_period_us; /* 半周期延时，单位 us（0 时默认 5 us，约 100 kHz） */
    bool sccb_mode;          /* true 时在写寄存器地址后发送 STOP 再 START（兼容 OV 系列 SCCB） */
} bsp_soft_i2c_cfg_t;

typedef struct
{
    bsp_soft_i2c_cfg_t cfg;
    uint16_t half_period_us;
    bool initialized;
} bsp_soft_i2c_t;

/* 初始化软件 I2C 总线并拉高 SCL/SDA 进入空闲态。 */
bsp_status_t bsp_soft_i2c_init(bsp_soft_i2c_t *bus, const bsp_soft_i2c_cfg_t *cfg);

/* 向 7 位地址从机发送原始字节流。 */
bsp_status_t bsp_soft_i2c_write(bsp_soft_i2c_t *bus, uint8_t dev_addr_7bit,
                                const uint8_t *data, uint16_t len);

/* 从 7 位地址从机读取原始字节流。 */
bsp_status_t bsp_soft_i2c_read(bsp_soft_i2c_t *bus, uint8_t dev_addr_7bit,
                               uint8_t *data, uint16_t len);

/* 写入从机指定寄存器（支持 8 位或 16 位大端寄存器地址）。 */
bsp_status_t bsp_soft_i2c_mem_write(bsp_soft_i2c_t *bus, uint8_t dev_addr_7bit,
                                    uint16_t reg_addr, bool reg_16bit,
                                    const uint8_t *data, uint16_t len);

/* 读取从机指定寄存器（支持 8 位或 16 位大端寄存器地址及 SCCB 停止重发）。 */
bsp_status_t bsp_soft_i2c_mem_read(bsp_soft_i2c_t *bus, uint8_t dev_addr_7bit,
                                   uint16_t reg_addr, bool reg_16bit,
                                   uint8_t *data, uint16_t len);


#ifdef __cplusplus
}
#endif

#endif
