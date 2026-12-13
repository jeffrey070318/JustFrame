/**
 * @file jf_bsp_i2c.h
 * @brief 平台无关 I2C 主机从设备接口，支持标准数据收发与寄存器读写。
 */

#ifndef JF_BSP_I2C_H
#define JF_BSP_I2C_H

#include <stdbool.h>
#include <stdint.h>
#include "jf_bsp_status.h"

typedef enum
{
    JF_I2C_1 = 1,
    JF_I2C_2 = 2,
    JF_I2C_3 = 3,
    JF_I2C_4 = 4,
    JF_I2C_MAX
} jf_i2c_bus_t;

typedef enum
{
    JF_I2C_MODE_BLOCKING = 0,
    JF_I2C_MODE_IT,
    JF_I2C_MODE_DMA
} jf_i2c_xfer_mode_t;

typedef struct jf_i2c_dev jf_i2c_dev_t;

/* 异步收发完成回调，在 I2C/DMA 中断上下文执行，禁止阻塞。 */
typedef void (*jf_i2c_done_cb_t)(void *ctx);

/* dev_addr_7bit 为未左移的 7 位从机地址（0x00~0x7F）。 */
typedef struct
{
    jf_i2c_bus_t bus;
    uint8_t dev_addr_7bit;
    jf_i2c_xfer_mode_t mode;
    uint32_t timeout_ms;
    jf_i2c_done_cb_t done_cb;
    void *ctx;
} jf_i2c_cfg_t;

jf_i2c_dev_t *jf_i2c_open(const jf_i2c_cfg_t *cfg);
jf_status_t jf_i2c_transmit(jf_i2c_dev_t *dev, const uint8_t *tx, uint16_t len);
jf_status_t jf_i2c_receive(jf_i2c_dev_t *dev, uint8_t *rx, uint16_t len);

/* 阻塞式读写从机寄存器；mem_addr_16bit 为 false 时按 8 位寄存器地址访问。 */
jf_status_t jf_i2c_mem_write(jf_i2c_dev_t *dev, uint16_t mem_addr, bool mem_addr_16bit,
                             const uint8_t *data, uint16_t len);
jf_status_t jf_i2c_mem_read(jf_i2c_dev_t *dev, uint16_t mem_addr, bool mem_addr_16bit,
                            uint8_t *data, uint16_t len);

#endif
