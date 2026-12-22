/**
 * @file tof400c.h
 * @brief TOF400C（VL53L1X）I2C 激光 ToF 测距驱动（7 位地址 0x29，16 位寄存器寻址）。
 */

#ifndef TOF400C_H
#define TOF400C_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_i2c.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TOF400C_I2C_ADDR 0x29u
#define TOF400C_MODEL_ID 0xEACCu

typedef struct
{
    bsp_i2c_bus_t bus;
    uint8_t dev_addr_7bit; /* 0 默认 0x29 */
    uint32_t timeout_ms;
} tof400c_cfg_t;

typedef struct
{
    uint16_t model_id;
    uint16_t dist_mm;
    uint8_t range_status;
    bool valid;
} tof400c_state_t;

typedef struct
{
    tof400c_cfg_t cfg;
    bsp_i2c_dev_t *i2c;
    tof400c_state_t state;
    bool initialized;
} tof400c_t;

bsp_status_t tof400c_init(tof400c_t *dev, const tof400c_cfg_t *cfg);
bsp_status_t tof400c_poll(tof400c_t *dev);
void tof400c_parse_result(const uint8_t raw17[17], tof400c_state_t *out);


#ifdef __cplusplus
}
#endif

#endif
