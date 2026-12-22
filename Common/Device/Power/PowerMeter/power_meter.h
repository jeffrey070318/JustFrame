/**
 * @file power_meter.h
 * @brief 底盘功率计驱动（支持 I2C INA260 与 CAN 功率计含本地缓冲能量积分）。
 */

#ifndef POWER_METER_H
#define POWER_METER_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_can.h"
#include "bsp_i2c.h"
#include "bsp_status.h"
#include "daemon.h"

#ifdef __cplusplus
extern "C" {
#endif

#define INA260_DEFAULT_ADDR 0x40u

typedef struct
{
    float voltage_v;
    float current_a;
    float power_w;
    float buffer_energy_j; /* 本地估算缓冲能量 [J]（CAN 功率计模式） */
    bool valid;
} power_meter_state_t;

typedef struct
{
    bsp_i2c_dev_t *i2c;
    power_meter_state_t state;
    bool initialized;
} ina260_t;

bsp_status_t ina260_init(ina260_t *dev, bsp_i2c_bus_t bus, uint8_t dev_addr_7bit);
bsp_status_t ina260_read(ina260_t *dev);
void ina260_convert_raw(int16_t raw_cur, uint16_t raw_vbus, uint16_t raw_pwr, power_meter_state_t *out);

/* CAN 功率计解析（8B 帧：前 4B float 电压 V，后 4B float 电流 A）与本地缓冲能量积分更新。 */
bool power_meter_parse_can_frame(const uint8_t data[8], power_meter_state_t *state);
void power_meter_update_buffer(power_meter_state_t *state, float power_limit_w,
                               float max_buffer_j, float dt_s);

/* CAN 功率计完整设备封装（自动注册 bsp_can 接收回调与可选 daemon 离线监控）。 */
typedef struct
{
    bsp_can_bus_t bus;
    uint32_t rx_id;
    uint32_t daemon_timeout_ms;
    daemon_group_t daemon_group;
} power_meter_can_cfg_t;

typedef struct
{
    power_meter_can_cfg_t cfg;
    bsp_can_dev_t *can_dev;
    daemon_dev_t *daemon;
    power_meter_state_t state;
    uint32_t rx_count;
    bool initialized;
} power_meter_can_t;

bsp_status_t power_meter_can_init(power_meter_can_t *dev, const power_meter_can_cfg_t *cfg);
void power_meter_can_get_state(const power_meter_can_t *dev, power_meter_state_t *out, bool *online_out);


#ifdef __cplusplus
}
#endif

#endif
