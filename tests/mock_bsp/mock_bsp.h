/**
 * @file mock_bsp.h
 * @brief 主机单元测试用 BSP 内存桩控制接口，支持模拟 CAN/UART 注入、PWM 观测与 DWT 时间推进。
 */

#ifndef MOCK_BSP_H
#define MOCK_BSP_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_adc.h"
#include "bsp_can.h"
#include "bsp_gpio.h"
#include "bsp_pwm.h"
#include "bsp_tim.h"
#include "bsp_uart.h"

#define MOCK_CAN_TX_LOG_CAP 64u

typedef struct
{
    bsp_can_bus_t bus;
    uint32_t id;
    uint8_t len;
    bool is_ext;
    bool is_fd;
    uint8_t data[64];
} mock_can_tx_record_t;

typedef struct
{
    uint8_t timer_id;
    uint8_t channel;
    bool running;
    float period_s;
    float freq_hz;
    float duty_ratio;
    uint32_t set_period_calls;
    uint32_t set_duty_calls;
} mock_pwm_state_t;

/* 清空所有 Mock BSP 状态、注册设备、发送记录与虚拟时钟。 */
void mock_bsp_reset(void);

/* 虚拟 DWT 时间控制。 */
void mock_bsp_dwt_set_us(uint64_t now_us);
void mock_bsp_dwt_advance_ms(uint32_t delta_ms);

/* CAN 帧注入与发送捕获。 */
void mock_bsp_can_inject(bsp_can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t len);
uint32_t mock_bsp_can_tx_count(void);
const mock_can_tx_record_t *mock_bsp_can_tx_at(uint32_t index);
void mock_bsp_can_clear_tx(void);
void mock_bsp_can_set_tx_fail(bool should_fail);

/* UART 接收注入。 */
void mock_bsp_uart_inject(bsp_uart_port_t port, const uint8_t *data, uint16_t len);

/* PWM 状态观测。 */
const mock_pwm_state_t *mock_bsp_pwm_state(const bsp_pwm_dev_t *dev);

/* GPIO 电平注入与观测。 */
void mock_bsp_gpio_set_level(bsp_gpio_pin_t pin, bool high);
bool mock_bsp_gpio_get_level(bsp_gpio_pin_t pin);

/* ADC 通道原始值注入。 */
void mock_bsp_adc_set_value(bsp_adc_unit_t unit, uint8_t channel, uint16_t raw_value);

#endif
