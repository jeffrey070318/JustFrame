/**
 * @file bsp_rs485.h
 * @brief 基于 bsp_uart 与 bsp_gpio（DE/RE 方向引脚）的半双工 RS485 传输接口，零 HAL 依赖。
 */

#ifndef BSP_RS485_H
#define BSP_RS485_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"
#include "bsp_uart.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint32_t tx_frames;
    uint32_t tx_errors;
    uint32_t rx_frames;
    uint32_t rx_bytes;
} bsp_rs485_diag_t;

typedef struct
{
    bsp_uart_cfg_t uart;
    bsp_gpio_pin_t dir_pin;   /* 收发方向控制引脚（DE/RE）；若硬件自动控向可传 BSP_GPIO_PIN_NONE */
    bool tx_high;             /* true 表示高电平为发送态，false 表示低电平为发送态 */
    uint16_t turnaround_us;   /* 方向切换前后保护延时，单位 us（0 表示不额外延时） */
} bsp_rs485_cfg_t;

typedef struct
{
    bsp_rs485_cfg_t cfg;
    bsp_uart_dev_t *uart;
    bsp_uart_rx_cb_t user_rx_cb;
    void *user_ctx;
    bsp_rs485_diag_t diag;
    bool initialized;
} bsp_rs485_t;

/* 初始化半双工 RS485 通道并默认置为接收态。 */
bsp_status_t bsp_rs485_init(bsp_rs485_t *dev, const bsp_rs485_cfg_t *cfg);

/* 切换为发送态阻塞发送整帧数据，并在发完后切回接收态。 */
bsp_status_t bsp_rs485_send(bsp_rs485_t *dev, const uint8_t *data, uint16_t len);

/* 获取只读收发诊断计数。 */
const bsp_rs485_diag_t *bsp_rs485_get_diag(const bsp_rs485_t *dev);


#ifdef __cplusplus
}
#endif

#endif
