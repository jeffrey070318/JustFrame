/**
 * @file test_framework_smoke.c
 * @brief 验证主机测试环境下 Common/Bsp 全部中性接口头可脱离任何 MCU HAL 零警告编译。
 */

#include <stdio.h>
#include "bsp_can.h"
#include "bsp_dcache.h"
#include "bsp_dwt.h"
#include "bsp_gpio.h"
#include "bsp_i2c.h"
#include "bsp_pwm.h"
#include "bsp_spi.h"
#include "bsp_status.h"
#include "bsp_uart.h"
#include "bsp_usb.h"
#include "jf_hal.h"

int main(void)
{
#ifndef JF_HOST_TEST
    fprintf(stderr, "缺少 JF_HOST_TEST 宏定义\n");
    return 1;
#else
    const bsp_can_dev_cfg_t can_cfg = {
        .bus = BSP_CAN_BUS_1,
        .tx_id = 0x200u,
        .rx_id = 0x201u,
        .rx_mask = 0x7FFu,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = NULL,
        .ctx = NULL,
    };
    const bsp_uart_cfg_t uart_cfg = {
        .port = BSP_UART_5,
        .baudrate = 100000u,
        .data_bits = 8u,
        .parity = BSP_UART_PARITY_EVEN,
        .stop_bits = BSP_UART_STOPBITS_1,
        .rx_buf = NULL,
        .rx_buf_size = 18u,
        .rx_cb = NULL,
        .ctx = NULL,
    };
    const bsp_pwm_cfg_t pwm_cfg = {
        .timer_id = 12u,
        .channel = 2u,
        .period_s = 0.001f,
        .duty_ratio = 0.5f,
    };
    const bsp_spi_cfg_t spi_cfg = {
        .bus = BSP_SPI_2,
        .cs_pin = BSP_GPIO_PIN_NONE,
        .cs_active_low = true,
        .mode = BSP_SPI_MODE_BLOCKING,
        .timeout_ms = 10u,
        .done_cb = NULL,
        .ctx = NULL,
    };
    const bsp_i2c_cfg_t i2c_cfg = {
        .bus = BSP_I2C_2,
        .dev_addr_7bit = 0x29u,
        .mode = BSP_I2C_MODE_BLOCKING,
        .timeout_ms = 10u,
        .done_cb = NULL,
        .ctx = NULL,
    };
    const bsp_usb_cfg_t usb_cfg = {
        .rx_cb = NULL,
        .tx_done_cb = NULL,
        .ctx = NULL,
    };

    const bsp_gpio_pin_t demo_pin = BSP_PIN(C, 15);
    if (BSP_PIN_PORT(demo_pin) != BSP_GPIO_PORT_C || BSP_PIN_NUM(demo_pin) != 15u ||
        can_cfg.bus != BSP_CAN_BUS_1 || uart_cfg.baudrate != 100000u ||
        pwm_cfg.channel != 2u || spi_cfg.cs_pin != BSP_GPIO_PIN_NONE ||
        i2c_cfg.dev_addr_7bit != 0x29u || usb_cfg.ctx != NULL || BSP_OK != 0)
    {
        return 1;
    }
    return 0;
#endif
}
