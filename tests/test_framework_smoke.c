/**
 * @file test_framework_smoke.c
 * @brief 验证主机测试环境下 Common/Bsp 全部中性接口头可脱离任何 MCU HAL 零警告编译。
 */

#include <stdio.h>
#include "jf_bsp_can.h"
#include "jf_bsp_dcache.h"
#include "jf_bsp_dwt.h"
#include "jf_bsp_gpio.h"
#include "jf_bsp_i2c.h"
#include "jf_bsp_pwm.h"
#include "jf_bsp_spi.h"
#include "jf_bsp_status.h"
#include "jf_bsp_uart.h"
#include "jf_bsp_usb.h"
#include "jf_hal.h"

int main(void)
{
#ifndef JF_HOST_TEST
    fprintf(stderr, "缺少 JF_HOST_TEST 宏定义\n");
    return 1;
#else
    const jf_can_dev_cfg_t can_cfg = {
        .bus = JF_CAN_BUS_1,
        .tx_id = 0x200u,
        .rx_id = 0x201u,
        .rx_mask = 0x7FFu,
        .is_ext = false,
        .is_fd = false,
        .rx_cb = NULL,
        .ctx = NULL,
    };
    const jf_uart_cfg_t uart_cfg = {
        .port = JF_UART_5,
        .baudrate = 100000u,
        .data_bits = 8u,
        .parity = JF_UART_PARITY_EVEN,
        .stop_bits = JF_UART_STOPBITS_1,
        .rx_buf = NULL,
        .rx_buf_size = 18u,
        .rx_cb = NULL,
        .ctx = NULL,
    };
    const jf_pwm_cfg_t pwm_cfg = {
        .timer_id = 12u,
        .channel = 2u,
        .period_s = 0.001f,
        .duty_ratio = 0.5f,
    };
    const jf_spi_cfg_t spi_cfg = {
        .bus = JF_SPI_2,
        .cs_pin = JF_GPIO_PIN_NONE,
        .cs_active_low = true,
        .mode = JF_SPI_MODE_BLOCKING,
        .timeout_ms = 10u,
        .done_cb = NULL,
        .ctx = NULL,
    };
    const jf_i2c_cfg_t i2c_cfg = {
        .bus = JF_I2C_2,
        .dev_addr_7bit = 0x29u,
        .mode = JF_I2C_MODE_BLOCKING,
        .timeout_ms = 10u,
        .done_cb = NULL,
        .ctx = NULL,
    };
    const jf_usb_cfg_t usb_cfg = {
        .rx_cb = NULL,
        .tx_done_cb = NULL,
        .ctx = NULL,
    };

    if (can_cfg.bus != JF_CAN_BUS_1 || uart_cfg.baudrate != 100000u ||
        pwm_cfg.channel != 2u || spi_cfg.cs_pin != JF_GPIO_PIN_NONE ||
        i2c_cfg.dev_addr_7bit != 0x29u || usb_cfg.ctx != NULL || JF_OK != 0)
    {
        return 1;
    }
    return 0;
#endif
}
