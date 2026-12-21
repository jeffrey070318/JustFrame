/**
 * @file mspm0_board_internal.h
 * @brief MSPM0G3507 板级内部中断派发接口，仅限 Core/Src 与 BSP/ 内部共享。
 */

#ifndef MSPM0_BOARD_INTERNAL_H
#define MSPM0_BOARD_INTERNAL_H

#include <stdint.h>
#include "ti_msp_dl_config.h"
#include "bsp_adc.h"
#include "bsp_spi.h"
#include "bsp_uart.h"

void jf_mspm0_systick_isr(void);
void jf_mspm0_gpio_port_isr(GPIO_Regs *port);
void jf_mspm0_uart_isr(bsp_uart_port_t port);
void jf_mspm0_spi_isr(bsp_spi_bus_t bus);
void jf_mspm0_tim_isr(uint8_t timer_id);
void jf_mspm0_adc_stream_isr(bsp_adc_unit_t unit);

#endif
