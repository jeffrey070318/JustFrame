/**
 * @file board_cfg.h
 * @brief 立创·梁山派·天空星（TKX_F407 / STM32F407VGTx）板载硬件资源别名（可选引用）。
 */

#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_uart.h"

#define BOARD_CPU_FREQ_MHZ 168u

/* 板载固定引脚别名（对应原理图 LED2 / SW2 / W25Qxx #CS，均与 Core/Inc/main.h 一致）。 */
#define BOARD_PIN_LED      BSP_PIN(B, 2) /* 高电平点亮（与 BOOT1 复用，板载 10k 下拉） */
#define BOARD_PIN_KEY      BSP_PIN(A, 0) /* 按下高电平（WKUP 键，板载 10k 下拉） */
#define BOARD_PIN_FLASH_CS BSP_PIN(A, 4) /* SPI Flash 片选，低电平有效 */

/* 板载固定总线别名（调试口 H1 串口与板载 SPI Flash 总线）。 */
#define BOARD_UART_DEBUG    BSP_UART_1 /* PA9(TX) / PA10(RX) */
#define BOARD_SPI_FLASH_BUS BSP_SPI_1  /* PA5(SCK) / PA6(MISO) / PA7(MOSI) */

#endif
