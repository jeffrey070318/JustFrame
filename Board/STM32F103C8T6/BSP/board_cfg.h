/**
 * @file board_cfg.h
 * @brief STM32F103C8T6 最小系统板硬件资源别名（可选引用）；外接引脚可直接使用 BSP_PIN(port, num)。
 */

#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "bsp_gpio.h"

#define BOARD_CPU_FREQ_MHZ 72u
#define BOARD_PIN_LED      BSP_PIN(C, 13)

#endif
