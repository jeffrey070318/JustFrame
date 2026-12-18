/**
 * @file board_cfg.h
 * @brief 大疆 A 板（DJI_A_F427 / STM32F427IIHx）硬件资源别名（可选引用）。
 */

#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "bsp_gpio.h"

#define BOARD_CPU_FREQ_MHZ 168u

/* .ioc 已初始化为推挽输出的板级引脚（PI0、PH10~PH12）。 */
#define BOARD_PIN_OUT_PI0  BSP_PIN(I, 0)
#define BOARD_PIN_OUT_PH10 BSP_PIN(H, 10)
#define BOARD_PIN_OUT_PH11 BSP_PIN(H, 11)
#define BOARD_PIN_OUT_PH12 BSP_PIN(H, 12)

/* .ioc 已配置的 4 路 PWM 输出（TIM4 CH1~CH4）。 */
#define BOARD_PWM_TIMER    4u

#endif
