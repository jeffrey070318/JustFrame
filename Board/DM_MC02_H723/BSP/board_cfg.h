/**
 * @file board_cfg.h
 * @brief DM_MC02_H723 标准板焊死资源的便捷别名（可选引用）；外接新引脚可直接使用 BSP_PIN(port, num)。
 */

#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "bsp_gpio.h"

#define BOARD_CPU_FREQ_MHZ 480u

/* 板载固定引脚别名（与 Core/Inc/main.h 中引脚定义对应）。 */
#define BOARD_PIN_LED_5V       BSP_PIN(C, 15)
#define BOARD_PIN_IMU_ACC_CS   BSP_PIN(C, 0)
#define BOARD_PIN_IMU_GYRO_CS  BSP_PIN(C, 3)
#define BOARD_PIN_IMU_ACC_INT  BSP_PIN(E, 10)
#define BOARD_PIN_IMU_GYRO_INT BSP_PIN(E, 12)

/* 板载固定 PWM 通道别名（与 Core/Src/tim.c 配置对应）。 */
#define BOARD_PWM_IMU_HEATER_TIMER   3u
#define BOARD_PWM_IMU_HEATER_CHANNEL 4u
#define BOARD_PWM_BUZZER_TIMER       12u
#define BOARD_PWM_BUZZER_CHANNEL     2u

#endif
