/**
 * @file board_cfg.h
 * @brief 大疆 C 板（DJI_C_F407 / STM32F407IGHx）焊死硬件资源别名（可选引用）。
 */

#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "bsp_gpio.h"

#define BOARD_CPU_FREQ_MHZ 168u

/* 板载 BMI088 引脚别名（SPI1，与 Core/Inc/main.h 定义对应）。 */
#define BOARD_PIN_IMU_ACC_CS   BSP_PIN(A, 4)
#define BOARD_PIN_IMU_GYRO_CS  BSP_PIN(B, 0)
#define BOARD_PIN_IMU_ACC_INT  BSP_PIN(C, 4)
#define BOARD_PIN_IMU_GYRO_INT BSP_PIN(C, 5)

/* 板载固定 PWM 通道别名（与 Core/Src/tim.c 配置对应）。 */
#define BOARD_PWM_BUZZER_TIMER       4u
#define BOARD_PWM_BUZZER_CHANNEL     3u
#define BOARD_PWM_IMU_HEATER_TIMER   10u
#define BOARD_PWM_IMU_HEATER_CHANNEL 1u
#define BOARD_PWM_RGB_TIMER          5u
#define BOARD_PWM_RGB_B_CHANNEL      1u
#define BOARD_PWM_RGB_G_CHANNEL      2u
#define BOARD_PWM_RGB_R_CHANNEL      3u

#endif
