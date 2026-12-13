/**
 * @file board_pins.h
 * @brief DM_MC02_H723 标准板逻辑引脚与板载固定外设通道映射表，不暴露 HAL 句柄与寄存器类型。
 */

#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "bsp_gpio.h"

#define BOARD_CPU_FREQ_MHZ 480u

/* 板载固定 PWM 通道（对应 Core/Src/tim.c 配置）。 */
#define BOARD_PWM_IMU_HEATER_TIMER   3u
#define BOARD_PWM_IMU_HEATER_CHANNEL 4u
#define BOARD_PWM_BUZZER_TIMER       12u
#define BOARD_PWM_BUZZER_CHANNEL     2u

/* 板载逻辑引脚编号，与 DM_MC02_H723 Core/Inc/main.h 中引脚定义一一对应。 */
typedef enum
{
    BOARD_PIN_LED_5V = 0,
    BOARD_PIN_IMU_ACC_CS,
    BOARD_PIN_IMU_GYRO_CS,
    BOARD_PIN_IMU_ACC_INT,
    BOARD_PIN_IMU_GYRO_INT,
    BOARD_PIN_COUNT
} board_pin_t;

#endif
