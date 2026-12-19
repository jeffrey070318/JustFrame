/**
 * @file board_cfg.h
 * @brief 立创天猛星 MSPM0G3507 开发板硬件资源别名（与 board.json / ti_msp_dl_config.h 对应）。
 */

#ifndef BOARD_CFG_H
#define BOARD_CFG_H

#include "bsp_adc.h"
#include "bsp_gpio.h"
#include "bsp_i2c.h"
#include "bsp_spi.h"
#include "bsp_uart.h"

#define BOARD_CPU_FREQ_MHZ 80u

/* 板载与扩展指示灯、有源蜂鸣器（低电平有效）与按键（内部上拉，低电平按下）。 */
#define BOARD_PIN_LED       BSP_PIN(B, 22)
#define BOARD_PIN_LED3      BSP_PIN(B, 25)
#define BOARD_PIN_LED4      BSP_PIN(B, 26)
#define BOARD_PIN_BUZZER    BSP_PIN(B, 13)
#define BOARD_PIN_BOARD_KEY BSP_PIN(B, 21)
#define BOARD_PIN_KEY1      BSP_PIN(B, 16)
#define BOARD_PIN_KEY2      BSP_PIN(A, 14)
#define BOARD_PIN_KEY3      BSP_PIN(A, 15)

/* 直流电机方向与正交编码器 EXTI 引脚。 */
#define BOARD_PIN_AIN1      BSP_PIN(A, 17)
#define BOARD_PIN_AIN2      BSP_PIN(A, 16)
#define BOARD_PIN_BIN1      BSP_PIN(B, 4)
#define BOARD_PIN_BIN2      BSP_PIN(B, 1)
#define BOARD_PIN_ENC_L_A   BSP_PIN(A, 12)
#define BOARD_PIN_ENC_L_B   BSP_PIN(A, 13)
#define BOARD_PIN_ENC_R_A   BSP_PIN(B, 20)
#define BOARD_PIN_ENC_R_B   BSP_PIN(B, 23)

/* 8 路多路复用数字灰度引脚。 */
#define BOARD_PIN_GRAY_AD0  BSP_PIN(B, 18)
#define BOARD_PIN_GRAY_AD1  BSP_PIN(B, 17)
#define BOARD_PIN_GRAY_AD2  BSP_PIN(B, 19)
#define BOARD_PIN_GRAY_OUT  BSP_PIN(B, 24)

/* 串口逻辑端口（UART1=UART0 PA10/PA11，UART2=UART1 PA8/PA9，UART3=UART2 PB15/PA22）。 */
#define BOARD_UART_DEBUG    BSP_UART_1
#define BOARD_UART_ZDT      BSP_UART_2
#define BOARD_UART_VISION   BSP_UART_3

/* I2C 逻辑总线（I2C1=I2C0 PA31/PA28，I2C2=I2C1 PB2/PB3）。 */
#define BOARD_I2C_OLED      BSP_I2C_1
#define BOARD_I2C_IMU       BSP_I2C_2

/* SPI 逻辑总线（按需在 bsp_spi_open 时初始化：SPI1=SPI0 PA6/PA5/PA4，SPI2=SPI1 PB9/PB8/PB7）。 */
#define BOARD_SPI_0         BSP_SPI_1
#define BOARD_SPI_1         BSP_SPI_2

/* ADC 逻辑单元（按需在 bsp_adc_open/calibrate 时上电：ADC1=ADC0，ADC2=ADC1）。 */
#define BOARD_ADC_0         BSP_ADC_1
#define BOARD_ADC_1         BSP_ADC_2

/* PWM 逻辑定时器与通道（1=TIMA0 PA0/PA1，6=TIMG6 PA29，7=TIMG7 PA26）。 */
#define BOARD_PWM_MOTOR_TIMER   1u
#define BOARD_PWM_MOTOR_L_CH    1u
#define BOARD_PWM_MOTOR_R_CH    2u
#define BOARD_PWM_SERVO1_TIMER  6u
#define BOARD_PWM_SERVO2_TIMER  7u
#define BOARD_PWM_SERVO_CH      1u

/* 周期中断定时器逻辑序号（与 PWM 定时器隔离）。 */
#define BOARD_TIM_G0        1u
#define BOARD_TIM_A1        2u
#define BOARD_TIM_G8        3u
#define BOARD_TIM_G12       4u

#endif
