/**
 * @file jf_hal.h
 * @brief 芯片中立 HAL 兼容头，由板级构建注入具体 MCU 宏，主机测试时屏蔽芯片头文件。
 */

#ifndef JF_HAL_H
#define JF_HAL_H

#if defined(JF_HOST_TEST)
/* 主机单元测试不引入任何 MCU HAL，由测试桩提供所需类型与接口。 */
#elif defined(STM32H723xx)
#include "stm32h7xx_hal.h"
#elif defined(STM32F407xx) || defined(STM32F427xx)
#include "stm32f4xx_hal.h"
#elif defined(STM32F103xB) || defined(STM32F103xE)
#include "stm32f1xx_hal.h"
#elif defined(__MSPM0G3507__)
#include "ti_msp_dl_config.h"

#ifdef __cplusplus
extern "C" {
#endif
#else
#error "未识别目标平台：请在板卡构建中定义具体 MCU 宏，或开启 JF_HOST_TEST"
#endif


#ifdef __cplusplus
}
#endif

#endif
