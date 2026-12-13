/**
 * @file bsp_gpio.h
 * @brief 平台无关逻辑引脚读写与外部中断回调接口，具体引脚编号由板级 board_pins.h 定义。
 */

#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"

typedef uint16_t bsp_gpio_pin_t;

/* 保留值，表示未绑定物理引脚（如无片选或软件自管片选场景）。 */
#define BSP_GPIO_PIN_NONE ((bsp_gpio_pin_t)0xFFFFu)

/* 外部中断回调，在 EXTI 中断上下文执行，禁止阻塞。 */
typedef void (*bsp_gpio_exti_cb_t)(bsp_gpio_pin_t pin, void *ctx);

bsp_status_t bsp_gpio_write(bsp_gpio_pin_t pin, bool high);
bsp_status_t bsp_gpio_toggle(bsp_gpio_pin_t pin);
bool bsp_gpio_read(bsp_gpio_pin_t pin);

/* 为板级已开启 EXTI 的引脚注册边沿触发回调；同一引脚重复注册将覆盖旧回调。 */
bsp_status_t bsp_gpio_register_exti(bsp_gpio_pin_t pin, bsp_gpio_exti_cb_t cb, void *ctx);

#endif
