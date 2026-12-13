/**
 * @file jf_bsp_gpio.h
 * @brief 平台无关逻辑引脚读写与外部中断回调接口，具体引脚编号由板级 jf_board_pins.h 定义。
 */

#ifndef JF_BSP_GPIO_H
#define JF_BSP_GPIO_H

#include <stdbool.h>
#include <stdint.h>
#include "jf_bsp_status.h"

typedef uint16_t jf_gpio_pin_id_t;

/* 保留值，表示未绑定物理引脚（如无片选或软件自管片选场景）。 */
#define JF_GPIO_PIN_NONE ((jf_gpio_pin_id_t)0xFFFFu)

/* 外部中断回调，在 EXTI 中断上下文执行，禁止阻塞。 */
typedef void (*jf_gpio_exti_cb_t)(jf_gpio_pin_id_t pin, void *ctx);

jf_status_t jf_gpio_write(jf_gpio_pin_id_t pin, bool high);
jf_status_t jf_gpio_toggle(jf_gpio_pin_id_t pin);
bool jf_gpio_read(jf_gpio_pin_id_t pin);

/* 为板级已开启 EXTI 的引脚注册边沿触发回调；同一引脚重复注册将覆盖旧回调。 */
jf_status_t jf_gpio_register_exti(jf_gpio_pin_id_t pin, jf_gpio_exti_cb_t cb, void *ctx);

#endif
