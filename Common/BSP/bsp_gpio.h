/**
 * @file bsp_gpio.h
 * @brief 平台无关 GPIO 读写与 EXTI 回调接口，使用统一编码 BSP_PIN(port, num) 寻址任意引脚。
 */

#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BSP_GPIO_PORT_A = 0,
    BSP_GPIO_PORT_B = 1,
    BSP_GPIO_PORT_C = 2,
    BSP_GPIO_PORT_D = 3,
    BSP_GPIO_PORT_E = 4,
    BSP_GPIO_PORT_F = 5,
    BSP_GPIO_PORT_G = 6,
    BSP_GPIO_PORT_H = 7,
    BSP_GPIO_PORT_I = 8,
    BSP_GPIO_PORT_J = 9,
    BSP_GPIO_PORT_K = 10,
    BSP_GPIO_PORT_MAX
} bsp_gpio_port_t;

/* 高字节存端口索引（0=A..10=K），低字节存引脚号（STM32 为 0~15，MSPM0 等 32 位端口芯片为 0~31）。 */
typedef uint16_t bsp_gpio_pin_t;

#define BSP_PIN_MAKE(port_enum, num) ((bsp_gpio_pin_t)((((uint16_t)(port_enum)) << 8) | ((uint16_t)(num) & 0xFFu)))
#define BSP_PIN(port, num)           BSP_PIN_MAKE(BSP_GPIO_PORT_##port, (num))
#define BSP_PIN_PORT(pin)            ((bsp_gpio_port_t)((uint16_t)(pin) >> 8))
#define BSP_PIN_NUM(pin)             ((uint8_t)((uint16_t)(pin) & 0xFFu))

/* 保留值，表示未绑定物理引脚（如无片选或软件自管片选场景）。 */
#define BSP_GPIO_PIN_NONE ((bsp_gpio_pin_t)0xFFFFu)

/* 外部中断回调，在 EXTI 中断上下文执行，禁止阻塞。 */
typedef void (*bsp_gpio_exti_cb_t)(bsp_gpio_pin_t pin, void *ctx);

bsp_status_t bsp_gpio_write(bsp_gpio_pin_t pin, bool high);
bsp_status_t bsp_gpio_toggle(bsp_gpio_pin_t pin);
bool bsp_gpio_read(bsp_gpio_pin_t pin);

/* 为已开启 EXTI 的引脚注册边沿触发回调；同 EXTI 线号（0~15）重复注册将覆盖旧回调。 */
bsp_status_t bsp_gpio_register_exti(bsp_gpio_pin_t pin, bsp_gpio_exti_cb_t cb, void *ctx);


#ifdef __cplusplus
}
#endif

#endif
