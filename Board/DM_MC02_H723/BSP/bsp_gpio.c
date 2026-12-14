/**
 * @file bsp_gpio.c
 * @brief DM_MC02_H723 通用 GPIO 与 EXTI 实现，直接解码 BSP_PIN(port, num)，新增引脚无需维护查表。
 */

#include "bsp_gpio.h"
#include <stddef.h>
#include "gpio.h"
#include "main.h"

#define BSP_GPIO_PIN_PER_PORT 16u

typedef struct
{
    bsp_gpio_pin_t pin;
    bsp_gpio_exti_cb_t cb;
    void *ctx;
} gpio_exti_slot_t;

static GPIO_TypeDef *const s_ports[BSP_GPIO_PORT_MAX] = {
#ifdef GPIOA
    [BSP_GPIO_PORT_A] = GPIOA,
#endif
#ifdef GPIOB
    [BSP_GPIO_PORT_B] = GPIOB,
#endif
#ifdef GPIOC
    [BSP_GPIO_PORT_C] = GPIOC,
#endif
#ifdef GPIOD
    [BSP_GPIO_PORT_D] = GPIOD,
#endif
#ifdef GPIOE
    [BSP_GPIO_PORT_E] = GPIOE,
#endif
#ifdef GPIOF
    [BSP_GPIO_PORT_F] = GPIOF,
#endif
#ifdef GPIOG
    [BSP_GPIO_PORT_G] = GPIOG,
#endif
#ifdef GPIOH
    [BSP_GPIO_PORT_H] = GPIOH,
#endif
#ifdef GPIOI
    [BSP_GPIO_PORT_I] = GPIOI,
#endif
#ifdef GPIOJ
    [BSP_GPIO_PORT_J] = GPIOJ,
#endif
#ifdef GPIOK
    [BSP_GPIO_PORT_K] = GPIOK,
#endif
};

/* STM32 每条 EXTI 线（0~15）硬件上同时仅绑定一个端口，按线号 O(1) 分发回调。 */
static gpio_exti_slot_t s_exti_slots[BSP_GPIO_PIN_PER_PORT];

static bool gpio_decode_pin(bsp_gpio_pin_t pin, GPIO_TypeDef **port_out, uint16_t *mask_out,
                            uint8_t *num_out)
{
    if (pin == BSP_GPIO_PIN_NONE)
        return false;

    const bsp_gpio_port_t port_idx = BSP_PIN_PORT(pin);
    const uint8_t num = BSP_PIN_NUM(pin);
    if (port_idx >= BSP_GPIO_PORT_MAX || num >= BSP_GPIO_PIN_PER_PORT || s_ports[port_idx] == NULL)
        return false;

    *port_out = s_ports[port_idx];
    *mask_out = (uint16_t)(1u << num);
    if (num_out != NULL)
        *num_out = num;
    return true;
}

bsp_status_t bsp_gpio_write(bsp_gpio_pin_t pin, bool high)
{
    GPIO_TypeDef *port = NULL;
    uint16_t mask = 0u;
    if (!gpio_decode_pin(pin, &port, &mask, NULL))
        return BSP_ERR_INVALID_ARG;

    HAL_GPIO_WritePin(port, mask, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return BSP_OK;
}

bsp_status_t bsp_gpio_toggle(bsp_gpio_pin_t pin)
{
    GPIO_TypeDef *port = NULL;
    uint16_t mask = 0u;
    if (!gpio_decode_pin(pin, &port, &mask, NULL))
        return BSP_ERR_INVALID_ARG;

    HAL_GPIO_TogglePin(port, mask);
    return BSP_OK;
}

bool bsp_gpio_read(bsp_gpio_pin_t pin)
{
    GPIO_TypeDef *port = NULL;
    uint16_t mask = 0u;
    if (!gpio_decode_pin(pin, &port, &mask, NULL))
        return false;

    return HAL_GPIO_ReadPin(port, mask) == GPIO_PIN_SET;
}

bsp_status_t bsp_gpio_register_exti(bsp_gpio_pin_t pin, bsp_gpio_exti_cb_t cb, void *ctx)
{
    GPIO_TypeDef *port = NULL;
    uint16_t mask = 0u;
    uint8_t line = 0u;
    if (!gpio_decode_pin(pin, &port, &mask, &line))
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_exti_slots[line].pin = pin;
    s_exti_slots[line].cb = cb;
    s_exti_slots[line].ctx = ctx;
    __set_PRIMASK(primask);
    return BSP_OK;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == 0u)
        return;

    const uint8_t line = (uint8_t)__builtin_ctz((unsigned int)GPIO_Pin);
    if (line < BSP_GPIO_PIN_PER_PORT && s_exti_slots[line].cb != NULL)
        s_exti_slots[line].cb(s_exti_slots[line].pin, s_exti_slots[line].ctx);
}
