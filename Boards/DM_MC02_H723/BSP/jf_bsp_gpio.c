/**
 * @file jf_bsp_gpio.c
 * @brief DM_MC02_H723 逻辑引脚读写与 EXTI 中断分发实现。
 */

#include "jf_bsp_gpio.h"
#include "jf_board_pins.h"
#include <stddef.h>
#include "gpio.h"
#include "main.h"

typedef struct
{
    GPIO_TypeDef *port;
    uint16_t pin_mask;
} gpio_hw_map_t;

typedef struct
{
    jf_gpio_exti_cb_t cb;
    void *ctx;
} gpio_exti_slot_t;

static const gpio_hw_map_t s_pin_map[JF_BOARD_PIN_COUNT] = {
    [JF_PIN_LED_5V]       = {led_5v_GPIO_Port,   led_5v_Pin},
    [JF_PIN_IMU_ACC_CS]   = {ACC_CS_GPIO_Port,   ACC_CS_Pin},
    [JF_PIN_IMU_GYRO_CS]  = {GYRO_CS_GPIO_Port,  GYRO_CS_Pin},
    [JF_PIN_IMU_ACC_INT]  = {ACC_INT_GPIO_Port,  ACC_INT_Pin},
    [JF_PIN_IMU_GYRO_INT] = {GYRO_INT_GPIO_Port, GYRO_INT_Pin},
};

static gpio_exti_slot_t s_exti_slots[JF_BOARD_PIN_COUNT];

jf_status_t jf_gpio_write(jf_gpio_pin_id_t pin, bool high)
{
    if (pin >= JF_BOARD_PIN_COUNT)
        return JF_ERR_INVALID_ARG;

    HAL_GPIO_WritePin(s_pin_map[pin].port, s_pin_map[pin].pin_mask,
                      high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return JF_OK;
}

jf_status_t jf_gpio_toggle(jf_gpio_pin_id_t pin)
{
    if (pin >= JF_BOARD_PIN_COUNT)
        return JF_ERR_INVALID_ARG;

    HAL_GPIO_TogglePin(s_pin_map[pin].port, s_pin_map[pin].pin_mask);
    return JF_OK;
}

bool jf_gpio_read(jf_gpio_pin_id_t pin)
{
    if (pin >= JF_BOARD_PIN_COUNT)
        return false;

    return HAL_GPIO_ReadPin(s_pin_map[pin].port, s_pin_map[pin].pin_mask) == GPIO_PIN_SET;
}

jf_status_t jf_gpio_register_exti(jf_gpio_pin_id_t pin, jf_gpio_exti_cb_t cb, void *ctx)
{
    if (pin >= JF_BOARD_PIN_COUNT)
        return JF_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    s_exti_slots[pin].cb = cb;
    s_exti_slots[pin].ctx = ctx;
    __set_PRIMASK(primask);
    return JF_OK;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    for (uint16_t i = 0u; i < JF_BOARD_PIN_COUNT; ++i)
    {
        if (s_pin_map[i].pin_mask == GPIO_Pin && s_exti_slots[i].cb != NULL)
            s_exti_slots[i].cb(i, s_exti_slots[i].ctx);
    }
}
