/**
 * @file gpio_switch.c
 * @brief 通用开关量执行器与带消抖限位/光电传感器实现。
 */

#include "gpio_switch.h"
#include <stddef.h>
#include <string.h>

bsp_status_t gpio_actuator_init(gpio_actuator_t *act, bsp_gpio_pin_t pin, bool active_high, bool init_on)
{
    if (act == NULL || pin == BSP_GPIO_PIN_NONE)
        return BSP_ERR_INVALID_ARG;
    memset(act, 0, sizeof(*act));
    act->pin = pin;
    act->active_high = active_high;
    act->initialized = true;
    return gpio_actuator_set(act, init_on);
}

bsp_status_t gpio_actuator_set(gpio_actuator_t *act, bool on)
{
    if (act == NULL || !act->initialized)
        return BSP_ERR_INVALID_ARG;
    act->state = on;
    const bool level = on ? act->active_high : !act->active_high;
    return bsp_gpio_write(act->pin, level);
}

bsp_status_t gpio_actuator_toggle(gpio_actuator_t *act)
{
    if (act == NULL || !act->initialized)
        return BSP_ERR_INVALID_ARG;
    return gpio_actuator_set(act, !act->state);
}

bsp_status_t gpio_sensor_init(gpio_sensor_t *sen, bsp_gpio_pin_t pin, bool active_high, uint16_t debounce_ms)
{
    if (sen == NULL || pin == BSP_GPIO_PIN_NONE)
        return BSP_ERR_INVALID_ARG;
    memset(sen, 0, sizeof(*sen));
    sen->pin = pin;
    sen->active_high = active_high;
    sen->debounce_ms = debounce_ms;
    const bool cur = bsp_gpio_read(pin) == active_high;
    sen->raw_candidate = cur;
    sen->triggered = cur;
    sen->initialized = true;
    return BSP_OK;
}

bool gpio_sensor_poll(gpio_sensor_t *sen, uint32_t now_ms)
{
    if (sen == NULL || !sen->initialized)
        return false;

    const bool raw = (bsp_gpio_read(sen->pin) == sen->active_high);
    if (raw != sen->raw_candidate)
    {
        sen->raw_candidate = raw;
        sen->changed_ms = now_ms;
    }
    else if (sen->triggered != raw && (now_ms - sen->changed_ms) >= sen->debounce_ms)
    {
        sen->triggered = raw;
    }

    return sen->triggered;
}
