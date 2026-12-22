/**
 * @file gpio_switch.h
 * @brief 通用开关量执行器（电磁铁/激光/气泵）与带消抖开关量传感器（光电/微动限位）驱动。
 */

#ifndef GPIO_SWITCH_H
#define GPIO_SWITCH_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    bsp_gpio_pin_t pin;
    bool active_high;
    bool state;
    bool initialized;
} gpio_actuator_t;

typedef struct
{
    bsp_gpio_pin_t pin;
    bool active_high;
    uint16_t debounce_ms;
    bool raw_candidate;
    bool triggered;
    uint32_t changed_ms;
    bool initialized;
} gpio_sensor_t;

bsp_status_t gpio_actuator_init(gpio_actuator_t *act, bsp_gpio_pin_t pin, bool active_high, bool init_on);
bsp_status_t gpio_actuator_set(gpio_actuator_t *act, bool on);
bsp_status_t gpio_actuator_toggle(gpio_actuator_t *act);

bsp_status_t gpio_sensor_init(gpio_sensor_t *sen, bsp_gpio_pin_t pin, bool active_high, uint16_t debounce_ms);
bool gpio_sensor_poll(gpio_sensor_t *sen, uint32_t now_ms);


#ifdef __cplusplus
}
#endif

#endif
