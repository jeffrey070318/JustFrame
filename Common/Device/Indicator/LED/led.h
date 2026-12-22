/**
 * @file led.h
 * @brief 通用单色 GPIO LED 驱动，支持常灭、常亮与每秒 1~7 次计数短闪模式（故障码/状态提示）。
 */

#ifndef LED_H
#define LED_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LED_MAX_BLINK_COUNT 7u

typedef enum
{
    LED_MODE_OFF = 0,
    LED_MODE_ON,
    LED_MODE_BLINK
} led_mode_t;

typedef struct
{
    bsp_gpio_pin_t pin;
    bool active_high;
} led_cfg_t;

typedef struct
{
    led_cfg_t cfg;
    led_mode_t mode;
    uint32_t cycle_start_ms;
    uint8_t blink_count;
    bool initialized;
} led_t;

bsp_status_t led_init(led_t *dev, const led_cfg_t *cfg);
void led_set_off(led_t *dev);
void led_set_on(led_t *dev);

/* 设置计数短闪模式：count=0 为常亮，1..7 为每 1 s 周期内短闪次数；重复同值不重置相位。 */
bool led_set_blink(led_t *dev, uint8_t count, uint32_t now_ms);

/* 周期刷新输出电平；调用方应在同一任务中调用。 */
void led_update(led_t *dev, uint32_t now_ms);


#ifdef __cplusplus
}
#endif

#endif
