/**
 * @file key.h
 * @brief 通用 GPIO 按键消抖与松开触发点击检测驱动（多实例，无 HAL 依赖）。
 */

#ifndef KEY_H
#define KEY_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_gpio.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    KEY_EVENT_NONE = 0,
    KEY_EVENT_CLICK
} key_event_t;

typedef struct
{
    bsp_gpio_pin_t pin;
    bool active_high;
    uint16_t debounce_ms;
} key_cfg_t;

typedef struct
{
    key_cfg_t cfg;
    uint32_t changed_ms;
    bool candidate;
    bool pressed;
    bool armed;
    bool initialized;
} key_t;

/* 输入与上下拉由板级 CubeMX 配置；debounce_ms 必须 > 0。 */
bsp_status_t key_init(key_t *dev, const key_cfg_t *cfg);

/* 消抖后松开返回一次 KEY_EVENT_CLICK，持续长按不重复触发。 */
key_event_t key_scan(key_t *dev, uint32_t now_ms);

/* 返回消抖后的当前物理按压状态。 */
bool key_is_pressed(const key_t *dev);


#ifdef __cplusplus
}
#endif

#endif
