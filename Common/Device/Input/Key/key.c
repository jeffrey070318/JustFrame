/**
 * @file key.c
 * @brief 通用 GPIO 按键消抖与点击检测实现。
 */

#include "key.h"
#include <stddef.h>
#include <string.h>

static bool key_read_raw_pressed(const key_t *dev)
{
    return bsp_gpio_read(dev->cfg.pin) == dev->cfg.active_high;
}

bsp_status_t key_init(key_t *dev, const key_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->pin == BSP_GPIO_PIN_NONE || cfg->debounce_ms == 0u)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    dev->pressed = key_read_raw_pressed(dev);
    dev->candidate = dev->pressed;
    dev->initialized = true;
    return BSP_OK;
}

key_event_t key_scan(key_t *dev, uint32_t now_ms)
{
    if (dev == NULL || !dev->initialized)
        return KEY_EVENT_NONE;

    const bool raw_pressed = key_read_raw_pressed(dev);
    if (raw_pressed != dev->candidate)
    {
        dev->candidate = raw_pressed;
        dev->changed_ms = now_ms;
    }

    if (dev->candidate == dev->pressed ||
        (uint32_t)(now_ms - dev->changed_ms) < (uint32_t)dev->cfg.debounce_ms)
        return KEY_EVENT_NONE;

    dev->pressed = dev->candidate;
    if (dev->pressed)
    {
        dev->armed = true;
        return KEY_EVENT_NONE;
    }

    if (dev->armed)
    {
        dev->armed = false;
        return KEY_EVENT_CLICK;
    }
    return KEY_EVENT_NONE;
}

bool key_is_pressed(const key_t *dev)
{
    return dev != NULL && dev->initialized && dev->pressed;
}
