/**
 * @file led.c
 * @brief 通用单色 GPIO LED 常亮与计数短闪实现。
 */

#include "led.h"
#include <stddef.h>
#include <string.h>

#define LED_CYCLE_MS 1000u
#define LED_SLOT_MS  120u
#define LED_ON_MS    60u

static void led_write(const led_t *dev, bool on)
{
    const bool high = on ? dev->cfg.active_high : !dev->cfg.active_high;
    (void)bsp_gpio_write(dev->cfg.pin, high);
}

bsp_status_t led_init(led_t *dev, const led_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->pin == BSP_GPIO_PIN_NONE)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    dev->mode = LED_MODE_OFF;
    dev->initialized = true;
    led_write(dev, false);
    return BSP_OK;
}

void led_set_off(led_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return;
    dev->mode = LED_MODE_OFF;
    led_write(dev, false);
}

void led_set_on(led_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return;
    dev->mode = LED_MODE_ON;
    led_write(dev, true);
}

bool led_set_blink(led_t *dev, uint8_t count, uint32_t now_ms)
{
    if (dev == NULL || !dev->initialized || count > LED_MAX_BLINK_COUNT)
        return false;

    if (count == 0u)
    {
        led_set_on(dev);
        return true;
    }

    if (dev->mode != LED_MODE_BLINK || dev->blink_count != count)
    {
        dev->mode = LED_MODE_BLINK;
        dev->blink_count = count;
        dev->cycle_start_ms = now_ms;
    }
    return true;
}

void led_update(led_t *dev, uint32_t now_ms)
{
    if (dev == NULL || !dev->initialized)
        return;

    if (dev->mode == LED_MODE_OFF)
    {
        led_write(dev, false);
        return;
    }
    if (dev->mode == LED_MODE_ON)
    {
        led_write(dev, true);
        return;
    }

    const uint32_t elapsed = (uint32_t)(now_ms - dev->cycle_start_ms);
    const uint32_t phase = elapsed % LED_CYCLE_MS;
    dev->cycle_start_ms += elapsed - phase;

    /* 每组短闪 blink_count 次，组末留出熄灭停顿便于肉眼计数。 */
    const bool on = (phase < (uint32_t)dev->blink_count * LED_SLOT_MS) &&
                    ((phase % LED_SLOT_MS) < LED_ON_MS);
    led_write(dev, on);
}
