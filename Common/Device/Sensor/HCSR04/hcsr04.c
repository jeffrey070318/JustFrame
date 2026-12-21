/**
 * @file hcsr04.c
 * @brief HC-SR04 非阻塞超声波测距驱动实现。
 */

#include "hcsr04.h"
#include "bsp_dwt.h"
#include <stddef.h>
#include <string.h>

#define HCSR04_TIMEOUT_US 30000u

static void hcsr04_echo_exti_cb(bsp_gpio_pin_t pin, void *ctx)
{
    hcsr04_t *dev = (hcsr04_t *)ctx;
    if (dev == NULL || !dev->initialized)
        return;

    const uint64_t now_us = bsp_dwt_now_us();
    const bool high = bsp_gpio_read(pin);

    if (high)
    {
        dev->rise_us = now_us;
        dev->waiting_fall = true;
        return;
    }

    if (!dev->waiting_fall)
        return;

    dev->waiting_fall = false;
    dev->measuring = false;
    const uint64_t tof_us = (now_us >= dev->rise_us) ? (now_us - dev->rise_us) : 0u;
    /* 声速 343 m/s 往返：dist = tof_us * 1e-6 * 343 / 2 = tof_us * 0.0001715 m。 */
    const float d = (float)tof_us * 0.0001715f;
    if (d >= dev->cfg.min_dist_m && d <= dev->cfg.max_dist_m)
    {
        dev->dist_m = d;
        dev->valid = true;
    }
    else
    {
        dev->valid = false;
    }
}

bsp_status_t hcsr04_init(hcsr04_t *dev, const hcsr04_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL ||
        cfg->trig_pin == BSP_GPIO_PIN_NONE || cfg->echo_pin == BSP_GPIO_PIN_NONE)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.min_dist_m <= 0.0f)
        dev->cfg.min_dist_m = 0.02f;
    if (dev->cfg.max_dist_m <= dev->cfg.min_dist_m)
        dev->cfg.max_dist_m = 4.00f;

    (void)bsp_gpio_write(dev->cfg.trig_pin, false);
    const bsp_status_t st = bsp_gpio_register_exti(dev->cfg.echo_pin, hcsr04_echo_exti_cb, dev);
    if (st != BSP_OK)
        return st;

    dev->initialized = true;
    return BSP_OK;
}

bsp_status_t hcsr04_trigger(hcsr04_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return BSP_ERR_INVALID_ARG;

    const uint64_t now_us = bsp_dwt_now_us();
    if (dev->measuring && (now_us - dev->rise_us) < HCSR04_TIMEOUT_US)
        return BSP_ERR_BUSY;

    dev->measuring = true;
    dev->waiting_fall = false;
    dev->rise_us = now_us;

    (void)bsp_gpio_write(dev->cfg.trig_pin, true);
    bsp_dwt_delay_us(12u);
    (void)bsp_gpio_write(dev->cfg.trig_pin, false);
    return BSP_OK;
}

bool hcsr04_get_distance(const hcsr04_t *dev, float *dist_m_out)
{
    if (dev == NULL || !dev->initialized || !dev->valid || dist_m_out == NULL)
        return false;
    *dist_m_out = dev->dist_m;
    return true;
}
