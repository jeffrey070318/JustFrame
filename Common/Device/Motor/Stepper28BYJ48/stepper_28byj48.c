/**
 * @file stepper_28byj48.c
 * @brief 28BYJ-48 四相步进电机半步/双相全步定时换相实现。
 */

#include "stepper_28byj48.h"
#include <stddef.h>
#include <string.h>

#if defined(__arm__) && !defined(JF_HOST_TEST)
static inline uint32_t stepper_irq_lock(void)
{
    uint32_t primask;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    return primask;
}

static inline void stepper_irq_unlock(uint32_t primask)
{
    __asm volatile("msr primask, %0" : : "r"(primask) : "memory");
}
#else
static inline uint32_t stepper_irq_lock(void) { return 0u; }
static inline void stepper_irq_unlock(uint32_t primask) { (void)primask; }
#endif

/* 奇数相位 1/3/5/7 对应双相全步 {0x3, 0x6, 0xC, 0x9}，步进 2 即为四拍高力矩模式。 */
static const uint8_t s_half_step_seq[8] = {1u, 3u, 2u, 6u, 4u, 12u, 8u, 9u};

static void stepper_write_coils(const stepper_28byj48_t *dev, uint8_t mask)
{
    for (uint8_t i = 0u; i < 4u; ++i)
        (void)bsp_gpio_write(dev->cfg.coil_pins[i], (mask & (uint8_t)(1u << i)) != 0u);
}

static void stepper_ramp_step(stepper_28byj48_t *dev)
{
    if (dev->accel_per_ms == 0u || dev->speed == dev->target_speed)
        return;

    const int16_t prev = dev->speed;
    const int32_t diff = (int32_t)dev->target_speed - (int32_t)dev->speed;
    const int32_t step = (int32_t)dev->accel_per_ms;

    if (diff > step)
        dev->speed = (int16_t)(dev->speed + step);
    else if (diff < -step)
        dev->speed = (int16_t)(dev->speed - step);
    else
        dev->speed = dev->target_speed;

    if ((dev->speed > 0 && prev < 0) || (dev->speed < 0 && prev > 0))
        dev->accumulator = 0u;

    if (dev->speed == 0)
    {
        dev->accumulator = 0u;
        stepper_write_coils(dev, 0u);
    }
}

bsp_status_t stepper_28byj48_init(stepper_28byj48_t *dev, const stepper_28byj48_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL)
        return BSP_ERR_INVALID_ARG;

    for (uint8_t i = 0u; i < 4u; ++i)
    {
        if (cfg->coil_pins[i] == BSP_GPIO_PIN_NONE)
            return BSP_ERR_INVALID_ARG;
        for (uint8_t j = 0u; j < i; ++j)
        {
            if (cfg->coil_pins[i] == cfg->coil_pins[j])
                return BSP_ERR_INVALID_ARG;
        }
    }

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.tick_hz == 0u)
        dev->cfg.tick_hz = STEPPER_28BYJ48_DEFAULT_TICK_HZ;
    if (dev->cfg.tick_hz < 1000u)
        return BSP_ERR_INVALID_ARG;
    if (dev->cfg.max_step_hz == 0u)
        dev->cfg.max_step_hz = STEPPER_28BYJ48_MAX_STEP_HZ;
    if (dev->cfg.cmd_timeout_ms == 0u)
        dev->cfg.cmd_timeout_ms = STEPPER_28BYJ48_DEFAULT_TIMEOUT_MS;

    dev->ticks_per_ms = (uint16_t)(dev->cfg.tick_hz / 1000u);
    dev->timeout_ticks = (uint32_t)dev->cfg.cmd_timeout_ms * (uint32_t)dev->ticks_per_ms;
    dev->accel_per_ms = (dev->cfg.accel_hz_per_s > 0u)
                            ? (uint16_t)(((uint32_t)dev->cfg.accel_hz_per_s + 999u) / 1000u)
                            : 0u;
    dev->phase = 7u;
    dev->initialized = true;
    stepper_write_coils(dev, 0u);
    return BSP_OK;
}

void stepper_28byj48_set_speed(stepper_28byj48_t *dev, int16_t step_hz)
{
    if (dev == NULL || !dev->initialized)
        return;

    const int16_t max_hz = (int16_t)dev->cfg.max_step_hz;
    if (step_hz > max_hz)
        step_hz = max_hz;
    if (step_hz < -max_hz)
        step_hz = (int16_t)(-max_hz);

    const uint32_t key = stepper_irq_lock();
    dev->target_speed = step_hz;
    dev->command_age = 0u;
    if (dev->accel_per_ms == 0u)
    {
        if ((step_hz > 0 && dev->speed < 0) || (step_hz < 0 && dev->speed > 0))
            dev->accumulator = 0u;
        dev->speed = step_hz;
        if (step_hz == 0)
        {
            dev->accumulator = 0u;
            stepper_write_coils(dev, 0u);
        }
    }
    stepper_irq_unlock(key);
}

void stepper_28byj48_stop(stepper_28byj48_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return;

    const uint32_t key = stepper_irq_lock();
    dev->target_speed = 0;
    dev->speed = 0;
    dev->accumulator = 0u;
    dev->command_age = 0u;
    dev->accel_div = 0u;
    stepper_write_coils(dev, 0u);
    stepper_irq_unlock(key);
}

int32_t stepper_28byj48_get_steps(const stepper_28byj48_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return 0;

    const uint32_t key = stepper_irq_lock();
    const int32_t steps = dev->step_count;
    stepper_irq_unlock(key);
    return steps;
}

void stepper_28byj48_tick(stepper_28byj48_t *dev)
{
    if (dev == NULL || !dev->initialized)
        return;

    if (dev->speed == 0 && dev->target_speed == 0)
        return;

    if (++dev->command_age >= dev->timeout_ticks)
    {
        dev->target_speed = 0;
        dev->speed = 0;
        dev->accumulator = 0u;
        dev->accel_div = 0u;
        stepper_write_coils(dev, 0u);
        return;
    }

    if (++dev->accel_div >= dev->ticks_per_ms)
    {
        dev->accel_div = 0u;
        stepper_ramp_step(dev);
    }

    if (dev->speed == 0)
        return;

    const uint32_t threshold = dev->cfg.full_step ? (2u * dev->cfg.tick_hz) : dev->cfg.tick_hz;
    const uint8_t step_delta = dev->cfg.full_step ? 2u : 1u;
    const int16_t drive_speed = dev->cfg.reverse ? (int16_t)(-dev->speed) : dev->speed;
    const uint32_t abs_speed = (uint32_t)(dev->speed < 0 ? -dev->speed : dev->speed);

    dev->accumulator += abs_speed;
    if (dev->accumulator >= threshold)
    {
        dev->accumulator -= threshold;
        const uint8_t dir_step = (drive_speed > 0) ? step_delta : (uint8_t)(8u - step_delta);
        dev->phase = (uint8_t)((dev->phase + dir_step) & 7u);
        dev->step_count += (dev->speed > 0) ? (int32_t)step_delta : -(int32_t)step_delta;
        stepper_write_coils(dev, s_half_step_seq[dev->phase]);
    }
}
