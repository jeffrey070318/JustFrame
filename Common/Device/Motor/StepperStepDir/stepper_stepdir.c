/**
 * @file stepper_stepdir.c
 * @brief 通用 STEP/DIR/EN 步进电机梯形加减速跟踪驱动实现。
 */

#include "stepper_stepdir.h"
#include "bsp_dwt.h"
#include "math_utils.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

bsp_status_t stepper_sd_init(stepper_sd_t *dev, const stepper_sd_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL ||
        cfg->step_pin == BSP_GPIO_PIN_NONE || cfg->dir_pin == BSP_GPIO_PIN_NONE ||
        cfg->max_speed_sps <= 0.0f || cfg->accel_sps2 <= 0.0f)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (dev->cfg.pos_gain_per_s <= 0.0f)
        dev->cfg.pos_gain_per_s = 20.0f;
    if (dev->cfg.pulse_high_us == 0u)
        dev->cfg.pulse_high_us = 2u;

    (void)bsp_gpio_write(dev->cfg.step_pin, false);
    stepper_sd_set_enable(dev, false);
    dev->initialized = true;
    return BSP_OK;
}

void stepper_sd_set_enable(stepper_sd_t *dev, bool enable)
{
    if (dev == NULL)
        return;
    dev->enabled = enable;
    if (!enable)
    {
        dev->current_sps = 0.0f;
        dev->step_accum = 0.0f;
    }
    if (dev->cfg.en_pin != BSP_GPIO_PIN_NONE)
    {
        const bool level = enable ? !dev->cfg.en_active_low : dev->cfg.en_active_low;
        (void)bsp_gpio_write(dev->cfg.en_pin, level);
    }
}

void stepper_sd_set_target(stepper_sd_t *dev, int32_t target_steps)
{
    if (dev != NULL)
        dev->target_steps = target_steps;
}

void stepper_sd_move_rel(stepper_sd_t *dev, int32_t delta_steps)
{
    if (dev != NULL)
        dev->target_steps += delta_steps;
}

void stepper_sd_zero(stepper_sd_t *dev)
{
    if (dev == NULL)
        return;
    dev->current_steps = 0;
    dev->target_steps = 0;
    dev->current_sps = 0.0f;
    dev->step_accum = 0.0f;
}

int32_t stepper_sd_tick(stepper_sd_t *dev, float dt_s)
{
    if (dev == NULL || !dev->initialized || !dev->enabled || !isfinite(dt_s) || dt_s <= 0.0f)
        return 0;

    const int32_t err_steps = dev->target_steps - dev->current_steps;
    if (err_steps == 0)
    {
        dev->current_sps = 0.0f;
        dev->step_accum = 0.0f;
        return 0;
    }

    const float err = (float)err_steps;
    const float brake_v = sqrtf(2.0f * dev->cfg.accel_sps2 * fabsf(err));
    const float p_v = dev->cfg.pos_gain_per_s * fabsf(err);
    const float v_des = math_sign(err) * fminf(dev->cfg.max_speed_sps, fminf(brake_v, p_v));

    const float dv = math_abs_clamp(v_des - dev->current_sps, dev->cfg.accel_sps2 * dt_s);
    dev->current_sps = math_abs_clamp(dev->current_sps + dv, dev->cfg.max_speed_sps);

    dev->step_accum += dev->current_sps * dt_s;
    int32_t emit = (int32_t)dev->step_accum;
    if (emit == 0 && fabsf(dev->step_accum) < 1.0f && fabsf(err) <= 1.0f)
    {
        emit = err_steps;
        dev->step_accum = 0.0f;
    }
    else
    {
        dev->step_accum -= (float)emit;
    }

    if (emit == 0)
        return 0;

    /* 限幅防止单拍超调越过目标。 */
    if (err_steps > 0 && emit > err_steps)
        emit = err_steps;
    else if (err_steps < 0 && emit < err_steps)
        emit = err_steps;

    const bool forward = (emit > 0);
    const bool dir_level = dev->cfg.dir_invert ? !forward : forward;
    (void)bsp_gpio_write(dev->cfg.dir_pin, dir_level);

    const uint32_t pulses = (uint32_t)(forward ? emit : -emit);
    for (uint32_t i = 0u; i < pulses; ++i)
    {
        (void)bsp_gpio_write(dev->cfg.step_pin, true);
        bsp_dwt_delay_us(dev->cfg.pulse_high_us);
        (void)bsp_gpio_write(dev->cfg.step_pin, false);
        if ((i + 1u) < pulses)
            bsp_dwt_delay_us(dev->cfg.pulse_high_us);
    }

    dev->current_steps += emit;
    return emit;
}

bool stepper_sd_is_idle(const stepper_sd_t *dev)
{
    return (dev == NULL) || !dev->initialized || (dev->current_steps == dev->target_steps);
}
