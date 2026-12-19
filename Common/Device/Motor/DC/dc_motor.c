/**
 * @file dc_motor.c
 * @brief 带 AB 相正交编码器的 6P 直流电机驱动实现（DRV8701E/TB6612 H 桥与四倍频中断解码）。
 */

#include "dc_motor.h"
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__arm__) && !defined(JF_HOST_TEST)
static inline uint32_t dc_irq_lock(void)
{
    uint32_t primask;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    return primask;
}

static inline void dc_irq_unlock(uint32_t primask)
{
    __asm volatile("msr primask, %0" : : "r"(primask) : "memory");
}
#else
static inline uint32_t dc_irq_lock(void) { return 0u; }
static inline void dc_irq_unlock(uint32_t primask) { (void)primask; }
#endif

#define DC_MOTOR_TWO_PI          6.28318530717958647692f
#define DC_MOTOR_STALL_DUTY_MIN  0.55f
#define DC_MOTOR_STALL_SPEED_MAX 15.0f
#define DC_MOTOR_STALL_TIME_S    0.60f

int8_t dc_motor_decode_ab(uint8_t prev_state, uint8_t curr_state)
{
    static const int8_t s_table[16] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0,
    };
    const uint8_t idx = (uint8_t)(((prev_state & 0x03u) << 2u) | (curr_state & 0x03u));
    return s_table[idx];
}

static uint8_t dc_read_ab(const dc_motor_t *dev)
{
    const uint8_t a = bsp_gpio_read(dev->cfg.enc_a_pin) ? 1u : 0u;
    const uint8_t b = bsp_gpio_read(dev->cfg.enc_b_pin) ? 1u : 0u;
    return (uint8_t)((a << 1u) | b);
}

static void dc_enc_exti_cb(bsp_gpio_pin_t pin, void *ctx)
{
    (void)pin;
    dc_motor_t *dev = (dc_motor_t *)ctx;
    if (dev == NULL || !dev->initialized || !dev->has_encoder)
        return;

    const uint8_t curr = dc_read_ab(dev);
    int8_t step = dc_motor_decode_ab(dev->enc_state, curr);
    if (step == 0 && curr != dev->enc_state)
        dev->enc_invalid++;
    dev->enc_state = curr;

    if (dev->cfg.encoder_reverse)
        step = (int8_t)(-step);
    if (step > 0 && dev->enc_total < INT32_MAX)
        dev->enc_total++;
    if (step < 0 && dev->enc_total > INT32_MIN)
        dev->enc_total--;
}

static void dc_apply_stop_hw(dc_motor_t *dev)
{
    (void)bsp_pwm_set_duty(dev->pwm, 0.0f);
    if (dev->cfg.bridge == DC_MOTOR_BRIDGE_PWM_IN12)
    {
        const bool brake = (dev->cfg.stop_mode == DC_MOTOR_STOP_BRAKE);
        (void)bsp_gpio_write(dev->cfg.dir_pin1, brake);
        (void)bsp_gpio_write(dev->cfg.dir_pin2, brake);
    }
    dev->state.duty_applied = 0.0f;
}

static void dc_apply_output_hw(dc_motor_t *dev, float duty)
{
    if (!isfinite(duty) || duty == 0.0f)
    {
        dc_apply_stop_hw(dev);
        return;
    }

    const float limit = dev->cfg.max_duty;
    if (duty > limit)
        duty = limit;
    if (duty < -limit)
        duty = -limit;

    const bool forward = (duty > 0.0f) != dev->cfg.motor_reverse;
    if (!dev->dir_initialized || forward != dev->last_forward)
    {
        /* 换向瞬间先将占空比清零再切换方向引脚，防止 H 桥直通或反向冲击。 */
        (void)bsp_pwm_set_duty(dev->pwm, 0.0f);
        if (dev->cfg.bridge == DC_MOTOR_BRIDGE_PWM_DIR)
            (void)bsp_gpio_write(dev->cfg.dir_pin1, forward);
        if (dev->cfg.bridge == DC_MOTOR_BRIDGE_PWM_IN12)
        {
            (void)bsp_gpio_write(dev->cfg.dir_pin1, forward);
            (void)bsp_gpio_write(dev->cfg.dir_pin2, !forward);
        }
        dev->last_forward = forward;
        dev->dir_initialized = true;
    }

    (void)bsp_pwm_start(dev->pwm);
    (void)bsp_pwm_set_duty(dev->pwm, fabsf(duty));
    dev->state.duty_applied = duty;
}

bsp_status_t dc_motor_init(dc_motor_t *dev, const dc_motor_cfg_t *cfg)
{
    if (dev == NULL || cfg == NULL || cfg->dir_pin1 == BSP_GPIO_PIN_NONE)
        return BSP_ERR_INVALID_ARG;
    if (cfg->bridge == DC_MOTOR_BRIDGE_PWM_IN12 && cfg->dir_pin2 == BSP_GPIO_PIN_NONE)
        return BSP_ERR_INVALID_ARG;

    const bool has_a = (cfg->enc_a_pin != BSP_GPIO_PIN_NONE);
    const bool has_b = (cfg->enc_b_pin != BSP_GPIO_PIN_NONE);
    if (has_a != has_b)
        return BSP_ERR_INVALID_ARG;
    if (has_a && cfg->enc_a_pin == cfg->enc_b_pin)
        return BSP_ERR_INVALID_ARG;

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;
    if (!isfinite(dev->cfg.max_duty) || dev->cfg.max_duty <= 0.0f || dev->cfg.max_duty > 1.0f)
        dev->cfg.max_duty = 1.0f;
    dev->has_encoder = has_a;

    const bsp_pwm_cfg_t pcfg = {
        .timer_id = cfg->pwm_timer_id,
        .channel = cfg->pwm_channel,
        .period_s = cfg->pwm_period_s,
        .duty_ratio = 0.0f,
    };
    dev->pwm = bsp_pwm_open(&pcfg);
    if (dev->pwm == NULL)
        return BSP_ERR_IO;

    dev->initialized = true;
    dc_apply_stop_hw(dev);

    if (dev->has_encoder)
    {
        const uint32_t key = dc_irq_lock();
        dev->enc_state = dc_read_ab(dev);
        dev->enc_total = 0;
        dev->enc_invalid = 0u;
        dev->last_sample_counts = 0;
        dc_irq_unlock(key);

        if (bsp_gpio_register_exti(cfg->enc_a_pin, dc_enc_exti_cb, dev) != BSP_OK ||
            bsp_gpio_register_exti(cfg->enc_b_pin, dc_enc_exti_cb, dev) != BSP_OK)
        {
            dev->initialized = false;
            return BSP_ERR_IO;
        }
    }

    return BSP_OK;
}

void dc_motor_set_enable(dc_motor_t *dev, bool enable)
{
    if (dev == NULL || !dev->initialized)
        return;

    if (!enable)
    {
        dev->state.enabled = false;
        dev->stall_timer_s = 0.0f;
        dev->state.stalled = false;
        dc_apply_stop_hw(dev);
        return;
    }

    if (dev->has_encoder)
    {
        const uint32_t key = dc_irq_lock();
        dev->last_sample_counts = dev->enc_total;
        dc_irq_unlock(key);
    }
    dev->stall_timer_s = 0.0f;
    dev->state.stalled = false;
    dev->state.enabled = true;
    dc_apply_stop_hw(dev);
}

void dc_motor_stop(dc_motor_t *dev)
{
    dc_motor_set_enable(dev, false);
}

bsp_status_t dc_motor_set_duty(dc_motor_t *dev, float duty)
{
    if (dev == NULL || !dev->initialized || !isfinite(duty))
        return BSP_ERR_INVALID_ARG;

    if (!dev->state.enabled)
    {
        dc_apply_stop_hw(dev);
        return BSP_OK;
    }

    dc_apply_output_hw(dev, duty);
    return BSP_OK;
}

void dc_motor_reset_encoder(dc_motor_t *dev)
{
    if (dev == NULL || !dev->initialized || !dev->has_encoder)
        return;

    const uint32_t key = dc_irq_lock();
    dev->enc_total = 0;
    dev->enc_invalid = 0u;
    dev->enc_state = dc_read_ab(dev);
    dev->last_sample_counts = 0;
    dc_irq_unlock(key);

    dev->state.total_counts = 0;
    dev->state.delta_counts = 0;
    dev->state.speed_counts_s = 0.0f;
    dev->state.speed_rad_s = 0.0f;
    dev->state.angle_rad = 0.0f;
    dev->state.invalid_transitions = 0u;
}

bsp_status_t dc_motor_update(dc_motor_t *dev, float dt_s)
{
    if (dev == NULL || !dev->initialized || !isfinite(dt_s) || dt_s <= 0.0f)
        return BSP_ERR_INVALID_ARG;

    if (dev->has_encoder)
    {
        const uint32_t key = dc_irq_lock();
        const int32_t total = dev->enc_total;
        const uint32_t invalid = dev->enc_invalid;
        dc_irq_unlock(key);

        const int64_t diff = (int64_t)total - (int64_t)dev->last_sample_counts;
        dev->last_sample_counts = total;

        int16_t delta = (int16_t)diff;
        if (diff > INT16_MAX)
            delta = INT16_MAX;
        if (diff < INT16_MIN)
            delta = INT16_MIN;

        dev->state.total_counts = total;
        dev->state.delta_counts = delta;
        dev->state.invalid_transitions = invalid;
        dev->state.speed_counts_s = (float)delta / dt_s;

        if (dev->cfg.counts_per_rev > 0u)
        {
            const float rad_per_count = DC_MOTOR_TWO_PI / (float)dev->cfg.counts_per_rev;
            dev->state.speed_rad_s = dev->state.speed_counts_s * rad_per_count;
            dev->state.angle_rad = (float)total * rad_per_count;
        }
    }

    if (!dev->state.enabled || !dev->has_encoder)
    {
        dev->stall_timer_s = 0.0f;
        dev->state.stalled = false;
        return BSP_OK;
    }

    /* 轻量堵转检测：高占空比但编码器近似静止超过阈值仅置位标志，不强制锁死输出。 */
    if (fabsf(dev->state.duty_applied) >= DC_MOTOR_STALL_DUTY_MIN &&
        fabsf(dev->state.speed_counts_s) <= DC_MOTOR_STALL_SPEED_MAX)
    {
        dev->stall_timer_s += dt_s;
        if (dev->stall_timer_s >= DC_MOTOR_STALL_TIME_S)
            dev->state.stalled = true;
        return BSP_OK;
    }

    dev->stall_timer_s = 0.0f;
    dev->state.stalled = false;
    return BSP_OK;
}

void dc_motor_get_state(const dc_motor_t *dev, dc_motor_state_t *out)
{
    if (out == NULL)
        return;
    memset(out, 0, sizeof(*out));
    if (dev == NULL)
        return;

    const uint32_t key = dc_irq_lock();
    *out = dev->state;
    dc_irq_unlock(key);
}
