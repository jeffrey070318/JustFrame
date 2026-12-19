/**
 * @file bsp_pwm.c
 * @brief MSPM0G3507 PWM 通道驱动（TIMA0 电机两路、TIMG6/TIMG7 舵机两路），支持运行期改频与占空比。
 */

#include "bsp_pwm.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include "ti_msp_dl_config.h"

#define MSPM0_PWM_POOL_SIZE    4u
#define MSPM0_PWM_MAX_LOAD     65535u

struct bsp_pwm_dev
{
    GPTIMER_Regs *timer;
    DL_TIMER_CC_INDEX cc_idx;
    uint32_t bus_clk_hz;
    uint32_t period_ticks;
    float period_s;
    float duty_ratio;
    bool count_up;
    bool running;
};

static struct bsp_pwm_dev s_pwm_pool[MSPM0_PWM_POOL_SIZE];
static uint8_t s_pwm_count;

static const DL_TIMER_CLOCK_DIVIDE s_div_table[8] = {
    DL_TIMER_CLOCK_DIVIDE_1, DL_TIMER_CLOCK_DIVIDE_2,
    DL_TIMER_CLOCK_DIVIDE_3, DL_TIMER_CLOCK_DIVIDE_4,
    DL_TIMER_CLOCK_DIVIDE_5, DL_TIMER_CLOCK_DIVIDE_6,
    DL_TIMER_CLOCK_DIVIDE_7, DL_TIMER_CLOCK_DIVIDE_8,
};

static bool pwm_resolve_hw(uint8_t timer_id, uint8_t channel, GPTIMER_Regs **timer_out,
                           DL_TIMER_CC_INDEX *cc_out, uint32_t *default_load_out,
                           bool *count_up_out)
{
    if (timer_id == 1u)
    {
        if (channel != 1u && channel != 2u)
            return false;
        *timer_out = MOTOR_PWM_INST;
        *cc_out = (channel == 1u) ? GPIO_MOTOR_PWM_C0_IDX : GPIO_MOTOR_PWM_C1_IDX;
        *default_load_out = 4000u;
        *count_up_out = false;
        return true;
    }
    if (timer_id == 6u && channel == 1u)
    {
        *timer_out = SERVO_PWM_1_INST;
        *cc_out = GPIO_SERVO_PWM_1_C0_IDX;
        *default_load_out = 64000u;
        *count_up_out = true;
        return true;
    }
    if (timer_id == 7u && channel == 1u)
    {
        *timer_out = SERVO_PWM_2_INST;
        *cc_out = GPIO_SERVO_PWM_2_C0_IDX;
        *default_load_out = 64000u;
        *count_up_out = true;
        return true;
    }
    return false;
}

static float pwm_clamp_duty(float duty)
{
    if (!isfinite(duty) || duty < 0.0f)
        return 0.0f;
    if (duty > 1.0f)
        return 1.0f;
    return duty;
}

static uint32_t pwm_duty_to_compare(const struct bsp_pwm_dev *dev, float duty)
{
    const float span = (float)dev->period_ticks + 1.0f;
    const float active = span * (dev->count_up ? duty : (1.0f - duty));
    if (active <= 1.0f)
        return 0u;
    if (active >= span)
        return dev->period_ticks;
    return (uint32_t)(active + 0.5f) - 1u;
}

static void pwm_apply_compare(const struct bsp_pwm_dev *dev)
{
    const float effective = dev->running ? dev->duty_ratio : 0.0f;
    DL_Timer_setCaptureCompareValue(dev->timer, pwm_duty_to_compare(dev, effective), dev->cc_idx);
}

static bool pwm_any_peer_running(const GPTIMER_Regs *timer, const struct bsp_pwm_dev *except)
{
    for (uint8_t i = 0u; i < s_pwm_count; ++i)
    {
        if (&s_pwm_pool[i] != except && s_pwm_pool[i].timer == timer && s_pwm_pool[i].running)
            return true;
    }
    return false;
}

bsp_pwm_dev_t *bsp_pwm_open(const bsp_pwm_cfg_t *cfg)
{
    if (cfg == NULL || s_pwm_count >= MSPM0_PWM_POOL_SIZE)
        return NULL;

    GPTIMER_Regs *timer = NULL;
    DL_TIMER_CC_INDEX cc_idx = DL_TIMER_CC_0_INDEX;
    uint32_t default_load = 0u;
    bool count_up = false;
    if (!pwm_resolve_hw(cfg->timer_id, cfg->channel, &timer, &cc_idx, &default_load, &count_up))
        return NULL;

    for (uint8_t i = 0u; i < s_pwm_count; ++i)
    {
        if (s_pwm_pool[i].timer == timer && s_pwm_pool[i].cc_idx == cc_idx)
            return NULL;
    }

    /* TIMA0 / TIMG6 / TIMG7 均位于 MSPM0G3507 PD1，BUSCLK = MCLK (80 MHz)。 */
    struct bsp_pwm_dev *dev = &s_pwm_pool[s_pwm_count++];
    dev->timer = timer;
    dev->cc_idx = cc_idx;
    dev->bus_clk_hz = CPUCLK_FREQ;
    dev->period_ticks = default_load;
    dev->period_s = 0.0f;
    dev->duty_ratio = pwm_clamp_duty(cfg->duty_ratio);
    dev->count_up = count_up;
    dev->running = true;

    if (cfg->period_s > 0.0f)
        (void)bsp_pwm_set_period_s(dev, cfg->period_s);

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pwm_apply_compare(dev);
    DL_Timer_startCounter(dev->timer);
    __set_PRIMASK(primask);
    return dev;
}

bsp_status_t bsp_pwm_start(bsp_pwm_dev_t *dev)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    dev->running = true;
    pwm_apply_compare(dev);
    DL_Timer_startCounter(dev->timer);
    __set_PRIMASK(primask);
    return BSP_OK;
}

bsp_status_t bsp_pwm_stop(bsp_pwm_dev_t *dev)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    dev->running = false;
    pwm_apply_compare(dev);
    if (!pwm_any_peer_running(dev->timer, dev))
        DL_Timer_stopCounter(dev->timer);
    __set_PRIMASK(primask);
    return BSP_OK;
}

bsp_status_t bsp_pwm_set_duty(bsp_pwm_dev_t *dev, float duty_ratio)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;

    const float clamped = pwm_clamp_duty(duty_ratio);
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    dev->duty_ratio = clamped;
    pwm_apply_compare(dev);
    __set_PRIMASK(primask);
    return BSP_OK;
}

bsp_status_t bsp_pwm_set_period_s(bsp_pwm_dev_t *dev, float period_s)
{
    if (dev == NULL || !isfinite(period_s) || period_s <= 0.0f)
        return BSP_ERR_INVALID_ARG;

    const double total_ticks = (double)period_s * (double)dev->bus_clk_hz;
    if (total_ticks < 2.0)
        return BSP_ERR_INVALID_ARG;

    /* 选择满足 period <= 65535 的最小总分频（divideRatio * (prescale + 1)），最大化分辨率。 */
    const double min_div = ceil(total_ticks / (double)MSPM0_PWM_MAX_LOAD);
    if (min_div > 2048.0)
        return BSP_ERR_INVALID_ARG;

    uint32_t best_div_idx = 0u;
    uint32_t best_psc = 0u;
    uint32_t best_total_div = 0xFFFFFFFFu;
    for (uint32_t d = 1u; d <= 8u; ++d)
    {
        uint32_t psc_div = (uint32_t)ceil(min_div / (double)d);
        if (psc_div == 0u)
            psc_div = 1u;
        if (psc_div > 256u)
            continue;
        const uint32_t prod = d * psc_div;
        if (prod < best_total_div)
        {
            best_total_div = prod;
            best_div_idx = d - 1u;
            best_psc = psc_div - 1u;
        }
    }
    if (best_total_div == 0xFFFFFFFFu)
        return BSP_ERR_INVALID_ARG;

    const uint32_t load_ticks = (uint32_t)llround(total_ticks / (double)best_total_div);
    if (load_ticks < 2u || load_ticks > MSPM0_PWM_MAX_LOAD)
        return BSP_ERR_INVALID_ARG;

    const DL_Timer_ClockConfig clk_cfg = {
        .clockSel = DL_TIMER_CLOCK_BUSCLK,
        .divideRatio = s_div_table[best_div_idx],
        .prescale = (uint8_t)best_psc,
    };

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    DL_Timer_setClockConfig(dev->timer, &clk_cfg);
    DL_Timer_setLoadValue(dev->timer, load_ticks);
    dev->period_ticks = load_ticks;
    dev->period_s = period_s;
    pwm_apply_compare(dev);

    /* 同定时器共享分频与 LOAD，同步刷新其余已注册通道比较值。 */
    for (uint8_t i = 0u; i < s_pwm_count; ++i)
    {
        struct bsp_pwm_dev *peer = &s_pwm_pool[i];
        if (peer != dev && peer->timer == dev->timer)
        {
            peer->period_ticks = load_ticks;
            peer->period_s = period_s;
            pwm_apply_compare(peer);
        }
    }
    __set_PRIMASK(primask);
    return BSP_OK;
}

bsp_status_t bsp_pwm_set_freq_hz(bsp_pwm_dev_t *dev, float freq_hz)
{
    if (!isfinite(freq_hz) || freq_hz <= 0.0f)
        return BSP_ERR_INVALID_ARG;
    return bsp_pwm_set_period_s(dev, 1.0f / freq_hz);
}
