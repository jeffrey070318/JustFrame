/**
 * @file jf_bsp_pwm.c
 * @brief DM_MC02_H723 PWM 通道驱动，按 STM32H7 RM0468 时钟树动态重算预分频与重载值。
 */

#include "jf_bsp_pwm.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include "tim.h"

#define JF_PWM_POOL_SIZE 8u

struct jf_pwm_dev
{
    TIM_HandleTypeDef *htim;
    uint32_t channel;
    uint32_t tclk_hz;
    float period_s;
    float duty_ratio;
};

static struct jf_pwm_dev s_pwm_pool[JF_PWM_POOL_SIZE];
static uint8_t s_pwm_count;

static TIM_HandleTypeDef *pwm_resolve_timer(uint8_t timer_id)
{
    switch (timer_id)
    {
    case 3u:
        return &htim3;
    case 12u:
        return &htim12;
    default:
        return NULL;
    }
}

static bool pwm_resolve_channel(uint8_t channel, uint32_t *hal_channel)
{
    switch (channel)
    {
    case 1u:
        *hal_channel = TIM_CHANNEL_1;
        return true;
    case 2u:
        *hal_channel = TIM_CHANNEL_2;
        return true;
    case 3u:
        *hal_channel = TIM_CHANNEL_3;
        return true;
    case 4u:
        *hal_channel = TIM_CHANNEL_4;
        return true;
    default:
        return false;
    }
}

static bool pwm_is_apb2_timer(const TIM_TypeDef *instance)
{
    return instance == TIM1 || instance == TIM8 ||
           instance == TIM15 || instance == TIM16 || instance == TIM17;
}

static uint32_t pwm_apb_timer_clock(uint32_t pclk, uint32_t ppre_bits)
{
    /* STM32H7 RM0468：TIMPRE=0 时非 1 分频为 2*PCLK；TIMPRE=1 且分频 >=4 时为 4*PCLK。 */
    const uint32_t timpre = READ_BIT(RCC->CFGR, RCC_CFGR_TIMPRE);
    if (ppre_bits == 0u)
        return pclk;
    if (timpre != 0u && ppre_bits >= 5u)
        return pclk * 4u;
    return pclk * 2u;
}

static uint32_t pwm_timer_clock_hz(const TIM_HandleTypeDef *htim)
{
    if (htim == NULL || htim->Instance == NULL)
        return 0u;

    if (pwm_is_apb2_timer(htim->Instance))
    {
        const uint32_t ppre2 = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE2) >> RCC_D2CFGR_D2PPRE2_Pos;
        return pwm_apb_timer_clock(HAL_RCC_GetPCLK2Freq(), ppre2);
    }

    const uint32_t ppre1 = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) >> RCC_D2CFGR_D2PPRE1_Pos;
    return pwm_apb_timer_clock(HAL_RCC_GetPCLK1Freq(), ppre1);
}

static bool pwm_is_32bit_timer(const TIM_HandleTypeDef *htim)
{
#if defined(IS_TIM_32B_COUNTER_INSTANCE)
    return IS_TIM_32B_COUNTER_INSTANCE(htim->Instance);
#else
    return htim->Instance->ARR > 0xFFFFu;
#endif
}

jf_pwm_dev_t *jf_pwm_open(const jf_pwm_cfg_t *cfg)
{
    uint32_t hal_channel = 0u;
    if (cfg == NULL || !pwm_resolve_channel(cfg->channel, &hal_channel) ||
        s_pwm_count >= JF_PWM_POOL_SIZE)
        return NULL;

    TIM_HandleTypeDef *htim = pwm_resolve_timer(cfg->timer_id);
    if (htim == NULL || htim->Instance == NULL)
        return NULL;

    const uint32_t tclk = pwm_timer_clock_hz(htim);
    if (tclk == 0u)
        return NULL;

    struct jf_pwm_dev *dev = &s_pwm_pool[s_pwm_count];
    dev->htim = htim;
    dev->channel = hal_channel;
    dev->tclk_hz = tclk;
    dev->period_s = 0.001f;
    dev->duty_ratio = 0.0f;

    if (HAL_TIM_PWM_Start(dev->htim, dev->channel) != HAL_OK)
        return NULL;

    if (cfg->period_s > 0.0f)
        (void)jf_pwm_set_period_s(dev, cfg->period_s);
    (void)jf_pwm_set_duty(dev, cfg->duty_ratio);

    s_pwm_count++;
    return dev;
}

jf_status_t jf_pwm_start(jf_pwm_dev_t *dev)
{
    if (dev == NULL)
        return JF_ERR_INVALID_ARG;
    return HAL_TIM_PWM_Start(dev->htim, dev->channel) == HAL_OK ? JF_OK : JF_ERR_IO;
}

jf_status_t jf_pwm_stop(jf_pwm_dev_t *dev)
{
    if (dev == NULL)
        return JF_ERR_INVALID_ARG;
    return HAL_TIM_PWM_Stop(dev->htim, dev->channel) == HAL_OK ? JF_OK : JF_ERR_IO;
}

jf_status_t jf_pwm_set_duty(jf_pwm_dev_t *dev, float duty_ratio)
{
    if (dev == NULL)
        return JF_ERR_INVALID_ARG;

    if (!isfinite(duty_ratio) || duty_ratio < 0.0f)
        duty_ratio = 0.0f;
    if (duty_ratio > 1.0f)
        duty_ratio = 1.0f;

    dev->duty_ratio = duty_ratio;
    const uint32_t arr = dev->htim->Instance->ARR;
    __HAL_TIM_SET_COMPARE(dev->htim, dev->channel, (uint32_t)(duty_ratio * (float)arr));
    return JF_OK;
}

jf_status_t jf_pwm_set_period_s(jf_pwm_dev_t *dev, float period_s)
{
    if (dev == NULL || !isfinite(period_s) || period_s <= 0.0f)
        return JF_ERR_INVALID_ARG;

    const uint64_t max_ticks = pwm_is_32bit_timer(dev->htim) ? 0x100000000ULL : 0x10000ULL;
    const double total_ticks = (double)period_s * (double)dev->tclk_hz;
    if (total_ticks < 2.0)
        return JF_ERR_INVALID_ARG;

    uint32_t psc_div = 1u;
    if (total_ticks > (double)max_ticks)
    {
        const double need = ceil(total_ticks / (double)max_ticks);
        if (need > 65536.0)
            return JF_ERR_INVALID_ARG;
        psc_div = (uint32_t)need;
    }

    const uint64_t arr_ticks = (uint64_t)llround(total_ticks / (double)psc_div);
    if (arr_ticks < 2u || arr_ticks > max_ticks)
        return JF_ERR_INVALID_ARG;

    const uint32_t new_psc = psc_div - 1u;
    const uint32_t new_arr = (uint32_t)(arr_ticks - 1u);
    dev->period_s = period_s;

    /* 周期未变时不重写寄存器或触发 UG，避免高频周期刷新在蜂鸣器输出上产生杂音。 */
    if (dev->htim->Instance->PSC == new_psc && dev->htim->Instance->ARR == new_arr)
        return JF_OK;

    __HAL_TIM_SET_PRESCALER(dev->htim, new_psc);
    dev->htim->Init.Prescaler = new_psc;
    __HAL_TIM_SET_AUTORELOAD(dev->htim, new_arr);
    dev->htim->Init.Period = new_arr;
    __HAL_TIM_SET_COMPARE(dev->htim, dev->channel, (uint32_t)(dev->duty_ratio * (float)new_arr));
    dev->htim->Instance->CNT = 0u;
    dev->htim->Instance->EGR = TIM_EGR_UG;
    return JF_OK;
}

jf_status_t jf_pwm_set_freq_hz(jf_pwm_dev_t *dev, float freq_hz)
{
    if (!isfinite(freq_hz) || freq_hz <= 0.0f)
        return JF_ERR_INVALID_ARG;
    return jf_pwm_set_period_s(dev, 1.0f / freq_hz);
}
