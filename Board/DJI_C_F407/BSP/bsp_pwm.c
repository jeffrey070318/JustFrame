/**
 * @file bsp_pwm.c
 * @brief DJI_C_F407 PWM 通道驱动，按 STM32F4 RM0090 APB1/APB2 时钟树动态重算预分频与重载值。
 */

#include "bsp_pwm.h"
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include "tim.h"

#define BSP_PWM_POOL_SIZE 12u

struct bsp_pwm_dev
{
    TIM_HandleTypeDef *htim;
    uint32_t channel;
    uint32_t tclk_hz;
    float period_s;
    float duty_ratio;
};

static struct bsp_pwm_dev s_pwm_pool[BSP_PWM_POOL_SIZE];
static uint8_t s_pwm_count;

static TIM_HandleTypeDef *pwm_resolve_timer(uint8_t timer_id)
{
    switch (timer_id)
    {
    case 1u:  return &htim1;
    case 4u:  return &htim4;
    case 5u:  return &htim5;
    case 8u:  return &htim8;
    case 10u: return &htim10;
    default:  return NULL;
    }
}

static bool pwm_resolve_channel(uint8_t channel, uint32_t *hal_channel)
{
    switch (channel)
    {
    case 1u: *hal_channel = TIM_CHANNEL_1; return true;
    case 2u: *hal_channel = TIM_CHANNEL_2; return true;
    case 3u: *hal_channel = TIM_CHANNEL_3; return true;
    case 4u: *hal_channel = TIM_CHANNEL_4; return true;
    default: return false;
    }
}

static bool pwm_is_apb2_timer(const TIM_TypeDef *instance)
{
    return instance == TIM1 || instance == TIM8 ||
           instance == TIM9 || instance == TIM10 || instance == TIM11;
}

static uint32_t pwm_timer_clock_hz(const TIM_HandleTypeDef *htim)
{
    if (htim == NULL || htim->Instance == NULL)
        return 0u;

    /* STM32F4 RM0090：APB 分频为 1 时 tim_ck = PCLK，其余分频为 2 * PCLK。 */
    if (pwm_is_apb2_timer(htim->Instance))
    {
        const uint32_t pclk2 = HAL_RCC_GetPCLK2Freq();
        return ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1) ? (pclk2 * 2u) : pclk2;
    }

    const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    return ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) ? (pclk1 * 2u) : pclk1;
}

static bool pwm_is_32bit_timer(const TIM_HandleTypeDef *htim)
{
    return htim->Instance == TIM2 || htim->Instance == TIM5;
}

bsp_pwm_dev_t *bsp_pwm_open(const bsp_pwm_cfg_t *cfg)
{
    uint32_t hal_channel = 0u;
    if (cfg == NULL || !pwm_resolve_channel(cfg->channel, &hal_channel) ||
        s_pwm_count >= BSP_PWM_POOL_SIZE)
        return NULL;

    TIM_HandleTypeDef *htim = pwm_resolve_timer(cfg->timer_id);
    if (htim == NULL || htim->Instance == NULL)
        return NULL;

    const uint32_t tclk = pwm_timer_clock_hz(htim);
    if (tclk == 0u)
        return NULL;

    struct bsp_pwm_dev *dev = &s_pwm_pool[s_pwm_count];
    dev->htim = htim;
    dev->channel = hal_channel;
    dev->tclk_hz = tclk;
    dev->period_s = 0.001f;
    dev->duty_ratio = 0.0f;

    if (HAL_TIM_PWM_Start(dev->htim, dev->channel) != HAL_OK)
        return NULL;

    if (cfg->period_s > 0.0f)
        (void)bsp_pwm_set_period_s(dev, cfg->period_s);
    (void)bsp_pwm_set_duty(dev, cfg->duty_ratio);

    s_pwm_count++;
    return dev;
}

bsp_status_t bsp_pwm_start(bsp_pwm_dev_t *dev)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    return HAL_TIM_PWM_Start(dev->htim, dev->channel) == HAL_OK ? BSP_OK : BSP_ERR_IO;
}

bsp_status_t bsp_pwm_stop(bsp_pwm_dev_t *dev)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;
    return HAL_TIM_PWM_Stop(dev->htim, dev->channel) == HAL_OK ? BSP_OK : BSP_ERR_IO;
}

bsp_status_t bsp_pwm_set_duty(bsp_pwm_dev_t *dev, float duty_ratio)
{
    if (dev == NULL)
        return BSP_ERR_INVALID_ARG;

    if (!isfinite(duty_ratio) || duty_ratio < 0.0f)
        duty_ratio = 0.0f;
    if (duty_ratio > 1.0f)
        duty_ratio = 1.0f;

    dev->duty_ratio = duty_ratio;
    const uint32_t arr = dev->htim->Instance->ARR;
    __HAL_TIM_SET_COMPARE(dev->htim, dev->channel, (uint32_t)(duty_ratio * (float)arr));
    return BSP_OK;
}

bsp_status_t bsp_pwm_set_period_s(bsp_pwm_dev_t *dev, float period_s)
{
    if (dev == NULL || !isfinite(period_s) || period_s <= 0.0f)
        return BSP_ERR_INVALID_ARG;

    const uint64_t max_ticks = pwm_is_32bit_timer(dev->htim) ? 0x100000000ULL : 0x10000ULL;
    const double total_ticks = (double)period_s * (double)dev->tclk_hz;
    if (total_ticks < 2.0)
        return BSP_ERR_INVALID_ARG;

    uint32_t psc_div = 1u;
    if (total_ticks > (double)max_ticks)
    {
        const double need = ceil(total_ticks / (double)max_ticks);
        if (need > 65536.0)
            return BSP_ERR_INVALID_ARG;
        psc_div = (uint32_t)need;
    }

    const uint64_t arr_ticks = (uint64_t)llround(total_ticks / (double)psc_div);
    if (arr_ticks < 2u || arr_ticks > max_ticks)
        return BSP_ERR_INVALID_ARG;

    const uint32_t new_psc = psc_div - 1u;
    const uint32_t new_arr = (uint32_t)(arr_ticks - 1u);
    dev->period_s = period_s;

    if (dev->htim->Instance->PSC == new_psc && dev->htim->Instance->ARR == new_arr)
        return BSP_OK;

    __HAL_TIM_SET_PRESCALER(dev->htim, new_psc);
    dev->htim->Init.Prescaler = new_psc;
    __HAL_TIM_SET_AUTORELOAD(dev->htim, new_arr);
    dev->htim->Init.Period = new_arr;
    __HAL_TIM_SET_COMPARE(dev->htim, dev->channel, (uint32_t)(dev->duty_ratio * (float)new_arr));
    dev->htim->Instance->CNT = 0u;
    dev->htim->Instance->EGR = TIM_EGR_UG;
    return BSP_OK;
}

bsp_status_t bsp_pwm_set_freq_hz(bsp_pwm_dev_t *dev, float freq_hz)
{
    if (!isfinite(freq_hz) || freq_hz <= 0.0f)
        return BSP_ERR_INVALID_ARG;
    return bsp_pwm_set_period_s(dev, 1.0f / freq_hz);
}
