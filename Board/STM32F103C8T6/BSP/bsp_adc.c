/**
 * @file bsp_adc.c
 * @brief STM32F103 轮询式单通道 ADC 驱动实现，切通道后丢弃首采并求均值以抑制高阻串扰。
 */

#include "bsp_adc.h"
#include <stdbool.h>
#include <stddef.h>
#include "adc.h"

#define BSP_ADC_POOL_SIZE       8u
#define BSP_ADC_DEFAULT_DUMMY   1u
#define BSP_ADC_DEFAULT_AVERAGE 2u
#define BSP_ADC_POLL_TIMEOUT_MS 2u

struct bsp_adc_dev
{
    ADC_HandleTypeDef *hadc;
    uint32_t hal_channel;
    uint8_t dummy_reads;
    uint8_t average_samples;
};

static struct bsp_adc_dev s_adc_pool[BSP_ADC_POOL_SIZE];
static uint8_t s_adc_count;

static ADC_HandleTypeDef *adc_resolve_unit(bsp_adc_unit_t unit)
{
    switch (unit)
    {
    case BSP_ADC_1: return &hadc1;
    default:        return NULL;
    }
}

static bool adc_resolve_channel(uint8_t channel, uint32_t *hal_ch)
{
    static const uint32_t s_map[18] = {
        ADC_CHANNEL_0,  ADC_CHANNEL_1,  ADC_CHANNEL_2,  ADC_CHANNEL_3,
        ADC_CHANNEL_4,  ADC_CHANNEL_5,  ADC_CHANNEL_6,  ADC_CHANNEL_7,
        ADC_CHANNEL_8,  ADC_CHANNEL_9,  ADC_CHANNEL_10, ADC_CHANNEL_11,
        ADC_CHANNEL_12, ADC_CHANNEL_13, ADC_CHANNEL_14, ADC_CHANNEL_15,
        ADC_CHANNEL_16, ADC_CHANNEL_17,
    };
    if (channel >= 18u)
        return false;
    *hal_ch = s_map[channel];
    return true;
}

static bool adc_sample_once(ADC_HandleTypeDef *hadc, uint16_t *value)
{
    if (HAL_ADC_Start(hadc) != HAL_OK)
    {
        (void)HAL_ADC_Stop(hadc);
        return false;
    }
    const HAL_StatusTypeDef poll_ret = HAL_ADC_PollForConversion(hadc, BSP_ADC_POLL_TIMEOUT_MS);
    if (poll_ret == HAL_OK)
        *value = (uint16_t)HAL_ADC_GetValue(hadc);
    const HAL_StatusTypeDef stop_ret = HAL_ADC_Stop(hadc);
    return poll_ret == HAL_OK && stop_ret == HAL_OK;
}

bsp_adc_dev_t *bsp_adc_open(const bsp_adc_cfg_t *cfg)
{
    uint32_t hal_ch = 0u;
    if (cfg == NULL || s_adc_count >= BSP_ADC_POOL_SIZE ||
        !adc_resolve_channel(cfg->channel, &hal_ch))
        return NULL;

    ADC_HandleTypeDef *hadc = adc_resolve_unit(cfg->unit);
    if (hadc == NULL)
        return NULL;

    struct bsp_adc_dev *dev = &s_adc_pool[s_adc_count++];
    dev->hadc = hadc;
    dev->hal_channel = hal_ch;
    dev->dummy_reads = (cfg->dummy_reads == 0u) ? BSP_ADC_DEFAULT_DUMMY : cfg->dummy_reads;
    dev->average_samples =
        (cfg->average_samples == 0u) ? BSP_ADC_DEFAULT_AVERAGE : cfg->average_samples;
    return dev;
}

bsp_status_t bsp_adc_calibrate(bsp_adc_unit_t unit)
{
    ADC_HandleTypeDef *hadc = adc_resolve_unit(unit);
    if (hadc == NULL)
        return BSP_ERR_UNSUPPORTED;
    return HAL_ADCEx_Calibration_Start(hadc) == HAL_OK ? BSP_OK : BSP_ERR_IO;
}

bsp_status_t bsp_adc_read(bsp_adc_dev_t *dev, uint16_t *value_out)
{
    if (dev == NULL || dev->hadc == NULL || value_out == NULL)
        return BSP_ERR_INVALID_ARG;

    ADC_ChannelConfTypeDef ch = {
        .Channel = dev->hal_channel,
        .Rank = ADC_REGULAR_RANK_1,
        .SamplingTime = ADC_SAMPLETIME_239CYCLES_5,
    };
    if (HAL_ADC_ConfigChannel(dev->hadc, &ch) != HAL_OK)
        return BSP_ERR_IO;

    uint16_t sample = 0u;
    for (uint8_t i = 0u; i < dev->dummy_reads; ++i)
    {
        if (!adc_sample_once(dev->hadc, &sample))
            return BSP_ERR_IO;
    }

    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < dev->average_samples; ++i)
    {
        if (!adc_sample_once(dev->hadc, &sample))
            return BSP_ERR_IO;
        sum += sample;
    }

    *value_out = (uint16_t)(sum / dev->average_samples);
    return BSP_OK;
}
