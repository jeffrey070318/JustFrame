/**
 * @file bsp_encoder.c
 * @brief STM32F103C8T6 硬件定时器正交编码器实现。
 */

#include "bsp_encoder.h"
#include "tim.h"
#include <stddef.h>

struct bsp_encoder_dev
{
    TIM_HandleTypeDef *htim;
    uint16_t last_cnt;
    int64_t total;
    bool invert;
    bool used;
};

static struct bsp_encoder_dev s_enc_dev;

bsp_encoder_dev_t *bsp_encoder_open(const bsp_encoder_cfg_t *cfg)
{
    if (cfg == NULL || cfg->timer_id != 2u || s_enc_dev.used)
        return NULL;
    if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK)
        return NULL;
    s_enc_dev.htim = &htim2;
    s_enc_dev.last_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    s_enc_dev.total = 0;
    s_enc_dev.invert = cfg->invert;
    s_enc_dev.used = true;
    return &s_enc_dev;
}

bsp_status_t bsp_encoder_read_delta(bsp_encoder_dev_t *dev, int32_t *delta_out)
{
    if (dev == NULL || !dev->used || delta_out == NULL)
        return BSP_ERR_INVALID_ARG;
    const uint16_t cur = (uint16_t)__HAL_TIM_GET_COUNTER(dev->htim);
    int32_t diff = (int32_t)(int16_t)(cur - dev->last_cnt);
    dev->last_cnt = cur;
    if (dev->invert)
        diff = -diff;
    dev->total += diff;
    *delta_out = diff;
    return BSP_OK;
}

bsp_status_t bsp_encoder_read_total(bsp_encoder_dev_t *dev, int64_t *total_out)
{
    if (dev == NULL || !dev->used || total_out == NULL)
        return BSP_ERR_INVALID_ARG;
    int32_t delta = 0;
    const bsp_status_t st = bsp_encoder_read_delta(dev, &delta);
    if (st != BSP_OK)
        return st;
    *total_out = dev->total;
    return BSP_OK;
}

bsp_status_t bsp_encoder_reset(bsp_encoder_dev_t *dev)
{
    if (dev == NULL || !dev->used)
        return BSP_ERR_INVALID_ARG;
    dev->last_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(dev->htim);
    dev->total = 0;
    return BSP_OK;
}
