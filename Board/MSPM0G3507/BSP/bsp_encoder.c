/**
 * @file bsp_encoder.c
 * @brief MSPM0G3507 硬件正交编码器占位实现（当前板卡默认通过 GPIO EXTI 软解码，硬件 QEI 未启用）。
 */

#include "bsp_encoder.h"
#include <stddef.h>

bsp_encoder_dev_t *bsp_encoder_open(const bsp_encoder_cfg_t *cfg)
{
    (void)cfg;
    return NULL;
}

bsp_status_t bsp_encoder_read_delta(bsp_encoder_dev_t *dev, int32_t *delta_out)
{
    (void)dev;
    (void)delta_out;
    return BSP_ERR_UNSUPPORTED;
}

bsp_status_t bsp_encoder_read_total(bsp_encoder_dev_t *dev, int64_t *total_out)
{
    (void)dev;
    (void)total_out;
    return BSP_ERR_UNSUPPORTED;
}

bsp_status_t bsp_encoder_reset(bsp_encoder_dev_t *dev)
{
    (void)dev;
    return BSP_ERR_UNSUPPORTED;
}
