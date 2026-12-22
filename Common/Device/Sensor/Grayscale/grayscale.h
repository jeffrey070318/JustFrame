/**
 * @file grayscale.h
 * @brief 通用模拟灰度传感器驱动（基于 bsp_adc），支持迟滞黑白判定、归一化黑度与现场黑白校准。
 */

#ifndef GRAYSCALE_H
#define GRAYSCALE_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_adc.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GRAYSCALE_ADC_MAX     4095u
#define GRAYSCALE_MIN_SPAN    120u
#define GRAYSCALE_LEVEL_SCALE 1000u /* 归一化黑度量程：0 为白底，1000 为黑线 */

typedef struct
{
    bsp_adc_cfg_t adc;
    uint16_t threshold;
    uint16_t hysteresis;
    bool black_high; /* true=黑线 ADC 值高于白底，false=黑线低于白底 */
} grayscale_cfg_t;

typedef struct
{
    bsp_adc_dev_t *adc;
    uint16_t raw;
    uint16_t threshold;
    uint16_t hysteresis;
    uint16_t white_ref;
    uint16_t black_ref;
    uint16_t blackness; /* 归一化黑度，范围 0..GRAYSCALE_LEVEL_SCALE */
    bool black_high;
    bool is_black;
    bool valid;
    bool initialized;
} grayscale_t;

bsp_status_t grayscale_init(grayscale_t *dev, const grayscale_cfg_t *cfg);

/* 仅采样刷新 raw 与 valid，不更新黑白判定与归一化黑度（适用于校准采点）。 */
bool grayscale_read_raw(grayscale_t *dev);

/* 采样并更新迟滞黑白判定 is_black 与归一化黑度 blackness。 */
bool grayscale_read(grayscale_t *dev);

/* 现场黑白校准：黑白差值不足 GRAYSCALE_MIN_SPAN 时拒绝；成功同步更新阈值、极性与参考点。 */
bool grayscale_calibrate(grayscale_t *dev, uint16_t white_raw, uint16_t black_raw);


#ifdef __cplusplus
}
#endif

#endif
