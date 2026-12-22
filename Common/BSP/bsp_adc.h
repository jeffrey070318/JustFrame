/**
 * @file bsp_adc.h
 * @brief 平台无关轮询式 ADC 采样接口，支持切通道后丢弃首采与多次采样求均值以抑制高阻串扰。
 */

#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BSP_ADC_1 = 1,
    BSP_ADC_2 = 2,
    BSP_ADC_3 = 3,
    BSP_ADC_MAX
} bsp_adc_unit_t;

typedef struct bsp_adc_dev bsp_adc_dev_t;

/* channel 为物理通道号（0~19）；dummy_reads 为切通道丢弃次数，average_samples 为有效均值次数（0 按默认）。 */
typedef struct
{
    bsp_adc_unit_t unit;
    uint8_t channel;
    uint8_t dummy_reads;
    uint8_t average_samples;
} bsp_adc_cfg_t;

/* 打开指定 ADC 逻辑通道（静态池分配，由单任务独占轮询，不与 DMA 混用）。 */
bsp_adc_dev_t *bsp_adc_open(const bsp_adc_cfg_t *cfg);

/* 对指定 ADC 硬件单元执行一次上电自校准（不支持硬件自校准的平台直接返回 BSP_OK）。 */
bsp_status_t bsp_adc_calibrate(bsp_adc_unit_t unit);

/* 阻塞读取一次转换结果（12 位分辨率下范围 0~4095）。 */
bsp_status_t bsp_adc_read(bsp_adc_dev_t *dev, uint16_t *value_out);


#ifdef __cplusplus
}
#endif

#endif
