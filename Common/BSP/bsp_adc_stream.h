/**
 * @file bsp_adc_stream.h
 * @brief 定时器硬件触发 + DMA 高速等间隔 ADC 采样流契约，支持单帧定长捕获与连续乒乓双缓冲回调。
 *
 * 启动采样流期间须独占对应 ADC 单元及触发定时器，不得与轮询式 bsp_adc_read / bsp_tim_start_it 混用。
 */

#ifndef BSP_ADC_STREAM_H
#define BSP_ADC_STREAM_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_adc.h"
#include "bsp_status.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    BSP_ADC_STREAM_SINGLE = 0u,     /* 单次定长采样：采满 buf_len 点后自动停止并触发一次回调 */
    BSP_ADC_STREAM_CONTINUOUS       /* 连续乒乓采样：每采满半缓冲 buf_len/2 点触发一次回调 */
} bsp_adc_stream_mode_t;

/*
 * 采样块就绪回调（在 DMA/ADC 中断上下文执行，禁止阻塞、延时与动态内存分配）。
 * samples 指向刚完成采样的 12 位右对齐原始码（0..4095），count 为有效点数。
 */
typedef void (*bsp_adc_stream_cb_t)(const uint16_t *samples, uint16_t count, void *ctx);

typedef struct bsp_adc_stream_dev bsp_adc_stream_dev_t;

typedef struct
{
    bsp_adc_unit_t unit;          /* ADC 单元（TKX_F407: BSP_ADC_1；MSPM0G3507: BSP_ADC_1/2） */
    uint8_t channel;              /* 物理通道号（F407: 0..18；MSPM0G3507: 0..15） */
    uint8_t trigger_timer_id;     /* 触发定时器序号，0 为板卡默认（TKX: TIM3；3507: TIMG8=3） */
    uint32_t sample_hz;           /* 期望采样率 [Hz] */
    bsp_adc_stream_mode_t mode;
    bsp_adc_stream_cb_t cb;       /* 完成/半满回调，可为 NULL（轮询 bsp_adc_stream_is_running） */
    void *ctx;
} bsp_adc_stream_cfg_t;

/* 注册并校验一路定时触发 ADC DMA 采样流，不立即启动硬件。 */
bsp_adc_stream_dev_t *bsp_adc_stream_open(const bsp_adc_stream_cfg_t *cfg);

/*
 * 启动定时触发 DMA 采样，buf 由调用方提供并在停止前保持有效。
 * SINGLE 模式要求 buf_len >= 1；CONTINUOUS 模式要求 buf_len >= 2 且为偶数。
 */
bsp_status_t bsp_adc_stream_start(bsp_adc_stream_dev_t *dev, uint16_t *buf, uint16_t buf_len);

/* 停止触发定时器与 ADC DMA 传输。 */
bsp_status_t bsp_adc_stream_stop(bsp_adc_stream_dev_t *dev);

/* 查询硬件定时器分频后的实际采样率 [Hz]，用于 FFT 精确频点换算。 */
uint32_t bsp_adc_stream_actual_hz(const bsp_adc_stream_dev_t *dev);

/* 查询采样流是否处于运行中（SINGLE 模式下采满一帧后自动变为 false）。 */
bool bsp_adc_stream_is_running(const bsp_adc_stream_dev_t *dev);


#ifdef __cplusplus
}
#endif

#endif
