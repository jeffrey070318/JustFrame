/**
 * @file biquad_filter.h
 * @brief 二阶 IIR 双二阶滤波器（Direct Form II Transposed）：支持巴特沃斯低通、高通与陷波（Notch）。
 */

#ifndef BIQUAD_FILTER_H
#define BIQUAD_FILTER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    float b0;
    float b1;
    float b2;
    float a1;
    float a2;
    float z1;
    float z2;
    bool initialized;
} biquad_filter_t;

/* 二阶巴特沃斯低通滤波器（Q = 1/sqrt(2)），要求 0 < cutoff_hz < 0.5 * sample_hz。 */
bool biquad_init_lpf(biquad_filter_t *f, float sample_hz, float cutoff_hz);

/* 二阶巴特沃斯高通滤波器，要求 0 < cutoff_hz < 0.5 * sample_hz。 */
bool biquad_init_hpf(biquad_filter_t *f, float sample_hz, float cutoff_hz);

/* 二阶陷波滤波器（Notch），center_hz 为中心陷波频率，bandwidth_hz 为 -3dB 带宽。 */
bool biquad_init_notch(biquad_filter_t *f, float sample_hz, float center_hz, float bandwidth_hz);

/* 二阶带通滤波器（恒定 0 dB 峰值增益），center_hz 为中心频率，bandwidth_hz 为 -3dB 带宽。 */
bool biquad_init_bpf(biquad_filter_t *f, float sample_hz, float center_hz, float bandwidth_hz);

/* 直接导入归一化二阶节系数（a0 已归一化为 1），传递函数 (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)。 */
bool biquad_init_coeffs(biquad_filter_t *f, float b0, float b1, float b2, float a1, float a2);

void biquad_reset(biquad_filter_t *f, float init_val);
float biquad_update(biquad_filter_t *f, float x);


#ifdef __cplusplus
}
#endif

#endif
