/**
 * @file dsp_window.h
 * @brief 频谱分析窗函数（矩形/Hann/Hamming/Blackman/Flat-top），采用周期窗约定并提供相干增益与等效噪声带宽。
 */

#ifndef DSP_WINDOW_H
#define DSP_WINDOW_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    DSP_WIN_RECT = 0u,
    DSP_WIN_HANN,
    DSP_WIN_HAMMING,
    DSP_WIN_BLACKMAN,
    DSP_WIN_FLATTOP
} dsp_window_type_t;

typedef struct
{
    float coherent_gain; /* 相干增益 (1/N)*sum(w)，用于单音幅值补偿 */
    float rms_gain;      /* 能量增益 sqrt((1/N)*sum(w^2))，用于宽带/谐波功率补偿 */
    float enbw_bins;     /* 等效噪声带宽（单位 bin），等于 rms_gain^2 / coherent_gain^2 */
} dsp_window_stats_t;

/* 返回指定窗在指定长度下的第 n 个周期窗权值（0 <= n < len）。 */
float dsp_window_sample(dsp_window_type_t type, size_t n, size_t len);

/* 返回指定窗的理论相干增益与等效噪声带宽统计（len 较大时的解析值）。 */
void dsp_window_get_stats(dsp_window_type_t type, dsp_window_stats_t *stats_out);

/* 生成长度为 len 的周期窗系数数组，stats_out 可为 NULL（非空时填入实测统计）。 */
bool dsp_window_generate(dsp_window_type_t type, float *win_out, size_t len,
                         dsp_window_stats_t *stats_out);

/* 边算边乘加窗（零额外缓冲，允许 out == in 原位处理），返回本次实际相干增益。 */
float dsp_window_apply(dsp_window_type_t type, const float *in, float *out, size_t len);

/* 使用预生成窗系数数组加窗（允许 out == in 原位处理）。 */
bool dsp_window_apply_buf(const float *win, const float *in, float *out, size_t len);


#ifdef __cplusplus
}
#endif

#endif
