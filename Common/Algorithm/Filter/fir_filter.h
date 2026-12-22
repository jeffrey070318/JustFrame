/**
 * @file fir_filter.h
 * @brief 零动态分配环形缓冲 FIR 滤波器，支持外部系数导入与窗函数法板端在线设计（严格线性相位）。
 */

#ifndef FIR_FILTER_H
#define FIR_FILTER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    FIR_WIN_RECT = 0u,
    FIR_WIN_HANN,
    FIR_WIN_HAMMING,
    FIR_WIN_BLACKMAN
} fir_window_t;

typedef struct
{
    const float *coeffs;
    float *state;
    uint16_t num_taps;
    uint16_t cursor;
    bool initialized;
} fir_filter_t;

/* 绑定外部系数数组与等长状态缓冲（调用方须保证两者生命周期覆盖滤波器使用期）。 */
bool fir_filter_init(fir_filter_t *f, const float *coeffs, float *state_buf, uint16_t num_taps);

void fir_filter_reset(fir_filter_t *f, float init_val);
float fir_filter_update(fir_filter_t *f, float x);

/* 批量滤波（允许 out == in 原位处理）。 */
void fir_filter_process_block(fir_filter_t *f, const float *in, float *out, size_t len);

/* 窗函数法设计低通 FIR 系数（num_taps >= 3，0 < cutoff_hz < 0.499 * sample_hz），输出直流增益归一化为 1。 */
bool fir_design_lpf(float *coeffs_out, uint16_t num_taps, float sample_hz,
                    float cutoff_hz, fir_window_t win);

/* 窗函数法设计高通 FIR 系数（I 型线性相位，要求 num_taps >= 3 且为奇数）。 */
bool fir_design_hpf(float *coeffs_out, uint16_t num_taps, float sample_hz,
                    float cutoff_hz, fir_window_t win);

/* 窗函数法设计带通 FIR 系数（0 < low_hz < high_hz < 0.499 * sample_hz），通带中心增益归一化为 1。 */
bool fir_design_bpf(float *coeffs_out, uint16_t num_taps, float sample_hz,
                    float low_hz, float high_hz, fir_window_t win);

/* 窗函数法设计带阻 FIR 系数（要求 num_taps >= 3 且为奇数），直流增益归一化为 1。 */
bool fir_design_bsf(float *coeffs_out, uint16_t num_taps, float sample_hz,
                    float low_hz, float high_hz, fir_window_t win);


#ifdef __cplusplus
}
#endif

#endif
