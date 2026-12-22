/**
 * @file dsp_fft.h
 * @brief 零动态分配原位迭代基-2 复数 FFT/IFFT 与实数 RFFT，提供单边幅值谱、功率谱与相位谱换算。
 */

#ifndef DSP_FFT_H
#define DSP_FFT_H

#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 检查 n 是否为大于等于 2 的 2 的整数次幂。 */
bool dsp_fft_is_pow2(size_t n);

/* 原位基-2 复数 FFT（inverse = false）或 IFFT（inverse = true，自动除以 n）。 */
bool dsp_fft_cfft(float *re, float *im, size_t n, bool inverse);

/* 实数序列前向 FFT：将 input[0..n-1] 变换至复数谱 re_out/im_out（允许 re_out == input）。 */
bool dsp_fft_rfft(const float *input, float *re_out, float *im_out, size_t n);

/*
 * 计算实数 FFT 的单边幅值谱 mag_out[0..n/2]（共 n/2 + 1 个频点）：
 * 直流与奈奎斯特频点按 1/(n * window_cg) 缩放，其余频点按 2/(n * window_cg) 缩放，
 * 使得幅值为 A 的正弦信号在对应频点处输出 A。window_cg <= 0 时按 1.0 处理。
 */
bool dsp_fft_magnitude(const float *re, const float *im, float *mag_out, size_t n, float window_cg);

/* 计算单边未缩放功率谱 pwr_out[k] = re[k]^2 + im[k]^2（共 n/2 + 1 个频点）。 */
bool dsp_fft_power(const float *re, const float *im, float *pwr_out, size_t n);

/* 返回指定频点复数相位 [rad]，范围 [-pi, pi]。 */
float dsp_fft_bin_phase(const float *re, const float *im, size_t bin);


#ifdef __cplusplus
}
#endif

#endif
