/**
 * @file dsp_fft.hpp
 * @brief 零动态分配原位迭代基-2 复数 FFT/IFFT 与实数 RFFT，提供单边幅值谱、功率谱与相位谱换算。
 */

#pragma once

#include <cstddef>

namespace jf
{

/* 检查 n 是否为大于等于 2 的 2 的整数次幂。 */
constexpr bool DspFftIsPow2(std::size_t n) noexcept
{
    return (n >= 2u) && ((n & (n - 1u)) == 0u);
}

/* 原位基-2 复数 FFT（inverse = false）或 IFFT（inverse = true，自动除以 n）。 */
bool DspFftCfft(float* re, float* im, std::size_t n, bool inverse = false) noexcept;

/* 实数序列前向 FFT：将 input[0..n-1] 变换至复数谱 re_out/im_out（允许 re_out == input）。 */
bool DspFftRfft(const float* input, float* re_out, float* im_out, std::size_t n) noexcept;

/*
 * 计算实数 FFT 的单边幅值谱 mag_out[0..n/2]（共 n/2 + 1 个频点）：
 * 直流与奈奎斯特频点按 1/(n * window_cg) 缩放，其余频点按 2/(n * window_cg) 缩放，
 * 使得幅值为 A 的正弦信号在对应频点输出 A。window_cg <= 0 时按 1.0 处理。
 */
bool DspFftMagnitude(const float* re, const float* im, float* mag_out, std::size_t n,
                     float window_cg = 1.0f) noexcept;

/* 计算单边未缩放功率谱 pwr_out[k] = re[k]^2 + im[k]^2（共 n/2 + 1 个频点）。 */
bool DspFftPower(const float* re, const float* im, float* pwr_out, std::size_t n) noexcept;

/* 返回指定频点复数相位 [rad]，范围 [-pi, pi]。 */
float DspFftBinPhase(const float* re, const float* im, std::size_t bin) noexcept;

} /* namespace jf */
