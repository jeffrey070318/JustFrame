/**
 * @file dsp_window.hpp
 * @brief 频谱分析周期窗函数（矩形/Hann/Hamming/Blackman/Flat-top），提供相干增益与等效噪声带宽统计。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace jf
{

enum class DspWindowType : uint8_t
{
    kRect = 0u,
    kHann,
    kHamming,
    kBlackman,
    kFlattop,
};

struct DspWindowStats
{
    float coherent_gain = 1.0f; /* 相干增益 (1/N)*sum(w)，用于单音幅值补偿 */
    float rms_gain = 1.0f;      /* 能量增益 sqrt((1/N)*sum(w^2))，用于宽带/谐波功率补偿 */
    float enbw_bins = 1.0f;     /* 等效噪声带宽（单位 bin），等于 rms_gain^2 / coherent_gain^2 */
};

/* 返回指定周期窗在长度 len 下的第 n 个权值（0 <= n < len）。 */
float DspWindowSample(DspWindowType type, std::size_t n, std::size_t len) noexcept;

/* 返回指定窗的解析相干增益、能量增益与等效噪声带宽统计。 */
DspWindowStats DspWindowGetStats(DspWindowType type) noexcept;

/* 生成长度为 len 的周期窗系数数组，stats_out 非空时填入实测统计。 */
bool DspWindowGenerate(DspWindowType type, float* win_out, std::size_t len,
                       DspWindowStats* stats_out = nullptr) noexcept;

/* 边算边乘加窗（零额外缓冲，允许 out == in 原位处理），返回本次实际相干增益。 */
float DspWindowApply(DspWindowType type, const float* in, float* out, std::size_t len) noexcept;

/* 使用预生成窗系数数组加窗（允许 out == in 原位处理）。 */
bool DspWindowApplyBuf(const float* win, const float* in, float* out, std::size_t len) noexcept;

} /* namespace jf */
