/**
 * @file fir_filter.hpp
 * @brief 零动态分配环形缓冲 FIR 滤波器，支持外部系数导入与窗函数法板端在线设计（严格线性相位）。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace jf
{

enum class FirWindow : uint8_t
{
    kRect = 0u,
    kHann,
    kHamming,
    kBlackman,
};

class FirFilter
{
public:
    /* 绑定外部系数数组与等长状态缓冲（调用方须保证两者生命周期覆盖滤波器使用期）。 */
    bool Init(const float* coeffs, float* state_buf, uint16_t num_taps) noexcept;

    void Reset(float init_val = 0.0f) noexcept;
    float Update(float x) noexcept;

    /* 批量滤波（允许 out == in 原位处理）。 */
    void ProcessBlock(const float* in, float* out, std::size_t len) noexcept;

    /* 窗函数法设计低通 FIR 系数（num_taps >= 3，0 < cutoff_hz < 0.499 * sample_hz），直流增益归一化为 1。 */
    static bool DesignLpf(float* coeffs_out, uint16_t num_taps, float sample_hz, float cutoff_hz,
                          FirWindow win) noexcept;

    /* 窗函数法设计高通 FIR 系数（I 型线性相位，要求 num_taps >= 3 且为奇数）。 */
    static bool DesignHpf(float* coeffs_out, uint16_t num_taps, float sample_hz, float cutoff_hz,
                          FirWindow win) noexcept;

    /* 窗函数法设计带通 FIR 系数（0 < low_hz < high_hz < 0.499 * sample_hz），通带中心增益归一化为 1。 */
    static bool DesignBpf(float* coeffs_out, uint16_t num_taps, float sample_hz, float low_hz,
                          float high_hz, FirWindow win) noexcept;

    /* 窗函数法设计带阻 FIR 系数（要求 num_taps >= 3 且为奇数），直流增益归一化为 1。 */
    static bool DesignBsf(float* coeffs_out, uint16_t num_taps, float sample_hz, float low_hz,
                          float high_hz, FirWindow win) noexcept;

    uint16_t NumTaps() const noexcept { return num_taps_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    const float* coeffs_ = nullptr;
    float* state_ = nullptr;
    uint16_t num_taps_ = 0u;
    uint16_t cursor_ = 0u;
    bool initialized_ = false;
};

} /* namespace jf */
