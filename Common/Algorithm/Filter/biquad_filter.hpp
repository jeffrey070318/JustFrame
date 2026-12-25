/**
 * @file biquad_filter.hpp
 * @brief 二阶 IIR 双二阶滤波器（Direct Form II Transposed）：支持巴特沃斯低通/高通、陷波（Notch）、带通与直接系数导入。
 */

#pragma once

namespace jf
{

class BiquadFilter
{
public:
    /* 二阶巴特沃斯低通滤波器（Q = 1/sqrt(2)），要求 0 < cutoff_hz < 0.499 * sample_hz。 */
    bool InitLpf(float sample_hz, float cutoff_hz) noexcept;

    /* 二阶巴特沃斯高通滤波器，要求 0 < cutoff_hz < 0.499 * sample_hz。 */
    bool InitHpf(float sample_hz, float cutoff_hz) noexcept;

    /* 二阶陷波滤波器（Notch），center_hz 为中心陷波频率，bandwidth_hz 为 -3dB 带宽。 */
    bool InitNotch(float sample_hz, float center_hz, float bandwidth_hz) noexcept;

    /* 二阶带通滤波器（恒定 0 dB 峰值增益），center_hz 为中心频率，bandwidth_hz 为 -3dB 带宽。 */
    bool InitBpf(float sample_hz, float center_hz, float bandwidth_hz) noexcept;

    /* 直接导入归一化二阶节系数（a0 已归一化为 1），传递函数 (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)。 */
    bool InitCoeffs(float b0, float b1, float b2, float a1, float a2) noexcept;

    void Reset(float init_val = 0.0f) noexcept;
    float Update(float x) noexcept;

    float B0() const noexcept { return b0_; }
    float B1() const noexcept { return b1_; }
    float B2() const noexcept { return b2_; }
    float A1() const noexcept { return a1_; }
    float A2() const noexcept { return a2_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    float b0_ = 0.0f;
    float b1_ = 0.0f;
    float b2_ = 0.0f;
    float a1_ = 0.0f;
    float a2_ = 0.0f;
    float z1_ = 0.0f;
    float z2_ = 0.0f;
    bool initialized_ = false;
};

using Biquad = BiquadFilter;

} /* namespace jf */
