/**
 * @file iir_sos.hpp
 * @brief 多节二阶节级联（SOS，Direct Form II Transposed）IIR 滤波器，支持外部系数导入与板端在线巴特沃斯设计。
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "biquad_filter.hpp"

namespace jf
{

inline constexpr uint8_t kIirSosMaxStages = 8u;

/* 单节二阶节系数，字段顺序与 MATLAB/SciPy sos 矩阵行 [b0, b1, b2, a0, a1, a2] 一致。 */
struct IirSosSection
{
    float b0 = 0.0f;
    float b1 = 0.0f;
    float b2 = 0.0f;
    float a0 = 1.0f;
    float a1 = 0.0f;
    float a2 = 0.0f;
};

class IirSos
{
public:
    /* 从外部 SOS 系数表初始化（1 <= num_stages <= kIirSosMaxStages，每节 a0 须非零）。 */
    bool Init(const IirSosSection* sections, uint8_t num_stages, float gain = 1.0f) noexcept;

    /* 板端在线设计偶数阶巴特沃斯低通滤波器（order 为 2..16 的偶数，0 < cutoff_hz < 0.499 * sample_hz）。 */
    bool InitButterLpf(uint8_t order, float sample_hz, float cutoff_hz) noexcept;

    /* 板端在线设计偶数阶巴特沃斯高通滤波器（order 为 2..16 的偶数，0 < cutoff_hz < 0.499 * sample_hz）。 */
    bool InitButterHpf(uint8_t order, float sample_hz, float cutoff_hz) noexcept;

    /* 按直流稳态初值重置各级延迟状态。 */
    void Reset(float init_val = 0.0f) noexcept;
    float Update(float x) noexcept;

    /* 批量滤波（允许 out == in 原位处理）。 */
    void ProcessBlock(const float* in, float* out, std::size_t len) noexcept;

    uint8_t NumStages() const noexcept { return num_stages_; }
    float Gain() const noexcept { return gain_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    bool DesignButter(uint8_t order, float sample_hz, float cutoff_hz, bool highpass) noexcept;

    std::array<BiquadFilter, kIirSosMaxStages> stages_{};
    uint8_t num_stages_ = 0u;
    float gain_ = 1.0f;
    bool initialized_ = false;
};

} /* namespace jf */
