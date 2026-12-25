/**
 * @file lms_filter.hpp
 * @brief 零动态分配 LMS / NLMS 自适应滤波器，适用于工频与窄带干扰对消、自适应降噪与系统辨识。
 */

#pragma once

#include <cstdint>

namespace jf
{

struct LmsFilterConfig
{
    float mu = 0.1f;        /* 步长因子：NLMS 推荐 (0, 1.0]，标准 LMS 需按输入功率缩放 */
    float eps = 1e-6f;      /* NLMS 分母防除零正则项（<= 0 时默认 1e-6f） */
    float leak = 0.0f;      /* 权值泄漏因子 [0, 0.1)，0 表示无泄漏 */
    bool normalized = true; /* true 启用 NLMS 归一化步长 */
};

class LmsFilter
{
public:
    /* 绑定外部权值数组与等长输入状态缓冲，初始化时清零。 */
    bool Init(float* weights_buf, float* state_buf, uint16_t num_taps,
              const LmsFilterConfig& cfg) noexcept;

    void Reset() noexcept;

    /* 单拍更新：x 为参考输入，desired 为期望/主通道信号；返回误差 e = desired - y，y_out 可为 nullptr。 */
    float Update(float x, float desired, float* y_out = nullptr) noexcept;

    uint16_t NumTaps() const noexcept { return num_taps_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    float* weights_ = nullptr;
    float* state_ = nullptr;
    uint16_t num_taps_ = 0u;
    uint16_t cursor_ = 0u;
    float mu_ = 0.0f;
    float eps_ = 1e-6f;
    float leak_ = 0.0f;
    bool normalized_ = true;
    bool initialized_ = false;
};

} /* namespace jf */
