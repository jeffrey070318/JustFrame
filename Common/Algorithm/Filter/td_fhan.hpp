/**
 * @file td_fhan.hpp
 * @brief 韩京清非线性最速跟踪微分器（TD fhan），用于平滑安排过渡过程并提取干净微分信号。
 */

#pragma once

namespace jf
{

class TdFhan
{
public:
    /* r 为速度因子（最大跟踪加速度，须 > 0），h0 为滤波因子 [s]（通常取 2~5 倍采样周期）。 */
    bool Init(float r, float h0, float init_val = 0.0f) noexcept;
    void Reset(float init_val = 0.0f) noexcept;
    float Update(float target, float dt_s) noexcept;

    float X1() const noexcept { return x1_; }
    float X2() const noexcept { return x2_; }
    float R() const noexcept { return r_; }
    float H0() const noexcept { return h0_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    float r_ = 0.0f;  /* 速度因子（最大跟踪加速度） */
    float h0_ = 0.0f; /* 滤波因子 [s] */
    float x1_ = 0.0f; /* 跟踪输出值 */
    float x2_ = 0.0f; /* 跟踪微分值 dx1/dt */
    bool initialized_ = false;
};

} /* namespace jf */
