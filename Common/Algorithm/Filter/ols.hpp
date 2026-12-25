/**
 * @file ols.hpp
 * @brief 滑动窗口普通最小二乘（OLS）在线线性拟合平滑与一阶微分器。
 */

#pragma once

#include <array>
#include <cstdint>

namespace jf
{

inline constexpr uint8_t kOlsMaxOrder = 32u;

class Ols
{
public:
    /* order 须在 [2, kOlsMaxOrder] 范围内。 */
    bool Init(uint8_t order) noexcept;
    void Reset() noexcept;

    /* 喂入新采样值与时间步长 dt_s [s]，更新拟合斜率与平滑值。 */
    bool Update(float dt_s, float sample) noexcept;

    float Derivative() const noexcept { return initialized_ ? k_ : 0.0f; }
    float Smooth() const noexcept { return initialized_ ? smooth_ : 0.0f; }
    float Intercept() const noexcept { return initialized_ ? b_ : 0.0f; }
    uint8_t Order() const noexcept { return order_; }
    uint8_t Count() const noexcept { return count_; }
    bool Initialized() const noexcept { return initialized_; }

private:
    std::array<float, kOlsMaxOrder> x_{};
    std::array<float, kOlsMaxOrder> y_{};
    uint8_t order_ = 0u;
    uint8_t count_ = 0u;
    float t_ = 0.0f;
    float k_ = 0.0f; /* 最新拟合斜率 dy/dt */
    float b_ = 0.0f; /* 最新拟合截距 */
    float smooth_ = 0.0f;
    bool initialized_ = false;
};

} /* namespace jf */
