/**
 * @file cycle_value.hpp
 * @brief 周期性角度值强类型封装（借鉴 LibXR::CycleValue，零堆分配、零运行期开销，支持 [0, 2pi) 归一化与 [-pi, pi) 最短有向角差）。
 */

#pragma once

#include <cmath>
#include <type_traits>

namespace jf {

template <typename Scalar = float>
class CycleValue {
    static_assert(std::is_floating_point_v<Scalar>, "CycleValue 仅支持浮点标量类型");

public:
    static constexpr Scalar PI = static_cast<Scalar>(3.14159265358979323846);
    static constexpr Scalar TWO_PI = static_cast<Scalar>(6.28318530717958647692);

    static Scalar Normalize(Scalar v) noexcept {
        if (!std::isfinite(v)) {
            return static_cast<Scalar>(0);
        }
        Scalar r = std::fmod(v, TWO_PI);
        if (r < static_cast<Scalar>(0)) {
            r += TWO_PI;
        }
        return r;
    }

    static Scalar ShortestDiff(Scalar a, Scalar b) noexcept {
        Scalar d = Normalize(a) - Normalize(b);
        if (d >= PI) {
            d -= TWO_PI;
        } else if (d < -PI) {
            d += TWO_PI;
        }
        return d;
    }

    constexpr CycleValue() noexcept : value_(static_cast<Scalar>(0)) {}
    explicit CycleValue(Scalar v) noexcept : value_(Normalize(v)) {}

    Scalar Value() const noexcept { return value_; }
    explicit operator Scalar() const noexcept { return value_; }

    CycleValue &operator=(Scalar v) noexcept {
        value_ = Normalize(v);
        return *this;
    }

    CycleValue operator+(Scalar delta) const noexcept { return CycleValue(value_ + delta); }
    CycleValue operator+(const CycleValue &rhs) const noexcept { return CycleValue(value_ + rhs.value_); }

    CycleValue &operator+=(Scalar delta) noexcept {
        value_ = Normalize(value_ + delta);
        return *this;
    }

    CycleValue &operator+=(const CycleValue &rhs) noexcept {
        value_ = Normalize(value_ + rhs.value_);
        return *this;
    }

    CycleValue &operator-=(Scalar delta) noexcept {
        value_ = Normalize(value_ - delta);
        return *this;
    }

    CycleValue &operator-=(const CycleValue &rhs) noexcept {
        value_ = Normalize(value_ - rhs.value_);
        return *this;
    }

    /* 返回 [-pi, pi) 最短有向角差（this - rhs），可直接作为角度环误差。 */
    Scalar operator-(const CycleValue &rhs) const noexcept {
        Scalar d = value_ - rhs.value_;
        if (d >= PI) {
            d -= TWO_PI;
        } else if (d < -PI) {
            d += TWO_PI;
        }
        return d;
    }

    Scalar operator-(Scalar rhs) const noexcept { return ShortestDiff(value_, rhs); }

    CycleValue operator-() const noexcept { return CycleValue(TWO_PI - value_); }

private:
    Scalar value_;
};

using CycleAngle = CycleValue<float>;

} // namespace jf
