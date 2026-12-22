/**
 * @file utils.hpp
 * @brief C++17 通用工具聚合：定长零堆 CRC/位编码/斜坡/低通/过零展开及 RAII 临界区（零堆分配）。
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include "bitstream.h"
#include "crc.h"
#include "cycle_value.hpp"
#include "math_utils.h"
#include "ring_queue.hpp"
#include "zero_check.h"

namespace jf {

/* N-bit 线性定点编解码模板（借鉴 LibXR FloatEncoder，适配达妙/宇树/灵足/CAN IMU 等协议）。 */
template <uint8_t Bits>
class FloatEncoder {
    static_assert(Bits >= 2u && Bits <= 24u, "FloatEncoder 位宽须在 [2, 24]");

public:
    static constexpr uint32_t MAX_RAW = (1u << Bits) - 1u;

    constexpr FloatEncoder(float min_val, float max_val) noexcept
        : min_(min_val), max_(max_val), span_(max_val - min_val) {}

    uint32_t Encode(float v) const noexcept {
        if (!std::isfinite(v) || span_ <= 0.0f) {
            return 0u;
        }
        const float clamped = math_clamp(v, min_, max_);
        return static_cast<uint32_t>(((clamped - min_) / span_) * static_cast<float>(MAX_RAW) + 0.5f);
    }

    float Decode(uint32_t raw) const noexcept {
        const uint32_t masked = raw & MAX_RAW;
        return min_ + (static_cast<float>(masked) / static_cast<float>(MAX_RAW)) * span_;
    }

private:
    float min_;
    float max_;
    float span_;
};

class LowPassFilter {
public:
    LowPassFilter() noexcept = default;
    explicit LowPassFilter(float tau_s, float init_val = 0.0f) noexcept {
        math_lpf_init(&lpf_, tau_s, init_val);
    }

    void InitTau(float tau_s, float init_val = 0.0f) noexcept { math_lpf_init(&lpf_, tau_s, init_val); }
    void InitCutoff(float cutoff_hz, float init_val = 0.0f) noexcept {
        math_lpf_init_cutoff(&lpf_, cutoff_hz, init_val);
    }

    float Update(float input, float dt_s) noexcept { return math_lpf_update(&lpf_, input, dt_s); }
    float Value() const noexcept { return lpf_.out; }

private:
    math_lpf_t lpf_{};
};

class AsymRamp {
public:
    AsymRamp() noexcept = default;
    AsymRamp(float accel_rate, float decel_rate, float init_val = 0.0f) noexcept {
        math_asym_ramp_init(&ramp_, accel_rate, decel_rate, init_val);
    }

    void Init(float accel_rate, float decel_rate, float init_val = 0.0f) noexcept {
        math_asym_ramp_init(&ramp_, accel_rate, decel_rate, init_val);
    }

    float Update(float target, float dt_s) noexcept { return math_asym_ramp_update(&ramp_, target, dt_s); }
    void Reset(float val = 0.0f) noexcept { ramp_.out = val; }
    float Value() const noexcept { return ramp_.out; }

private:
    math_asym_ramp_t ramp_{};
};

class MultiTurnUnwrap {
public:
    MultiTurnUnwrap() noexcept = default;
    explicit MultiTurnUnwrap(float period) noexcept { (void)zero_check_init(&zc_, period); }

    bool Init(float period) noexcept { return zero_check_init(&zc_, period); }
    void Reset(float raw_val) noexcept { zero_check_reset(&zc_, raw_val); }
    float Update(float raw_val) noexcept { return zero_check_update(&zc_, raw_val); }
    int32_t Rounds() const noexcept { return zc_.rounds; }
    float Value() const noexcept { return zc_.continuous; }

private:
    zero_check_t zc_{};
};

} // namespace jf
