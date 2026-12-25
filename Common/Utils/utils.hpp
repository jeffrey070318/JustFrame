/**
 * @file utils.hpp
 * @brief C++17 通用工具聚合：定点编解码、CRC、位流、斜坡/低通、多圈展开、周期角与无锁队列（零堆分配）。
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include "bitstream.hpp"
#include "crc.hpp"
#include "cycle_value.hpp"
#include "math_utils.hpp"
#include "ring_buffer.hpp"
#include "ring_queue.hpp"
#include "transform.hpp"
#include "zero_check.hpp"

namespace jf {

/* N-bit 线性定点编解码模板（适配达妙/宇树/灵足/CAN IMU 等协议）。 */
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
        const float clamped = Clamp(v, min_, max_);
        return static_cast<uint32_t>(((clamped - min_) / span_) * static_cast<float>(MAX_RAW) +
                                     0.5f);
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

} // namespace jf
