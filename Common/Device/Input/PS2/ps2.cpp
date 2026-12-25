/**
 * @file ps2.cpp
 * @brief PS2 手柄 9 字节响应帧解析实现。
 */

#include "ps2.hpp"
#include "math_utils.hpp"

namespace jf {

bool Ps2::ParseFrame(const uint8_t raw[9], Ps2State &out) noexcept {
    if (raw == nullptr) {
        out.valid = false;
        return false;
    }
    if (raw[2] != 0x5Au || (raw[1] != 0x41u && raw[1] != 0x73u)) {
        out.valid = false;
        return false;
    }

    out = Ps2State{};
    out.mode = raw[1];
    const uint16_t active_low = static_cast<uint16_t>(raw[3]) |
                                static_cast<uint16_t>(static_cast<uint16_t>(raw[4]) << 8);
    out.key_mask = static_cast<uint16_t>(~active_low);

    if (raw[1] == 0x73u) {
        out.rx = Clamp((static_cast<float>(raw[5]) - 128.0f) / 128.0f, -1.0f, 1.0f);
        out.ry = Clamp((128.0f - static_cast<float>(raw[6])) / 128.0f, -1.0f, 1.0f);
        out.lx = Clamp((static_cast<float>(raw[7]) - 128.0f) / 128.0f, -1.0f, 1.0f);
        out.ly = Clamp((128.0f - static_cast<float>(raw[8])) / 128.0f, -1.0f, 1.0f);
    }

    out.valid = true;
    return true;
}

} // namespace jf
