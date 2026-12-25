/**
 * @file keyboard_handler.cpp
 * @brief RoboMaster 键鼠位域事件处理器实现。
 */

#include "keyboard_handler.hpp"

namespace jf {

void KeyboardHandler::Init(uint32_t long_press_th_ms) noexcept {
    *this = KeyboardHandler{};
    long_press_th_ms_ = (long_press_th_ms > 0u) ? long_press_th_ms : 500u;
}

void KeyboardHandler::Update(uint16_t key_bits, uint32_t dt_ms) noexcept {
    prev_bits_ = raw_bits_;
    raw_bits_ = key_bits;
    rising_bits_ = static_cast<uint16_t>(key_bits & static_cast<uint16_t>(~prev_bits_));
    falling_bits_ = static_cast<uint16_t>(static_cast<uint16_t>(~key_bits) & prev_bits_);
    toggle_bits_ ^= rising_bits_;

    uint16_t lp = 0u;
    for (uint8_t i = 0u; i < 16u; ++i) {
        const uint16_t bit = static_cast<uint16_t>(1u << i);
        if ((key_bits & bit) == 0u) {
            press_ms_[i] = 0u;
            continue;
        }
        if (press_ms_[i] < 0xFFFF0000u) {
            press_ms_[i] += dt_ms;
        }
        if (press_ms_[i] >= long_press_th_ms_) {
            lp |= bit;
        }
    }
    long_press_bits_ = lp;
}

} // namespace jf
