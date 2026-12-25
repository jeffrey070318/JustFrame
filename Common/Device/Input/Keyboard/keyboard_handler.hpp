/**
 * @file keyboard_handler.hpp
 * @brief RoboMaster 键鼠位域事件处理器（上升沿/下降沿/长按检测与组合键识别）。
 */

#pragma once

#include <cstdint>

namespace jf {

/* 大疆 DBUS / VT13 / 裁判 0x0304 标准 16 位键盘位掩码定义。 */
inline constexpr uint16_t kKbKeyW = static_cast<uint16_t>(1u << 0);
inline constexpr uint16_t kKbKeyS = static_cast<uint16_t>(1u << 1);
inline constexpr uint16_t kKbKeyA = static_cast<uint16_t>(1u << 2);
inline constexpr uint16_t kKbKeyD = static_cast<uint16_t>(1u << 3);
inline constexpr uint16_t kKbKeyShift = static_cast<uint16_t>(1u << 4);
inline constexpr uint16_t kKbKeyCtrl = static_cast<uint16_t>(1u << 5);
inline constexpr uint16_t kKbKeyQ = static_cast<uint16_t>(1u << 6);
inline constexpr uint16_t kKbKeyE = static_cast<uint16_t>(1u << 7);
inline constexpr uint16_t kKbKeyR = static_cast<uint16_t>(1u << 8);
inline constexpr uint16_t kKbKeyF = static_cast<uint16_t>(1u << 9);
inline constexpr uint16_t kKbKeyG = static_cast<uint16_t>(1u << 10);
inline constexpr uint16_t kKbKeyZ = static_cast<uint16_t>(1u << 11);
inline constexpr uint16_t kKbKeyX = static_cast<uint16_t>(1u << 12);
inline constexpr uint16_t kKbKeyC = static_cast<uint16_t>(1u << 13);
inline constexpr uint16_t kKbKeyV = static_cast<uint16_t>(1u << 14);
inline constexpr uint16_t kKbKeyB = static_cast<uint16_t>(1u << 15);

class KeyboardHandler {
public:
    KeyboardHandler() noexcept = default;
    explicit KeyboardHandler(uint32_t long_press_th_ms) noexcept { Init(long_press_th_ms); }

    void Init(uint32_t long_press_th_ms = 500u) noexcept;
    void Update(uint16_t key_bits, uint32_t dt_ms) noexcept;

    bool IsPressed(uint16_t mask) const noexcept { return (raw_bits_ & mask) == mask; }
    bool IsRising(uint16_t mask) const noexcept { return (rising_bits_ & mask) == mask; }
    bool IsFalling(uint16_t mask) const noexcept { return (falling_bits_ & mask) == mask; }
    bool IsLongPressed(uint16_t mask) const noexcept { return (long_press_bits_ & mask) == mask; }
    bool IsToggled(uint16_t mask) const noexcept { return (toggle_bits_ & mask) == mask; }

    /* 组合键上升沿判定：当 modifier_mask 均处于按下态且 key_bit 本拍发生上升沿时返回 true。 */
    bool ComboRising(uint16_t modifier_mask, uint16_t key_bit) const noexcept {
        return ((raw_bits_ & modifier_mask) == modifier_mask) && ((rising_bits_ & key_bit) != 0u);
    }

private:
    uint16_t raw_bits_{0u};
    uint16_t prev_bits_{0u};
    uint16_t rising_bits_{0u};
    uint16_t falling_bits_{0u};
    uint16_t long_press_bits_{0u};
    uint16_t toggle_bits_{0u};
    uint32_t press_ms_[16]{};
    uint32_t long_press_th_ms_{500u};
};

} // namespace jf
