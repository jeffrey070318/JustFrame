/**
 * @file ps2.hpp
 * @brief PS2 游戏手柄 9 字节交互协议解析（16 键位掩码与 4 模拟摇杆轴归一化）。
 */

#pragma once

#include <cstdint>

namespace jf {

/* mode: 0x41=数字红灯关, 0x73=模拟红灯亮；key_mask 高有效（已取反）；摇杆 Y 轴向上为正。 */
struct Ps2State {
    uint8_t mode{0u};
    uint16_t key_mask{0u};
    float rx{0.0f};
    float ry{0.0f};
    float lx{0.0f};
    float ly{0.0f};
    bool valid{false};
};

class Ps2 {
public:
    /* 解析 PS2 经典 9 字节返回帧（raw[1]=mode, raw[2]=0x5A, raw[3..4]=按键低有效, raw[5..8]=RX/RY/LX/LY）。 */
    static bool ParseFrame(const uint8_t raw[9], Ps2State &out) noexcept;
};

} // namespace jf
