/**
 * @file as5600.cpp
 * @brief AS5600 12 位 I2C 磁绝对值编码器驱动实现。
 */

#include "as5600.hpp"
#include "math_utils.hpp"

namespace jf {

namespace {

constexpr uint16_t kRegRawAngle = 0x0Cu;

} // namespace

void As5600::UpdateRaw(uint16_t raw12) noexcept {
    const uint16_t v = raw12 & 0x0FFFu;
    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const float ang =
        Wrap2Pi((static_cast<float>(v) / 4096.0f) * kTwoPi - cfg_.zero_offset_rad);
    raw_angle_ = v;
    angle_rad_ = sign * ang;
    total_angle_rad_ = sign * unwrap_.Update(ang);
    valid_ = true;
}

bsp_status_t As5600::Init(const As5600Config &cfg) noexcept {
    cfg_ = cfg;
    i2c_ = nullptr;
    raw_angle_ = 0u;
    angle_rad_ = 0.0f;
    total_angle_rad_ = 0.0f;
    valid_ = false;
    initialized_ = false;

    (void)unwrap_.Init(kTwoPi);

    bsp_i2c_cfg_t icfg{};
    icfg.bus = cfg_.bus;
    icfg.dev_addr_7bit = kAs5600I2cAddr;
    icfg.mode = BSP_I2C_MODE_BLOCKING;
    icfg.timeout_ms = (cfg_.timeout_ms > 0u) ? cfg_.timeout_ms : 10u;

    i2c_ = bsp_i2c_open(&icfg);
    if (i2c_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t As5600::Read() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t buf[2]{};
    const bsp_status_t st = bsp_i2c_mem_read(i2c_, kRegRawAngle, false, buf, 2u);
    if (st != BSP_OK) {
        valid_ = false;
        return st;
    }

    const uint16_t raw =
        static_cast<uint16_t>((static_cast<uint16_t>(buf[0] & 0x0Fu) << 8) | buf[1]);
    UpdateRaw(raw);
    return BSP_OK;
}

} // namespace jf
