/**
 * @file jy901s.cpp
 * @brief 维特 JY901S 九轴 I2C IMU 驱动实现。
 */

#include "jy901s.hpp"

#include <cstddef>

#include "bsp_dwt.h"
#include "math_utils.hpp"

namespace jf {

namespace {

inline constexpr uint8_t kRegAx = 0x34u;

int16_t ReadLe16(const uint8_t *p) noexcept {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) |
                                (static_cast<uint16_t>(p[1]) << 8));
}

} // namespace

void Jy901s::ParseBlock24(const uint8_t raw24[24], Jy901sState &out) noexcept {
    if (raw24 == nullptr) {
        return;
    }

    /* 0x34..0x3F 共 12 个 16 位小端寄存器：AX..AZ(±16g), GX..GZ(±2000°/s), HX..HZ, Roll..Yaw(±180°)。 */
    for (uint8_t i = 0u; i < 3u; ++i) {
        out.accel_m_s2[i] =
            (static_cast<float>(ReadLe16(&raw24[i * 2u])) / 32768.0f) * 16.0f * 9.80665f;
        out.gyro_rad_s[i] =
            (static_cast<float>(ReadLe16(&raw24[6u + i * 2u])) / 32768.0f) * 2000.0f * kDegToRad;
        out.mag_raw[i] = static_cast<float>(ReadLe16(&raw24[12u + i * 2u]));
        out.euler_rad[i] = (static_cast<float>(ReadLe16(&raw24[18u + i * 2u])) / 32768.0f) * kPi;
    }
    out.valid = true;
}

bsp_status_t Jy901s::Init(const Jy901sConfig &cfg) noexcept {
    cfg_ = cfg;
    i2c_ = nullptr;
    daemon_ = Daemon{};
    state_ = {};
    initialized_ = false;

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    bsp_i2c_cfg_t icfg{};
    icfg.bus = cfg_.bus;
    icfg.dev_addr_7bit = (cfg_.dev_addr_7bit != 0u) ? cfg_.dev_addr_7bit : kJy901sDefaultAddr;
    icfg.mode = BSP_I2C_MODE_BLOCKING;
    icfg.timeout_ms = (cfg_.timeout_ms > 0u) ? cfg_.timeout_ms : 15u;

    i2c_ = bsp_i2c_open(&icfg);
    if (i2c_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Jy901s::Read() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t raw[24]{};
    const bsp_status_t st = bsp_i2c_mem_read(i2c_, kRegAx, false, raw, sizeof(raw));
    if (st != BSP_OK) {
        state_.valid = false;
        return st;
    }

    ParseBlock24(raw, state_);
    if (daemon_.Valid()) {
        daemon_.Feed();
    }
    state_.online = true;
    return BSP_OK;
}

bool Jy901s::ReadSample(ImuSample &out) noexcept {
    out = {};
    if (Read() != BSP_OK) {
        return false;
    }
    for (std::size_t i = 0u; i < 3u; ++i) {
        out.accel_m_s2[i] = state_.accel_m_s2[i];
        out.gyro_rad_s[i] = state_.gyro_rad_s[i];
        out.euler_rad[i] = state_.euler_rad[i];
    }
    out.timestamp_us = bsp_dwt_now_us();
    out.has_attitude = true;
    out.valid = state_.valid;
    return state_.valid;
}

bool Jy901s::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : (initialized_ && state_.valid);
}

} // namespace jf
