/**
 * @file mpu6050.cpp
 * @brief MPU6050 六轴 I2C IMU 驱动实现。
 */

#include "mpu6050.hpp"

#include <cstddef>

#include "bsp_dwt.h"
#include "math_utils.hpp"

namespace jf {

namespace {

inline constexpr uint8_t kRegPwrMgmt1 = 0x6Bu;
inline constexpr uint8_t kRegSmplrtDiv = 0x19u;
inline constexpr uint8_t kRegConfig = 0x1Au;
inline constexpr uint8_t kRegGyroConfig = 0x1Bu;
inline constexpr uint8_t kRegAccelConfig = 0x1Cu;
inline constexpr uint8_t kRegAccelXoutH = 0x3Bu;
inline constexpr uint8_t kRegWhoAmI = 0x75u;

int16_t ReadBe16(const uint8_t *p) noexcept {
    return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

} // namespace

void Mpu6050::ParseRaw14(const uint8_t raw14[14], const float gyro_bias[3],
                         Mpu6050State &out) noexcept {
    if (raw14 == nullptr) {
        return;
    }

    const int16_t ax = ReadBe16(&raw14[0]);
    const int16_t ay = ReadBe16(&raw14[2]);
    const int16_t az = ReadBe16(&raw14[4]);
    const int16_t tp = ReadBe16(&raw14[6]);
    const int16_t gx = ReadBe16(&raw14[8]);
    const int16_t gy = ReadBe16(&raw14[10]);
    const int16_t gz = ReadBe16(&raw14[12]);

    /* 默认 ±2g (16384 LSB/g) 与 ±250°/s (131 LSB/(°/s))。 */
    constexpr float kAccScale = 9.80665f / 16384.0f;
    constexpr float kGyroScale = kDegToRad / 131.0f;
    const float bx = (gyro_bias != nullptr) ? gyro_bias[0] : 0.0f;
    const float by = (gyro_bias != nullptr) ? gyro_bias[1] : 0.0f;
    const float bz = (gyro_bias != nullptr) ? gyro_bias[2] : 0.0f;

    out.accel_m_s2[0] = static_cast<float>(ax) * kAccScale;
    out.accel_m_s2[1] = static_cast<float>(ay) * kAccScale;
    out.accel_m_s2[2] = static_cast<float>(az) * kAccScale;
    out.temp_c = static_cast<float>(tp) / 340.0f + 36.53f;
    out.gyro_rad_s[0] = static_cast<float>(gx) * kGyroScale - bx;
    out.gyro_rad_s[1] = static_cast<float>(gy) * kGyroScale - by;
    out.gyro_rad_s[2] = static_cast<float>(gz) * kGyroScale - bz;
    out.valid = true;
}

bsp_status_t Mpu6050::Init(const Mpu6050Config &cfg) noexcept {
    cfg_ = cfg;
    i2c_ = nullptr;
    state_ = {};
    initialized_ = false;

    bsp_i2c_cfg_t icfg{};
    icfg.bus = cfg_.bus;
    icfg.dev_addr_7bit = (cfg_.dev_addr_7bit != 0u) ? cfg_.dev_addr_7bit : kMpu6050DefaultAddr;
    icfg.mode = BSP_I2C_MODE_BLOCKING;
    icfg.timeout_ms = (cfg_.timeout_ms > 0u) ? cfg_.timeout_ms : 20u;

    i2c_ = bsp_i2c_open(&icfg);
    if (i2c_ == nullptr) {
        return BSP_ERR_IO;
    }

    uint8_t who = 0u;
    if (bsp_i2c_mem_read(i2c_, kRegWhoAmI, false, &who, 1u) != BSP_OK) {
        return BSP_ERR_IO;
    }
    if ((who & 0x7Eu) != (kMpu6050WhoAmI & 0x7Eu)) {
        return BSP_ERR_NOT_READY;
    }

    constexpr uint8_t kZero = 0x00u;
    constexpr uint8_t kDlpf = 0x03u;
    (void)bsp_i2c_mem_write(i2c_, kRegPwrMgmt1, false, &kZero, 1u);
    (void)bsp_i2c_mem_write(i2c_, kRegSmplrtDiv, false, &kZero, 1u);
    (void)bsp_i2c_mem_write(i2c_, kRegConfig, false, &kDlpf, 1u);
    (void)bsp_i2c_mem_write(i2c_, kRegGyroConfig, false, &kZero, 1u);
    (void)bsp_i2c_mem_write(i2c_, kRegAccelConfig, false, &kZero, 1u);

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Mpu6050::Read() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t raw[14]{};
    const bsp_status_t st = bsp_i2c_mem_read(i2c_, kRegAccelXoutH, false, raw, sizeof(raw));
    if (st != BSP_OK) {
        state_.valid = false;
        return st;
    }

    ParseRaw14(raw, state_.gyro_bias, state_);
    return BSP_OK;
}

void Mpu6050::SetGyroBias(const float bias_rad_s[3]) noexcept {
    if (bias_rad_s == nullptr) {
        return;
    }
    state_.gyro_bias[0] = bias_rad_s[0];
    state_.gyro_bias[1] = bias_rad_s[1];
    state_.gyro_bias[2] = bias_rad_s[2];
}

bool Mpu6050::ReadSample(ImuSample &out) noexcept {
    out = {};
    if (Read() != BSP_OK) {
        return false;
    }
    for (std::size_t i = 0u; i < 3u; ++i) {
        out.accel_m_s2[i] = state_.accel_m_s2[i];
        out.gyro_rad_s[i] = state_.gyro_rad_s[i];
    }
    out.temp_c = state_.temp_c;
    out.timestamp_us = bsp_dwt_now_us();
    out.has_attitude = false;
    out.valid = state_.valid;
    return state_.valid;
}

} // namespace jf
