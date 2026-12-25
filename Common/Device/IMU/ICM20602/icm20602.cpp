/**
 * @file icm20602.cpp
 * @brief ICM-20602 六轴 SPI IMU 驱动实现。
 */

#include "icm20602.hpp"

#include <cstddef>

#include "bsp_dwt.h"
#include "math_utils.hpp"

namespace jf {

namespace {

inline constexpr uint8_t kRegPwrMgmt1 = 0x6Bu;
inline constexpr uint8_t kRegGyroConfig = 0x1Bu;
inline constexpr uint8_t kRegAccelConfig = 0x1Cu;
inline constexpr uint8_t kRegAccelXoutH = 0x3Bu;
inline constexpr uint8_t kRegWhoAmI = 0x75u;

int16_t ReadBe16(const uint8_t *p) noexcept {
    return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

} // namespace

bsp_status_t Icm20602::WriteReg(uint8_t reg, uint8_t val) noexcept {
    const uint8_t tx[2]{static_cast<uint8_t>(reg & 0x7Fu), val};
    return bsp_spi_transmit(spi_, tx, 2u);
}

void Icm20602::ParseRaw14(const uint8_t raw14[14], const float gyro_bias[3],
                          Icm20602State &out) noexcept {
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

    /* ±8g (4096 LSB/g) 与 ±2000°/s (16.384 LSB/(°/s))。 */
    constexpr float kAccScale = 9.80665f / 4096.0f;
    constexpr float kGyroScale = kDegToRad / 16.384f;
    const float bx = (gyro_bias != nullptr) ? gyro_bias[0] : 0.0f;
    const float by = (gyro_bias != nullptr) ? gyro_bias[1] : 0.0f;
    const float bz = (gyro_bias != nullptr) ? gyro_bias[2] : 0.0f;

    out.accel_m_s2[0] = static_cast<float>(ax) * kAccScale;
    out.accel_m_s2[1] = static_cast<float>(ay) * kAccScale;
    out.accel_m_s2[2] = static_cast<float>(az) * kAccScale;
    out.temp_c = static_cast<float>(tp) / 326.8f + 25.0f;
    out.gyro_rad_s[0] = static_cast<float>(gx) * kGyroScale - bx;
    out.gyro_rad_s[1] = static_cast<float>(gy) * kGyroScale - by;
    out.gyro_rad_s[2] = static_cast<float>(gz) * kGyroScale - bz;
    out.valid = true;
}

bsp_status_t Icm20602::Init(const Icm20602Config &cfg) noexcept {
    cfg_ = cfg;
    spi_ = nullptr;
    state_ = {};
    initialized_ = false;

    bsp_spi_cfg_t scfg{};
    scfg.bus = cfg_.spi_bus;
    scfg.cs_pin = cfg_.cs_pin;
    scfg.cs_active_low = true;
    scfg.mode = BSP_SPI_MODE_BLOCKING;
    scfg.timeout_ms = 10u;

    spi_ = bsp_spi_open(&scfg);
    if (spi_ == nullptr) {
        return BSP_ERR_IO;
    }

    const uint8_t tx_id[2]{static_cast<uint8_t>(kRegWhoAmI | 0x80u), 0x00u};
    uint8_t rx_id[2]{};
    if (bsp_spi_transceive(spi_, tx_id, rx_id, 2u) != BSP_OK) {
        return BSP_ERR_IO;
    }
    if (rx_id[1] != kIcm20602WhoAmI) {
        return BSP_ERR_NOT_READY;
    }

    (void)WriteReg(kRegPwrMgmt1, 0x01u);
    (void)WriteReg(kRegGyroConfig, 0x18u);  /* ±2000°/s */
    (void)WriteReg(kRegAccelConfig, 0x10u); /* ±8g */

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Icm20602::Read() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t tx[15]{};
    uint8_t rx[15]{};
    tx[0] = static_cast<uint8_t>(kRegAccelXoutH | 0x80u);
    const bsp_status_t st = bsp_spi_transceive(spi_, tx, rx, sizeof(tx));
    if (st != BSP_OK) {
        state_.valid = false;
        return st;
    }

    ParseRaw14(&rx[1], state_.gyro_bias, state_);
    return BSP_OK;
}

void Icm20602::SetGyroBias(const float bias_rad_s[3]) noexcept {
    if (bias_rad_s == nullptr) {
        return;
    }
    state_.gyro_bias[0] = bias_rad_s[0];
    state_.gyro_bias[1] = bias_rad_s[1];
    state_.gyro_bias[2] = bias_rad_s[2];
}

bool Icm20602::ReadSample(ImuSample &out) noexcept {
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
