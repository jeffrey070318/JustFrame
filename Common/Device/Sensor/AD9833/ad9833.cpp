/**
 * @file ad9833.cpp
 * @brief AD9833 SPI DDS 波形发生器驱动实现。
 */

#include "ad9833.hpp"
#include <cmath>

namespace jf {

namespace {

constexpr uint16_t kCtrlB28 = 0x2000u;
constexpr uint16_t kCtrlReset = 0x0100u;
constexpr uint16_t kCtrlOpbiten = 0x0020u;
constexpr uint16_t kCtrlDiv2 = 0x0008u;
constexpr uint16_t kCtrlMode = 0x0002u;

} // namespace

uint32_t Ad9833::CalcFreqWord(double freq_hz, double mclk_hz) noexcept {
    if (freq_hz <= 0.0 || mclk_hz <= 0.0) {
        return 0u;
    }
    const double word = (freq_hz * 268435456.0) / mclk_hz;
    if (word >= 268435455.0) {
        return 0x0FFFFFFFu;
    }
    return static_cast<uint32_t>(word + 0.5);
}

uint16_t Ad9833::CalcPhaseWord(float phase_deg) noexcept {
    if (!std::isfinite(phase_deg)) {
        return 0u;
    }
    float deg = std::fmod(phase_deg, 360.0f);
    if (deg < 0.0f) {
        deg += 360.0f;
    }
    return static_cast<uint16_t>(((deg / 360.0f) * 4096.0f) + 0.5f) & 0x0FFFu;
}

bsp_status_t Ad9833::WriteReg(uint16_t word) noexcept {
    const uint8_t tx[2] = {
        static_cast<uint8_t>(word >> 8),
        static_cast<uint8_t>(word & 0xFFu),
    };
    return bsp_spi_transmit(spi_, tx, 2u);
}

bsp_status_t Ad9833::Init(const Ad9833Config &cfg) noexcept {
    cfg_ = cfg;
    spi_ = nullptr;
    initialized_ = false;
    if (cfg_.mclk_hz <= 0.0) {
        cfg_.mclk_hz = kAd9833DefaultMclkHz;
    }

    bsp_spi_cfg_t scfg{};
    scfg.bus = cfg_.spi_bus;
    scfg.cs_pin = cfg_.fsync_pin;
    scfg.cs_active_low = true;
    scfg.mode = BSP_SPI_MODE_BLOCKING;
    scfg.timeout_ms = 10u;

    spi_ = bsp_spi_open(&scfg);
    if (spi_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return WriteReg(kCtrlReset);
}

bsp_status_t Ad9833::SetOutput(Ad9833Wave wave, double freq_hz, float phase_deg) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    const uint32_t fword = CalcFreqWord(freq_hz, cfg_.mclk_hz);
    const uint16_t freq_lsb = static_cast<uint16_t>(0x4000u | (fword & 0x3FFFu));
    const uint16_t freq_msb = static_cast<uint16_t>(0x4000u | ((fword >> 14) & 0x3FFFu));
    const uint16_t phase_reg = static_cast<uint16_t>(0xC000u | CalcPhaseWord(phase_deg));

    uint16_t mode_reg = kCtrlB28;
    if (wave == Ad9833Wave::Triangle) {
        mode_reg |= kCtrlMode;
    }
    if (wave == Ad9833Wave::Square) {
        mode_reg |= static_cast<uint16_t>(kCtrlOpbiten | kCtrlDiv2);
    }

    bsp_status_t st = WriteReg(static_cast<uint16_t>(kCtrlB28 | kCtrlReset));
    if (st != BSP_OK) {
        return st;
    }
    st = WriteReg(freq_lsb);
    if (st != BSP_OK) {
        return st;
    }
    st = WriteReg(freq_msb);
    if (st != BSP_OK) {
        return st;
    }
    st = WriteReg(phase_reg);
    if (st != BSP_OK) {
        return st;
    }
    return WriteReg(mode_reg);
}

} // namespace jf
