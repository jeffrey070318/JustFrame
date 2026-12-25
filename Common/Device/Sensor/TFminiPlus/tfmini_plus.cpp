/**
 * @file tfmini_plus.cpp
 * @brief 北醒 TFmini Plus I2C 单点激光测距驱动实现。
 */

#include "tfmini_plus.hpp"
#include "bsp_dwt.h"
#include "crc.hpp"

namespace jf {

namespace {

/* 标准测距读取指令：请求 9 字节 mm 单位输出帧（校验和 0x65）。 */
constexpr uint8_t kCmdReadMm[5] = {0x5Au, 0x05u, 0x00u, 0x06u, 0x65u};

} // namespace

bsp_status_t TfminiPlus::Init(const TfminiPlusConfig &cfg) noexcept {
    const uint8_t addr = (cfg.dev_addr_7bit == 0u) ? kTfminiPlusDefaultAddr : cfg.dev_addr_7bit;
    if (addr < 0x08u || addr > 0x77u) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    cfg_.dev_addr_7bit = addr;
    if (cfg_.timeout_ms == 0u) {
        cfg_.timeout_ms = kTfminiPlusDefaultTimeoutMs;
    }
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
    icfg.dev_addr_7bit = cfg_.dev_addr_7bit;
    icfg.mode = BSP_I2C_MODE_BLOCKING;
    icfg.timeout_ms = cfg_.timeout_ms;

    i2c_ = bsp_i2c_open(&icfg);
    if (i2c_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bool TfminiPlus::ParseFrame(const uint8_t raw[kTfminiPlusFrameLen], uint16_t *dist_mm,
                            uint16_t *strength, float *temp_c) noexcept {
    if (raw == nullptr || raw[0] != kTfminiPlusFrameHeader || raw[1] != kTfminiPlusFrameHeader) {
        return false;
    }

    if (ChecksumSum8(raw, kTfminiPlusFrameLen - 1u) != raw[kTfminiPlusFrameLen - 1u]) {
        return false;
    }

    const uint16_t dist =
        static_cast<uint16_t>(static_cast<uint16_t>(raw[2]) | (static_cast<uint16_t>(raw[3]) << 8));
    const uint16_t str =
        static_cast<uint16_t>(static_cast<uint16_t>(raw[4]) | (static_cast<uint16_t>(raw[5]) << 8));
    const int16_t temp_raw =
        static_cast<int16_t>(static_cast<uint16_t>(raw[6]) | (static_cast<uint16_t>(raw[7]) << 8));

    if (dist_mm != nullptr) {
        *dist_mm = dist;
    }
    if (strength != nullptr) {
        *strength = str;
    }
    if (temp_c != nullptr) {
        *temp_c = static_cast<float>(temp_raw) / 8.0f - 256.0f;
    }
    return true;
}

bsp_status_t TfminiPlus::Poll() noexcept {
    if (!initialized_) {
        return BSP_ERR_NOT_READY;
    }

    bsp_status_t st =
        bsp_i2c_transmit(i2c_, kCmdReadMm, static_cast<uint16_t>(sizeof(kCmdReadMm)));
    if (st != BSP_OK) {
        state_.valid = false;
        return st;
    }

    st = bsp_i2c_receive(i2c_, rx_buf_, static_cast<uint16_t>(kTfminiPlusFrameLen));
    if (st != BSP_OK) {
        state_.valid = false;
        return st;
    }

    uint16_t dist = 0u;
    uint16_t str = 0u;
    float temp = 0.0f;
    if (!ParseFrame(rx_buf_, &dist, &str, &temp)) {
        state_.valid = false;
        return BSP_ERR_IO;
    }

    state_.dist_mm = dist;
    state_.strength = str;
    state_.temp_c = temp;
    state_.rx_count += 1u;
    state_.last_rx_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    state_.valid =
        (str >= kTfminiPlusMinStrength && str != kTfminiPlusOverexposure && dist > 0u);
    if (daemon_.Valid()) {
        daemon_.Feed();
    }
    return BSP_OK;
}

TfminiPlusState TfminiPlus::State() const noexcept {
    TfminiPlusState out = state_;
    out.online = IsOnline();
    return out;
}

float TfminiPlus::DistanceMm() const noexcept {
    if (!initialized_ || !state_.valid) {
        return -1.0f;
    }
    return static_cast<float>(state_.dist_mm);
}

bool TfminiPlus::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : state_.valid;
}

} // namespace jf
