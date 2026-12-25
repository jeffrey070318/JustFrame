/**
 * @file tof400c.cpp
 * @brief TOF400C（VL53L1X）I2C 激光测距驱动实现。
 */

#include "tof400c.hpp"

namespace jf {

namespace {

constexpr uint16_t kRegModelId = 0x010Fu;
constexpr uint16_t kRegModeStart = 0x0087u;
constexpr uint16_t kRegIntClear = 0x0086u;
constexpr uint16_t kRegResultBlk = 0x0089u;

} // namespace

void Tof400c::ParseResult(const uint8_t raw17[kTof400cResultLen], Tof400cState &out) noexcept {
    if (raw17 == nullptr) {
        return;
    }
    out.range_status = static_cast<uint8_t>(raw17[0] & 0x1Fu);
    out.dist_mm = static_cast<uint16_t>((static_cast<uint16_t>(raw17[13]) << 8) | raw17[14]);
    /* VL53L1X 内部状态 9 对应有效测距。 */
    out.valid = (out.range_status == 9u) && (out.dist_mm > 0u) && (out.dist_mm <= 4000u);
}

bsp_status_t Tof400c::Init(const Tof400cConfig &cfg) noexcept {
    cfg_ = cfg;
    i2c_ = nullptr;
    state_ = {};
    initialized_ = false;

    bsp_i2c_cfg_t icfg{};
    icfg.bus = cfg_.bus;
    icfg.dev_addr_7bit = (cfg_.dev_addr_7bit != 0u) ? cfg_.dev_addr_7bit : kTof400cI2cAddr;
    icfg.mode = BSP_I2C_MODE_BLOCKING;
    icfg.timeout_ms = (cfg_.timeout_ms > 0u) ? cfg_.timeout_ms : 30u;

    i2c_ = bsp_i2c_open(&icfg);
    if (i2c_ == nullptr) {
        return BSP_ERR_IO;
    }

    uint8_t id_buf[2]{};
    if (bsp_i2c_mem_read(i2c_, kRegModelId, true, id_buf, 2u) != BSP_OK) {
        return BSP_ERR_IO;
    }

    state_.model_id =
        static_cast<uint16_t>((static_cast<uint16_t>(id_buf[0]) << 8) | id_buf[1]);
    if (state_.model_id != kTof400cModelId) {
        return BSP_ERR_NOT_READY;
    }

    const uint8_t start_cmd = 0x40u;
    (void)bsp_i2c_mem_write(i2c_, kRegModeStart, true, &start_cmd, 1u);
    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Tof400c::Poll() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t blk[kTof400cResultLen]{};
    const bsp_status_t st =
        bsp_i2c_mem_read(i2c_, kRegResultBlk, true, blk, static_cast<uint16_t>(sizeof(blk)));
    if (st != BSP_OK) {
        state_.valid = false;
        return st;
    }

    ParseResult(blk, state_);
    const uint8_t clr = 0x01u;
    (void)bsp_i2c_mem_write(i2c_, kRegIntClear, true, &clr, 1u);
    return BSP_OK;
}

} // namespace jf
