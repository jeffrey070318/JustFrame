/**
 * @file ist8310.cpp
 * @brief IST8310 三轴磁力计 I2C 驱动实现。
 */

#include "ist8310.hpp"
#include "bsp_dwt.h"

namespace jf {

namespace {

constexpr uint16_t kRegWai = 0x00u;
constexpr uint16_t kRegData = 0x03u;
constexpr uint16_t kRegCntl1 = 0x0Au;
constexpr uint16_t kRegCntl2 = 0x0Bu;
constexpr uint16_t kRegAvg = 0x41u;
constexpr uint16_t kRegPdcnt = 0x42u;

} // namespace

void Ist8310::ParseRaw(const uint8_t raw6[6], float mag_ut_out[3]) noexcept {
    if (raw6 == nullptr || mag_ut_out == nullptr) {
        return;
    }
    const int16_t mx = static_cast<int16_t>(static_cast<uint16_t>(raw6[0]) |
                                            (static_cast<uint16_t>(raw6[1]) << 8));
    const int16_t my = static_cast<int16_t>(static_cast<uint16_t>(raw6[2]) |
                                            (static_cast<uint16_t>(raw6[3]) << 8));
    const int16_t mz = static_cast<int16_t>(static_cast<uint16_t>(raw6[4]) |
                                            (static_cast<uint16_t>(raw6[5]) << 8));
    mag_ut_out[0] = static_cast<float>(mx) * 0.3f;
    mag_ut_out[1] = static_cast<float>(my) * 0.3f;
    mag_ut_out[2] = static_cast<float>(mz) * 0.3f;
}

bsp_status_t Ist8310::Init(const Ist8310Config &cfg) noexcept {
    cfg_ = cfg;
    i2c_ = nullptr;
    state_ = {};
    initialized_ = false;

    if (cfg_.rst_pin != BSP_GPIO_PIN_NONE) {
        (void)bsp_gpio_write(cfg_.rst_pin, false);
        bsp_dwt_delay_us(20000u);
        (void)bsp_gpio_write(cfg_.rst_pin, true);
        bsp_dwt_delay_us(20000u);
    }

    bsp_i2c_cfg_t icfg{};
    icfg.bus = cfg_.bus;
    icfg.dev_addr_7bit = (cfg_.dev_addr_7bit != 0u) ? cfg_.dev_addr_7bit : kIst8310I2cAddr;
    icfg.mode = BSP_I2C_MODE_BLOCKING;
    icfg.timeout_ms = (cfg_.timeout_ms > 0u) ? cfg_.timeout_ms : 20u;

    i2c_ = bsp_i2c_open(&icfg);
    if (i2c_ == nullptr) {
        return BSP_ERR_IO;
    }

    uint8_t who = 0u;
    if (bsp_i2c_mem_read(i2c_, kRegWai, false, &who, 1u) != BSP_OK) {
        return BSP_ERR_IO;
    }
    state_.chip_id = who;
    if (who != kIst8310WhoAmI) {
        return BSP_ERR_NOT_READY;
    }

    /* 连续 200 Hz 模式 + 4 次硬件平均 + 标准脉宽。 */
    const uint8_t cntl2 = 0x08u;
    const uint8_t avg = 0x09u;
    const uint8_t pdcnt = 0xC0u;
    const uint8_t cntl1 = 0x0Bu;
    (void)bsp_i2c_mem_write(i2c_, kRegCntl2, false, &cntl2, 1u);
    (void)bsp_i2c_mem_write(i2c_, kRegAvg, false, &avg, 1u);
    (void)bsp_i2c_mem_write(i2c_, kRegPdcnt, false, &pdcnt, 1u);
    (void)bsp_i2c_mem_write(i2c_, kRegCntl1, false, &cntl1, 1u);

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Ist8310::Read() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    uint8_t raw[6]{};
    const bsp_status_t st = bsp_i2c_mem_read(i2c_, kRegData, false, raw, sizeof(raw));
    if (st != BSP_OK) {
        state_.valid = false;
        return st;
    }

    ParseRaw(raw, state_.mag_ut);
    state_.valid = true;
    return BSP_OK;
}

} // namespace jf
