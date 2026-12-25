/**
 * @file power_meter.hpp
 * @brief 底盘功率计驱动（支持 I2C INA260 与 CAN 功率计含本地缓冲能量积分）。
 */

#pragma once

#include <cstdint>

#include "bsp_can.h"
#include "bsp_i2c.h"
#include "bsp_status.h"
#include "daemon.hpp"

namespace jf {

inline constexpr uint8_t kIna260DefaultAddr = 0x40u;

struct PowerMeterState {
    float voltage_v{0.0f};
    float current_a{0.0f};
    float power_w{0.0f};
    float buffer_energy_j{0.0f}; /* 本地估算缓冲能量 [J]（CAN 功率计模式） */
    bool valid{false};
};

class Ina260 {
public:
    bsp_status_t Init(bsp_i2c_bus_t bus, uint8_t dev_addr_7bit = kIna260DefaultAddr) noexcept;
    bsp_status_t Read() noexcept;
    const PowerMeterState &State() const noexcept { return state_; }

    static void ConvertRaw(int16_t raw_cur, uint16_t raw_vbus, uint16_t raw_pwr,
                           PowerMeterState &out) noexcept;

private:
    bsp_i2c_dev_t *i2c_{nullptr};
    PowerMeterState state_{};
    bool initialized_{false};
};

struct PowerMeterCanConfig {
    bsp_can_bus_t bus{BSP_CAN_BUS_1};
    uint32_t rx_id{0u};
    uint32_t daemon_timeout_ms{0u};
    DaemonGroup daemon_group{kDaemonGroupNone};
};

class PowerMeterCan {
public:
    bsp_status_t Init(const PowerMeterCanConfig &cfg) noexcept;
    void GetState(PowerMeterState &out, bool *online_out = nullptr) const noexcept;
    PowerMeterState State() const noexcept;
    bool IsOnline() const noexcept;

    /* CAN 功率计解析（8B 帧：前 4B float 电压 V，后 4B float 电流 A）与本地缓冲能量积分更新。 */
    static bool ParseCanFrame(const uint8_t data[8], PowerMeterState &state) noexcept;
    static void UpdateBuffer(PowerMeterState &state, float power_limit_w,
                             float max_buffer_j, float dt_s) noexcept;

private:
    static void CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept;
    void OnCanRx(const bsp_can_frame_t *frame) noexcept;

    PowerMeterCanConfig cfg_{};
    bsp_can_dev_t *can_dev_{nullptr};
    DaemonDev *daemon_{nullptr};
    PowerMeterState state_{};
    uint32_t rx_count_{0u};
    bool initialized_{false};
};

} // namespace jf
