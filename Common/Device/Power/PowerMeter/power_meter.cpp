/**
 * @file power_meter.cpp
 * @brief INA260 I2C 功率计与 CAN 功率计缓冲能量积分实现。
 */

#include "power_meter.hpp"

#include <cmath>
#include <cstring>

#include "math_utils.hpp"

namespace jf {

namespace {

inline constexpr uint8_t kIna260RegCurrent = 0x01u;
inline constexpr uint8_t kIna260RegVoltage = 0x02u;
inline constexpr uint8_t kIna260RegPower = 0x03u;

} // namespace

void Ina260::ConvertRaw(int16_t raw_cur, uint16_t raw_vbus, uint16_t raw_pwr,
                        PowerMeterState &out) noexcept
{
    /* INA260 手册换算：电流 1.25 mA/LSB，总线电压 1.25 mV/LSB，功率 10 mW/LSB。 */
    out.current_a = static_cast<float>(raw_cur) * 0.00125f;
    out.voltage_v = static_cast<float>(raw_vbus) * 0.00125f;
    out.power_w = static_cast<float>(raw_pwr) * 0.01f;
    out.valid = true;
}

bsp_status_t Ina260::Init(bsp_i2c_bus_t bus, uint8_t dev_addr_7bit) noexcept
{
    i2c_ = nullptr;
    state_ = {};
    initialized_ = false;

    bsp_i2c_cfg_t icfg{};
    icfg.bus = bus;
    icfg.dev_addr_7bit = (dev_addr_7bit != 0u) ? dev_addr_7bit : kIna260DefaultAddr;
    icfg.mode = BSP_I2C_MODE_BLOCKING;
    icfg.timeout_ms = 10u;

    i2c_ = bsp_i2c_open(&icfg);
    if (i2c_ == nullptr)
        return BSP_ERR_IO;

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t Ina260::Read() noexcept
{
    if (!initialized_)
        return BSP_ERR_INVALID_ARG;

    uint8_t bc[2]{};
    uint8_t bv[2]{};
    uint8_t bp[2]{};
    if (bsp_i2c_mem_read(i2c_, kIna260RegCurrent, false, bc, 2u) != BSP_OK ||
        bsp_i2c_mem_read(i2c_, kIna260RegVoltage, false, bv, 2u) != BSP_OK ||
        bsp_i2c_mem_read(i2c_, kIna260RegPower, false, bp, 2u) != BSP_OK)
    {
        state_.valid = false;
        return BSP_ERR_IO;
    }

    const auto raw_c = static_cast<int16_t>((static_cast<uint16_t>(bc[0]) << 8) | bc[1]);
    const uint16_t raw_v = static_cast<uint16_t>((static_cast<uint16_t>(bv[0]) << 8) | bv[1]);
    const uint16_t raw_p = static_cast<uint16_t>((static_cast<uint16_t>(bp[0]) << 8) | bp[1]);
    ConvertRaw(raw_c, raw_v, raw_p, state_);
    return BSP_OK;
}

bool PowerMeterCan::ParseCanFrame(const uint8_t data[8], PowerMeterState &state) noexcept
{
    if (data == nullptr)
        return false;

    float v = 0.0f;
    float i = 0.0f;
    std::memcpy(&v, &data[0], 4u);
    std::memcpy(&i, &data[4], 4u);
    if (!std::isfinite(v) || !std::isfinite(i))
        return false;

    state.voltage_v = v;
    state.current_a = i;
    state.power_w = v * i;
    state.valid = true;
    return true;
}

void PowerMeterCan::UpdateBuffer(PowerMeterState &state, float power_limit_w,
                                 float max_buffer_j, float dt_s) noexcept
{
    if (!std::isfinite(dt_s) || dt_s <= 0.0f || max_buffer_j <= 0.0f)
        return;
    state.buffer_energy_j = Clamp(state.buffer_energy_j + (power_limit_w - state.power_w) * dt_s,
                                  0.0f, max_buffer_j);
}

void PowerMeterCan::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept
{
    if (ctx != nullptr)
        static_cast<PowerMeterCan *>(ctx)->OnCanRx(frame);
}

void PowerMeterCan::OnCanRx(const bsp_can_frame_t *frame) noexcept
{
    if (frame == nullptr || frame->len < 8u || frame->data == nullptr)
        return;
    if (ParseCanFrame(frame->data, state_))
    {
        rx_count_ += 1u;
        if (daemon_ != nullptr)
            Daemon::Feed(daemon_);
    }
}

bsp_status_t PowerMeterCan::Init(const PowerMeterCanConfig &cfg) noexcept
{
    if (cfg.rx_id == 0u)
        return BSP_ERR_INVALID_ARG;

    cfg_ = cfg;
    can_dev_ = nullptr;
    daemon_ = nullptr;
    state_ = {};
    rx_count_ = 0u;
    initialized_ = false;

    if (cfg.daemon_timeout_ms > 0u)
    {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg.daemon_timeout_ms;
        dcfg.group = cfg.daemon_group;
        daemon_ = Daemon::RegisterRaw(dcfg);
        if (daemon_ == nullptr)
            return BSP_ERR_NO_MEM;
    }

    bsp_can_dev_cfg_t ccfg{};
    ccfg.bus = cfg.bus;
    ccfg.tx_id = cfg.rx_id;
    ccfg.rx_id = cfg.rx_id;
    ccfg.rx_mask = 0x7FFu;
    ccfg.rx_cb = CanRxThunk;
    ccfg.ctx = this;

    can_dev_ = bsp_can_register(&ccfg);
    if (can_dev_ == nullptr)
        return BSP_ERR_IO;

    initialized_ = true;
    return BSP_OK;
}

void PowerMeterCan::GetState(PowerMeterState &out, bool *online_out) const noexcept
{
    out = state_;
    if (online_out != nullptr)
        *online_out = IsOnline();
}

PowerMeterState PowerMeterCan::State() const noexcept
{
    return state_;
}

bool PowerMeterCan::IsOnline() const noexcept
{
    if (!initialized_)
        return false;
    return (daemon_ != nullptr) ? Daemon::IsOnline(daemon_) : (rx_count_ > 0u);
}

} // namespace jf
