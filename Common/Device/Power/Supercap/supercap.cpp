/**
 * @file supercap.cpp
 * @brief RM2025 超级电容 CAN 收发实现。
 */

#include "supercap.hpp"

#include <cmath>
#include <cstring>

#include "bsp_dwt.h"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define SUPERCAP_LOCK()   taskENTER_CRITICAL()
#define SUPERCAP_UNLOCK() taskEXIT_CRITICAL()
#else
#define SUPERCAP_LOCK()   ((void)0)
#define SUPERCAP_UNLOCK() ((void)0)
#endif

namespace jf {

void Supercap::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept
{
    if (ctx != nullptr)
        static_cast<Supercap *>(ctx)->OnCanRx(frame);
}

void Supercap::OnCanRx(const bsp_can_frame_t *frame) noexcept
{
    if (frame == nullptr || frame->len < 8u || frame->data == nullptr)
        return;

    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (ParseFrame(state_, frame->data, now_ms) && daemon_ != nullptr)
        Daemon::Feed(daemon_);
}

bool Supercap::ParseFrame(SupercapState &out, const uint8_t data[8], uint32_t now_ms) noexcept
{
    if (data == nullptr)
        return false;

    SupercapRxFrame raw{};
    std::memcpy(&raw, data, sizeof(raw));
    if (!std::isfinite(raw.chassis_power_w))
        return false;

    /* RM2025 功控板 0x051 status_code 位定义：
     * bit7: output_enabled, bit6: new_format, bits[5:4]: wpt_status,
     * bits[3:2]: limit_factor, bits[1:0]: error_level。 */
    out.output_enabled = (raw.status_code & 0x80u) != 0u;
    out.new_format = (raw.status_code & 0x40u) != 0u;
    out.wpt_status = static_cast<uint8_t>((raw.status_code >> 4) & 0x03u);
    out.limit_factor = static_cast<SupercapLimitFactor>((raw.status_code >> 2) & 0x03u);
    out.err_level = static_cast<SupercapErrLevel>(raw.status_code & 0x03u);
    out.chassis_power_w = raw.chassis_power_w;
    out.chassis_power_limit_w = raw.chassis_power_limit_w;
    out.cap_energy_raw = raw.cap_energy_raw;
    out.energy_ratio = static_cast<float>(raw.cap_energy_raw) / kSupercapEnergyFullRaw;
    out.rx_count += 1u;
    out.last_rx_ms = now_ms;
    out.valid = true;
    return true;
}

bsp_status_t Supercap::Init(const SupercapConfig &cfg) noexcept
{
    if (cfg.bus >= BSP_CAN_BUS_MAX)
        return BSP_ERR_INVALID_ARG;

    cfg_ = cfg;
    if (cfg_.tx_id == 0u)
        cfg_.tx_id = kSupercapDefaultTxId;
    if (cfg_.rx_id == 0u)
        cfg_.rx_id = kSupercapDefaultRxId;

    can_dev_ = nullptr;
    daemon_ = nullptr;
    state_ = {};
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

    bsp_can_dev_cfg_t can_cfg{};
    can_cfg.bus = cfg_.bus;
    can_cfg.tx_id = cfg_.tx_id;
    can_cfg.rx_id = cfg_.rx_id;
    can_cfg.rx_mask = 0x7FFu;
    can_cfg.is_ext = false;
    can_cfg.is_fd = false;
    can_cfg.rx_cb = CanRxThunk;
    can_cfg.ctx = this;

    can_dev_ = bsp_can_register(&can_cfg);
    if (can_dev_ == nullptr)
        return BSP_ERR_IO;

    initialized_ = true;
    return BSP_OK;
}

SupercapState Supercap::State() const noexcept
{
    SupercapState out{};
    SUPERCAP_LOCK();
    out = state_;
    SUPERCAP_UNLOCK();

    out.online = (daemon_ != nullptr) ? Daemon::IsOnline(daemon_) : out.valid;
    return out;
}

bsp_status_t Supercap::SendCtrl(const SupercapTxFrame &ctrl) noexcept
{
    if (!initialized_)
        return BSP_ERR_INVALID_ARG;

    uint8_t frame[8]{};
    std::memcpy(frame, &ctrl, sizeof(frame));
    return bsp_can_send(can_dev_, frame, 8u, 0u);
}

bool Supercap::ParseXrobotFrame(const uint8_t data[8], SupercapXrobotState &out) noexcept
{
    if (data == nullptr)
        return false;

    out.power_limit_w = data[0];
    const uint16_t cp = static_cast<uint16_t>(data[1]) | (static_cast<uint16_t>(data[2]) << 8);
    const uint16_t rp = static_cast<uint16_t>(data[3]) | (static_cast<uint16_t>(data[4]) << 8);
    const uint16_t om = static_cast<uint16_t>(data[5]) | (static_cast<uint16_t>(data[6]) << 8);
    out.chassis_power_w = (static_cast<float>(cp) - 16384.0f) / 64.0f;
    out.referee_power_w = (static_cast<float>(rp) - 16384.0f) / 64.0f;
    out.output_max_w = static_cast<float>(om);
    out.cap_ratio = static_cast<float>(data[7]) / 255.0f;
    return true;
}

} // namespace jf
