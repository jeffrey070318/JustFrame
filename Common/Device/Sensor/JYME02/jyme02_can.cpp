/**
 * @file jyme02_can.cpp
 * @brief 维特 JY-ME02-CAN 绝对值磁编码器驱动实现。
 */

#include "jyme02_can.hpp"
#include "math_utils.hpp"

namespace jf {

void Jyme02Can::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    if (ctx == nullptr || frame == nullptr) {
        return;
    }
    static_cast<Jyme02Can *>(ctx)->OnCanRx(*frame);
}

void Jyme02Can::OnCanRx(const bsp_can_frame_t &frame) noexcept {
    if (frame.len < 8u || frame.data == nullptr) {
        return;
    }
    if (ParseFrame(frame.data) && daemon_.Valid()) {
        daemon_.Feed();
    }
}

bsp_status_t Jyme02Can::Init(const Jyme02Config &cfg) noexcept {
    cfg_ = cfg;
    can_dev_ = nullptr;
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

    bsp_can_dev_cfg_t ccfg{};
    ccfg.bus = cfg_.bus;
    ccfg.tx_id = cfg_.rx_id;
    ccfg.rx_id = (cfg_.rx_id != 0u) ? cfg_.rx_id : kJyme02DefaultRxId;
    ccfg.rx_mask = 0x7FFu;
    ccfg.rx_cb = &Jyme02Can::CanRxThunk;
    ccfg.ctx = this;

    can_dev_ = bsp_can_register(&ccfg);
    if (can_dev_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bool Jyme02Can::ParseFrame(const uint8_t data[8]) noexcept {
    if (data == nullptr || data[0] != 0x55u || data[1] != 0x55u) {
        return false;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const uint16_t ang_raw =
        static_cast<uint16_t>(static_cast<uint16_t>(data[2]) | (static_cast<uint16_t>(data[3]) << 8));
    const int16_t spd_raw =
        static_cast<int16_t>(static_cast<uint16_t>(data[4]) | (static_cast<uint16_t>(data[5]) << 8));
    const int16_t turns =
        static_cast<int16_t>(static_cast<uint16_t>(data[6]) | (static_cast<uint16_t>(data[7]) << 8));

    const float ang = (static_cast<float>(ang_raw) / 32768.0f) * kTwoPi;
    state_.angle_rad = sign * ang;
    state_.vel_rad_s = sign * (static_cast<float>(spd_raw) / 32768.0f) * (2000.0f * kDegToRad);
    state_.turns = turns;
    state_.total_angle_rad = sign * (static_cast<float>(turns) * kTwoPi + ang);
    state_.rx_count += 1u;
    return true;
}

Jyme02State Jyme02Can::State() const noexcept {
    Jyme02State out = state_;
    out.online = IsOnline();
    return out;
}

bool Jyme02Can::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : (state_.rx_count > 0u);
}

} // namespace jf
