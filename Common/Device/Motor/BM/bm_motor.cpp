/**
 * @file bm_motor.cpp
 * @brief 本末科技直驱轮毂电机 CAN 驱动实现。
 */

#include "bm_motor.hpp"
#include "math_utils.hpp"

namespace jf {

void BmMotor::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    auto *self = static_cast<BmMotor *>(ctx);
    if (self == nullptr || frame == nullptr || frame->len < 8u || frame->data == nullptr) {
        return;
    }
    if (self->ParseFrame(frame->data) && self->daemon_.Valid()) {
        self->daemon_.Feed();
    }
}

bsp_status_t BmMotor::Init(const BmMotorConfig &cfg) noexcept {
    if (cfg.motor_id == 0u || cfg.motor_id > 8u) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    can_dev_ = nullptr;
    daemon_ = Daemon{};
    state_ = BmMotorState{};
    last_ecd_ = 0u;
    has_ecd_ = false;
    initialized_ = false;

    if (cfg.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg.daemon_timeout_ms;
        dcfg.group = cfg.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    bsp_can_dev_cfg_t ccfg{};
    ccfg.bus = cfg.bus;
    ccfg.tx_id = (cfg.motor_id <= 4u) ? 0x32u : 0x33u;
    ccfg.rx_id = 0x96u + cfg.motor_id;
    ccfg.rx_mask = 0x7FFu;
    ccfg.rx_cb = CanRxThunk;
    ccfg.ctx = this;

    can_dev_ = bsp_can_register(&ccfg);
    if (can_dev_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bsp_status_t BmMotor::SetModes(bsp_can_bus_t bus, const uint8_t modes[8]) noexcept {
    if (modes == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }
    return bsp_can_send_raw(bus, 0x105u, modes, 8u);
}

bsp_status_t BmMotor::SendGroup(bsp_can_bus_t bus, uint8_t group, const int16_t cmds[4]) noexcept {
    if (cmds == nullptr || group > 1u) {
        return BSP_ERR_INVALID_ARG;
    }
    uint8_t tx[8]{};
    for (uint8_t i = 0u; i < 4u; ++i) {
        const auto raw = static_cast<uint16_t>(cmds[i]);
        tx[i * 2u] = static_cast<uint8_t>(raw >> 8);
        tx[i * 2u + 1u] = static_cast<uint8_t>(raw & 0xFFu);
    }
    return bsp_can_send_raw(bus, (group == 0u) ? 0x32u : 0x33u, tx, 8u);
}

bool BmMotor::ParseFrame(const uint8_t data[8]) noexcept {
    if (data == nullptr) {
        return false;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    /* M1502D 标准反馈：大端 0.1 rpm、电流（32767 对应 55 A）、15 位位置（0..32767）、故障码与模式。 */
    const auto rpm_x10 = static_cast<int16_t>((static_cast<uint16_t>(data[0]) << 8) | data[1]);
    const auto cur_raw = static_cast<int16_t>((static_cast<uint16_t>(data[2]) << 8) | data[3]);
    const auto ecd = static_cast<uint16_t>((static_cast<uint16_t>(data[4]) << 8) | data[5]);

    if (has_ecd_) {
        const int32_t diff = static_cast<int32_t>(ecd) - static_cast<int32_t>(last_ecd_);
        if (diff < -16384) {
            state_.rounds += 1;
        } else if (diff > 16384) {
            state_.rounds -= 1;
        }
    }
    last_ecd_ = ecd;
    has_ecd_ = true;

    state_.vel_rad_s = sign * (static_cast<float>(rpm_x10) * 0.1f) * (kTwoPi / 60.0f);
    state_.current_a = sign * (static_cast<float>(cur_raw) / 32767.0f) * 55.0f;
    state_.angle_rad = (static_cast<float>(ecd) / 32768.0f) * kTwoPi;
    state_.total_angle_rad =
        sign * (static_cast<float>(state_.rounds) * kTwoPi + state_.angle_rad);
    state_.fault_code = data[6];
    state_.mode = data[7];
    state_.rx_count += 1u;
    return true;
}

BmMotorState BmMotor::GetState() const noexcept {
    BmMotorState out = state_;
    out.online = daemon_.Valid() ? daemon_.IsOnline() : (out.rx_count > 0u);
    return out;
}

MotorFeedback BmMotor::GetFeedback() const noexcept {
    const BmMotorState st = GetState();
    MotorFeedback fb{};
    fb.abs_angle = CycleAngle(st.angle_rad);
    fb.total_angle_rad = st.total_angle_rad;
    fb.vel_rad_s = st.vel_rad_s;
    fb.current_a = st.current_a;
    fb.valid = (st.rx_count > 0u);
    fb.online = st.online;
    return fb;
}

bool BmMotor::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : (state_.rx_count > 0u);
}

} // namespace jf
