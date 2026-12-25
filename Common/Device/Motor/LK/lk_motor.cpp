/**
 * @file lk_motor.cpp
 * @brief 瓴控科技（LK / MF9025）CAN 电机驱动实现。
 */

#include "lk_motor.hpp"
#include <cmath>
#include "math_utils.hpp"

namespace jf {

namespace {

inline constexpr uint8_t kCmdMotorOff = 0x80u;
inline constexpr uint8_t kCmdMotorOn = 0x88u;
inline constexpr uint8_t kCmdReadState2 = 0x9Cu;
inline constexpr uint8_t kCmdTorqueCtrl = 0xA1u;

} // namespace

void LkMotor::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    auto *self = static_cast<LkMotor *>(ctx);
    if (self == nullptr || frame == nullptr || frame->len < 8u || frame->data == nullptr) {
        return;
    }
    if (self->ParseFrame(frame->data) && self->daemon_.Valid()) {
        self->daemon_.Feed();
    }
}

bsp_status_t LkMotor::Init(const LkMotorConfig &cfg) noexcept {
    if (cfg.motor_id == 0u || cfg.motor_id > 32u) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    if (cfg_.iq_scale_a <= 0.0f) {
        cfg_.iq_scale_a = 33.0f;
    }
    if (cfg_.encoder_counts <= 0.0f) {
        cfg_.encoder_counts = 65536.0f;
    }
    can_dev_ = nullptr;
    daemon_ = Daemon{};
    state_ = LkMotorState{};
    last_ecd_ = 0u;
    has_ecd_ = false;
    initialized_ = false;

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    const uint32_t can_id = 0x140u + cfg_.motor_id;
    bsp_can_dev_cfg_t ccfg{};
    ccfg.bus = cfg_.bus;
    ccfg.tx_id = can_id;
    ccfg.rx_id = can_id;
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

bsp_status_t LkMotor::Enable() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const uint8_t tx[8] = {kCmdMotorOn, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return bsp_can_send(can_dev_, tx, 8u, 0u);
}

bsp_status_t LkMotor::Disable() noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const uint8_t tx[8] = {kCmdMotorOff, 0u, 0u, 0u, 0u, 0u, 0u, 0u};
    return bsp_can_send(can_dev_, tx, 8u, 0u);
}

bsp_status_t LkMotor::SetTorqueRaw(int16_t iq_ctrl) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const auto cmd = cfg_.reverse ? static_cast<int16_t>(-iq_ctrl) : iq_ctrl;
    const auto raw = static_cast<uint16_t>(cmd);
    const uint8_t tx[8] = {
        kCmdTorqueCtrl,
        0u,
        0u,
        0u,
        static_cast<uint8_t>(raw & 0xFFu),
        static_cast<uint8_t>(raw >> 8),
        0u,
        0u,
    };
    return bsp_can_send(can_dev_, tx, 8u, 0u);
}

bsp_status_t LkMotor::SetCurrentA(float current_a) noexcept {
    if (!initialized_ || !std::isfinite(current_a)) {
        return BSP_ERR_INVALID_ARG;
    }
    const float raw_f = Clamp((current_a / cfg_.iq_scale_a) * 2048.0f, -2000.0f, 2000.0f);
    return SetTorqueRaw(static_cast<int16_t>(std::lrintf(raw_f)));
}

bsp_status_t LkMotor::Control(const MotorCmd &cmd) noexcept {
    if (cmd.mode == MotorCmd::Mode::RELAX) {
        return SetCurrentA(0.0f);
    }
    if (cmd.mode == MotorCmd::Mode::CURRENT) {
        return SetCurrentA(cmd.current_a);
    }
    if (cmd.mode == MotorCmd::Mode::TORQUE && cfg_.kt_nm_per_a > 1e-6f) {
        return SetCurrentA(cmd.torque_nm / cfg_.kt_nm_per_a);
    }
    return BSP_ERR_UNSUPPORTED;
}

bsp_status_t LkMotor::SendMulti4(bsp_can_bus_t bus, const int16_t iq_ctrl[4]) noexcept {
    if (iq_ctrl == nullptr) {
        return BSP_ERR_INVALID_ARG;
    }
    uint8_t tx[8]{};
    for (uint8_t i = 0u; i < 4u; ++i) {
        const auto raw = static_cast<uint16_t>(iq_ctrl[i]);
        tx[i * 2u] = static_cast<uint8_t>(raw & 0xFFu);
        tx[i * 2u + 1u] = static_cast<uint8_t>(raw >> 8);
    }
    return bsp_can_send_raw(bus, 0x280u, tx, 8u);
}

bool LkMotor::ParseFrame(const uint8_t data[8]) noexcept {
    if (data == nullptr) {
        return false;
    }
    const uint8_t cmd = data[0];
    if (cmd != kCmdTorqueCtrl && cmd != kCmdReadState2 && cmd != 0xA2u && cmd != 0xA4u) {
        return false;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const auto iq =
        static_cast<int16_t>(static_cast<uint16_t>(data[2]) | (static_cast<uint16_t>(data[3]) << 8));
    const auto spd_dps =
        static_cast<int16_t>(static_cast<uint16_t>(data[4]) | (static_cast<uint16_t>(data[5]) << 8));
    const auto ecd =
        static_cast<uint16_t>(static_cast<uint16_t>(data[6]) | (static_cast<uint16_t>(data[7]) << 8));

    if (has_ecd_) {
        const int32_t diff = static_cast<int32_t>(ecd) - static_cast<int32_t>(last_ecd_);
        const auto half = static_cast<int32_t>(0.5f * cfg_.encoder_counts);
        if (diff < -half) {
            state_.rounds += 1;
        } else if (diff > half) {
            state_.rounds -= 1;
        }
    }
    last_ecd_ = ecd;
    has_ecd_ = true;

    state_.temp_c = static_cast<int8_t>(data[1]);
    state_.iq_raw = iq;
    state_.current_a = sign * (static_cast<float>(iq) / 2048.0f) * cfg_.iq_scale_a;
    state_.vel_rad_s = sign * static_cast<float>(spd_dps) * kDegToRad;
    state_.ecd_raw = ecd;
    state_.angle_rad = (static_cast<float>(ecd) / cfg_.encoder_counts) * kTwoPi;
    state_.total_angle_rad =
        sign * (static_cast<float>(state_.rounds) * kTwoPi + state_.angle_rad);
    state_.rx_count += 1u;
    return true;
}

LkMotorState LkMotor::GetState() const noexcept {
    LkMotorState out = state_;
    out.online = daemon_.Valid() ? daemon_.IsOnline() : (out.rx_count > 0u);
    return out;
}

MotorFeedback LkMotor::GetFeedback() const noexcept {
    const LkMotorState st = GetState();
    MotorFeedback fb{};
    fb.abs_angle = CycleAngle(st.angle_rad);
    fb.total_angle_rad = st.total_angle_rad;
    fb.vel_rad_s = st.vel_rad_s;
    fb.current_a = st.current_a;
    fb.torque_nm = st.current_a * cfg_.kt_nm_per_a;
    fb.temp_c = static_cast<float>(st.temp_c);
    fb.valid = (st.rx_count > 0u);
    fb.online = st.online;
    return fb;
}

bool LkMotor::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : (state_.rx_count > 0u);
}

} // namespace jf
