/**
 * @file ht04_motor.cpp
 * @brief 海泰机电 HT04 关节电机 CAN MIT 驱动实现。
 */

#include "ht04_motor.hpp"
#include <cmath>
#include "math_utils.hpp"

namespace jf {

namespace {

inline constexpr float kHt04PMin = -95.5f;
inline constexpr float kHt04PMax = 95.5f;
inline constexpr float kHt04VMin = -45.0f;
inline constexpr float kHt04VMax = 45.0f;
inline constexpr float kHt04KpMin = 0.0f;
inline constexpr float kHt04KpMax = 500.0f;
inline constexpr float kHt04KdMin = 0.0f;
inline constexpr float kHt04KdMax = 5.0f;
inline constexpr float kHt04TMin = -18.0f;
inline constexpr float kHt04TMax = 18.0f;

uint16_t FloatToUint(float x, float x_min, float x_max, uint8_t bits) noexcept {
    const float clamped = Clamp(x, x_min, x_max);
    const auto max_u = static_cast<float>((1u << bits) - 1u);
    return static_cast<uint16_t>(std::lrintf(((clamped - x_min) / (x_max - x_min)) * max_u));
}

float UintToFloat(uint16_t u, float x_min, float x_max, uint8_t bits) noexcept {
    const auto max_u = static_cast<float>((1u << bits) - 1u);
    return x_min + (static_cast<float>(u) / max_u) * (x_max - x_min);
}

} // namespace

void Ht04Motor::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    auto *self = static_cast<Ht04Motor *>(ctx);
    if (self == nullptr || frame == nullptr || frame->len < 6u || frame->data == nullptr) {
        return;
    }
    if (self->ParseFrame(frame->data) && self->daemon_.Valid()) {
        self->daemon_.Feed();
    }
}

bsp_status_t Ht04Motor::Init(const Ht04Config &cfg) noexcept {
    cfg_ = cfg;
    can_dev_ = nullptr;
    daemon_ = Daemon{};
    state_ = Ht04State{};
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
    ccfg.tx_id = cfg.tx_id;
    ccfg.rx_id = cfg.rx_id;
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

bsp_status_t Ht04Motor::SendCmdByte(uint8_t tail) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const uint8_t tx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, tail};
    return bsp_can_send(can_dev_, tx, 8u, 0u);
}

bsp_status_t Ht04Motor::Enable() noexcept { return SendCmdByte(0xFCu); }
bsp_status_t Ht04Motor::Disable() noexcept { return SendCmdByte(0xFDu); }
bsp_status_t Ht04Motor::SaveZero() noexcept { return SendCmdByte(0xFEu); }

bsp_status_t Ht04Motor::SendMit(float pos_rad, float vel_rad_s, float kp, float kd,
                                float torque_nm) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }

    const float s = cfg_.reverse ? -1.0f : 1.0f;
    const uint16_t p = FloatToUint(s * pos_rad, kHt04PMin, kHt04PMax, 16u);
    const uint16_t v = FloatToUint(s * vel_rad_s, kHt04VMin, kHt04VMax, 12u);
    const uint16_t kp_u = FloatToUint(kp, kHt04KpMin, kHt04KpMax, 12u);
    const uint16_t kd_u = FloatToUint(kd, kHt04KdMin, kHt04KdMax, 12u);
    const uint16_t t = FloatToUint(s * torque_nm, kHt04TMin, kHt04TMax, 12u);

    const uint8_t tx[8] = {
        static_cast<uint8_t>(p >> 8),
        static_cast<uint8_t>(p & 0xFFu),
        static_cast<uint8_t>(v >> 4),
        static_cast<uint8_t>(((v & 0x0Fu) << 4) | (kp_u >> 8)),
        static_cast<uint8_t>(kp_u & 0xFFu),
        static_cast<uint8_t>(kd_u >> 4),
        static_cast<uint8_t>(((kd_u & 0x0Fu) << 4) | (t >> 8)),
        static_cast<uint8_t>(t & 0xFFu),
    };
    return bsp_can_send(can_dev_, tx, 8u, 0u);
}

bsp_status_t Ht04Motor::Control(const MotorCmd &cmd) noexcept {
    switch (cmd.mode) {
    case MotorCmd::Mode::RELAX:
        return SendMit(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    case MotorCmd::Mode::TORQUE:
        return SendMit(0.0f, 0.0f, 0.0f, 0.0f, cmd.torque_nm);
    case MotorCmd::Mode::MIT:
        return SendMit(cmd.pos_rad, cmd.vel_rad_s, cmd.kp, cmd.kd, cmd.torque_nm);
    default:
        return BSP_ERR_UNSUPPORTED;
    }
}

bool Ht04Motor::ParseFrame(const uint8_t data[6]) noexcept {
    if (data == nullptr) {
        return false;
    }

    const float s = cfg_.reverse ? -1.0f : 1.0f;
    const auto p_u = static_cast<uint16_t>((static_cast<uint16_t>(data[1]) << 8) | data[2]);
    const auto v_u =
        static_cast<uint16_t>((static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4));
    const auto t_u =
        static_cast<uint16_t>(((static_cast<uint16_t>(data[4]) & 0x0Fu) << 8) | data[5]);

    state_.motor_id = data[0];
    state_.pos_rad = s * UintToFloat(p_u, kHt04PMin, kHt04PMax, 16u);
    state_.vel_rad_s = s * UintToFloat(v_u, kHt04VMin, kHt04VMax, 12u);
    state_.torque_nm = s * UintToFloat(t_u, kHt04TMin, kHt04TMax, 12u);
    state_.rx_count += 1u;
    return true;
}

Ht04State Ht04Motor::GetState() const noexcept {
    Ht04State out = state_;
    out.online = daemon_.Valid() ? daemon_.IsOnline() : (out.rx_count > 0u);
    return out;
}

MotorFeedback Ht04Motor::GetFeedback() const noexcept {
    const Ht04State st = GetState();
    MotorFeedback fb{};
    fb.abs_angle = CycleAngle(st.pos_rad);
    fb.total_angle_rad = st.pos_rad;
    fb.vel_rad_s = st.vel_rad_s;
    fb.torque_nm = st.torque_nm;
    fb.valid = (st.rx_count > 0u);
    fb.online = st.online;
    return fb;
}

bool Ht04Motor::IsOnline() const noexcept {
    return daemon_.Valid() ? daemon_.IsOnline() : (state_.rx_count > 0u);
}

} // namespace jf
