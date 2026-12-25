/**
 * @file dm_motor.cpp
 * @brief 达妙 DM 系列 CAN 电机纯驱动实现（实例独立量程、MIT/位置速度编码与单帧毛刺拦截）。
 */

#include "dm_motor.hpp"
#include <cmath>
#include <cstring>
#include "bsp_dwt.h"
#include "math_utils.hpp"

#if defined(JF_USE_FREERTOS) && JF_USE_FREERTOS
#include "FreeRTOS.h"
#include "task.h"
#define DM_LOCK()   taskENTER_CRITICAL()
#define DM_UNLOCK() taskEXIT_CRITICAL()
#else
#define DM_LOCK()   ((void)0)
#define DM_UNLOCK() ((void)0)
#endif

namespace jf {

namespace {

inline constexpr uint8_t kCmdClearError = 0xFBu;
inline constexpr uint8_t kCmdEnable = 0xFCu;
inline constexpr uint8_t kCmdDisable = 0xFDu;
inline constexpr uint8_t kCmdSaveZero = 0xFEu;

inline constexpr uint32_t kGlitchWindowMs = 50u;
inline constexpr float kGlitchMarginRad = 1.50f;

uint32_t FloatToUint(float x, float x_min, float x_max, uint8_t bits) noexcept {
    if (!std::isfinite(x)) {
        x = 0.0f;
    }
    if (x < x_min) {
        x = x_min;
    }
    if (x > x_max) {
        x = x_max;
    }
    const float span = x_max - x_min;
    const uint32_t max_int = (1u << bits) - 1u;
    return static_cast<uint32_t>((x - x_min) * static_cast<float>(max_int) / span);
}

float UintToFloat(uint32_t x_int, float x_min, float x_max, uint8_t bits) noexcept {
    const float span = x_max - x_min;
    const uint32_t max_int = (1u << bits) - 1u;
    return (static_cast<float>(x_int) * span / static_cast<float>(max_int)) + x_min;
}

} // namespace

uint16_t DmMotor::CtrlCanId() const noexcept {
    return static_cast<uint16_t>(cfg_.tx_id + static_cast<uint16_t>(cfg_.mode));
}

bsp_status_t DmMotor::SendSpecialCmd(uint8_t cmd_byte) noexcept {
    if (!initialized_) {
        return BSP_ERR_INVALID_ARG;
    }
    const uint8_t frame[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, cmd_byte};
    return bsp_can_send_raw(cfg_.bus, CtrlCanId(), frame, 8u);
}

void DmMotor::CanRxThunk(const bsp_can_frame_t *frame, void *ctx) noexcept {
    auto *self = static_cast<DmMotor *>(ctx);
    if (self == nullptr || frame == nullptr || frame->len < 8u || frame->data == nullptr) {
        return;
    }
    const auto now_ms = static_cast<uint32_t>(bsp_dwt_now_us() / 1000u);
    if (self->ParseFrame(frame->data, now_ms) && self->daemon_.Valid()) {
        self->daemon_.Feed();
    }
}

bool DmMotor::CfgValid(const DmMotorConfig &cfg) noexcept {
    if (cfg.bus >= BSP_CAN_BUS_MAX || cfg.tx_id > 0x7FFu || cfg.rx_id > 0x7FFu ||
        static_cast<uint32_t>(cfg.tx_id) + static_cast<uint32_t>(cfg.mode) > 0x7FFu) {
        return false;
    }

    const DmMotorLimits &lim = cfg.limits;
    if (!std::isfinite(lim.pos_max_rad) || lim.pos_max_rad <= 0.0f ||
        !std::isfinite(lim.vel_max_rad_s) || lim.vel_max_rad_s <= 0.0f ||
        !std::isfinite(lim.torque_max_nm) || lim.torque_max_nm <= 0.0f ||
        !std::isfinite(lim.kp_max) || lim.kp_max < 0.0f || !std::isfinite(lim.kd_max) ||
        lim.kd_max < 0.0f) {
        return false;
    }

    if (!std::isfinite(cfg.torque_limit_nm) || cfg.torque_limit_nm < 0.0f ||
        cfg.torque_limit_nm > lim.torque_max_nm || !std::isfinite(cfg.zero_offset_rad)) {
        return false;
    }

    return true;
}

bsp_status_t DmMotor::Init(const DmMotorConfig &cfg) noexcept {
    if (!CfgValid(cfg)) {
        return BSP_ERR_INVALID_ARG;
    }

    cfg_ = cfg;
    if (cfg_.limits.kp_max == 0.0f) {
        cfg_.limits.kp_max = 500.0f;
    }
    if (cfg_.limits.kd_max == 0.0f) {
        cfg_.limits.kd_max = 5.0f;
    }
    if (cfg_.torque_limit_nm == 0.0f) {
        cfg_.torque_limit_nm = cfg_.limits.torque_max_nm;
    }

    can_dev_ = nullptr;
    daemon_ = Daemon{};
    state_ = DmMotorState{};
    glitch_pending_ = false;
    initialized_ = false;

    if (cfg_.daemon_timeout_ms > 0u) {
        DaemonConfig dcfg{};
        dcfg.timeout_ms = cfg_.daemon_timeout_ms;
        dcfg.group = cfg_.daemon_group;
        if (!daemon_.Register(dcfg)) {
            return BSP_ERR_NO_MEM;
        }
    }

    bsp_can_dev_cfg_t can_cfg{};
    can_cfg.bus = cfg_.bus;
    can_cfg.tx_id = CtrlCanId();
    can_cfg.rx_id = cfg_.rx_id;
    can_cfg.rx_mask = 0x7FFu;
    can_cfg.rx_cb = CanRxThunk;
    can_cfg.ctx = this;

    can_dev_ = bsp_can_register(&can_cfg);
    if (can_dev_ == nullptr) {
        return BSP_ERR_IO;
    }

    initialized_ = true;
    return BSP_OK;
}

bool DmMotor::ParseFrame(const uint8_t data[8], uint32_t now_ms) noexcept {
    if (data == nullptr) {
        return false;
    }

    const DmMotorLimits &lim = cfg_.limits;
    const auto id = static_cast<uint8_t>(data[0] & 0x0Fu);
    const auto err_state = static_cast<DmMotorStateCode>(data[0] >> 4);
    const uint32_t p_int = (static_cast<uint32_t>(data[1]) << 8) | static_cast<uint32_t>(data[2]);
    const uint32_t v_int = (static_cast<uint32_t>(data[3]) << 4) | (static_cast<uint32_t>(data[4]) >> 4);
    const uint32_t t_int =
        ((static_cast<uint32_t>(data[4]) & 0x0Fu) << 8) | static_cast<uint32_t>(data[5]);

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const float raw_pos =
        sign * UintToFloat(p_int, -lim.pos_max_rad, lim.pos_max_rad, 16u);
    const float pos = raw_pos - cfg_.zero_offset_rad;
    const float vel =
        sign * UintToFloat(v_int, -lim.vel_max_rad_s, lim.vel_max_rad_s, 12u);
    const float tor =
        sign * UintToFloat(t_int, -lim.torque_max_nm, lim.torque_max_nm, 12u);
    const auto t_mos = static_cast<float>(data[6]);
    const auto t_rotor = static_cast<float>(data[7]);

    if (!std::isfinite(pos + vel + tor)) {
        return false;
    }

    /* 拦截单帧 CAN 错位或欠压毛刺引发的非物理位置跳变（排除 ±pos_max 跨圈回绕）；连续两帧则重同步。 */
    if (state_.valid) {
        const uint32_t dt_ms = now_ms - state_.last_rx_ms;
        if (dt_ms > 0u && dt_ms <= kGlitchWindowMs) {
            const float wrap_span = 2.0f * lim.pos_max_rad;
            const float step = std::fabs(std::remainderf(raw_pos - state_.raw_pos_rad, wrap_span));
            const float max_step =
                kGlitchMarginRad + lim.vel_max_rad_s * static_cast<float>(dt_ms) * 0.001f;
            if (step > max_step && !glitch_pending_) {
                glitch_pending_ = true;
                state_.err_state = err_state;
                state_.mos_temp_c = t_mos;
                state_.rotor_temp_c = t_rotor;
                state_.glitch_count++;
                state_.last_rx_ms = now_ms;
                return true;
            }
        }
    }

    glitch_pending_ = false;
    state_.motor_id = id;
    state_.err_state = err_state;
    state_.raw_pos_rad = raw_pos;
    state_.pos_rad = pos;
    state_.vel_rad_s = vel;
    state_.torque_nm = tor;
    state_.mos_temp_c = t_mos;
    state_.rotor_temp_c = t_rotor;
    state_.rx_count++;
    state_.last_rx_ms = now_ms;
    state_.valid = true;
    return true;
}

DmMotorState DmMotor::GetState() const noexcept {
    DmMotorState out{};
    DM_LOCK();
    out = state_;
    DM_UNLOCK();
    out.online = daemon_.Valid() ? daemon_.IsOnline() : out.valid;
    return out;
}

bsp_status_t DmMotor::SetZeroOffset(float zero_offset_rad) noexcept {
    if (!initialized_ || !std::isfinite(zero_offset_rad)) {
        return BSP_ERR_INVALID_ARG;
    }

    DM_LOCK();
    cfg_.zero_offset_rad = zero_offset_rad;
    if (state_.valid) {
        state_.pos_rad = state_.raw_pos_rad - zero_offset_rad;
    }
    DM_UNLOCK();
    return BSP_OK;
}

bsp_status_t DmMotor::Enable() noexcept { return SendSpecialCmd(kCmdEnable); }
bsp_status_t DmMotor::Disable() noexcept { return SendSpecialCmd(kCmdDisable); }
bsp_status_t DmMotor::ClearError() noexcept { return SendSpecialCmd(kCmdClearError); }
bsp_status_t DmMotor::SaveZero() noexcept { return SendSpecialCmd(kCmdSaveZero); }

bool DmMotor::PackMit(const DmMotorLimits &limits, float pos_rad, float vel_rad_s, float kp,
                      float kd, float torque_nm, uint8_t out_data[8]) noexcept {
    if (out_data == nullptr || limits.pos_max_rad <= 0.0f || limits.vel_max_rad_s <= 0.0f ||
        limits.torque_max_nm <= 0.0f || limits.kp_max <= 0.0f || limits.kd_max <= 0.0f) {
        return false;
    }

    const uint32_t p = FloatToUint(pos_rad, -limits.pos_max_rad, limits.pos_max_rad, 16u);
    const uint32_t v = FloatToUint(vel_rad_s, -limits.vel_max_rad_s, limits.vel_max_rad_s, 12u);
    const uint32_t kp_u = FloatToUint(kp, 0.0f, limits.kp_max, 12u);
    const uint32_t kd_u = FloatToUint(kd, 0.0f, limits.kd_max, 12u);
    const uint32_t t = FloatToUint(torque_nm, -limits.torque_max_nm, limits.torque_max_nm, 12u);

    out_data[0] = static_cast<uint8_t>(p >> 8);
    out_data[1] = static_cast<uint8_t>(p & 0xFFu);
    out_data[2] = static_cast<uint8_t>(v >> 4);
    out_data[3] = static_cast<uint8_t>(((v & 0x0Fu) << 4) | (kp_u >> 8));
    out_data[4] = static_cast<uint8_t>(kp_u & 0xFFu);
    out_data[5] = static_cast<uint8_t>(kd_u >> 4);
    out_data[6] = static_cast<uint8_t>(((kd_u & 0x0Fu) << 4) | (t >> 8));
    out_data[7] = static_cast<uint8_t>(t & 0xFFu);
    return true;
}

bsp_status_t DmMotor::SendMit(float pos_rad, float vel_rad_s, float kp, float kd,
                              float torque_nm) noexcept {
    if (!initialized_ || !std::isfinite(pos_rad) || !std::isfinite(vel_rad_s) ||
        !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(torque_nm)) {
        return BSP_ERR_INVALID_ARG;
    }

    torque_nm = AbsClamp(torque_nm, cfg_.torque_limit_nm);

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    uint8_t frame[8]{};
    if (!PackMit(cfg_.limits, sign * (pos_rad + cfg_.zero_offset_rad), sign * vel_rad_s, kp, kd,
                 sign * torque_nm, frame)) {
        return BSP_ERR_INVALID_ARG;
    }

    const auto tx_id =
        static_cast<uint16_t>(cfg_.tx_id + static_cast<uint16_t>(DmMotorMode::Mit));
    return bsp_can_send_raw(cfg_.bus, tx_id, frame, 8u);
}

bsp_status_t DmMotor::SendTorque(float torque_nm) noexcept {
    return SendMit(0.0f, 0.0f, 0.0f, 0.0f, torque_nm);
}

bsp_status_t DmMotor::SendPosVel(float pos_rad, float vel_rad_s) noexcept {
    if (!initialized_ || !std::isfinite(pos_rad) || !std::isfinite(vel_rad_s)) {
        return BSP_ERR_INVALID_ARG;
    }

    const float sign = cfg_.reverse ? -1.0f : 1.0f;
    const float p = sign * (pos_rad + cfg_.zero_offset_rad);
    const float v = std::fabs(vel_rad_s);
    uint8_t frame[8]{};
    std::memcpy(&frame[0], &p, 4u);
    std::memcpy(&frame[4], &v, 4u);

    const auto tx_id =
        static_cast<uint16_t>(cfg_.tx_id + static_cast<uint16_t>(DmMotorMode::PosVel));
    return bsp_can_send_raw(cfg_.bus, tx_id, frame, 8u);
}

bsp_status_t DmMotor::SendVel(float vel_rad_s) noexcept {
    if (!initialized_ || !std::isfinite(vel_rad_s)) {
        return BSP_ERR_INVALID_ARG;
    }

    const float v = (cfg_.reverse ? -1.0f : 1.0f) * vel_rad_s;
    uint8_t frame[4]{};
    std::memcpy(frame, &v, 4u);

    const auto tx_id =
        static_cast<uint16_t>(cfg_.tx_id + static_cast<uint16_t>(DmMotorMode::Vel));
    return bsp_can_send_raw(cfg_.bus, tx_id, frame, 4u);
}

bsp_status_t DmMotor::Control(const MotorCmd &cmd) noexcept {
    const DmMotorState st = GetState();
    if ((cfg_.overtemp_mos_c > 0.0f && st.mos_temp_c >= cfg_.overtemp_mos_c) ||
        (cfg_.overtemp_rotor_c > 0.0f && st.rotor_temp_c >= cfg_.overtemp_rotor_c)) {
        (void)Disable();
        return BSP_ERR_BUSY;
    }

    switch (cmd.mode) {
    case MotorCmd::Mode::RELAX:
        return SendTorque(0.0f);
    case MotorCmd::Mode::TORQUE:
        return SendTorque(cmd.torque_nm);
    case MotorCmd::Mode::VELOCITY:
        return SendVel(cmd.vel_rad_s);
    case MotorCmd::Mode::POS_VEL:
        return SendPosVel(cmd.pos_rad, cmd.vel_rad_s);
    case MotorCmd::Mode::MIT:
        return SendMit(cmd.pos_rad, cmd.vel_rad_s, cmd.kp, cmd.kd, cmd.torque_nm);
    default:
        return BSP_ERR_UNSUPPORTED;
    }
}

MotorFeedback DmMotor::GetFeedback() const noexcept {
    const DmMotorState st = GetState();
    MotorFeedback fb{};
    fb.abs_angle = CycleAngle(st.pos_rad);
    fb.total_angle_rad = st.pos_rad;
    fb.vel_rad_s = st.vel_rad_s;
    fb.torque_nm = st.torque_nm;
    fb.temp_c = (st.rotor_temp_c > st.mos_temp_c) ? st.rotor_temp_c : st.mos_temp_c;
    fb.valid = st.valid;
    fb.online = st.online;
    fb.overtemp = (cfg_.overtemp_mos_c > 0.0f && st.mos_temp_c >= cfg_.overtemp_mos_c) ||
                  (cfg_.overtemp_rotor_c > 0.0f && st.rotor_temp_c >= cfg_.overtemp_rotor_c);
    return fb;
}

bool DmMotor::IsOnline() const noexcept {
    return GetState().online;
}

} // namespace jf
